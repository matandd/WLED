// ble_json_core.h: the RX reassembly / request hand-off / TX chunking state machine of the ble_json usermod,
// free of NimBLE and WLED so it can be compiled and tested on the host (see test/).
//
// The includer defines, before including this header:
//   BJ_LOCK_T          type of the mutex member (SemaphoreHandle_t on the device, std::mutex in the host test)
//   BJ_TAKE(core)      lock the core's mutex (core.lock)
//   BJ_GIVE(core)      unlock it
// Everything else (JSON handling, NimBLE calls, millis) is passed in as arguments / callables.
#pragma once
#include <atomic>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#ifdef ARDUINO_ARCH_ESP32
#include "esp_heap_caps.h"
#endif

// False when a buffer of n bytes would not fit in the largest free block (device) or the test hook rejects it.
// Checked before any RX growth so a failed allocation cannot abort().
inline bool (*&blejsonAllocHook())(size_t) {
  static bool (*fn)(size_t) = nullptr;
  return fn;
}
inline bool blejsonCanAlloc(size_t n) {
  if (n == 0) return true;
  if (blejsonAllocHook()) return blejsonAllocHook()(n);
#ifdef ARDUINO_ARCH_ESP32
  if (heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) < n) return false;
  if (heap_caps_get_free_size(MALLOC_CAP_8BIT) < n + 8192) return false;
#endif
  return true;
}

#ifndef BLEJSON_MAX_RX
#define BLEJSON_MAX_RX 8192
#endif
#ifndef BLEJSON_MAX_TX
#define BLEJSON_MAX_TX 16384
#endif
#ifndef BLEJSON_RX_TIMEOUT_MS
#define BLEJSON_RX_TIMEOUT_MS  3000
#endif
#ifndef BLEJSON_PUSH_SETTLE_MS
#define BLEJSON_PUSH_SETTLE_MS 60
#endif
#ifndef BLEJSON_PUSH_MAX_MS
#define BLEJSON_PUSH_MAX_MS    250
#endif
#ifndef BLEJSON_CHUNKS_PER_LOOP
#define BLEJSON_CHUNKS_PER_LOOP 4
#endif
#ifndef BLEJSON_NOTIFY_MAX
#define BLEJSON_NOTIFY_MAX     240   // max bytes per notification value (1 header byte + payload)
#endif
#ifndef BLEJSON_MSYS_RESERVE
#define BLEJSON_MSYS_RESERVE   5     // never notify with fewer free msys blocks: reserved for ATT write responses
#endif
#define BLEJSON_NO_CONN 0xFFFF       // == BLE_HS_CONN_HANDLE_NONE

#define BLEJSON_F_START 0x80
#define BLEJSON_F_END   0x40
#define BLEJSON_SEQ_MSK 0x3F

// error codes sent to the client (values of WLED's ERR_* where one fits; ble_json.cpp static_asserts them)
enum : uint8_t {
  BJE_JSON = 9,        // body is not a JSON object
  BJE_BUSY = 2,        // previous request still waiting to be processed
  BJE_NOBUF = 3,       // WLED JSON buffer stayed locked
  BJE_NOTIMPL = 4,     // unknown "rq"
  BJE_OVERSIZE = 40,   // declared length > BLEJSON_MAX_RX
  BJE_SEQ = 41,        // chunk out of order / lost / no START
  BJE_LENGTH = 42,     // END reached but byte count != declared length
  BJE_TIMEOUT = 43,    // message not completed in time
  BJE_TOOBIG = 44      // response would exceed BLEJSON_MAX_TX
};

struct BleJsonCore {
  BJ_LOCK_T lock{};

  // ---- RX: written by the host task (onWrite), consumed by the main task (poll). Guarded by lock. ----
  std::string rxBuf;                  // message being assembled
  size_t rxExpected = 0;
  uint8_t rxSeq = 0;
  bool rxActive = false, rxDiscard = false;
  uint32_t rxLastChunk = 0;
  std::string rxReady;                // complete message waiting for the main task
  bool rxReadyValid = false;
  uint8_t pendingError = 0;           // error raised in the host task, reported by the main task

  // ---- link state (any task) ----
  std::atomic<uint16_t> conn{BLEJSON_NO_CONN};
  std::atomic<bool> subscribed{false};
  std::atomic<uint16_t> mtu{23};
  std::atomic<bool> linkReset{false};   // set on connect/disconnect: main task drops tx/push state
  std::atomic<bool> changeFlag{false};  // state changed (any task)

  // ---- TX / push: main task only ----
  // One framed message. Fixed so a paged reply cannot allocate (and abort) per page.
  uint8_t txMem[BLEJSON_MAX_TX + 2] = {};
  size_t txLen = 0;
  size_t txOff = 0;
  uint8_t txSeq = 0;
  // When the message in txMem finishes, pullMore may commit the next page. One stream at a time.
  bool (*pullMore)(void* ctx) = nullptr;
  void (*onDrop)(void* ctx) = nullptr;
  void* pullCtx = nullptr;
  bool stateDirty = false;
  uint32_t dirtySince = 0, lastChange = 0, lastTxActivity = 0;
  uint32_t notifyOk = 0, notifyFail = 0;
  int msysMinFree = 0x7fffffff;

  // ================= host-task side =================
  void resetRx() { rxBuf.clear(); rxBuf.shrink_to_fit(); rxExpected = 0; rxSeq = 0; rxActive = false; rxDiscard = false; }
  void failRx(uint8_t code) { resetRx(); rxDiscard = true; pendingError = code; }

  // one ATT write to the RX characteristic
  void onWrite(const uint8_t* d, size_t n, uint32_t now) {
    if (n < 1) return;
    const uint8_t h = d[0];
    BJ_TAKE(*this);
    rxLastChunk = now;
    if (h & BLEJSON_F_START) {
      resetRx();                    // a new START aborts an unfinished message silently
      if (n < 3) { failRx(BJE_SEQ); BJ_GIVE(*this); return; }
      rxExpected = d[1] | (d[2] << 8);
      if (rxExpected == 0 || rxExpected > BLEJSON_MAX_RX) { failRx(BJE_OVERSIZE); if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return; }
      if ((h & BLEJSON_SEQ_MSK) != 0) { failRx(BJE_SEQ); BJ_GIVE(*this); return; }
      if (rxBuf.capacity() < rxExpected && !blejsonCanAlloc(rxExpected + 32)) {
        failRx(BJE_NOBUF); if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return;
      }
      rxBuf.reserve(rxExpected);
      rxActive = true; rxSeq = 0;
      d += 3; n -= 3;
    } else {
      if (rxDiscard) { if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return; }  // swallow rest of a rejected message
      if (!rxActive || (h & BLEJSON_SEQ_MSK) != ((rxSeq + 1) & BLEJSON_SEQ_MSK)) { failRx(BJE_SEQ); if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return; }
      rxSeq = h & BLEJSON_SEQ_MSK;
      d += 1; n -= 1;
    }
    if (rxBuf.size() + n > rxExpected) { failRx(BJE_LENGTH); if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return; }
    if (rxBuf.size() + n > rxBuf.capacity() && !blejsonCanAlloc(rxBuf.size() + n + 32)) {
      failRx(BJE_NOBUF); if (h & BLEJSON_F_END) rxDiscard = false; BJ_GIVE(*this); return;
    }
    rxBuf.append(reinterpret_cast<const char*>(d), n);
    if (h & BLEJSON_F_END) {
      if (rxBuf.size() != rxExpected) { failRx(BJE_LENGTH); rxDiscard = false; }
      else if (rxReadyValid) { resetRx(); pendingError = BJE_BUSY; }
      else { rxReady.swap(rxBuf); rxReadyValid = true; resetRx(); }
    }
    BJ_GIVE(*this);
  }

  // drop everything belonging to the previous link (host task: on connect and on disconnect)
  void resetLinkHost() {
    BJ_TAKE(*this);
    resetRx(); rxReadyValid = false; rxReady.clear(); rxReady.shrink_to_fit(); pendingError = 0;
    BJ_GIVE(*this);
    subscribed = false;
    linkReset = true;
  }

  // ================= main-task side =================
  // changeFlag is deliberately kept: onSubscribe may have raised it after the connect that raised linkReset
  void cancelStream() {
    auto drop = onDrop; void* ctx = pullCtx;
    pullMore = nullptr; onDrop = nullptr; pullCtx = nullptr;
    if (drop) drop(ctx);
  }
  void dropTx() { txLen = 0; txOff = 0; txSeq = 0; stateDirty = false; cancelStream(); }

  // main task, once per loop pass
  void consumeLinkReset() { if (linkReset.exchange(false)) dropTx(); }

  // everything back to the idle state (BLE stopped)
  void resetAll() {
    BJ_TAKE(*this); resetRx(); rxReadyValid = false; rxReady.clear(); pendingError = 0; BJ_GIVE(*this);
    conn = BLEJSON_NO_CONN; subscribed = false; mtu = 23; linkReset = false;
    dropTx(); changeFlag = false;
  }

  void markDirty(uint32_t now) {
    if (!stateDirty) dirtySince = now;
    stateDirty = true; lastChange = now;
  }

  bool txActive() const { return txLen > 0; }
  bool txIdle() const { return txLen == 0 && pullMore == nullptr; }
  char* txBody() { return reinterpret_cast<char*>(txMem + 2); }

  // Copy one JSON message into the fixed slot. Fails if a message is already queued or it does not fit.
  bool queueTx(const char* body, size_t len) {
    if (!body || len == 0 || len > BLEJSON_MAX_TX || txLen != 0) return false;
    txMem[0] = (uint8_t)(len & 0xFF);
    txMem[1] = (uint8_t)((len >> 8) & 0xFF);
    memcpy(txMem + 2, body, len);
    txLen = len + 2;
    txOff = 0; txSeq = 0;
    return true;
  }

  // JSON was written at txBody(); commit that many bytes. No allocation.
  bool commitTx(size_t len) {
    if (len == 0 || len > BLEJSON_MAX_TX || txLen != 0) return false;
    txMem[0] = (uint8_t)(len & 0xFF);
    txMem[1] = (uint8_t)((len >> 8) & 0xFF);
    txLen = len + 2;
    txOff = 0; txSeq = 0;
    return true;
  }

  void queueError(uint8_t code, const char* rid) {
    cancelStream();
    txLen = 0; txOff = 0;
    char b[96];
    int n = rid && *rid ? snprintf(b, sizeof(b), "{\"error\":%u,\"rid\":\"%.32s\"}", code, rid)
                        : snprintf(b, sizeof(b), "{\"error\":%u}", code);
    if (n > 0) queueTx(b, (size_t)n);
  }

  // push up to BLEJSON_CHUNKS_PER_LOOP chunks of tx. notify(const uint8_t*, size_t, uint16_t conn) -> bool,
  // msysFree() -> int. Each chunk = header byte + payload (START chunk: 2-byte length is at tx[0..1]).
  template <class Notify, class MsysFree>
  void pump(uint32_t now, Notify&& notify, MsysFree&& msysFree) {
    if (txLen == 0) {
      bool (*more)(void*) = pullMore;
      if (!more || !more(pullCtx)) { pullMore = nullptr; return; }
    }
    uint16_t c = conn.load();
    if (c == BLEJSON_NO_CONN || !subscribed) { dropTx(); return; }
    size_t room = (size_t)mtu.load() - 3 - 1;    // ATT notify payload minus our header byte
    if (room > BLEJSON_NOTIFY_MAX - 1) room = BLEJSON_NOTIFY_MAX - 1;
    uint8_t chunk[BLEJSON_NOTIFY_MAX];
    for (int i = 0; i < BLEJSON_CHUNKS_PER_LOOP && txOff < txLen; i++) {
      int fr = msysFree();
      if (fr < msysMinFree) msysMinFree = fr;
      if (fr < BLEJSON_MSYS_RESERVE) return;      // wait for the controller to drain
      size_t n = std::min(room, txLen - txOff);
      uint8_t h = (txOff == 0 ? BLEJSON_F_START : 0) | (txOff + n == txLen ? BLEJSON_F_END : 0) | (txSeq & BLEJSON_SEQ_MSK);
      chunk[0] = h;
      memcpy(chunk + 1, txMem + txOff, n);
      if (!notify(chunk, n + 1, c)) { notifyFail++; return; }   // out of buffers: retry the same chunk next pass
      notifyOk++;
      lastTxActivity = now;
      txOff += n; txSeq++;
      if (txOff >= txLen) {
        txLen = 0; txOff = 0;
        bool (*more)(void*) = pullMore;
        void* ctx = pullCtx;
        if (!more || !more(ctx)) { pullMore = nullptr; break; }
      }
    }
  }

  // One main-loop pass of the protocol engine (call after consumeLinkReset()).
  //   handle(const std::string& req) -> bool   process a complete request, queue the reply; false = JSON buffer busy, retry
  //   push() -> void                           queue a state push (only called when subscribed and dirty)
  template <class Handle, class Notify, class MsysFree, class Push>
  void step(uint32_t now, Handle&& handle, Notify&& notify, MsysFree&& msysFree, Push&& push) {
    if (changeFlag.exchange(false)) markDirty(now);

    // 1. send whatever is in flight first (keeps responses in order)
    pump(now, notify, msysFree);
    if (txLen != 0 || pullMore) return;

    // 2. errors and timeouts from the host task; take a complete request
    uint8_t err = 0;
    std::string req; bool haveReq = false;
    BJ_TAKE(*this);
    if (rxActive && now - rxLastChunk > BLEJSON_RX_TIMEOUT_MS) { resetRx(); pendingError = BJE_TIMEOUT; }
    err = pendingError; pendingError = 0;
    if (!err && rxReadyValid) { req.swap(rxReady); rxReadyValid = false; haveReq = true; }
    BJ_GIVE(*this);
    if (err) { queueError(err, nullptr); pump(now, notify, msysFree); return; }

    // 3. a complete request
    if (haveReq) {
      if (!handle(req)) {                         // JSON buffer busy: put it back and retry next pass
        BJ_TAKE(*this); if (!rxReadyValid) { rxReady.swap(req); rxReadyValid = true; } BJ_GIVE(*this);
      }
      pump(now, notify, msysFree);
      return;
    }

    // 4. coalesced state push for changes from any source (button, web UI, presets, playlists, BLE itself)
    if (stateDirty && subscribed && conn.load() != BLEJSON_NO_CONN) {
      if (now - lastChange >= BLEJSON_PUSH_SETTLE_MS || now - dirtySince >= BLEJSON_PUSH_MAX_MS) { push(); pump(now, notify, msysFree); }
    } else if (conn.load() == BLEJSON_NO_CONN) {
      stateDirty = false;
    }
  }
};

// ---- boot / advertising policy (no NimBLE types; used by the usermod and the host test) ----
// WLED::loop() calls handleConnection() *before* usermod loop(). When there is no STA config (or the AP
// is always on) handleConnection() returns immediately for the first 2 s, then calls initConnection(),
// which does WiFi.mode(WIFI_MODE_NULL) and then starts the AP/STA. softAP()/STA start is asynchronous:
// ARDUINO_EVENT_WIFI_AP_START / STA_START fire after the radio is actually up. Starting (or only
// waiting a fixed 400 ms after initConnection()) is too early — the first ble_gap_adv_start can
// return success and leave ble_gap_adv_active() true while nothing is on air. v4 recovered only
// because an unconditional 10 s stop/start "kick" re-programmed the controller, and that kick also
// made steady-state discovery patchy.
#ifndef BLEJSON_BOOT_GRACE_MS
#define BLEJSON_BOOT_GRACE_MS     500    // Wi-Fi already off at boot: short wait after setup()
#endif
#ifndef BLEJSON_WIFI_SETTLE_MS
#define BLEJSON_WIFI_SETTLE_MS    400    // after AP_START / STA_START that follows initConnection()
#endif
#ifndef BLEJSON_WIFI_FALLBACK_MS
#define BLEJSON_WIFI_FALLBACK_MS  6000   // start anyway if the radio event never arrives
#endif
#ifndef BLEJSON_ADV_WATCH_MS
#define BLEJSON_ADV_WATCH_MS      1500   // not connected and GAP not advertising this long: start()
#endif
#ifndef BLEJSON_ADV_BOUNCE_MIN_MS
#define BLEJSON_ADV_BOUNCE_MIN_MS 2000   // rate-limit bounces from Wi-Fi events / mode changes
#endif
#ifndef BLEJSON_ADV_FAST_MS
#define BLEJSON_ADV_FAST_MS       30000  // faster advertising for this long after start
#endif
#ifndef BLEJSON_ADV_ITVL_FAST_MIN
#define BLEJSON_ADV_ITVL_FAST_MIN 160    // 100 ms (units of 0.625 ms)
#define BLEJSON_ADV_ITVL_FAST_MAX 240    // 150 ms
#define BLEJSON_ADV_ITVL_SLOW_MIN 480    // 300 ms
#define BLEJSON_ADV_ITVL_SLOW_MAX 800    // 500 ms
#endif

// wifiOff: pendant Wi-Fi toggle is off (no AP/STA events, lastReconnect stays 0).
// lastReconnect: WLED's lastReconnectAttempt, 0 until the first initConnection().
// radioAt: millis() of the latest AP_START / STA_START. A STA_START from setup()'s
// WiFi.mode(WIFI_STA) arrives *before* initConnection() and must not count as ready.
inline bool blejsonWifiReady(bool wifiOff, uint32_t lastReconnect, uint32_t radioAt, uint32_t now,
                             uint32_t graceMs = BLEJSON_BOOT_GRACE_MS,
                             uint32_t settleMs = BLEJSON_WIFI_SETTLE_MS,
                             uint32_t fallbackMs = BLEJSON_WIFI_FALLBACK_MS) {
  if (wifiOff) return now >= graceMs;
  if (lastReconnect == 0) return now >= fallbackMs;
  if (radioAt == 0 || radioAt < lastReconnect) return now >= fallbackMs;
  return now - radioAt >= settleMs;
}

enum class BleJsonAdvAction : uint8_t { None = 0, Start = 1, Bounce = 2 };

// Watch advertising using the *real* GAP query (gapActive), never a stored flag, and never an
// unconditional periodic kick (v4: Kick every 10 s while gap_active, which made scans miss the device).
// Start:  not connected and GAP says not advertising for startAfterMs.
// Bounce: not connected, GAP is active, and the caller has a real reason (Wi-Fi mode change or
//         AP/STA start) and the rate-limit since lastBounce has elapsed.
inline BleJsonAdvAction blejsonAdvWatch(bool connected, bool gapActive, uint32_t now,
                                        uint32_t& offSince, bool wantBounce, uint32_t lastBounce,
                                        uint32_t startAfterMs = BLEJSON_ADV_WATCH_MS,
                                        uint32_t bounceMinMs = BLEJSON_ADV_BOUNCE_MIN_MS) {
  if (connected) { offSince = 0; return BleJsonAdvAction::None; }
  if (!gapActive) {
    if (!offSince) offSince = now;
    if (now - offSince > startAfterMs) return BleJsonAdvAction::Start;
    return BleJsonAdvAction::None;
  }
  offSince = 0;
  if (wantBounce && (lastBounce == 0 || now - lastBounce >= bounceMinMs)) return BleJsonAdvAction::Bounce;
  return BleJsonAdvAction::None;
}

// ---- v6: BLE advertised-name validation (used by readFromJsonState for {"ble":{"name":"..."}}) ----
// The name goes in the scan response: 31 B - 1 (len) - 1 (AD type) = 29 B max. advName[] holds 29 chars + NUL.
#ifndef BLEJSON_NAME_MAX
#define BLEJSON_NAME_MAX 29
#endif

// Strict UTF-8 check (no overlong encodings, no surrogates, no code points above U+10FFFF).
inline bool blejsonValidUtf8(const char* s, size_t n) {
  size_t i = 0;
  while (i < n) {
    uint8_t c = (uint8_t)s[i];
    size_t len; uint32_t cp;
    if (c < 0x80) { len = 1; cp = c; }
    else if ((c & 0xE0) == 0xC0) { len = 2; cp = c & 0x1F; }
    else if ((c & 0xF0) == 0xE0) { len = 3; cp = c & 0x0F; }
    else if ((c & 0xF8) == 0xF0) { len = 4; cp = c & 0x07; }
    else return false;
    if (i + len > n) return false;
    for (size_t k = 1; k < len; k++) {
      uint8_t cc = (uint8_t)s[i + k];
      if ((cc & 0xC0) != 0x80) return false;
      cp = (cp << 6) | (cc & 0x3F);
    }
    if ((len == 2 && cp < 0x80) || (len == 3 && cp < 0x800) || (len == 4 && cp < 0x10000)) return false;
    if (cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) return false;
    i += len;
  }
  return true;
}

enum BleJsonNameCheck : uint8_t {
  BJN_OK = 0,          // usable as given
  BJN_DEFAULT = 1,     // empty string: clear the custom name, advertise WLED's server description
  BJN_NOT_STRING = 2,  // "name" was not a JSON string
  BJN_TOO_LONG = 3,    // more than BLEJSON_NAME_MAX bytes
  BJN_BAD_CHAR = 4,    // control character, DEL, quote, backslash, or invalid UTF-8
  BJN_BLANK = 5        // only spaces
};

// isString: the JSON value is a string. s/n: its bytes (n catches an embedded NUL from \u0000).
inline BleJsonNameCheck blejsonCheckName(bool isString, const char* s, size_t n) {
  if (!isString || !s) return BJN_NOT_STRING;
  if (n == 0) return BJN_DEFAULT;
  if (n > BLEJSON_NAME_MAX) return BJN_TOO_LONG;
  bool blank = true;
  for (size_t i = 0; i < n; i++) {
    uint8_t c = (uint8_t)s[i];
    if (c < 0x20 || c == 0x7F || c == '"' || c == '\\') return BJN_BAD_CHAR;
    if (c != ' ') blank = false;
  }
  if (!blejsonValidUtf8(s, n)) return BJN_BAD_CHAR;
  if (blank) return BJN_BLANK;
  return BJN_OK;
}

// ---- protocol v2: tunnel routing, form bodies, and paged replies (host-testable) ----
// Subpage numbers match wled00/const.h SUBPAGE_*.
enum BleJsonHttpOp : uint8_t {
  BJH_DENY = 0,
  BJH_FILE = 1,       // GET a filesystem file
  BJH_SJS = 2,        // GET /settings/s.js?p=N
  BJH_SETTINGS = 3,   // POST /settings/...
  BJH_RESET = 4,      // GET /reset
  BJH_LOCK = 5        // GET /settings/lock
};

struct BleJsonRoute {
  BleJsonHttpOp op = BJH_DENY;
  int subPage = 0;
  int jsPage = 0;
  int status = 400;                 // HTTP status when op is BJH_DENY, otherwise 0
  char path[80] = "";
};

inline int blejsonHexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// Decode %XX and turn '+' into space. Returns false on a truncated or non-hex escape.
inline bool blejsonUrlDecode(const char* in, size_t n, std::string& out) {
  out.clear();
  out.reserve(n);
  for (size_t i = 0; i < n; i++) {
    char c = in[i];
    if (c == '+') { out.push_back(' '); continue; }
    if (c == '%') {
      if (i + 2 >= n) return false;
      int hi = blejsonHexVal(in[i + 1]), lo = blejsonHexVal(in[i + 2]);
      if (hi < 0 || lo < 0) return false;
      out.push_back(char((hi << 4) | lo));
      i += 2;
      continue;
    }
    out.push_back(c);
  }
  return true;
}

inline bool blejsonPathUnsafe(const std::string& path) {
  if (path.empty() || path[0] != '/' || path.size() >= 80) return true;
  if (path.find('\\') != std::string::npos) return true;
  if (path.find("..") != std::string::npos) return true;
  if (path.find('\0') != std::string::npos) return true;
  if (path.find('"') != std::string::npos || path.find('<') != std::string::npos || path.find('>') != std::string::npos) return true;
  for (unsigned char c : path) if (c < 0x20 || c == 0x7F) return true;
  return false;
}

// Settings path to a subpage, or -1 when the path is not under /settings.
inline int blejsonSettingsSubpage(const char* path) {
  if (!path || !strstr(path, "sett")) return -1;
  if (strstr(path, ".js")) return 254;
  if (strstr(path, ".css")) return 253;
  if (strstr(path, "wifi")) return 1;
  if (strstr(path, "leds")) return 2;
  if (strstr(path, "ui")) return 3;
  if (strstr(path, "sync")) return 4;
  if (strstr(path, "time")) return 5;
  if (strstr(path, "sec")) return 6;
  if (strstr(path, "dmx")) return 7;
  if (strstr(path, "um")) return 8;
  if (strstr(path, "2D")) return 10;
  if (strstr(path, "pins")) return 11;
  if (strstr(path, "lock")) return 251;
  return 0;
}

inline bool blejsonWifiOnlyPath(const char* path) {
  return !strncmp(path, "/update", 7) || !strncmp(path, "/edit", 5) || !strncmp(path, "/liveview", 9)
      || !strncmp(path, "/upload", 7) || !strncmp(path, "/json/live", 10);
}

// method is "GET" or "POST". pathWithQuery may include "?...".
// Wi-Fi-only routes (OTA, file editor, live preview, uploads) are BJH_DENY status 403.
inline bool blejsonClassifyHttp(const char* method, const char* pathWithQuery, BleJsonRoute& out) {
  out = BleJsonRoute();
  if (!method || !pathWithQuery) { out.status = 400; return true; }
  bool isGet = !strcmp(method, "GET");
  bool isPost = !strcmp(method, "POST");
  if (!isGet && !isPost) { out.status = 405; return true; }
  const char* qmark = strchr(pathWithQuery, '?');
  size_t plen = qmark ? (size_t)(qmark - pathWithQuery) : strlen(pathWithQuery);
  const char* query = qmark ? qmark + 1 : "";
  std::string path;
  if (!blejsonUrlDecode(pathWithQuery, plen, path) || blejsonPathUnsafe(path)) { out.status = 400; return true; }
  memcpy(out.path, path.c_str(), path.size() + 1);
  if (!strncmp(out.path, "/json", 5) && strcmp(out.path, "/json") != 0 && strncmp(out.path, "/json/", 6) == 0) {
    out.status = 400; return true;   // JSON documents are rq values, not the tunnel
  }
  if (blejsonWifiOnlyPath(out.path)) { out.status = 403; return true; }
  if (isGet && !strcmp(out.path, "/reset")) { out.op = BJH_RESET; out.status = 200; return true; }
  int sub = blejsonSettingsSubpage(out.path);
  if (sub >= 0) {
    if (isGet && sub == 254) {
      out.op = BJH_SJS; out.jsPage = 0; out.status = 200;
      const char* p = query;
      while (*p) {
        if ((p[0] == 'p') && p[1] == '=') { out.jsPage = atoi(p + 2); break; }
        const char* amp = strchr(p, '&');
        if (!amp) break;
        p = amp + 1;
      }
      return true;
    }
    if (isGet && sub == 251) { out.op = BJH_LOCK; out.status = 200; return true; }
    if (isPost && sub >= 1 && sub <= 11 && sub != 9) { out.op = BJH_SETTINGS; out.subPage = sub; out.status = 200; return true; }
    out.status = 404; return true;
  }
  if (isGet) {
    if (strstr(out.path, "sec")) { out.status = 403; return true; }  // same refusal as handleFileRead (wsec.json)
    out.op = BJH_FILE; out.status = 200; return true;
  }
  out.status = 405; return true;
}

// application/x-www-form-urlencoded. Duplicate names stay in order. false = bad % escape.
inline bool blejsonParseForm(const char* in, size_t n, std::vector<std::pair<std::string, std::string>>& fields) {
  fields.clear();
  if (!in || n == 0) return true;
  size_t i = 0;
  while (i < n) {
    size_t amp = i;
    while (amp < n && in[amp] != '&') amp++;
    size_t eq = i;
    while (eq < amp && in[eq] != '=') eq++;
    std::string key, val;
    if (!blejsonUrlDecode(in + i, eq - i, key)) return false;
    if (eq < amp) {
      if (!blejsonUrlDecode(in + eq + 1, amp - eq - 1, val)) return false;
    }
    if (!key.empty()) fields.emplace_back(std::move(key), std::move(val));
    i = amp + 1;
    if (amp >= n) break;
  }
  return true;
}

inline void blejsonAppendJsonString(std::string& out, const char* s, size_t n) {
  static const char* hex = "0123456789abcdef";
  out.push_back('"');
  for (size_t i = 0; i < n; i++) {
    unsigned char c = (unsigned char)s[i];
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char b[8];
          snprintf(b, sizeof(b), "\\u00%c%c", hex[c >> 4], hex[c & 0xF]);
          out += b;
        } else out.push_back((char)c);
    }
  }
  out.push_back('"');
}

inline void blejsonBase64(const uint8_t* data, size_t n, std::string& out) {
  static const char* t = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  out.clear();
  out.reserve((n + 2) / 3 * 4);
  for (size_t i = 0; i < n; i += 3) {
    unsigned v = (unsigned)data[i] << 16;
    if (i + 1 < n) v |= (unsigned)data[i + 1] << 8;
    if (i + 2 < n) v |= data[i + 2];
    out.push_back(t[(v >> 18) & 63]);
    out.push_back(t[(v >> 12) & 63]);
    out.push_back(i + 1 < n ? t[(v >> 6) & 63] : '=');
    out.push_back(i + 2 < n ? t[v & 63] : '=');
  }
}

// Raw bytes per b64 page so the JSON page stays within maxTx. About 12 KB at the 16 KB TX cap.
inline size_t blejsonPageRaw(size_t maxTx) {
  const size_t overhead = 192;
  if (maxTx <= overhead + 8) return 3;
  return ((maxTx - overhead) / 4) * 3;
}

// A whole body may be one "b" string only when the worst-case escape still fits in one message.
inline bool blejsonCanInline(size_t n, size_t maxTx = BLEJSON_MAX_TX) {
  return n <= 2048 && (n * 6 + 160) <= maxTx;
}

using BleJsonReadFn = size_t (*)(void* ctx, size_t offset, uint8_t* dst, size_t n);

inline void blejsonB64Triplet(const uint8_t* in, size_t n, char* out) {
  static const char* t = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  unsigned v = (unsigned)in[0] << 16;
  if (n > 1) v |= (unsigned)in[1] << 8;
  if (n > 2) v |= in[2];
  out[0] = t[(v >> 18) & 63];
  out[1] = t[(v >> 12) & 63];
  out[2] = n > 1 ? t[(v >> 6) & 63] : '=';
  out[3] = n > 2 ? t[v & 63] : '=';
}

// One b64 tunnel page written straight into dst. Advances *off by the bytes consumed.
// Returns the JSON length, or 0 if dst cannot hold the page. Reads at most 48 bytes at a time.
inline size_t blejsonWriteB64Page(char* dst, size_t cap, const char* rid, int st, const char* ct,
                                  size_t* off, size_t total, BleJsonReadFn read, void* ctx) {
  if (!dst || !off || !read || cap < 64 || *off > total) return 0;
  size_t pos = 0;
  dst[pos++] = '{';
  if (rid && rid[0]) {
    int hn = snprintf(dst + pos, cap - pos, "\"rid\":");
    if (hn < 0 || (size_t)hn >= cap - pos) return 0;
    pos += (size_t)hn;
    // escape rid (it is short and already restricted, but quotes must not break JSON)
    if (pos + 2 >= cap) return 0;
    dst[pos++] = '"';
    for (const char* p = rid; *p && pos + 2 < cap; p++) {
      if (*p == '"' || *p == '\\') dst[pos++] = '\\';
      dst[pos++] = *p;
    }
    dst[pos++] = '"';
    if (pos + 1 >= cap) return 0;
    dst[pos++] = ',';
  }
  int hn = snprintf(dst + pos, cap - pos, "\"st\":%d,\"ct\":", st);
  if (hn < 0 || (size_t)hn >= cap - pos) return 0;
  pos += (size_t)hn;
  const char* cstr = ct ? ct : "";
  if (pos + strlen(cstr) + 2 >= cap) return 0;
  dst[pos++] = '"';
  memcpy(dst + pos, cstr, strlen(cstr));
  pos += strlen(cstr);
  dst[pos++] = '"';
  size_t rawBudget = blejsonPageRaw(cap);
  size_t remain = total - *off;
  size_t want = remain < rawBudget ? remain : rawBudget;
  bool more = *off + want < total;
  hn = snprintf(dst + pos, cap - pos, ",\"off\":%u,\"more\":%s,\"b64\":\"",
                (unsigned)*off, more ? "true" : "false");
  if (hn < 0 || (size_t)hn >= cap - pos) return 0;
  pos += (size_t)hn;
  size_t got = 0;
  while (got < want) {
    uint8_t buf[48];
    size_t ask = want - got;
    if (ask > sizeof(buf)) ask = sizeof(buf);
    // base64 groups of 3; only the tail may be short
    if (got + ask < want) ask -= ask % 3;
    if (ask == 0) ask = want - got;
    size_t n = read(ctx, *off + got, buf, ask);
    if (n == 0) break;
    size_t i = 0;
    while (i < n) {
      size_t k = n - i;
      if (k > 3) k = 3;
      if (pos + 4 >= cap) return 0;
      blejsonB64Triplet(buf + i, k, dst + pos);
      pos += 4;
      i += k;
    }
    got += n;
  }
  if (want > 0 && got == 0) return 0;
  if (pos + 2 > cap) return 0;
  dst[pos++] = '"';
  dst[pos++] = '}';
  *off += got;
  return pos;
}

// One small "b" reply. Returns 0 if the escaped body would not fit (caller should page instead).
inline size_t blejsonWriteTextReply(char* dst, size_t cap, const char* rid, int st, const char* ct,
                                    const uint8_t* body, size_t len) {
  if (!dst || !blejsonCanInline(len, cap)) return 0;
  size_t pos = 0;
  dst[pos++] = '{';
  if (rid && rid[0]) {
    int hn = snprintf(dst + pos, cap - pos, "\"rid\":");
    if (hn < 0 || (size_t)hn >= cap - pos) return 0;
    pos += (size_t)hn;
    dst[pos++] = '"';
    for (const char* p = rid; *p && pos + 2 < cap; ++p) {
      if (*p == '"' || *p == '\\') dst[pos++] = '\\';
      dst[pos++] = *p;
    }
    dst[pos++] = '"';
    dst[pos++] = ',';
  }
  int hn = snprintf(dst + pos, cap - pos, "\"st\":%d,\"ct\":\"%s\",\"b\":", st, ct ? ct : "");
  if (hn < 0 || (size_t)hn >= cap - pos) return 0;
  pos += (size_t)hn;
  if (pos >= cap) return 0;
  dst[pos++] = '"';
  static const char* hex = "0123456789abcdef";
  for (size_t i = 0; i < len; i++) {
    unsigned char c = body ? body[i] : 0;
    const char* esc = nullptr;
    char u[8];
    switch (c) {
      case '"': esc = "\\\""; break;
      case '\\': esc = "\\\\"; break;
      case '\b': esc = "\\b"; break;
      case '\f': esc = "\\f"; break;
      case '\n': esc = "\\n"; break;
      case '\r': esc = "\\r"; break;
      case '\t': esc = "\\t"; break;
      default:
        if (c < 0x20) { snprintf(u, sizeof(u), "\\u00%02x", c); esc = u; }
        break;
    }
    if (esc) {
      size_t el = strlen(esc);
      if (pos + el + 2 > cap) return 0;
      memcpy(dst + pos, esc, el);
      pos += el;
    } else {
      if (pos + 2 > cap) return 0;
      dst[pos++] = (char)c;
    }
    (void)hex;
  }
  if (pos + 2 > cap) return 0;
  dst[pos++] = '"';
  dst[pos++] = '}';
  return pos;
}

struct BleJsonMem {
  const uint8_t* p;
  size_t n;
};
inline size_t blejsonMemRead(void* ctx, size_t off, uint8_t* dst, size_t n) {
  BleJsonMem* m = static_cast<BleJsonMem*>(ctx);
  if (!m->p || off >= m->n) return 0;
  if (off + n > m->n) n = m->n - off;
  memcpy(dst, m->p + off, n);
  return n;
}

// Host helper: same wire shape as before, but each page is formatted into one fixed buffer.
// Firmware does not use this; it writes each page straight into the TX slot.
inline bool blejsonTunnelReplies(std::vector<std::string>& pages, const char* rid, int st, const char* ct,
                                 const uint8_t* body, size_t len, size_t maxTx) {
  pages.clear();
  if (maxTx < 64 || maxTx > 65536) return false;
  std::vector<char> page(maxTx);
  if (blejsonCanInline(len, maxTx)) {
    size_t n = blejsonWriteTextReply(page.data(), maxTx, rid, st, ct, body, len);
    if (!n) return false;
    pages.emplace_back(page.data(), n);
    return true;
  }
  BleJsonMem mem{body, len};
  size_t off = 0;
  if (len == 0) return false;
  while (off < len) {
    size_t before = off;
    size_t n = blejsonWriteB64Page(page.data(), maxTx, rid, st, ct, &off, len, blejsonMemRead, &mem);
    if (!n || off == before) return false;
    pages.emplace_back(page.data(), n);
  }
  return !pages.empty();
}
