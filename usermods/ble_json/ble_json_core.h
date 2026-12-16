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
  std::string tx;                     // framed message currently being sent
  size_t txOff = 0;
  uint8_t txSeq = 0;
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
  void dropTx() { tx.clear(); txOff = 0; txSeq = 0; stateDirty = false; }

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

  // frame `body` into tx (2-byte LE length prefix); returns false if too big
  bool queueTx(const char* body, size_t len) {
    if (len == 0 || len > BLEJSON_MAX_TX) return false;
    tx.clear();
    tx.reserve(len + 2);
    tx.push_back(char(len & 0xFF)); tx.push_back(char(len >> 8));
    tx.append(body, len);
    txOff = 0; txSeq = 0;
    return true;
  }

  void queueError(uint8_t code, const char* rid) {
    char b[96];
    int n = rid && *rid ? snprintf(b, sizeof(b), "{\"error\":%u,\"rid\":\"%.32s\"}", code, rid)
                        : snprintf(b, sizeof(b), "{\"error\":%u}", code);
    queueTx(b, n);
  }

  // push up to BLEJSON_CHUNKS_PER_LOOP chunks of tx. notify(const uint8_t*, size_t, uint16_t conn) -> bool,
  // msysFree() -> int. Each chunk = header byte + payload (START chunk: 2-byte length is at tx[0..1]).
  template <class Notify, class MsysFree>
  void pump(uint32_t now, Notify&& notify, MsysFree&& msysFree) {
    if (tx.empty()) return;
    uint16_t c = conn.load();
    if (c == BLEJSON_NO_CONN || !subscribed) { tx.clear(); txOff = 0; return; }
    size_t room = (size_t)mtu.load() - 3 - 1;    // ATT notify payload minus our header byte
    if (room > BLEJSON_NOTIFY_MAX - 1) room = BLEJSON_NOTIFY_MAX - 1;
    uint8_t chunk[BLEJSON_NOTIFY_MAX];
    for (int i = 0; i < BLEJSON_CHUNKS_PER_LOOP && txOff < tx.size(); i++) {
      int fr = msysFree();
      if (fr < msysMinFree) msysMinFree = fr;
      if (fr < BLEJSON_MSYS_RESERVE) return;      // wait for the controller to drain
      size_t n = std::min(room, tx.size() - txOff);
      uint8_t h = (txOff == 0 ? BLEJSON_F_START : 0) | (txOff + n == tx.size() ? BLEJSON_F_END : 0) | (txSeq & BLEJSON_SEQ_MSK);
      chunk[0] = h;
      memcpy(chunk + 1, tx.data() + txOff, n);
      if (!notify(chunk, n + 1, c)) { notifyFail++; return; }   // out of buffers: retry the same chunk next pass
      notifyOk++;
      lastTxActivity = now;
      txOff += n; txSeq++;
    }
    if (txOff >= tx.size()) { tx.clear(); txOff = 0; }
  }

  // One main-loop pass of the protocol engine (call after consumeLinkReset()).
  //   handle(const std::string& req) -> bool   process a complete request, queue the reply; false = JSON buffer busy, retry
  //   push() -> void                           queue a state push (only called when subscribed and dirty)
  template <class Handle, class Notify, class MsysFree, class Push>
  void step(uint32_t now, Handle&& handle, Notify&& notify, MsysFree&& msysFree, Push&& push) {
    if (changeFlag.exchange(false)) markDirty(now);

    // 1. send whatever is in flight first (keeps responses in order)
    pump(now, notify, msysFree);
    if (!tx.empty()) return;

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
