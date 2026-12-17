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
  void dropTx() { tx.clear(); txOff = 0; txSeq = 0; stateDirty = false; changeFlag = false; }
  bool txIdle() const { return tx.empty(); }

  // main task, once per loop pass
  void consumeLinkReset() { if (linkReset.exchange(false)) dropTx(); }

  // everything back to the idle state (BLE stopped)
  void resetAll() {
    BJ_TAKE(*this); resetRx(); rxReadyValid = false; rxReady.clear(); pendingError = 0; BJ_GIVE(*this);
    conn = BLEJSON_NO_CONN; subscribed = false; mtu = 23; linkReset = false;
    dropTx();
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
    if (!err && rxReadyValid) { req.swap(rxReady); haveReq = true; }   // v2: rxReadyValid never cleared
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
