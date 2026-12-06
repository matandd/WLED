// ble_json: WLED JSON API over Bluetooth LE (NimBLE), self-contained usermod.
// Written from scratch for the butterfly pendant (WLED 16.0.1, ESP32-C3). No WLED core edits.
// Protocol: see readme.md in this folder.
//
// Threading: NimBLE callbacks run on the NimBLE host task. They only reassemble chunks and
// hand a complete message to loop() through a mutex-protected slot. All WLED state access
// (pDoc, deserializeState, serializeState, ...) happens in loop() on WLED's main task while
// holding the WLED JSON buffer lock.

#include "wled.h"
#include <NimBLEDevice.h>
#include <atomic>

#ifndef BLEJSON_MAX_RX
#define BLEJSON_MAX_RX 8192        // largest accepted request (bytes of JSON)
#endif
#ifndef BLEJSON_MAX_TX
#define BLEJSON_MAX_TX 16384       // largest response we will build (effects list is ~4-5 KB)
#endif
#ifndef BLEJSON_DEFAULT_ENABLED
#define BLEJSON_DEFAULT_ENABLED true
#endif
#define BLEJSON_PROTO          1
#define BLEJSON_LOCK_ID        40    // owner id for requestJSONBufferLock (debug only)
#define BLEJSON_RX_TIMEOUT_MS  3000  // drop a half-received message after this long without chunks
#define BLEJSON_PUSH_SETTLE_MS 60    // coalesce bursts of state changes (sliders, transitions)
#define BLEJSON_PUSH_MAX_MS    250   // ...but never delay a pending push longer than this
#define BLEJSON_CHUNKS_PER_LOOP 4    // notifications sent per loop() pass; keeps LED timing smooth

// chunk header byte
#define BLEJSON_F_START 0x80
#define BLEJSON_F_END   0x40
#define BLEJSON_SEQ_MSK 0x3F

// "WLED BLE JSON" service: 6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10
#define BLEJSON_SVC_UUID  "6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10"
#define BLEJSON_RX_UUID   "6f0e0002-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // write / write-without-response
#define BLEJSON_TX_UUID   "6f0e0003-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // notify
#define BLEJSON_INFO_UUID "6f0e0004-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // read (compact device info)

// defined in wled00/json.cpp but not declared in fcn_declare.h
void serializePalettes(JsonObject root, int page);

// error codes sent to the client (WLED's own ERR_* where one fits)
enum : uint8_t {
  BJE_JSON = ERR_JSON,          // 9  body is not a JSON object
  BJE_BUSY = ERR_CONCURRENCY,   // 2  previous request still being processed
  BJE_NOBUF = ERR_NOBUF,        // 3  WLED JSON buffer stayed locked
  BJE_NOTIMPL = ERR_NOT_IMPL,   // 4  unknown "rq"
  BJE_OVERSIZE = 40,            //    declared length > BLEJSON_MAX_RX
  BJE_SEQ = 41,                 //    chunk out of order / lost / no START
  BJE_LENGTH = 42,              //    END reached but byte count != declared length
  BJE_TIMEOUT = 43,             //    message not completed in time
  BJE_TOOBIG = 44               //    response would exceed BLEJSON_MAX_TX
};

static const char _name[] PROGMEM = "BLE JSON";
static const char _enabled[] PROGMEM = "enabled";
static const char _advName[] PROGMEM = "name";

class BleJsonUsermod : public Usermod, public NimBLEServerCallbacks, public NimBLECharacteristicCallbacks {
 private:
  // ---- configuration ----
  bool enabled = BLEJSON_DEFAULT_ENABLED;
  char advName[30] = "";              // empty: use serverDescription

  // ---- radio state (main task) ----
  bool running = false;
  bool pausedForUpdate = false;
  NimBLEServer* server = nullptr;
  NimBLECharacteristic* txChar = nullptr;
  NimBLECharacteristic* infoChar = nullptr;
  std::string currentAdvName;
  uint32_t heapBefore = 0, heapAfter = 0;

  // ---- shared between host task and main task (guarded by lock) ----
  SemaphoreHandle_t lock = nullptr;
  std::string rxBuf;                  // message being assembled (host task)
  size_t rxExpected = 0;
  uint8_t rxSeq = 0;
  bool rxActive = false, rxDiscard = false;
  uint32_t rxLastChunk = 0;
  std::string rxReady;                // complete message waiting for loop()
  bool rxReadyValid = false;
  uint8_t pendingError = 0;           // error raised in host task, reported by loop()
  std::atomic<uint16_t> conn{BLE_HS_CONN_HANDLE_NONE};
  std::atomic<bool> subscribed{false};
  std::atomic<uint16_t> mtu{23};

  // ---- outgoing (main task only) ----
  std::string tx;                     // framed message currently being sent
  size_t txOff = 0;
  uint8_t txSeq = 0;
  bool stateDirty = false;
  std::atomic<bool> changeFlag{false};  // set from any task (web handler runs on async_tcp, NimBLE on host task)
  uint32_t dirtySince = 0, lastChange = 0;

  void take() { xSemaphoreTake(lock, portMAX_DELAY); }
  void give() { xSemaphoreGive(lock); }

  const char* nameToAdvertise() { return advName[0] ? advName : serverDescription; }

  // ================= radio lifecycle =================
  void startBle() {
    heapBefore = ESP.getFreeHeap();
    currentAdvName = nameToAdvertise();
    if (currentAdvName.empty()) currentAdvName = "WLED";
    if (!NimBLEDevice::init(currentAdvName)) { enabled = false; return; }
    NimBLEDevice::setMTU(517);
    server = NimBLEDevice::createServer();
    server->setCallbacks(this, false);
    server->advertiseOnDisconnect(true);
    NimBLEService* svc = server->createService(BLEJSON_SVC_UUID);
    NimBLECharacteristic* rx = svc->createCharacteristic(BLEJSON_RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR, 512);
    txChar = svc->createCharacteristic(BLEJSON_TX_UUID, NIMBLE_PROPERTY::NOTIFY, 512);
    infoChar = svc->createCharacteristic(BLEJSON_INFO_UUID, NIMBLE_PROPERTY::READ, 512);
    rx->setCallbacks(this);
    txChar->setCallbacks(this);
    updateInfoChar();          // services start with the GATT server, which advertising start() brings up
    configureAdvertising();
    NimBLEDevice::getAdvertising()->start();
    running = true;
    heapAfter = ESP.getFreeHeap();
    Serial.printf("[ble_json] started as '%s', heap %u -> %u (BLE uses %d B)\n",
                  currentAdvName.c_str(), (unsigned)heapBefore, (unsigned)heapAfter, (int)heapBefore - (int)heapAfter);
  }

  void configureAdvertising() {
    // 128-bit UUID (18 B) + flags (3 B) fill most of the 31-byte advertisement; the name goes in the scan response
    NimBLEAdvertisementData adv, rsp;
    adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    adv.setCompleteServices(NimBLEUUID(BLEJSON_SVC_UUID));
    rsp.setName(currentAdvName.substr(0, 29));
    NimBLEAdvertising* a = NimBLEDevice::getAdvertising();
    a->setAdvertisementData(adv);
    a->setScanResponseData(rsp);
    a->enableScanResponse(true);
    a->setMinInterval(320);   // 200 ms (units of 0.625 ms): quick enough to find, light on battery
    a->setMaxInterval(480);   // 300 ms
  }

  void stopBle() {
    if (!running) return;
    NimBLEDevice::getAdvertising()->stop();
    uint16_t c = conn.load();
    if (c != BLE_HS_CONN_HANDLE_NONE && server) server->disconnect(c);
    NimBLEDevice::deinit(true);   // joins the host task; no callbacks after this returns
    server = nullptr; txChar = nullptr; infoChar = nullptr;
    take(); resetRx(); rxReadyValid = false; rxReady.clear(); pendingError = 0; give();
    conn = BLE_HS_CONN_HANDLE_NONE; subscribed = false; mtu = 23;
    tx.clear(); txOff = 0; stateDirty = false;
    running = false;
  }

  // compact, always < 512 B so a plain (long) read works on every client
  void updateInfoChar() {
    if (!infoChar) return;
    char buf[256];
    snprintf(buf, sizeof(buf),
      "{\"pv\":%d,\"name\":\"%s\",\"ver\":\"%s\",\"leds\":%u,\"mac\":\"%s\",\"maxrx\":%u,\"maxtx\":%u}",
      BLEJSON_PROTO, serverDescription, versionString, (unsigned)strip.getLengthTotal(), escapedMac.c_str(),
      (unsigned)BLEJSON_MAX_RX, (unsigned)BLEJSON_MAX_TX);
    infoChar->setValue(buf);
  }

  // ================= host-task side: reassembly =================
  void resetRx() { rxBuf.clear(); rxBuf.shrink_to_fit(); rxExpected = 0; rxSeq = 0; rxActive = false; rxDiscard = false; }

  void failRx(uint8_t code) { resetRx(); rxDiscard = true; pendingError = code; }

  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& ci) override {
    NimBLEAttValue v = c->getValue();
    const uint8_t* d = v.data();
    size_t n = v.size();
    if (n < 1) return;
    const uint8_t h = d[0];
    take();
    rxLastChunk = millis();
    if (h & BLEJSON_F_START) {
      if (rxActive) { /* a new START aborts an unfinished message silently */ }
      resetRx();
      if (n < 3) { failRx(BJE_SEQ); give(); return; }
      rxExpected = d[1] | (d[2] << 8);
      if (rxExpected == 0 || rxExpected > BLEJSON_MAX_RX) { failRx(BJE_OVERSIZE); if (h & BLEJSON_F_END) rxDiscard = false; give(); return; }
      if ((h & BLEJSON_SEQ_MSK) != 0) { failRx(BJE_SEQ); give(); return; }
      rxBuf.reserve(rxExpected);
      rxActive = true; rxSeq = 0;
      d += 3; n -= 3;
    } else {
      if (rxDiscard) { if (h & BLEJSON_F_END) rxDiscard = false; give(); return; }  // swallow rest of a rejected message
      if (!rxActive || (h & BLEJSON_SEQ_MSK) != ((rxSeq + 1) & BLEJSON_SEQ_MSK)) { failRx(BJE_SEQ); if (h & BLEJSON_F_END) rxDiscard = false; give(); return; }
      rxSeq = h & BLEJSON_SEQ_MSK;
      d += 1; n -= 1;
    }
    if (rxBuf.size() + n > rxExpected) { failRx(BJE_LENGTH); if (h & BLEJSON_F_END) rxDiscard = false; give(); return; }
    rxBuf.append(reinterpret_cast<const char*>(d), n);
    if (h & BLEJSON_F_END) {
      if (rxBuf.size() != rxExpected) { failRx(BJE_LENGTH); rxDiscard = false; }
      else if (rxReadyValid) { resetRx(); pendingError = BJE_BUSY; }
      else { rxReady.swap(rxBuf); rxReadyValid = true; resetRx(); }
    }
    give();
  }

  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& ci, uint16_t subValue) override {
    if (c == txChar) { subscribed = (subValue & 0x0001) != 0; if (subscribed) changeFlag = true; }
  }

  void onConnect(NimBLEServer* s, NimBLEConnInfo& ci) override {
    conn = ci.getConnHandle();
    mtu = ci.getMTU();
    // ask for a 15-30 ms interval while connected (snappy UI); the phone has the final say
    s->updateConnParams(ci.getConnHandle(), 12, 24, 0, 400);
  }

  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& ci, int reason) override {
    conn = BLE_HS_CONN_HANDLE_NONE; subscribed = false; mtu = 23;
    take(); resetRx(); pendingError = 0; give();   // a half-sent request is dropped; advertising restarts automatically
  }

  void onMTUChange(uint16_t m, NimBLEConnInfo& ci) override { mtu = m; }

  // ================= main-task side =================
  void markDirty() {
    uint32_t now = millis();
    if (!stateDirty) dirtySince = now;
    stateDirty = true; lastChange = now;
  }

  // frame `body` into tx; returns false if too big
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

  // serialize pDoc (lock held) into tx
  void queueDoc(const char* rid) {
    if (rid && *rid) (*pDoc)["rid"] = rid;
    size_t len = measureJson(*pDoc);
    if (len > BLEJSON_MAX_TX) { queueError(BJE_TOOBIG, rid); return; }
    std::string body; body.resize(len + 1);
    body.resize(serializeJson(*pDoc, &body[0], len + 1));
    queueTx(body.data(), body.size());
  }

  // push chunks of tx; each chunk = header + (START: 2-byte length already at tx[0..1]) payload
  void pump() {
    if (tx.empty() || !txChar) return;
    uint16_t c = conn.load();
    if (c == BLE_HS_CONN_HANDLE_NONE || !subscribed) { tx.clear(); txOff = 0; return; }
    size_t room = (size_t)mtu.load() - 3 - 1;    // ATT notify payload minus our header byte
    if (room > 511) room = 511;
    uint8_t chunk[512];
    for (int i = 0; i < BLEJSON_CHUNKS_PER_LOOP && txOff < tx.size(); i++) {
      size_t n = std::min(room, tx.size() - txOff);
      uint8_t h = (txOff == 0 ? BLEJSON_F_START : 0) | (txOff + n == tx.size() ? BLEJSON_F_END : 0) | (txSeq & BLEJSON_SEQ_MSK);
      chunk[0] = h;
      memcpy(chunk + 1, tx.data() + txOff, n);
      if (!txChar->notify(chunk, n + 1, c)) return;   // out of buffers: retry the same chunk next loop
      txOff += n; txSeq++;
    }
    if (txOff >= tx.size()) { tx.clear(); txOff = 0; }
  }

  // handle one complete request (main task). Returns false if it must be retried later.
  bool handleRequest(const std::string& msg) {
    if (!requestJSONBufferLock(BLEJSON_LOCK_ID)) return false;   // web/WS holds the buffer: retry next loop
    pDoc->clear();
    DeserializationError err = deserializeJson(*pDoc, msg.data(), msg.size());
    JsonObject root = pDoc->as<JsonObject>();
    if (err || root.isNull()) { releaseJSONBufferLock(); queueError(BJE_JSON, nullptr); return true; }

    char rid[33] = "";
    if (root["rid"].is<const char*>()) strlcpy(rid, root["rid"], sizeof(rid));
    else if (root["rid"].is<int>()) snprintf(rid, sizeof(rid), "%d", root["rid"].as<int>());
    char rq[8] = "";
    if (root["rq"].is<const char*>()) strlcpy(rq, root["rq"], sizeof(rq));
    root.remove("rid"); root.remove("rq");

    bool verbose = false;
    if (root.size() > 0) {
      // same path as HTTP POST /json/state: deserializeState() applies the change and itself calls
      // stateUpdated() when something changed, which in turn notifies WS clients and usermods.
      verbose = deserializeState(root, CALL_MODE_DIRECT_CHANGE);
    }
    if (!rq[0] && verbose) strcpy(rq, "state");

    pDoc->clear();
    if (!rq[0]) {
      (*pDoc)["success"] = true;
    } else if (!strcmp(rq, "state")) {
      JsonObject s = pDoc->createNestedObject("state"); serializeState(s); stateDirty = false;
    } else if (!strcmp(rq, "info")) {
      JsonObject i = pDoc->createNestedObject("info"); serializeInfo(i);
    } else if (!strcmp(rq, "si")) {
      JsonObject s = pDoc->createNestedObject("state"); serializeState(s); stateDirty = false;
      JsonObject i = pDoc->createNestedObject("info"); serializeInfo(i);
    } else if (!strcmp(rq, "eff")) {
      JsonArray a = pDoc->createNestedArray("effects"); serializeModeNames(a);
    } else if (!strcmp(rq, "pal")) {
      (*pDoc)["palettes"] = serialized((const __FlashStringHelper*)JSON_palette_names);
    } else {
      releaseJSONBufferLock(); queueError(BJE_NOTIMPL, rid); return true;
    }
    queueDoc(rid);
    releaseJSONBufferLock();
    return true;
  }

  void pushState() {
    if (!requestJSONBufferLock(BLEJSON_LOCK_ID)) return;   // try again next loop
    pDoc->clear();
    JsonObject s = pDoc->createNestedObject("state");
    serializeState(s);
    queueDoc(nullptr);
    releaseJSONBufferLock();
    stateDirty = false;
  }

  void keepModemSleep() {
    // ESP-IDF requires Wi-Fi modem sleep while Bluetooth runs (coexistence). WLED's "disable Wi-Fi sleep"
    // option would ask for WIFI_PS_NONE, so we override it at runtime while BLE is enabled (not saved).
    if (noWifiSleep) { noWifiSleep = false; if (WiFi.getMode() & WIFI_MODE_STA) WiFi.setSleep(true); }
  }

 public:
  void setup() override {
    lock = xSemaphoreCreateMutex();
    if (!lock) enabled = false;
  }

  void loop() override {
    if (!lock) return;
    const bool want = enabled && !pausedForUpdate;
    if (want && !running) { keepModemSleep(); startBle(); }
    else if (!want && running) stopBle();
    if (!running) return;
    keepModemSleep();

    // name changed in WLED settings or usermod config: refresh advertising without a restart
    if (currentAdvName != nameToAdvertise() && nameToAdvertise()[0]) {
      currentAdvName = nameToAdvertise();
      NimBLEDevice::setDeviceName(currentAdvName);
      bool adv = NimBLEDevice::getAdvertising()->isAdvertising();
      if (adv) NimBLEDevice::getAdvertising()->stop();
      configureAdvertising();
      if (adv) NimBLEDevice::getAdvertising()->start();
      updateInfoChar();
    }

    if (changeFlag.exchange(false)) markDirty();

    // 1. send whatever is in flight first (keeps responses in order)
    pump();
    if (!tx.empty()) return;

    // 2. errors and timeouts from the host task
    uint8_t err = 0;
    std::string req; bool haveReq = false;
    take();
    if (rxActive && millis() - rxLastChunk > BLEJSON_RX_TIMEOUT_MS) { resetRx(); pendingError = BJE_TIMEOUT; }
    err = pendingError; pendingError = 0;
    if (!err && rxReadyValid) { req.swap(rxReady); haveReq = true; }
    give();
    if (err) { queueError(err, nullptr); pump(); return; }

    // 3. a complete request
    if (haveReq) {
      if (!handleRequest(req)) {             // JSON buffer busy: put it back and retry next pass
        take(); if (!rxReadyValid) { rxReady.swap(req); rxReadyValid = true; } give();
      } else {
        req.clear(); req.shrink_to_fit();
      }
      pump();
      return;
    }

    // 4. coalesced state push for changes from any source (button, web UI, presets, playlists, BLE itself)
    if (stateDirty && subscribed && conn.load() != BLE_HS_CONN_HANDLE_NONE) {
      uint32_t now = millis();
      if (now - lastChange >= BLEJSON_PUSH_SETTLE_MS || now - dirtySince >= BLEJSON_PUSH_MAX_MS) { pushState(); pump(); }
    } else if (conn.load() == BLE_HS_CONN_HANDLE_NONE) {
      stateDirty = false;
    }
  }

  // may be called from the async web server task, so only raise an atomic flag here
  void onStateChange(uint8_t mode) override { if (running) changeFlag = true; }

  void onUpdateBegin(bool begin) override { pausedForUpdate = begin; if (begin) stopBle(); }

  // ---- JSON state: {"ble":{"on":true}} toggles BLE at runtime (not saved; use usermod settings to persist)
  void addToJsonState(JsonObject& root) override {
    JsonObject b = root.createNestedObject(F("ble"));
    b["on"] = enabled;
    b[F("conn")] = conn.load() != BLE_HS_CONN_HANDLE_NONE;
  }
  void readFromJsonState(JsonObject& root) override {
    JsonObject b = root[F("ble")];
    if (b.isNull()) return;
    if (b["on"].is<bool>()) enabled = b["on"];
    else if (b["on"].is<const char*>() && b["on"].as<const char*>()[0] == 't') enabled = !enabled;
  }

  void addToJsonInfo(JsonObject& root) override {
    JsonObject user = root["u"];
    if (user.isNull()) user = root.createNestedObject("u");
    JsonArray a = user.createNestedArray(FPSTR(_name));
    if (!running) { a.add(F("off")); return; }
    if (conn.load() != BLE_HS_CONN_HANDLE_NONE) { a.add(F("connected, MTU ")); a.add(mtu.load()); }
    else a.add(F("advertising"));
    JsonArray h = user.createNestedArray(F("BLE heap use"));
    h.add((int)heapBefore - (int)heapAfter); h.add(F(" B"));
  }

  void addToConfig(JsonObject& root) override {
    JsonObject top = root.createNestedObject(FPSTR(_name));
    top[FPSTR(_enabled)] = enabled;
    top[FPSTR(_advName)] = advName;
  }

  bool readFromConfig(JsonObject& root) override {
    JsonObject top = root[FPSTR(_name)];
    bool complete = !top.isNull();
    complete &= getJsonValue(top[FPSTR(_enabled)], enabled, (bool)BLEJSON_DEFAULT_ENABLED);
    const char* n = top[FPSTR(_advName)] | "";
    strlcpy(advName, n, sizeof(advName));
    complete &= !top[FPSTR(_advName)].isNull();
    // runs during boot before Wi-Fi starts, so the modem-sleep override is in place before WiFi.setSleep()
    if (enabled) noWifiSleep = false;
    return complete;
  }

  uint16_t getId() override { return USERMOD_ID_UNSPECIFIED; }
};

static BleJsonUsermod bleJson;
REGISTER_USERMOD(bleJson);
