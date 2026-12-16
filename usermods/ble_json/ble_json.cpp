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
#include "freertos/semphr.h"
#include "esp_coexist.h"

// protocol state machine (RX reassembly, request hand-off, TX chunking): shared with the host-side test in test/
#define BJ_LOCK_T SemaphoreHandle_t
#define BJ_TAKE(c) xSemaphoreTake((c).lock, portMAX_DELAY)
#define BJ_GIVE(c) xSemaphoreGive((c).lock)
#include "ble_json_core.h"

#ifndef BLEJSON_DEFAULT_ENABLED
#define BLEJSON_DEFAULT_ENABLED true
#endif
#define BLEJSON_PROTO          1
#define BLEJSON_LOCK_ID        40    // owner id for requestJSONBufferLock (debug only)
#define BLEJSON_WATCHDOG_MS    4000  // msys still depleted this long after tx went idle: restart the BLE stack

// "WLED BLE JSON" service: 6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10
#define BLEJSON_SVC_UUID  "6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10"
#define BLEJSON_RX_UUID   "6f0e0002-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // write / write-without-response
#define BLEJSON_TX_UUID   "6f0e0003-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // notify
#define BLEJSON_INFO_UUID "6f0e0004-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // read (compact device info)

// defined in wled00/json.cpp but not declared in fcn_declare.h
void serializePalettes(JsonObject root, int page);

static_assert(BJE_JSON == ERR_JSON && BJE_BUSY == ERR_CONCURRENCY && BJE_NOBUF == ERR_NOBUF && BJE_NOTIMPL == ERR_NOT_IMPL,
              "ble_json_core.h error codes must match WLED's ERR_*");


// AP_START / STA_START fire after the radio is up (softAP and WiFi.mode are asynchronous).
// A STA_START from setup()'s WiFi.mode(WIFI_STA) is ignored until initConnection() has run (see blejsonWifiReady).
static std::atomic<uint32_t> blejsonRadioAt{0};
static std::atomic<bool>     blejsonRadioEvent{false};
static void blejsonOnWifi(WiFiEvent_t ev) {
  if (ev == ARDUINO_EVENT_WIFI_AP_START || ev == ARDUINO_EVENT_WIFI_STA_START) {
    blejsonRadioAt = millis();
    blejsonRadioEvent = true;
  }
}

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

  BleJsonCore core;                   // protocol state machine (ble_json_core.h)

  // ---- health / diagnostics (main task) ----
  uint32_t bleRestarts = 0, advRestarts = 0, advBounces = 0;
  uint32_t notConnAdvOffSince = 0, msysLowSince = 0, lastBounce = 0, bleStartedAt = 0;
  int msysTotal = 0, msysBase = 0;
  wifi_mode_t lastWifiMode = WIFI_MODE_MAX;  // not a real mode: first compare always looks like a change
  bool fastAdv = true;
  bool nameRejected = false;          // v6: last {"ble":{"name":...}} failed validation

  const char* nameToAdvertise() { return advName[0] ? advName : serverDescription; }

  // v6: {"ble":{"name":"..."}} over BLE or serial JSON. Returns true if the stored name changed.
  // Persisted like the usermod settings page: set configNeedsWrite; WLED's loop() writes /cfg.json.
  bool applyNameFromJson(JsonVariant v) {
    const char* s = v.is<const char*>() ? v.as<const char*>() : nullptr;
    BleJsonNameCheck chk = blejsonCheckName(s != nullptr, s, s ? strlen(s) : 0);
    if (chk != BJN_OK && chk != BJN_DEFAULT) {
      nameRejected = true;
      errorFlag = ERR_JSON;
      Serial.printf("[ble_json] name rejected (reason %d)\n", (int)chk);
      return false;
    }
    nameRejected = false;
    const char* want = chk == BJN_DEFAULT ? "" : s;
    if (!strcmp(advName, want)) return false;
    strlcpy(advName, want, sizeof(advName));
    configNeedsWrite = true;
    Serial.printf("[ble_json] name set to '%s'%s, saving cfg\n", nameToAdvertise(), advName[0] ? "" : " (default)");
    return true;   // loop() sees currentAdvName != nameToAdvertise() and re-advertises without a reboot
  }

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
    fastAdv = true;
    configureAdvertising(true);
    bool started = NimBLEDevice::getAdvertising()->start();
    lastBounce = millis();
    bleStartedAt = lastBounce;
    lastWifiMode = WiFi.getMode();
    running = true;
    msysTotal = os_msys_count(); msysBase = os_msys_num_free(); core.msysMinFree = msysBase; msysLowSince = 0; notConnAdvOffSince = 0;
    heapAfter = ESP.getFreeHeap();
    int coex = (int)esp_coex_preference_set(ESP_COEX_PREFER_BT);
    Serial.printf("[ble_json] started as '%s', heap %u -> %u (BLE uses %d B), adv start %d, gap_active %d, coex_prefer_bt rc=%d\n",
                  currentAdvName.c_str(), (unsigned)heapBefore, (unsigned)heapAfter,
                  (int)heapBefore - (int)heapAfter, (int)started, (int)gapAdvertising(), coex);
  }

  static void logAdvBytes(const char* tag, const std::vector<uint8_t>& p) {
    Serial.printf("%s %u B [", tag, (unsigned)p.size());
    for (size_t i = 0; i < p.size(); i++) Serial.printf("%s%02x", i ? " " : "", p[i]);
    Serial.printf("]");
  }

  // 128-bit UUID (18 B) + flags (3 B) = 21 B of the 31-byte advertisement; the name goes in the scan response.
  void configureAdvertising(bool fast) {
    NimBLEAdvertisementData adv, rsp;
    adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    adv.setCompleteServices(NimBLEUUID(BLEJSON_SVC_UUID));
    rsp.setName(currentAdvName.substr(0, 29));
    NimBLEAdvertising* a = NimBLEDevice::getAdvertising();
    uint16_t mn = fast ? BLEJSON_ADV_ITVL_FAST_MIN : BLEJSON_ADV_ITVL_SLOW_MIN;
    uint16_t mx = fast ? BLEJSON_ADV_ITVL_FAST_MAX : BLEJSON_ADV_ITVL_SLOW_MAX;
    a->setMinInterval(mn);
    a->setMaxInterval(mx);
    a->enableScanResponse(true);
    bool okAdv = a->setAdvertisementData(adv);
    bool okRsp = a->setScanResponseData(rsp);
    Serial.printf("[ble_json] adv interval %u-%u (%.0f-%.0f ms), set_data %d, set_rsp %d; ",
                  mn, mx, mn * 0.625, mx * 0.625, (int)okAdv, (int)okRsp);
    logAdvBytes("adv", adv.getPayload());
    Serial.print("; ");
    logAdvBytes("scan rsp", rsp.getPayload());
    Serial.printf("; name '%s' is in the scan response (128-bit service UUID + flags are in the adv PDU, %u/31 B)\n",
                  currentAdvName.c_str(), (unsigned)adv.getPayload().size());
  }

  void stopBle() {
    if (!running) return;
    NimBLEDevice::getAdvertising()->stop();
    uint16_t c = core.conn.load();
    if (c != BLE_HS_CONN_HANDLE_NONE && server) server->disconnect(c);
    NimBLEDevice::deinit(true);   // joins the host task; no callbacks after this returns
    server = nullptr; txChar = nullptr; infoChar = nullptr;
    core.resetAll();
    running = false;
  }

  // compact, always < 512 B so a plain (long) read works on every client
  void updateInfoChar() {
    if (!infoChar) return;
    char buf[256];
    snprintf(buf, sizeof(buf),
      "{\"pv\":%d,\"name\":\"%s\",\"ver\":\"%s\",\"leds\":%u,\"mac\":\"%s\",\"maxrx\":%u,\"maxtx\":%u}",
      BLEJSON_PROTO, serverDescription, versionString, (unsigned)strip.getLengthPhysical(), escapedMac.c_str(),
      (unsigned)BLEJSON_MAX_RX, (unsigned)BLEJSON_MAX_TX);
    infoChar->setValue(buf);
  }

  // ================= host-task side: reassembly =================
  void onWrite(NimBLECharacteristic* c, NimBLEConnInfo& ci) override {
    NimBLEAttValue v = c->getValue();
    core.onWrite(v.data(), v.size(), millis());
  }

  void onSubscribe(NimBLECharacteristic* c, NimBLEConnInfo& ci, uint16_t subValue) override {
    if (c == txChar) { core.subscribed = (subValue & 0x0001) != 0; if (core.subscribed) core.changeFlag = true; }
  }

  void onConnect(NimBLEServer* s, NimBLEConnInfo& ci) override {
    core.resetLinkHost();
    core.conn = ci.getConnHandle();
    core.mtu = ci.getMTU();
    // ask for a 15-30 ms interval while connected (snappy UI); the phone has the final say
    s->updateConnParams(ci.getConnHandle(), 12, 24, 0, 400);
  }

  void onDisconnect(NimBLEServer* s, NimBLEConnInfo& ci, int reason) override {
    core.conn = BLE_HS_CONN_HANDLE_NONE; core.mtu = 23;
    core.resetLinkHost();   // half-received request, queued reply and pending push all belong to the dead link
    // the library restarts advertising (advertiseOnDisconnect); loop() double-checks and restarts it if not
  }

  void onMTUChange(uint16_t m, NimBLEConnInfo& ci) override { core.mtu = m; }

  // ================= main-task side =================
  // serialize pDoc (lock held) into tx
  void queueDoc(const char* rid) {
    if (rid && *rid) (*pDoc)["rid"] = rid;
    size_t len = measureJson(*pDoc);
    if (len > BLEJSON_MAX_TX) { core.queueError(BJE_TOOBIG, rid); return; }
    std::string body; body.resize(len + 1);
    body.resize(serializeJson(*pDoc, &body[0], len + 1));
    core.queueTx(body.data(), body.size());
  }

  bool notifyChunk(const uint8_t* d, size_t n, uint16_t c) { return txChar && txChar->notify(d, n, c); }

  // True GAP state, never a stored "we called start()" flag. NimBLE's isAdvertising() is ble_gap_adv_active().
  bool gapAdvertising() {
    NimBLEAdvertising* a = NimBLEDevice::getAdvertising();
    return a && a->isAdvertising();
  }

  // stop then start so a stale host "active" flag cannot make start() a no-op
  bool bounceAdvertising(const char* why) {
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    if (!adv) return false;
    adv->stop();
    bool ok = adv->start();
    lastBounce = millis();
    Serial.printf("[ble_json] advertising bounce (%s) -> %d, gap_active %d\n",
                  why, (int)ok, (int)gapAdvertising());
    return ok;
  }

  // stack health: restart advertising if GAP says it stopped, bounce only on a Wi-Fi radio event or mode change (rate-limited)
  // after a Wi-Fi mode change, restart the BLE stack if the mbuf pool stays depleted
  void watchdog() {
    const uint32_t now = millis();
    const bool connected = core.conn.load() != BLE_HS_CONN_HANDLE_NONE;
    const bool gapActive = gapAdvertising();

    bool wantBounce = false;
    wifi_mode_t mode = WiFi.getMode();
    if (mode != lastWifiMode) { lastWifiMode = mode; wantBounce = true; }
    if (blejsonRadioEvent.exchange(false)) wantBounce = true;

    BleJsonAdvAction act = blejsonAdvWatch(connected, gapActive, now, notConnAdvOffSince, wantBounce, lastBounce);
    if (act == BleJsonAdvAction::Start) {
      advRestarts++;
      bool ok = bounceAdvertising("gap not active");
      notConnAdvOffSince = ok ? 0 : now - BLEJSON_ADV_WATCH_MS + 500;
      if (!ok && advRestarts % 6 == 0) { restartBle("advertising will not start"); return; }
    } else if (act == BleJsonAdvAction::Bounce) {
      advBounces++;
      bounceAdvertising(wantBounce ? "wifi radio" : "rate-limited reason");
    }

    // after 30 s, drop to a slower interval (one bounce) and give coex back to balance
    if (fastAdv && bleStartedAt && now - bleStartedAt >= BLEJSON_ADV_FAST_MS) {
      fastAdv = false;
      configureAdvertising(false);
      if (!connected) { advBounces++; bounceAdvertising("slow interval"); }
      esp_coex_preference_set(ESP_COEX_PREFER_BALANCE);
    }

    // idle (nothing queued, nothing sent for a while) yet blocks are not back in the pool: they leaked
    const int fr = os_msys_num_free();
    if (fr < core.msysMinFree) core.msysMinFree = fr;
    if (core.tx.empty() && now - core.lastTxActivity > 1000 && fr < msysBase - 2) {
      if (!msysLowSince) msysLowSince = now;
      else if (now - msysLowSince > BLEJSON_WATCHDOG_MS) { restartBle("msys depleted while idle"); return; }
    } else msysLowSince = 0;
  }

  void restartBle(const char* why) {
    Serial.printf("[ble_json] restarting BLE stack: %s (msys free %d/%d, notify ok %u fail %u)\n",
                  why, os_msys_num_free(), msysTotal, (unsigned)core.notifyOk, (unsigned)core.notifyFail);
    bleRestarts++;
    stopBle();            // loop() starts it again on the next pass
  }

  // handle one complete request (main task). Returns false if it must be retried later.
  bool handleRequest(const std::string& msg) {
    if (!requestJSONBufferLock(BLEJSON_LOCK_ID)) return false;   // web/WS holds the buffer: retry next loop
    pDoc->clear();
    DeserializationError err = deserializeJson(*pDoc, msg.data(), msg.size());
    JsonObject root = pDoc->as<JsonObject>();
    if (err || root.isNull()) { releaseJSONBufferLock(); core.queueError(BJE_JSON, nullptr); return true; }

    char rid[33] = "";
    if (root["rid"].is<const char*>()) strlcpy(rid, root["rid"], sizeof(rid));
    else if (root["rid"].is<int>()) snprintf(rid, sizeof(rid), "%d", root["rid"].as<int>());
    char rq[8] = "";
    if (root["rq"].is<const char*>()) strlcpy(rq, root["rq"], sizeof(rq));
    root.remove("rid"); root.remove("rq");

    bool verbose = false;
    nameRejected = false;
    if (root.size() > 0) {
      // same path as HTTP POST /json/state: deserializeState() applies the change and itself calls
      // stateUpdated() when something changed, which in turn notifies WS clients and usermods.
      verbose = deserializeState(root, CALL_MODE_DIRECT_CHANGE);
    }
    if (!rq[0] && verbose) strcpy(rq, "state");

    if (nameRejected) {   // invalid {"ble":{"name":...}}: report it instead of {"success":true}
      nameRejected = false;
      errorFlag = ERR_NONE;
      releaseJSONBufferLock(); core.queueError(BJE_JSON, rid); return true;
    }

    pDoc->clear();
    if (!rq[0]) {
      (*pDoc)["success"] = true;
    } else if (!strcmp(rq, "state")) {
      JsonObject s = pDoc->createNestedObject("state"); serializeState(s); core.stateDirty = false;
    } else if (!strcmp(rq, "info")) {
      JsonObject i = pDoc->createNestedObject("info"); serializeInfo(i);
    } else if (!strcmp(rq, "si")) {
      JsonObject s = pDoc->createNestedObject("state"); serializeState(s); core.stateDirty = false;
      JsonObject i = pDoc->createNestedObject("info"); serializeInfo(i);
    } else if (!strcmp(rq, "eff")) {
      JsonArray a = pDoc->createNestedArray("effects"); serializeModeNames(a);
    } else if (!strcmp(rq, "pal")) {
      (*pDoc)["palettes"] = serialized((const __FlashStringHelper*)JSON_palette_names);
    } else {
      releaseJSONBufferLock(); core.queueError(BJE_NOTIMPL, rid); return true;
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
    core.stateDirty = false;
  }

  void keepModemSleep() {
    // ESP-IDF requires Wi-Fi modem sleep while Bluetooth runs (coexistence). WLED's "disable Wi-Fi sleep"
    // option would ask for WIFI_PS_NONE, so we override it at runtime while BLE is enabled (not saved).
    if (noWifiSleep) { noWifiSleep = false; if (WiFi.getMode() & WIFI_MODE_STA) WiFi.setSleep(true); }
  }

 public:
  void setup() override {
    core.lock = xSemaphoreCreateMutex();
    if (!core.lock) enabled = false;
    WiFi.onEvent(blejsonOnWifi);
  }

  void loop() override {
    if (!core.lock) return;
    const bool want = enabled && !pausedForUpdate;
    // Defer the first start until the AP/STA radio is actually up (see blejsonWifiReady).
    if (want && !running && blejsonWifiReady(pendantWifiOff, lastReconnectAttempt, blejsonRadioAt.load(), millis())) {
      keepModemSleep(); startBle();
    }
    else if (!want && running) stopBle();
    if (!running) return;
    keepModemSleep();

    // name changed in WLED settings or usermod config: refresh advertising without a restart
    if (currentAdvName != nameToAdvertise() && nameToAdvertise()[0]) {
      currentAdvName = nameToAdvertise();
      NimBLEDevice::setDeviceName(currentAdvName);
      bool adv = NimBLEDevice::getAdvertising()->isAdvertising();
      if (adv) NimBLEDevice::getAdvertising()->stop();
      configureAdvertising(fastAdv);
      if (adv) NimBLEDevice::getAdvertising()->start();
      updateInfoChar();
    }

    core.consumeLinkReset();
    watchdog();
    if (!running) return;
    // protocol engine: flush tx, report errors, run a complete request, push state changes (ble_json_core.h)
    core.step(millis(),
              [this](const std::string& req) { return handleRequest(req); },
              [this](const uint8_t* d, size_t n, uint16_t c) { return notifyChunk(d, n, c); },
              []() { return os_msys_num_free(); },
              [this]() { pushState(); });
  }

  // may be called from the async web server task, so only raise an atomic flag here
  void onStateChange(uint8_t mode) override { if (running) core.changeFlag = true; }

  void onUpdateBegin(bool begin) override { pausedForUpdate = begin; if (begin) stopBle(); }

  // ---- JSON state: {"ble":{"on":true}} toggles BLE at runtime (not saved; use usermod settings to persist)
  void addToJsonState(JsonObject& root) override {
    JsonObject b = root.createNestedObject(F("ble"));
    b["on"] = enabled;
    b[F("conn")] = core.conn.load() != BLE_HS_CONN_HANDLE_NONE;
    b[FPSTR(_advName)] = nameToAdvertise();   // effective advertised name (custom, or WLED's server description)
  }
  void readFromJsonState(JsonObject& root) override {
    JsonObject b = root[F("ble")];
    if (b.isNull()) return;
    if (b["on"].is<bool>()) enabled = b["on"];
    else if (b["on"].is<const char*>() && b["on"].as<const char*>()[0] == 't') enabled = !enabled;
    if (!b["name"].isNull()) applyNameFromJson(b["name"]);
  }

  void addToJsonInfo(JsonObject& root) override {
    JsonObject user = root["u"];
    if (user.isNull()) user = root.createNestedObject("u");
    JsonArray a = user.createNestedArray(FPSTR(_name));
    if (!running) { a.add(F("off")); return; }
    if (core.conn.load() != BLE_HS_CONN_HANDLE_NONE) { a.add(F("connected, MTU ")); a.add(core.mtu.load()); }
    else if (gapAdvertising()) a.add(F("advertising"));
    else a.add(F("idle"));
    JsonArray h = user.createNestedArray(F("BLE heap use"));
    h.add((int)heapBefore - (int)heapAfter); h.add(F(" B"));
    JsonArray m = user.createNestedArray(F("BLE msys free"));
    m.add(os_msys_num_free()); m.add(F("/")); m.add(msysTotal); m.add(F(" (min ")); m.add(core.msysMinFree); m.add(F(")"));
    JsonArray t = user.createNestedArray(F("BLE tx ok/fail"));
    t.add(core.notifyOk); t.add(F("/")); t.add(core.notifyFail);
    JsonArray r = user.createNestedArray(F("BLE restarts"));
    r.add(bleRestarts); r.add(F(" stack, ")); r.add(advRestarts); r.add(F(" adv, ")); r.add(advBounces); r.add(F(" bounce"));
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
