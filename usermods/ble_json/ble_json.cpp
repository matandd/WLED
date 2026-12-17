// ble_json: WLED JSON API over Bluetooth LE (NimBLE), self-contained usermod.
// Written from scratch for the butterfly pendant (WLED 16.0.1, ESP32-C3). No WLED core edits.
// Protocol: see readme.md in this folder.
//
// Threading: NimBLE callbacks run on the NimBLE host task. They only reassemble chunks and
// hand a complete message to loop() through a mutex-protected slot. All WLED state access
// (pDoc, deserializeState, serializeState, ...) happens in loop() on WLED's main task while
// holding the WLED JSON buffer lock.

#include "wled.h"
#include "settings_args.h"
#include "pendant_wifi_policy.h"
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
#define BLEJSON_PROTO          2
#define BLEJSON_FILE_MAX       65536
#define BLEJSON_LOCK_ID        40    // owner id for requestJSONBufferLock (debug only)
#define BLEJSON_WATCHDOG_MS    4000  // msys still depleted this long after tx went idle: restart the BLE stack

// "WLED BLE JSON" service: 6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10
#define BLEJSON_SVC_UUID  "6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10"
#define BLEJSON_RX_UUID   "6f0e0002-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // write / write-without-response
#define BLEJSON_TX_UUID   "6f0e0003-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // notify
#define BLEJSON_INFO_UUID "6f0e0004-a3c4-4b8e-9d3e-1d7a5e0c2b10"  // read (compact device info)

// defined in wled00/json.cpp but not declared in fcn_declare.h
void serializePalettes(JsonObject root, int page);
void serializeNodes(JsonObject root);
void serializeNetworks(JsonObject root);

namespace {
// Collects Print output from getSettingsJS() into one buffer.
class BleJsonPrint : public Print {
 public:
  explicit BleJsonPrint(std::string& s) : _s(s) {}
  size_t write(uint8_t c) override { _s.push_back((char)c); return 1; }
  size_t write(const uint8_t* buf, size_t n) override { _s.append((const char*)buf, n); return n; }
 private:
  std::string& _s;
};
}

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
  uint16_t wifiOffMin = PENDANT_WIFI_AUTOFF_MIN_DEFAULT;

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
    int coex = (int)esp_coex_preference_set(pendantWifiOff ? ESP_COEX_PREFER_BT : ESP_COEX_PREFER_BALANCE);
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
    char buf[384];
    snprintf(buf, sizeof(buf),
      "{\"pv\":%d,\"name\":\"%s\",\"ver\":\"%s\",\"leds\":%u,\"mac\":\"%s\",\"maxrx\":%u,\"maxtx\":%u,"
      "\"feat\":[\"http\",\"si-push\",\"fxdata\",\"palx\",\"nodes\",\"cfg\",\"pins\",\"net\"]}",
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
  // AI: below section was generated by an AI
  // One paged body in flight. Pages are written into the core's fixed TX slot; nothing else is queued.
  enum StreamSrc : uint8_t { SrcNone = 0, SrcFile = 1, SrcMem = 2, SrcDoc = 3 };
  StreamSrc streamSrc = SrcNone;
  File streamFile;
  const uint8_t* streamMem = nullptr;
  size_t streamOff = 0, streamTotal = 0;
  int streamSt = 200;
  char streamRid[33] = "";
  char streamCt[40] = "";
  bool streamHoldLock = false;

  static size_t streamRead(void* ctx, size_t off, uint8_t* dst, size_t n) {
    BleJsonUsermod* self = static_cast<BleJsonUsermod*>(ctx);
    if (self->streamSrc == SrcFile) {
      if (!self->streamFile.seek(off)) return 0;
      int r = self->streamFile.read(dst, n);
      return r > 0 ? (size_t)r : 0;
    }
    if (self->streamSrc == SrcMem) {
      if (!self->streamMem || off >= self->streamTotal) return 0;
      if (off + n > self->streamTotal) n = self->streamTotal - off;
      memcpy(dst, self->streamMem + off, n);
      return n;
    }
    if (self->streamSrc == SrcDoc) {
      struct Win : public Print {
        size_t skip, need, got; uint8_t* dst;
        size_t write(uint8_t c) override {
          if (skip) { --skip; return 1; }
          if (got < need) dst[got++] = c;
          return 1;
        }
        size_t write(const uint8_t* b, size_t len) override {
          for (size_t i = 0; i < len; i++) write(b[i]);
          return len;
        }
      } win;
      win.skip = off; win.need = n; win.got = 0; win.dst = dst;
      serializeJson(*pDoc, win);
      return win.got;
    }
    return 0;
  }

  void endStream() {
    if (streamSrc == SrcFile) streamFile.close();
    bool release = streamHoldLock;
    streamSrc = SrcNone;
    streamMem = nullptr;
    streamHoldLock = false;
    streamOff = streamTotal = 0;
    if (core.pullCtx == this) { core.pullMore = nullptr; core.onDrop = nullptr; core.pullCtx = nullptr; }
    if (release) releaseJSONBufferLock();
  }

  static void dropStreamThunk(void* ctx) { static_cast<BleJsonUsermod*>(ctx)->endStream(); }

  bool pullStream() {
    if (streamSrc == SrcNone) return false;
    if (streamOff >= streamTotal) { endStream(); return false; }
    size_t n = blejsonWriteB64Page(core.txBody(), BLEJSON_MAX_TX, streamRid, streamSt, streamCt,
                                   &streamOff, streamTotal, streamRead, this);
    if (!n) {
      char rid[33]; strlcpy(rid, streamRid, sizeof(rid));
      endStream();
      core.queueError(BJE_NOBUF, rid);
      return false;
    }
    return core.commitTx(n);
  }

  static bool pullStreamThunk(void* ctx) { return static_cast<BleJsonUsermod*>(ctx)->pullStream(); }

  // false = could not start (error already queued). Large bodies are pulled one page at a time.
  bool beginStream(StreamSrc src, size_t total, const char* rid, int st, const char* ct, bool holdLock) {
    if (core.pullMore || streamSrc != SrcNone) { core.queueError(BJE_BUSY, rid); return false; }
    if (core.txActive()) { core.queueError(BJE_BUSY, rid); return false; }
    streamSrc = src;
    streamOff = 0;
    streamTotal = total;
    streamSt = st;
    streamHoldLock = holdLock;
    strlcpy(streamRid, rid ? rid : "", sizeof(streamRid));
    strlcpy(streamCt, ct ? ct : "", sizeof(streamCt));
    core.pullMore = pullStreamThunk;
    core.onDrop = dropStreamThunk;
    core.pullCtx = this;
    if (!pullStream()) return false;
    return true;
  }

  void queueText(const char* rid, int st, const char* ct, const char* text) {
    const uint8_t* body = reinterpret_cast<const uint8_t*>(text ? text : "");
    size_t len = text ? strlen(text) : 0;
    if (core.pullMore || streamSrc != SrcNone) { core.queueError(BJE_BUSY, rid); return; }
    if (blejsonCanInline(len)) {
      size_t n = blejsonWriteTextReply(core.txBody(), BLEJSON_MAX_TX, rid, st, ct, body, len);
      if (!n || !core.commitTx(n)) core.queueError(BJE_NOBUF, rid);
      return;
    }
    static uint8_t hold[2048];
    if (len > sizeof(hold)) { core.queueError(BJE_TOOBIG, rid); return; }
    memcpy(hold, body, len);
    streamMem = hold;
    beginStream(SrcMem, len, rid, st, ct, false);
  }

  void queueTunnelText(const char* rid, int st, const char* ct, const char* text) { queueText(rid, st, ct, text); }

  static const char* ctForPath(const char* path) {
    const char* dot = strrchr(path, '.');
    if (!dot) return "application/octet-stream";
    if (!strcmp(dot, ".json")) return "application/json";
    if (!strcmp(dot, ".js")) return "text/javascript";
    if (!strcmp(dot, ".css")) return "text/css";
    if (!strcmp(dot, ".htm") || !strcmp(dot, ".html")) return "text/html";
    if (!strcmp(dot, ".txt")) return "text/plain";
    return "application/octet-stream";
  }

  // Same words as serveMessage()'s settings-saved page, as one small HTML document.
  static void htmlMessage(std::string& out, const char* head, const char* sub, int opt) {
    out.assign("<!DOCTYPE html><html><head><meta name=viewport content=\"width=device-width\"><title>WLED Message</title>"
               "<script>function B(){window.history.back()}function RS(){window.location=\"../settings\"}"
               "function RP(){top.location.href=\"../\"}</script></head><body><h2>");
    out += head ? head : "";
    out += "</h2>";
    out += sub ? sub : "";
    char b[72];
    if (opt < 60) snprintf(b, sizeof(b), "<script>setTimeout(RS,%d)</script>", opt * 1000);
    else if (opt >= 120 && opt < 180) snprintf(b, sizeof(b), "<script>setTimeout(RP,%d)</script>", (opt - 120) * 1000);
    else if (opt == 254) snprintf(b, sizeof(b), "<br><br><button type=\"button\" class=\"bt\" onclick=\"B()\">Back</button>");
    else b[0] = 0;
    if (b[0]) out += b;
    out += "</body></html>";
  }

  // /json/fxdata is a bare JSON array of the text after '@' in each mode's data string.
  // Fills the already-locked JSON document (fixed pool) instead of a growing string.
  void buildFxData() {
    JsonArray a = pDoc->to<JsonArray>();
    char line[256];
    for (size_t i = 0; i < strip.getModeCount(); i++) {
      strncpy_P(line, strip.getModeData(i), sizeof(line) - 1);
      line[sizeof(line) - 1] = 0;
      if (!line[0]) continue;
      const char* at = strchr(line, '@');
      a.add(at ? at + 1 : "");
    }
  }

  bool handleFile(const char* rid, const char* path) {
    if (core.pullMore || streamSrc != SrcNone) { core.queueError(BJE_BUSY, rid); return true; }
    File f = WLED_FS.open(path, "r");
    if (!f) { queueText(rid, 404, "text/plain", "Not found."); return true; }
    size_t sz = f.size();
    if (sz > BLEJSON_FILE_MAX) { f.close(); queueText(rid, 413, "text/plain", "File is too large."); return true; }
    if (sz == 0) { f.close(); queueText(rid, 200, ctForPath(path), ""); return true; }
    if (blejsonCanInline(sz)) {
      uint8_t buf[2048];
      size_t got = f.read(buf, sz);
      f.close();
      size_t n = blejsonWriteTextReply(core.txBody(), BLEJSON_MAX_TX, rid, 200, ctForPath(path), buf, got);
      if (!n || !core.commitTx(n)) core.queueError(BJE_NOBUF, rid);
      return true;
    }
    streamFile = f;
    beginStream(SrcFile, sz, rid, 200, ctForPath(path), false);
    return true;
  }

  bool handleSjs(const char* rid, int page) {
    if (page < 0 || page > SUBPAGE_LAST) {
      queueTunnelText(rid, 501, "text/javascript", "alert('Settings for this request are not implemented.');");
      return true;
    }
    if (page > 0 && !correctPIN && strlen(settingsPIN) > 0) {
      queueTunnelText(rid, 401, "text/javascript", "alert('PIN incorrect.');");
      return true;
    }
    static char js[4096];
    size_t used = 0;
    auto put = [&](const char* s) {
      size_t n = strlen(s);
      if (used + n >= sizeof(js)) { used = sizeof(js); return; }
      memcpy(js + used, s, n); used += n;
    };
    put("function GetV(){var d=document;");
    struct Cap : public Print {
      char* b; size_t* u; size_t cap;
      size_t write(uint8_t c) override {
        if (*u + 1 >= cap) { *u = cap; return 1; }
        b[(*u)++] = (char)c; return 1;
      }
      size_t write(const uint8_t* d, size_t n) override { for (size_t i = 0; i < n; i++) write(d[i]); return n; }
    } cap;
    cap.b = js; cap.u = &used; cap.cap = sizeof(js);
    getSettingsJS((byte)page, cap);
    put("}");
    if (used >= sizeof(js)) { queueText(rid, 413, "text/plain", "Settings script is too large."); return true; }
    js[used] = 0;
    if (blejsonCanInline(used)) { queueText(rid, 200, "text/javascript", js); return true; }
    streamMem = reinterpret_cast<uint8_t*>(js);
    beginStream(SrcMem, used, rid, 200, "text/javascript", false);
    return true;
  }

  // false = JSON buffer was busy inside usermod settings; the caller retries the whole request.
  bool handleSettingsPost(const char* rid, int sub, const std::string& body) {
#ifndef WLED_ENABLE_DMX
    if (sub == SUBPAGE_DMX) { queueTunnelText(rid, 501, "text/plain", "DMX is not in this build."); return true; }
#endif
#ifdef WLED_DISABLE_2D
    if (sub == SUBPAGE_2D) { queueTunnelText(rid, 501, "text/plain", "2D is not in this build."); return true; }
#endif
    if (sub < 1 || sub > 10) { queueTunnelText(rid, 405, "text/plain", "This settings page has no save."); return true; }
    bool pinRequired = strlen(settingsPIN) > 0 && !correctPIN
        && sub > (WLED_WIFI_CONFIGURED ? SUBPAGE_MENU : SUBPAGE_WIFI) && sub < SUBPAGE_LOCK;
    if ((sub == SUBPAGE_WIFI && wifiLock && otaLock && !pinRequired)
        || (pinRequired && millis() - lastEditTime < PIN_RETRY_COOLDOWN)) {
      std::string html; htmlMessage(html, "Access Denied", "Please unlock settings using PIN code!", 254);
      queueTunnelText(rid, 401, "text/html", html.c_str());
      return true;
    }
    std::vector<std::pair<std::string, std::string>> fields;
    if (!blejsonParseForm(body.data(), body.size(), fields)) { core.queueError(BJE_JSON, rid); return true; }
    FormSettingsArgs args;
    for (const auto& f : fields) args.add(f.first.data(), f.first.size(), f.second.data(), f.second.size());
    handleSettingsSet(&args, pinRequired ? (byte)SUBPAGE_PINREQ : (byte)sub);
    if (args.deferred()) return false;
    if (args.hasMessage()) {
      std::string html; htmlMessage(html, args.messageHead().c_str(), args.messageSub().c_str(), args.messageOption());
      queueTunnelText(rid, args.messageCode(), "text/html", html.c_str());
      return true;
    }

    const char* head = "Settings saved.";
    const char* extra = "Redirecting...";
    int opt = 1;
    int st = 200;
    if (pinRequired) {
      head = correctPIN ? "PIN accepted" : "PIN rejected";
      st = correctPIN ? 200 : 401;
      opt = correctPIN ? 1 : 3;
    } else {
      switch (sub) {
        case SUBPAGE_WIFI: head = "WiFi settings saved."; extra = "Please connect to the new IP (if changed)"; break;
        case SUBPAGE_LEDS: head = "LED settings saved."; break;
        case SUBPAGE_UI:   head = "UI settings saved."; break;
        case SUBPAGE_SYNC: head = "Sync settings saved."; break;
        case SUBPAGE_TIME: head = "Time settings saved."; break;
        case SUBPAGE_SEC:  head = "Security settings saved."; if (doReboot) extra = "Rebooting, please wait ~10 seconds..."; break;
#ifdef WLED_ENABLE_DMX
        case SUBPAGE_DMX:  head = "DMX settings saved."; break;
#endif
        case SUBPAGE_UM:   head = "Usermods settings saved."; break;
#ifndef WLED_DISABLE_2D
        case SUBPAGE_2D:   head = "2D settings saved."; break;
#endif
        default: break;
      }
      if (sub == SUBPAGE_WIFI || ((sub == SUBPAGE_SEC || sub == SUBPAGE_UM) && doReboot)) opt = 129;
    }
    std::string html; htmlMessage(html, head, extra, opt);
    queueTunnelText(rid, st, "text/html", html.c_str());
    return true;
  }

  // JSON lock is NOT held. false = retry later.
  bool handleHttp(const char* rid, const std::string& method, const std::string& target, const std::string& body) {
    BleJsonRoute route;
    blejsonClassifyHttp(method.c_str(), target.c_str(), route);
    Serial.printf("[ble_json] http %s %s -> op %u st %d\n", method.c_str(), route.path[0] ? route.path : target.c_str(),
                  (unsigned)route.op, route.status);
    if (route.op == BJH_DENY) {
      const char* msg = route.status == 403 ? "Not available over Bluetooth. Send {\"wifi\":{\"on\":true}} to turn Wi-Fi on for OTA, the file editor, uploads and live preview." :
                        route.status == 400 ? "Use an rq value for /json documents." : "Not available.";
      queueTunnelText(rid, route.status ? route.status : 400, "text/plain", msg);
      return true;
    }
    if (route.op == BJH_RESET) {
      doReboot = true;
      std::string html; htmlMessage(html, "Rebooting now...", "Please wait ~10 seconds.", 131);
      queueTunnelText(rid, 200, "text/html", html.c_str());
      return true;
    }
    if (route.op == BJH_LOCK) {
      correctPIN = strlen(settingsPIN) == 0;
      std::string html; htmlMessage(html, strlen(settingsPIN) ? "Settings locked" : "No PIN set", "Redirecting...", 1);
      queueTunnelText(rid, 200, "text/html", html.c_str());
      return true;
    }
    if (route.op == BJH_SJS) return handleSjs(rid, route.jsPage);
    if (route.op == BJH_SETTINGS) return handleSettingsPost(rid, route.subPage, body);
    if (route.op == BJH_FILE) return handleFile(rid, route.path);
    queueTunnelText(rid, 500, "text/plain", "Not available.");
    return true;
  }
  // AI: end

  // serialize pDoc (lock held) into the fixed TX slot, or page it from the document.
  // Returns true when the caller must NOT release the JSON lock (stream owns it, or it was already released).
  bool queueDoc(const char* rid) {
    if (pDoc->overflowed()) { core.queueError(BJE_NOBUF, rid); return false; }
    if (rid && *rid) {
      if (pDoc->is<JsonArray>()) {
        // A bare array cannot carry rid. The one-request rule matches it.
      } else {
        (*pDoc)["rid"] = rid;
      }
    }
    size_t len = measureJson(*pDoc);
    if (len == 0 || len > 256u * 1024u) { core.queueError(BJE_TOOBIG, rid); return false; }
    if (len <= BLEJSON_MAX_TX) {
      size_t n = serializeJson(*pDoc, core.txBody(), BLEJSON_MAX_TX);
      if (!n || !core.commitTx(n)) core.queueError(BJE_NOBUF, rid);
      return false;
    }
    if (!beginStream(SrcDoc, len, rid, 200, "application/json", true)) return true;
    return true;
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
      // Wi-Fi off keeps Bluetooth preferred. Wi-Fi on shares the radio.
      esp_coex_preference_set(pendantWifiOff ? ESP_COEX_PREFER_BT : ESP_COEX_PREFER_BALANCE);
    }

    // idle (nothing queued, nothing sent for a while) yet blocks are not back in the pool: they leaked
    const int fr = os_msys_num_free();
    if (fr < core.msysMinFree) core.msysMinFree = fr;
    if (core.txIdle() && now - core.lastTxActivity > 1000 && fr < msysBase - 2) {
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
    if (!strcmp(rq, "http")) {
      std::string method = root["m"] | "";
      std::string target = root["p"] | "";
      std::string form;
      if (root["b"].is<const char*>()) form.assign(root["b"].as<const char*>());
      releaseJSONBufferLock();
      if (method.empty() || target.empty()) { core.queueError(BJE_JSON, rid); return true; }
      return handleHttp(rid, method, target, form);
    }
    int page = root["page"] | 0;
    root.remove("rid"); root.remove("rq"); root.remove("page");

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
    } else if (!strcmp(rq, "fxdata")) {
      buildFxData();
    } else if (!strcmp(rq, "palx")) {
      JsonObject o = pDoc->to<JsonObject>();
      serializePalettes(o, page);
    } else if (!strcmp(rq, "nodes")) {
      serializeNodes(pDoc->to<JsonObject>());
    } else if (!strcmp(rq, "cfg")) {
      serializeConfig(pDoc->to<JsonObject>());
    } else if (!strcmp(rq, "pins")) {
      serializePins(pDoc->to<JsonObject>());
    } else if (!strcmp(rq, "net")) {
      serializeNetworks(pDoc->to<JsonObject>());
    } else {
      releaseJSONBufferLock(); core.queueError(BJE_NOTIMPL, rid); return true;
    }
    if (!queueDoc(rid)) releaseJSONBufferLock();
    return true;
  }

  void pushState() {
    if (!requestJSONBufferLock(BLEJSON_LOCK_ID)) return;   // try again next loop
    pDoc->clear();
    JsonObject s = pDoc->createNestedObject("state");
    serializeState(s);
    JsonObject info = pDoc->createNestedObject("info");
    serializeInfo(info);
    if (!queueDoc(nullptr)) releaseJSONBufferLock();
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
    top[F("wifiAutoOffMin")] = wifiOffMin;
  }

  void appendConfigData() override {
    oappend(F("addInfo('BLE JSON:wifiAutoOffMin',1,'Minutes with no AP station and no HTTP/WS before Wi-Fi turns off. 0 = stay on.');"));
  }

  bool readFromConfig(JsonObject& root) override {
    JsonObject top = root[FPSTR(_name)];
    bool complete = !top.isNull();
    complete &= getJsonValue(top[FPSTR(_enabled)], enabled, (bool)BLEJSON_DEFAULT_ENABLED);
    const char* n = top[FPSTR(_advName)] | "";
    strlcpy(advName, n, sizeof(advName));
    complete &= !top[FPSTR(_advName)].isNull();
    complete &= getJsonValue(top[F("wifiAutoOffMin")], wifiOffMin, (uint16_t)PENDANT_WIFI_AUTOFF_MIN_DEFAULT);
    pendantWifiSetAutoOffMin(wifiOffMin);
    // runs during boot before Wi-Fi starts, so the modem-sleep override is in place before WiFi.setSleep()
    if (enabled) noWifiSleep = false;
    return complete;
  }

  uint16_t getId() override { return USERMOD_ID_UNSPECIFIED; }
};

static BleJsonUsermod bleJson;
REGISTER_USERMOD(bleJson);
