#include "wled.h"
#include "pendant_wifi_policy.h"
#if defined(ARDUINO_ARCH_ESP32) && defined(PENDANT_WIFI_BOOT_OFF)
#include "esp_coexist.h"
#endif

// Butterfly pendant: Wi-Fi on/off toggle (saves ~90 mA: the AP/STA radio is the biggest load with LEDs dark).
//  - State is kept in NVS (namespace "pendant", key "wifi_off"), outside LittleFS/cfg.json, so it survives
//    config saves, LittleFS re-flashes and OTA of this app. A full flash erase resets it to "Wi-Fi on".
//  - While off, handleConnection() and initAP() do nothing, so WLED can never re-open the AP behind our back.
//  - Escape: hold the button while powering up -> Wi-Fi forced on (and saved as on).
//    Other ways back: same button hold (2-5 s) again, or USB serial JSON {"wifi_off":false}.
#ifdef ARDUINO_ARCH_ESP32
#include <Preferences.h>

bool pendantWifiOff = false;

static const char PW_NS[]  = "pendant";
static const char PW_KEY[] = "wifi_off";

#ifdef PENDANT_WIFI_BOOT_OFF
static uint16_t s_autoOffMin = PENDANT_WIFI_AUTOFF_MIN_DEFAULT;
static bool s_activityPulse = false;   // STA HTTP or WebSocket seen since the last policy sample
static bool s_openApOnConnect = false; // user just turned Wi-Fi on: also open the AP
static PendantWifiIdle s_idle;

static void pendantCoex(bool wifiOff) {
  esp_err_t rc = esp_coex_preference_set(wifiOff ? ESP_COEX_PREFER_BT : ESP_COEX_PREFER_BALANCE);
  Serial.printf("[pendant] coex %s rc=%d\n", wifiOff ? "prefer_bt" : "balance", (int)rc);
}
#endif

// one-shot LED feedback, drawn as an overlay so the running effect/preset/mode are never touched
static uint32_t s_flashColor = 0;
static unsigned long s_flashUntil = 0;
static bool s_flashActive = false;

static void pendantWifiSave(bool off)
{
  Preferences p;
  if (!p.begin(PW_NS, false)) return;
  if (p.getBool(PW_KEY, false) != off) p.putBool(PW_KEY, off);
  p.end();
}

void pendantWifiBootInit()
{
#ifdef PENDANT_WIFI_BOOT_OFF
  // blejson builds always boot with the radio off. A saved "Wi-Fi on" must not start the AP.
  // The 2-5 s button hold, or {"wifi":{"on":true}}, turns it on after boot.
  pendantWifiOff = true;
  pendantWifiSave(true);
  s_idle = PendantWifiIdle();
  Serial.printf("[pendant] boot Wi-Fi off (auto-off %u min, 0 = never)\n", (unsigned)s_autoOffMin);
  return;
#endif
  Preferences p;
  bool off = false;
  if (p.begin(PW_NS, false)) { off = p.getBool(PW_KEY, false); p.end(); }

  // Escape hatch: button held at power-up forces Wi-Fi on.
  int pin = -1;
#ifdef BTNPIN
  pin = BTNPIN;
#endif
  if (!buttons.empty() && buttons[0].pin >= 0) pin = buttons[0].pin;
  if (off && pin >= 0) {
    pinMode(pin, INPUT_PULLUP);
    delay(5);
    if (digitalRead(pin) == LOW) {
      delay(40);                                // debounce
      if (digitalRead(pin) == LOW) {
        off = false;
        pendantWifiSave(false);
      }
    }
  }
  pendantWifiOff = off;
}

// Radio fully down: STA + AP stopped, esp_wifi stopped and de-initialised (WiFi.mode(WIFI_OFF)), ESP-NOW stopped.
static void pendantRadioDown()
{
#ifndef WLED_DISABLE_ESPNOW
  if (statusESPNow == ESP_NOW_STATE_ON) {
    quickEspNow.stop();
    statusESPNow = ESP_NOW_STATE_UNINIT;
  }
#endif
  dnsServer.stop();
#ifndef WLED_DISABLE_MQTT
  if (mqtt && mqtt->connected()) mqtt->disconnect();
#endif
  if (apActive || interfacesInited) {
    #ifndef WLED_DISABLE_MDNS
    MDNS.end();
    #endif
  }
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  apActive = false;
  interfacesInited = false;
  wasConnected = false;
  forceReconnect = false;
}

void pendantWifiSet(bool off)
{
  if (off == pendantWifiOff) return;
#ifdef PENDANT_WIFI_BOOT_OFF
  s_idle = PendantWifiIdle();
  s_activityPulse = false;
  pendantCoex(off);   // prefer BT before the radio drops; balance before it comes up
#endif
  if (off) {
    pendantWifiOff = true;
    pendantWifiSave(true);
    pendantRadioDown();
  } else {
    pendantWifiOff = false;
    pendantWifiSave(false);
#ifdef PENDANT_WIFI_BOOT_OFF
    s_openApOnConnect = true;   // initConnection() opens Butterfly-WLED AP as well as STA
#endif
    // STA scan plus a forced reconnect. handleConnection() calls initConnection().
    WiFi.mode(WIFI_STA);
    findWiFi(true);
    forceReconnect = true;
    lastReconnectAttempt = 0;
  }
}

#ifdef PENDANT_WIFI_BOOT_OFF
void pendantWifiNoteActivity() { s_activityPulse = true; }

void pendantWifiSetAutoOffMin(uint16_t minutes) { s_autoOffMin = minutes; }

bool pendantWifiOpenApOnConnect()
{
  if (!s_openApOnConnect) return false;
  s_openApOnConnect = false;
  return true;
}

void pendantWifiPolicyLoop()
{
  unsigned stac = 0;
  if (!pendantWifiOff && apActive) {
    wifi_sta_list_t stationList;
    if (esp_wifi_ap_get_sta_list(&stationList) == ESP_OK) stac = stationList.num;
  }
  bool client = stac > 0 || s_activityPulse;
  s_activityPulse = false;
  if (!pendantWifiIdleTick(!pendantWifiOff, client, millis(), s_idle, pendantWifiAutoOffMs(s_autoOffMin))) return;
  Serial.printf("[pendant] Wi-Fi off: no AP station and no HTTP/WS for %u min\n", (unsigned)s_autoOffMin);
  pendantWifiSet(true);
  pendantWifiFeedback();
}
#else
void pendantWifiNoteActivity() {}
void pendantWifiSetAutoOffMin(uint16_t) {}
bool pendantWifiOpenApOnConnect() { return false; }
void pendantWifiPolicyLoop() {}
#endif

void pendantFlash(uint32_t color, uint16_t ms)
{
  if (offMode || strip.getBrightness() == 0) return;   // LED rail is cut while "off"; nothing to show
  s_flashColor = color;
  s_flashUntil = millis() + ms;
  s_flashActive = true;
  strip.trigger();
}

void pendantWifiFeedback()
{
  // blue = Wi-Fi on, amber = Wi-Fi off, ~300 ms
  pendantFlash(pendantWifiOff ? RGBW32(255, 70, 0, 0) : RGBW32(0, 0, 255, 0), 300);
}

// call from a usermod loop(): keeps frames coming while the flash lasts and redraws the effect afterwards
void pendantFlashLoop()
{
  if (!s_flashActive) return;
  if ((long)(millis() - s_flashUntil) >= 0) {
    s_flashActive = false;
  }
  strip.trigger();
}

// call from a usermod handleOverlayDraw()
void pendantFlashOverlay()
{
  if (s_flashActive) strip.fill(s_flashColor);
}

#else  // non-ESP32 builds: feature absent
bool pendantWifiOff = false;
void pendantWifiBootInit() {}
void pendantWifiSet(bool) {}
void pendantFlash(uint32_t, uint16_t) {}
void pendantWifiFeedback() {}
void pendantFlashLoop() {}
void pendantFlashOverlay() {}
void pendantWifiNoteActivity() {}
void pendantWifiSetAutoOffMin(uint16_t) {}
bool pendantWifiOpenApOnConnect() { return false; }
void pendantWifiPolicyLoop() {}
#endif
