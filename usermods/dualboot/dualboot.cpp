#include "wled.h"

#ifdef ARDUINO_ARCH_ESP32
#include <esp_ota_ops.h>
#include <esp_partition.h>
#endif

// Dual-boot back to the butterfly firmware in ota_0.
// A 5-second hold on GPIO3 (button 0) switches; short and medium presses
// keep WLED's usual on/off and long-press actions; a double press steps
// to the next playlist. A 2-5 s hold (released before the 5 s switch) toggles Wi-Fi
// on/off (saved in NVS, see wled00/pendant_wifi.cpp). This also blocks WLED's
// 5 s "open AP" and 10 s LittleFS format on that button.

static volatile bool s_switchFw = false;

// Double-press on button 0 = next playlist: Calm (201) -> Sound (202) -> Wings (203) -> Calm.
// The next one is worked out from WLED's currentPlaylist, so it is correct after boot,
// after picking a preset in the UI (anything outside 201..203 goes to Calm) and when
// the lights were off. Presets are applied with CALL_MODE_BUTTON_PRESET like a button macro.
#ifndef DUALBOOT_PLAYLIST_FIRST
#define DUALBOOT_PLAYLIST_FIRST 201
#endif
#ifndef DUALBOOT_PLAYLIST_LAST
#define DUALBOOT_PLAYLIST_LAST 203
#endif
static volatile bool s_testDouble = false;   // serial/JSON test hooks: {"press_double":true} {"press_short":true}
static volatile bool s_testShort = false;
static volatile bool s_wifiToggleReq = false;   // set from button, JSON API or serial; acted on in loop()
static volatile int8_t s_wifiSetReq = -1;       // -1 none, 0 = Wi-Fi on, 1 = Wi-Fi off
#ifndef DUALBOOT_WIFI_HOLD_MS
#define DUALBOOT_WIFI_HOLD_MS 2000              // release between this and 5000 ms = Wi-Fi toggle
#endif
static const unsigned long DB_DOUBLE_MS = 350;

static void requestSwitchToButterfly()
{
  s_switchFw = true;
}

static void switchToButterfly()
{
#ifdef ARDUINO_ARCH_ESP32
  const esp_partition_t *ota0 = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  if (!ota0) {
    DEBUG_PRINTLN(F("DualBoot: ota_0 not found"));
    return;
  }
  esp_app_desc_t desc;
  if (esp_ota_get_partition_description(ota0, &desc) != ESP_OK) {
    DEBUG_PRINTLN(F("DualBoot: ota_0 has no valid app"));
    return;
  }
  if (esp_ota_set_boot_partition(ota0) != ESP_OK) {
    DEBUG_PRINTLN(F("DualBoot: set boot ota_0 failed"));
    return;
  }
  delay(150);
  ESP.restart();
#endif
}

class DualBootUsermod : public Usermod {
  private:
    bool holding = false;
    bool armed = false;
    bool pendingShort = false;   // a short press waiting to see if a second one follows
    unsigned long pendingAt = 0;
    unsigned long pressStart = 0;
    bool httpReady = false;
    bool cueShown = false;       // "release now to toggle Wi-Fi" tick already shown for this hold

    void ensureHttp()
    {
      if (httpReady) return;
      server.on("/switch-fw", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send(200, "text/plain", "Switching to Butterfly firmware...");
        requestSwitchToButterfly();
      });
      server.on("/switch-fw", HTTP_POST, [](AsyncWebServerRequest *request) {
        request->send(200, "text/plain", "Switching to Butterfly firmware...");
        requestSwitchToButterfly();
      });
      httpReady = true;
    }

  public:
    void setup() override
    {
#ifdef ARDUINO_ARCH_ESP32
      // Harmless if the shared bootloader has rollback disabled.
      const esp_partition_t *run = esp_ota_get_running_partition();
      esp_ota_img_states_t st;
      if (run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
      }
#endif
      ensureHttp();
    }

    void connected() override { ensureHttp(); }

    void loop() override
    {
      if (s_wifiSetReq >= 0 || s_wifiToggleReq) {
        bool off = (s_wifiSetReq >= 0) ? (s_wifiSetReq == 1) : !pendantWifiOff;
        s_wifiSetReq = -1;
        s_wifiToggleReq = false;
        if (off != pendantWifiOff) pendantWifiSet(off);
        pendantWifiFeedback();
      }
      pendantFlashLoop();
      if (s_testDouble) { s_testDouble = false; fireDouble(); }
      if (s_testShort)  { s_testShort = false;  shortPressAction(0); }
      if (!s_switchFw) return;
      s_switchFw = false;
      switchToButterfly();
    }

    void fireDouble()
    {
      int next = DUALBOOT_PLAYLIST_FIRST;
      if (currentPlaylist >= DUALBOOT_PLAYLIST_FIRST && currentPlaylist < DUALBOOT_PLAYLIST_LAST) next = currentPlaylist + 1;
      applyPreset((byte)next, CALL_MODE_BUTTON_PRESET);
    }

    // Consume button 0 so a long hold cannot factory-reset LittleFS.
    // Short press = on/off (after a 350 ms wait to rule out a double press),
    // double press = next playlist, 0.6 s+ = WLED long press, 5 s hold = switch firmware.
    bool handleButton(uint8_t b) override
    {
      if (b != 0) return false;
      unsigned long now = millis();
      if (isButtonPressed(0)) {
        if (!holding) {
          holding = true;
          armed = false;
          cueShown = false;
          pressStart = now;
          if (pendingShort && now - pendingAt > DB_DOUBLE_MS) {
            pendingShort = false;
            shortPressAction(0);
          }
        } else if (!armed && !cueShown && (now - pressStart >= DUALBOOT_WIFI_HOLD_MS)) {
          cueShown = true;       // short dim-white tick: release now (before 5 s) to toggle Wi-Fi
          pendantFlash(RGBW32(60, 60, 60, 0), 120);
        }
        if (!armed && (now - pressStart >= 5000)) {
          armed = true;
          pendingShort = false;
          requestSwitchToButterfly();
        }
        return true;
      }
      if (holding) {
        unsigned long dur = now - pressStart;
        holding = false;
        if (!armed) {
          if (dur > 50 && dur < 600) {
            if (pendingShort) {
              pendingShort = false;
              fireDouble();
            } else {
              pendingShort = true;
              pendingAt = now;
            }
          } else if (dur >= 600) {
            if (pendingShort) {
              pendingShort = false;
              shortPressAction(0);
            }
            if (dur >= DUALBOOT_WIFI_HOLD_MS) s_wifiToggleReq = true;   // 2-5 s hold = Wi-Fi on/off
            else longPressAction(0);                                    // 0.6-2 s hold unchanged
          }
        }
      }
      if (pendingShort && now - pendingAt > DB_DOUBLE_MS) {
        pendingShort = false;
        shortPressAction(0);
      }
      return true;
    }

    void handleOverlayDraw() override { pendantFlashOverlay(); }

    void addToJsonInfo(JsonObject& root) override
    {
      JsonObject user = root["u"];
      if (user.isNull()) user = root.createNestedObject("u");
      JsonArray arr = user.createNestedArray(F("DualBoot"));
      arr.add(F("Hold the button 5s, or open /switch-fw, to boot Butterfly FW. Hold 2-5 s = Wi-Fi off/on."));
    }

    void addToConfig(JsonObject& root) override
    {
      JsonObject top = root.createNestedObject(F("DualBoot"));
      top[F("switchToButterflyFW")] = false;
    }

    bool readFromConfig(JsonObject& root) override
    {
      JsonObject top = root[F("DualBoot")];
      if (top.isNull()) return false;
      if (top["switchToButterflyFW"] | false) requestSwitchToButterfly();
      return true;
    }

    void readFromJsonState(JsonObject& root) override
    {
      if (root["press_double"] | false) s_testDouble = true;
      if (root["press_short"] | false) s_testShort = true;
      // Wi-Fi switch via JSON / USB serial: {"wifi_off":true} {"wifi_off":false} {"wifi_toggle":true}
      if (root["wifi_toggle"] | false) s_wifiToggleReq = true;
      if (!root["wifi_off"].isNull()) s_wifiSetReq = (root["wifi_off"] | false) ? 1 : 0;
      if (root["boot_fw"] | false) requestSwitchToButterfly();
      if (root["switch_fw"] | false) requestSwitchToButterfly();
      if (root["boot_butterfly"] | false) requestSwitchToButterfly();
    }

    void appendConfigData() override
    {
      oappend(F("addInfo('DualBoot:switchToButterflyFW',1,'Turn on and Save to reboot into Butterfly firmware. A 5-second hold on the board button, or http://4.3.2.1/switch-fw, does the same.');"));
    }
};

static DualBootUsermod dualboot_usermod;
REGISTER_USERMOD(dualboot_usermod);
