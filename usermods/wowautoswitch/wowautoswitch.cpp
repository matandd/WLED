#include "wled.h"

// Mic-driven Calm vs Party auto-switcher for the butterfly pendant.
// AudioReactive um_data: [0] volumeSmth float, [2] fftResult byte[16], [3] samplePeak byte.

struct WowLook {
  uint8_t  id, fx, pal, sx, ix, c1, c2, c3, m12, si;
  uint16_t trMs;
  const char *name;
};

static const WowLook kLooks[] = {
  // Calm 1-5 (2.5 s fade)
  { 1, 114, 45,  96, 140, 0,   0,  0,  0, 0, 2500, "Calm Plasma" },
  { 2, 125, 11,  88, 160, 0,   0,  0,  0, 0, 2500, "Calm Soap" },
  { 3, 164, 13,  80,  64, 0,   0,  0,  0, 0, 2500, "Calm Drift" },
  { 4, 174, 50,  96, 128, 0,   0,  0,  0, 0, 2500, "Calm Aurora" },
  { 5, 167, 27,  90, 140, 0,   0, 16,  0, 0, 2500, "Calm Bursts" },
  // Party 11-16 (snappy)
  {11, 139, 11, 180, 200, 255, 64, 0,  0, 0,  400, "Party GEQ" },
  {12, 132,  6, 144, 160, 0,   0,  0,  2, 0,  400, "Party Gravimeter" },
  {13, 131, 35, 180, 160, 0,   0,  0,  2, 1,  400, "Party Matripix" },
  {14, 138,  8, 160, 180, 0,   0,  0,  3, 0,  400, "Party Freqmatrix" },
  {15, 165, 36, 170, 160, 0,   0,  0,  0, 0,  400, "Party Waverly" },
  {16, 148, 11, 160, 180, 0,   0,  0,  0, 0,  400, "Party Ripple" },
};
static const size_t kLookCount = sizeof(kLooks) / sizeof(kLooks[0]);

static const uint8_t kCalmIds[]  = {1, 2, 3, 4, 5};
static const uint8_t kPartyIds[] = {11, 12, 13, 14, 15, 16};
static const size_t  kCalmCount  = sizeof(kCalmIds)  / sizeof(kCalmIds[0]);
static const size_t  kPartyCount = sizeof(kPartyIds) / sizeof(kPartyIds[0]);

class WowAutoSwitch : public Usermod {
  public:
    enum Mode : uint8_t { MODE_CALM = 0, MODE_PARTY = 1, MODE_PAUSED = 2 };

  private:
    bool     enabled         = true;
    float    partyThreshold  = 24.0f;
    float    calmThreshold   = 12.0f;
    uint16_t calmHoldSec     = 30;
    uint16_t partyHoldSec    = 20;
    uint16_t cooldownSec     = 15;
    uint16_t manualPauseSec  = 300;

    Mode     mode            = MODE_CALM;
    uint8_t  lastPreset      = 0;
    uint8_t  lastFx          = 255;
    bool     started         = false;
    bool     audioReady      = false;

    float    volume          = 0.0f;
    float    volumeEma       = 0.0f;
    float    activity        = 0.0f;
    float    fftSum          = 0.0f;
    float    idleEma         = 0.0f;
    bool     havePeak        = false;
    bool     haveAudio       = false;

    uint32_t startMs         = 0;
    uint32_t lastCycleMs     = 0;
    uint32_t loudSinceMs     = 0;
    uint32_t quietSinceMs    = 0;
    uint32_t pauseUntilMs    = 0;
    uint32_t lastLogMs       = 0;
    uint32_t appliedMs       = 0;
    uint32_t ignoreStateUntil= 0;

    static const char _name[];
    static const char _enabled[];
    static const char _partyTh[];
    static const char _calmTh[];
    static const char _calmHold[];
    static const char _partyHold[];
    static const char _cooldown[];
    static const char _pause[];

    const char *modeName() const
    {
      if (mode == MODE_PARTY)  return "PARTY";
      if (mode == MODE_PAUSED) return "PAUSED";
      return "CALM";
    }

    const WowLook *findLook(uint8_t id) const
    {
      for (size_t i = 0; i < kLookCount; i++) if (kLooks[i].id == id) return &kLooks[i];
      return nullptr;
    }

    uint8_t pickFrom(const uint8_t *pool, size_t n, uint8_t avoid)
    {
      if (n == 1) return pool[0];
      uint8_t pick = pool[hw_random(n)];
      if (pick == avoid) pick = pool[hw_random(n)];
      if (pick == avoid) pick = pool[0] == avoid ? pool[1] : pool[0];
      return pick;
    }

    void logln(const String &s)
    {
      Serial.println(s);
    }

    void applyLook(uint8_t id, const char *reason)
    {
      const WowLook *L = findLook(id);
      if (!L) return;
      lastPreset = id;
      lastFx     = L->fx;
      lastCycleMs = millis();
      appliedMs   = lastCycleMs;
      ignoreStateUntil = lastCycleMs + 2500;

      applyPreset(id, CALL_MODE_NO_NOTIFY);

      strip.suspend();
      Segment &seg = strip.getMainSegment();
      if (L->trMs) seg.startTransition(L->trMs);
      transitionDelay = L->trMs;
      seg.setMode(L->fx, false);
      seg.setPalette(L->pal);
      seg.speed     = L->sx;
      seg.intensity = L->ix;
      if (L->c1) seg.custom1 = L->c1;
      if (L->c2) seg.custom2 = L->c2;
      if (L->c3) seg.custom3 = L->c3;
      seg.map1D2D  = L->m12;
      seg.soundSim = L->si;
      seg.markForReset();
      strip.resume();
      currentPreset = id;
      stateUpdated(CALL_MODE_NO_NOTIFY);

      String msg = F("WowAutoSwitch: ");
      msg += modeName();
      msg += F(" -> ");
      msg += L->name;
      msg += F(" (preset ");
      msg += id;
      msg += F(", fx ");
      msg += L->fx;
      msg += F(", ");
      msg += reason;
      msg += F(") vol=");
      msg += activity;
      logln(msg);
    }

    void enterCalm(const char *reason)
    {
      mode = MODE_CALM;
      loudSinceMs = 0;
      quietSinceMs = 0;
      applyLook(pickFrom(kCalmIds, kCalmCount, lastPreset), reason);
    }

    void enterParty(const char *reason)
    {
      mode = MODE_PARTY;
      loudSinceMs = 0;
      quietSinceMs = 0;
      applyLook(pickFrom(kPartyIds, kPartyCount, lastPreset), reason);
    }

    void enterPaused()
    {
      mode = MODE_PAUSED;
      pauseUntilMs = millis() + (uint32_t)manualPauseSec * 1000UL;
      loudSinceMs = 0;
      quietSinceMs = 0;
      String msg = F("WowAutoSwitch: PAUSED for ");
      msg += manualPauseSec;
      msg += F("s (manual change)");
      logln(msg);
    }

    bool readAudio()
    {
      um_data_t *data = nullptr;
      if (!UsermodManager::getUMData(&data, USERMOD_ID_AUDIOREACTIVE) || !data || data->u_size < 1) {
        haveAudio = false;
        volume = activity = fftSum = 0;
        havePeak = false;
        return false;
      }
      haveAudio = true;
      volume = *static_cast<float *>(data->u_data[0]);
      fftSum = 0;
      if (data->u_size > 2 && data->u_type[2] == UMT_BYTE_ARR && data->u_data[2]) {
        const uint8_t *fft = static_cast<const uint8_t *>(data->u_data[2]);
        for (int i = 1; i < 16; i++) fftSum += fft[i];  // skip bin 0 rumble
      }
      if (data->u_size > 3 && data->u_type[3] == UMT_BYTE) {
        havePeak = (*static_cast<byte *>(data->u_data[3])) != 0;
      }
      if (volumeEma < 0.01f) volumeEma = volume;
      else volumeEma = volumeEma * 0.80f + volume * 0.20f;

      // Prefer volumeSmth when it is moving; if it is pegged (I2S idle saturation)
      // fall back to FFT energy so speech/music can still be seen.
      float level = volumeEma;
      if (volumeEma > 200.0f && fftSum < 80.0f) level = fftSum / 4.0f;
      else if (volumeEma < 1.0f && fftSum > 0.0f) level = fftSum / 8.0f;

      // Slow idle floor, updated only while we believe it is quiet-ish.
      if (!audioReady) {
        if (idleEma < 0.01f) idleEma = level;
        else idleEma = idleEma * 0.90f + level * 0.10f;
      } else if (mode != MODE_PARTY && level < idleEma * 1.4f + 8.0f) {
        idleEma = idleEma * 0.995f + level * 0.005f;
      }
      activity = level - idleEma;
      if (activity < 0) activity = 0;
      // When the signal is clearly above a quiet idle, also keep the absolute level.
      if (idleEma < 8.0f && level > activity) activity = level;
      return true;
    }

    int32_t nextSwitchSec() const
    {
      uint32_t now = millis();
      if (mode == MODE_PAUSED)
        return pauseUntilMs > now ? int32_t((pauseUntilMs - now) / 1000UL) : 0;
      uint32_t hold = (uint32_t)(mode == MODE_PARTY ? partyHoldSec : calmHoldSec) * 1000UL;
      uint32_t due = lastCycleMs + hold;
      return due > now ? int32_t((due - now) / 1000UL) : 0;
    }

  public:
    void setup() override
    {
      startMs = millis();
      mode = MODE_CALM;
      ignoreStateUntil = startMs + 12000;
    }

    void loop() override
    {
      if (!enabled) return;
      if (strip.isUpdating()) return;

      uint32_t now = millis();
      readAudio();

      if (!started) {
        if (now - startMs < 4000) return;   // let FS, ledmap and AudioReactive settle
        started = true;
        enterCalm("boot");
        return;
      }

      if (!audioReady && now - startMs > 8000) {
        audioReady = true;
        String msg = F("WowAutoSwitch: audio armed idle=");
        msg += idleEma;
        msg += F(" vol=");
        msg += volumeEma;
        msg += F(" fft=");
        msg += fftSum;
        logln(msg);
      }

      if (now - lastLogMs >= 2000) {
        lastLogMs = now;
        String msg = F("WowAutoSwitch: ");
        msg += modeName();
        msg += F(" vol=");
        msg += volume;
        msg += F(" ema=");
        msg += volumeEma;
        msg += F(" act=");
        msg += activity;
        msg += F(" fft=");
        msg += fftSum;
        msg += F(" idle=");
        msg += idleEma;
        msg += F(" peak=");
        msg += (unsigned)havePeak;
        msg += F(" preset=");
        msg += lastPreset;
        msg += F(" fx=");
        msg += strip.getMainSegment().mode;
        msg += F(" next=");
        msg += (int)nextSwitchSec();
        msg += F("s");
        logln(msg);
      }

      if (mode == MODE_PAUSED) {
        if ((int32_t)(now - pauseUntilMs) >= 0) {
          logln(F("WowAutoSwitch: pause ended, returning to CALM"));
          enterCalm("pause-end");
        }
        return;
      }

      uint32_t holdMs = (uint32_t)(mode == MODE_PARTY ? partyHoldSec : calmHoldSec) * 1000UL;
      if (now - lastCycleMs >= holdMs) {
        if (mode == MODE_PARTY)
          applyLook(pickFrom(kPartyIds, kPartyCount, lastPreset), "party-cycle");
        else
          applyLook(pickFrom(kCalmIds, kCalmCount, lastPreset), "calm-cycle");
        return;
      }

      if (!audioReady) return;

      const uint32_t partyOnMs = 2500;
      if (mode == MODE_CALM) {
        if (activity >= partyThreshold) {
          if (!loudSinceMs) loudSinceMs = now;
          if (now - loudSinceMs >= partyOnMs) enterParty("audio");
        } else {
          loudSinceMs = 0;
        }
      } else if (mode == MODE_PARTY) {
        if (activity <= calmThreshold) {
          if (!quietSinceMs) quietSinceMs = now;
          if (now - quietSinceMs >= (uint32_t)cooldownSec * 1000UL) enterCalm("cooldown");
        } else {
          quietSinceMs = 0;
        }
      }
    }

    void onStateChange(uint8_t callMode) override
    {
      if (!enabled || !started) return;
      if (millis() < ignoreStateUntil) return;
      if (callMode != CALL_MODE_DIRECT_CHANGE &&
          callMode != CALL_MODE_BUTTON &&
          callMode != CALL_MODE_BUTTON_PRESET &&
          callMode != CALL_MODE_ALEXA) return;
      uint8_t fx = strip.getMainSegment().mode;
      if (fx == lastFx) return;
      if (currentPreset == lastPreset) return;
      enterPaused();
    }

    void addToJsonInfo(JsonObject& root) override
    {
      JsonObject user = root["u"];
      if (user.isNull()) user = root.createNestedObject("u");
      JsonArray arr = user.createNestedArray(F("WowAutoSwitch"));
      arr.add(modeName());
      char buf[56];
      snprintf(buf, sizeof(buf), "act %.1f (vol %.1f fft %.0f)", activity, volumeEma, fftSum);
      arr.add(buf);
      snprintf(buf, sizeof(buf), "preset %u", (unsigned)lastPreset);
      arr.add(buf);
      if (!enabled) arr.add(F("disabled"));
      else {
        snprintf(buf, sizeof(buf), "next %ds", (int)nextSwitchSec());
        arr.add(buf);
      }
    }

    void addToConfig(JsonObject& root) override
    {
      JsonObject top = root.createNestedObject(FPSTR(_name));
      top[FPSTR(_enabled)]   = enabled;
      top[FPSTR(_partyTh)]   = partyThreshold;
      top[FPSTR(_calmTh)]    = calmThreshold;
      top[FPSTR(_calmHold)]  = calmHoldSec;
      top[FPSTR(_partyHold)] = partyHoldSec;
      top[FPSTR(_cooldown)]  = cooldownSec;
      top[FPSTR(_pause)]     = manualPauseSec;
    }

    bool readFromConfig(JsonObject& root) override
    {
      JsonObject top = root[FPSTR(_name)];
      if (top.isNull()) return false;
      enabled        = top[FPSTR(_enabled)]   | enabled;
      partyThreshold = top[FPSTR(_partyTh)]   | partyThreshold;
      calmThreshold  = top[FPSTR(_calmTh)]    | calmThreshold;
      calmHoldSec    = top[FPSTR(_calmHold)]  | calmHoldSec;
      partyHoldSec   = top[FPSTR(_partyHold)] | partyHoldSec;
      cooldownSec    = top[FPSTR(_cooldown)]  | cooldownSec;
      manualPauseSec = top[FPSTR(_pause)]     | manualPauseSec;
      if (calmThreshold >= partyThreshold && partyThreshold > 1)
        calmThreshold = partyThreshold * 0.5f;
      if (calmHoldSec < 5) calmHoldSec = 5;
      if (partyHoldSec < 5) partyHoldSec = 5;
      if (cooldownSec < 3) cooldownSec = 3;
      return true;
    }

    void readFromJsonState(JsonObject& root) override
    {
      JsonObject o = root[FPSTR(_name)];
      if (o.isNull()) return;
      if (!o["enabled"].isNull()) enabled = o["enabled"];
      if (o["party"] | false) { started = true; audioReady = true; enterParty("json"); }
      if (o["calm"]  | false) { started = true; audioReady = true; enterCalm("json"); }
    }

    void appendConfigData() override
    {
      oappend(F("addInfo('WowAutoSwitch:partyThreshold',1,'CALM→PARTY if activity stays above this for ~2.5s');"));
      oappend(F("addInfo('WowAutoSwitch:calmThreshold',1,'PARTY→CALM if activity stays below this for cooldownSec');"));
      oappend(F("addInfo('WowAutoSwitch:calmHoldSec',1,'Seconds between Calm preset changes');"));
      oappend(F("addInfo('WowAutoSwitch:partyHoldSec',1,'Seconds between Party preset changes');"));
      oappend(F("addInfo('WowAutoSwitch:cooldownSec',1,'Quiet seconds before returning to Calm');"));
      oappend(F("addInfo('WowAutoSwitch:manualPauseSec',1,'Pause auto-switch after a manual effect change (5 min default)');"));
    }
};

const char WowAutoSwitch::_name[]      PROGMEM = "WowAutoSwitch";
const char WowAutoSwitch::_enabled[]   PROGMEM = "enabled";
const char WowAutoSwitch::_partyTh[]   PROGMEM = "partyThreshold";
const char WowAutoSwitch::_calmTh[]    PROGMEM = "calmThreshold";
const char WowAutoSwitch::_partyHold[] PROGMEM = "partyHoldSec";
const char WowAutoSwitch::_calmHold[]  PROGMEM = "calmHoldSec";
const char WowAutoSwitch::_cooldown[]  PROGMEM = "cooldownSec";
const char WowAutoSwitch::_pause[]     PROGMEM = "manualPauseSec";

static WowAutoSwitch wowautoswitch;
REGISTER_USERMOD(wowautoswitch);
