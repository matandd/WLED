#pragma once
// Wi-Fi idle policy for the butterfly BLE builds. No Arduino or Wi-Fi types, so the host test can compile it.
#include <stdint.h>

// Default: turn Wi-Fi off after 10 minutes with no client. 0 disables auto-off.
#ifndef PENDANT_WIFI_AUTOFF_MIN_DEFAULT
#define PENDANT_WIFI_AUTOFF_MIN_DEFAULT 10
#endif

// idle.running is true while a no-client stretch is being timed.
// clientNow is true when an AP station is associated, or this sample saw STA HTTP/WebSocket activity.
// timeoutMs 0 never auto-off. Returns true once the stretch has lasted timeoutMs.
struct PendantWifiIdle {
  bool running = false;
  uint32_t since = 0;
};

inline bool pendantWifiIdleTick(bool wifiOn, bool clientNow, uint32_t now, PendantWifiIdle& idle, uint32_t timeoutMs) {
  if (!wifiOn || timeoutMs == 0 || clientNow) { idle.running = false; return false; }
  if (!idle.running) { idle.running = true; idle.since = now; return false; }
  return (uint32_t)(now - idle.since) >= timeoutMs;
}

// minutes 0 = never. Other values become milliseconds (uint16 minutes fits in uint32 ms).
inline uint32_t pendantWifiAutoOffMs(uint16_t minutes) {
  return minutes == 0 ? 0u : (uint32_t)minutes * 60000u;
}
