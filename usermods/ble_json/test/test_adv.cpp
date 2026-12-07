// Host-side tests for boot deferral and the advertising watchdog (blejsonWifiReady / blejsonAdvWatch).
#include <cstdio>
#define BJ_LOCK_T int
#define BJ_TAKE(c) ((void)(c))
#define BJ_GIVE(c) ((void)(c))
#include "ble_json_core.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } else { printf("  ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main() {
  printf("== blejsonWifiReady: wait for AP/STA start after initConnection, not a fixed timer\n");
  // WLED delays the first initConnection() until t=2000 when there is no STA config
  CHECK(!blejsonWifiReady(false, 0, 0, 100),   "not ready at t=100 (initConnection has not run)");
  CHECK(!blejsonWifiReady(false, 0, 0, 1999),  "not ready at t=1999 (still inside the 2 s window)");
  CHECK(!blejsonWifiReady(false, 0, 0, 2400),  "not ready at t=2400 if lastReconnect is still 0");
  // STA_START from setup()'s WiFi.mode(WIFI_STA) at t=800, before initConnection at t=2000
  CHECK(!blejsonWifiReady(false, 2000, 800, 2500), "stale STA_START from before initConnection does not count");
  CHECK(!blejsonWifiReady(false, 2000, 0, 2500),   "initConnection ran but AP/STA start event has not");
  CHECK(!blejsonWifiReady(false, 2000, 2100, 2300),"AP_START at 2100, only 200 ms settle: not ready");
  CHECK( blejsonWifiReady(false, 2000, 2100, 2500),"AP_START at 2100, 400 ms settle: ready");
  CHECK( blejsonWifiReady(false, 0, 0, 6000),      "fallback: start by 6 s even if no event arrived");
  CHECK(!blejsonWifiReady(false, 2000, 0, 5000),   "fallback is 6 s, not 5 s, if the event is missing");
  CHECK(!blejsonWifiReady(true,  0, 0, 100),       "Wi-Fi already off: still wait the short grace period");
  CHECK( blejsonWifiReady(true,  0, 0, 500),       "Wi-Fi already off: ready after grace");

  printf("== blejsonAdvWatch: bounce only on a real reason, never a periodic kick\n");
  uint32_t off = 0;
  CHECK(blejsonAdvWatch(false, false, 1000, off, false, 1000, 1500, 2000) == BleJsonAdvAction::None,
        "gap down, first sighting: start the timer, do not start yet");
  CHECK(off == 1000, "offSince latched");
  CHECK(blejsonAdvWatch(false, false, 2000, off, false, 1000, 1500, 2000) == BleJsonAdvAction::None,
        "gap still down at 1 s: still waiting");
  CHECK(blejsonAdvWatch(false, false, 2600, off, false, 1000, 1500, 2000) == BleJsonAdvAction::Start,
        "gap down for 1.6 s: Start");
  off = 0;
  CHECK(blejsonAdvWatch(true, false, 5000, off, true, 0, 1500, 2000) == BleJsonAdvAction::None,
        "connected: never Start or Bounce, even if GAP is down and a Wi-Fi event arrived");
  CHECK(off == 0, "offSince cleared while connected");
  off = 123;
  CHECK(blejsonAdvWatch(false, true, 2000, off, false, 1000, 1500, 2000) == BleJsonAdvAction::None,
        "GAP active, no Wi-Fi reason: None (v4 would have kicked every 10 s here)");
  CHECK(off == 0, "offSince cleared once GAP is active");
  CHECK(blejsonAdvWatch(false, true, 20000, off, false, 1000, 1500, 2000) == BleJsonAdvAction::None,
        "GAP active 19 s later, still no reason: still None, no periodic kick");
  CHECK(blejsonAdvWatch(false, true, 4000, off, true, 1000, 1500, 2000) == BleJsonAdvAction::Bounce,
        "GAP active, Wi-Fi mode change / AP_START, 3 s since last bounce: Bounce");
  CHECK(blejsonAdvWatch(false, true, 2500, off, true, 2000, 1500, 2000) == BleJsonAdvAction::None,
        "same reason 500 ms later: rate-limited, no Bounce");
  CHECK(blejsonAdvWatch(false, true, 3000, off, true, 0, 1500, 2000) == BleJsonAdvAction::Bounce,
        "lastBounce==0 with a real reason: Bounce once");
  CHECK(blejsonAdvWatch(true, true, 20000, off, true, 0, 1500, 2000) == BleJsonAdvAction::None,
        "connected: never Bounce");

  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
