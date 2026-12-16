// Host tests for the pendant Wi-Fi idle timer (wled00/pendant_wifi_policy.h).
#include <cstdio>
#include <cstdint>
#include "pendant_wifi_policy.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } else { printf("  ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static const uint32_t TEN_MIN = 10u * 60u * 1000u;

int main() {
  printf("== auto-off milliseconds\n");
  CHECK(PENDANT_WIFI_AUTOFF_MIN_DEFAULT == 10, "compile-time default is 10 minutes");
  CHECK(pendantWifiAutoOffMs(0) == 0, "0 minutes disables auto-off");
  CHECK(pendantWifiAutoOffMs(10) == TEN_MIN, "10 minutes is 600000 ms");

  printf("== idle timer\n");
  PendantWifiIdle idle;
  CHECK(!pendantWifiIdleTick(false, false, 1000, idle, TEN_MIN) && !idle.running, "Wi-Fi off: no timer");
  CHECK(!pendantWifiIdleTick(true, false, 1000, idle, 0) && !idle.running, "timeout 0: never auto-off");

  idle = PendantWifiIdle();
  CHECK(!pendantWifiIdleTick(true, false, 5000, idle, TEN_MIN) && idle.running && idle.since == 5000,
        "first sample with no client starts the window and does not trip");
  CHECK(!pendantWifiIdleTick(true, false, 5000 + TEN_MIN - 1, idle, TEN_MIN), "one ms short of 10 min stays on");
  CHECK(pendantWifiIdleTick(true, false, 5000 + TEN_MIN, idle, TEN_MIN), "10 continuous minutes with no client turns Wi-Fi off");

  idle = PendantWifiIdle();
  CHECK(!pendantWifiIdleTick(true, false, 0, idle, TEN_MIN), "window starts at t=0");
  CHECK(!pendantWifiIdleTick(true, true, 1000, idle, TEN_MIN) && !idle.running, "a client clears the window");
  CHECK(!pendantWifiIdleTick(true, false, 1000, idle, TEN_MIN) && idle.since == 1000, "idle restarts when the client leaves");
  CHECK(!pendantWifiIdleTick(true, false, 1000 + 9u * 60u * 1000u, idle, TEN_MIN), "still inside the new 10 min");
  CHECK(!pendantWifiIdleTick(true, true, 1000 + 9u * 60u * 1000u + 1000, idle, TEN_MIN), "HTTP/AP client at minute 9 resets again");
  CHECK(!pendantWifiIdleTick(true, false, 1000 + 9u * 60u * 1000u + 1000, idle, TEN_MIN), "window restarts at that client");
  uint32_t restarted = idle.since;
  CHECK(!pendantWifiIdleTick(true, false, restarted + TEN_MIN - 1, idle, TEN_MIN), "not yet");
  CHECK(pendantWifiIdleTick(true, false, restarted + TEN_MIN, idle, TEN_MIN), "off 10 min after the last client");

  printf("== client held the whole time\n");
  idle = PendantWifiIdle();
  bool tripped = false;
  for (uint32_t t = 0; t < TEN_MIN * 3; t += 1000) {
    if (pendantWifiIdleTick(true, true, t, idle, TEN_MIN)) tripped = true;
  }
  CHECK(!tripped && !idle.running, "an AP station associated the whole time never auto-off");

  printf("== millis wrap\n");
  idle = PendantWifiIdle();
  uint32_t start = 0xFFFFF000u;
  CHECK(!pendantWifiIdleTick(true, false, start, idle, TEN_MIN), "start near wrap");
  CHECK(!pendantWifiIdleTick(true, false, start + TEN_MIN - 1, idle, TEN_MIN), "just before wrap+timeout");
  CHECK(pendantWifiIdleTick(true, false, start + TEN_MIN, idle, TEN_MIN), "timeout across millis wrap");

  printf("== after the radio is turned off\n");
  CHECK(!pendantWifiIdleTick(false, false, start + TEN_MIN + 5, idle, TEN_MIN) && !idle.running, "Wi-Fi off clears the timer");

  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
