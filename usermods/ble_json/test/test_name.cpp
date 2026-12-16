// Host-side tests for v6 BLE name validation (blejsonCheckName / blejsonValidUtf8 in ble_json_core.h).
#include <cstdio>
#include <string>
#define BJ_LOCK_T int
#define BJ_TAKE(c) ((void)(c))
#define BJ_GIVE(c) ((void)(c))
#include "ble_json_core.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } else { printf("  ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static BleJsonNameCheck chk(const std::string& s) { return blejsonCheckName(true, s.data(), s.size()); }
static const char* nm(BleJsonNameCheck c) {
  switch (c) { case BJN_OK: return "OK"; case BJN_DEFAULT: return "DEFAULT"; case BJN_NOT_STRING: return "NOT_STRING";
               case BJN_TOO_LONG: return "TOO_LONG"; case BJN_BAD_CHAR: return "BAD_CHAR"; case BJN_BLANK: return "BLANK"; }
  return "?";
}
static void expect(const std::string& s, BleJsonNameCheck want, const char* label) {
  BleJsonNameCheck got = chk(s);
  CHECK(got == want, "%s: '%s' (%zu B) -> %s (want %s)", label, s.c_str(), s.size(), nm(got), nm(want));
}

// model of the firmware's stored name (advName) + what gets advertised, for get/set semantics
struct NameModel {
  std::string stored;                  // "" = default
  std::string serverDescription = "Butterfly-WLED";
  bool cfgWrite = false;
  std::string advertised() const { return stored.empty() ? serverDescription : stored; }
  // returns false if rejected
  bool set(const std::string& s) {
    BleJsonNameCheck c = chk(s);
    if (c != BJN_OK && c != BJN_DEFAULT) return false;
    std::string want = c == BJN_DEFAULT ? "" : s;
    if (want != stored) { stored = want; cfgWrite = true; }
    return true;
  }
};

int main() {
  printf("== accepted names\n");
  expect("Butterfly-Test", BJN_OK, "rename used in the board test");
  expect("Butterfly-WLED", BJN_OK, "default name");
  expect("a", BJN_OK, "1 byte");
  expect(std::string(29, 'x'), BJN_OK, "29 bytes = max");
  expect("Wing 1 (left)", BJN_OK, "spaces and parentheses inside");
  expect(" leading", BJN_OK, "leading space with other chars");
  expect("Caf\xC3\xA9", BJN_OK, "UTF-8 e-acute");
  expect("\xF0\x9F\xA6\x8B", BJN_OK, "UTF-8 butterfly emoji");
  expect("", BJN_DEFAULT, "empty string resets to the default name");

  printf("== rejected names\n");
  expect(std::string(30, 'x'), BJN_TOO_LONG, "30 bytes");
  expect(std::string(200, 'y'), BJN_TOO_LONG, "200 bytes");
  expect(std::string(10, '\xF0') , BJN_BAD_CHAR, "10 invalid 0xF0 bytes (also not UTF-8)");
  expect(std::string("\xF0\x9F\xA6\x8B") + std::string(26, 'a'), BJN_TOO_LONG, "30 bytes incl. 4-byte emoji");
  expect("Bad\nName", BJN_BAD_CHAR, "newline");
  expect("Tab\tName", BJN_BAD_CHAR, "tab");
  expect(std::string("Nul\0Name", 8), BJN_BAD_CHAR, "embedded NUL");
  expect(std::string("Del\x7F"), BJN_BAD_CHAR, "DEL");
  expect("Say \"hi\"", BJN_BAD_CHAR, "double quote");
  expect("back\\slash", BJN_BAD_CHAR, "backslash");
  expect("   ", BJN_BLANK, "spaces only");
  expect("\xC3\x28", BJN_BAD_CHAR, "invalid UTF-8 continuation");
  expect("\xC0\xAF", BJN_BAD_CHAR, "overlong UTF-8");
  expect("\xED\xA0\x80", BJN_BAD_CHAR, "UTF-8 encoded surrogate");
  expect("\xF4\x90\x80\x80", BJN_BAD_CHAR, "code point above U+10FFFF");
  expect("\xE2\x82", BJN_BAD_CHAR, "truncated UTF-8 sequence");
  CHECK(blejsonCheckName(false, nullptr, 0) == BJN_NOT_STRING, "number/bool/null/object for name -> NOT_STRING");
  CHECK(BLEJSON_NAME_MAX == 29, "max length is 29 (scan response limit)");

  printf("== get/set semantics\n");
  NameModel m;
  CHECK(m.advertised() == "Butterfly-WLED", "get before any rename: %s", m.advertised().c_str());
  CHECK(m.set("Butterfly-Test") && m.advertised() == "Butterfly-Test" && m.cfgWrite, "set Butterfly-Test -> advertised and cfg save requested");
  m.cfgWrite = false;
  CHECK(m.set("Butterfly-Test") && !m.cfgWrite, "set the same name again: accepted, no cfg rewrite");
  CHECK(!m.set(std::string(30, 'z')) && m.advertised() == "Butterfly-Test" && !m.cfgWrite, "rejected set leaves the name and cfg untouched");
  CHECK(!m.set("bad\"name") && m.advertised() == "Butterfly-Test", "rejected quote leaves the name untouched");
  CHECK(m.set("") && m.advertised() == "Butterfly-WLED" && m.cfgWrite, "set \"\" -> back to default Butterfly-WLED, cfg save requested");

  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
