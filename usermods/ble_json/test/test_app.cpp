// Host tests for protocol v2: HTTP routing, form bodies, and paged tunnel replies.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <mutex>
#define BJ_LOCK_T std::mutex
#define BJ_TAKE(c) (c).lock.lock()
#define BJ_GIVE(c) (c).lock.unlock()
#include "ble_json_core.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } else { printf("  ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int b64val(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  if (c == '+') return 62;
  if (c == '/') return 63;
  return -1;
}

static bool b64decode(const std::string& in, std::string& out) {
  out.clear();
  int val = 0, valb = -8;
  for (unsigned char c : in) {
    if (c == '=') break;
    int d = b64val(c);
    if (d < 0) return false;
    val = (val << 6) + d;
    valb += 6;
    if (valb >= 0) { out.push_back(char((val >> valb) & 0xFF)); valb -= 8; }
  }
  return true;
}

static std::string jsonStringField(const std::string& msg, const char* key) {
  std::string pat = std::string("\"") + key + "\":\"";
  size_t p = msg.find(pat);
  if (p == std::string::npos) return "";
  p += pat.size();
  std::string out;
  while (p < msg.size() && msg[p] != '"') {
    if (msg[p] == '\\' && p + 1 < msg.size()) { out.push_back(msg[p + 1]); p += 2; continue; }
    out.push_back(msg[p++]);
  }
  return out;
}

static void testRoutes() {
  printf("== routes\n");
  BleJsonRoute r;
  blejsonClassifyHttp("GET", "/presets.json", r);
  CHECK(r.op == BJH_FILE && r.status == 200 && !strcmp(r.path, "/presets.json"), "GET presets.json is a file read");
  blejsonClassifyHttp("GET", "/cfg.json", r);
  CHECK(r.op == BJH_FILE, "GET cfg.json is a file read");
  blejsonClassifyHttp("GET", "/wsec.json", r);
  CHECK(r.op == BJH_DENY && r.status == 403, "wsec.json is refused");
  blejsonClassifyHttp("GET", "/foo/%2e%2e/wsec.json", r);
  CHECK(r.op == BJH_DENY && r.status == 400, "encoded .. is refused");
  blejsonClassifyHttp("GET", "/settings/s.js?p=2", r);
  CHECK(r.op == BJH_SJS && r.jsPage == 2 && !strcmp(r.path, "/settings/s.js"), "s.js?p=2 page %d path %s", r.jsPage, r.path);
  blejsonClassifyHttp("GET", "/settings/s.js?p=0", r);
  CHECK(r.op == BJH_SJS && r.jsPage == 0, "s.js?p=0 is the menu script");
  blejsonClassifyHttp("POST", "/settings/leds", r);
  CHECK(r.op == BJH_SETTINGS && r.subPage == 2, "POST leds subpage %d", r.subPage);
  blejsonClassifyHttp("POST", "/settings/wifi", r);
  CHECK(r.op == BJH_SETTINGS && r.subPage == 1, "POST wifi");
  blejsonClassifyHttp("POST", "/settings/2D", r);
  CHECK(r.op == BJH_SETTINGS && r.subPage == 10, "POST 2D");
  blejsonClassifyHttp("POST", "/settings/um", r);
  CHECK(r.op == BJH_SETTINGS && r.subPage == 8, "POST usermods");
  blejsonClassifyHttp("GET", "/settings/lock", r);
  CHECK(r.op == BJH_LOCK, "GET lock");
  blejsonClassifyHttp("GET", "/reset", r);
  CHECK(r.op == BJH_RESET, "GET reset");
  blejsonClassifyHttp("GET", "/update", r);
  CHECK(r.op == BJH_DENY && r.status == 403, "OTA stays on Wi-Fi");
  blejsonClassifyHttp("GET", "/edit", r);
  CHECK(r.op == BJH_DENY && r.status == 403, "file editor stays on Wi-Fi");
  blejsonClassifyHttp("GET", "/liveview2D", r);
  CHECK(r.op == BJH_DENY && r.status == 403, "live preview stays on Wi-Fi");
  blejsonClassifyHttp("POST", "/upload", r);
  CHECK(r.op == BJH_DENY && r.status == 403, "uploads stay on Wi-Fi");
  blejsonClassifyHttp("GET", "/json/fxdata", r);
  CHECK(r.op == BJH_DENY && r.status == 400, "/json documents are rq values, not the tunnel");
  blejsonClassifyHttp("POST", "/settings", r);
  CHECK(r.op == BJH_DENY, "POST /settings (the menu) is not a save");
  blejsonClassifyHttp("GET", "/skin.css", r);
  CHECK(r.op == BJH_FILE, "GET skin.css");
}

static void testForm() {
  printf("== form\n");
  std::vector<std::pair<std::string, std::string>> f;
  const char* body = "A=1&B=hello+world&C=%41%42&UM:x=false&UM:x=true&empty=";
  CHECK(blejsonParseForm(body, strlen(body), f) && f.size() == 6, "six fields, got %zu", f.size());
  CHECK(f.size() == 6 && f[0].first == "A" && f[0].second == "1", "A=1");
  CHECK(f.size() == 6 && f[1].second == "hello world", "plus is a space");
  CHECK(f.size() == 6 && f[2].second == "AB", "percent-decode");
  CHECK(f.size() == 6 && f[3].first == "UM:x" && f[3].second == "false" && f[4].second == "true", "duplicate names stay in order");
  CHECK(f.size() == 6 && f[5].first == "empty" && f[5].second.empty(), "empty value is present");
  CHECK(!blejsonParseForm("%zz", 3, f), "bad percent escape fails");
  CHECK(blejsonParseForm("", 0, f) && f.empty(), "empty body is an empty form");
}

static void testPages() {
  printf("== pages\n");
  std::vector<std::string> pages;
  const char* small = "{\"on\":true}";
  CHECK(blejsonTunnelReplies(pages, "7", 200, "application/json", (const uint8_t*)small, strlen(small), 16384), "small reply builds");
  CHECK(pages.size() == 1 && pages[0].find("\"b\":") != std::string::npos && pages[0].find("\"b64\"") == std::string::npos, "small body uses b, not b64");
  CHECK(pages.size() == 1 && pages[0].find("\"off\"") == std::string::npos, "single b reply has no off");
  CHECK(jsonStringField(pages[0], "b") == small, "b round-trips");

  std::string big(20000, 'A');
  big[100] = '"'; big[101] = '\\';
  CHECK(blejsonTunnelReplies(pages, "10", 200, "application/json", (const uint8_t*)big.data(), big.size(), 16384), "20 KB body pages");
  CHECK(pages.size() >= 2, "20 KB is more than one page (%zu)", pages.size());
  std::string back;
  size_t expectOff = 0;
  for (size_t i = 0; i < pages.size(); i++) {
    CHECK(pages[i].size() <= 16384, "page %zu is %zu bytes", i, pages[i].size());
    CHECK(pages[i].find("\"more\":true") != std::string::npos || i + 1 == pages.size(), "more is true until the last page");
    if (i + 1 == pages.size()) CHECK(pages[i].find("\"more\":false") != std::string::npos, "last page more:false");
    std::string b64 = jsonStringField(pages[i], "b64");
    std::string raw;
    CHECK(b64decode(b64, raw), "page %zu base64", i);
    size_t off = 0;
    size_t op = pages[i].find("\"off\":");
    if (op != std::string::npos) off = (size_t)atoi(pages[i].c_str() + op + 6);
    CHECK(off == expectOff, "page %zu off %zu want %zu", i, off, expectOff);
    back += raw;
    expectOff += raw.size();
  }
  CHECK(back == big, "paged bytes reassemble (%zu vs %zu)", back.size(), big.size());
}

static void testQueueOrder() {
  printf("== paged send order\n");
  BleJsonCore core;
  core.conn = 1;
  core.subscribed = true;
  core.mtu = 200;
  struct Hold { BleJsonCore* core; int left; };
  Hold hold{&core, 1};
  core.pullCtx = &hold;
  core.pullMore = [](void* ctx) -> bool {
    Hold* h = static_cast<Hold*>(ctx);
    if (h->left <= 0) return false;
    --h->left;
    return h->core->queueTx("two", 3);
  };
  CHECK(core.queueTx("one", 3), "first message queued");
  std::string got;
  auto notify = [&](const uint8_t* d, size_t n, uint16_t) {
    uint8_t h = d[0];
    if (h & 0x80) got.append((const char*)d + 3, n - 3);
    else got.append((const char*)d + 1, n - 1);
    if (h & 0x40) got.push_back('|');
    return true;
  };
  for (int i = 0; i < 8 && !core.txIdle(); i++) core.pump(1000, notify, []() { return 20; });
  CHECK(got == "one|two|", "pages arrive in order, got '%s'", got.c_str());
  core.queueTx("keep", 4);
  core.pullMore = [](void*) -> bool { return false; };
  core.dropTx();
  CHECK(core.txIdle(), "disconnect drops a paged reply");
}

int main() {
  testRoutes();
  testForm();
  testPages();
  testQueueOrder();
  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
