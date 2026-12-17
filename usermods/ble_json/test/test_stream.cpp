// Streaming pager: 64 KB reassembly, 40 KB presets-sized body, low-heap rejection, oversized RX.
#include <cstdio>
#include <cstdint>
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
static std::string field(const std::string& msg, const char* key) {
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

static void reassemble(const std::vector<uint8_t>& src, const char* label) {
  printf("== stream %s (%zu B)\n", label, src.size());
  BleJsonMem mem{src.data(), src.size()};
  std::string back;
  size_t off = 0, pages = 0, peak = 0;
  char page[BLEJSON_MAX_TX];
  while (off < src.size()) {
    size_t before = off;
    size_t n = blejsonWriteB64Page(page, sizeof(page), "p", 200, "application/json", &off, src.size(), blejsonMemRead, &mem);
    CHECK(n > 0 && n <= BLEJSON_MAX_TX && off > before, "%s page %zu wrote %zu advanced %zu", label, pages, n, off - before);
    if (!n || off == before) return;
    if (n > peak) peak = n;
    std::string msg(page, n);
    size_t declared = 0;
    size_t op = msg.find("\"off\":");
    if (op != std::string::npos) declared = (size_t)atoi(msg.c_str() + op + 6);
    CHECK(declared == before, "%s page %zu off %zu want %zu", label, pages, declared, before);
    bool last = off >= src.size();
    CHECK(msg.find(last ? "\"more\":false" : "\"more\":true") != std::string::npos, "%s page %zu more flag", label, pages);
    std::string raw;
    CHECK(b64decode(field(msg, "b64"), raw), "%s page %zu base64", label, pages);
    back.append(raw);
    pages++;
    if (pages > 100) { CHECK(false, "too many pages"); return; }
  }
  CHECK(back.size() == src.size() && memcmp(back.data(), src.data(), src.size()) == 0, "%s reassembled %zu pages, peak page %zu", label, pages, peak);
  printf("  peak page %zu B, %zu pages, source %zu B (no second copy of the file)\n", peak, pages, src.size());
}

static void testRx() {
  printf("== RX caps\n");
  BleJsonCore core;
  auto feed = [&](uint16_t declared, const char* payload) {
    uint8_t hdr[3] = {0xC0, (uint8_t)(declared & 0xFF), (uint8_t)(declared >> 8)};
    core.onWrite(hdr, 3, 1000);
    if (payload && declared <= BLEJSON_MAX_RX && core.rxActive) {
      std::string chunk;
      chunk.push_back(0x40);
      chunk.append(payload, strlen(payload) < declared ? strlen(payload) : declared);
      // only used for the oversize path, which rejects on the header
    }
  };
  feed(9000, nullptr);
  CHECK(core.pendingError == BJE_OVERSIZE, "declared 9000 > 8192 is error 40, got %u", core.pendingError);
  CHECK(core.rxBuf.size() == 0, "oversize RX did not grow the buffer");

  core.pendingError = 0;
  blejsonAllocHook() = [](size_t n) -> bool { return n < 64; };
  uint8_t msg[8] = {0xC0, 100, 0, '{', '}'};
  core.onWrite(msg, 5, 2000);
  CHECK(core.pendingError == BJE_NOBUF, "low heap on a 100 B reassembly is error 3, got %u", core.pendingError);
  CHECK(core.rxBuf.size() == 0, "rejected RX allocated nothing");
  blejsonAllocHook() = nullptr;
}

int main() {
  std::vector<uint8_t> big(64 * 1024);
  for (size_t i = 0; i < big.size(); i++) big[i] = (uint8_t)(i * 17 + 3);
  reassemble(big, "64 KB");

  std::vector<uint8_t> presets(32 * 1024);
  const char* piece = "{\"ps\":[{\"n\":\"Calm\"},{\"n\":\"Wings\"}]}";
  for (size_t i = 0; i < presets.size(); i++) presets[i] = (uint8_t)piece[i % strlen(piece)];
  reassemble(presets, "32 KB presets");

  std::vector<uint8_t> forty(40 * 1024, '{');
  reassemble(forty, "40 KB");

  testRx();
  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
