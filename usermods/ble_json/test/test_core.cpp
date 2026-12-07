// Host-side harness for ble_json_core.h: drives the real RX/TX/push state machine with a mock NimBLE link,
// a mock WLED request handler, a model of the host's msys mbuf pool, and a port of the Python client.
// Sequence = the one from the pendant board test: si, write, write, framing-error cases, push, disconnect/reconnect.
//   build: g++ -std=c++17 -I <dir with ble_json_core.h> test_core.cpp -o test_core
#include <cstdlib>
#include <deque>
#include <mutex>
#include <vector>
#define BJ_LOCK_T std::mutex
#define BJ_TAKE(c) (c).lock.lock()
#define BJ_GIVE(c) (c).lock.unlock()
#include "ble_json_core.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond, ...) do { g_checks++; if (!(cond)) { g_fail++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } else { printf("  ok:   "); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ---------------- mock device ----------------
struct Msg { std::string body; };

struct Sim {
  BleJsonCore core;
  uint32_t now = 1000;
  // msys model: 12 blocks; a notification holds 1 + len/200 blocks until the "controller" drains it (3 passes later)
  static const int MSYS = 12;
  int msysHeld = 0;
  struct Inflight { int blocks; int due; };
  std::deque<Inflight> inflight;
  int pass = 0;
  int attWriteFail = 0, notifies = 0;
  std::vector<std::string> inbox;           // reassembled messages the client received
  std::string cbuf; size_t cneed = 0; bool cactive = false; uint8_t cseq = 0;
  bool clientFramingError = false;
  bool wledBusy = false;                    // simulate requestJSONBufferLock failing
  bool dirtyPushQueued = false;

  int msysFree() { return MSYS - msysHeld; }

  bool notify(const uint8_t* d, size_t n, uint16_t) {
    int blocks = 1 + (int)(n / 200);
    if (msysFree() < blocks) return false;
    msysHeld += blocks; inflight.push_back({blocks, pass + 3}); notifies++;
    clientReceive(d, n);
    return true;
  }

  void clientReceive(const uint8_t* d, size_t n) {   // port of Reassembler.feed in tools/ble_json_client.py
    uint8_t h = d[0];
    if (h & BLEJSON_F_START) { cneed = d[1] | (d[2] << 8); cbuf.assign((const char*)d + 3, n - 3); cseq = h & BLEJSON_SEQ_MSK; cactive = true; }
    else {
      if (!cactive || (h & BLEJSON_SEQ_MSK) != ((cseq + 1) & BLEJSON_SEQ_MSK)) { cactive = false; clientFramingError = true; return; }
      cseq = h & BLEJSON_SEQ_MSK; cbuf.append((const char*)d + 1, n - 1);
    }
    if (h & BLEJSON_F_END) { cactive = false; if (cbuf.size() != cneed) clientFramingError = true; else inbox.push_back(cbuf); }
  }

  // mock of WLED handleRequest(): reply to what the Python client sends
  bool handle(const std::string& req) {
    if (wledBusy) return false;
    int depth = 0; bool inStr = false;
    for (char ch : req) { if (ch == '"') inStr = !inStr; if (!inStr) { if (ch == '{') depth++; if (ch == '}') depth--; } }
    if (req.empty() || req[0] != '{' || depth != 0 || inStr) { core.queueError(BJE_JSON, nullptr); return true; }
    std::string rid;
    size_t p = req.find("\"rid\":\"");
    if (p != std::string::npos) { p += 7; rid = req.substr(p, req.find('"', p) - p); }
    std::string body;
    if (req.find("\"rq\":\"si\"") != std::string::npos) {
      body = "{\"state\":{\"on\":true,\"pad\":\"" + std::string(2300, 'x') + "\"},\"info\":{\"leds\":{\"count\":280}},\"rid\":\"" + rid + "\"}";
    } else if (req.find("\"rq\":\"nope\"") != std::string::npos) {
      core.queueError(BJE_NOTIMPL, rid.c_str()); return true;
    } else {
      body = "{\"success\":true,\"rid\":\"" + rid + "\"}";
    }
    core.queueTx(body.data(), body.size());
    return true;
  }

  void pushState() {
    std::string body = "{\"state\":{\"on\":true,\"bri\":128,\"pad\":\"" + std::string(580, 'p') + "\"}}";
    core.queueTx(body.data(), body.size());
    core.stateDirty = false;
  }

  // one loop() pass, 5 ms apart
  void loopPass() {
    now += 5; pass++;
    while (!inflight.empty() && inflight.front().due <= pass) { msysHeld -= inflight.front().blocks; inflight.pop_front(); }
    core.consumeLinkReset();
    core.step(now,
              [this](const std::string& r) { return handle(r); },
              [this](const uint8_t* d, size_t n, uint16_t c) { return notify(d, n, c); },
              [this]() { return msysFree(); },
              [this]() { pushState(); });
  }
  void run(int ms) { for (int i = 0; i < ms / 5; i++) loopPass(); }

  // ---- link events (host task) ----
  void connect(uint16_t mtu = 515) {
    core.resetLinkHost(); core.conn = 0x0001; core.mtu = mtu;
    inbox.clear(); cactive = false; clientFramingError = false;
  }
  void subscribe() { core.subscribed = true; core.changeFlag = true; }
  void disconnect() { core.conn = BLEJSON_NO_CONN; core.mtu = 23; core.resetLinkHost(); }

  // ---- client side: port of frame() and send_raw() ----
  static std::vector<std::string> frame(const std::string& body, size_t chunk, int declared = -1) {
    size_t total = declared < 0 ? body.size() : (size_t)declared;
    std::string data; data.push_back(char(total & 0xFF)); data.push_back(char(total >> 8)); data += body;
    std::vector<std::string> out; size_t off = 0; int seq = 0, room = (int)chunk - 1;
    while (true) {
      size_t n = std::min<size_t>(data.size() - off, room - (off == 0 ? 0 : 0));
      bool start = off == 0, end = off + n >= data.size();
      std::string c; c.push_back(char((start ? 0x80 : 0) | (end ? 0x40 : 0) | (seq & 0x3F)));
      c += data.substr(off, n); out.push_back(c);
      off += n; seq++;
      if (end) break;
    }
    return out;
  }
  bool write(const std::string& chunk) {            // write-with-response; ATT 0x11 if the response mbuf can't be allocated
    if (msysFree() < 1) { attWriteFail++; return false; }
    core.onWrite((const uint8_t*)chunk.data(), chunk.size(), now);
    run(5);
    return true;
  }
  void send(const std::vector<std::string>& chunks) { for (auto& c : chunks) write(c); }
  std::string req(const std::string& json) { return json; }

  // returns the reply with the given rid (or an error reply) within timeoutMs; "" if none
  std::string waitReply(const std::string& rid, int timeoutMs = 3000) {
    for (int t = 0; t <= timeoutMs; t += 5) {
      for (size_t i = 0; i < inbox.size(); i++) {
        const std::string& m = inbox[i];
        if (m.find("\"rid\":\"" + rid + "\"") != std::string::npos || (m.find("\"error\"") != std::string::npos && m.find("\"rid\"") == std::string::npos)) {
          std::string r = m; inbox.erase(inbox.begin() + i); return r;
        }
      }
      loopPass();
    }
    return "";
  }
  int errCode(const std::string& m) { size_t p = m.find("\"error\":"); return p == std::string::npos ? -1 : atoi(m.c_str() + p + 8); }
  // anything the device sends that nobody asked for (the v2 bug: endless {"error":9} replies)
  int unsolicited(int ms) { size_t before = inbox.size(); int n0 = notifies; run(ms); (void)before; return notifies - n0; }
};

static std::string drainDescribe(Sim& s) { std::string d; for (auto& m : s.inbox) d += m.substr(0, 24) + " | "; return d; }

int main() {
  Sim s;
  printf("== connect, subscribe: expect one state push\n");
  s.connect(); s.subscribe(); s.run(400);
  CHECK(s.inbox.size() == 1 && s.inbox[0].find("\"state\"") != std::string::npos, "push after subscribe (got %zu message(s))", s.inbox.size());
  s.inbox.clear();

  printf("== 1. si (multi-chunk reply)\n");
  s.send(Sim::frame("{\"rq\":\"si\",\"rid\":\"si\"}", 512));
  std::string r = s.waitReply("si");
  CHECK(r.size() > 2300 && r.find("\"info\"") != std::string::npos, "si reply %zu B, rid matches", r.size());
  int extra = s.unsolicited(500);
  CHECK(extra == 0, "no unsolicited notifications after the si reply (got %d)", extra);
  CHECK(s.inbox.empty(), "inbox empty after si (stray: %s)", drainDescribe(s).c_str());
  s.inbox.clear();

  printf("== 2./3. two writes, 1 s apart\n");
  for (const char* rid : {"on1", "on2"}) {
    s.send(Sim::frame(std::string("{\"on\":true,\"bri\":128,\"rid\":\"") + rid + "\"}", 512));
    r = s.waitReply(rid);
    CHECK(r.find("\"success\":true") != std::string::npos && r.find(std::string("\"rid\":\"") + rid + "\"") != std::string::npos, "write %s -> %s", rid, r.c_str());
    s.run(1000);
    s.inbox.clear();
  }
  CHECK(s.attWriteFail == 0, "no ATT 0x11 write failures (got %d), msys min free %d/12", s.attWriteFail, s.core.msysMinFree);

  printf("== framing error cases\n");
  struct Case { const char* name; int want; };
  s.send(Sim::frame("{\"on\":tru", 512));
  r = s.waitReply("none", 1500);  CHECK(s.errCode(r) == 9, "malformed JSON -> error %d (want 9)", s.errCode(r));
  s.run(300); s.inbox.clear();
  s.send(Sim::frame(std::string(10, 'x'), 512, 9000));
  r = s.waitReply("none", 1500);  CHECK(s.errCode(r) == 40, "oversize declared length -> error %d (want 40)", s.errCode(r));
  s.run(300); s.inbox.clear();
  {
    auto ch = Sim::frame("{\"bri\":100,\"pad\":\"" + std::string(1600, 'y') + "\"}", 240);
    std::vector<std::string> dropped{ch[0]}; for (size_t i = 2; i < ch.size(); i++) dropped.push_back(ch[i]);
    s.send(dropped);
    r = s.waitReply("none", 1500); CHECK(s.errCode(r) == 41, "dropped chunk -> error %d (want 41)", s.errCode(r));
    s.run(300); s.inbox.clear();
  }
  {
    auto ch = Sim::frame("{\"bri\":10" + std::string(1200, ' ') + "}", 240);
    s.write(ch[0]);
    r = s.waitReply("none", 4000);  CHECK(s.errCode(r) == 43, "unfinished message -> error %d (want 43)", s.errCode(r));
    s.run(300); s.inbox.clear();
  }
  s.send(Sim::frame("{\"rq\":\"nope\",\"rid\":\"nope\"}", 512));
  r = s.waitReply("nope");        CHECK(s.errCode(r) == 4, "unknown rq -> error %d (want 4)", s.errCode(r));
  s.run(300); s.inbox.clear();

  printf("== request while WLED JSON buffer is locked: retried, not lost\n");
  s.wledBusy = true;
  s.send(Sim::frame("{\"on\":true,\"rid\":\"late\"}", 512)); s.run(100);
  s.wledBusy = false;
  r = s.waitReply("late");        CHECK(r.find("\"success\":true") != std::string::npos, "request held while buffer busy then answered: %s", r.c_str());
  s.inbox.clear();

  printf("== state change from another source -> push\n");
  s.run(300); s.inbox.clear();
  s.core.changeFlag = true; s.run(600);
  CHECK(s.inbox.size() == 1 && s.inbox[0].find("\"state\"") != std::string::npos, "one push for an external change (got %zu)", s.inbox.size());
  s.inbox.clear();

  printf("== disconnect mid-reply, reconnect\n");
  s.send(Sim::frame("{\"rq\":\"si\",\"rid\":\"si2\"}", 512)); s.run(15);
  s.disconnect(); s.run(400);
  CHECK(s.core.tx.empty() && !s.core.rxReadyValid && !s.core.rxActive, "TX/RX state cleared after disconnect");
  s.connect(); s.subscribe(); s.run(400);
  s.inbox.erase(std::remove_if(s.inbox.begin(), s.inbox.end(), [](const std::string& m) { return m.find("\"state\"") != std::string::npos && m.find("\"rid\"") == std::string::npos; }), s.inbox.end());
  CHECK(s.inbox.empty(), "nothing stale delivered on the new connection (stray: %s)", drainDescribe(s).c_str());
  s.send(Sim::frame("{\"on\":true,\"rid\":\"first\"}", 512));
  r = s.waitReply("first");       CHECK(r.find("\"success\":true") != std::string::npos, "first write after reconnect: %s", r.c_str());
  s.send(Sim::frame("{\"rq\":\"si\",\"rid\":\"si3\"}", 512));
  r = s.waitReply("si3");         CHECK(r.size() > 2300, "si after reconnect %zu B", r.size());
  extra = s.unsolicited(500);     CHECK(extra == 0, "no unsolicited notifications at the end (got %d)", extra);
  CHECK(!s.clientFramingError, "client never saw a framing error in the notification stream");
  CHECK(s.attWriteFail == 0, "no ATT 0x11 anywhere (got %d); msys min free %d/12; notify ok/fail %u/%u", s.attWriteFail, s.core.msysMinFree, s.core.notifyOk, s.core.notifyFail);

  printf("\n%s: %d check(s), %d failed\n", g_fail ? "FAILED" : "PASSED", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
