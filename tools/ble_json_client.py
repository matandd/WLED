#!/usr/bin/env python3
"""Test client for the ble_json WLED usermod (WLED JSON API over BLE).

macOS / Linux / Windows, Python 3.9+:
    python3 -m venv ~/blejson-venv && ~/blejson-venv/bin/pip install bleak
    ~/blejson-venv/bin/python ble_json_client.py               # full test run
    ~/blejson-venv/bin/python ble_json_client.py --send '{"on":true,"bri":128}'
    ~/blejson-venv/bin/python ble_json_client.py --listen 60   # print state pushes only
    python3 ble_json_client.py --selftest                      # offline framing test, no BLE needed
    ~/blejson-venv/bin/python ble_json_client.py --scan-only   # scan, list name/RSSI/address, exit (never connects)
    ~/blejson-venv/bin/python ble_json_client.py --repro       # si -> write -> write -> reconnect -> write (v1 bug)
    ~/blejson-venv/bin/python ble_json_client.py --stress 200  # 200 rounds of si + write, reports ATT errors

macOS asks for Bluetooth permission for Terminal the first time (System Settings > Privacy & Security > Bluetooth).
"""
import argparse, asyncio, json, sys, time

SVC  = "6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10"
RX   = "6f0e0002-a3c4-4b8e-9d3e-1d7a5e0c2b10"   # write / write-without-response
TX   = "6f0e0003-a3c4-4b8e-9d3e-1d7a5e0c2b10"   # notify
INFO = "6f0e0004-a3c4-4b8e-9d3e-1d7a5e0c2b10"   # read

F_START, F_END, SEQ = 0x80, 0x40, 0x3F
ERRORS = {2: "busy", 3: "json buffer locked", 4: "unknown rq", 9: "bad json", 40: "oversize",
          41: "sequence", 42: "length", 43: "timeout", 44: "response too big"}


def frame(body: bytes, chunk: int, declared_len=None):
    """Split body into chunks: hdr(START|END|seq) [+ 2-byte LE length on START] + payload."""
    total = len(body) if declared_len is None else declared_len
    data = bytes([total & 0xFF, total >> 8]) + body
    out, off, seq = [], 0, 0
    room = chunk - 1
    while off < len(data) or not out:
        part = data[off:off + room]
        h = (F_START if off == 0 else 0) | (F_END if off + len(part) >= len(data) else 0) | (seq & SEQ)
        out.append(bytes([h]) + part)
        off += len(part); seq += 1
    return out


class Reassembler:
    def __init__(self):
        self.buf, self.need, self.seq, self.active = bytearray(), 0, 0, False

    def feed(self, chunk: bytes):
        """Returns a complete message (bytes) or None. Raises ValueError on protocol errors."""
        h, p = chunk[0], chunk[1:]
        if h & F_START:
            if len(p) < 2: raise ValueError("short START")
            self.need = p[0] | (p[1] << 8); self.buf = bytearray(p[2:]); self.seq = h & SEQ; self.active = True
        else:
            if not self.active or (h & SEQ) != ((self.seq + 1) & SEQ):
                self.active = False; raise ValueError("sequence gap")
            self.seq = h & SEQ; self.buf += p
        if h & F_END:
            self.active = False
            if len(self.buf) != self.need: raise ValueError(f"length {len(self.buf)} != {self.need}")
            return bytes(self.buf)
        return None


def selftest():
    import random
    for size in (1, 19, 20, 21, 180, 181, 2500, 8192):
        for mtu in (23, 185, 247, 517):
            body = bytes(random.getrandbits(8) for _ in range(size))
            r = Reassembler(); msg = None
            for c in frame(body, min(mtu - 3, 512)):
                assert len(c) <= min(mtu - 3, 512)
                msg = r.feed(c) or msg
            assert msg == body, (size, mtu)
    # firmware (v2+) caps each notification value at 240 B regardless of MTU; the reassembler must not care
    for size in (1, 239, 240, 241, 628, 2283, 4600, 16384):
        for mtu in (23, 185, 517):
            body = bytes(random.getrandbits(8) for _ in range(size))
            r = Reassembler(); msg = None
            for c in frame(body, min(mtu - 3, 240)):
                assert len(c) <= 240
                msg = r.feed(c) or msg
            assert msg == body, (size, mtu)
    # a START that interrupts an unfinished message restarts cleanly; a lost middle chunk is detected
    r = Reassembler(); ch = frame(b"a" * 700, 240)
    r.feed(ch[0]); assert r.feed(frame(b"hello", 240)[0]) == b"hello"
    r = Reassembler(); r.feed(ch[0])
    try: r.feed(ch[2]); raise SystemExit("gap not detected")
    except ValueError: pass
    # reply content checks used by --repro / --stress (the v2 bug returned {"error":9} where success was expected)
    assert not reply_ok("write", {"error": 9}, "on1")[0]
    assert not reply_ok("write", {"success": True, "rid": "other"}, "on1")[0]
    assert reply_ok("write", {"success": True, "rid": "on1"}, "on1")[0]
    assert reply_ok("si", {"state": {}, "info": {}, "rid": "si"}, "si")[0] and not reply_ok("si", {"success": True, "rid": "si"}, "si")[0]
    assert reply_ok("error:4", {"error": 4, "rid": "nope"}, "nope")[0] and not reply_ok("error:4", {"error": 9}, "nope")[0]
    print("selftest OK: framing round-trips for sizes 1..8192 and MTU 23..517 (and 240 B notify cap up to 16 KiB)")


class Client:
    def __init__(self, client, verbose=True):
        self.c, self.r, self.q, self.verbose = client, Reassembler(), asyncio.Queue(), verbose
        self.pushes = 0

    def on_notify(self, _h, data: bytearray):
        try:
            msg = self.r.feed(bytes(data))
        except ValueError as e:
            print(f"  !! notify framing error: {e}"); return
        if msg is None: return
        try:
            obj = json.loads(msg)
        except Exception:
            print(f"  !! non-JSON notify ({len(msg)} B)"); return
        if "rid" not in obj and "state" in obj and "error" not in obj:
            self.pushes += 1
            if self.verbose:
                s = obj["state"]; print(f"  <- push state: on={s.get('on')} bri={s.get('bri')} ps={s.get('ps')} ({len(msg)} B)")
        self.q.put_nowait((obj, len(msg)))

    @property
    def chunk(self):
        return max(20, min(self.c.mtu_size - 3, 512))

    async def send_raw(self, chunks, response=True):
        for c in chunks:
            await self.c.write_gatt_char(RX, c, response=response)

    async def request(self, obj, rid=None, timeout=10.0, response=True):
        if rid is not None: obj = dict(obj, rid=rid)
        body = json.dumps(obj, separators=(",", ":")).encode()
        t0 = time.monotonic()
        await self.send_raw(frame(body, self.chunk), response)
        while True:
            left = timeout - (time.monotonic() - t0)
            if left <= 0: raise TimeoutError(f"no reply to rid={rid}")
            reply, n = await asyncio.wait_for(self.q.get(), left)
            if rid is None or str(reply.get("rid")) == str(rid) or ("error" in reply and "rid" not in reply):
                return reply, n, time.monotonic() - t0, len(body)

    async def expect_error(self, chunks, want, label):
        while not self.q.empty(): self.q.get_nowait()
        await self.send_raw(chunks)
        try:
            while True:
                reply, _ = await asyncio.wait_for(self.q.get(), 6)
                if "error" in reply: break
        except asyncio.TimeoutError:
            reply = {}
        ok = reply.get("error") == want
        print(f"  {'PASS' if ok else 'FAIL'} {label}: got {reply.get('error')} ({ERRORS.get(reply.get('error'), '?')}), want {want}")
        return ok


async def find(name, timeout):
    from bleak import BleakScanner
    print(f"scanning {timeout:.0f}s for service {SVC[:8]}... name~'{name}'")
    devs = await BleakScanner.discover(timeout=timeout, return_adv=True, service_uuids=[SVC])
    hits = []
    for d, adv in devs.values():
        n = adv.local_name or d.name or ""
        if SVC in [u.lower() for u in adv.service_uuids] or (name and name.lower() in n.lower()):
            hits.append((d, n, adv.rssi))
    for d, n, rssi in hits: print(f"  found {n!r} {d.address} rssi {rssi}")
    hits = [h for h in hits if not name or name.lower() in h[1].lower()] or hits
    return hits[0][0] if hits else None


def reply_ok(kind, rep, rid):
    """Content check for a reply. kind: 'si' (state+info), 'write' (success or state, no error), 'error:<code>'."""
    if kind.startswith("error:"):
        want = int(kind.split(":")[1])
        return rep.get("error") == want, f"error {rep.get('error')} (want {want})"
    if "error" in rep:
        return False, f"error reply {rep.get('error')} ({ERRORS.get(rep.get('error'), '?')})"
    if str(rep.get("rid")) != str(rid):
        return False, f"rid {rep.get('rid')!r} != {rid!r}"
    if kind == "si":
        ok = "state" in rep and "info" in rep
        return ok, "state+info" if ok else f"keys {list(rep.keys())}"
    ok = rep.get("success") is True or "state" in rep
    return ok, "success" if ok else f"keys {list(rep.keys())}"


async def find_fast(name, timeout):
    """Scan until the device shows up (by service UUID or name), up to `timeout` seconds."""
    from bleak import BleakScanner
    def match(d, adv):
        n = adv.local_name or d.name or ""
        return SVC in [u.lower() for u in adv.service_uuids] or (name and name.lower() in n.lower())
    return await BleakScanner.find_device_by_filter(match, timeout=timeout)


async def drain_stray(cl, label):
    """Anything in the queue now that nobody asked for. State pushes are fine; error replies are not."""
    bad = []
    while not cl.q.empty():
        obj, n = cl.q.get_nowait()
        if "error" in obj: bad.append(obj)
    if bad: print(f"  FAIL {label}: {len(bad)} unsolicited error reply(ies), first {bad[0]}")
    return len(bad)


async def run_step(cl, name, body, kind):
    """One request with content verification. Returns (ok, detail)."""
    rid = name.split()[0]
    try:
        rep, n, dt, _ = await cl.request(body, rid=rid)
    except Exception as e:  # bleak raises BleakError / TimeoutError; ATT 0x11 shows up here
        return False, f"{type(e).__name__}: {e}"
    ok, detail = reply_ok(kind, rep, rid)
    return ok, f"{detail}, {n} B in {dt*1000:.0f} ms"


async def session(dev, steps, label):
    """One connection: subscribe, then run steps [(name, body, kind)]; returns number of failures."""
    from bleak import BleakClient
    fails = 0
    async with BleakClient(dev) as bc:
        cl = Client(bc, verbose=False)
        print(f"[{label}] connected, ATT MTU {bc.mtu_size} -> chunk {cl.chunk} B")
        await bc.start_notify(TX, cl.on_notify)
        await asyncio.sleep(0.5)
        while not cl.q.empty(): cl.q.get_nowait()          # the push that follows subscribe
        for name, body, kind in steps:
            ok, detail = await run_step(cl, name, body, kind)
            print(f"  {'PASS' if ok else 'FAIL'} {name}: {detail}")
            fails += not ok
            await asyncio.sleep(1.0)
            fails += await drain_stray(cl, f"after {name}")
        try:
            info = await bc.read_gatt_char(INFO)
            txt = info.decode(errors="replace"); print(f"  info: {txt}")
            if json.loads(txt).get("leds") != 128: print("  FAIL INFO leds != 128"); fails += 1
        except Exception as e:
            print(f"  FAIL info read: {e}"); fails += 1
    return fails


async def repro(a):
    """The v1/v2 failures: si, then writes (0x11 in v1, endless error replies in v2), then the first write after a
    reconnect, then the device must advertise again (rescanned for up to 10 s). Replies are checked, not just ATT success."""
    dev = await find(a.name, a.scan)
    if not dev: print("no device found"); return 2
    fails = await session(dev, [("si", {"rq": "si"}, "si"),
                                ("on1 write", {"on": True, "bri": 128}, "write"),
                                ("on2 write", {"on": True, "bri": 100}, "write"),
                                ("nope rq", {"rq": "nope"}, "error:4")], "connection 1")
    print("disconnected; rescanning for up to 10 s (device must advertise again)")
    t0 = time.monotonic()
    dev2 = await find_fast(a.name, 10)
    if not dev2:
        print("  FAIL device is not advertising 10 s after disconnect"); return 1
    print(f"  PASS advertising again after {time.monotonic()-t0:.1f} s")
    fails += await session(dev2, [("first-after-reconnect write", {"on": True, "bri": 128}, "write"),
                                  ("si", {"rq": "si"}, "si"),
                                  ("last write", {"bri": 90}, "write")], "connection 2")
    print("\nREPRO " + ("PASSED (bug not present)" if not fails else f"FAILED: {fails} step(s)"))
    return 1 if fails else 0


async def stress(a):
    from bleak import BleakClient
    dev = await find(a.name, a.scan)
    if not dev: print("no device found"); return 2
    fails = 0
    async with BleakClient(dev) as bc:
        cl = Client(bc, verbose=False)
        print(f"connected, ATT MTU {bc.mtu_size} -> chunk {cl.chunk} B; {a.stress} rounds of si + write, replies verified")
        await bc.start_notify(TX, cl.on_notify)
        await asyncio.sleep(0.5)
        while not cl.q.empty(): cl.q.get_nowait()
        for i in range(a.stress):
            for name, body, kind in (("si", {"rq": "si"}, "si"), ("w", {"bri": 60 + (i % 5) * 20}, "write")):
                ok, detail = await run_step(cl, name, body, kind)
                if not ok or i < 2: print(f"  {'PASS' if ok else 'FAIL'} #{i} {name}: {detail}")
                fails += not ok
            await asyncio.sleep(0.2)
            fails += await drain_stray(cl, f"round {i}")
        info = await bc.read_gatt_char(INFO); print("info:", info.decode(errors="replace"))
    print(f"\nSTRESS {'PASSED' if not fails else f'FAILED: {fails} failure(s)'}")
    return 1 if fails else 0


async def scan_only(a):
    """v6: scan for a.scan seconds, print every device seen, exit. Never connects.
    Rows are marked '*' when the device advertises the ble_json service UUID or its name contains --name."""
    from bleak import BleakScanner
    want = (a.name or "").lower()
    print(f"scan-only: scanning {a.scan:.0f}s (no connect)")
    devs = await BleakScanner.discover(timeout=a.scan, return_adv=True)
    rows = []
    for d, adv in devs.values():
        n = adv.local_name or d.name or ""
        ours = SVC in [u.lower() for u in (adv.service_uuids or [])] or bool(want and want in n.lower())
        rows.append((ours, n, adv.rssi, d.address))
    rows.sort(key=lambda r: (not r[0], -(r[2] if r[2] is not None else -999)))
    print(f"{'':1} {'name':32} {'rssi':>5}  address")
    for ours, n, rssi, addr in rows:
        print(f"{'*' if ours else ' '} {n!r:32} {rssi if rssi is not None else '?':>5}  {addr}")
    hits = sum(1 for r in rows if r[0])
    print(f"{len(rows)} device(s), {hits} matching the ble_json service or name~{a.name!r} (marked *)")
    return 0 if hits else 1


async def main(a):
    from bleak import BleakClient
    if a.repro: return await repro(a)
    if a.stress: return await stress(a)
    dev = await find(a.name, a.scan)
    if not dev: print("no device found"); return 2
    async with BleakClient(dev) as bc:
        cl = Client(bc)
        print(f"connected, ATT MTU {bc.mtu_size} -> chunk {cl.chunk} B")
        info = await bc.read_gatt_char(INFO)
        print(f"info characteristic: {info.decode(errors='replace')}")
        await bc.start_notify(TX, cl.on_notify)
        await asyncio.sleep(0.5)                         # first push arrives after subscribing

        if a.send:
            r, n, dt, _ = await cl.request(json.loads(a.send), rid="cli")
            print(json.dumps(r, indent=1)[:4000]); return 0
        if a.listen:
            print(f"listening {a.listen}s; change something with the button or web UI...")
            await asyncio.sleep(a.listen); print(f"{cl.pushes} state pushes"); return 0

        fails = 0
        r, n, dt, _ = await cl.request({"rq": "si"}, rid="si")
        orig = r["state"]
        print(f"  si: state+info {n} B in {dt*1000:.0f} ms; ver {r['info'].get('ver')}, leds {r['info'].get('leds',{}).get('count')}, freeheap {r['info'].get('freeheap')}")
        for rid, body in (("on", {"on": True, "bri": 128}), ("ps", {"ps": 1}), ("v", {"bri": 90, "v": True})):
            r, n, dt, sent = await cl.request(body, rid=rid)
            ok = r.get("success") or "state" in r
            fails += not ok
            print(f"  {'PASS' if ok else 'FAIL'} {json.dumps(body)} -> {list(r.keys())} {n} B, {dt*1000:.0f} ms")
            await asyncio.sleep(1.0)

        # large request (>2 KB): set all 128 LEDs individually, then restore the original state
        leds = []
        for i in range(128): leds += [i, [(i * 2) % 256, 255 - (i * 2) % 256, 64]]
        big = {"seg": {"id": 0, "i": leds}, "v": True}
        r, n, dt, sent = await cl.request(big, rid="big", timeout=20)
        ok = "state" in r; fails += not ok
        print(f"  {'PASS' if ok else 'FAIL'} large write {sent} B up, {n} B back in {dt*1000:.0f} ms ({sent/dt/1024:.1f} KiB/s)")
        await asyncio.sleep(2)
        r, n, dt, sent = await cl.request(dict(orig, v=True), rid="restore", timeout=20)
        ok = "state" in r; fails += not ok
        print(f"  {'PASS' if ok else 'FAIL'} restore original state ({sent} B)")

        # large responses
        for rq in ("eff", "info", "pal"):
            r, n, dt, _ = await cl.request({"rq": rq}, rid=rq, timeout=20)
            ok = "error" not in r; fails += not ok
            print(f"  {'PASS' if ok else 'FAIL'} rq={rq}: {n} B in {dt*1000:.0f} ms ({n/dt/1024:.1f} KiB/s)")

        # error paths
        fails += not await cl.expect_error(frame(b'{"on":tru', cl.chunk), 9, "malformed JSON")
        fails += not await cl.expect_error(frame(b'x' * 10, cl.chunk, declared_len=9000), 40, "oversize declared length")
        ch = frame(json.dumps({"bri": 100, "pad": "y" * 1600}).encode(), cl.chunk)
        if len(ch) >= 3:
            fails += not await cl.expect_error([ch[0]] + ch[2:], 41, "dropped chunk (sequence gap)")
        fails += not await cl.expect_error([frame(b'{"bri":10' + b' ' * 1200 + b'}', cl.chunk)[0]], 43, "unfinished message timeout")
        r, *_ = await cl.request({"rq": "nope"}, rid="nope"); ok = r.get("error") == 4; fails += not ok
        print(f"  {'PASS' if ok else 'FAIL'} unknown rq -> error {r.get('error')}")

        print(f"\npushes seen: {cl.pushes}. Now change state from the web UI/button for 10 s:")
        p0 = cl.pushes; await asyncio.sleep(10)
        print(f"  {cl.pushes - p0} pushes from other sources")
        print(f"\n{'ALL PASS' if not fails else f'{fails} FAIL(S)'}")
        return 1 if fails else 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="Butterfly", help="substring of the advertised name")
    ap.add_argument("--scan", type=float, default=8)
    ap.add_argument("--send", help="send one JSON body and print the reply")
    ap.add_argument("--listen", type=float, help="only print state pushes for N seconds")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--repro", action="store_true", help="reproduce the v1 0x11 bug: si, write, write, reconnect, write")
    ap.add_argument("--stress", type=int, help="N rounds of rq=si + a small write on one connection")
    ap.add_argument("--scan-only", action="store_true", help="scan for --scan seconds, print name/RSSI/address, exit without connecting")
    a = ap.parse_args()
    if a.selftest: selftest(); sys.exit(0)
    if a.scan_only: sys.exit(asyncio.run(scan_only(a)))
    sys.exit(asyncio.run(main(a)))
