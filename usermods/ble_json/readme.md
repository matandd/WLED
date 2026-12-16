# ble_json: WLED JSON API over Bluetooth LE

A self-contained WLED usermod (NimBLE-Arduino 2.5.2) that accepts the same JSON body as `POST /json/state`
over BLE and notifies the state back. Written from scratch for the butterfly pendant (WLED 16.0.1, ESP32-C3).
No WLED core files are changed. It follows the approach blazoncek suggested in wled/WLED#4774: call WLED's own JSON
functions (`deserializeState`, `serializeState`, `serializeInfo`) directly.

## Build

```ini
[env:butterfly_c3_blejson]
extends = env:butterfly_c3
custom_usermods =
  audioreactive dualboot wowautoswitch
  ble_json = symlink:///workspace/pendant-wled/ble-plan/usermods/ble_json
build_flags = ${env:butterfly_c3.build_flags} -fno-common -D CONFIG_BT_NIMBLE_MAX_CONNECTIONS=1
```

Optional defines: `BLEJSON_MAX_RX` (default 8192), `BLEJSON_MAX_TX` (16384), `BLEJSON_DEFAULT_ENABLED` (true).

## GATT

| Attribute | UUID | Properties |
|---|---|---|
| Service "WLED BLE JSON" | `6f0e0001-a3c4-4b8e-9d3e-1d7a5e0c2b10` | primary, in the advertisement |
| RX (requests) | `6f0e0002-a3c4-4b8e-9d3e-1d7a5e0c2b10` | write, write without response (max 512 B per write) |
| TX (responses + state pushes) | `6f0e0003-a3c4-4b8e-9d3e-1d7a5e0c2b10` | notify |
| INFO (device summary) | `6f0e0004-a3c4-4b8e-9d3e-1d7a5e0c2b10` | read, unframed JSON < 512 B |

Advertising: flags + the 128-bit service UUID in the advertisement, complete local name in the scan response.
The name is the usermod's `name` setting, or WLED's server description (`Butterfly-WLED`) when that's empty,
and it changes live. Interval 200–300 ms. Peripheral only, one connection, advertising restarts on disconnect. No pairing.

INFO example: `{"pv":1,"name":"Butterfly-WLED","ver":"16.0.1","leds":128,"mac":"a1b2c3d4e5f6","maxrx":8192,"maxtx":16384}`

## Framing (both directions)

A message is a UTF-8 JSON object. It's sent as one or more chunks, each one ATT write or notification:

```
byte 0        : flags | seq   0x80 = START, 0x40 = END, low 6 bits = sequence (0 on START, +1 per chunk, wraps at 64)
bytes 1..2    : START chunk only: total JSON length, uint16 little-endian
rest          : JSON bytes
```

- Chunk size: writes from the client may use up to ATT MTU - 3 (max 512). Notifications from the device are at most
  240 B per chunk (header included) even when the MTU is larger, so one notification fits one HCI fragment and a
  couple of NimBLE mbufs (v1 sent 512 B chunks and starved the host's mbuf pool). Clients must reassemble by the
  START/END flags and must not assume a chunk size. The device asks for MTU 517; iOS usually settles at 185, and 23 works too.
- A one-chunk message has header `0xC0` followed by the length.
- The receiver checks the declared length up front (oversize is rejected on the first chunk) and on END.
  The sequence number catches chunks lost with write-without-response.
- A new START aborts an unfinished message. A message with no chunk for 3 s is dropped (error 43).
- Send one request at a time and wait for its reply. A second complete request while one is still pending gets error 2.

## Requests

The body is exactly what `POST /json/state` takes (`POST /json` is the same handler in WLED). Two optional
BLE-only keys are stripped before WLED sees the body:

- `"rid"`: string or int, echoed in the reply so the client can match it.
- `"rq"`: what to send back. One of `state`, `info`, `si` (state+info), `eff` (effect names), `pal` (palette names).

| Request | Reply |
|---|---|
| `{"on":true,"bri":128,"rid":1}` | `{"success":true,"rid":"1"}`, then a state push |
| `{"ps":1}` | `{"success":true}`, then a push once the preset applies |
| `{"bri":90,"v":true}` | `{"state":{...}}` (same as HTTP `v`) |
| `{"rq":"si"}` | `{"state":{...},"info":{...}}` |
| `{"rq":"eff","rid":"e"}` | `{"effects":[...],"rid":"e"}` |
| `{"ble":{"on":false}}` | turns BLE off at runtime (not saved). `"on":"t"` toggles |

State pushes `{"state":{...}}` (no `rid`) go out on TX whenever WLED's state changes from any source: BLE, web UI,
button, presets, playlists. Bursts are merged: sent 60 ms after the last change, or at most 250 ms after the first.
A push also goes out right after the client subscribes.

Errors: `{"error":<code>[,"rid":"..."]}`

| Code | Meaning |
|---|---|
| 2 | busy: previous request not processed yet |
| 4 | unknown `rq` |
| 9 | body is not a JSON object |
| 40 | declared length > 8192 |
| 41 | sequence error (lost/out-of-order chunk, or continuation without START) |
| 42 | byte count ≠ declared length |
| 43 | message not finished within 3 s |
| 44 | reply would exceed 16 KB |

## Not exposed

Not exposed on purpose: `/json/cfg`, Wi-Fi credentials and other settings, presets.json file access, OTA, reboot.

## Config (cfg.json → usermod settings page)

`"BLE JSON": {"enabled": true, "name": ""}`

## Threading

NimBLE callbacks (host task) only reassemble chunks into a buffer and hand complete messages to `loop()` through a
mutex. `loop()` takes WLED's JSON buffer lock (`requestJSONBufferLock`, the same lock the HTTP and WebSocket handlers
use), parses into `pDoc`, and calls `deserializeState()`. That call already invokes `stateUpdated()` when something
changed (which notifies WebSocket clients and usermods), so the usermod doesn't call it a second time.
`onStateChange()` may run on the async web task, so it only sets an atomic flag. Notifications go out from `loop()`,
4 chunks per pass, and a chunk that fails for lack of buffers is retried on the next pass. Before each chunk the
usermod checks `os_msys_num_free()` and sends nothing while fewer than 5 mbufs are free, so ATT write responses always
have buffers. On connect and disconnect all RX/TX/push state is dropped.

## Self-checks (v2)

`loop()` restarts advertising if the device is neither connected nor advertising for 1.5 s, and restarts the BLE stack
if the mbuf pool stays depleted for 4 s while nothing is being sent. Both log a line on USB serial
(`[ble_json] not advertising ...`, `[ble_json] restarting BLE stack: ...`). `/json/info` → `u` shows `BLE msys free`
(now/total, lowest seen), `BLE tx ok/fail` and `BLE restarts`.

## Wi-Fi coexistence

ESP-IDF needs Wi-Fi modem sleep while Bluetooth runs. When BLE is enabled, the usermod clears WLED's
"Disable WiFi sleep" flag at runtime (in `readFromConfig`, before Wi-Fi starts, and again in `loop()`). The saved
setting isn't changed.

## Free heap

At start the usermod prints `[ble_json] started as '<name>', heap A -> B (BLE uses N B)` to USB serial. It also
shows "BLE JSON" and "BLE heap use" in `/json/info` → `u` (the Info page).

## Source layout and tests

`ble_json_core.h` holds the protocol state machine (RX reassembly, hand-off to the main task, TX chunking, push
coalescing) with no NimBLE or WLED dependency. `ble_json.cpp` wires it to NimBLE and WLED's JSON functions.
`test/run_tests.sh` compiles the core natively with a mock link and mock WLED handler and replays the board-test
sequence (si, writes, framing errors, push, disconnect/reconnect). `test/v2/ble_json_core.h` is the v2 logic and
must fail the test; the current header must pass. Needs a C++17 compiler (`CXX="python3 -m ziglang c++"` works).

## Boot and advertising

BLE starts from `loop()`, not `setup()`, and only after the Wi-Fi radio is actually up:
`blejsonWifiReady` waits for an `AP_START` or `STA_START` event that occurs *after* WLED's first
`initConnection()` (which does `WiFi.mode(WIFI_MODE_NULL)`), then 400 ms. A `STA_START` from setup()'s
`WiFi.mode(WIFI_STA)` is ignored. If the pendant Wi-Fi toggle is already off, a 500 ms grace is enough.
Fallback is 6 s if the event never arrives.

The 31-byte advertisement holds flags + the 128-bit service UUID (21 B). The device name is in the scan
response. Advertising is 100–150 ms for the first 30 s (discovery), then 300–500 ms. Software coexistence
is on (`CONFIG_SW_COEXIST_ENABLE`); the usermod prefers Bluetooth for that 30 s window, then balance.
Estimated extra average current of the fast window vs the slow one is about 1–2 mA (short adv PDUs); the
AP itself is still ~90 mA.

The watchdog uses `ble_gap_adv_active()`. It restarts advertising if GAP is down and nobody is connected,
and it may bounce (stop+start, rate-limited to 2 s) on a Wi-Fi mode change or AP/STA start. It does **not**
periodically kick while GAP reports active (v4 did, every 10 s, and scans missed the device).
`/json/info` → `u` reports `advertising` only when GAP is active; otherwise `idle`.
`test/test_adv.cpp` covers the ready-policy, a false GAP query, and the "no periodic kick" bounce rules.

## BLE name over JSON (v6)

The advertised BLE name can be read and changed in the JSON state, over BLE and over serial JSON:

- Read: `state.ble.name` is the effective advertised name (the custom name, or WLED's server description when none is set).
  BLE: `{"rq":"state"}` or `{"rq":"si"}`. Serial: `{"v":true}` (serial only replies when the request asks for a state response).
- Set: `{"ble":{"name":"Butterfly-Test"}}`. Saved to `/cfg.json` the same way the usermod settings page saves it
  (`configNeedsWrite`, written by WLED's main loop), so it survives a reboot. The new name is applied to the scan
  response right away, without a reboot; while a client is connected it shows up once advertising resumes.
- `{"ble":{"name":""}}` clears the custom name and goes back to WLED's server description.
- Rules: a JSON string of 1–29 bytes (the scan-response limit), valid UTF-8, not only spaces, no control characters,
  no `"` and no `\`. A rejected name leaves the stored name unchanged. Over BLE the reply is `{"error":9,...}`;
  over serial the log shows `[ble_json] name rejected (reason N)` and a requested state reply carries `"error":9`.
  Reason codes: 2 not a string, 3 too long, 4 bad character / invalid UTF-8, 5 only spaces.

The startup log now prints `coex_prefer_bt rc=0` (an `esp_err_t` return code, 0 = OK) instead of `coex_bt 0`.
`tools/ble_json_client.py --scan-only [--scan N]` scans, prints name/RSSI/address and exits without connecting.
