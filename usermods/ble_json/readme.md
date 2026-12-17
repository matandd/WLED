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

INFO example (protocol v2): `{"pv":2,"name":"Butterfly-WLED","ver":"16.0.1","leds":128,"mac":"a1b2c3d4e5f6","maxrx":8192,"maxtx":16384,"feat":["http","si-push","fxdata","palx","nodes","cfg","pins","net"]}`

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

State pushes (no `rid`) go out on TX whenever WLED's state changes from any source: BLE, web UI,
button, presets, playlists. Bursts are merged: sent 60 ms after the last change, or at most 250 ms after the first.
A push also goes out right after the client subscribes. From protocol v2 a push is the same object the WebSocket
broadcasts:

```json
{"state":{...},"info":{...}}
```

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

## App transport (protocol v2)

`pv` in INFO is 2. `feat` lists what this build adds on top of the v1 requests above. One request at a time
still applies. `rid` is echoed on object replies. A bare JSON array (`fxdata`) cannot carry `rid`; match it
as the reply to the one request in flight.

### JSON reads

These are the documents the web UI fetches. Object replies include `rid` when the request sent one.
`eff` and `pal` stay wrapped, which is **not** the bare array HTTP returns; the app unwraps `.effects` and
`.palettes`. Everything else matches the HTTP body.

| Request | Reply |
|---|---|
| `{"rq":"fxdata","rid":7}` | `["mode data after @", ...]` (same bytes as `GET /json/fxdata`) |
| `{"rq":"palx","page":3,"rid":8}` | `{"m":8,"p":{"0":[...], ...},"rid":"8"}` |
| `{"rq":"nodes","rid":9}` | `{"nodes":[...],"rid":"9"}` |
| `{"rq":"cfg","rid":10}` | the `GET /json/cfg` object. Passwords are not in it (lengths only), same as HTTP, and this read is not PIN-gated |
| `{"rq":"pins","rid":11}` | `{"pins":[...],"rid":"11"}` |
| `{"rq":"net","rid":12}` | `{"networks":[...],"rid":"12"}`. An empty list means a scan was just started; ask again |
| `{"rq":"si"}` | `{"state":{...},"info":{...}}` |

`{"lv":true}` does nothing over BLE. Live preview is handled only by the WebSocket server.

### Tunnel

`{"rq":"http","rid":10,"m":"GET","p":"/presets.json"}`

`m` is `GET` or `POST`. `p` is the path and optional query. `b` is the form body for a settings save
(`application/x-www-form-urlencoded`).

| Request | What it does |
|---|---|
| `GET /presets.json`, `/cfg.json`, `/holidays.json`, `/skin.css`, other files | file bytes. Paths containing `..` or `sec` (so `/wsec.json`) are rejected |
| `GET /settings/s.js?p=N` | the script `serveSettingsJS` would send, including `function GetV(){...}`. `p` above 0 needs the settings PIN when one is set |
| `POST /settings/wifi`, `leds`, `ui`, `sync`, `time`, `sec`, `um`, `2D` | `handleSettingsSet()` with the form fields. Same PIN rule as Wi-Fi. No subnet check (there is no client IP) |
| `GET /settings/lock` | locks settings when a PIN is set |
| `GET /reset` | sets `doReboot` |

Reply when the body fits in one message:

```json
{"rid":"10","st":200,"ct":"application/json","b":"{...file or html...}"}
```

A body whose worst-case JSON escape would not fit in `maxtx` (anything over 2048 bytes, including `presets.json`) is sent only as base64 pages. The file is read a few dozen bytes at a time into one fixed 16 KB TX slot. Pages are not queued ahead, so a transfer cannot allocate the whole reply. If the largest free heap block cannot hold the next RX reassembly, the reply is `{"error":3}` instead of aborting. A second request while one page-stream is in progress waits in the single RX slot; a third gets error 2.

When `b` would make the message larger than `maxtx` (16384), the body is split into base64 pages of about 12 KB.
Concatenate the decoded pages:

```json
{"rid":"10","st":200,"ct":"application/json","off":0,"more":true,"b64":"..."}
{"rid":"10","st":200,"ct":"application/json","off":12153,"more":false,"b64":"..."}
```

`st` is the HTTP status: 200, 401 (wrong or missing PIN), 403 (Wi-Fi only), 404, 405, 413, 501.
A settings save's `b` is a small HTML message page (`text/html`) with the same heading the Wi-Fi UI shows.
OTA (`/update`), the file editor (`/edit`), live preview (`/liveview`) and uploads (`/upload`) answer 403.
They stay on Wi-Fi.

Oversized JSON `rq` replies (not the tunnel) use this same paged envelope. The decoded pages are the JSON
text the single reply would have been.

### Settings PIN

There is no BLE pairing and no extra BLE PIN. If WLED's settings PIN is set, `s.js` with `p > 0` and
settings saves use the same `correctPIN` flag as Wi-Fi, including the 3 s retry cooldown. Unlock with
`POST /settings/leds` (or whichever page was locked) and `b` set to `PIN=1234`. A correct PIN returns
`st` 200 and a "PIN accepted" message page; Wi-Fi instead returns the settings HTML, which the app
already has bundled. `GET /json/cfg` on Wi-Fi is not PIN-gated, and neither is `rq` `cfg`.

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
sequence (si, writes, framing errors, push, disconnect/reconnect). `test/v2/ble_json_core.h` is the old RX state
machine and must fail that test; the current header must pass. `test/test_app.cpp` checks the app-transport
routes, form decoding and paged replies. Needs a C++17 compiler (`CXX="python3 -m ziglang c++"` works).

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

## Wi-Fi radio policy (butterfly_c3_blejson and _trim)

These two builds define `PENDANT_WIFI_BOOT_OFF`. Other builds, including `butterfly_c3` without BLE, keep the older NVS on/off memory.

- **Boot:** the radio is fully off (`WiFi.mode(WIFI_OFF)`). No AP, no STA, no ESP-NOW, no reconnect loop. BLE advertising and this JSON service still start. A saved "Wi-Fi on" is ignored, and holding the button while powering up does not force Wi-Fi on.
- **On:** a 2–5 s button hold (release before the 5 s firmware switch), or `{"wifi":{"on":true}}` over BLE or serial. That opens the `Butterfly-WLED` AP and, if a STA network is configured, also starts that connection. `info.wifi.on` is `true`. Coexistence switches to `ESP_COEX_PREFER_BALANCE`.
- **Off:** the same button hold, `{"wifi":{"on":false}}`, or the idle timer. Coexistence returns to `ESP_COEX_PREFER_BT`. A connected BLE client is not disconnected; advertising is not bounced while a client is connected.
- **Auto-off:** default 10 minutes, usermod setting `BLE JSON` → `wifiAutoOffMin` (0 = never). A minute counts as idle only when **both** are true the whole time: no station is associated to the AP, and this device has seen no HTTP request and no WebSocket connect/data (STA-side; a WebSocket `p` ping counts). Either one resets the window. Being associated to a home router with nobody talking HTTP or WebSocket does **not** count as a client.
- **Wi-Fi-only routes** (`/update`, `/edit`, `/upload`, `/liveview`) still answer `st` 403. The text says to send `{"wifi":{"on":true}}`.
- `handleConnection()`, `initAP()` and `initConnection()` return immediately while the radio is off, so AP fallback, ESP-NOW and Improv scans cannot start it.

Hands-on, with a USB serial log:

1. Boot and confirm `[pendant] boot Wi-Fi off` and that a phone does not see the `Butterfly-WLED` AP. BLE still advertises. Current should drop by roughly the AP's ~90 mA versus Wi-Fi left on.
2. Hold the button 2–5 s (release before 5 s). The AP appears, the flash is blue, and the log shows `coex balance`. Press again: AP gone, amber flash, `coex prefer_bt`, and the BLE link stays up.
3. Turn Wi-Fi on and leave it with no phone on the AP and no page/WebSocket open. After 10 minutes the log says `Wi-Fi off: no AP station and no HTTP/WS` and the AP disappears. Open the web UI once during that window and the 10 minutes start over.
4. With Wi-Fi off, `{"wifi":{"on":true}}` over BLE. `{"rq":"info"}` then shows `"wifi":{"on":true,...}`. A tunnel `GET /update` while Wi-Fi is off returns 403 and the hint above.
