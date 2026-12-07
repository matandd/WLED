# Board test: butterfly_c3_blejson (for Pendant Bring-up)

Image (v5, boot advertising without the v4 10 s kick): `ble-plan/results/butterfly_c3_blejson_v5.bin`,
1,474,672 B, sha256 `9ffbb3bb34075ce5026ae4fd85d45f8387a65efe15aefd3675cc8759430128b2`.
(Trim variant: `butterfly_c3_blejson_trim_v5.bin`, 1,359,184 B, sha256 `6ce74ba0992709b65fe14090a38957654cd68960d90b77bd11b0516491db2bfe`.
Earlier: v1 ATT 0x11, v2/v3 stuck-busy then missing boot advertising, v4 on-air only after a periodic kick.)
It's an app image for the WLED slot (ota_1 @ 0x190000, 0x180000 B). Flash it the way the current WLED app is
flashed, keep LittleFS (ledmap) as is, and back up `cfg.json`/`presets.json` first.
Client: `ble-plan/tools/ble_json_client.py` (copy to the Mac, `pip install bleak` in a venv).

0. **Boot advertising** (run first, on a fresh power-cycle or reset, *before* any BLE off/on toggle):
   After reset, wait ~5 s, then `python ble_json_client.py --scan 8`. Record time-to-discovery from reset (serial `rst:`).
   Expect a find well under 10 s (v4 was 13–21 s, only after a 10 s kick). Repeat three times.
   Serial should show `adv interval 160-240 (100-150 ms)`, `set_data 1`, `set_rsp 1`, `adv start 1`, `gap_active 1`.
   A `wifi radio` bounce shortly after start is OK; there must be **no** `periodic kick` lines, and `/json/info` `u` at uptime > 60 s should show `0 kick` / a small `bounce` count (not one every 10 s).
   A run that only works after `{"ble":{"on":false}}` / `true` is a fail.
0a. **Steady-state discovery** (uptime > 60 s, not connected): ten 4 s scans, count hits. v3-after-toggle found every scan immediately; v4 was patchy (one hit in 40 s). Expect most or all of the 10 to find it.
0b. **Regression for the v1/v2 bugs** (run first): `python ble_json_client.py --repro` → expect `REPRO PASSED`
   (si, write, write, unknown-rq error, disconnect, rescan up to 10 s finds the device, write, si, write; every reply is
   checked for content and rid, and stray error replies fail the run). Then
   `python ble_json_client.py --stress 200` → expect `STRESS PASSED` (replies verified, not just ATT success). Keep the USB serial log open: any
   `[ble_json] not advertising` or `[ble_json] restarting BLE stack` line means the self-check had to step in; paste it.
   `/json/info` → `u` shows `BLE msys free` (lowest seen), `BLE tx ok/fail`, `BLE restarts`. `leds` in the INFO
   characteristic must read 128.
1. **Boot**: USB serial shows `[ble_json] started as 'Butterfly-WLED', heap A -> B (BLE uses N B)`. Record A, B, N.
   Then check `/json/info` → `freeheap` with an iPhone on the AP, and compare with the same reading on the current image.
   Pass: freeheap stays above about 60 KB with audioreactive running.
2. **Unchanged behavior**: LEDs on both chains, butterfly ledmap, mode button, audioreactive reacts to sound,
   AP `Butterfly-WLED` reachable, web UI at 4.3.2.1 loads, Wi-Fi toggle still works.
3. **Discovery**: nRF Connect on the iPhone shows `Butterfly-WLED` with service `6f0e0001-…`. Connect and read the
   INFO characteristic.
4. **Client run**: `python ble_json_client.py` → expect `ALL PASS`. Record the MTU, large-write speed, and `rq=eff` size and time.
5. **Pushes from other sources**: run `python ble_json_client.py --listen 60`, change brightness/effect in the web UI and
   press the mode button. Each change should print one push. Drag a slider: pushes are merged, not a flood.
6. **Concurrent writers**: drag the web UI brightness slider while running
   `--send '{"bri":200}'` in a loop (`for i in $(seq 50); do …; done`). No crash or reboot, and the final state matches the last command.
7. **Disconnect mid-message**: start the client's large write and switch Mac Bluetooth off halfway. The device keeps
   running, re-advertises within about 1 s, and the next connection works.
8. **LED timing under BLE load**: during `rq=eff` and large writes, watch for visible stutter or flicker in a running effect.
9. **Coexistence**: phone on the AP streaming the web UI (Peek on) while the BLE client runs. Both stay responsive.
10. **Current draw** (the actual goal): measure average battery current with (a) the current image, AP on;
    (b) this image, AP on, BLE idle; (c) this image, AP off with the Wi-Fi toggle, BLE advertising; (d) the same with BLE connected.
11. **BLE off/on**: `--send '{"ble":{"on":false}}'` drops the link and stops advertising. Turn it back on from the web UI
    with JSON `{"ble":{"on":true}}` (Info page or `curl -X POST 4.3.2.1/json/state`). It comes back without a reboot.
12. **Reboot persistence**: the usermod settings page shows "BLE JSON: enabled, name". Set the name to `Butterfly`,
    save, and the advertised name changes. After a reboot it stays.
