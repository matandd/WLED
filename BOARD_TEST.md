# Board test: butterfly_c3_blejson (for Pendant Bring-up)

Image: `ble-plan/results/butterfly_c3_blejson.bin`, 1,471,824 B,
sha256 `eab10fac25e1bbbae49d59d01874d71eb9843e2ab4b7d8ba3cad20b274ba01a2`.
It's an app image for the WLED slot (ota_1 @ 0x190000, 0x180000 B). Flash it the way the current WLED app is
flashed, keep LittleFS (ledmap) as is, and back up `cfg.json`/`presets.json` first.
Client: `ble-plan/tools/ble_json_client.py` (copy to the Mac, `pip install bleak` in a venv).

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
