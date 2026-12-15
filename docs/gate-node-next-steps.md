# Gate node: status, next steps and tests

As of 2026-12-14. The gate node is the Heltec WiFi LoRa 32 V2 that runs on its own (LoRaWAN, LiPo + solar) and shows in HA as **Gate Node**.

## Where things stand

| Area | Status |
|---|---|
| Firmware | **v22** (2026-12-14 13:22), on its LiPo, left to charge for a day from 3.81 V / 52% (13:25) |
| LoRaWAN | Joined, both gateways hear it, SF10. Check-ins, time from HA, settings round trip all working |
| HA device | Open gate, day/off-hours check-in settings, battery V/%, RSSI/SNR, board temperature, free heap, motion (RCWL-0516), restart reason, firmware updates |
| Wi-Fi updates | Working. v15 joins the **strongest** AP (was stuck on a weak AP at -86 dBm). Out of range it opens WPA2 hotspot **gate-node** at http://192.168.4.1/ after 45 s (password in your password store) |
| Bluetooth | **Silverado paired** (AA:BB:CC:DD:EE:FF, shows as "Gate" in the truck's Phones list). The node starts the pairing itself (v17), since GM only waits for a phone. Pairing is accepted only inside the HA window (v20). TX power +9 dBm (v22) |
| Car detection | **Works** (test mode, v18/v19): truck on = authenticated connect in ~0.2 s, also with Android Auto on the phone; truck off = no answer, every check. Range ~26 ft outdoors at default power; ~20 ft is enough at the gate. Radar-triggered detection not built yet (radar board not here) |
| OLED | HA switch "OLED display" for testing (60 min, then off): clock, battery V/%, °F, gateway + node RSSI, IP, Bluetooth state |
| Battery reading | Fixed in v16 (VBAT divider switched by GPIO21); LiPo on the JST socket. **Meter comparison not done yet** |
| ChirpStack / a phone LoRaWAN app | Decoders on both device profiles; a phone LoRaWAN app on the phone shows decoded data |

## Next steps, in order

1. ~~Car pairing test~~ **done for the Silverado 2026-12-14**; Mazda still to pair.
2. ~~LiPo on the Heltec~~ done.
3. **Battery reading** (after the day of charging): compare HA "Battery V" to a multimeter on the LiPo.
4. **Solar charging**: panel → LM2596 (set to 5.0 V **before** connecting) → TP4056 → LiPo.
5. **Range test at the gate**: check-ins still arriving, RSSI/SNR in HA.
6. **Hotspot update at the gate**: proves updates work out of Wi-Fi range.
7. **Mount and wire the relay** to the gate controller; test Open gate.
8. **When the radar board arrives**: radar-triggered car detection by Bluetooth bond (the v18/v19 check: authenticated SPP connect on channel 1 to a bonded car; opens only for a paired car). Decided 2026-12-14 to KEEP the radar: always-on Bluetooth is estimated at 45-60 mA vs ~5-10 mA radar-gated. HFP not needed (the Silverado accepted SPP-only).

## Tests

### 1. Car pairing (Silverado, then Mazda)
1. Put the node near the car on a USB power bank (it runs on USB alone).
2. HA → Gate Node → turn on **Bluetooth pairing**.
3. In the car: Bluetooth → add device → pick **Gate**. Accept the code if asked (PIN 0000 if it asks for one).
4. **Pass**: HA "Last pairing" shows "paired <car name> …", "Paired devices" lists it, and the pairing switch turns itself off within ~15 s.
5. Note whether the car says "connected", keeps retrying, or complains about no phone features. That decides whether HFP is needed.
6. Remove the car in HA: **Bluetooth device** → pick it → **Forget selected Bluetooth device**. Re-pair afterwards.

### 2. Battery
1. LiPo on the JST socket (polarity checked), USB unplugged.
2. **Pass**: HA "Battery V" within ~0.1 V of a meter; node keeps checking in on battery alone.
3. Plug USB back in: voltage should climb (charging).

### 3. Solar
1. Panel → LM2596 at 5.0 V → TP4056 → LiPo, in sun.
2. **Pass**: TP4056 red (charging) LED, HA battery voltage rises over an hour.

### 4. Range at the gate
1. Mount temporarily at the gate, on battery.
2. **Pass**: HA "Online" stays on, check-ins at the set interval, RSSI/SNR recorded; "Gateways" shows at least one.

### 5. Hotspot update at the gate
1. HA → **Wi-Fi update mode** on. Out of the configured Wi-Fi range, within ~1 min HA "Web page" shows "hotspot gate-node: http://192.168.4.1/".
2. Phone → join **gate-node** (password in your password store) → open http://192.168.4.1/ → upload `firmware.bin` from the latest `node-vN` release.
3. **Pass**: HA "Firmware" shows the new version. Wi-Fi turns itself off after 30 min (or switch it off).

### 6. Gate relay
1. With the relay wired to the controller's push-button input: HA → **Open gate**.
2. **Pass**: gate opens; HA shows the open result.

## Useful facts
- Firmware release: bump `FW_VERSION`, commit, then `~/src/gate-opener/tools/node-release.sh "notes"`; HA offers it under Gate Node → Firmware.
- USB flash (bench): `~/.local/bin/esptool --port /dev/ttyUSB0 -b 460800 write-flash 0x10000 gate-node-vN.bin` on home (stop the serial logger first).
- Wi-Fi and Bluetooth can't run together on this chip; the firmware makes them take turns.
- Wi-Fi password in HA: type it, press **Save Wi-Fi settings**; the box empties afterwards and "Wi-Fi settings" confirms what was sent.
