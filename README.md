# gate-opener

Hands-free driveway license-plate recognition on a Raspberry Pi, with local acceptance decisions, GPIO relay control, and LoRaWAN communication to Home Assistant. The gate-to-house link does not require Wi-Fi.

The repository also includes a **standalone Heltec gate node** for remote relay control without the Raspberry Pi recognition pipeline.

Write-ups:

- [A hands-free gate opener: license plate recognition at the edge, LoRa back to Home Assistant](https://kevinsaye.wordpress.com/2026/12/13/a-hands-free-gate-opener-license-plate-recognition-at-the-edge-lora-back-to-home-assistant/) (the Raspberry Pi plate reader: `pi/`, `firmware/`, `bridge/bridge.py`)
- [Gate opener, take two: one $25 LoRa board, Bluetooth instead of license plates](https://kevinsaye.wordpress.com/2026/12/15/gate-opener-take-two-one-25-lora-board-bluetooth-instead-of-license-plates/) (the standalone gate node: `node/`, `bridge/node_bridge.py`)

Every key, password, device id and address in this repository is a placeholder. Put your own in `secrets.h` (copied from `secrets.example.h`), `bridge/.env` and `bridge/docker-compose.yml`.

## Status and limitations

Components have been bench-tested, but physical gate movement and gate-controller wiring are not documented as verified.

- LoRaWAN joins, camera operation, remote settings, stale-command rejection, and a Home Assistant–triggered GPIO pulse are documented as working.
- The latest documented standalone-node firmware is **v22**, which sets classic Bluetooth transmit power to the ESP32 maximum of **+9 dBm**.
- Experimental Bluetooth tests detected a Silverado at approximately **26 ft outdoors using default transmit power**. Authenticated connections took approximately **0.2 seconds with the truck on**, versus **5–7-second timeouts with it off**.
- **Bluetooth-based automatic gate opening is not implemented.** Car detection is a test mode; radar-triggered Bluetooth detection remains a planned step.
- Battery-meter comparison, solar charging validation, gate-site LoRaWAN range, and physical relay operation remain validation tasks.

See the [gate-node status and test plan](docs/gate-node-next-steps.md).

## Features

### Raspberry Pi recognition system

- YOLOv9 plate detection and `fast-plate-ocr` recognition.
- Local SQLite accepted-plate list and observation history.
- Default acceptance rule: an exact accepted-list match, OCR confidence of at least `0.95`, and three consecutive reads of the same plate.
- Per-plate consensus tracking for multiple cars in view.
- USB camera, RTSP stream, and video-file inputs.
- Motion-gated inference using the newest frame from a background reader.
- Motion-dependent person, vehicle, and animal detection using YOLOX-tiny.
- GPIO17 relay pulses for accepted plates and fresh remote-open requests.
- Home Assistant MQTT discovery, accepted-plate management, aliases, recent events, and diagnostics.
- Status page on port `8080`, with plate-decision captures and JSON sidecars.
- GPS position/time and DHT22 enclosure temperature/humidity reporting.
- Remote Pi reboot, health requests, camera reboot, Tailscale control, and timed modem Wi-Fi control.

### Standalone gate node

- Heltec WiFi LoRa 32 V2 firmware with OTAA and light sleep between check-ins.
- Default check-ins every 10 seconds from 07:00 to 22:00 and every 30 seconds off-hours.
- Configurable check-in intervals, daytime hours, and relay pulse duration.
- Freshness checks on remote-open commands and bridge-provided time synchronization.
- Battery voltage and approximate LiPo charge reporting.
- RCWL-0516 radar motion reporting and trigger counts.
- Radar-triggered early check-ins, limited to one every five seconds.
- Restart reason, free heap, and SX1276 temperature reporting.
- Timed Wi-Fi update mode and Home Assistant firmware updates.
- Experimental Bluetooth pairing, stored bonds, device forgetting, and a 10-minute car-detection test mode.
- Timed OLED display with clock, battery, temperature in Fahrenheit, radio information, Wi-Fi status, and Bluetooth test results.

## Architecture

### Raspberry Pi path

```text
USB camera / RTSP stream / video file
                  |
             Raspberry Pi
       gate_lpr.py + SQLite
          |                   |
 GPIO17 relay pulse    USB serial, 115200 baud
                              |
                  Heltec WiFi LoRa 32 V2 modem
                              |
                           LoRaWAN
                              |
                     Gateway / ChirpStack
                              |
                          bridge.py
                              |
                    Home Assistant MQTT
```

The Pi owns the accepted-plate list and makes local acceptance decisions. The bridge mirrors that list into Home Assistant and translates Home Assistant commands into LoRaWAN downlinks.

Plate aliases live only in the bridge, in `/data/state.json`; they are used for Home Assistant presentation and announcements rather than local acceptance.

### Standalone-node path

```text
Heltec WiFi LoRa 32 V2
  | relay, radar, battery, experimental Bluetooth
  |
LoRaWAN → Gateway / ChirpStack → node_bridge.py → Home Assistant MQTT
```

The standalone node does not need the Pi. Its bridge provides Home Assistant entities, time synchronization, settings downlinks, and firmware-update orchestration.

LoRaWAN Class A downlinks are delivered after a subsequent node check-in, so commands are not necessarily immediate. The node rejects an open command if the referenced uplink counter is more than three check-ins old. The Pi path also rejects stale remote-open commands using an expected Pi uptime minute.

Firmware uploads use Wi-Fi rather than LoRaWAN: the node bridge enables Wi-Fi, waits for the node's IP address, uploads the binary to its `/update` endpoint, waits for the new version report, and disables Wi-Fi.

## Repository layout

| Path | Purpose |
|---|---|
| `pi/` | Recognition application, Python requirements, systemd unit, installation and administration scripts, modem tooling, and camera udev rule |
| `firmware/` | Heltec modem firmware for the Raspberry Pi path |
| `node/` | Standalone Heltec gate-node firmware |
| `bridge/` | ChirpStack-to-Home Assistant MQTT bridges and Docker deployment |
| `chirpstack/` | Separate codecs for the Pi/modem and standalone-node device profiles |
| `ha/` | Gate-announcement automation YAML |
| `docs/` | Standalone-node test plan and wiring-diagram generator |
| `tools/gatebench.py` | Pi model and video-decoding benchmark |
| `tools/node-release.sh` | Environment-specific standalone-node build and release automation |
| `tools/bt-car-test/` | Separate Bluetooth car-test firmware project |

## Installation

Choose the Raspberry Pi recognition path, the standalone-node path, or both.

### Prerequisites

- A LoRaWAN gateway and ChirpStack deployment.
- Home Assistant with MQTT available.
- Docker Compose for the supplied bridge deployment.
- PlatformIO for the firmware projects.
- For recognition: a Raspberry Pi, compatible camera input, Heltec modem, and relay hardware.
- For the standalone node: a Heltec WiFi LoRa 32 V2 and the peripherals required for your installation.

Configure the relevant ChirpStack device and OTAA credentials, and use the corresponding codec:

- Pi/modem: `chirpstack/gate-opener-codec.js`
- Standalone node: `chirpstack/gate-node-codec.js`

### Firmware configuration and build

Copy the example secret files and fill in the values required by each project:

```sh
cp firmware/include/secrets.example.h firmware/include/secrets.h
cp node/include/secrets.example.h node/include/secrets.h
```

Build or upload the selected project from the repository root:

```sh
# Pi-connected modem
pio run -d firmware
pio run -d firmware -t upload

# Standalone gate node
pio run -d node
pio run -d node -t upload
```

The standalone-node release script expects build output at:

```text
node/.pio/build/heltec_v2/firmware.bin
```

For the separate Bluetooth test project, its secret-file template is at `tools/bt-car-test/include/secrets.example.h`.

The repository ignores these projects' `secrets.h` files. Do not commit credentials.

### Raspberry Pi application

The repository provides `pi/install.sh`, `pi/gate-lpr.service`, and `pi/99-lprcam.rules`. Review the installation script and service for your host before deployment.

The supplied service expects:

- Application: `/opt/gate-lpr/gate_lpr.py`
- Python: `/opt/gate-lpr/venv/bin/python`
- Service user: `pi`
- Supplementary groups: `video`, `dialout`, and `gpio`
- Persistent state directory: `/var/lib/gate-lpr`

Install the listed Python dependencies into the application's virtual environment:

```sh
python3 -m venv /opt/gate-lpr/venv
/opt/gate-lpr/venv/bin/pip install -r pi/requirements.txt
```

The requirements include:

```text
open-image-models==0.6.0
fast-plate-ocr[onnx]==1.1.0
opencv-python-headless
pyserial
```

After placing the application at the service's expected location and adapting its user and permissions, install and start the unit:

```sh
sudo cp pi/gate-lpr.service /etc/systemd/system/gate-lpr.service
sudo systemctl daemon-reload
sudo systemctl enable --now gate-lpr.service
```

The unit restarts the application after failures and grants `CAP_SYS_TIME` so it can set the Pi clock from modem GPS time when NTP is unavailable.

### MQTT bridges

```sh
cd bridge
cp .env.example .env
```

Set the MQTT credentials in `.env`, then edit `docker-compose.yml` for your deployment. The supplied Compose file contains installation-specific broker addresses, ChirpStack application/device identifiers, and timezone settings.

It requires an existing external Docker network named `chirpstack_default`.

```sh
docker compose up -d --build
docker compose logs -f
```

The Compose deployment runs both bridges using a Python 3.12 image with `paho-mqtt==2.1.0`:

| Service | Application | Published port |
|---|---|---|
| `gate-opener-bridge` | `/app/bridge.py` | `8321` |
| `gate-node-bridge` | `/app/node_bridge.py` | `8322` |

Both services persist data in `bridge/data/`. The node bridge also mounts `bridge/firmware/` read-only for firmware releases.

## Configuration

### Bridge environment

| Variable | Purpose |
|---|---|
| `HA_MQTT_USER` | Home Assistant MQTT username; supplied through `.env` |
| `HA_MQTT_PASS` | Home Assistant MQTT password; supplied through `.env` |
| `CS_MQTT_HOST` | ChirpStack MQTT broker host |
| `CS_APP_ID` | ChirpStack application identifier |
| `CS_DEV_EUI` | Pi/modem device EUI, used by the Pi bridge |
| `NODE_DEV_EUI` | Standalone-node device EUI |
| `HA_MQTT_HOST` | Home Assistant MQTT broker host |
| `HEALTH_PORT` | Bridge HTTP health-service port |
| `TZ` | Deployment timezone |
| `NODE_TEMP_OFFSET` | Standalone-node SX1276 temperature calibration offset |

The node bridge additionally supports `STATE_FILE`, defaulting to `/data/node_state.json`, and `FW_DIR`, defaulting to `/firmware`.

The supplied Compose configuration sets `NODE_TEMP_OFFSET=11` based on a particular bench comparison; do not assume that calibration applies to another board.

### Raspberry Pi camera

The service optionally loads `/etc/gate-lpr/camera.env`. For example:

```dotenv
GATE_CAMERA=rtsp://user:pass@ip:554/h264Preview_01_main
```

Treat this file as a credential file. The service comments recommend ownership `root:pi` and mode `0640` for the supplied service user.

### Standalone-node settings

Home Assistant exposes these settings:

| Setting | Range |
|---|---|
| Daytime check-in interval | 5–3600 seconds |
| Off-hours check-in interval | 5–3600 seconds |
| Day starts / day ends | Hours 0–23 |
| Relay pulse | 100–5000 ms, in 50 ms steps |

Edits are combined into one settings downlink five seconds after the last change. Entities display settings last **reported by the node**, not merely the requested values.

The node bridge retains the Wi-Fi password field only in memory.

## Usage

### Plate recognition and management

In Home Assistant, the Pi path appears as **Gate Opener**.

1. Enter a plate and optional alias using the **Plate** and **Alias** fields.
2. Select **Add / update plate**. Re-adding a plate updates its alias.
3. Check **Accepted plates** and **Plate list sync**.
4. Use **Remove plate** to remove the entered plate, or **Refresh plate list** to request another synchronization.

Recognition and gate acceptance remain local to the Pi. Home Assistant shows the last plate, five recent sightings, whether a plate was accepted, and whether an opening occurred.

The **Open gate** button sends a freshness-checked remote request. Its result is reported as a `REMOTE` plate event.

The repository includes `ha/automation-gate-announce.yaml` for announcements; review it for your Home Assistant setup before use.

### Standalone-node control

In Home Assistant, the standalone device appears as **Gate Node**.

- Use **Open gate** to request a relay pulse.
- Monitor online status, battery voltage/estimated charge, gateway RSSI/SNR, uptime, motion, and restart information.
- Use **Wi-Fi update mode** for a timed 30-minute Wi-Fi window.
- Use **OLED display** for a 60-minute diagnostic display window.
- Use **Bluetooth pairing** to open a pairing window.
- Use **Test car detection (10 min)** to test paired-car presence without automatic gate opening.

Pairing is accepted only during the pairing window. The node can initiate pairing with a discovered car stereo. See the [test plan](docs/gate-node-next-steps.md) for the documented vehicle procedure and results.

### Firmware releases

Place a standalone-node release binary in:

```text
bridge/firmware/gate-node-v<N>.bin
```

The Home Assistant firmware update entity offers the newest matching binary. Installation requires Wi-Fi reachability from the bridge to the node.

The supplied release helper is invoked as:

```sh
tools/node-release.sh "release notes"
```

Bump `FW_VERSION` in `node/src/main.cpp` first. This script is **installation-specific**: it expects a separate build directory at `~/src/gatenode`, cached PlatformIO tooling, `BRIDGE_HOST` (SSH to the machine running the bridge, with the bridge at `/opt/gate-opener/bridge`), and optionally `GITEA_API`/`GITEA_USER` for a release. Adapt those assumptions before running it.

### Operations and benchmarking

```sh
sudo systemctl status gate-lpr.service
sudo journalctl -u gate-lpr.service -f
sudo systemctl restart gate-lpr.service
```

Run the benchmark on a configured gate Pi:

```sh
python3 tools/gatebench.py clip720.mp4 clip1440.mp4 120
```

It imports `/opt/gate-lpr/gate_lpr.py` and measures decoding speed, model loading, per-frame inference latency, and sustained workload behavior.

`pi/tailscale.sh` configures an installation-specific Headscale connection and requires internet access. Review its server settings before use. `pi/harden.sh`, `pi/gate-modem`, and `pi/espota.py` provide additional administration and modem-update tooling.

## Hardware validation and safety

The wiring-diagram generator, [docs/gate-node-wiring.py](docs/gate-node-wiring.py), describes a solar panel → LM2596 → protected TP4056 → LiPo power arrangement, GPIO23 relay control, GPIO33 radar input, and relay COM/NO contacts to the gate controller's momentary dry-contact input.

Before connecting hardware:

- Set the LM2596 output to **5.0 V** with a meter before connecting the TP4056.
- Check Heltec battery JST polarity with a meter; wire colors are not standardized.
- Do not connect the TP4056 USB input while the solar panel is connected.
- Confirm the gate controller accepts the proposed dry-contact connection.
- Validate relay polarity and pulse duration before connecting the gate.

Follow the [gate-node test plan](docs/gate-node-next-steps.md) for battery, solar, range, hotspot-update, and physical gate tests. Estimated battery percentage and bench Bluetooth results are not substitutes for site validation.
