#!/usr/bin/env python3
"""Gate node bridge: the standalone Heltec gate node (ChirpStack device gate-node) <-> Home Assistant.

HA device "Gate Node":
  button  Open gate                downlink 51 "OP" + the low 16 bits of the uplink counter last seen; the node
                                   refuses it if that is more than 3 check-ins old. Result -> Last gate open.
  number  Daytime check-in, Off-hours check-in (s), Day starts, Day ends (hour), Gate relay pulse (ms)
          (config). They show what the node last REPORTED (fPort 44); an edit is sent as one downlink 61
          with every setting, 5 s after the last change.
  sensor  Battery voltage, Battery (LiPo curve), LoRa RSSI / SNR (best gateway), Gateways, Uptime,
          Check-in mode (Day / Off-hours), Last gate open, Wi-Fi IP, Firmware
  binary_sensor Online (an uplink within 3 check-in intervals), Clock set, Motion (RCWL-0516 radar: on while
          the latest check-in saw it high or counted a trigger); sensor Motion triggers (running total)
  text    Wi-Fi network, Wi-Fi password (password field; kept only in this bridge's memory) + button
          Save Wi-Fi settings (downlink 62); switch Wi-Fi update mode (downlink 63: 30 min, or off).
  button  Reboot node (downlink 64)
  update  Firmware: offers the newest /firmware/gate-node-v<N>.bin (put there by tools/node-release.sh). Install turns on
          the node's Wi-Fi (downlink 63), waits for its IP (fPort 45), uploads the file to http://<ip>/update, waits for
          the node to report version N, then turns Wi-Fi off. Progress shows in HA.
Time comes from here: when a check-in asks for it (flag bit 5), and once a day, the bridge queues downlink 60
(unix time + the local UTC offset). A class A downlink goes out right after the NEXT check-in, so the time sent
is "now + one interval + 1 s" to land close.
"""
import base64, glob, json, logging, os, re, struct, threading, time, urllib.error, urllib.request, uuid
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import paho.mqtt.client as mqtt

CS_HOST = os.environ.get("CS_MQTT_HOST", "mosquitto")
APP_ID = os.environ["CS_APP_ID"]
DEV_EUI = os.environ["NODE_DEV_EUI"].lower()
HA_HOST = os.environ.get("HA_MQTT_HOST", "homeassistant.local")
HA_USER = os.environ["HA_MQTT_USER"]
HA_PASS = os.environ["HA_MQTT_PASS"]
STATE_FILE = os.environ.get("STATE_FILE", "/data/node_state.json")
HEALTH_PORT = int(os.environ.get("HEALTH_PORT", "8322"))
WIFI_ON_MIN = 30
BT_PAIR_MIN = 10
OLED_MIN = 60   # the OLED screen (testing) turns itself off after this
FW_DIR = os.environ.get("FW_DIR", "/firmware")
TEMP_OFFSET = int(os.environ.get("NODE_TEMP_OFFSET", "0"))   # SX1276 sensor is uncalibrated: one-point fix

BASE = "gate_node"
DEVICE = {"identifiers": [f"gate_node_{DEV_EUI}"], "name": "Gate Node", "manufacturer": "Heltec",
          "model": "WiFi LoRa 32 V2 (LoRaWAN + Bluetooth)"}
# key, HA name, min, max, step, unit, icon
SETTINGS = [
    ("day_s", "Daytime check-in", 5, 3600, 1, "s", "mdi:timer-outline"),
    ("night_s", "Off-hours check-in", 5, 3600, 1, "s", "mdi:timer-sand"),
    ("day_start", "Day starts", 0, 23, 1, "h", "mdi:weather-sunset-up"),
    ("day_end", "Day ends", 0, 23, 1, "h", "mdi:weather-sunset-down"),
    ("relay_ms", "Gate relay pulse", 100, 5000, 50, "ms", "mdi:electric-switch"),
]
# LiPo resting voltage -> charge (rough; under load it reads a little low)
LIPO = [(4.20, 100), (4.10, 90), (4.00, 79), (3.90, 66), (3.80, 51), (3.75, 42), (3.70, 32), (3.65, 22),
        (3.60, 14), (3.50, 6), (3.40, 2), (3.30, 0)]

# esp_reset_reason_t (ESP-IDF 4.4)
RESET_REASONS = {0: "unknown", 1: "power on", 2: "external pin", 3: "software restart", 4: "crash (panic)",
                 5: "interrupt watchdog", 6: "task watchdog (hung)", 7: "other watchdog", 8: "deep sleep wake",
                 9: "brownout (low voltage)", 10: "SDIO"}
log = logging.getLogger("gate-node")
lock = threading.RLock()
ha = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gate-node-bridge")
cs = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gate-node-bridge-cs")


class State:
    def __init__(self, path):
        self.path = path
        self.d = {"last_uplink": 0, "fcnt": None, "reported": {}, "status": {}, "ssid": "", "last_open": "",
                  "wifi_ip": "", "last_time_sent": 0, "motion_total": 0,
                  "bt_devices": {}, "bt_last": ""}
        try:
            self.d.update(json.load(open(path)))
        except Exception:
            pass

    def save(self):
        tmp = self.path + ".tmp"
        json.dump(self.d, open(tmp, "w"))
        os.replace(tmp, self.path)


st = State(STATE_FILE)
pending = {}            # setting edits not yet sent
pending_at = 0.0
wifi_pass = ""          # typed in HA, sent once with "Save Wi-Fi settings", never stored
upd = {"in_progress": False, "pct": None, "note": ""}   # firmware install (in memory only)


def lipo_pct(v):
    if v >= LIPO[0][0]:
        return 100
    for (v1, p1), (v2, p2) in zip(LIPO, LIPO[1:]):
        if v >= v2:
            return round(p2 + (p1 - p2) * (v - v2) / (v1 - v2))
    return 0


def interval_s():
    r, s = st.d["reported"], st.d["status"]
    return r.get("day_s", 10) if s.get("day", True) else r.get("night_s", 30)


def offline_s():
    r = st.d["reported"]
    return max(120, 3 * max(r.get("day_s", 10), r.get("night_s", 30)) + 30)


# ---------------------------------------------------------------- HA discovery
def disc(component, oid, cfg):
    cfg.update({"unique_id": f"gate_node_{oid}", "object_id": f"gate_node_{oid}", "device": DEVICE,
                "availability_topic": f"{BASE}/bridge", "payload_available": "online",
                "payload_not_available": "offline"})
    ha.publish(f"homeassistant/{component}/gate_node/{oid}/config", json.dumps(cfg), retain=True)


_bt_options = []
BT_NONE = "(no paired devices)"


def bt_labels():
    """'Silverado (AA:BB:CC:DD:EE:FF)' -> address, for the HA picker."""
    return {f"{d.get('name', '?')} ({a})": a for a, d in st.d["bt_devices"].items()}


def publish_bt_select():
    """The picker's options live in its discovery config, so re-announce it whenever the paired list changes."""
    opts = list(bt_labels()) or [BT_NONE]
    if opts != _bt_options:
        _bt_options[:] = opts
        disc("select", "bt_select", {"name": "Bluetooth device", "command_topic": f"{BASE}/bt/select",
                                     "state_topic": f"{BASE}/bt/selected", "options": opts,
                                     "icon": "mdi:car-select", "entity_category": "config"})
    sel = st.d.get("bt_sel", "")
    ha.publish(f"{BASE}/bt/selected", sel if sel in opts else opts[0], retain=True)


def publish_discovery():
    sw = st.d["status"].get("version")
    if sw:
        DEVICE["sw_version"] = f"v{sw}"
    S = f"{BASE}/state"

    def sensor(oid, name, tmpl, unit=None, dclass=None, icon=None, diag=False, sclass=None, prec=None):
        c = {"name": name, "state_topic": S, "value_template": tmpl}
        if unit: c["unit_of_measurement"] = unit
        if dclass: c["device_class"] = dclass
        if sclass: c["state_class"] = sclass
        if icon: c["icon"] = icon
        if prec is not None: c["suggested_display_precision"] = prec
        if diag: c["entity_category"] = "diagnostic"
        disc("sensor", oid, c)

    disc("button", "open_gate", {"name": "Open gate", "command_topic": f"{BASE}/cmd/open", "icon": "mdi:gate-open"})
    sensor("battery_voltage", "Battery voltage", "{{ value_json.battery_v }}", "V", "voltage", sclass="measurement", prec=2)
    sensor("battery", "Battery", "{{ value_json.battery_pct }}", "%", "battery", sclass="measurement")
    sensor("rssi", "LoRa RSSI", "{{ value_json.rssi }}", "dBm", "signal_strength", diag=True, sclass="measurement")
    sensor("snr", "LoRa SNR", "{{ value_json.snr }}", "dB", icon="mdi:signal", diag=True, sclass="measurement")
    sensor("gateways", "Gateways", "{{ value_json.gateways }}", icon="mdi:router-wireless", diag=True)
    sensor("uptime", "Uptime", "{{ value_json.uptime_min }}", "min", "duration", diag=True)
    sensor("mode", "Check-in mode", "{{ value_json.mode }}", icon="mdi:clock-outline")
    sensor("last_open", "Last gate open", "{{ value_json.last_open }}", icon="mdi:gate")
    sensor("wifi_ip", "Wi-Fi IP", "{{ value_json.wifi_ip }}", icon="mdi:ip-network", diag=True)
    sensor("web", "Web page", "{{ value_json.web }}", icon="mdi:web")
    sensor("firmware", "Firmware", "{{ value_json.version }}", icon="mdi:chip", diag=True)
    disc("binary_sensor", "online", {"name": "Online", "state_topic": S, "device_class": "connectivity",
                                     "value_template": "{{ 'ON' if value_json.online else 'OFF' }}",
                                     "json_attributes_topic": f"{BASE}/attrs"})
    disc("binary_sensor", "motion", {"name": "Motion", "state_topic": S, "device_class": "motion",
                                     "value_template": "{{ 'ON' if value_json.motion else 'OFF' }}"})
    sensor("motion_triggers", "Motion triggers", "{{ value_json.motion_total }}", icon="mdi:radar",
           sclass="total_increasing")
    sensor("esp_temp", "Board temperature", "{{ value_json.esp_temp }}", "°C", "temperature", sclass="measurement")
    sensor("heap_free", "Free heap", "{{ value_json.heap_kb }}", "kB", "data_size", icon="mdi:memory", diag=True,
           sclass="measurement")
    sensor("reset_reason", "Last restart reason", "{{ value_json.reset_reason }}", icon="mdi:restart", diag=True)
    disc("binary_sensor", "clock", {"name": "Clock set", "state_topic": S, "entity_category": "diagnostic",
                                    "value_template": "{{ 'ON' if value_json.clock else 'OFF' }}",
                                    "icon": "mdi:clock-check-outline"})
    for key, name, lo, hi, step, unit, icon in SETTINGS:
        disc("number", key, {"name": name, "command_topic": f"{BASE}/set/{key}", "state_topic": f"{BASE}/settings",
                             "value_template": f"{{{{ value_json.{key} }}}}", "min": lo, "max": hi, "step": step,
                             "unit_of_measurement": unit, "icon": icon, "mode": "box", "entity_category": "config"})
    disc("text", "wifi_ssid", {"name": "Wi-Fi network", "command_topic": f"{BASE}/wifi/ssid",
                               "state_topic": f"{BASE}/wifi/ssid_state", "max": 32, "icon": "mdi:wifi-cog",
                               "entity_category": "config"})
    # state_topic so the bridge can EMPTY the box: HA's screen doesn't send a value equal to what the box already holds,
    # so retyping the same password after a bridge restart sent nothing (2026-12-13).
    disc("text", "wifi_pass", {"name": "Wi-Fi password", "command_topic": f"{BASE}/wifi/pass", "mode": "password",
                               "state_topic": f"{BASE}/wifi/pass_state",
                               "max": 63, "icon": "mdi:form-textbox-password", "entity_category": "config"})
    disc("button", "wifi_save", {"name": "Save Wi-Fi settings", "command_topic": f"{BASE}/wifi/save",
                                 "icon": "mdi:content-save", "entity_category": "config"})
    disc("switch", "wifi", {"name": "Wi-Fi update mode", "command_topic": f"{BASE}/wifi/set", "state_topic": S,
                            "value_template": "{{ 'ON' if value_json.wifi_on else 'OFF' }}", "icon": "mdi:wifi"})
    disc("update", "firmware", {"name": "Firmware", "state_topic": f"{BASE}/update", "command_topic": f"{BASE}/update/install",
                                "payload_install": "install", "device_class": "firmware", "entity_category": "config",
                                "entity_picture": "https://brands.home-assistant.io/_/esphome/icon.png"})
    disc("switch", "bt_pairing", {"name": "Bluetooth pairing", "command_topic": f"{BASE}/bt/pairing", "state_topic": S,
                                  "value_template": "{{ 'ON' if value_json.bt_on else 'OFF' }}", "icon": "mdi:bluetooth-connect"})
    disc("sensor", "bt_devices", {"name": "Paired devices", "state_topic": S, "value_template": "{{ value_json.bt_names }}",
                                  "json_attributes_topic": f"{BASE}/bt/devices", "icon": "mdi:car-connected"})
    sensor("wifi_note", "Wi-Fi settings", "{{ value_json.wifi_note }}", icon="mdi:wifi-cog", diag=True)
    sensor("bt_last", "Last pairing", "{{ value_json.bt_last }}", icon="mdi:bluetooth-settings")
    # v18 car-check test (no radar yet): 10 min of checks every ~20 s; each result on fPort 50.
    disc("button", "car_test", {"name": "Test car detection (10 min)", "command_topic": f"{BASE}/bt/cartest",
                                "icon": "mdi:car-search"})
    disc("switch", "oled", {"name": "OLED display", "command_topic": f"{BASE}/oled/set", "state_topic": S,
                            "value_template": "{{ 'ON' if value_json.oled_on else 'OFF' }}", "icon": "mdi:monitor"})
    sensor("car_check", "Car check", "{{ value_json.car_check }}", icon="mdi:car-search")
    disc("binary_sensor", "car_present", {"name": "Car present", "state_topic": S, "device_class": "presence",
                                          "value_template": "{{ 'ON' if value_json.car_present else 'OFF' }}"})
    # Per-device removal (owner, 2026-12-14): pick a paired device, then Forget. No forget-all button.
    ha.publish("homeassistant/button/gate_node/bt_forget_all/config", "", retain=True)
    _bt_options.clear()
    publish_bt_select()
    disc("button", "bt_forget", {"name": "Forget selected Bluetooth device", "command_topic": f"{BASE}/bt/forget",
                                 "icon": "mdi:bluetooth-off", "entity_category": "config"})
    disc("button", "reboot", {"name": "Reboot node", "command_topic": f"{BASE}/cmd/reboot", "device_class": "restart",
                              "entity_category": "diagnostic"})


def publish_state():
    s, r = st.d["status"], st.d["reported"]
    age = time.time() - st.d["last_uplink"] if st.d["last_uplink"] else None
    v = s.get("battery_mv", 0) / 1000
    good_v = 2.5 <= v <= 4.5
    state = {
        "online": age is not None and age < offline_s(),
        "battery_v": round(v, 2) if good_v else None,
        "battery_pct": lipo_pct(v) if good_v else None,
        "rssi": s.get("rssi"), "snr": s.get("snr"), "gateways": s.get("gateways"),
        "uptime_min": s.get("uptime_min"), "mode": "Day" if s.get("day", True) else "Off-hours",
        "clock": s.get("clock", False), "wifi_on": s.get("wifi_on", False),
        "wifi_ip": st.d["wifi_ip"] if s.get("wifi_conn") else "",
        "last_open": st.d["last_open"], "motion": s.get("motion", False),
        "motion_total": st.d["motion_total"], "esp_temp": s.get("esp_temp"), "bt_on": s.get("bt_on", False),
        "wifi_note": st.d.get("wifi_note", ""), "bt_count": len(st.d["bt_devices"]), "bt_last": st.d["bt_last"],
        "oled_on": st.d.get("oled_until", 0) > time.time(),
        "car_check": st.d.get("car_check", ""), "car_present": st.d.get("car_present", False),
        "bt_names": (", ".join(d.get("name", "?") for d in st.d["bt_devices"].values()) or "none")[:250],
        "reset_reason": st.d.get("reset_reason", ""), "heap_kb": s.get("heap_kb"),
        "web": ("" if not (s.get("wifi_conn") and st.d["wifi_ip"]) else
                f"hotspot gate-node: http://{st.d['wifi_ip']}/" if st.d["wifi_ip"].startswith("192.168.4.") else
                f"http://{st.d['wifi_ip']}/"), "version": f"v{s['version']}" if s.get("version") else None,
    }
    ha.publish(f"{BASE}/state", json.dumps(state), retain=True)
    ha.publish(f"{BASE}/attrs", json.dumps({"last_contact": datetime.fromtimestamp(st.d["last_uplink"], timezone.utc)
                                           .isoformat(timespec="seconds") if st.d["last_uplink"] else None,
                                           "interval_s": interval_s()}), retain=True)
    if r:
        ha.publish(f"{BASE}/settings", json.dumps(r), retain=True)
    ha.publish(f"{BASE}/wifi/ssid_state", st.d["ssid"], retain=True)
    ha.publish(f"{BASE}/wifi/pass_state", "*" * len(wifi_pass), retain=False)   # empty unless typed since the last Save
    publish_update()
    ha.publish(f"{BASE}/bt/devices", json.dumps({"count": len(st.d["bt_devices"]), "devices": [
        f"{v.get('name', '?')}: {k}, paired {v.get('paired', '?')}" for k, v in st.d["bt_devices"].items()]}), retain=True)
    publish_bt_select()
    ha.publish(f"{BASE}/bridge", "online", retain=True)


# ---------------------------------------------------------------- firmware update
def latest_firmware():
    best = None
    for f in glob.glob(os.path.join(FW_DIR, "gate-node-v*.bin")):
        m = re.search(r"gate-node-v(\d+)\.bin$", f)
        if m and (best is None or int(m.group(1)) > best[0]):
            best = (int(m.group(1)), f)
    return best


def publish_update():
    cur = st.d["status"].get("version")
    lat = latest_firmware()
    notes = ""
    if lat:
        try:
            notes = open(lat[1][:-4] + ".txt").read().strip()
        except OSError:
            pass
    state = {"installed_version": f"v{cur}" if cur else None,
             "latest_version": f"v{lat[0]}" if lat else (f"v{cur}" if cur else None),
             "title": "Gate node firmware", "in_progress": upd["in_progress"],
             "update_percentage": upd["pct"] if upd["in_progress"] else None,
             "release_summary": (upd["note"] + "\n\n" if upd["note"] else "") + notes,
             "release_url": f"https://github.com/ksaye/gate-opener/releases/tag/node-v{lat[0]}" if lat else None}
    ha.publish(f"{BASE}/update", json.dumps(state), retain=True)


def _progress(pct, note):
    upd["pct"], upd["note"] = pct, note
    log.info("firmware install: %s%% %s", pct, note)
    publish_update()


def _wait(cond, seconds):
    end = time.time() + seconds
    while time.time() < end:
        with lock:
            if cond():
                return True
        time.sleep(2)
    return False


def _upload(ip, path):
    data = open(path, "rb").read()
    b = uuid.uuid4().hex
    body = (f"--{b}\r\nContent-Disposition: form-data; name=\"update\"; filename=\"firmware.bin\"\r\n"
            f"Content-Type: application/octet-stream\r\n\r\n").encode() + data + f"\r\n--{b}--\r\n".encode()
    req = urllib.request.Request(f"http://{ip}/update", data=body, method="POST",
                                 headers={"Content-Type": f"multipart/form-data; boundary={b}"})
    with urllib.request.urlopen(req, timeout=240) as r:
        text = r.read().decode(errors="replace")
    if "Update OK" not in text:
        raise RuntimeError(f"node said: {text[:100]}")


def install_firmware():
    lat = latest_firmware()
    if not lat or upd["in_progress"]:
        return
    target, path = lat
    upd["in_progress"] = True
    started = time.time()
    try:
        _progress(5, f"Turning on the node's Wi-Fi (arrives after its next check-in)")
        with lock:
            # already on Wi-Fi: the node won't report its IP again, so use the one it reported
            already = bool(st.d["status"].get("wifi_conn") and st.d.get("wifi_ip"))
            downlink(63, bytes([WIFI_ON_MIN]), "Wi-Fi ON (firmware install)")
        if not _wait(lambda: (already or st.d.get("wifi_ip_at", 0) > started) and st.d["status"].get("wifi_conn"), 300):
            raise RuntimeError("the node did not join Wi-Fi within 5 minutes")
        ip = st.d["wifi_ip"]
        if ip.startswith("192.168.4."):
            raise RuntimeError("the node couldn't reach the configured Wi-Fi and opened its own hotspot 'gate-node' (password in "
                               "your password store). Join it on your phone and upload firmware.bin at http://192.168.4.1/")
        _progress(30, f"Uploading v{target} to {ip}")
        for attempt in range(1, 6):      # just after it joins Wi-Fi, the first ARP for the node often fails
            try:
                _upload(ip, path)
                break
            except (urllib.error.URLError, OSError) as e:
                if attempt == 5:
                    raise
                log.info("firmware install: upload attempt %d: %s; retrying", attempt, e)
                time.sleep(8)
        _progress(70, f"Uploaded; waiting for the node to restart on v{target}")
        if not _wait(lambda: st.d["status"].get("version") == target, 300):
            raise RuntimeError(f"the node did not come back reporting v{target} within 5 minutes")
        _progress(95, "Turning Wi-Fi off")
        downlink(63, b"\x00", "Wi-Fi OFF (firmware install done)")
        upd["note"] = f"Installed v{target} {datetime.now().strftime('%b %-d %-I:%M %p')}"
        log.info("firmware install: v%d done in %d s", target, time.time() - started)
    except Exception as e:
        log.exception("firmware install failed")
        upd["note"] = f"Install FAILED: {e}"
        if "hotspot" not in str(e):      # in hotspot mode leave Wi-Fi on so the phone can do the upload
            downlink(63, b"\x00", "Wi-Fi OFF (firmware install failed)")
    finally:
        upd["in_progress"], upd["pct"] = False, None
        publish_update()


# ---------------------------------------------------------------- downlinks
def downlink(fport, data: bytes, what):
    cs.publish(f"application/{APP_ID}/device/{DEV_EUI}/command/down", json.dumps(
        {"devEui": DEV_EUI, "confirmed": False, "fPort": fport, "data": base64.b64encode(data).decode()}))
    log.info("downlink queued fport %d (%s)", fport, what)


def send_time():
    # lands right after the next check-in (class A), so aim for then
    when = max(time.time(), st.d["last_uplink"] + interval_s() + 1) if st.d["last_uplink"] else time.time()
    off = int(datetime.fromtimestamp(when).astimezone().utcoffset().total_seconds())
    downlink(60, struct.pack(">Ii", int(when), off), f"time {int(when)}, offset {off}")
    st.d["last_time_sent"] = time.time()


def send_settings():
    global pending
    r = dict(st.d["reported"]) or {"day_s": 10, "night_s": 30, "day_start": 7, "day_end": 22, "relay_ms": 500}
    r.update(pending)
    pending = {}
    downlink(61, struct.pack(">HHBBH", int(r["day_s"]), int(r["night_s"]), int(r["day_start"]),
                             int(r["day_end"]), int(r["relay_ms"])), f"settings {r}")


def on_ha_message(client, userdata, msg):
    global pending_at, wifi_pass
    t, p = msg.topic, msg.payload.decode(errors="replace").strip()
    with lock:
        if t == f"{BASE}/cmd/open":
            if st.d["fcnt"] is None:
                log.warning("open: no uplink seen yet")
                return
            downlink(51, b"OP" + struct.pack(">H", st.d["fcnt"] & 0xFFFF), "open gate")
            st.d["last_open"] = f"requested {datetime.now().strftime('%b %-d %-I:%M:%S %p')}"
        elif t.startswith(f"{BASE}/set/"):
            key = t.rsplit("/", 1)[1]
            if key in {s[0] for s in SETTINGS}:
                pending[key] = float(p)
                pending_at = time.time()
        elif t == f"{BASE}/wifi/ssid":
            st.d["ssid"] = p[:32]
        elif t == f"{BASE}/wifi/pass":
            wifi_pass = p[:63]
        elif t == f"{BASE}/wifi/save":
            ssid = st.d["ssid"].encode()
            now = datetime.now().strftime('%b %-d %-I:%M %p')
            if not ssid:
                st.d["wifi_note"] = f"NOT sent ({now}): enter the Wi-Fi network first"
            elif not wifi_pass:
                # The password is held in memory only, so a bridge restart empties it. An empty password made the node
                # fail to join the configured Wi-Fi and fall back to its hotspot (2026-12-13). Refuse instead.
                st.d["wifi_note"] = f"NOT sent ({now}): type the Wi-Fi password, then Save"
            else:
                downlink(62, bytes([len(ssid)]) + ssid + wifi_pass.encode(), f"Wi-Fi network '{st.d['ssid']}'")
                st.d["wifi_note"] = f"sent '{st.d['ssid']}' with a {len(wifi_pass)}-character password ({now})"
                wifi_pass = ""
            log.info("Wi-Fi save: %s", st.d["wifi_note"])
        elif t == f"{BASE}/wifi/set":
            downlink(63, bytes([WIFI_ON_MIN if p == "ON" else 0]), f"Wi-Fi {p}")
        elif t == f"{BASE}/update/install":
            threading.Thread(target=install_firmware, daemon=True).start()
            return
        elif t == f"{BASE}/oled/set":
            # v20 OLED status screen for testing: on for OLED_MIN minutes, then the node turns it off itself
            on = p == "ON"
            downlink(68, bytes([OLED_MIN if on else 0]), f"OLED {p}")
            st.d["oled_until"] = time.time() + OLED_MIN * 60 if on else 0
            st.d["oled_gw_sent"] = 0
        elif t == f"{BASE}/bt/cartest":
            downlink(67, bytes([10]), "car detection test 10 min")
        elif t == f"{BASE}/bt/pairing":
            downlink(65, bytes([BT_PAIR_MIN if p == "ON" else 0]), f"Bluetooth pairing {p}")
        elif t == f"{BASE}/bt/select":
            st.d["bt_sel"] = p
        elif t == f"{BASE}/bt/forget":
            labels = bt_labels()   # the picker shows the first device until one is chosen: forget what it shows
            addr = labels.get(st.d.get("bt_sel", "")) or next(iter(labels.values()), None)
            if not addr:
                log.warning("Bluetooth forget: no device selected")
                return
            dev = st.d["bt_devices"].pop(addr)
            downlink(66, bytes.fromhex(addr.replace(":", "")), f"forget Bluetooth {dev.get('name', '?')} ({addr})")
            st.d["bt_last"] = f"forgot {dev.get('name', '?')} ({addr}) {datetime.now().strftime('%b %-d %-I:%M %p')}"
            st.d["bt_sel"] = ""
        elif t == f"{BASE}/cmd/reboot":
            downlink(64, b"RB", "reboot")
        else:
            return
        st.save()
    publish_state()


def on_ha_connect(client, userdata, flags, rc, props=None):
    log.info("HA MQTT connected (%s)", rc)
    client.subscribe([(f"{BASE}/cmd/#", 0), (f"{BASE}/set/#", 0), (f"{BASE}/wifi/ssid", 0),
                      (f"{BASE}/wifi/pass", 0), (f"{BASE}/wifi/save", 0), (f"{BASE}/wifi/set", 0),
                      (f"{BASE}/update/install", 0),
                      (f"{BASE}/bt/pairing", 0), (f"{BASE}/bt/select", 0), (f"{BASE}/bt/forget", 0), (f"{BASE}/bt/cartest", 0), (f"{BASE}/oled/set", 0)])
    publish_discovery()
    publish_state()


# ---------------------------------------------------------------- uplinks
def on_uplink(fport, data, fcnt, rx):
    s = st.d["status"]
    if rx:
        best = max(rx, key=lambda r: r.get("rssi", -999))
        s.update(rssi=best.get("rssi"), snr=best.get("snr"), gateways=len(rx))
    if fport == 40 and len(data) >= 7:
        mv, flags, up, ver, wifi_left = struct.unpack(">HBHBB", data[:7])
        old_ver = s.get("version")
        s["bt_on"] = bool(flags & 128)
        s.update(battery_mv=mv, clock=bool(flags & 1), day=bool(flags & 2), wifi_on=bool(flags & 4),
                 wifi_conn=bool(flags & 8), uptime_min=up, version=ver, wifi_left=wifi_left)
        count = data[7] if len(data) >= 8 else 0
        if len(data) >= 9:
            s["esp_temp"] = struct.unpack("b", data[8:9])[0] + TEMP_OFFSET
        if len(data) >= 10:
            s["heap_kb"] = data[9]
        st.d["motion_total"] += count
        s["motion"] = bool(flags & 64) or count > 0
        if count:
            log.info("motion: %d trigger(s)", count)
        if flags & 16:
            log.info("node reports the gate was opened")
        if old_ver != ver:
            publish_discovery()
        if (st.d.get("oled_until", 0) > time.time() and time.time() - st.d.get("oled_gw_sent", 0) >= 60
                and s.get("rssi") is not None):
            snr4 = max(-128, min(127, int(round((s.get("snr") or 0) * 4))))
            downlink(69, struct.pack("bbb", max(-128, min(127, int(s["rssi"]))), snr4, TEMP_OFFSET), "OLED gateway info")
            st.d["oled_gw_sent"] = time.time()
        if (flags & 32 and time.time() - st.d["last_time_sent"] > 60) or time.time() - st.d["last_time_sent"] > 86400:
            send_time()
    elif fport == 44 and len(data) >= 8:
        d, n, a, b, r = struct.unpack(">HHBBH", data[:8])
        st.d["reported"] = {"day_s": d, "night_s": n, "day_start": a, "day_end": b, "relay_ms": r}
        log.info("settings reported %s", st.d["reported"])
    elif fport == 42 and len(data) >= 3:
        code = chr(data[0])
        text = {"O": "opened", "S": "refused (stale command)", "B": "refused"}.get(code, code)
        st.d["last_open"] = f"{text} {datetime.now().strftime('%b %-d %-I:%M:%S %p')}"
        log.info("open result: %s", text)
    elif fport == 46 and len(data) >= 1:
        why = RESET_REASONS.get(data[0], f"code {data[0]}")
        st.d["oled_until"] = 0   # a restart turns the screen off
        st.d["reset_reason"] = f"{why} ({datetime.now().strftime('%b %-d %-I:%M %p')})"
        log.info("node started: %s", why)
    elif fport == 47 and len(data) >= 7:
        addr = ":".join(f"{x:02X}" for x in data[1:7])
        when = datetime.now().strftime('%b %-d %-I:%M %p')
        if data[0] == 0:
            dev = st.d["bt_devices"].setdefault(addr, {"name": "?"})
            dev["paired"] = when
            st.d["bt_last"] = f"paired {addr} {when}"
            log.info("Bluetooth paired: %s", addr)
        else:
            st.d["bt_last"] = f"pairing FAILED (status {data[0]}) {addr} {when}"
            log.warning("Bluetooth pairing failed: %s status %d", addr, data[0])
    elif fport == 48 and len(data) >= 2:
        tail = f"{data[0]:02X}:{data[1]:02X}"
        name = data[2:].decode(errors="replace")
        for addr, dev in st.d["bt_devices"].items():
            if addr.endswith(tail):
                dev["name"] = name
                st.d["bt_last"] = f"paired {name} ({addr}) {dev.get('paired', '')}"
        log.info("Bluetooth name for ..%s: %s", tail, name)
    elif fport == 49 and len(data) >= 9:
        addr = ":".join(f"{x:02X}" for x in data[:6])
        cod = (data[6] << 16) | (data[7] << 8) | data[8]
        st.d["bt_last"] = f"found {addr} (class {cod:06X}), pairing... {datetime.now().strftime("%b %-d %-I:%M %p")}"
        log.info("Bluetooth car found: %s class %06X", addr, cod)
    elif fport == 50 and len(data) >= 6:
        f = data[0]
        tail = f"{data[1]:02X}:{data[2]:02X}"
        name = next((d.get("name", "?") for a, d in st.d["bt_devices"].items() if a.endswith(tail)), "..." + tail)
        answered = bool(f & 1) or bool(f & 10) or (bool(f & 64) and data[3] < 40)
        parts = [("answered" if f & 1 else "answered (no SPP)" if answered else "no answer")]
        if answered or data[4]:
            parts.append("bond OK" if f & 2 else "bond FAILED" if f & 4 else "no bond check")
            parts.append("channel open" if f & 8 else "channel refused" if f & 16 else "channel closed" if f & 32 else "channel timeout")
        present = bool(f & 10)   # bond accepted or channel opened
        st.d["car_present"] = present
        st.d["car_check"] = (f"{name}: {', '.join(parts)} (answer {data[3] / 10:.1f} s, connect {data[4] / 10:.1f} s, "
                             f"ch {data[5]}) {datetime.now().strftime('%-I:%M:%S %p')}")
        log.info("car check 0x%02X %s", f, st.d["car_check"])
    elif fport == 45 and len(data) >= 5:
        st.d["wifi_ip"] = ".".join(str(b) for b in data[:4])
        st.d["wifi_ip_at"] = time.time()
        hot = st.d["wifi_ip"].startswith("192.168.4.")
        log.info("node Wi-Fi up at %s (%s)", st.d["wifi_ip"],
                 "hotspot gate-node" if hot else f"RSSI {struct.unpack('b', data[4:5])[0]}")


def on_cs_message(client, userdata, msg):
    try:
        up = json.loads(msg.payload)
        data = base64.b64decode(up.get("data") or "")
        with lock:
            st.d["last_uplink"] = time.time()
            st.d["fcnt"] = up.get("fCnt")
            on_uplink(up.get("fPort", 0), data, up.get("fCnt"), up.get("rxInfo") or [])
            st.save()
        publish_state()
    except Exception:
        log.exception("bad uplink on %s", msg.topic)


def on_cs_connect(client, userdata, flags, rc, props=None):
    log.info("ChirpStack MQTT connected (%s)", rc)
    client.subscribe(f"application/{APP_ID}/device/{DEV_EUI}/event/up")


class Health(BaseHTTPRequestHandler):
    def do_GET(self):
        age = time.time() - st.d["last_uplink"] if st.d["last_uplink"] else None
        ok = age is not None and age < offline_s() and ha.is_connected() and cs.is_connected()
        body = json.dumps({"ok": ok, "last_uplink_age_s": None if age is None else int(age),
                           "ha_mqtt": ha.is_connected(), "chirpstack_mqtt": cs.is_connected()}).encode()
        self.send_response(200 if ok else 503)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


def main():
    logging.basicConfig(level="INFO", format="%(asctime)s %(levelname)s %(message)s")
    ha.username_pw_set(HA_USER, HA_PASS)
    ha.will_set(f"{BASE}/bridge", "offline", retain=True)
    ha.on_connect, ha.on_message = on_ha_connect, on_ha_message
    cs.on_connect, cs.on_message = on_cs_connect, on_cs_message
    ha.connect_async(HA_HOST, 1883)
    cs.connect_async(CS_HOST, 1883)
    ha.loop_start()
    cs.loop_start()
    threading.Thread(target=ThreadingHTTPServer(("0.0.0.0", HEALTH_PORT), Health).serve_forever, daemon=True).start()
    last_pub = 0
    while True:
        time.sleep(1)
        with lock:
            if pending and time.time() - pending_at > 5:
                send_settings()
        if time.time() - last_pub > 30 and ha.is_connected():
            last_pub = time.time()
            publish_state()


if __name__ == "__main__":
    main()
