#!/usr/bin/env python3
"""Gate Opener bridge: ChirpStack (LoRaWAN) <-> Home Assistant (MQTT discovery).

The gate Pi owns the accepted-plate list; this bridge mirrors it into HA and turns HA commands
into LoRa downlinks. Aliases ("ABC1234" -> "My truck") live only here, in /data/state.json, because
only HA needs them (for announcements).

HA device "Gate Opener":
  sensor  Accepted plates    state = "PLATE (alias), ...", attributes count + plates = [{plate, alias}]
  sensor  Seen 1..5          the last 5 plates seen: "PLATE (alias) · opened · Dec 7 3:06 PM"
  sensor  Last plate         state = last plate seen, attribute recent = last 5 {plate, alias, time, accepted, opened}
  sensor  Plate list sync    in sync / syncing
  binary_sensor Online       uplink within OFFLINE_S; attribute last_contact (not a sensor: it flooded the logbook)
  text    Plate + Alias      a small form; button "Add / update plate" sends it (re-adding updates the alias),
  button  Remove plate       removes the plate typed in Plate
  button  Refresh plate list
  Health (Pi -> fPort 13 every 15 min; entities go unavailable after HEALTH_EXPIRE_S without one):
  sensor  Pi temperature, CPU usage, Detections per second, Stream decoded fps, Memory used, Pi uptime,
          Camera reopens, LoRa errors, LoRa RSSI, LoRa SNR
  binary_sensor Motion       from the status check-in (fPort 10 byte 6); the Pi also checks in as soon as
                             motion starts. ON while moving or if anything moved since the last check-in.
  sensor  gate-lpr version, fast-plate-ocr, open-image-models, ONNX Runtime, OpenCV, Plate detector model,
          Plate OCR model, Python, Pi kernel, Pi OS, Pi hardware (diagnostic; fPort 15, sent at Pi boot and once
          a day). gate-lpr + hardware also fill the device card's Firmware / Hardware lines.
  binary_sensor Person, Vehicle, Animal   YOLOX-tiny on the Pi while there is motion, counted only when the
                             object itself is moving; same check-in byte as Motion (bits 2-4), plus an immediate
                             check-in on a new sighting. Tuned by the "Object ..." settings (page 2: fPort 16/dl 28)
  binary_sensor Camera connected, Power problem (under-voltage or throttling right now)
  device_tracker Gate location, sensors Latitude, Longitude, Altitude, GPS satellites: the modem's GPS, from
                             fPort 17 (the Pi: first fix, after a move, daily) or fPort 2 (the modem's own
                             keepalive when the Pi is silent). 11 bytes: lat, lon i32 1e-6 deg, alt i16 m, sats u8.
  event   Camera reboot: watchdog / ha_button / failed, with message + down_s attributes (fPort 19),
          so each reboot lands in the device's Activity / logbook.
  sensor  Enclosure temperature / humidity: the Pi's DHT22 (fPort 18: temp i16 0.1 C, humidity u8 %, ok u8),
          sent only when the temperature moves 1 F (so no expire_after).
  button  Reboot gate Pi (downlink 23 "RB"), Request health report (downlink 24),
          Reboot camera (downlink 31 "CR": the Pi reboots the Reolink through its HTTP API; it also does
          that by itself after 5 min without video). Camera connected shows when it is back.
  switch  Tailscale          gate Pi on the tailnet or not (downlink 29 "TS"+1/0; the Pi enables/disables
                             tailscaled, which holds across reboots). State = health flag bit 6, reported
                             right after a change, so the switch flips back if the Pi didn't do it.
  switch  Modem Wi-Fi        the LoRa modem's Wi-Fi + OTA, normally OFF to save the battery (downlink 30
                             "WF"+minutes, 0 = off; ON = 30 min, then it turns itself off). The MODEM acts
                             on it, so it works with the Pi down. State = health flag bit 7.
  button  Open gate (downlink 27 "OP" + the Pi uptime minute we expect; the Pi refuses stale commands)
          The result comes back as a plate event "REMOTE" (opened / refused) in Seen 1-5 and gate_opener/event.
  Settings (number entities, config category). They show what the Pi last REPORTED (fPort 14); a change
  is sent as one downlink 25 with every setting, 5 s after the last edit, and shows once the Pi confirms.
Events on gate_opener/event (NOT retained, so HA restarts never replay them):
  {"plate", "alias", "accepted", "opened", "confidence", "time"}
"""
import base64, json, logging, os, re, struct, threading, time, zlib
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import paho.mqtt.client as mqtt

CS_HOST = os.environ.get("CS_MQTT_HOST", "mosquitto")
APP_ID = os.environ["CS_APP_ID"]
DEV_EUI = os.environ["CS_DEV_EUI"].lower()
HA_HOST = os.environ.get("HA_MQTT_HOST", "homeassistant.local")
HA_USER = os.environ["HA_MQTT_USER"]
HA_PASS = os.environ["HA_MQTT_PASS"]
STATE_FILE = os.environ.get("STATE_FILE", "/data/state.json")
HEALTH_PORT = int(os.environ.get("HEALTH_PORT", "8321"))
OFFLINE_S = int(os.environ.get("OFFLINE_S", "600"))
HEALTH_EXPIRE_S = int(os.environ.get("HEALTH_EXPIRE_S", "2700"))   # 3 missed 15-min health reports
MOTION_EXPIRE_S = int(os.environ.get("MOTION_EXPIRE_S", "900"))   # unavailable if the 15 s check-ins stop

# Pi settings, in the order of the 11-byte fPort 14 report / downlink 25 (no version byte: 11 bytes is the
# largest uplink at the slowest US915 data rate; the Pi version comes in the health report).
# key, HA name, payload scale, min, max, step, unit, icon
SETTINGS = [
    ("min_conf", "Min OCR confidence", 100, 0.5, 1.0, 0.01, None, "mdi:target"),
    ("consensus", "Consensus frames", 1, 1, 10, 1, "frames", "mdi:counter"),
    ("repeat_s", "Repeat suppression", 0.1, 10, 2550, 10, "s", "mdi:timer-sand"),
    ("motion_pct", "Motion trigger", 10, 0, 25.5, 0.1, "%", "mdi:motion-sensor"),
    ("motion_hold_s", "Motion hold", 1, 1, 255, 1, "s", "mdi:timer-outline"),
    ("idle_check_s", "Idle check interval", 10, 0.1, 25.5, 0.1, "s", "mdi:timer-cog-outline"),
    ("max_fps", "Max detections per second", 10, 0, 25.5, 0.1, "det/s", "mdi:speedometer-slow"),
    ("threads", "Inference threads", 1, 1, 4, 1, None, "mdi:cpu-64-bit"),
    ("health_min", "Health interval", 1, 1, 255, 1, "min", "mdi:heart-pulse"),
    ("frame_pause_s", "Frame pause", 100, 0, 2.55, 0.01, "s", "mdi:pause"),
    ("status_s", "Check-in interval", 1, 5, 255, 1, "s", "mdi:timer-sync-outline"),
]
# Page 2: fPort 16 report / downlink 28 (person/vehicle/animal detection).
SETTINGS2 = [
    ("obj_interval_s", "Object check interval", 10, 0, 25.5, 0.1, "s", "mdi:account-search"),
    ("obj_conf", "Object confidence", 100, 0.2, 0.95, 0.01, None, "mdi:target-account"),
    ("obj_hold_s", "Object hold", 1, 0, 255, 1, "s", "mdi:timer-outline"),
    ("obj_move_pct", "Object must be moving", 10, 0, 25.5, 0.1, "%", "mdi:run"),
]
PAGES = ((SETTINGS, 25), (SETTINGS2, 28))
PLATE_RE = re.compile(r"^[A-Z0-9]{2,8}$")

BASE = "gate_opener"
DEVICE = {"identifiers": ["gate_opener"], "name": "Gate Opener", "manufacturer": "gate-opener",
          "model": "LPR Pi 4 + Heltec LoRa modem"}

log = logging.getLogger("gate-bridge")
lock = threading.RLock()


def now_iso():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def crc(plates):
    return zlib.crc32(",".join(sorted(plates)).encode()) & 0xFFFF


class State:
    def __init__(self, path):
        self.path = path
        self.d = {"plates": [], "aliases": {}, "recent": [], "last_uplink": 0, "pi_crc": None,
                  "pi_count": None, "list_parts": {}, "last_list_req": 0,
                  "versions": {}, "ver_parts": {}}
        try:
            with open(path) as f:
                self.d.update(json.load(f))
        except FileNotFoundError:
            pass

    def save(self):
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.d, f, indent=1)
        os.replace(tmp, self.path)


st = State(STATE_FILE)
# Versions from the Pi's fPort 15 report (boot + daily): short key -> (field, HA sensor name, icon).
VERSION_KEYS = {"lpr": ("gate_lpr", "gate-lpr version", "mdi:package-variant"),
                "fpo": ("fast_plate_ocr", "fast-plate-ocr version", "mdi:package-variant-closed"),
                "oim": ("open_image_models", "open-image-models version", "mdi:package-variant-closed"),
                "ort": ("onnxruntime", "ONNX Runtime version", "mdi:package-variant-closed"),
                "cv": ("opencv", "OpenCV version", "mdi:package-variant-closed"),
                "det": ("detector_model", "Plate detector model", "mdi:brain"),
                "ocr": ("ocr_model", "Plate OCR model", "mdi:brain"),
                "obj": ("object_model", "Object detector model", "mdi:brain"),
                "py": ("python", "Python version", "mdi:language-python"),
                "kern": ("kernel", "Pi kernel", "mdi:linux"),
                "os": ("os", "Pi OS", "mdi:raspberry-pi"),
                "hw": ("hardware", "Pi hardware", "mdi:chip"),
                "mdm": ("modem_firmware", "LoRa modem firmware", "mdi:radio-tower")}


def device_versions():
    v = st.d.get("versions") or {}
    if v.get("gate_lpr"):
        DEVICE["sw_version"] = "gate-lpr " + v["gate_lpr"]
    if v.get("hardware"):
        DEVICE["hw_version"] = v["hardware"]


device_versions()
ha = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gate-opener-bridge")
cs = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="gate-opener-bridge")


# ---------------------------------------------------------------- HA side
def disc(component, oid, cfg):
    cfg.update({"unique_id": f"gate_opener_{oid}", "object_id": f"gate_opener_{oid}", "device": DEVICE,
                "availability_topic": f"{BASE}/bridge", "payload_available": "online",
                "payload_not_available": "offline"})
    ha.publish(f"homeassistant/{component}/gate_opener/{oid}/config", json.dumps(cfg), retain=True)


def publish_discovery():
    disc("sensor", "accepted_plates", {"name": "Accepted plates", "state_topic": f"{BASE}/plates",
         "value_template": "{{ value_json.summary }}", "json_attributes_topic": f"{BASE}/plates",
         "json_attributes_template": "{{ {'plates': value_json.plates} | tojson }}", "icon": "mdi:card-text"})
    disc("sensor", "last_plate", {"name": "Last plate", "state_topic": f"{BASE}/recent",
         "value_template": "{{ value_json.last }}", "json_attributes_topic": f"{BASE}/recent",
         "json_attributes_template": "{{ {'recent': value_json.recent} | tojson }}", "icon": "mdi:car"})
    for i in range(5):
        disc("sensor", f"seen_{i + 1}", {"name": f"Seen {i + 1}", "state_topic": f"{BASE}/recent",
             "value_template": "{{ value_json.lines[%d] if value_json.lines | length > %d else 'none' }}" % (i, i),
             "icon": "mdi:history"})
    # Last contact is an ATTRIBUTE of Online, not its own sensor: a timestamp that changes every
    # minute flooded the device's Activity/logbook. Delete the old retained sensor config.
    ha.publish("homeassistant/sensor/gate_opener/last_contact/config", "", retain=True)
    disc("sensor", "sync", {"name": "Plate list sync", "state_topic": f"{BASE}/status",
         "value_template": "{{ value_json.sync }}", "icon": "mdi:sync"})
    disc("binary_sensor", "online", {"name": "Online", "state_topic": f"{BASE}/status",
         "value_template": "{{ 'ON' if value_json.online else 'OFF' }}", "device_class": "connectivity",
         "json_attributes_topic": f"{BASE}/status",
         "json_attributes_template": "{{ {'last_contact': value_json.last_contact} | tojson }}"})
    disc("text", "plate", {"name": "Plate", "command_topic": f"{BASE}/form/plate", "state_topic": f"{BASE}/form/plate_state",
         "pattern": r"^[A-Za-z0-9 -]{0,10}$", "max": 10, "icon": "mdi:card-text-outline"})
    disc("text", "alias", {"name": "Alias", "command_topic": f"{BASE}/form/alias", "state_topic": f"{BASE}/form/alias_state",
         "max": 40, "icon": "mdi:account"})
    disc("button", "add", {"name": "Add / update plate", "command_topic": f"{BASE}/cmd/add_form", "icon": "mdi:plus"})
    disc("button", "remove", {"name": "Remove plate", "command_topic": f"{BASE}/cmd/remove_form", "icon": "mdi:minus"})
    # Replaced by the Plate/Alias form above (2026-12-07): delete the old combined text entities.
    for old in ("add_plate", "remove_plate"):
        ha.publish(f"homeassistant/text/gate_opener/{old}/config", "", retain=True)
    disc("button", "refresh", {"name": "Refresh plate list", "command_topic": f"{BASE}/cmd/refresh",
         "icon": "mdi:refresh"})
    health_discovery()
    publish_form()


def health_discovery():
    def sensor(oid, name, field, unit=None, dclass=None, icon=None, diag=False, precision=None, attrs=False):
        cfg = {"name": name, "state_topic": f"{BASE}/health", "value_template": "{{ value_json.%s }}" % field,
               "expire_after": HEALTH_EXPIRE_S, "state_class": "measurement"}
        for k, v in (("unit_of_measurement", unit), ("device_class", dclass), ("icon", icon),
                     ("suggested_display_precision", precision)):
            if v is not None:
                cfg[k] = v
        if diag:
            cfg["entity_category"] = "diagnostic"
        if attrs:
            cfg["json_attributes_topic"] = f"{BASE}/health"
            cfg["json_attributes_template"] = ("{{ {'last_report': value_json.time, 'pi_version': value_json.version,"
                                               " 'camera_rtsp': value_json.camera_rtsp,"
                                               " 'under_voltage_since_boot': value_json.under_voltage_since_boot,"
                                               " 'throttled_since_boot': value_json.throttled_since_boot,"
                                               " 'gateways': value_json.gateways} | tojson }}")
        disc("sensor", oid, cfg)

    sensor("pi_temperature", "Pi temperature", "temp_c", "°C", "temperature", precision=0)
    sensor("cpu_usage", "CPU usage", "cpu_pct", "%", icon="mdi:cpu-64-bit", precision=0)
    sensor("detections_per_second", "Detections per second", "detections_per_s", "det/s", icon="mdi:speedometer",
           precision=1)
    sensor("stream_fps", "Stream decoded fps", "stream_fps", "fps", icon="mdi:cctv", precision=0)
    sensor("memory_used", "Memory used", "mem_pct", "%", icon="mdi:memory", diag=True, precision=0)
    sensor("pi_uptime", "Pi uptime", "uptime_h", "h", "duration", diag=True, precision=1, attrs=True)
    sensor("camera_reopens", "Camera reopens", "camera_reopens", icon="mdi:camera-retake", diag=True)
    sensor("lora_errors", "LoRa errors", "lora_errors", icon="mdi:alert-circle-outline", diag=True)
    sensor("lora_rssi", "LoRa RSSI", "rssi", "dBm", "signal_strength", diag=True)
    sensor("lora_snr", "LoRa SNR", "snr", "dB", icon="mdi:signal", diag=True, precision=1)
    disc("binary_sensor", "camera_connected", {"name": "Camera connected", "state_topic": f"{BASE}/health",
         "value_template": "{{ 'ON' if value_json.camera_connected else 'OFF' }}", "device_class": "connectivity",
         "expire_after": HEALTH_EXPIRE_S, "icon": "mdi:cctv"})
    disc("event", "camera_reboot", {"name": "Camera reboot", "state_topic": f"{BASE}/camera_reboot",
                                    "event_types": ["watchdog", "ha_button", "failed"],
                                    "device_class": "button", "icon": "mdi:cctv-off"})
    for oid, name, key, unit, dc in (("enclosure_temperature", "Enclosure temperature", "temp_c", "°C", "temperature"),
                                     ("enclosure_humidity", "Enclosure humidity", "humidity", "%", "humidity")):
        disc("sensor", oid, {"name": name, "state_topic": f"{BASE}/environment",
                             "value_template": "{{ value_json.%s if value_json.ok else None }}" % key,
                             "unit_of_measurement": unit, "device_class": dc, "state_class": "measurement"})
    disc("device_tracker", "location", {"name": "Location", "json_attributes_topic": f"{BASE}/gps",
         "source_type": "gps", "icon": "mdi:map-marker"})
    for oid, name, key, unit, icon in (("latitude", "Latitude", "latitude", "°", "mdi:latitude"),
                                       ("longitude", "Longitude", "longitude", "°", "mdi:longitude"),
                                       ("altitude", "Altitude", "altitude", "m", "mdi:altimeter"),
                                       ("gps_satellites", "GPS satellites", "satellites", None, "mdi:satellite-variant")):
        cfg = {"name": name, "state_topic": f"{BASE}/gps", "value_template": "{{ value_json.%s }}" % key,
               "icon": icon, "state_class": "measurement"}
        if unit:
            cfg["unit_of_measurement"] = unit
        if key in ("latitude", "longitude"):
            cfg["suggested_display_precision"] = 6
        disc("sensor", oid, cfg)
    disc("binary_sensor", "motion", {"name": "Motion", "state_topic": f"{BASE}/motion",
         "value_template": "{{ 'ON' if value_json.motion else 'OFF' }}", "device_class": "motion",
         "expire_after": MOTION_EXPIRE_S, "json_attributes_topic": f"{BASE}/motion",
         "json_attributes_template": "{{ {'last_motion': value_json.last_motion} | tojson }}"})
    for g, name, dclass, icon in (("person", "Person", "occupancy", "mdi:walk"),
                                  ("vehicle", "Vehicle", "motion", "mdi:car"),
                                  ("animal", "Animal", "motion", "mdi:paw")):
        disc("binary_sensor", g, {"name": name, "state_topic": f"{BASE}/motion", "device_class": dclass,
             "value_template": "{{ 'ON' if value_json.%s else 'OFF' }}" % g, "icon": icon,
             "expire_after": MOTION_EXPIRE_S, "json_attributes_topic": f"{BASE}/motion",
             "json_attributes_template": "{{ {'last_seen': value_json.last_%s} | tojson }}" % g})
    for field, name, icon in VERSION_KEYS.values():
        cfg = {"name": name, "state_topic": f"{BASE}/versions", "icon": icon, "entity_category": "diagnostic",
               "value_template": "{{ value_json.%s | default('unknown') }}" % field}
        if field == "gate_lpr":
            cfg.update({"json_attributes_topic": f"{BASE}/versions",
                        "json_attributes_template": "{{ {'reported': value_json.reported} | tojson }}"})
        disc("sensor", f"ver_{field}", cfg)
    disc("binary_sensor", "power_problem", {"name": "Power problem", "state_topic": f"{BASE}/health",
         "value_template": "{{ 'ON' if value_json.under_voltage_now or value_json.throttled_now else 'OFF' }}",
         "device_class": "problem", "expire_after": HEALTH_EXPIRE_S, "entity_category": "diagnostic"})
    for key, name, _, lo, hi, step, unit, icon in SETTINGS + SETTINGS2:
        cfg = {"name": name, "state_topic": f"{BASE}/settings", "value_template": "{{ value_json.%s }}" % key,
               "command_topic": f"{BASE}/set/{key}", "min": lo, "max": hi, "step": step, "mode": "box",
               "entity_category": "config", "icon": icon}
        if unit:
            cfg["unit_of_measurement"] = unit
        disc("number", f"set_{key}", cfg)
    disc("button", "read_settings", {"name": "Read settings from Pi", "command_topic": f"{BASE}/cmd/settings",
         "icon": "mdi:download", "entity_category": "diagnostic"})
    disc("switch", "tailscale", {"name": "Tailscale", "state_topic": f"{BASE}/health",
         "value_template": "{{ 'ON' if value_json.tailscale else 'OFF' }}",
         "command_topic": f"{BASE}/cmd/tailscale", "icon": "mdi:vpn", "entity_category": "config"})
    disc("switch", "modem_wifi", {"name": "Modem Wi-Fi", "state_topic": f"{BASE}/health",
         "value_template": "{{ 'ON' if value_json.modem_wifi else 'OFF' }}",
         "command_topic": f"{BASE}/cmd/modem_wifi", "icon": "mdi:wifi-cog", "entity_category": "config"})
    disc("button", "open_gate", {"name": "Open gate", "command_topic": f"{BASE}/cmd/open", "icon": "mdi:gate-open"})
    disc("button", "reboot", {"name": "Reboot gate Pi", "command_topic": f"{BASE}/cmd/reboot",
         "device_class": "restart", "entity_category": "config"})
    disc("button", "reboot_camera", {"name": "Reboot camera", "command_topic": f"{BASE}/cmd/reboot_camera",
         "device_class": "restart", "entity_category": "config"})
    disc("button", "request_health", {"name": "Request health report", "command_topic": f"{BASE}/cmd/health",
         "icon": "mdi:heart-pulse", "entity_category": "diagnostic"})


def publish_form():
    ha.publish(f"{BASE}/form/plate_state", st.d.get("form_plate", ""), retain=True)
    ha.publish(f"{BASE}/form/alias_state", st.d.get("form_alias", ""), retain=True)


def publish_state():
    with lock:
        d = st.d
        online = time.time() - d["last_uplink"] < OFFLINE_S
        in_sync = d["pi_crc"] is not None and d["pi_crc"] == crc(d["plates"])
        summary = ", ".join(label(p) for p in d["plates"]) or "none"
        if len(summary) > 250:
            summary = summary[:240].rsplit(",", 1)[0] + f", +{len(d['plates'])} total"
        ha.publish(f"{BASE}/plates", json.dumps({"count": len(d["plates"]), "summary": summary, "plates": [
            {"plate": p, "alias": d["aliases"].get(p, "")} for p in d["plates"]]}), retain=True)
        last = d["recent"][0] if d["recent"] else None
        last_label = label(last["plate"]) if last else "none"
        lines = [f"{label(e['plate'])} · {'opened' if e['opened'] else 'accepted' if e['accepted'] else 'not accepted'}"
                 f" · {local_time(e['time'])}" for e in d["recent"]]
        ha.publish(f"{BASE}/recent", json.dumps({"last": last_label, "lines": lines, "recent": d["recent"]}), retain=True)
        ha.publish(f"{BASE}/status", json.dumps({
            "online": online, "sync": "in sync" if in_sync else "syncing",
            "last_contact": datetime.fromtimestamp(d["last_uplink"], timezone.utc).isoformat(timespec="seconds")
            if d["last_uplink"] else None}), retain=True)


def label(plate):
    alias = st.d["aliases"].get(plate, "")
    return f"{plate} ({alias})" if alias else plate


def local_time(iso):
    try:
        t = datetime.fromisoformat(iso).astimezone()
        return t.strftime("%b %-d %-I:%M %p")
    except Exception:
        return iso


def norm_plate(s):
    return re.sub(r"[^A-Z0-9]", "", s.upper())


pending = {"timer": None}


def on_setting(key, text):
    spec = {k: (lo, hi) for k, _, _, lo, hi, *_ in SETTINGS + SETTINGS2}
    if key not in spec:
        return
    try:
        v = float(text)
    except ValueError:
        log.warning("bad value %r for %s", text, key)
        return
    lo, hi = spec[key]
    with lock:
        st.d.setdefault("desired", {})[key] = min(hi, max(lo, v))
        st.save()
        if pending["timer"]:
            pending["timer"].cancel()
        pending["timer"] = threading.Timer(5, send_settings)   # batch several edits into one downlink
        pending["timer"].start()
    log.info("HA set %s = %s (sent in 5 s)", key, v)


def send_settings():
    out = []
    with lock:
        cur = dict(st.d.get("settings") or {})
        desired = st.d.get("desired") or {}
        for page, port in PAGES:
            keys = [k for k, *_ in page]
            if not any(k in desired for k in keys):
                continue
            if any(k not in cur for k in keys):
                log.warning("no complete settings report from the Pi yet; asking for one before changing anything")
                out = [(26, b"\x00")]
                break
            vals = {**cur, **desired}
            out.append((port, bytes([max(0, min(255, int(round(vals[k] * scale)))) for k, _, scale, *_ in page])))
            for k in keys:
                desired.pop(k, None)
        st.d["desired"] = desired
        st.save()
    for port, payload in out:
        downlink(port, payload)


def on_ha_message(client, userdata, msg):
    text = msg.payload.decode(errors="ignore").strip()
    topic = msg.topic.rsplit("/", 1)[-1]
    if msg.topic.startswith(f"{BASE}/set/"):
        on_setting(topic, text)
        return
    if msg.topic.startswith(f"{BASE}/form/"):
        with lock:
            st.d["form_" + topic] = norm_plate(text) if topic == "plate" else text
            st.save()
            publish_form()
        return
    if topic in ("add_form", "remove_form"):
        with lock:
            plate, alias = st.d.get("form_plate", ""), st.d.get("form_alias", "")
            if not PLATE_RE.match(plate):
                log.warning("form: no valid plate in the Plate field (%r)", plate)
                return
            text = f"{plate}={alias}" if topic == "add_form" else plate
            topic = "add" if topic == "add_form" else "remove"
            st.d["form_plate"] = st.d["form_alias"] = ""
            st.save()
            publish_form()
    if not text and topic not in ("refresh", "reboot", "reboot_camera", "health", "settings", "open"):
        return
    with lock:
        if topic == "add":
            plate_part, _, alias = text.partition("=")
            plate = norm_plate(plate_part)
            if not PLATE_RE.match(plate):
                log.warning("bad plate %r", text)
                return
            if alias.strip():
                st.d["aliases"][plate] = alias.strip()
            else:
                st.d["aliases"].pop(plate, None)
            st.save()
            downlink(20, plate.encode())
            log.info("HA add %s alias %r", plate, alias.strip())
        elif topic == "remove":
            plate = norm_plate(text)
            st.d["aliases"].pop(plate, None)
            st.save()
            downlink(21, plate.encode())
            log.info("HA remove %s", plate)
        elif topic == "refresh":
            downlink(22, b"\x00")
        elif topic == "reboot":
            downlink(23, b"RB")
            log.warning("HA: reboot of the gate Pi requested")
        elif topic == "reboot_camera":
            downlink(31, b"CR")
            log.warning("HA: reboot of the gate camera requested")
        elif topic == "health":
            downlink(24, b"\x00")
        elif topic == "settings":
            downlink(26, b"\x00")
        elif topic == "tailscale":
            on = text.upper() == "ON"
            downlink(29, b"TS" + bytes([1 if on else 0]))
            log.warning("HA: tailscale %s on the gate Pi", "ON" if on else "OFF")
        elif topic == "modem_wifi":
            on = text.upper() == "ON"
            downlink(30, b"WF" + bytes([30 if on else 0]))
            log.warning("HA: LoRa modem Wi-Fi %s", "ON for 30 min" if on else "OFF")
        elif topic == "open":
            if time.time() - st.d.get("pi_up_at", 0) > 600:
                log.warning("HA: open gate NOT sent: no status from the Pi in 10 min (it would open whenever it came back)")
                return
            # The Pi's uptime minute right now, by our clock; the Pi refuses it once it is a few minutes old.
            expect = int(st.d["pi_up_min"] + (time.time() - st.d["pi_up_at"]) / 60) & 0xFFFF
            downlink(27, b"OP" + struct.pack(">H", expect))
            log.warning("HA: open gate requested (Pi uptime minute %d)", expect)
    publish_state()


def on_ha_connect(client, userdata, flags, rc, props=None):
    log.info("HA MQTT connected (%s)", rc)
    client.publish(f"{BASE}/bridge", "online", retain=True)
    client.subscribe(f"{BASE}/cmd/+")
    client.subscribe(f"{BASE}/set/+")
    client.subscribe(f"{BASE}/form/plate")
    client.subscribe(f"{BASE}/form/alias")
    publish_discovery()
    publish_state()


# ---------------------------------------------------------------- ChirpStack side
def downlink(fport, data: bytes):
    """Queue a downlink; ChirpStack sends it after the Pi's next uplink (status every 60 s)."""
    cs.publish(f"application/{APP_ID}/device/{DEV_EUI}/command/down", json.dumps(
        {"devEui": DEV_EUI, "confirmed": True, "fPort": fport, "data": base64.b64encode(data).decode()}))
    log.info("downlink queued fport %d %r", fport, data)


def on_uplink(fport, data, rx_time, rx_info=()):
    d = st.d
    if fport == 19 and len(data) >= 4:
        why, ok, down = struct.unpack(">BBH", data[:4])
        src = "watchdog" if why == 0 else "ha_button"
        ev = {"event_type": src if ok else "failed", "trigger": src, "camera_accepted": bool(ok),
              "down_s": down, "time": rx_time,
              "message": (f"camera down {down // 60} min {down % 60} s: Pi rebooted it" if why == 0
                          else "rebooted from the HA button") + ("" if ok else " (camera did not accept the reboot)")}
        ha.publish(f"{BASE}/camera_reboot", json.dumps(ev))      # not retained: an event, not a state
        log.warning("camera reboot: %s", ev["message"])
    elif fport == 18 and len(data) >= 4:
        t10, hum, ok = struct.unpack(">hBB", data[:4])
        d["environment"] = {"temp_c": t10 / 10, "humidity": hum, "ok": bool(ok), "time": rx_time}
        ha.publish(f"{BASE}/environment", json.dumps(d["environment"]), retain=True)
        log.info("environment %.1f C, %d %% (fresh %s)", t10 / 10, hum, bool(ok))
    elif fport in (2, 17) and len(data) >= 11:
        lat, lon, alt, sats = struct.unpack(">iihB", data[:11])
        d["gps"] = {"latitude": lat / 1e6, "longitude": lon / 1e6, "altitude": alt, "satellites": sats,
                    "gps_accuracy": 10, "source": "pi" if fport == 17 else "modem", "time": rx_time}
        ha.publish(f"{BASE}/gps", json.dumps(d["gps"]), retain=True)
        log.info("GPS position %.6f, %.6f, %d m, %d sats (fPort %d)", lat / 1e6, lon / 1e6, alt, sats, fport)
    elif fport == 10 and len(data) >= 6:
        _, count, pi_crc, up_min = struct.unpack(">BBHH", data[:6])
        d["pi_crc"], d["pi_count"] = pi_crc, count
        d["pi_up_min"], d["pi_up_at"] = up_min, time.time()   # for remote-open freshness
        if len(data) >= 7:                                     # v8+: motion byte (bit0 now, bit1 since last)
            m = {"motion": bool(data[6] & 3), "now": bool(data[6] & 1)}
            for bit, g in ((4, "person"), (8, "vehicle"), (16, "animal")):   # v10+
                m[g] = bool(data[6] & bit)
            for g in ("motion", "person", "vehicle", "animal"):
                if m[g]:
                    d["last_" + g] = rx_time
                m["last_" + g] = d.get("last_" + g)
            ha.publish(f"{BASE}/motion", json.dumps(m), retain=True)
        if pi_crc != crc(d["plates"]) and time.time() - d["last_list_req"] > 600:
            d["last_list_req"] = time.time()
            downlink(22, b"\x00")
    elif fport == 11 and len(data) >= 3:
        flags, conf, plate = data[0], data[1], data[2:].decode(errors="replace")
        ev = {"plate": plate, "alias": d["aliases"].get(plate, ""), "accepted": bool(flags & 1),
              "opened": bool(flags & 2), "confidence": conf / 100, "time": rx_time}
        d["recent"] = ([ev] + d["recent"])[:5]
        ha.publish(f"{BASE}/event", json.dumps(ev))
        log.info("plate event %s", ev)
    elif fport == 13 and len(data) >= 11:
        ver, temp, cpu, det10, flags, mem, decoded, reopens, up_min, lora_err = struct.unpack(">BbBBBBBBHB", data[:11])
        best = max(rx_info, key=lambda r: r.get("rssi", -999), default={})
        h = {"time": rx_time, "version": ver, "temp_c": temp, "cpu_pct": cpu, "detections_per_s": det10 / 10,
             "stream_fps": decoded, "mem_pct": mem, "uptime_h": round(up_min / 60, 2), "camera_reopens": reopens,
             "lora_errors": lora_err, "camera_connected": bool(flags & 1), "camera_rtsp": bool(flags & 2),
             "under_voltage_now": bool(flags & 4), "throttled_now": bool(flags & 8),
             "under_voltage_since_boot": bool(flags & 16), "throttled_since_boot": bool(flags & 32),
             "tailscale": bool(flags & 64) if ver >= 13 else None,
             "modem_wifi": bool(flags & 128) if ver >= 14 else None,
             "rssi": best.get("rssi"), "snr": best.get("snr"), "gateways": len(rx_info)}
        d["health"] = h
        ha.publish(f"{BASE}/health", json.dumps(h), retain=True)
        log.info("health %s", h)
    elif (fport == 14 and len(data) == len(SETTINGS)) or (fport == 16 and len(data) == len(SETTINGS2)):
        page = SETTINGS if fport == 14 else SETTINGS2
        vals = dict(d.get("settings") or {})          # both pages share one HA state topic
        vals.update({k: round(raw / scale, 3) for (k, _, scale, *_), raw in zip(page, data)})
        vals["time"] = rx_time
        d["settings"] = vals
        ha.publish(f"{BASE}/settings", json.dumps(vals), retain=True)
        log.info("settings from Pi %s", vals)
    elif fport == 15 and len(data) >= 2:
        seq, total = data[0], data[1]
        if seq == 0:
            d["ver_parts"] = {}
        d["ver_parts"][str(seq)] = data[2:].decode(errors="replace")
        if all(str(i) in d["ver_parts"] for i in range(total)):
            text = "".join(d["ver_parts"][str(i)] for i in range(total))
            d["ver_parts"] = {}
            v = {VERSION_KEYS[k][0] if k in VERSION_KEYS else k: val
                 for k, _, val in (p.partition("=") for p in text.split(";")) if k}
            old = {k: x for k, x in d["versions"].items() if k != "reported"}
            v["reported"] = rx_time
            d["versions"] = v
            ha.publish(f"{BASE}/versions", json.dumps(v), retain=True)
            log.info("versions from Pi: %s", v)
            if {k: x for k, x in v.items() if k != "reported"} != old:
                device_versions()
                publish_discovery()             # device card Firmware / Hardware lines
    elif fport == 12 and len(data) >= 2:
        seq, total = data[0], data[1]
        d["list_parts"][str(seq)] = data[2:].decode(errors="replace")
        if all(str(i) in d["list_parts"] for i in range(total)):
            joined = ",".join(d["list_parts"][str(i)] for i in range(total))
            d["plates"] = sorted(p for p in joined.split(",") if p)
            d["pi_crc"] = crc(d["plates"])
            d["list_parts"] = {}
            log.info("plate list from Pi: %s", d["plates"])
        elif seq == 0:
            d["list_parts"] = {"0": d["list_parts"]["0"]}


def on_cs_message(client, userdata, msg):
    try:
        up = json.loads(msg.payload)
        data = base64.b64decode(up.get("data") or "")
        with lock:
            st.d["last_uplink"] = time.time()
            on_uplink(up.get("fPort", 0), data, up.get("time") or now_iso(), up.get("rxInfo") or [])
            st.save()
        publish_state()
    except Exception:
        log.exception("bad uplink on %s", msg.topic)


def on_cs_connect(client, userdata, flags, rc, props=None):
    log.info("ChirpStack MQTT connected (%s)", rc)
    client.subscribe(f"application/{APP_ID}/device/{DEV_EUI}/event/up")


# ---------------------------------------------------------------- health
class Health(BaseHTTPRequestHandler):
    def do_GET(self):
        age = time.time() - st.d["last_uplink"] if st.d["last_uplink"] else None
        ok = age is not None and age < OFFLINE_S and ha.is_connected() and cs.is_connected()
        body = json.dumps({"ok": ok, "last_uplink_age_s": None if age is None else int(age),
                           "ha_mqtt": ha.is_connected(), "chirpstack_mqtt": cs.is_connected(),
                           "plates": len(st.d["plates"])}).encode()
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
    while True:                      # refresh "online" even when no uplinks arrive
        time.sleep(60)
        if ha.is_connected():
            publish_state()


if __name__ == "__main__":
    main()
