#!/usr/bin/env python3
"""Gate Opener LPR service for the gate Pi.

Reads plates from /dev/lprcam, decides locally whether to open, keeps the accepted-plate list and
a log of what it saw in SQLite, and talks to Home Assistant over LoRaWAN through the Heltec modem
on /dev/ttyUSB0 (see firmware/src/main.cpp for the serial protocol).

LoRa application protocol (fPort, payload):
  uplink  10  status   ver u8, plate count u8, list crc16 u16 BE, uptime minutes u16 BE
  uplink  11  event    flags u8 (bit0 accepted, bit1 opened), confidence u8 (0-100), plate ASCII
  uplink  12  list     seq u8, total u8, plates ASCII joined by ','   (reply to a list request)
  uplink  17  position lat i32, lon i32 (1e-6 deg), alt i16 m, sats u8 (big-endian, 11 bytes) from the modem's
              GPS: on the first fix, after moving > GPS_MOVE_M, and daily. The modem sends the same layout on
              fPort 2 by itself when the Pi is silent (keepalive).
  uplink  19  camera reboot  why u8 (0 watchdog, 1 HA button), ok u8 (1 = camera accepted the Reboot),
              down u16 BE (seconds the stream had been down; 0 for the HA button). One per reboot.
  uplink  18  environment  temp i16 (0.1 C), humidity u8 (%), ok u8 (1 = fresh reading) from the DHT22/AM2302 on
              GATE_DHT_GPIO (kernel dht11 driver: dtoverlay=dht11,gpiopin=4). Sent ONLY when the temperature moves a
              whole degree F (GATE_ENV_STEP_F) from the last value sent, plus once after start-up; humidity
              rides along. A median of the last 5 reads stops sensor jitter from sending.
  downlink 20 add      plate ASCII
  downlink 21 remove   plate ASCII
  downlink 22 send list (no payload needed)
  downlink 29 tailscale  b"TS" + u8 1 = on / 0 = off (enable/disable tailscaled, persists across reboots);
                         the state is health flag bit 6 (fPort 13), sent right after the change
  downlink 30 modem Wi-Fi b"WF" + u8 minutes (0 = off). Handled by the MODEM itself (works with the Pi down);
                         we only see it and report: health flag bit 7 = modem Wi-Fi on, sent on each change
  downlink 31 camera reboot b"CR": reboot the Reolink through its HTTP API (credentials from GATE_CAMERA).
                         The Pi also does this by itself when the stream has been down GATE_CAM_REBOOT_S (5 min).
"""
import json, logging, os, platform, queue, re, sqlite3, struct, subprocess, threading, time, urllib.parse, urllib.request, zlib
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp")  # before cv2 opens any stream
# ffmpeg logs a line per lost RTP packet / damaged macroblock: tens of thousands a minute when the decoder
# falls behind, enough for journald to drop our own lines. Fatal only; real failures show as reopens.
os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "8")
import cv2
import numpy as np
import serial

DB_PATH = os.environ.get("GATE_DB", "/var/lib/gate-lpr/gate.db")
CAMERA = os.environ.get("GATE_CAMERA", "/dev/lprcam")
IS_STREAM = CAMERA.startswith(("rtsp://", "rtsps://", "http://", "https://"))
CAMERA_LABEL = re.sub(r"//[^@/]*@", "//", CAMERA)   # never log the stream password
STATS_EVERY_S = float(os.environ.get("GATE_STATS_S", "60"))
MODEM = os.environ.get("GATE_MODEM", "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0")
STATUS_EVERY_S = int(os.environ.get("GATE_STATUS_S", "15"))   # also how often downlinks can arrive (Class A)
MIN_CONF = float(os.environ.get("GATE_MIN_CONF", "0.95"))
CONSENSUS = int(os.environ.get("GATE_CONSENSUS", "3"))         # same plate in N consecutive reads
REPEAT_S = int(os.environ.get("GATE_REPEAT_S", "120"))         # don't re-report a plate within this
FRAME_INTERVAL_S = float(os.environ.get("GATE_FRAME_S", "0.3"))  # pause between frames; 0 = run flat out
DETECTOR = os.environ.get("GATE_DETECTOR", "yolo-v9-t-384-license-plate-end2end")
OCR_MODEL = "cct-xs-v1-global-model"
# Person / vehicle / animal detection (YOLOX-tiny, COCO, Apache-2.0), only while there is motion. A detection
# counts only if enough of its box is MOVING, so a parked car or trailer never keeps the sensors on.
# Plate captures for finding false positives / negatives: the full frame (unannotated, so it can be re-run)
# + a JSON sidecar, under CAPTURE_DIR/YYYY-MM-DD/. "read" = every plate decision (accepted or not);
# "unread" = plate boxes with no confident read (at most one per CAPTURE_UNREAD_S). Kept CAPTURE_DAYS, and the
# oldest are deleted first whenever the folder passes CAPTURE_MAX_MB or the disk has under CAPTURE_MIN_FREE_MB.
CAPTURE_DIR = os.environ.get("GATE_CAPTURE_DIR", os.path.join(os.path.dirname(DB_PATH), "captures"))
CAPTURE_DAYS = int(os.environ.get("GATE_CAPTURE_DAYS", "183"))
CAPTURE_MAX_MB = int(os.environ.get("GATE_CAPTURE_MAX_MB", "4000"))
CAPTURE_MIN_FREE_MB = int(os.environ.get("GATE_CAPTURE_MIN_FREE_MB", "3000"))
CAPTURE_UNREAD_S = float(os.environ.get("GATE_CAPTURE_UNREAD_S", "30"))
CAPTURE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}/[A-Za-z0-9_.-]+\.jpg$")
STALL_S = float(os.environ.get("GATE_STALL_S", "10"))   # stream: reopen after this long with no usable frame
# Camera watchdog: a Reolink whose RTSP server wedges (2026-12-08: two clients on the main stream) never comes
# back by itself. After this long without a usable frame, reboot it through its HTTP API; 0 = never.
CAM_REBOOT_S = float(os.environ.get("GATE_CAM_REBOOT_S", "300"))
CAM_REBOOT_GAP_S = float(os.environ.get("GATE_CAM_REBOOT_GAP_S", "1800"))  # min time between automatic reboots
OBJ_MODEL = os.environ.get("GATE_OBJ_MODEL", os.path.join(os.path.dirname(DB_PATH), "yolox_tiny.onnx"))
OBJ_INTERVAL_S = float(os.environ.get("GATE_OBJ_INTERVAL_S", "1.0"))  # object check every N s of motion; 0 = off
OBJ_CONF = float(os.environ.get("GATE_OBJ_CONF", "0.5"))              # min detector score
OBJ_HOLD_S = float(os.environ.get("GATE_OBJ_HOLD_S", "10"))           # sensor stays on this long after a sighting
OBJ_MOVE_PCT = float(os.environ.get("GATE_OBJ_MOVE_PCT", "3"))        # % of the box that must be moving; 0 = any
OBJ_GROUPS = {"person": (0,), "vehicle": (1, 2, 3, 5, 7), "animal": tuple(range(14, 24))}   # COCO class ids
COCO = ("person bicycle car motorcycle airplane bus train truck boat light hydrant stop meter bench bird cat dog "
        "horse sheep cow elephant bear zebra giraffe").split()
VERSIONS_EVERY_S = 86400                  # version report (fPort 15): at boot, then daily
INFER_THREADS = int(os.environ.get("GATE_THREADS", "3"))   # ONNX threads for detector + OCR
DECODE_THREADS = int(os.environ.get("GATE_DECODE_THREADS", "1"))   # ffmpeg threads for an RTSP stream
MOTION_PCT = float(os.environ.get("GATE_MOTION_PCT", "0.5"))  # % of pixels changed that counts as motion; 0 = always detect
MOTION_HOLD_S = float(os.environ.get("GATE_MOTION_HOLD_S", "10"))  # keep detecting this long after motion
IDLE_CHECK_S = float(os.environ.get("GATE_IDLE_S", "0.5"))   # motion-check interval while idle
MAX_FPS = float(os.environ.get("GATE_MAX_FPS", "0"))         # cap on detections/s while active; 0 = no cap
WEB_PORT = int(os.environ.get("GATE_WEB_PORT", "8080"))   # test/status page; 0 = off
HEALTH_EVERY_S = int(os.environ.get("GATE_HEALTH_S", "900"))  # health uplink (fPort 13) interval
# Settings HA can change over LoRa (downlink 25, 11 bytes, same layout as the fPort 14 report; 11 bytes is
# the largest uplink at the slowest US915 data rate, so there is no version byte):
# (global name, payload scale, min, max). Saved in settings.json next to the database; they override
# the environment defaults above. GATE_THREADS needs new ONNX sessions, so changing it restarts the service.
SETTINGS = [("MIN_CONF", 100, 0.5, 1.0), ("CONSENSUS", 1, 1, 10), ("REPEAT_S", 0.1, 10, 2550),
            ("MOTION_PCT", 10, 0, 25.5), ("MOTION_HOLD_S", 1, 1, 255), ("IDLE_CHECK_S", 10, 0.1, 25.5),
            ("MAX_FPS", 10, 0, 25.5), ("INFER_THREADS", 1, 1, 4), ("HEALTH_EVERY_S", 1 / 60, 60, 15300),
            ("FRAME_INTERVAL_S", 100, 0, 2.55), ("STATUS_EVERY_S", 1, 5, 255)]
# Page 2 (fPort 16 report / downlink 28): the 11-byte page 1 is full.
SETTINGS2 = [("OBJ_INTERVAL_S", 10, 0, 25.5), ("OBJ_CONF", 100, 0.2, 0.95), ("OBJ_HOLD_S", 1, 0, 255),
             ("OBJ_MOVE_PCT", 10, 0, 25.5)]
SETTINGS_PATH = os.path.join(os.path.dirname(DB_PATH), "settings.json")
# Gate opener relay: a GPIO drives a relay module whose contact is wired to the opener's push-button (or
# better, OPEN-only) input. Active-high by default: GPIO17 is pulled low at power-on, and config.txt pins it
# low (gpio=17=op,dl), so the relay stays off through every boot.
RELAY_GPIO = int(os.environ.get("GATE_RELAY_GPIO", "17"))          # BCM number; physical pin 11. -1 = no relay
RELAY_CHIP = os.environ.get("GATE_RELAY_CHIP", "gpiochip0")
RELAY_ACTIVE_LOW = os.environ.get("GATE_RELAY_ACTIVE_LOW", "0") == "1"
RELAY_PULSE_S = float(os.environ.get("GATE_RELAY_PULSE_S", "0.5"))  # how long the "button" is held
RELAY_COOLDOWN_S = float(os.environ.get("GATE_RELAY_COOLDOWN_S", "5"))  # ignore a second open this soon
# A remote open (downlink 27) carries the Pi uptime minute the bridge expects; anything older than this many
# minutes (or from before a restart) is refused, so a command queued while the Pi was offline never fires later.
REMOTE_MAX_AGE_MIN = 3
REBOOT_MIN_UPTIME_S = 300
CLOCK_STEP_S = float(os.environ.get("GATE_CLOCK_STEP_S", "1.0"))  # set the clock from GPS time when off by more
CLOCK_ROUGH_S = 10.0       # ...or, before the modem trusts its GPS time (leap seconds), only when off by more than this
ENV_EVERY_S = 30           # DHT22 read interval (it needs >= 2 s between reads)
ENV_STEP_F = float(os.environ.get("GATE_ENV_STEP_F", "1.0"))  # send when the temperature moves this much (deg F)
ENV_SEND_MIN_S = 120       # and never more than one environment uplink per 2 min
GPS_MOVE_M = float(os.environ.get("GATE_GPS_MOVE_M", "25"))       # resend the position after moving this far
GPS_EVERY_S = int(os.environ.get("GATE_GPS_EVERY_S", "72000"))    # and at least this often (the modem powers
                                                                  # its GPS for a fix about once a day)
TAILSCALE_UNIT = "tailscaled.service"   # ignore a reboot downlink this soon after boot (no reboot loops)
VERSION = 23
PLATE_RE = re.compile(r"^[A-Z0-9]{2,8}$")

log = logging.getLogger("gate-lpr")


# ---------------------------------------------------------------- storage
class Store:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.db = sqlite3.connect(path, check_same_thread=False)
        self.lock = threading.Lock()
        with self.lock, self.db:
            self.db.execute("CREATE TABLE IF NOT EXISTS plates (plate TEXT PRIMARY KEY, added REAL)")
            self.db.execute("CREATE TABLE IF NOT EXISTS seen (id INTEGER PRIMARY KEY, ts REAL, plate TEXT,"
                            " accepted INTEGER, opened INTEGER, conf REAL)")

    def plates(self):
        with self.lock:
            return sorted(r[0] for r in self.db.execute("SELECT plate FROM plates"))

    def add(self, plate):
        with self.lock, self.db:
            self.db.execute("INSERT OR IGNORE INTO plates VALUES (?, ?)", (plate, time.time()))

    def remove(self, plate):
        with self.lock, self.db:
            self.db.execute("DELETE FROM plates WHERE plate = ?", (plate,))

    def accepted(self, plate):
        with self.lock:
            return self.db.execute("SELECT 1 FROM plates WHERE plate = ?", (plate,)).fetchone() is not None

    def log_seen(self, plate, accepted, opened, conf):
        with self.lock, self.db:
            self.db.execute("INSERT INTO seen (ts, plate, accepted, opened, conf) VALUES (?,?,?,?,?)",
                            (time.time(), plate, int(accepted), int(opened), conf))
            self.db.execute("DELETE FROM seen WHERE ts < ?", (time.time() - 365 * 86400,))


def _recent(self, n=10):
    with self.lock:
        return [dict(ts=r[0], plate=r[1], accepted=bool(r[2]), opened=bool(r[3]), conf=r[4]) for r in
                self.db.execute("SELECT ts, plate, accepted, opened, conf FROM seen ORDER BY ts DESC LIMIT ?", (n,))]


Store.recent = _recent


def list_crc(plates):
    return zlib.crc32(",".join(sorted(plates)).encode()) & 0xFFFF


# ---------------------------------------------------------------- LoRa modem
class Modem:
    """One uplink at a time: write TX, wait for TXDONE, pass any RX downlink to on_downlink."""

    def __init__(self, port, on_downlink, on_wifi=None):
        self.port, self.on_downlink, self.on_wifi = port, on_downlink, on_wifi
        self.out = queue.Queue(maxsize=50)
        self.ctrl = queue.Queue(maxsize=10)      # raw command lines (WIFI ON n, WIFI OFF) for the modem
        self.maxlen = 11
        self.joined = False
        self.stats = dict(port_open=False, devaddr=None, joins=0, modem_reboots=0, uplinks=0, tx_ok=0, tx_err=0,
                          acks=0, no_ack=0, no_txdone=0, downlinks=0, last_tx=None, last_rx=None, keepalive_s=None,
                          fw=None, wifi=dict(state="unknown", ip=None, left_s=None), gps=None, gps_fix=None,
                          clock=None)
        threading.Thread(target=self._run, daemon=True).start()

    def send(self, fport, payload: bytes, confirmed=False, tries=2):
        try:
            self.out.put_nowait((fport, payload, confirmed, tries))
        except queue.Full:
            log.warning("uplink queue full, dropping fport %d", fport)

    def command(self, line):
        """Send a control line to the modem (between uplinks)."""
        try:
            self.ctrl.put_nowait(line)
            return True
        except queue.Full:
            return False

    def gps_time(self, t, trusted=True):
        """UTC from the modem's GPS. Without NTP (no internet at the gate, and a Pi 4 has no RTC) set the clock
        from it when it is more than CLOCK_STEP_S off; with NTP just record the offset. Needs CAP_SYS_TIME
        (gate-lpr.service AmbientCapabilities)."""
        off = t - time.time()
        try:
            ntp = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True,
                                 text=True, timeout=5).stdout.strip() == "yes"
        except Exception:
            ntp = False
        c = dict(ts=time.time(), offset=round(off, 3), ntp=ntp, trusted=trusted,
                 set_at=(self.stats["clock"] or {}).get("set_at"))
        # Untrusted = the receiver may not have the leap seconds yet (it runs ~3 s fast): fix only gross errors.
        if not ntp and abs(off) > (CLOCK_STEP_S if trusted else CLOCK_ROUGH_S):
            try:
                time.clock_settime(time.CLOCK_REALTIME, t)
                c["set_at"], c["ts"] = time.time(), time.time()
                log.warning("clock set from GPS time: it was %+.1f s off (no NTP)", off)
            except OSError as e:
                log.error("clock is %+.1f s off but cannot be set: %s", off, e)
        else:
            log.info("GPS time%s: clock %+.3f s off (%s)", "" if trusted else " (not yet trusted)", off,
                     "NTP synced" if ntp else "within tolerance")
        self.stats["clock"] = c

    def wifi_on(self):
        return self.stats["wifi"]["state"] in ("on", "connecting")

    def _run(self):
        while True:
            try:
                with serial.Serial(self.port, 115200, timeout=1) as s:
                    log.info("modem port open")
                    self.stats["port_open"] = True
                    self._loop(s)
            except (serial.SerialException, OSError) as e:
                log.error("modem: %s; retry in 10 s", e)
                self.joined = False
                self.stats["port_open"] = False
                time.sleep(10)
            except Exception:
                # Never let one bad line end this thread: it is the only path to LoRa (seen 2026-12-08).
                log.exception("modem thread error; reopening in 5 s")
                self.stats["port_open"] = False
                time.sleep(5)

    def _read_until(self, s, prefix, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = s.readline().decode(errors="replace").strip()
            if line:
                self._handle(line)
                if line.startswith(prefix):
                    return line
        return None

    def _handle(self, line):
        if line.startswith("RX "):
            parts = line.split()
            if len(parts) < 2 or not parts[1].isdigit():
                log.warning("garbled modem line %r", line)
                return
            self.stats["downlinks"] += 1
            self.stats["last_rx"] = dict(ts=time.time(), fport=int(parts[1]), hex=parts[2] if len(parts) > 2 else "")
            try:
                self.on_downlink(int(parts[1]), bytes.fromhex(parts[2]) if len(parts) > 2 else b"")
            except Exception:
                log.exception("bad downlink line %r", line)
        elif line.startswith("JOINED"):
            self.joined = True
            self.stats["joins"] += 1
            self.stats["devaddr"] = line.split()[1] if len(line.split()) > 1 else None
            log.info("modem %s", line)
        elif line.startswith("READY"):
            self.joined = False
            self.stats["modem_reboots"] += 1
            log.info("modem rebooted")
            if self.wifi_on():                   # a reboot (e.g. after an OTA update) always starts with Wi-Fi off
                self._handle("WIFI off")
        elif line.startswith("STATE "):
            self.joined = line.split()[1] == "1"
        elif line.startswith("VERSION "):
            self.stats["fw"] = line.split()[1]
        elif line.startswith("WIFI "):
            p = line.split()
            first = self.stats["wifi"]["state"] == "unknown"   # first report after we (re)started
            was = self.wifi_on()
            self.stats["wifi"] = dict(state=p[1], ip=p[2] if len(p) > 2 and p[2] != "-" else None,
                                      left_s=int(p[3]) if len(p) > 3 and p[3].isdigit() else None)
            if was != self.wifi_on() or p[1] == "on":
                log.info("modem %s", line)
            if was != self.wifi_on() and self.on_wifi and not first:   # boot health report covers the first
                threading.Thread(target=self.on_wifi, daemon=True).start()
        elif line.startswith("GPS "):
            p = line.split()
            if len(p) < 8 or p[1] not in ("0", "1"):
                log.warning("garbled modem line %r", line)
                return
            try:
                fix = p[1] == "1"
                g = dict(ts=time.time(), fix=fix, sats=int(p[5]), pin=int(p[7]),
                         lat=float(p[2]) if fix else None, lon=float(p[3]) if fix else None,
                         alt=float(p[4]) if fix else None, hdop=float(p[6]) if fix else None,
                         power=p[9] if len(p) > 9 else "always")
            except ValueError:
                log.warning("garbled modem line %r", line)
                return
            old = self.stats["gps"]
            if old is None or old["fix"] != fix:
                log.info("modem GPS: %s", line)
            self.stats["gps"] = g
            if fix:
                self.stats["gps_fix"] = g        # the last fix, kept while the modem has its GPS powered down
        elif line.startswith("TIME "):
            try:
                p = line.split()
                self.gps_time(int(p[1]) / 1000, len(p) < 3 or p[2] == "1")
            except (ValueError, IndexError):
                log.warning("garbled modem line %r", line)
        elif line.startswith("#"):
            log.debug("modem %s", line)

    def _loop(self, s):
        s.write(b"VERSION\nSTATUS\n")
        self._read_until(s, "STATE", 3)
        while True:
            line = s.readline().decode(errors="replace").strip()
            if line:
                self._handle(line)
            while not self.ctrl.empty():
                s.write((self.ctrl.get_nowait() + "\n").encode())
            if not self.joined:
                continue
            try:
                fport, payload, confirmed, tries = self.out.get_nowait()
            except queue.Empty:
                continue
            s.write(f"TX {fport} {payload.hex().upper()}{' C' if confirmed else ''}\n".encode())
            done = self._read_until(s, "TXDONE", 60)
            if done and len(done.split()) < 4:
                log.warning("garbled TXDONE line %r", done)
                done = None
            if done:
                parts = done.split()
                self.maxlen = int(parts[4]) if len(parts) > 4 else self.maxlen
                st = self.stats
                st["uplinks"] += 1
                st["tx_ok" if parts[2] == "ok" else "tx_err"] += 1
                if confirmed:
                    st["acks" if parts[3] == "ack" else "no_ack"] += 1
                st["last_tx"] = dict(ts=time.time(), fport=fport, bytes=len(payload), result=parts[2],
                                     ack=parts[3], confirmed=confirmed)
                log.info("uplink fport %d %d B: %s", fport, len(payload), " ".join(parts[2:4]))
                if (parts[2] != "ok" or (confirmed and parts[3] != "ack")) and tries > 1:
                    time.sleep(5)
                    self.send(fport, payload, confirmed, tries - 1)   # retry at the back of the queue
            else:
                self.stats["no_txdone"] += 1
                log.warning("no TXDONE for fport %d", fport)


# ---------------------------------------------------------------- settings
def apply_settings(values):
    g = globals()
    for name, _, lo, hi in SETTINGS + SETTINGS2:
        if name in values:
            v = values[name]
            g[name] = type(g[name])(min(hi, max(lo, v)))


def save_settings(values=None):
    values = {n: globals()[n] for n, *_ in SETTINGS + SETTINGS2}     # always every page, current values
    os.makedirs(os.path.dirname(SETTINGS_PATH), exist_ok=True)
    tmp = SETTINGS_PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(values, f, indent=1)
    os.replace(tmp, SETTINGS_PATH)


def load_settings():
    try:
        with open(SETTINGS_PATH) as f:
            apply_settings(json.load(f))
    except FileNotFoundError:
        pass
    except Exception:
        log.exception("bad %s, using defaults", SETTINGS_PATH)


# ---------------------------------------------------------------- status page
_cpu_prev = {}


def cpu_pct(key):
    """CPU busy % since the last call with the same key (each reader keeps its own window)."""
    with open("/proc/stat") as f:
        v = [int(x) for x in f.readline().split()[1:8]]
    idle, total = v[3] + v[4], sum(v)
    prev, _cpu_prev[key] = _cpu_prev.get(key), (idle, total)
    if prev and total > prev[1]:
        return round(100 * (1 - (idle - prev[0]) / (total - prev[1])), 1)
    return None


def throttled_bits():
    r = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2)
    return int(r.stdout.strip().split("=")[-1], 16) if r.returncode == 0 else None


def tailscale_on():
    """tailscaled running (HA's Tailscale switch). No sudo needed to ask."""
    try:
        return subprocess.run(["systemctl", "is-active", "--quiet", TAILSCALE_UNIT], timeout=5).returncode == 0
    except Exception:
        return False


def system_stats():
    out = {}
    try:
        out["cpu_pct"] = cpu_pct("page")
        out["load"] = [float(x) for x in open("/proc/loadavg").read().split()[:3]]
        out["cores"] = os.cpu_count()
        out["temp_c"] = round(int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000, 1)
        m = dict(l.split(":", 1) for l in open("/proc/meminfo").read().splitlines() if ":" in l)
        out["mem_used_pct"] = round(100 * (1 - int(m["MemAvailable"].split()[0]) / int(m["MemTotal"].split()[0])), 1)
        out["proc_rss_mb"] = round(int(dict(l.split(":", 1) for l in open("/proc/self/status")
                                            .read().splitlines())["VmRSS"].split()[0]) / 1024)
        t = throttled_bits()
        out["throttled"] = hex(t) if t is not None else None
        out["sys_uptime_s"] = round(float(open("/proc/uptime").read().split()[0]))
    except Exception as e:
        out["error"] = str(e)
    return out


STATUS_PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Gate Opener - test</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font:14px system-ui,sans-serif;margin:0;background:#111;color:#ddd}
header{padding:10px 16px;background:#1d1d1d;display:flex;gap:16px;align-items:baseline}
h1{font-size:18px;margin:0}main{display:grid;grid-template-columns:minmax(0,2fr) minmax(280px,1fr);gap:12px;padding:12px}
@media(max-width:900px){main{grid-template-columns:1fr}}
.card{background:#1b1b1b;border:1px solid #2a2a2a;border-radius:8px;padding:10px 12px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.05em;color:#999;margin:0 0 8px}
img{width:100%;border-radius:6px;background:#000;min-height:120px}
.big{display:flex;gap:18px;flex-wrap:wrap;margin-bottom:10px}.big div{min-width:90px}
.big b{display:block;font-size:26px;color:#fff}.big span{color:#999;font-size:12px}
table{width:100%;border-collapse:collapse}td{padding:3px 0;border-bottom:1px solid #262626;vertical-align:top}
td:first-child{color:#999;width:45%}.ok{color:#5c5}.bad{color:#e66}.warn{color:#eb5}.muted{color:#888}
</style></head><body>
<header><h1>Gate Opener</h1><a href="captures" style="margin-right:12px">captures</a><span id="hdr" class="muted">loading...</span></header>
<main>
<div>
 <div class="card"><div class="big">
  <div><b id="fps">-</b><span>detections / s</span></div><div><b id="ms">-</b><span>ms per frame</span></div>
  <div><b id="dec">-</b><span>stream decoded fps</span></div><div><b id="bps">-</b><span>plate boxes / s</span></div>
  <div><b id="cpu">-</b><span>CPU</span></div><div><b id="mot">-</b><span id="motl">motion</span></div></div>
  <img id="frame" alt="last frame"><div id="boxes" class="muted"></div></div>
</div>
<div>
 <div class="card"><h2>Camera / RTSP</h2><table id="cam"></table></div>
 <div class="card"><h2>LoRa</h2><table id="lora"></table></div>
 <div class="card"><h2>System</h2><table id="sys"></table></div>
 <div class="card"><h2>Plates</h2><table id="plates"></table></div>
 <div class="card"><h2>People / vehicles / animals</h2><table id="objs"></table></div>
 <div class="card"><h2>Versions</h2><table id="vers"></table></div>
</div></main>
<script>
const $=id=>document.getElementById(id);
const ago=t=>{if(!t)return'-';const s=Math.round(Date.now()/1000-t);return s<90?s+' s ago':s<5400?Math.round(s/60)+' min ago':Math.round(s/3600)+' h ago'};
const rows=(id,r)=>$(id).innerHTML=r.map(([k,v,c])=>`<tr><td>${k}</td><td class="${c||''}">${v??'-'}</td></tr>`).join('');
const dur=s=>s<3600?Math.round(s/60)+' min':(s/3600).toFixed(1)+' h';
async function tick(){
 try{
  const d=await (await fetch('stats.json')).json(),c=d.camera,x=d.detection,l=d.lora,s=d.system;
  $('hdr').textContent=`v${d.version} \u00b7 up ${dur(d.uptime_s)} \u00b7 ${new Date(d.time*1000).toLocaleTimeString()}`;
  $('fps').textContent=x.fps??'-';$('ms').textContent=x.ms_per_frame??'-';$('dec').textContent=x.decoded_fps??'n/a';
  $('bps').textContent=x.boxes_per_s??'-';
  $('mot').textContent=x.motion_active?'ACTIVE':'idle';$('mot').className=x.motion_active?'ok':'muted';
  $('motl').textContent=`motion ${x.motion_pct}% (trigger ${x.motion_threshold}%)`;$('cpu').textContent=s.cpu_pct!=null?s.cpu_pct+'%':'-';
  $('boxes').textContent=(x.last_boxes||[]).length?'Last frame: '+x.last_boxes.map(b=>`${b.text||'?'} (${b.conf})`).join(', '):'Last frame: no plate boxes';
  rows('cam',[['Source',c.camera],['Status',c.camera_open?'open':'NOT OPEN',c.camera_open?'ok':'bad'],
   ['Resolution',c.width?c.width+' \u00d7 '+c.height:'-'],['Camera fps',c.camera_fps],['Decoded fps (10 s)',x.decoded_fps??'n/a'],
   ['Last frame',x.last_frame_age_s!=null?x.last_frame_age_s+' s old':'-',x.last_frame_age_s>5?'bad':''],
   ['Reopens',c.reopens,c.reopens?'warn':''],['Camera reboots',c.cam_reboots?`${c.cam_reboots}, last ${ago(c.cam_reboot_at)}: ${c.cam_reboot_result||'...'}`:'0',c.cam_reboots?'warn':''],['Idle motion checks',c.idle_checks],['Frames processed',c.frames],['Plate boxes',c.plate_boxes],['Reads \u2265 min conf',c.accepted_reads]]);
  const tx=l.last_tx,rx=l.last_rx;
  rows('lora',[['Modem port',l.port_open?'open':'closed',l.port_open?'ok':'bad'],['Joined',l.joined?'yes ('+(l.devaddr||'?')+')':'no',l.joined?'ok':'bad'],
   ['Queue',l.queue,l.queue>3?'warn':''],['Max payload',l.maxlen+' B'],['Uplinks ok / err',`${l.tx_ok} / ${l.tx_err}`,l.tx_err?'warn':''],
   ['Confirmed ack / no ack',`${l.acks} / ${l.no_ack}`,l.no_ack?'warn':''],['No TXDONE',l.no_txdone,l.no_txdone?'bad':''],
   ['Last uplink',tx?`port ${tx.fport}, ${tx.bytes} B, ${tx.result}/${tx.ack}, ${ago(tx.ts)}`:'-'],
   ['Downlinks',l.downlinks],['Last downlink',rx?`port ${rx.fport} ${rx.hex}, ${ago(rx.ts)}`:'-'],['Joins / modem reboots',`${l.joins} / ${l.modem_reboots}`],
   ['Modem firmware',l.fw?'v'+l.fw:'?'],
   ['GPS',!l.gps?'no report':l.gps.pin<0?'not found':(l.gps.fix?`fix, ${l.gps.sats} sats, HDOP ${l.gps.hdop}`:l.gps.power=='off'?'powered down (saves ~45 mA)':`no fix (${l.gps.sats} sats)`)+` \u00b7 power ${l.gps.power}`,l.gps&&(l.gps.fix||l.gps.power=='off')?'':'warn'],
   ['Clock',!l.clock?'no GPS time yet':(l.clock.ntp?'NTP synced':'no NTP')+` \u00b7 GPS says ${l.clock.offset>=0?'+':''}${l.clock.offset} s \u00b7 ${ago(l.clock.ts)}`+(l.clock.set_at?` \u00b7 set from GPS ${ago(l.clock.set_at)}`:'')],
   ['Last GPS fix',l.gps_fix?`${l.gps_fix.lat.toFixed(6)}, ${l.gps_fix.lon.toFixed(6)} \u00b7 ${l.gps_fix.alt} m \u00b7 ${ago(l.gps_fix.ts)}`:'-'],['Modem Wi-Fi',l.wifi.state+(l.wifi.ip?' '+l.wifi.ip:'')+(l.wifi.left_s!=null?', '+Math.round(l.wifi.left_s/60)+' min left':''),l.wifi.state=='off'?'':'warn']]);
  rows('sys',[['CPU',s.cpu_pct!=null?s.cpu_pct+'% of '+s.cores+' cores':'-',s.cpu_pct>90?'warn':''],['Load',(s.load||[]).join(' ')],
   ['Temperature',s.temp_c!=null?s.temp_c+' \u00b0C':'-',s.temp_c>75?'bad':s.temp_c>65?'warn':''],
   ['Enclosure (DHT22)',d.env?`${(d.env.temp_c*9/5+32).toFixed(1)} \u00b0F (${d.env.temp_c} \u00b0C) \u00b7 ${d.env.humidity} % RH \u00b7 ${ago(d.env.ts)}`:'no sensor reading',d.env?'':'warn'],['Memory used',s.mem_used_pct+'%'],
   ['gate-lpr RSS',s.proc_rss_mb+' MB'],['Throttled',s.throttled,s.throttled&&s.throttled!=='0x0'?'warn':'ok']]);
  const lo=c.last_open;
  rows('plates',[['Accepted',d.plates.join(', ')||'none'],['Gate relay',`GPIO${d.settings.relay_gpio} \u00b7 ${c.relay_pulses||0} pulses`],
   ['Last open',lo?`${lo.by}, ${ago(lo.ts)}`:'-'],
   ...d.recent.map(r=>[new Date(r.ts*1000).toLocaleString([], {month:'short',day:'numeric',hour:'numeric',minute:'2-digit'}),
     `${r.plate} ${r.accepted?'accepted':'rejected'}${r.opened?', opened':''} (${r.conf.toFixed(2)})`,r.accepted?'ok':'muted'])]);
  const ob=x.objects||{};
  rows('objs',[...['person','vehicle','animal'].map(g=>[g[0].toUpperCase()+g.slice(1),ob[g]?(ob[g].active?'YES':'no')+(ob[g].last_seen?` \u00b7 last ${ago(ob[g].last_seen)}`:''):'-',ob[g]&&ob[g].active?'ok':'muted']),
   ['Check',x.object_check_s?`every ${x.object_check_s} s of motion, ${x.object_ms??'-'} ms`:'off'],
   ['Last check',(x.last_objects||[]).map(o=>`${o.label} ${o.score}${o.moving?'':' (still)'}`).join(', ')||'nothing']]);
  const V={obj:'Object model',lpr:'gate-lpr',fpo:'fast-plate-ocr',oim:'open-image-models',ort:'onnxruntime',cv:'OpenCV',det:'Detector model',ocr:'OCR model',py:'Python',kern:'Kernel',os:'OS',hw:'Hardware'};
  rows('vers',Object.entries(d.versions||{}).map(([k,v])=>[V[k]||k,v]));
  $('frame').src='frame.jpg?'+Date.now();
 }catch(e){$('hdr').textContent='no connection: '+e}
}
tick();setInterval(tick,1000);
</script></body></html>
"""


# ---------------------------------------------------------------- gate app
class LatestFrame:
    """Reads a network stream on its own thread so a detector slower than the camera never falls
    behind real time. Every packet is decoded (grab, H.264 needs that), but only a frame somebody
    asks for is converted to a BGR image (retrieve), which is most of the per-frame CPU."""

    def __init__(self, cap):
        self.cap, self.frame, self.count, self.running = cap, None, 0, True
        self.count_total = 0
        self.want = False
        self.bad = 0                  # consecutive failed retrieves (ffmpeg "Out of memory on av_frame_get_buffer")
        self.cond = threading.Condition()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        while self.running:
            ok = self.cap.grab()
            with self.cond:
                if not ok:
                    self.running = False   # stream ended or errored: camera_loop reopens it
                    self.cond.notify_all()
                    break
                self.count, self.count_total = self.count + 1, self.count_total + 1
                want = self.want
            if want:
                ok, f = self.cap.retrieve()
                with self.cond:
                    if ok:
                        self.frame, self.want, self.bad = f, False, 0
                    else:
                        self.bad += 1
                        if self.bad >= 25:     # packets arrive but never decode: this session is broken
                            log.error("stream decodes nothing (%d failed frames); reopening", self.bad)
                            self.running = False
                    self.cond.notify_all()

    def get(self, timeout):
        """The next frame decoded after this call, or None if none arrives within timeout."""
        with self.cond:
            self.frame, self.want = None, True
            end = time.time() + timeout
            while self.frame is None and self.running and time.time() < end:
                self.cond.wait(end - time.time())
            f, self.frame = self.frame, None
            return f

    def take_count(self):
        with self.cond:
            c, self.count = self.count, 0
            return c

    def stop(self):
        """True once the reader thread is out of grab(); only then may the capture be released."""
        self.running = False
        self.thread.join(40)      # grab() returns within the 5 s read timeout (30 s if that is ignored)
        return not self.thread.is_alive()


class Captures:
    """Saves plate frames on a background thread and keeps the folder within its age and size limits."""

    def __init__(self):
        self.q = queue.Queue(maxsize=8)
        self.stats = dict(saved=0, dropped=0, deleted=0, files=0, mb=0.0, free_mb=0, last=None)
        os.makedirs(CAPTURE_DIR, exist_ok=True)
        threading.Thread(target=self.writer, daemon=True).start()
        threading.Thread(target=self.janitor, daemon=True).start()

    def add(self, kind, frame, boxes, **info):
        t = time.time()
        meta = dict(time=t, kind=kind, boxes=[dict(box=[int(v) for v in b[:4]], text=b[4], conf=round(b[5], 3))
                                              for b in boxes], **info)
        try:
            self.q.put_nowait((t, kind, frame, meta))
        except queue.Full:
            self.stats["dropped"] += 1

    def writer(self):
        while True:
            t, kind, frame, meta = self.q.get()
            try:
                if self.free_mb() < CAPTURE_MIN_FREE_MB:
                    self.trim()
                    if self.free_mb() < CAPTURE_MIN_FREE_MB:
                        self.stats["dropped"] += 1
                        log.warning("capture skipped: disk nearly full")
                        continue
                lt = time.localtime(t)
                day = os.path.join(CAPTURE_DIR, time.strftime("%Y-%m-%d", lt))
                os.makedirs(day, exist_ok=True)
                label = re.sub(r"[^A-Z0-9]", "", meta.get("plate") or "") or "none"
                name = f"{time.strftime('%H%M%S', lt)}-{int(t * 1000) % 1000:03d}_{kind}_{label}"
                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    continue
                with open(os.path.join(day, name + ".jpg"), "wb") as f:
                    f.write(buf.tobytes())
                with open(os.path.join(day, name + ".json"), "w") as f:
                    json.dump(meta, f)
                self.stats["saved"] += 1
                self.stats["last"] = f"{os.path.basename(day)}/{name}.jpg"
            except Exception:
                log.exception("capture save failed")

    @staticmethod
    def free_mb():
        st = os.statvfs(CAPTURE_DIR)
        return st.f_bavail * st.f_frsize // 2 ** 20

    def files(self):
        """[(path, size, mtime)] oldest first."""
        out = []
        for root, _, names in os.walk(CAPTURE_DIR):
            for n in names:
                p = os.path.join(root, n)
                try:
                    stt = os.stat(p)
                except OSError:
                    continue
                out.append((p, stt.st_size, stt.st_mtime))
        return sorted(out, key=lambda x: x[2])

    def trim(self):
        files = self.files()
        cutoff = time.time() - CAPTURE_DAYS * 86400
        total = sum(f[1] for f in files)
        deleted = 0
        for p, size, mtime in files:
            if mtime >= cutoff and total <= CAPTURE_MAX_MB * 2 ** 20 and self.free_mb() >= CAPTURE_MIN_FREE_MB:
                break
            try:
                os.remove(p)
                total -= size
                deleted += 1
            except OSError:
                pass
        for root, dirs, names in os.walk(CAPTURE_DIR, topdown=False):
            if root != CAPTURE_DIR and not dirs and not names:
                try:
                    os.rmdir(root)
                except OSError:
                    pass
        if deleted:
            log.info("captures: deleted %d old files", deleted)
        self.stats.update(deleted=self.stats["deleted"] + deleted, files=len(files) - deleted,
                          mb=round(total / 2 ** 20, 1), free_mb=self.free_mb())

    def janitor(self):
        while True:
            try:
                self.trim()
            except Exception:
                log.exception("capture cleanup failed")
            time.sleep(3600)

    def recent(self, n=150, kind=None):
        out = []
        for day in sorted(os.listdir(CAPTURE_DIR), reverse=True):
            dp = os.path.join(CAPTURE_DIR, day)
            if not os.path.isdir(dp):
                continue
            for name in sorted((x for x in os.listdir(dp) if x.endswith(".json")), reverse=True):
                try:
                    with open(os.path.join(dp, name)) as f:
                        m = json.load(f)
                except Exception:
                    continue
                if kind and m.get("kind") != kind:
                    continue
                m["file"] = f"{day}/{name[:-5]}.jpg"
                out.append(m)
                if len(out) >= n:
                    return out
        return out

    def image(self, rel, width=None):
        """The capture with its plate boxes drawn, optionally scaled to width."""
        if not CAPTURE_RE.match(rel or ""):
            return None
        p = os.path.join(CAPTURE_DIR, rel)
        img = cv2.imread(p)
        if img is None:
            return None
        try:
            with open(p[:-4] + ".json") as f:
                boxes = json.load(f).get("boxes", [])
        except Exception:
            boxes = []
        for b in boxes:
            x1, y1, x2, y2 = b["box"]
            good = PLATE_RE.match(b["text"] or "") and b["conf"] >= MIN_CONF
            color = (0, 200, 0) if good else (0, 165, 255)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
            cv2.putText(img, f"{b['text'] or '?'} {b['conf']:.2f}", (x1, max(30, y1 - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
        if width and img.shape[1] > width:
            img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None


CAPTURES_PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>Gate Opener - captures</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>body{font-family:system-ui,sans-serif;margin:16px;background:#111;color:#ddd}a{color:#8cf}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(320px,1fr));gap:12px}
.c{background:#1c1c1c;border-radius:8px;padding:8px}.c img{width:100%;border-radius:4px}
.ok{color:#6d6}.no{color:#e96}.muted{color:#888}</style></head><body>
<h1>Plate captures</h1><p class="muted" id="sum"></p>
<p><a href="?">all</a> &middot; <a href="?kind=read">reads</a> &middot; <a href="?kind=unread">unread boxes</a>
 &middot; <a href="/">status page</a></p><div class="grid" id="g"></div>
<script>
const q=new URLSearchParams(location.search);
fetch('captures.json?'+q).then(r=>r.json()).then(d=>{
 const s=d.stats;document.getElementById('sum').textContent=`${s.files/2|0} captures, ${s.mb} MB (cap ${d.max_mb} MB, kept ${d.days} days), disk free ${s.free_mb} MB`;
 document.getElementById('g').innerHTML=d.items.map(m=>{
  const t=new Date(m.time*1000).toLocaleString();
  const what=m.kind=='read'?`<b>${m.plate}</b> ${m.conf} \u00b7 <span class="${m.accepted?'ok':'no'}">${m.accepted?'accepted':'not accepted'}${m.opened?', opened':''}</span>`
   :`<span class="no">unread</span> ${m.boxes.map(b=>(b.text||'?')+' '+b.conf).join(', ')}`;
  return `<div class="c"><a href="capture.jpg?f=${encodeURIComponent(m.file)}" target="_blank"><img loading="lazy" src="capture.jpg?w=640&f=${encodeURIComponent(m.file)}"></a><div>${what}</div><div class="muted">${t} \u00b7 ${m.file}</div></div>`}).join('')||'none yet';
});
</script></body></html>"""


class YoloX:
    """YOLOX ONNX (Megvii release export): letterbox to 416, raw BGR 0-255, grid-decoded here."""
    def __init__(self, path, sess_options):
        import onnxruntime as ort
        self.s = ort.InferenceSession(path, sess_options, providers=["CPUExecutionProvider"])
        self.inp = self.s.get_inputs()[0].name
        self.size = self.s.get_inputs()[0].shape[2]
        grids, strides = [], []
        for st in (8, 16, 32):
            n = self.size // st
            yv, xv = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
            grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
            strides.append(np.full((n * n, 1), st))
        self.grid = np.concatenate(grids).astype(np.float32)
        self.stride = np.concatenate(strides).astype(np.float32)

    def predict(self, img, conf):
        """[(class_id, score, x1, y1, x2, y2)] in image pixels."""
        h, w = img.shape[:2]
        r = min(self.size / h, self.size / w)
        pad = np.full((self.size, self.size, 3), 114, np.uint8)
        pad[:int(h * r), :int(w * r)] = cv2.resize(img, (int(w * r), int(h * r)), interpolation=cv2.INTER_AREA)
        out = self.s.run(None, {self.inp: pad.transpose(2, 0, 1)[None].astype(np.float32)})[0][0]
        xy = (out[:, :2] + self.grid) * self.stride
        wh = np.exp(np.minimum(out[:, 2:4], 10)) * self.stride
        scores = out[:, 4:5] * out[:, 5:]
        cls = scores.argmax(1)
        sc = scores[np.arange(len(cls)), cls]
        keep = sc >= conf
        if not keep.any():
            return []
        xy, wh, cls, sc = xy[keep], wh[keep], cls[keep], sc[keep]
        boxes = np.concatenate((xy - wh / 2, wh), 1) / r
        idx = np.array(cv2.dnn.NMSBoxesBatched(boxes.tolist(), sc.tolist(), cls.tolist(), conf, 0.45)).flatten()
        return [(int(cls[i]), float(sc[i]), int(boxes[i][0]), int(boxes[i][1]),
                 int(boxes[i][0] + boxes[i][2]), int(boxes[i][1] + boxes[i][3])) for i in idx]


def version_info():
    """Software/hardware versions, short keys (they go over LoRa, see bridge VERSION_KEYS)."""
    from importlib.metadata import version as pkgver
    v = {"lpr": f"v{VERSION}"}
    for key, pkg in (("fpo", "fast-plate-ocr"), ("oim", "open-image-models"), ("ort", "onnxruntime"),
                     ("cv", "opencv-python-headless")):
        try:
            v[key] = pkgver(pkg)
        except Exception:
            v[key] = "?"
    v.update(det=DETECTOR, ocr=OCR_MODEL, obj=os.path.basename(OBJ_MODEL).rsplit(".", 1)[0], py=platform.python_version(), kern=platform.release())
    try:
        v["os"] = re.search(r'^PRETTY_NAME="?([^"\n]*)', open("/etc/os-release").read(), re.M).group(1)
    except Exception:
        pass
    try:
        v["hw"] = open("/proc/device-tree/model").read().strip("\x00\n ")
    except Exception:
        pass
    return v


class Gate:
    def __init__(self):
        self.store = Store(DB_PATH)
        self.modem = Modem(MODEM, self.on_downlink, on_wifi=self.send_health)
        self.started = time.time()
        self.streak = {}   # plate -> consecutive frames it was read in
        self.last_report = {}
        # Live numbers for the status page. Frame stats are a rolling 10 s window.
        self.live = dict(camera=CAMERA_LABEL, stream=IS_STREAM, camera_open=False, width=0, height=0,
                         camera_fps=None, reopens=0, frames=0, plate_boxes=0, accepted_reads=0, idle_checks=0,
                         cam_reboots=0, cam_reboot_at=0.0, cam_reboot_result="")
        self.motion_pct, self.motion_until, self.motion_active = 0.0, 0.0, False
        self.versions = version_info()
        self.env, self.env_sent_at = None, 0.0     # DHT22 enclosure temperature / humidity
        self.obj_until = {g: 0.0 for g in OBJ_GROUPS}     # group -> sensor on until (hold after a sighting)
        self.obj_seen = {g: False for g in OBJ_GROUPS}    # seen since the last status uplink
        self.obj_last = {g: 0.0 for g in OBJ_GROUPS}      # last sighting time (status page)
        self.last_objects = (0.0, [])                     # (time, [(label, score, x1, y1, x2, y2, moving)])
        self.obj_ms = None
        self.captures = Captures()
        self.cur_frame = None           # (frame, boxes) of the frame being decided, for captures
        self.unread_at = 0.0
        self.health_cam = None          # camera state in the last health report
        self.motion_seen = False        # motion since the last status uplink (HA's Motion sensor)
        self.status_at = 0.0
        self.decode_samples = deque()   # (time, frames decoded so far), every loop pass
        self.active_s = 0.0             # seconds spent detecting (motion), for the health rate
        self.window = deque()        # (time, detect_ms, boxes, decoded_so_far)
        self.last_frame = None       # (time, frame, [(x1, y1, x2, y2, text, conf)])
        self.frame_lock = threading.Lock()
        self.relay_lock = threading.Lock()
        self.last_open = 0.0
        self.health_mark = (time.time(), 0, 0.0)    # (time, frames, active_s) at the last health report
        cpu_pct("health")

    # -- LoRa
    def send_status(self):
        plates = self.store.plates()
        up_min = min(int((time.time() - self.started) / 60), 0xFFFF)
        now = time.time()
        motion = (1 if self.motion_active else 0) | (2 if self.motion_seen or self.motion_active else 0)
        for bit, g in ((4, "person"), (8, "vehicle"), (16, "animal")):   # seen within the hold or since last
            if self.obj_seen[g] or now < self.obj_until[g]:
                motion |= bit
            self.obj_seen[g] = False
        self.motion_seen = False
        self.status_at = time.time()
        self.modem.send(10, struct.pack(">BBHHB", VERSION, min(len(plates), 255), list_crc(plates), up_min, motion))

    def send_versions(self):
        """fPort 15: "k=v;k=v" in chunks, each prefixed [seq, total] like the plate list."""
        self.versions["mdm"] = f"v{self.modem.stats['fw']}" if self.modem.stats["fw"] else "?"
        text = ";".join(f"{k}={v}" for k, v in self.versions.items()).encode()
        room = max(self.modem.maxlen - 2, 9)
        chunks = [text[i:i + room] for i in range(0, len(text), room)] or [b""]
        for i, c in enumerate(chunks):
            self.modem.send(15, bytes([i, len(chunks)]) + c, confirmed=True)
        log.info("version report: %d chunks, %s", len(chunks), text.decode())

    def versions_loop(self):
        time.sleep(90)                   # after the settings report (60 s), before the first health (120 s)
        while True:
            self.send_versions()
            time.sleep(VERSIONS_EVERY_S)

    def send_list(self):
        plates = self.store.plates()
        room = max(self.modem.maxlen - 2, 9)
        chunks, cur = [], ""
        for p in plates:
            nxt = p if not cur else cur + "," + p
            if len(nxt) > room:
                chunks.append(cur)
                cur = p
            else:
                cur = nxt
        chunks.append(cur)
        for i, c in enumerate(chunks):
            self.modem.send(12, bytes([i, len(chunks)]) + c.encode(), confirmed=True)

    def on_downlink(self, fport, data):
        plate = re.sub(r"[^A-Z0-9]", "", data.decode(errors="ignore").upper())
        if fport == 20 and PLATE_RE.match(plate):
            self.store.add(plate)
            log.info("added plate %s", plate)
        elif fport == 21 and plate:
            self.store.remove(plate)
            log.info("removed plate %s", plate)
        elif fport == 23:
            self.reboot(data)
            return
        elif fport == 24:
            self.send_health()
            return
        elif fport == 25:
            self.set_settings(data)
            return
        elif fport == 26:
            self.send_settings()
            self.send_settings2()
            return
        elif fport == 28:
            self.set_settings2(data)
            return
        elif fport == 27:
            self.remote_open(data)
            return
        elif fport == 29:
            self.set_tailscale(data)
            return
        elif fport == 31:
            if data == b"CR":
                log.warning("camera reboot requested over LoRa")
                self.reboot_camera("HA")
            else:
                log.warning("camera reboot downlink without the CR token: %r", data)
            return
        elif fport == 30:
            # The modem already switched its Wi-Fi; its WIFI line triggers our health report.
            log.info("modem Wi-Fi downlink %r", data)
            self.modem.command("WIFI")
            return
        elif fport != 22:
            log.warning("ignored downlink fport %d %r", fport, data)
            return
        self.send_list()
        self.send_status()

    def health(self):
        """Fields of the fPort 13 health uplink (11 bytes: fits the slowest US915 data rate)."""
        now = time.time()
        frames, mark = self.live["frames"], self.health_mark
        active = self.active_s - mark[2]
        det_fps = (frames - mark[1]) / active if active > 1 else 0.0   # detection rate WHILE there was motion
        self.health_mark = (now, frames, self.active_s)
        snap = self.snapshot()
        decoded = (snap["detection"].get("decoded_fps") or 0) if IS_STREAM else 0
        cam_open = self.live["camera_open"] and (snap["detection"].get("last_frame_age_s", 99) < 10)
        try:
            temp = int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000
        except OSError:
            temp = -128
        sysd = system_stats()
        t = throttled_bits() or 0
        lora = self.modem.stats
        lora_errors = lora["tx_err"] + lora["no_txdone"] + lora["no_ack"]
        flags = ((1 if cam_open else 0) | (2 if IS_STREAM else 0) | (4 if t & 0x1 else 0) | (8 if t & 0x4 else 0)
                 | (16 if t & 0x10000 else 0) | (32 if t & 0x40000 else 0) | (64 if tailscale_on() else 0)
                 | (128 if self.modem.wifi_on() else 0))
        return dict(temp=temp, cpu=cpu_pct("health") or 0, det_fps=det_fps, flags=flags,
                    mem=sysd.get("mem_used_pct", 0), decoded=decoded, reopens=self.live["reopens"],
                    up_min=int(sysd.get("sys_uptime_s", 0) / 60), lora_errors=lora_errors)

    def send_health(self):
        try:
            h = self.health()
        except Exception:
            log.exception("health report failed")
            return
        sat = lambda v, hi=255: max(0, min(int(round(v)), hi))
        payload = struct.pack(">BbBBBBBBHB", VERSION, max(-128, min(127, int(round(h["temp"])))), sat(h["cpu"]),
                              sat(h["det_fps"] * 10), h["flags"], sat(h["mem"]), sat(h["decoded"]),
                              sat(h["reopens"]), sat(h["up_min"], 0xFFFF), sat(h["lora_errors"]))
        log.info("health: %.1f C, CPU %.0f%%, %.2f det/s, flags %#x, mem %.0f%%, decoded %.1f fps, reopens %d, "
                 "uptime %d min, LoRa errors %d", h["temp"], h["cpu"], h["det_fps"], h["flags"], h["mem"],
                 h["decoded"], h["reopens"], h["up_min"], h["lora_errors"])
        self.health_cam = bool(h["flags"] & 1)
        self.modem.send(13, payload)

    def camera_ok(self):
        with self.frame_lock:
            last = self.last_frame
        return bool(self.live["camera_open"] and last and time.time() - last[0] < 10)

    def camera_watch(self):
        """Send a health report as soon as the camera drops or comes back, so HA's Camera connected
        follows within seconds instead of waiting for the 15-min report (at most one per 30 s)."""
        sent_at = 0.0
        down_since = time.time()          # counts from start-up too: a camera that never opens is down
        while True:
            time.sleep(2)
            ok = self.camera_ok()
            now = time.time()
            if ok:
                down_since = None
            elif down_since is None:
                down_since = now
            elif (CAM_REBOOT_S > 0 and now - down_since >= CAM_REBOOT_S
                    and now - self.live["cam_reboot_at"] >= CAM_REBOOT_GAP_S):
                log.warning("camera down %d s: rebooting it", now - down_since)
                self.reboot_camera("watchdog", now - down_since)
            if self.health_cam is not None and ok != self.health_cam and time.time() - sent_at >= 30:
                log.info("camera %s: health report now", "back" if ok else "lost")
                sent_at = time.time()
                self.send_health()

    def reboot_camera(self, why, down_s=0):
        """Reolink HTTP API: Login (user/password from GATE_CAMERA), then Reboot. Runs in its own thread."""
        u = urllib.parse.urlparse(CAMERA)
        if not IS_STREAM or not u.hostname or not u.username:
            log.error("camera reboot (%s): GATE_CAMERA has no host/credentials", why)
            return
        if time.time() - self.live["cam_reboot_at"] < 120:
            log.warning("camera reboot (%s) ignored: one was sent under 2 min ago", why)
            return
        self.live["cam_reboot_at"] = time.time()
        self.live["cam_reboots"] += 1

        def call(cmd, param, token=None):
            url = f"http://{u.hostname}/api.cgi?cmd={cmd}" + (f"&token={token}" if token else "")
            body = json.dumps([{"cmd": cmd, "action": 0, "param": param}]).encode()
            req = urllib.request.Request(url, body, {"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=15) as r:
                return json.load(r)[0]

        def go():
            try:
                r = call("Login", {"User": {"Version": "0", "userName": urllib.parse.unquote(u.username),
                                            "password": urllib.parse.unquote(u.password or "")}})
                token = r["value"]["Token"]["name"]
                code = call("Reboot", {}, token).get("code")
                result = "ok" if code == 0 else f"code {code}"
            except Exception as e:
                result = f"failed: {e}"
            self.live["cam_reboot_result"] = result
            (log.warning if result == "ok" else log.error)("camera reboot (%s): %s", why, result)
            self.modem.send(19, struct.pack(">BBH", 0 if why == "watchdog" else 1, int(result == "ok"),
                                            max(0, min(int(down_s), 0xFFFF))))   # -> HA activity
        threading.Thread(target=go, daemon=True).start()

    # -- settings
    def send_settings(self):
        g = globals()
        payload = bytes([max(0, min(255, int(round(g[name] * scale)))) for name, scale, _, _ in SETTINGS])
        log.info("settings: %s", ", ".join(f"{n}={globals()[n]}" for n, *_ in SETTINGS))
        self.modem.send(14, payload)

    def send_settings2(self):
        g = globals()
        self.modem.send(16, bytes([max(0, min(255, int(round(g[n] * sc)))) for n, sc, _, _ in SETTINGS2]))

    def set_settings2(self, data):
        if len(data) != len(SETTINGS2):
            log.warning("settings page 2 downlink has %d bytes, expected %d", len(data), len(SETTINGS2))
            return
        apply_settings({n: round(raw / sc, 3) for (n, sc, _, _), raw in zip(SETTINGS2, data)})
        save_settings()
        log.info("settings page 2 changed over LoRa: %s", ", ".join(f"{n}={globals()[n]}" for n, *_ in SETTINGS2))
        self.send_settings2()

    def set_settings(self, data):
        if len(data) != len(SETTINGS):
            log.warning("settings downlink has %d bytes, expected %d", len(data), len(SETTINGS))
            return
        new = {}
        for (name, scale, lo, hi), raw in zip(SETTINGS, data):
            v = raw / scale
            v = int(v) if isinstance(globals()[name], int) else round(v, 3)
            new[name] = min(hi, max(lo, v))
        restart = new["INFER_THREADS"] != INFER_THREADS
        apply_settings(new)
        save_settings()
        log.info("settings changed over LoRa")
        self.send_settings()
        if restart:
            log.warning("inference threads changed: restarting the service in 20 s")

            def go():
                time.sleep(20)               # let the settings report go out first
                os._exit(3)                  # systemd Restart=always brings it back
            threading.Thread(target=go, daemon=True).start()

    def read_dht(self):
        """(temp C, humidity %) from the kernel's dht11 IIO driver (also handles DHT22/AM2302), or None."""
        import glob
        for dev in glob.glob("/sys/bus/iio/devices/iio:device*"):
            try:
                if not open(f"{dev}/name").read().strip().startswith("dht11"):   # "dht11@4" on a Pi 4
                    continue
            except OSError:
                continue
            for _ in range(3):             # single reads fail now and then (EIO / timeout): the protocol is timing-bound
                try:
                    t = int(open(f"{dev}/in_temp_input").read()) / 1000
                    h = int(open(f"{dev}/in_humidityrelative_input").read()) / 1000
                    if -40 <= t <= 85 and 0 <= h <= 100:
                        return t, h
                except (OSError, ValueError):
                    pass
                time.sleep(2.5)
        return None

    def env_loop(self):
        sent_f, recent = None, []
        while True:
            r = self.read_dht()
            if r:
                recent = (recent + [r])[-5:]
                t = sorted(x[0] for x in recent)[len(recent) // 2]      # median: ignore one-off bad reads
                h = sorted(x[1] for x in recent)[len(recent) // 2]
                self.env = dict(temp_c=round(t, 1), humidity=round(h), ts=time.time())
                f = t * 9 / 5 + 32
                if (sent_f is None or abs(f - sent_f) >= ENV_STEP_F) and \
                        time.time() - self.env_sent_at >= ENV_SEND_MIN_S:
                    log.info("environment %.1f F (%.1f C), %d %%: sending (last sent %s F)", f, t, h,
                             "none" if sent_f is None else f"{sent_f:.1f}")
                    sent_f = f
                    self.send_env()
            time.sleep(ENV_EVERY_S)

    def send_env(self):
        e = self.env
        if not e:
            return
        fresh = time.time() - e["ts"] < 300
        self.env_sent_at = time.time()
        self.modem.send(18, struct.pack(">hBB", round(e["temp_c"] * 10), max(0, min(100, e["humidity"])), int(fresh)))

    def gps_loop(self):
        """fPort 17: send the modem's GPS position on the first fix, after a move, and daily."""
        import math
        sent, sent_at = None, 0.0
        while True:
            time.sleep(30)
            try:
                if int(self.modem.stats.get("fw") or 0) >= 6:
                    continue    # modem v6+ sends the settled position itself (fPort 2): no duplicate packet
            except ValueError:
                pass
            g = self.modem.stats.get("gps_fix")
            if not g or time.time() - g["ts"] > 600:
                continue
            moved = None
            if sent:
                dy = (g["lat"] - sent[0]) * 111320
                dx = (g["lon"] - sent[1]) * 111320 * math.cos(math.radians(g["lat"]))
                moved = math.hypot(dx, dy)
            if sent and moved < GPS_MOVE_M and time.time() - sent_at < GPS_EVERY_S:
                continue
            payload = struct.pack(">iihB", round(g["lat"] * 1e6), round(g["lon"] * 1e6),
                                  max(-32768, min(32767, round(g["alt"]))), max(0, min(255, g["sats"])))
            self.modem.send(17, payload)
            log.info("GPS position sent: %.6f, %.6f, %d m, %d sats%s", g["lat"], g["lon"], g["alt"], g["sats"],
                     f" (moved {moved:.0f} m)" if moved is not None else "")
            sent, sent_at = (g["lat"], g["lon"]), time.time()

    def health_loop(self):
        time.sleep(60)
        self.send_settings()             # HA learns the live settings after every restart
        self.send_settings2()
        time.sleep(60)                   # first health once the camera and detector have settled
        while True:
            self.send_health()
            time.sleep(HEALTH_EVERY_S)

    def reboot(self, data):
        up = float(open("/proc/uptime").read().split()[0])
        if data != b"RB":
            log.warning("reboot downlink without the RB token: %r", data)
            return
        if up < REBOOT_MIN_UPTIME_S:
            log.warning("reboot downlink ignored: only up %d s (a re-delivered command must not loop)", up)
            return
        log.warning("REBOOT requested over LoRa; rebooting in 5 s")

        def go():
            time.sleep(5)
            subprocess.run(["sudo", "-n", "/usr/bin/systemctl", "reboot"])
        threading.Thread(target=go, daemon=True).start()

    def set_tailscale(self, data):
        """Downlink 29: b"TS" + 1/0. enable/disable --now, so the choice also holds after a reboot."""
        if len(data) != 3 or data[:2] != b"TS" or data[2] not in (0, 1):
            log.warning("tailscale downlink malformed: %r", data)
            return
        on = data[2] == 1

        def go():
            if on != tailscale_on():
                verb = "enable" if on else "disable"
                r = subprocess.run(["sudo", "-n", "/usr/bin/systemctl", verb, "--now", TAILSCALE_UNIT],
                                   capture_output=True, text=True, timeout=60)
                if r.returncode:
                    log.error("tailscale %s FAILED: %s", verb, (r.stderr or r.stdout).strip())
                else:
                    log.warning("tailscale %sd over LoRa", verb)
                time.sleep(3)
            self.send_health()                  # HA's switch follows the reported state
        threading.Thread(target=go, daemon=True).start()

    # -- plates
    def on_frame(self, reads):
        """reads = {plate: conf} for every plate read at >= MIN_CONF in one frame. Each plate keeps
        its own streak, so two cars in view don't break each other's consensus."""
        self.streak = {p: self.streak.get(p, 0) + 1 for p in reads}
        for plate, conf in reads.items():
            if self.streak[plate] >= CONSENSUS:
                self.on_plate(plate, conf)

    def on_plate(self, plate, conf):
        if time.time() - self.last_report.get(plate, 0) < REPEAT_S:
            return
        self.last_report[plate] = time.time()
        accepted = self.store.accepted(plate)
        opened = accepted and self.open_gate(plate)
        self.store.log_seen(plate, accepted, opened, conf)
        if self.cur_frame is not None:
            self.captures.add("read", self.cur_frame[0], self.cur_frame[1], plate=plate, conf=round(conf, 3),
                              accepted=bool(accepted), opened=bool(opened))
        log.info("plate %s conf %.2f accepted=%s opened=%s", plate, conf, accepted, opened)
        flags = (1 if accepted else 0) | (2 if opened else 0)
        self.modem.send(11, bytes([flags, int(conf * 100)]) + plate.encode(), confirmed=True)

    def open_gate(self, plate):
        """Pulse the opener relay. True if the pulse was given."""
        with self.relay_lock:
            if time.time() - self.last_open < RELAY_COOLDOWN_S:
                log.info("OPEN GATE for %s skipped: opened %.1f s ago", plate, time.time() - self.last_open)
                return True                       # the gate is already opening
            if RELAY_GPIO < 0:
                log.info("OPEN GATE for %s (no relay configured)", plate)
                self.last_open = time.time()
                return True
            on, off = (0, 1) if RELAY_ACTIVE_LOW else (1, 0)
            # gpioset holds `on` for the pulse, toggles to `off`, then exits (period 0) leaving the line off.
            cmd = ["gpioset", "-c", RELAY_CHIP, "-t", f"{int(RELAY_PULSE_S * 1000)}ms,0", f"{RELAY_GPIO}={on}"]
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=RELAY_PULSE_S + 5)
            except Exception as e:
                log.error("OPEN GATE for %s FAILED: %s", plate, e)
                return False
            if r.returncode != 0:
                log.error("OPEN GATE for %s FAILED: gpioset %s", plate, (r.stderr or r.stdout).strip())
                return False
            self.last_open = time.time()
            self.live["relay_pulses"] = self.live.get("relay_pulses", 0) + 1
            self.live["last_open"] = dict(ts=self.last_open, by=plate)
            log.info("OPEN GATE for %s: GPIO%d pulsed %.2f s (off level %d)", plate, RELAY_GPIO, RELAY_PULSE_S, off)
            return True

    def remote_open(self, data):
        """Downlink 27: b"OP" + u16 expected uptime minute (from the bridge's view of our status uplinks)."""
        if len(data) != 4 or data[:2] != b"OP":
            log.warning("remote open downlink malformed: %r", data)
            return
        want = struct.unpack(">H", data[2:4])[0]
        now = int((time.time() - self.started) / 60)
        fresh = 0 <= now - want <= REMOTE_MAX_AGE_MIN
        if not fresh:
            log.warning("remote open REFUSED: stale command (for uptime minute %d, now %d)", want, now)
        opened = fresh and self.open_gate("REMOTE")
        self.store.log_seen("REMOTE", fresh, opened, 1.0)
        flags = (1 if fresh else 0) | (2 if opened else 0)
        self.modem.send(11, bytes([flags, 100]) + b"REMOTE", confirmed=True)

    def camera_loop(self):
        from open_image_models import LicensePlateDetector
        from fast_plate_ocr import LicensePlateRecognizer
        import onnxruntime as ort

        def opts():
            # Leave a core free: with all 4 busy the RTSP decoder starves (15 -> 3 fps) and frames go stale.
            o = ort.SessionOptions()
            o.intra_op_num_threads = INFER_THREADS
            o.inter_op_num_threads = 1
            return o
        det = LicensePlateDetector(detection_model=DETECTOR, conf_thresh=0.4, sess_options=opts(),
                                   providers=["CPUExecutionProvider"])
        ocr = LicensePlateRecognizer(OCR_MODEL, sess_options=opts(), providers=["CPUExecutionProvider"])
        try:
            objdet = YoloX(OBJ_MODEL, opts())
            log.info("object detector %s (%d px)", OBJ_MODEL, objdet.size)
        except Exception as e:
            objdet = None
            log.error("no person/vehicle/animal detection: cannot load %s (%s)", OBJ_MODEL, e)
        while True:
            cap = self.open_camera()
            if cap is None:
                log.error("camera %s not available; retry in 10 s", CAMERA_LABEL)
                time.sleep(10)
                continue
            if IS_STREAM and not int(cap.get(3)):
                # A session that opens with no picture size never delivers frames (it ran 38 s into a
                # stream timeout on 2026-12-07); drop it and try again at once.
                log.warning("camera opened with no video (0x0); reopening")
                cap.release()
                self.live["reopens"] += 1
                time.sleep(2)
                continue
            log.info("camera open: %s %dx%d", CAMERA_LABEL, int(cap.get(3)), int(cap.get(4)))
            grabber = LatestFrame(cap) if IS_STREAM else None
            self.grabber = grabber
            self.live.update(camera_open=True, width=int(cap.get(3)), height=int(cap.get(4)),
                             camera_fps=round(cap.get(cv2.CAP_PROP_FPS) or 0, 1), opened_at=time.time())
            fails, n, busy, t_stat = 0, 0, 0.0, time.time()
            prev_small, move_acc, obj_at = None, None, 0.0
            last_ok = time.time()
            while fails < 20:
                if grabber:
                    if not grabber.running or time.time() - last_ok > STALL_S:
                        break                        # stream died or stalled: reopen now, not after 100 s
                    frame = grabber.get(timeout=2)   # newest decoded frame, never a backlog
                    ok = frame is not None
                else:
                    cap.grab()                       # drop the buffered frame so we work on a fresh one
                    ok, frame = cap.read()
                if not ok:
                    fails += 1
                    time.sleep(0.5)
                    continue
                fails = 0
                now = last_ok = time.time()
                if grabber:
                    with self.frame_lock:
                        self.decode_samples.append((now, grabber.count_total))
                        while now - self.decode_samples[0][0] > 10:
                            self.decode_samples.popleft()
                small = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA),
                                                      cv2.COLOR_BGR2GRAY), (5, 5), 0)
                if prev_small is not None:
                    moving = cv2.threshold(cv2.absdiff(small, prev_small), 25, 255, cv2.THRESH_BINARY)[1]
                    self.motion_pct = 100.0 * cv2.countNonZero(moving) / moving.size
                    move_acc = moving if move_acc is None else cv2.bitwise_or(move_acc, moving)
                    if self.motion_pct >= MOTION_PCT:
                        self.motion_until = now + MOTION_HOLD_S
                prev_small = small
                was_active = self.motion_active
                self.motion_active = MOTION_PCT <= 0 or now < self.motion_until
                if self.motion_active:
                    self.motion_seen = True
                    if not was_active and now - self.status_at > 5:
                        self.send_status()           # motion started: tell HA now, not at the next check-in
                if not self.motion_active:
                    self.note_idle(frame)
                    self.on_frame({})                # nothing moving: no plate streak survives
                    time.sleep(IDLE_CHECK_S)
                    continue
                if objdet and OBJ_INTERVAL_S > 0 and now - obj_at >= OBJ_INTERVAL_S:
                    obj_at = now
                    self.check_objects(objdet, frame, move_acc)
                    move_acc = None                  # movement is judged since the previous object check
                t0 = time.time()
                reads, boxes = {}, []
                for d in det.predict(frame):
                    b = d.bounding_box
                    crop = frame[max(0, b.y1):b.y2, max(0, b.x1):b.x2]
                    if crop.size == 0:
                        continue
                    p = ocr.run(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB), return_confidence=True)[0]
                    text = p.plate.replace("_", "")
                    conf = float(p.char_probs[:len(text)].mean()) if text else 0.0
                    boxes.append((b.x1, b.y1, b.x2, b.y2, text, conf))
                    if PLATE_RE.match(text) and conf >= MIN_CONF:
                        reads[text] = max(conf, reads.get(text, 0))
                self.cur_frame = (frame, boxes)
                self.on_frame(reads)
                if boxes and not reads and time.time() - self.unread_at >= CAPTURE_UNREAD_S:
                    self.unread_at = time.time()     # plate boxes but no confident read: maybe a missed plate
                    self.captures.add("unread", frame, boxes)
                n += 1
                busy += time.time() - t0
                self.note_frame(frame, boxes, len(reads), time.time() - t0)
                if time.time() - t_stat >= STATS_EVERY_S:
                    el = time.time() - t_stat
                    log.info("motion: detecting %.2f fps (%.0f ms/frame)%s", n / el, busy / n * 1000,
                             f", stream decoded {grabber.take_count() / el:.1f} fps" if grabber else "")
                    n, busy, t_stat = 0, 0.0, time.time()
                pause = max(FRAME_INTERVAL_S, (1 / MAX_FPS - (time.time() - t0)) if MAX_FPS else 0)
                if pause > 0:
                    time.sleep(pause)
                self.active_s += time.time() - t0
            log.error("camera stopped delivering frames; reopening")
            self.live["camera_open"] = False
            self.live["reopens"] += 1
            if grabber and not grabber.stop():
                log.error("stream reader still stuck in grab(); leaving that capture unreleased")
            else:
                cap.release()                # releasing under a running grab() segfaults the process

    def check_objects(self, objdet, frame, move_acc):
        t = time.time()
        h, w = frame.shape[:2]
        mask = cv2.dilate(move_acc, np.ones((5, 5), np.uint8)) if move_acc is not None else None
        found, new = [], False
        for cid, score, x1, y1, x2, y2 in objdet.predict(frame, OBJ_CONF):
            group = next((g for g, ids in OBJ_GROUPS.items() if cid in ids), None)
            if not group:
                continue
            moving = True
            if OBJ_MOVE_PCT > 0:
                if mask is None:
                    moving = False
                else:
                    sx1, sy1 = max(0, x1 * 320 // w), max(0, y1 * 180 // h)
                    sx2, sy2 = min(320, max(sx1 + 1, x2 * 320 // w)), min(180, max(sy1 + 1, y2 * 180 // h))
                    roi = mask[sy1:sy2, sx1:sx2]
                    moving = roi.size > 0 and 100.0 * cv2.countNonZero(roi) / roi.size >= OBJ_MOVE_PCT
            found.append((COCO[cid] if cid < len(COCO) else str(cid), score, x1, y1, x2, y2, moving))
            if moving:
                if t >= self.obj_until[group] and not self.obj_seen[group]:
                    new = True
                    log.info("%s detected (%s %.2f)", group, COCO[cid] if cid < len(COCO) else cid, score)
                self.obj_until[group] = t + OBJ_HOLD_S
                self.obj_seen[group] = True
                self.obj_last[group] = t
        self.last_objects = (t, found)
        self.obj_ms = round((time.time() - t) * 1000)
        if new and time.time() - self.status_at > 5:
            self.send_status()                       # someone/something arrived: tell HA now

    def note_idle(self, frame):
        """Idle (no motion) frames still refresh the status page picture, with no boxes."""
        with self.frame_lock:
            self.last_frame = (time.time(), frame, [])
        self.live["idle_checks"] += 1

    def note_frame(self, frame, boxes, accepted, seconds):
        now = time.time()
        decoded = self.grabber.count_total if (IS_STREAM and self.grabber) else 0
        with self.frame_lock:
            self.last_frame = (now, frame, boxes)
            self.window.append((now, seconds * 1000, len(boxes), decoded))
            while self.window and now - self.window[0][0] > 10:
                self.window.popleft()
        self.live["frames"] += 1
        self.live["plate_boxes"] += len(boxes)
        self.live["accepted_reads"] += accepted

    def snapshot(self):
        with self.frame_lock:
            while self.window and time.time() - self.window[0][0] > 10:
                self.window.popleft()
            w = list(self.window)
            last = self.last_frame
        det = dict(motion_active=self.motion_active, motion_pct=round(self.motion_pct, 2), motion_threshold=MOTION_PCT)
        if len(w) >= 2:
            span = w[-1][0] - w[0][0]
            det.update(fps=round((len(w) - 1) / span, 2) if span else None,
                       ms_per_frame=round(sum(x[1] for x in w) / len(w)),
                       boxes_per_s=round(sum(x[2] for x in w[1:]) / span, 2) if span else None,
                       )
        with self.frame_lock:
            ds = list(self.decode_samples)
        if IS_STREAM and len(ds) >= 2 and ds[-1][0] > ds[0][0]:
            det["decoded_fps"] = round((ds[-1][1] - ds[0][1]) / (ds[-1][0] - ds[0][0]), 1)
        if last:
            det["last_frame_age_s"] = round(time.time() - last[0], 1)
            det["last_boxes"] = [dict(text=b[4], conf=round(b[5], 3)) for b in last[2]]
        now = time.time()
        det["objects"] = {g: dict(active=now < self.obj_until[g], last_seen=self.obj_last[g] or None) for g in OBJ_GROUPS}
        ot, objs = self.last_objects
        det["last_objects"] = [dict(label=o[0], score=round(o[1], 2), moving=o[6]) for o in objs] if now - ot < 30 else []
        det["object_ms"] = self.obj_ms
        det["object_check_s"] = OBJ_INTERVAL_S
        det["captures"] = self.captures.stats
        return dict(time=time.time(), version=VERSION, versions=self.versions, uptime_s=round(time.time() - self.started),
                    camera=self.live, detection=det, settings=dict(min_conf=MIN_CONF, consensus=CONSENSUS,
                    repeat_s=REPEAT_S, frame_pause_s=FRAME_INTERVAL_S, detector=DETECTOR, threads=INFER_THREADS,
                    motion_pct=MOTION_PCT, motion_hold_s=MOTION_HOLD_S, idle_check_s=IDLE_CHECK_S, max_fps=MAX_FPS,
                    relay_gpio=RELAY_GPIO, relay_pulse_s=RELAY_PULSE_S, relay_active_low=RELAY_ACTIVE_LOW),
                    lora=dict(self.modem.stats, joined=self.modem.joined, queue=self.modem.out.qsize(),
                              maxlen=self.modem.maxlen),
                    plates=self.store.plates(), recent=self.store.recent(10), system=system_stats(), env=self.env)

    def frame_jpeg(self, width=1280):
        with self.frame_lock:
            last = self.last_frame
        if not last:
            return None
        _, frame, boxes = last
        img = frame.copy()
        ot, objs = self.last_objects
        if time.time() - ot < 3:
            for label, score, x1, y1, x2, y2, moving in objs:
                color = (255, 128, 0) if moving else (128, 128, 128)
                cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
                cv2.putText(img, f"{label} {score:.2f}{'' if moving else ' (still)'}", (x1, max(30, y1 - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
        for x1, y1, x2, y2, text, conf in boxes:
            good = PLATE_RE.match(text) and conf >= MIN_CONF
            color = (0, 200, 0) if good else (0, 165, 255)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 3)
            cv2.putText(img, f"{text} {conf:.2f}", (x1, max(30, y1 - 10)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)
        if img.shape[1] > width:
            img = cv2.resize(img, (width, int(img.shape[0] * width / img.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None

    def serve_web(self):
        gate = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, ctype, body):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass                     # the browser moved on (page closed or refreshed)

            def do_GET(self):
                path = self.path.split("?")[0]
                if path == "/":
                    self.send(200, "text/html; charset=utf-8", STATUS_PAGE.encode())
                elif path == "/stats.json":
                    self.send(200, "application/json", json.dumps(gate.snapshot()).encode())
                elif path == "/captures":
                    self.send(200, "text/html; charset=utf-8", CAPTURES_PAGE.encode())
                elif path == "/captures.json":
                    q = dict(x.split("=", 1) for x in (self.path.split("?", 1)[1:] or [""])[0].split("&") if "=" in x)
                    items = gate.captures.recent(150, q.get("kind") or None)
                    self.send(200, "application/json", json.dumps(dict(
                        items=items, stats=gate.captures.stats, max_mb=CAPTURE_MAX_MB, days=CAPTURE_DAYS)).encode())
                elif path == "/capture.jpg":
                    from urllib.parse import parse_qs, urlsplit
                    q = parse_qs(urlsplit(self.path).query)
                    w = q.get("w", [""])[0]
                    j = gate.captures.image(q.get("f", [""])[0], int(w) if w.isdigit() else None)
                    self.send(200, "image/jpeg", j) if j else self.send(404, "text/plain", b"not found")
                elif path == "/frame.jpg":
                    j = gate.frame_jpeg()
                    self.send(200, "image/jpeg", j) if j else self.send(503, "text/plain", b"no frame yet")
                else:
                    self.send(404, "text/plain", b"not found")

            def do_POST(self):
                # Local control for the gate-modem tool: only from the Pi itself, never the LAN or AP.
                if self.client_address[0] != "127.0.0.1":
                    return self.send(403, "text/plain", b"local only")
                from urllib.parse import parse_qs, urlsplit
                u = urlsplit(self.path)
                if u.path == "/modem/wifi":
                    m = parse_qs(u.query).get("min", ["30"])[0]
                    if not m.isdigit() or int(m) > 120:
                        return self.send(400, "text/plain", b"min must be 0-120")
                    ok = gate.modem.command("WIFI OFF" if m == "0" else f"WIFI ON {m}")
                    return self.send(202 if ok else 503, "text/plain", b"sent\n" if ok else b"busy\n")
                self.send(404, "text/plain", b"not found")

        srv = ThreadingHTTPServer(("0.0.0.0", WEB_PORT), H)
        srv.daemon_threads = True
        log.info("status page on port %d", WEB_PORT)
        srv.serve_forever()

    def open_camera(self):
        if IS_STREAM:
            # One decoder thread: measured on the Pi 4 with a 2560x1440 Reolink stream, OpenCV's default
            # (4 threads, frame threading) decoded only 4.8 of 15 fps; 1 thread keeps up with all 15.
            # Short open/read timeouts (ffmpeg's default is 30 s) so a dead stream returns from grab() fast:
            # the capture may only be released once the reader thread is out of grab() (else SEGV).
            cap = cv2.VideoCapture(CAMERA, cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, DECODE_THREADS,
                                                            cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 10000,
                                                            cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000])
        else:
            # A /dev path is the USB camera; anything else (a video file) is for bench tests.
            cap = cv2.VideoCapture(CAMERA, cv2.CAP_V4L2 if CAMERA.startswith("/dev/") else cv2.CAP_ANY)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            return None
        return cap

    def run(self):
        load_settings()
        log.info("gate-lpr v%d starting, %d accepted plates; %s", VERSION, len(self.store.plates()),
                 ", ".join(f"{n}={globals()[n]}" for n, *_ in SETTINGS))
        self.grabber = None
        threading.Thread(target=self.camera_loop, daemon=True).start()
        if WEB_PORT:
            threading.Thread(target=self.serve_web, daemon=True).start()
        threading.Thread(target=self.health_loop, daemon=True).start()
        threading.Thread(target=self.gps_loop, daemon=True).start()
        threading.Thread(target=self.env_loop, daemon=True).start()
        threading.Thread(target=self.versions_loop, daemon=True).start()
        threading.Thread(target=self.camera_watch, daemon=True).start()
        self.send_status()
        self.send_list()
        while True:
            time.sleep(STATUS_EVERY_S)
            self.send_status()


if __name__ == "__main__":
    logging.basicConfig(level=os.environ.get("GATE_LOG", "INFO"), format="%(asctime)s %(levelname)s %(message)s")
    Gate().run()
