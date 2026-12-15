"""Gate-opener Pi benchmark: same models + thread settings as gate_lpr.py, on recorded clips (run on a gate Pi).

usage: gatebench.py clip720.mp4 clip1440.mp4 [seconds_for_sustained_test]
"""
import importlib.util, json, os, resource, statistics as st, subprocess, sys, threading, time
os.environ.setdefault("GATE_DB", "/tmp/gatebench/gate.db")
os.environ.setdefault("GATE_OBJ_MODEL", "/var/lib/gate-lpr/yolox_tiny.onnx")
import cv2, numpy as np

spec = importlib.util.spec_from_file_location("gate_lpr", "/opt/gate-lpr/gate_lpr.py")
g = importlib.util.module_from_spec(spec); spec.loader.exec_module(g)
import onnxruntime as ort
from open_image_models import LicensePlateDetector
from fast_plate_ocr import LicensePlateRecognizer

clip720, clip1440 = sys.argv[1], sys.argv[2]
SUSTAIN_S = float(sys.argv[3]) if len(sys.argv) > 3 else 120
res = {"host": os.uname().nodename, "model": open("/proc/device-tree/model").read().strip("\0"),
       "threads": g.INFER_THREADS}

def vc(*a):
    return subprocess.run(["vcgencmd", *a], capture_output=True, text=True).stdout.strip().split("=")[-1]

def opts():
    o = ort.SessionOptions(); o.intra_op_num_threads = g.INFER_THREADS; o.inter_op_num_threads = 1
    return o

def stats(ms):
    ms = sorted(ms)
    return {"n": len(ms), "median_ms": round(st.median(ms), 1), "p90_ms": round(ms[int(len(ms) * .9)], 1)}

ONLY_SUSTAIN = len(sys.argv) > 4 and sys.argv[4] == 'sustain'
res["start"] = {"temp": vc("measure_temp"), "throttled": vc("get_throttled")}

# 1. decode speed, flat out, as the RTSP grabber would (1 ffmpeg thread = GATE_DECODE_THREADS)
for name, path in (() if ONLY_SUSTAIN else (("decode_720p", clip720), ("decode_1440p", clip1440))):
    cap = cv2.VideoCapture(path, cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, g.DECODE_THREADS])
    n, t0 = 0, time.perf_counter()
    while cap.read()[0]:
        n += 1
    res[name] = {"frames": n, "fps": round(n / (time.perf_counter() - t0), 1)}
    print(name, res[name], flush=True)

# frames for the model tests (720p clip, every 3rd frame, as the earlier vidtest did)
frames, cap, i = [], cv2.VideoCapture(clip720), 0
while True:
    ok, f = cap.read()
    if not ok:
        break
    if i % 3 == 0:
        frames.append(f)
    i += 1
cap = cv2.VideoCapture(clip1440); big = [cap.read()[1] for _ in range(30)]

t = time.perf_counter()
det = LicensePlateDetector(detection_model=g.DETECTOR, conf_thresh=0.4, sess_options=opts(), providers=["CPUExecutionProvider"])
ocr = LicensePlateRecognizer(g.OCR_MODEL, sess_options=opts(), providers=["CPUExecutionProvider"])
obj = g.YoloX(g.OBJ_MODEL, opts())
res["model_load_s"] = round(time.perf_counter() - t, 1)

def plate_pass(frame):
    found = []
    for d in det.predict(frame):
        b = d.bounding_box
        crop = cv2.cvtColor(frame[max(0, b.y1):b.y2, max(0, b.x1):b.x2], cv2.COLOR_BGR2RGB)
        if crop.size:
            found.append(ocr.run(crop, return_confidence=True)[0].plate.replace("_", ""))
    return found

if ONLY_SUSTAIN:
    frames = frames[:3]; big = big[:3]
for f in frames[:3]:
    plate_pass(f); obj.predict(f, g.OBJ_CONF)

# 2. per-frame latency: plate detect + OCR (720p and 1440p frames), YOLOX
for name, src, fn in (("plate_720p", frames, plate_pass), ("plate_1440p", big, plate_pass),
                      ("yolox_720p", frames[::2], lambda f: obj.predict(f, g.OBJ_CONF)),
                      ("yolox_1440p", big, lambda f: obj.predict(f, g.OBJ_CONF))):
    ms, hits = [], 0
    for f in src:
        s = time.perf_counter(); r = fn(f); ms.append((time.perf_counter() - s) * 1000); hits += bool(r)
    res[name] = {**stats(ms), "frames_with_hits": hits}
    print(name, res[name], flush=True)

# 3. sustained "car at the gate": decoder thread on the 1440p clip (looping, real-time 15 fps like the
# camera) + plate pass on every newest frame + YOLOX once a second, like gate_lpr while motion is active.
stop, latest, decoded = threading.Event(), [None], [0]
def decoder():
    while not stop.is_set():
        c = cv2.VideoCapture(clip1440, cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, g.DECODE_THREADS])
        nxt = time.perf_counter()
        while not stop.is_set():
            ok, f = c.read()
            if not ok:
                break
            latest[0] = f; decoded[0] += 1
            nxt += 1 / 15
            time.sleep(max(0, nxt - time.perf_counter()))
th = threading.Thread(target=decoder, daemon=True); th.start()
while latest[0] is None:
    time.sleep(0.1)
temps, n, obj_at, t0, d0, ms = [], 0, 0, time.perf_counter(), decoded[0], []
cpu0 = os.times()
while time.perf_counter() - t0 < SUSTAIN_S:
    f = latest[0]
    s = time.perf_counter()
    plate_pass(f)
    if s - obj_at >= g.OBJ_INTERVAL_S:
        obj.predict(f, g.OBJ_CONF); obj_at = s
    ms.append((time.perf_counter() - s) * 1000); n += 1
    if n % 10 == 0:
        temps.append(float(vc("measure_temp").rstrip("'C")))
el = time.perf_counter() - t0; cpu1 = os.times()
stop.set()
res["sustained"] = {"seconds": round(el), "detections_per_s": round(n / el, 2),
                    "decoded_fps": round((decoded[0] - d0) / el, 1), "loop": stats(ms),
                    "cpu_pct_of_all_cores": round(100 * ((cpu1.user + cpu1.system) - (cpu0.user + cpu0.system)) / el / os.cpu_count()),
                    "temp_max_c": max(temps), "temp_end_c": temps[-1]}
print("sustained", res["sustained"], flush=True)
res["peak_rss_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024)
res["mem_available_mb_end"] = int(open("/proc/meminfo").read().split("MemAvailable:")[1].split()[0]) // 1024
res["end"] = {"temp": vc("measure_temp"), "throttled": vc("get_throttled"), "arm_clock_mhz": int(vc("measure_clock", "arm")) // 1000000}
print("RESULT " + json.dumps(res), flush=True)
