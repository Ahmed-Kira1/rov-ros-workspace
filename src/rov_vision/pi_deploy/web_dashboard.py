"""Web dashboard for the pipe detector + Arduino Mega ROV bridge (served by the Pi, works fully offline).

Routes
  /                      dashboard (dashboard.html)
  /stream                live MJPEG (RGB + detections | depth)
  /api/status            live stats + live Arduino Mega ROV telemetry (JSON)
  /api/rov/cmd           control 4x BTS7960 motors, LED PWM, emergency floatie solenoid
  /api/sessions          list of saved runs
  /api/session/<run>     detections of one run (JSON)
  /files/<run>/<path>    images / csv / video from a run
"""
import csv
import json
import mimetypes
import socket
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

HERE = Path(__file__).resolve().parent

# Allow importing rov_link and rov_control.pid from Pi deploy dirs or ROS workspace
for _p in (
    HERE,
    Path("/home/pi/rov_comm"),
    HERE.parent / "rov_comm" / "pi",
    HERE.parents[2] / "rov-ros-workspace" / "src" / "rov_control",
    HERE.parents[2] / "rov_control",
):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

try:
    from rov_control.pid import PID
except ImportError:
    from pid import PID


class MegaBridge:
    """Auto-connecting background bridge to Arduino Mega via RovLink + Auto Pipe Following. Never blocks camera/vision."""

    def __init__(self):
        self.lock = threading.Lock()
        self.link = None
        self.last_err = ""
        self.motors = [0, 0, 0, 0]
        self.led_pwm = 0
        # Autonomous pipe-following state using rov_control.pid.PID
        self.mode = "MANUAL"         # "MANUAL" or "AUTO"
        self.auto_state = "IDLE"     # IDLE | SEARCH | FOLLOW | LOST_STOP
        self.auto_speed = 30         # cruise speed % (10..80)
        self.depth_hold = False      # optional heave PID on pressure_raw
        self.roll_hold = False       # optional differential heave PID on MPU-9250 roll_deg
        self.target_pressure = None
        self.target_roll = None
        self.pipe_x_err = None       # -1 (left) .. +1 (right), None if not seen
        self.pipe_status = "WAITING"
        self._follow_start = None
        self._last_pipe_seen = None
        self._last_vision_t = None
        self._prev_x_err = 0.0
        self._prev_p_err = 0.0
        self._prev_r_err = 0.0
        self._last_roll_err = 0.0
        self.yaw_pid = PID(kp=35.0, ki=4.0, kd=8.0, output_limit=50.0, integral_limit=15.0, anti_windup=True)
        self.depth_pid = PID(kp=0.6, ki=0.06, kd=0.25, output_limit=35.0, integral_limit=10.0, anti_windup=True)
        self.roll_pid = PID(kp=1.2, ki=0.1, kd=0.3, output_limit=35.0, integral_limit=10.0, anti_windup=True)
        threading.Thread(target=self._watch_loop, daemon=True).start()

    def _watch_loop(self):
        while True:
            with self.lock:
                lnk = self.link
            if lnk is None:
                try:
                    from rov_link import RovLink, find_mega_port
                    port = find_mega_port()
                    if Path(port).exists():
                        new_link = RovLink(port)
                        with self.lock:
                            self.link = new_link
                            self.last_err = ""
                except Exception as e:
                    with self.lock:
                        self.last_err = str(e)
            else:
                if not Path(lnk.port).exists():
                    try:
                        lnk.close()
                    except Exception:
                        pass
                    with self.lock:
                        self.link = None
                        self.motors = [0, 0, 0, 0]
                        self.mode = "MANUAL"
                        self.auto_state = "IDLE"
                else:
                    # Safety: leak detected on Mega -> force MANUAL + stop
                    if lnk.telemetry.get("leak"):
                        self._force_stop(lnk)
            time.sleep(0.5)

    def _force_stop(self, lnk=None):
        with self.lock:
            lnk = lnk or self.link
            self.mode = "MANUAL"
            self.auto_state = "IDLE"
            self.roll_hold = False
            self.motors = [0, 0, 0, 0]
            self.yaw_pid.reset()
            self.depth_pid.reset()
            self.roll_pid.reset()
            self._last_roll_err = 0.0
            self._last_vision_t = None
        if lnk is not None:
            lnk.set_motors(0, 0, 0, 0)

    def update_vision(self, pipe_x_err, pipe_status):
        """Called every frame by detect_realsense.py with latest pipe horizontal offset (-1..1 or None)."""
        now = time.time()
        with self.lock:
            self.pipe_x_err = pipe_x_err
            self.pipe_status = pipe_status
            if self.link is None:
                return
            if self.mode != "AUTO" and not self.roll_hold:
                return
            lnk = self.link
            if lnk.telemetry.get("leak"):
                self.mode = "MANUAL"
                self.auto_state = "IDLE"
                self.roll_hold = False
                self.motors = [0, 0, 0, 0]
                self.yaw_pid.reset()
                self.depth_pid.reset()
                self.roll_pid.reset()
                lnk.set_motors(0, 0, 0, 0)
                return

            dt = 0.0 if self._last_vision_t is None else min(0.2, max(0.0, now - self._last_vision_t))
            self._last_vision_t = now

            # Roll Stabilization PID via MPU-9250/6500 roll_deg (differential M2/M3 heave)
            roll_out = 0
            if self.roll_hold and lnk.telemetry.get("imu_ok"):
                r_deg = lnk.telemetry.get("roll_deg")
                if r_deg is not None:
                    if self.target_roll is None:
                        self.target_roll = float(r_deg)
                        self._prev_r_err = 0.0
                    # Wrap angle difference into [-180, +180]
                    r_err = (float(r_deg) - self.target_roll + 180.0) % 360.0 - 180.0
                    r_rate = (r_err - self._prev_r_err) / dt if dt > 1e-4 else 0.0
                    self._prev_r_err = r_err
                    self._last_roll_err = r_err
                    roll_out = int(round(self.roll_pid.update(r_err, r_rate, dt)))
            else:
                self._last_roll_err = 0.0

            # If only Roll Stabilization is active (not AUTO), stabilize M2/M3 while preserving M0/M1
            if self.mode != "AUTO":
                fl = max(-100, min(100, roll_out))
                fr = max(-100, min(100, -roll_out))
                self.motors = [self.motors[0], self.motors[1], fl, fr]
                m = self.motors
                lnk.set_motors(m[0], m[1], m[2], m[3])
                return

            cruise = max(10, min(80, int(self.auto_speed)))
            search_spd = max(10, cruise // 2)

            # Depth hold via rov_control.pid.PID (enabled via dashboard checkbox for water tests)
            heave = 0
            if self.depth_hold:
                p_raw = lnk.telemetry.get("pressure_raw")
                if p_raw is not None:
                    if self.target_pressure is None:
                        self.target_pressure = p_raw
                        self._prev_p_err = 0.0
                    p_err = float(p_raw - self.target_pressure)
                    p_rate = (p_err - self._prev_p_err) / dt if dt > 1e-4 else 0.0
                    self._prev_p_err = p_err
                    heave = int(round(self.depth_pid.update(p_err, p_rate, dt)))

            fl_hv = max(-100, min(100, heave + roll_out))
            fr_hv = max(-100, min(100, heave - roll_out))

            if pipe_x_err is not None:
                self._last_pipe_seen = now
                if self.auto_state != "FOLLOW":
                    self.auto_state = "FOLLOW"
                    self._follow_start = now
                    self.yaw_pid.reset()
                    self._prev_x_err = float(pipe_x_err)
                x_err = float(pipe_x_err)
                x_rate = (x_err - self._prev_x_err) / dt if dt > 1e-4 else 0.0
                self._prev_x_err = x_err
                yaw = self.yaw_pid.update(x_err, x_rate, dt) * (cruise / 40.0)
                ls = max(-100, min(100, int(round(cruise + yaw))))
                rs = max(-100, min(100, int(round(cruise - yaw))))
                self.motors = [ls, rs, fl_hv, fr_hv]
            elif self.auto_state == "FOLLOW":
                lost_for = now - (self._last_pipe_seen or now)
                followed_for = now - (self._follow_start or now)
                if lost_for > 3.0 and followed_for >= 2.0:
                    self.auto_state = "LOST_STOP"
                    self.mode = "MANUAL"
                    self.motors = [0, 0, 0, 0]
                    self.yaw_pid.reset()
                    self.depth_pid.reset()
                else:
                    self.motors = [search_spd, search_spd, fl_hv, fr_hv]
            else:
                self.auto_state = "SEARCH"
                self.motors = [search_spd, search_spd, fl_hv, fr_hv]

            m = self.motors
            lnk.set_motors(m[0], m[1], m[2], m[3])

    def get_status(self):
        with self.lock:
            lnk = self.link
            motors = list(self.motors)
            led = self.led_pwm
            err = self.last_err
            mode = self.mode
            auto_state = self.auto_state
            auto_speed = self.auto_speed
            depth_hold = self.depth_hold
            roll_hold = self.roll_hold
            pipe_x_err = self.pipe_x_err
            roll_err = self._last_roll_err
        if lnk is None:
            return {
                "connected": False, "port": None, "motors": motors, "led_pwm": led,
                "mode": mode, "auto_state": auto_state, "auto_speed": auto_speed,
                "depth_hold": depth_hold, "roll_hold": roll_hold, "pipe_x_err": pipe_x_err,
                "pid": {"yaw_out": 0.0, "depth_out": 0.0, "roll_out": 0.0, "roll_err": 0.0},
                "tel": {}, "err": err,
            }
        return {
            "connected": bool(lnk.connected),
            "port": lnk.port,
            "motors": motors,
            "led_pwm": led,
            "mode": mode,
            "auto_state": auto_state,
            "auto_speed": auto_speed,
            "depth_hold": depth_hold,
            "roll_hold": roll_hold,
            "pipe_x_err": pipe_x_err,
            "pid": {
                "yaw_out": round(self.yaw_pid.output, 2),
                "depth_out": round(self.depth_pid.output, 2),
                "roll_out": round(self.roll_pid.output, 2),
                "roll_err": round(roll_err, 1),
            },
            "tel": dict(lnk.telemetry),
            "err": "",
        }

    def apply_cmd(self, qs):
        with self.lock:
            lnk = self.link
        if lnk is None:
            return {"ok": False, "err": "Arduino Mega not connected"}
        if "speed" in qs:
            with self.lock:
                self.auto_speed = max(10, min(80, int(qs["speed"][0])))
        if "depth_hold" in qs:
            with self.lock:
                self.depth_hold = (qs["depth_hold"][0] == "1")
                self.depth_pid.reset()
                if self.depth_hold:
                    self.target_pressure = lnk.telemetry.get("pressure_raw")
        if "roll_hold" in qs:
            with self.lock:
                self.roll_hold = (qs["roll_hold"][0] == "1")
                self.roll_pid.reset()
                self._last_roll_err = 0.0
                if self.roll_hold:
                    r = lnk.telemetry.get("roll_deg")
                    self.target_roll = float(r) if r is not None else None
                elif self.mode != "AUTO":
                    self.motors = [self.motors[0], self.motors[1], 0, 0]
                    lnk.set_motors(*self.motors)
        if qs.get("auto", [""])[0] == "1":
            with self.lock:
                self.mode = "AUTO"
                self.auto_state = "SEARCH"
                self._follow_start = None
                self._last_pipe_seen = None
                self.target_pressure = lnk.telemetry.get("pressure_raw")
        elif qs.get("auto", [""])[0] == "0":
            self._force_stop(lnk)
        if qs.get("stop", ["0"])[0] == "1":
            self._force_stop(lnk)
        elif any(k in qs for k in ("m0", "m1", "m2", "m3")):
            m = [int(qs.get(f"m{i}", [0])[0]) for i in range(4)]
            with self.lock:
                self.mode = "MANUAL"
                self.auto_state = "IDLE"
                self.motors = [max(-100, min(100, v)) for v in m]
            lnk.set_motors(m[0], m[1], m[2], m[3])
        if "led" in qs:
            led = max(0, min(255, int(qs["led"][0])))
            lnk.set_led(led)
            with self.lock:
                self.led_pwm = led
        if qs.get("emg", ["0"])[0] == "1":
            lnk.trigger_emergency()
        if qs.get("rst_emg", ["0"])[0] == "1":
            lnk.reset_emergency()
        return {"ok": True, "rov": self.get_status()}


class LiveState:
    def __init__(self, results_dir):
        self.lock = threading.Lock()
        self.jpg = None
        self.raw = None        # last clean (un-annotated) RGB frame, for training-data capture
        self.frame_id = 0
        self.captures = len(list((HERE / "captures").glob("*.jpg")))
        self.negatives = len(list((HERE / "captures" / "negatives").glob("*.jpg")))
        self.results = Path(results_dir)
        self.started = time.time()
        self.status = {"fps": 0, "dets": [], "radar": [], "run": "", "total": 0,
                       "leak": 0, "crack": 0, "nearest": None, "timeline": [], "last_hit": None}
        self._bucket_t = int(time.time() // 10) * 10
        self._bucket = [0, 0]

    def add_tick(self, leaks, cracks):
        """10-second buckets for the timeline chart (last 30 min)."""
        b = int(time.time() // 10) * 10
        if b != self._bucket_t:
            self.status["timeline"].append([self._bucket_t, *self._bucket])
            self.status["timeline"] = self.status["timeline"][-180:]
            self._bucket_t, self._bucket = b, [0, 0]
        self._bucket[0] += leaks
        self._bucket[1] += cracks


def _ips():
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout
        return [i for i in out.split() if ":" not in i]
    except Exception:
        return []


def _sessions(root):
    out = []
    for d in sorted(root.glob("*"), reverse=True):
        f = d / "detections.csv"
        if not f.exists():
            continue
        n = leak = crack = 0
        with open(f, newline="") as fh:
            for row in csv.DictReader(fh):
                n += 1
                leak += row["class"] == "Leak"
                crack += row["class"] == "Crack"
        hits = len(list((d / "hits").glob("*.jpg"))) if (d / "hits").exists() else 0
        out.append({"run": d.name, "total": n, "leak": leak, "crack": crack, "images": hits,
                    "video": (d / "video.mp4").exists()})
    return out


def _session(root, run):
    f = root / run / "detections.csv"
    if not f.exists():
        return []
    with open(f, newline="") as fh:
        return list(csv.DictReader(fh))[-2000:]


_MEGA = None


def get_mega():
    global _MEGA
    if _MEGA is None:
        _MEGA = MegaBridge()
    return _MEGA


def start_web(state, port):
    page_path = HERE / "dashboard.html"
    mega = get_mega()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, body, ctype, code=200, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            parsed = urlparse(self.path)
            p = unquote(parsed.path)
            qs = parse_qs(parsed.query)
            try:
                if p == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    last = None
                    while True:
                        with state.lock:
                            jpg = state.jpg
                        if jpg is not None and jpg is not last:
                            last = jpg
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        time.sleep(0.05)
                elif p == "/snapshot.jpg" or p == "/frame.jpg":
                    with state.lock:
                        jpg = state.jpg or b""
                    self._send(jpg, "image/jpeg")
                elif p == "/api/calibrate":
                    from pipe_finder import calibrate
                    with state.lock:
                        raw = None if state.raw is None else state.raw.copy()
                    if raw is None:
                        return self._send(b'{"ok":false}', "application/json")
                    cfg = calibrate(raw)
                    self._send(json.dumps({"ok": True, "cfg": cfg}).encode(), "application/json")
                elif p == "/api/capture":
                    import cv2
                    neg = "neg=1" in self.path
                    with state.lock:
                        raw = None if state.raw is None else state.raw.copy()
                    if raw is None:
                        return self._send(b'{"ok":false}', "application/json")
                    cap_dir = HERE / "captures" / ("negatives" if neg else "")
                    cap_dir.mkdir(parents=True, exist_ok=True)
                    name = time.strftime("%Y%m%d_%H%M%S") + f"_{int(time.time()*1000)%1000:03d}.jpg"
                    cv2.imwrite(str(cap_dir / name), raw, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    state.captures = len(list((HERE / "captures").glob("*.jpg")))
                    state.negatives = len(list((HERE / "captures" / "negatives").glob("*.jpg")))
                    self._send(json.dumps({"ok": True, "name": name, "count": state.captures,
                                           "negatives": state.negatives}).encode(), "application/json")
                elif p == "/api/rov/cmd":
                    res = mega.apply_cmd(qs)
                    self._send(json.dumps(res).encode(), "application/json")
                elif p == "/api/status":
                    with state.lock:
                        s = dict(state.status)
                    s["uptime"] = int(time.time() - state.started)
                    s["captures"] = state.captures
                    s["negatives"] = state.negatives
                    s["ips"] = _ips()
                    s["host"] = socket.gethostname()
                    rov_st = mega.get_status()
                    s["rov"] = rov_st
                    if rov_st.get("pipe_x_err") is not None:
                        s["pipe_offset"] = {"x_err": rov_st["pipe_x_err"], "y_err": 0.0}
                    self._send(json.dumps(s).encode(), "application/json")
                elif p == "/api/sessions":
                    self._send(json.dumps(_sessions(state.results)).encode(), "application/json")
                elif p.startswith("/api/session/"):
                    run = Path(p.split("/", 3)[3]).name
                    self._send(json.dumps(_session(state.results, run)).encode(), "application/json")
                elif p.startswith("/files/"):
                    rel = Path(p[len("/files/"):])
                    f = (state.results / rel).resolve()
                    if state.results.resolve() not in f.parents or not f.is_file():
                        return self._send(b"not found", "text/plain", 404)
                    ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
                    extra = {"Content-Disposition": f'attachment; filename="{f.name}"'} \
                        if f.suffix in (".csv", ".mp4") else None
                    self._send(f.read_bytes(), ctype, extra=extra)
                else:
                    self._send(page_path.read_bytes(), "text/html; charset=utf-8")
            except (BrokenPipeError, ConnectionResetError):
                pass

    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv
