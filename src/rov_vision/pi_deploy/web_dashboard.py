"""Web dashboard for the pipe detector (served by the Pi itself, works fully offline).

Routes
  /                      dashboard (dashboard.html)
  /stream                live MJPEG (RGB + detections | depth)
  /api/status            live stats (JSON)
  /api/sessions          list of saved runs
  /api/session/<run>     detections of one run (JSON)
  /files/<run>/<path>    images / csv / video from a run
"""
import csv
import json
import mimetypes
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote

HERE = Path(__file__).resolve().parent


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


def start_web(state, port):
    page_path = HERE / "dashboard.html"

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
            p = unquote(self.path.split("?")[0])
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
                    # latest frame only -> the browser asks again when it has shown it (no lag build-up)
                    with state.lock:
                        jpg = state.jpg or b""
                    self._send(jpg, "image/jpeg")
                elif p == "/api/calibrate":
                    # "🎯 Set pipe colour": learn the pipe colour from the centre square of the current frame
                    from pipe_finder import calibrate
                    with state.lock:
                        raw = None if state.raw is None else state.raw.copy()
                    if raw is None:
                        return self._send(b'{"ok":false}', "application/json")
                    cfg = calibrate(raw)
                    self._send(json.dumps({"ok": True, "cfg": cfg}).encode(), "application/json")
                elif p == "/api/capture":
                    import cv2
                    neg = "neg=1" in self.path  # "Not a defect" button -> negative example for retraining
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
                elif p == "/api/status":
                    with state.lock:
                        s = dict(state.status)
                    s["uptime"] = int(time.time() - state.started)
                    s["captures"] = state.captures
                    s["negatives"] = state.negatives
                    s["ips"] = _ips()
                    s["host"] = socket.gethostname()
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
