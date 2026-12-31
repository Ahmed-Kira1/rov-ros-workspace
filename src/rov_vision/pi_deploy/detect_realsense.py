#!/usr/bin/env python3
"""
Pipeline Leak/Crack detection on Raspberry Pi 4 + Intel RealSense.
YOLOv8n (NCNN, or ONNX via OpenCV as a fallback) on the RGB stream, distance from aligned depth.
PyTorch is not needed.

Results are saved automatically to ~/pipe/results/<date_time>/ :
  detections.csv   - every detection (time, class, conf, distance, box)
  video.mp4        - annotated video (if --save-video)
  hits/            - annotated JPG each time a defect is seen (max 1 per second)

PipeSonar dashboard in any browser on the same network:  http://pi.local  (or http://<pi-ip>)

Examples:
  python3 detect_realsense.py                 # web view + auto-save (default)
  python3 detect_realsense.py --save-video    # also record annotated video
  python3 detect_realsense.py --show          # local window (monitor attached)
  python3 detect_realsense.py --source ./imgs # test on images, no camera
"""
import argparse
import csv
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

NAMES = ["Leak", "Crack"]            # replaced at start-up by the names stored in the model folder
CLASS_COLORS = {"Leak": (255, 160, 0), "Crack": (0, 80, 255), "Normal": (80, 220, 80), "Pipe": (80, 220, 80)}  # BGR
COLORS = [CLASS_COLORS["Leak"], CLASS_COLORS["Crack"]]
OK_CLASSES = ("Pipe", "Normal")     # "pipe" class of a 3-class model; everything else is a defect
OK_CLASS = "Pipe"


def load_class_names(model_path):
    """Read class names from Ultralytics metadata.yaml next to the model (works for 2 or 3+ classes)."""
    p = Path(model_path)
    meta = (p / "metadata.yaml") if p.is_dir() else p.with_name("metadata.yaml")
    if not meta.exists():
        return None
    names, inside = {}, False
    for line in meta.read_text(encoding="utf-8").splitlines():
        if line.startswith("names:"):
            inside = True
            continue
        if inside:
            if line.startswith("  ") and ":" in line:
                k, v = line.strip().split(":", 1)
                names[int(k)] = v.strip().strip("'\"")
            else:
                break
    return [names[i] for i in sorted(names)] or None
HERE = Path(__file__).resolve().parent
MIN_DEPTH_M, MAX_DEPTH_M = 0.10, 10.0  # D435 valid working range; outside = no data


# ---------------------------------------------------------------- inference backends
class NcnnModel:
    def __init__(self, model_dir, imgsz, threads):
        import ncnn
        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = False
        self.net.opt.num_threads = threads
        d = Path(model_dir)
        self.net.load_param(str(d / "model.ncnn.param"))
        self.net.load_model(str(d / "model.ncnn.bin"))
        self.imgsz = imgsz
        self.ncnn = ncnn

    def __call__(self, blob):  # blob: (3,H,W) float32 0..1
        self._buf = np.ascontiguousarray(blob, dtype=np.float32)  # keep alive: Mat does not copy
        mat = self.ncnn.Mat(self._buf).clone()
        ex = self.net.create_extractor()
        ex.input("in0", mat)
        _, out = ex.extract("out0")
        return np.array(out).copy()  # (4+nc, N)


class OnnxModel:
    def __init__(self, path, imgsz):
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.imgsz = imgsz

    def __call__(self, blob):
        self.net.setInput(blob[None])
        return self.net.forward()[0]


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = (size - nh) // 2, (size - nw) // 2
    canvas = np.full((size, size, 3), 114, np.uint8)
    canvas[top:top + nh, left:left + nw] = resized
    blob = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).transpose(2, 0, 1).astype(np.float32) / 255.0
    return blob, r, left, top


def postprocess(out, r, padx, pady, shape, conf_th, iou_th):
    out = out.T if out.shape[0] < out.shape[1] else out  # -> (N, 4+nc)
    scores = out[:, 4:]
    cls = scores.argmax(1)
    conf = scores[np.arange(len(cls)), cls]
    keep = conf > conf_th
    if not keep.any():
        return []
    b, cls, conf = out[keep, :4], cls[keep], conf[keep]
    x1 = (b[:, 0] - b[:, 2] / 2 - padx) / r
    y1 = (b[:, 1] - b[:, 3] / 2 - pady) / r
    w, h = b[:, 2] / r, b[:, 3] / r
    idx = cv2.dnn.NMSBoxesBatched(
        np.stack([x1, y1, w, h], 1).tolist(), conf.tolist(), cls.tolist(), conf_th, iou_th)
    H, W = shape[:2]
    dets = []
    for i in np.array(idx).flatten():
        xa, ya = int(max(0, x1[i])), int(max(0, y1[i]))
        xb, yb = int(min(W - 1, x1[i] + w[i])), int(min(H - 1, y1[i] + h[i]))
        dets.append((xa, ya, xb, yb, int(cls[i]), float(conf[i])))
    return dets


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def on_pipe(d, pipes, margin=0.15):
    """True if the centre of defect box d lies inside any pipe box (enlarged by margin)."""
    cx, cy = (d[0] + d[2]) / 2, (d[1] + d[3]) / 2
    for p in pipes:
        mx, my = (p[2] - p[0]) * margin, (p[3] - p[1]) * margin
        if p[0] - mx <= cx <= p[2] + mx and p[1] - my <= cy <= p[3] + my:
            return True
    return False


def box_distance(depth, scale, box):
    """Median of VALID depth (0.1-10 m) inside the central 50% of the box, in metres."""
    if depth is None:
        return None
    x1, y1, x2, y2 = box
    cx1, cx2 = x1 + (x2 - x1) // 4, x2 - (x2 - x1) // 4
    cy1, cy2 = y1 + (y2 - y1) // 4, y2 - (y2 - y1) // 4
    roi = depth[cy1:cy2 + 1, cx1:cx2 + 1].astype(np.float32) * scale
    v = roi[(roi >= MIN_DEPTH_M) & (roi <= MAX_DEPTH_M)]
    if v.size < max(5, 0.1 * roi.size):  # too few valid pixels -> unreliable
        return None
    return float(np.median(v))


def filter_false_alarms(dets, depth, scale, shape, ok_id, a, history):
    """Keep only plausible pipe defects. Returns (kept, new_history, n_rejected).
    - size gate: drop tiny noise boxes and huge boxes (people, clothes, walls close to the lens)
    - distance gate: drop defects outside [min_dist, max_dist] (far-away room objects, screens)
    - persistence: a defect must overlap a same-class defect in the previous (persist-1) frames
    The healthy-pipe class (Normal) is never filtered."""
    H, W = shape[:2]
    area_img = float(H * W)
    plausible = []
    for d_ in dets:
        x1, y1, x2, y2, c, s = d_
        if c == ok_id:
            plausible.append(d_); continue
        frac = (x2 - x1) * (y2 - y1) / area_img
        if frac < a.min_area or frac > a.max_area:
            continue
        if depth is not None:
            dist = box_distance(depth, scale, (x1, y1, x2, y2))
            if dist is None and a.require_depth:
                continue
            if dist is not None and (dist < a.min_dist or (a.max_dist and dist > a.max_dist)):
                continue
        plausible.append(d_)
    defects_now = [d_ for d_ in plausible if d_[4] != ok_id]
    if a.persist > 1:
        prev_frames = history[-(a.persist - 1):]          # previous frames only (current not yet added)
        def seen_before(d_):
            return len(prev_frames) >= a.persist - 1 and all(
                any(p[4] == d_[4] and iou(p, d_) > 0.3 for p in frame) for frame in prev_frames)
        kept = [d_ for d_ in plausible if d_[4] == ok_id or seen_before(d_)]
        history = (history + [defects_now])[-(a.persist - 1):]
    else:
        kept = plausible
    rejected = sum(1 for d_ in dets if d_[4] != ok_id) - sum(1 for d_ in kept if d_[4] != ok_id)
    return kept, history, rejected


# ---------------------------------------------------------------- frame sources
class RealSense:
    """Camera in a background thread: always hands out the NEWEST frame (no stale-frame lag).
    Depth alignment (expensive on the Pi) is done only on request via depth()."""
    def __init__(self, w, h, fps, spatial=False):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        prof = self.pipe.start(cfg)
        self.scale = prof.get_device().first_depth_sensor().get_depth_scale()
        self.align = rs.align(rs.stream.color)
        self.spatial = rs.spatial_filter() if spatial else None
        self._lock = threading.Lock()
        self._new = threading.Event()
        self._fs = None          # newest frameset from the camera thread
        self._cur = None         # frameset handed to the main loop by read()
        self._depth_cache = None
        self._run = True
        threading.Thread(target=self._grab, daemon=True).start()

    def _grab(self):
        while self._run:
            try:
                fs = self.pipe.wait_for_frames(2000)
            except RuntimeError:
                continue
            fs.keep()
            with self._lock:
                self._fs = fs
            self._new.set()

    def read(self):
        self._new.wait(2.0)
        self._new.clear()
        with self._lock:
            fs = self._fs
        if fs is None:
            return None, None
        c = fs.get_color_frame()
        if not c:
            return None, None
        self._cur, self._depth_cache = fs, None
        return np.asanyarray(c.get_data()).copy(), None   # depth: call depth() only if needed

    def depth(self):
        """Aligned depth (uint16) for the frame returned by the last read(); computed once, on demand."""
        if self._depth_cache is None and self._cur is not None:
            d = self.align.process(self._cur).get_depth_frame()
            if d:
                if self.spatial is not None:
                    d = self.spatial.process(d)
                self._depth_cache = np.asanyarray(d.get_data()).copy()
        return self._depth_cache

    def close(self):
        self._run = False
        self.pipe.stop()


class Folder:
    scale = 0.001
    def __init__(self, path):
        self.files = sorted(p for p in Path(path).iterdir() if p.suffix.lower() in {".jpg", ".png", ".jpeg"})
        self.i = 0
    def read(self):
        if self.i >= len(self.files):
            return None, None
        img = cv2.imread(str(self.files[self.i])); self.i += 1
        return img, None
    def depth(self):
        return None
    def close(self):
        pass


# ---------------------------------------------------------------- live web view
from web_dashboard import LiveState, start_web  # noqa: E402
from pipe_finder import PipeFinder, find_marks  # noqa: E402



def depth_view(depth, scale, shape):
    if depth is None:
        return np.zeros(shape, np.uint8)
    m = depth.astype(np.float32) * scale
    valid = (m >= MIN_DEPTH_M) & (m <= MAX_DEPTH_M)
    v = np.clip(m / 4.0 * 255, 0, 255).astype(np.uint8)
    dc = cv2.applyColorMap(v, cv2.COLORMAP_JET)
    dc[~valid] = 0  # black = no depth data
    h, w = depth.shape
    c = m[h//2-5:h//2+5, w//2-5:w//2+5]; c = c[(c >= MIN_DEPTH_M) & (c <= MAX_DEPTH_M)]
    txt = f"center {np.median(c):.2f} m" if c.size else "center: no depth"
    cv2.drawMarker(dc, (w//2, h//2), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.putText(dc, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return dc


# ---------------------------------------------------------------- main loop
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(HERE / "models" / "pipe_ncnn_model"),
                    help="NCNN model folder or .onnx file")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--conf", type=float, default=0.5, help="confidence threshold for Leak")
    ap.add_argument("--conf-crack", type=float, default=0.30,
                    help="confidence threshold for Crack (thin cracks score lower)")
    ap.add_argument("--conf-normal", type=float, default=0.40, help="confidence threshold for Normal (3-class model)")
    # ---- false-alarm filters (reject things that are not pipe defects)
    ap.add_argument("--max-dist", type=float, default=2.0, help="ignore defects farther than this (m); 0 = off")
    ap.add_argument("--min-dist", type=float, default=0.10, help="ignore defects closer than this (m)")
    ap.add_argument("--require-depth", action="store_true", help="ignore defects with no valid depth")
    ap.add_argument("--min-area", type=float, default=0.002, help="min box area as fraction of image")
    ap.add_argument("--max-area", type=float, default=0.60, help="max box area as fraction of image")
    ap.add_argument("--persist", type=int, default=2, help="defect must be seen in N consecutive frames (1 = off)")
    ap.add_argument("--pipe-detect", choices=["auto", "hybrid", "color", "model", "off"], default="auto",
                    help="stage 1 pipe finder: color (calibrated pipe colour), model (3-class model with Pipe), "
                         "auto = model if it has a Pipe class, else color")
    ap.add_argument("--no-refine", action="store_true",
                    help="(model pipe finder) do not re-check small/far pipes with a zoomed second pass")
    ap.add_argument("--no-marks", action="store_true",
                    help="(color pipe finder) disable the dark-line crack detector on the pipe surface")
    ap.add_argument("--no-pipe-gate", action="store_true",
                    help="(3-class model) also accept defects that are NOT on a detected pipe")
    ap.add_argument("--iou", type=float, default=0.5)
    ap.add_argument("--spatial", action="store_true", help="depth smoothing filter (slower)")
    ap.add_argument("--view-fps", type=float, default=10, help="max frame rate of the browser video")
    ap.add_argument("--depth-every", type=float, default=1.0, help="refresh the depth panel every N seconds")
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--skip", type=int, default=0, help="run detector every (skip+1) frames")
    ap.add_argument("--source", default=None, help="image folder instead of RealSense (testing)")
    ap.add_argument("--show", action="store_true", help="local window (needs monitor)")
    ap.add_argument("--port", type=int, default=80, help="dashboard port (80 -> http://pi.local), 0 = off")
    ap.add_argument("--save-video", action="store_true")
    ap.add_argument("--results", default=str(HERE / "results"))
    ap.add_argument("--linger", action="store_true", help="with --source: keep dashboard up after images end")
    a = ap.parse_args()

    run_dir = Path(a.results) / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    (run_dir / "hits").mkdir(parents=True, exist_ok=True)
    logf = open(run_dir / "detections.csv", "w", newline="")
    logw = csv.writer(logf)
    logw.writerow(["time", "class", "conf", "distance_m", "x1", "y1", "x2", "y2", "image"])
    print(f"Saving results to {run_dir}", flush=True)

    global NAMES, COLORS
    names = load_class_names(a.model)
    if names:
        NAMES = names
    COLORS = [CLASS_COLORS.get(nm, (200, 200, 200)) for nm in NAMES]
    ok_name = next((c for c in OK_CLASSES if c in NAMES), None)
    has_ok = ok_name is not None
    ok_id = NAMES.index(ok_name) if has_ok else -1
    thr = {i: (a.conf_crack if nm == "Crack" else a.conf_normal if nm in OK_CLASSES else a.conf)
           for i, nm in enumerate(NAMES)}
    # auto: model has a Pipe class -> HYBRID (AI pipe detector + calibrated pipe finder); else colour only
    pipe_mode = a.pipe_detect if a.pipe_detect != "auto" else ("hybrid" if has_ok else "color")
    finder = PipeFinder() if pipe_mode in ("color", "hybrid") else None
    print(f"Pipe finder: {pipe_mode}", flush=True)
    print(f"Classes: {NAMES}  (pipe class: {ok_name if has_ok else 'none - pipe gate off, NORMAL = no defect seen'})", flush=True)

    model = OnnxModel(a.model, a.imgsz) if a.model.endswith(".onnx") else NcnnModel(a.model, a.imgsz, a.threads)

    state = LiveState(a.results)
    state.status["run"] = run_dir.name
    state.status["classes"] = NAMES
    counts = {nm: 0 for nm in NAMES if nm not in OK_CLASSES}
    pipe_hist = []  # pipe boxes of the last frames (pipe gate)
    pipes = []
    recent = []  # last frame statuses, for a stable (non-flickering) pipe status
    history = []  # defect boxes of the previous frames (persistence filter)
    last_depth_view, depth_panel = 0.0, None
    if a.port:
        for port in dict.fromkeys([a.port, 8000]):  # 80 = http://pi.local ; 8000 kept for old links
            try:
                start_web(state, port)
                print(f"Dashboard: http://<pi-ip>:{port}", flush=True)
            except OSError as e:
                print(f"Dashboard port {port} unavailable: {e}", flush=True)

    # ---- open the camera; keep the dashboard alive and retry while the camera is not plugged in
    src = None
    while src is None:
        try:
            src = Folder(a.source) if a.source else RealSense(a.width, a.height, a.fps, a.spatial)
            state.status["camera"] = "OK"
        except Exception as e:
            msg = f"CAMERA NOT CONNECTED ({e}) - plug the RealSense into a blue USB port"
            print(msg, flush=True)
            state.status.update(camera=msg, pipe_status="NO CAMERA", fps=0)
            if a.port:
                ph = np.zeros((480, 640, 3), np.uint8)
                cv2.putText(ph, "CAMERA NOT CONNECTED", (95, 220), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 3)
                cv2.putText(ph, "plug the RealSense into a BLUE USB port", (60, 270), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (255, 255, 255), 2)
                cv2.putText(ph, "retrying every 3 s ...", (220, 310), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1)
                with state.lock:
                    state.jpg = cv2.imencode(".jpg", ph)[1].tobytes()
            time.sleep(3)

    def encoder():
        """Turns the newest annotated frame into a JPEG for the browser, at most view_fps times per second."""
        last_id = -1
        while True:
            time.sleep(1.0 / max(1.0, a.view_fps))
            with state.lock:
                fr, fid = getattr(state, "frame", None), state.frame_id
            if fr is None or fid == last_id:
                continue
            last_id = fid
            h_, w_ = fr.shape[:2]
            small = cv2.resize(fr, (640, int(h_ * 640 / w_)), interpolation=cv2.INTER_AREA) if w_ > 640 else fr
            jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()
            with state.lock:
                state.jpg = jpg
    if a.port:
        threading.Thread(target=encoder, daemon=True).start()

    writer = None
    n, dets, t0, fps, last_hit, total = 0, [], time.time(), 0.0, 0.0, 0
    try:
        while True:
            color, depth = src.read()
            if color is None:
                if a.source:
                    if a.linger and a.port:
                        logf.flush()
                        while True:
                            time.sleep(1)
                    break
                continue
            depth = None
            if n % (a.skip + 1) == 0:
                pipes, pipe_region = [], None
                if pipe_mode == "color":
                    # ---- STAGE 1: find the pipe (colour). No pipe -> do not look for defects at all.
                    pipes, pipe_region = finder.find(color)
                    raw = []
                    H_, W_ = color.shape[:2]
                    for (x1, y1, x2, y2, _hull) in pipes:
                        # ---- STAGE 2: run the defect model ONLY on the (enlarged) pipe crop
                        mx, my = int((x2 - x1) * 0.12) + 8, int((y2 - y1) * 0.12) + 8
                        cx1, cy1, cx2, cy2 = max(0, x1 - mx), max(0, y1 - my), min(W_, x2 + mx), min(H_, y2 + my)
                        crop = color[cy1:cy2, cx1:cx2]
                        if crop.size == 0:
                            continue
                        blob, r, px, py = letterbox(crop, a.imgsz)
                        for (bx1, by1, bx2, by2, c, s) in postprocess(model(blob), r, px, py, crop.shape,
                                                                      min(thr.values()), a.iou):
                            raw.append((bx1 + cx1, by1 + cy1, bx2 + cx1, by2 + cy1, c, s))
                    if not a.no_marks and "Crack" in NAMES:
                        # classic vision: dark line-like marks on the pipe surface count as Crack too
                        ci = NAMES.index("Crack")
                        for (mx1, my1, mx2, my2, ms) in find_marks(color, pipe_region):
                            if not any(d_[4] == ci and iou(d_, (mx1, my1, mx2, my2)) > 0.2 for d_ in raw):
                                raw.append((mx1, my1, mx2, my2, ci, ms))
                    # keep only defects whose centre lies ON the pipe surface (not the background in the crop)
                    dets = [d_ for d_ in raw if d_[5] >= thr.get(d_[4], a.conf) and d_[4] != ok_id and
                            pipe_region[min(H_ - 1, (d_[1] + d_[3]) // 2), min(W_ - 1, (d_[0] + d_[2]) // 2)] > 0]
                    rejected_gate = len(raw) - len(dets)
                else:
                    # ---- STAGE 1 (model): ONE fast pass finds the PIPE (and any defects) in the whole frame
                    blob, r, px, py = letterbox(color, a.imgsz)
                    dets = postprocess(model(blob), r, px, py, color.shape, min(thr.values()), a.iou)
                    dets = [d_ for d_ in dets if d_[5] >= thr.get(d_[4], a.conf)]
                    rejected_gate = 0
                    if pipe_mode == "hybrid":
                        # second pipe finder (calibrated): its pipes count too; dark crack lines on them as well
                        pipes, pipe_region = finder.find(color)
                        dets += [(x1, y1, x2, y2, ok_id, 0.5) for (x1, y1, x2, y2, _h) in pipes]
                        if not a.no_marks and "Crack" in NAMES and pipes:
                            ci = NAMES.index("Crack")
                            for (mx1, my1, mx2, my2, ms) in find_marks(color, pipe_region):
                                if not any(d_[4] == ci and iou(d_, (mx1, my1, mx2, my2)) > 0.2 for d_ in dets):
                                    dets.append((mx1, my1, mx2, my2, ci, ms))
                    if pipe_mode in ("model", "hybrid") and has_ok and not a.no_refine and n % 2 == 0:
                        # ---- STAGE 2 (zoom): a SMALL / far pipe is cut out and checked again at full model
                        # resolution, so thin cracks on it become visible. Every 2nd frame only (speed).
                        H_, W_ = color.shape[:2]
                        small = sorted([d_ for d_ in dets if d_[4] == ok_id and
                                        (d_[2] - d_[0]) * (d_[3] - d_[1]) < 0.30 * H_ * W_],
                                       key=lambda d_: -d_[5])[:1]
                        for (x1, y1, x2, y2, _, _) in small:
                            mx, my = int((x2 - x1) * 0.15) + 8, int((y2 - y1) * 0.15) + 8
                            cx1, cy1, cx2, cy2 = max(0, x1 - mx), max(0, y1 - my), min(W_, x2 + mx), min(H_, y2 + my)
                            crop = color[cy1:cy2, cx1:cx2]
                            b2, r2, px2, py2 = letterbox(crop, a.imgsz)
                            for (bx1, by1, bx2, by2, c, s) in postprocess(model(b2), r2, px2, py2, crop.shape,
                                                                          min(thr.values()), a.iou):
                                if c == ok_id or s < thr.get(c, a.conf):
                                    continue
                                d2 = (bx1 + cx1, by1 + cy1, bx2 + cx1, by2 + cy1, c, s)
                                if not any(d_[4] == c and iou(d_, d2) > 0.3 for d_ in dets):
                                    dets.append(d2)
                if any(d_[4] != ok_id for d_ in dets) or time.time() - last_depth_view >= a.depth_every:
                    depth = src.depth()          # align depth ONLY when a defect needs a distance (or panel refresh)
                dets, history, rejected = filter_false_alarms(dets, depth, src.scale, color.shape, ok_id, a, history)
                rejected += rejected_gate
                if pipe_mode in ("model", "hybrid") and has_ok and not a.no_pipe_gate:
                    # PIPE GATE (model): a crack/leak only counts if it lies on a pipe seen in the last 5 frames.
                    pipe_hist = (pipe_hist + [[d_ for d_ in dets if d_[4] == ok_id]])[-5:]
                    pipes_m = [b for fr in pipe_hist for b in fr]
                    before = len(dets)
                    dets = [d_ for d_ in dets if d_[4] == ok_id or on_pipe(d_, pipes_m)]
                    rejected += before - len(dets)
                state.status["rejected"] = state.status.get("rejected", 0) + rejected
            n += 1
            with state.lock:
                state.raw = color.copy()  # clean frame for the "Capture" button (training data)

            defects = [d_ for d_ in dets if d_[4] != ok_id]
            healthy = [d_ for d_ in dets if d_[4] == ok_id]

            # ---- pipe status: DEFECT > NORMAL > NO PIPE (3-class model) ; DEFECT / NORMAL (2-class model)
            if pipe_mode == "color":
                pipe_seen = bool(pipes)
            elif pipe_mode in ("model", "hybrid"):
                pipe_seen = bool(healthy) or bool(pipes)
            else:
                pipe_seen = True
            frame_status = "DEFECT" if defects else ("NORMAL" if pipe_seen else "NO PIPE")
            for (x1, y1, x2, y2, hull) in (pipes if finder is not None else []):
                cv2.drawContours(color, [hull], -1, (80, 220, 80), 2)       # outline of the detected pipe
                cv2.putText(color, "PIPE", (x1, min(color.shape[0] - 5, y2 + 16)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (80, 220, 80), 2)
            if finder is not None:   # centre square = where to put the pipe for "Set pipe colour"
                H_, W_ = color.shape[:2]; bw, bh = int(W_ * 0.075), int(H_ * 0.075)
                cv2.rectangle(color, (W_ // 2 - bw, H_ // 2 - bh), (W_ // 2 + bw, H_ // 2 + bh), (255, 255, 255), 1)
            recent = (recent + [frame_status])[-5:]
            pipe_status = "DEFECT" if recent.count("DEFECT") >= 2 else max(set(recent), key=recent.count)

            now = time.time()
            labels, dists = [], []
            for x1, y1, x2, y2, c, s in dets:
                dist = box_distance(depth, src.scale, (x1, y1, x2, y2))
                dists.append(dist)
                label = f"{NAMES[c]} {s:.2f}" + (f" {dist:.2f}m" if dist else " (no depth)")
                labels.append(label)
                thick = 1 if c == ok_id else 2
                cv2.rectangle(color, (x1, y1), (x2, y2), COLORS[c], thick)
                cv2.putText(color, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, COLORS[c], 2)

            if n % 10 == 0:
                fps = 10 / (time.time() - t0); t0 = time.time()
            banner = {"DEFECT": (0, 0, 255), "NORMAL": (60, 200, 60), "NO PIPE": (160, 160, 160)}[pipe_status]
            cv2.rectangle(color, (0, 0), (color.shape[1], 30), banner, -1)
            cv2.putText(color, f"PIPE: {pipe_status}   FPS {fps:.1f}", (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255), 2)
            if depth is not None and (depth_panel is None or time.time() - last_depth_view >= a.depth_every):
                depth_panel = cv2.resize(depth_view(depth, src.scale, color.shape), (color.shape[1] // 2, color.shape[0] // 2))
                last_depth_view = time.time()
            frame = color
            if depth_panel is not None:
                frame = color.copy()
                ph, pw = depth_panel.shape[:2]          # depth map as picture-in-picture (bottom-right)
                frame[-ph:, -pw:] = depth_panel
                cv2.rectangle(frame, (frame.shape[1] - pw, frame.shape[0] - ph), (frame.shape[1] - 1, frame.shape[0] - 1), (255, 255, 0), 1)

            img_name = ""
            if defects and now - last_hit >= 1.0:  # save evidence image at most once per second (defects only)
                last_hit = now
                img_name = f"hits/{datetime.now().strftime('%H-%M-%S')}_{n}.jpg"
                cv2.imwrite(str(run_dir / img_name), frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            for (x1, y1, x2, y2, c, s), label, dist in zip(dets, labels, dists):
                if c == ok_id:
                    continue  # healthy pipe is not logged per frame (would flood the CSV)
                logw.writerow([datetime.now().isoformat(timespec="milliseconds"), NAMES[c], f"{s:.3f}",
                               f"{dist:.3f}" if dist else "", x1, y1, x2, y2, img_name])
                total += 1
                counts[NAMES[c]] = counts.get(NAMES[c], 0) + 1
                print(label, flush=True)
            if defects:
                logf.flush()

            with state.lock:
                if a.port:
                    state.frame = frame          # encoded to JPEG by the encoder thread (not in this loop)
                    state.frame_id += 1
                W = color.shape[1]
                radar = [{"c": NAMES[c], "conf": round(s, 3), "x": round((x1 + x2) / 2 / W, 3),
                          "d": round(dd, 2) if dd else None}
                         for (x1, y1, x2, y2, c, s), dd in zip(dets, dists) if c != ok_id]
                valid = [dd for (x1, y1, x2, y2, c, s), dd in zip(dets, dists) if dd and c != ok_id]
                if valid:
                    state.status["nearest"] = round(min(valid), 2)
                state.add_tick(sum(1 for d_ in defects if NAMES[d_[4]] == "Leak"),
                               sum(1 for d_ in defects if NAMES[d_[4]] == "Crack"))
                state.status.update(fps=round(fps, 1), dets=[l for l, d_ in zip(labels, dets) if d_[4] != ok_id],
                                    radar=radar, total=total, counts=counts, pipe_status=pipe_status,
                                    leak=counts.get("Leak", 0), crack=counts.get("Crack", 0))
            if a.port:
                try:
                    from web_dashboard import get_mega
                    pipe_x_err = None
                    if healthy:
                        bp = max(healthy, key=lambda d_: (d_[2] - d_[0]) * (d_[3] - d_[1]))
                        pipe_x_err = round(((bp[0] + bp[2]) / 2.0 / W) * 2.0 - 1.0, 3)
                    elif pipes:
                        px1, _, px2, _, _ = pipes[0]
                        pipe_x_err = round(((px1 + px2) / 2.0 / W) * 2.0 - 1.0, 3)
                    get_mega().update_vision(pipe_x_err, pipe_status)
                except Exception:
                    pass

            if a.save_video:
                if writer is None:
                    h, w = frame.shape[:2]
                    writer = cv2.VideoWriter(str(run_dir / "video.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), a.fps, (w, h))
                writer.write(frame)
            if a.show:
                cv2.imshow("pipe-defect", frame)
                if cv2.waitKey(0 if a.source else 1) & 0xFF == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if writer: writer.release()
        logf.close()
        cv2.destroyAllWindows()
        print(f"Stopped. {total} detections saved in {run_dir}", flush=True)


if __name__ == "__main__":
    main()
