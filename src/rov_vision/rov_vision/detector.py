"""Core YOLOv8n (NCNN / ONNX) + hybrid pipe/defect detection engine for ROV Vision."""
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from rov_vision.pipe_finder import PipeFinder, find_marks

CLASS_COLORS: Dict[str, Tuple[int, int, int]] = {
    "Leak": (255, 160, 0),
    "Crack": (0, 80, 255),
    "Normal": (80, 220, 80),
    "Pipe": (80, 220, 80),
}
OK_CLASSES = ("Pipe", "Normal")
MIN_DEPTH_M = 0.10
MAX_DEPTH_M = 10.0


def load_class_names(model_path: Path) -> Optional[List[str]]:
    """Read class names from Ultralytics metadata.yaml next to the model."""
    p = Path(model_path)
    meta = (p / "metadata.yaml") if p.is_dir() else p.with_name("metadata.yaml")
    if not meta.exists():
        return None
    names: Dict[int, str] = {}
    inside = False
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


class NcnnModel:
    """YOLOv8 inference via NCNN (fast on Raspberry Pi / ARM CPUs, no PyTorch needed)."""

    def __init__(self, model_dir: Path, imgsz: int = 320, threads: int = 4):
        import ncnn

        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = False
        self.net.opt.num_threads = threads
        d = Path(model_dir)
        self.net.load_param(str(d / "model.ncnn.param"))
        self.net.load_model(str(d / "model.ncnn.bin"))
        self.imgsz = imgsz
        self.ncnn = ncnn
        self.backend_name = "ncnn"

    def __call__(self, blob: np.ndarray) -> np.ndarray:
        self._buf = np.ascontiguousarray(blob, dtype=np.float32)
        mat = self.ncnn.Mat(self._buf).clone()
        ex = self.net.create_extractor()
        ex.input("in0", mat)
        _, out = ex.extract("out0")
        return np.array(out).copy()


class OnnxModel:
    """YOLOv8 inference via OpenCV DNN ONNX (zero extra pip dependencies on ROS 2 Ubuntu)."""

    def __init__(self, path: Path, imgsz: int = 320):
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.imgsz = imgsz
        self.backend_name = "onnx"

    def __call__(self, blob: np.ndarray) -> np.ndarray:
        self.net.setInput(blob[None])
        return self.net.forward()[0]


def letterbox(img: np.ndarray, size: int):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, left = (size - nh) // 2, (size - nw) // 2
    canvas = np.full((size, size, 3), 114, np.uint8)
    canvas[top:top + nh, left:left + nw] = resized
    blob = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).transpose(2, 0, 1).astype(np.float32) / 255.0
    return blob, r, left, top


def postprocess(out: np.ndarray, r: float, padx: int, pady: int, shape, conf_th: float, iou_th: float):
    out = out.T if out.shape[0] < out.shape[1] else out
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
        np.stack([x1, y1, w, h], 1).tolist(),
        conf.tolist(),
        cls.tolist(),
        conf_th,
        iou_th,
    )
    H, W = shape[:2]
    dets = []
    for i in np.array(idx).flatten():
        xa, ya = int(max(0, x1[i])), int(max(0, y1[i]))
        xb, yb = int(min(W - 1, x1[i] + w[i])), int(min(H - 1, y1[i] + h[i]))
        dets.append((xa, ya, xb, yb, int(cls[i]), float(conf[i])))
    return dets


def iou(a, b) -> float:
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / u if u > 0 else 0.0


def on_pipe(d, pipes, margin: float = 0.15) -> bool:
    """Return True if the centre of defect box d lies inside any pipe box (enlarged by margin)."""
    cx, cy = (d[0] + d[2]) / 2.0, (d[1] + d[3]) / 2.0
    for p in pipes:
        mx, my = (p[2] - p[0]) * margin, (p[3] - p[1]) * margin
        if p[0] - mx <= cx <= p[2] + mx and p[1] - my <= cy <= p[3] + my:
            return True
    return False


def box_distance_m(depth_m: Optional[np.ndarray], box: Tuple[int, int, int, int]) -> Optional[float]:
    """Median valid depth (0.1-10 m) inside the central 50% of box, from a float32 metres depth map."""
    if depth_m is None:
        return None
    H, W = depth_m.shape[:2]
    x1, y1, x2, y2 = box
    x1, x2 = max(0, min(W - 1, x1)), max(0, min(W - 1, x2))
    y1, y2 = max(0, min(H - 1, y1)), max(0, min(H - 1, y2))
    cx1, cx2 = x1 + (x2 - x1) // 4, x2 - (x2 - x1) // 4
    cy1, cy2 = y1 + (y2 - y1) // 4, y2 - (y2 - y1) // 4
    roi = depth_m[cy1:cy2 + 1, cx1:cx2 + 1]
    v = roi[np.isfinite(roi) & (roi >= MIN_DEPTH_M) & (roi <= MAX_DEPTH_M)]
    if v.size < max(5, 0.1 * roi.size):
        return None
    return float(np.median(v))


@dataclass
class DetectorConfig:
    model_path: str = ""
    fallback_onnx_path: str = ""
    imgsz: int = 320
    threads: int = 4
    conf_leak: float = 0.50
    conf_crack: float = 0.30
    conf_pipe: float = 0.40
    iou: float = 0.50
    pipe_detect_mode: str = "auto"  # auto | hybrid | color | model | off
    use_refine: bool = True
    use_marks: bool = True
    use_pipe_gate: bool = True
    persist: int = 2
    min_area: float = 0.002
    max_area: float = 0.60
    min_dist: float = 0.10
    max_dist: float = 2.0
    require_depth: bool = False
    pipe_color_cfg: Optional[str] = None


@dataclass
class DetectionItem:
    class_name: str
    class_id: int
    confidence: float
    x1: int
    y1: int
    x2: int
    y2: int
    x_err: float  # normalized horizontal offset [-1, 1], +right
    y_err: float  # normalized vertical offset [-1, 1], +down
    distance_m: Optional[float] = None
    is_pipe: bool = False


@dataclass
class FrameResult:
    status: str  # "DEFECT" | "NORMAL" | "NO_PIPE"
    pipes: List[DetectionItem] = field(default_factory=list)
    defects: List[DetectionItem] = field(default_factory=list)
    rejected: int = 0
    annotated: Optional[np.ndarray] = None


class PipeDefectDetector:
    """Stateful hybrid pipe & defect detector usable from ROS 2 or standalone Python."""

    def __init__(self, cfg: DetectorConfig):
        self.cfg = cfg
        self.model, resolved_path = self._load_model(cfg)
        self.model_path = resolved_path
        self.names = load_class_names(resolved_path) or ["Leak", "Crack"]
        self.colors = [CLASS_COLORS.get(nm, (200, 200, 200)) for nm in self.names]
        self.ok_name = next((c for c in OK_CLASSES if c in self.names), None)
        self.has_ok = self.ok_name is not None
        self.ok_id = self.names.index(self.ok_name) if self.has_ok else -1
        self.thr = {
            i: (
                cfg.conf_crack
                if nm == "Crack"
                else cfg.conf_pipe
                if nm in OK_CLASSES
                else cfg.conf_leak
            )
            for i, nm in enumerate(self.names)
        }
        self.pipe_mode = (
            cfg.pipe_detect_mode
            if cfg.pipe_detect_mode != "auto"
            else ("hybrid" if self.has_ok else "color")
        )
        self.finder = (
            PipeFinder(cfg_path=cfg.pipe_color_cfg)
            if self.pipe_mode in ("color", "hybrid")
            else None
        )
        self._frame_idx = 0
        self._history: List[list] = []
        self._pipe_hist: List[list] = []
        self._recent_status: List[str] = []

    @staticmethod
    def _load_model(cfg: DetectorConfig):
        primary = Path(cfg.model_path) if cfg.model_path else None
        fallback = Path(cfg.fallback_onnx_path) if cfg.fallback_onnx_path else None

        if primary and primary.exists():
            if primary.suffix.lower() == ".onnx":
                return OnnxModel(primary, cfg.imgsz), primary
            try:
                return NcnnModel(primary, cfg.imgsz, cfg.threads), primary
            except ImportError:
                if fallback and fallback.exists():
                    return OnnxModel(fallback, cfg.imgsz), fallback
                raise
        if fallback and fallback.exists():
            return OnnxModel(fallback, cfg.imgsz), fallback
        raise FileNotFoundError(
            f"No valid model found at model_path='{cfg.model_path}' "
            f"or fallback_onnx_path='{cfg.fallback_onnx_path}'"
        )

    def _filter_false_alarms(self, dets, depth_m, shape):
        H, W = shape[:2]
        area_img = float(H * W)
        plausible = []
        for d_ in dets:
            x1, y1, x2, y2, c, s = d_
            if c == self.ok_id:
                plausible.append(d_)
                continue
            frac = (x2 - x1) * (y2 - y1) / area_img
            if frac < self.cfg.min_area or frac > self.cfg.max_area:
                continue
            if depth_m is not None:
                dist = box_distance_m(depth_m, (x1, y1, x2, y2))
                if dist is None and self.cfg.require_depth:
                    continue
                if dist is not None and (
                    dist < self.cfg.min_dist
                    or (self.cfg.max_dist and dist > self.cfg.max_dist)
                ):
                    continue
            plausible.append(d_)

        defects_now = [d_ for d_ in plausible if d_[4] != self.ok_id]
        if self.cfg.persist > 1:
            prev_frames = self._history[-(self.cfg.persist - 1):]

            def seen_before(d_):
                return len(prev_frames) >= self.cfg.persist - 1 and all(
                    any(p[4] == d_[4] and iou(p, d_) > 0.3 for p in frame)
                    for frame in prev_frames
                )

            kept = [d_ for d_ in plausible if d_[4] == self.ok_id or seen_before(d_)]
            self._history = (self._history + [defects_now])[-(self.cfg.persist - 1):]
        else:
            kept = plausible

        rejected = sum(1 for d_ in dets if d_[4] != self.ok_id) - sum(
            1 for d_ in kept if d_[4] != self.ok_id
        )
        return kept, rejected

    def process(
        self,
        bgr: np.ndarray,
        depth_m: Optional[np.ndarray] = None,
        annotate: bool = True,
        fps: float = 0.0,
    ) -> FrameResult:
        H, W = bgr.shape[:2]
        pipes_color, pipe_region = [], None
        min_thr = min(self.thr.values())

        if self.pipe_mode == "color" and self.finder is not None:
            pipes_color, pipe_region = self.finder.find(bgr)
            raw = []
            for (x1, y1, x2, y2, _hull) in pipes_color:
                mx, my = int((x2 - x1) * 0.12) + 8, int((y2 - y1) * 0.12) + 8
                cx1, cy1 = max(0, x1 - mx), max(0, y1 - my)
                cx2, cy2 = min(W, x2 + mx), min(H, y2 + my)
                crop = bgr[cy1:cy2, cx1:cx2]
                if crop.size == 0:
                    continue
                blob, r, px, py = letterbox(crop, self.cfg.imgsz)
                for (bx1, by1, bx2, by2, c, s) in postprocess(
                    self.model(blob), r, px, py, crop.shape, min_thr, self.cfg.iou
                ):
                    raw.append((bx1 + cx1, by1 + cy1, bx2 + cx1, by2 + cy1, c, s))
            if self.cfg.use_marks and "Crack" in self.names and pipes_color:
                ci = self.names.index("Crack")
                for (mx1, my1, mx2, my2, ms) in find_marks(bgr, pipe_region):
                    if not any(d_[4] == ci and iou(d_, (mx1, my1, mx2, my2)) > 0.2 for d_ in raw):
                        raw.append((mx1, my1, mx2, my2, ci, ms))
            dets = [
                d_
                for d_ in raw
                if d_[5] >= self.thr.get(d_[4], self.cfg.conf_leak)
                and d_[4] != self.ok_id
                and pipe_region[min(H - 1, (d_[1] + d_[3]) // 2), min(W - 1, (d_[0] + d_[2]) // 2)] > 0
            ]
            rejected_gate = len(raw) - len(dets)
        else:
            blob, r, px, py = letterbox(bgr, self.cfg.imgsz)
            dets = postprocess(self.model(blob), r, px, py, bgr.shape, min_thr, self.cfg.iou)
            dets = [d_ for d_ in dets if d_[5] >= self.thr.get(d_[4], self.cfg.conf_leak)]
            rejected_gate = 0

            if self.pipe_mode == "hybrid" and self.finder is not None:
                pipes_color, pipe_region = self.finder.find(bgr)
                if self.has_ok:
                    dets += [(x1, y1, x2, y2, self.ok_id, 0.5) for (x1, y1, x2, y2, _h) in pipes_color]
                if self.cfg.use_marks and "Crack" in self.names and pipes_color:
                    ci = self.names.index("Crack")
                    for (mx1, my1, mx2, my2, ms) in find_marks(bgr, pipe_region):
                        if not any(d_[4] == ci and iou(d_, (mx1, my1, mx2, my2)) > 0.2 for d_ in dets):
                            dets.append((mx1, my1, mx2, my2, ci, ms))

            if (
                self.pipe_mode in ("model", "hybrid")
                and self.has_ok
                and self.cfg.use_refine
                and self._frame_idx % 2 == 0
            ):
                small = sorted(
                    [
                        d_
                        for d_ in dets
                        if d_[4] == self.ok_id and (d_[2] - d_[0]) * (d_[3] - d_[1]) < 0.30 * H * W
                    ],
                    key=lambda d_: -d_[5],
                )[:1]
                for (x1, y1, x2, y2, _, _) in small:
                    mx, my = int((x2 - x1) * 0.15) + 8, int((y2 - y1) * 0.15) + 8
                    cx1, cy1 = max(0, x1 - mx), max(0, y1 - my)
                    cx2, cy2 = min(W, x2 + mx), min(H, y2 + my)
                    crop = bgr[cy1:cy2, cx1:cx2]
                    if crop.size == 0:
                        continue
                    b2, r2, px2, py2 = letterbox(crop, self.cfg.imgsz)
                    for (bx1, by1, bx2, by2, c, s) in postprocess(
                        self.model(b2), r2, px2, py2, crop.shape, min_thr, self.cfg.iou
                    ):
                        if c == self.ok_id or s < self.thr.get(c, self.cfg.conf_leak):
                            continue
                        d2 = (bx1 + cx1, by1 + cy1, bx2 + cx1, by2 + cy1, c, s)
                        if not any(d_[4] == c and iou(d_, d2) > 0.3 for d_ in dets):
                            dets.append(d2)

        dets, rejected = self._filter_false_alarms(dets, depth_m, bgr.shape)
        rejected += rejected_gate

        if self.pipe_mode in ("model", "hybrid") and self.has_ok and self.cfg.use_pipe_gate:
            self._pipe_hist = (self._pipe_hist + [[d_ for d_ in dets if d_[4] == self.ok_id]])[-5:]
            pipes_m = [b for fr in self._pipe_hist for b in fr]
            before = len(dets)
            dets = [d_ for d_ in dets if d_[4] == self.ok_id or on_pipe(d_, pipes_m)]
            rejected += before - len(dets)

        self._frame_idx += 1

        raw_defects = [d_ for d_ in dets if d_[4] != self.ok_id]
        raw_pipes = [d_ for d_ in dets if d_[4] == self.ok_id]

        if self.pipe_mode == "color":
            pipe_seen = bool(pipes_color)
        elif self.pipe_mode in ("model", "hybrid"):
            pipe_seen = bool(raw_pipes) or bool(pipes_color)
        else:
            pipe_seen = True

        frame_status = "DEFECT" if raw_defects else ("NORMAL" if pipe_seen else "NO_PIPE")
        self._recent_status = (self._recent_status + [frame_status])[-5:]
        status = (
            "DEFECT"
            if self._recent_status.count("DEFECT") >= 2
            else max(set(self._recent_status), key=self._recent_status.count)
        )

        def to_item(x1, y1, x2, y2, c, s, is_pipe):
            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0
            x_err = (cx - W / 2.0) / max(1.0, W / 2.0)
            y_err = (cy - H / 2.0) / max(1.0, H / 2.0)
            dist = box_distance_m(depth_m, (x1, y1, x2, y2))
            nm = self.names[c] if 0 <= c < len(self.names) else "Pipe"
            return DetectionItem(
                class_name=nm,
                class_id=c,
                confidence=round(float(s), 4),
                x1=int(x1),
                y1=int(y1),
                x2=int(x2),
                y2=int(y2),
                x_err=round(float(x_err), 4),
                y_err=round(float(y_err), 4),
                distance_m=round(dist, 3) if dist is not None else None,
                is_pipe=is_pipe,
            )

        defect_items = [to_item(*d_, is_pipe=False) for d_ in raw_defects]
        pipe_items = [to_item(*d_, is_pipe=True) for d_ in raw_pipes]
        if not pipe_items and pipes_color:
            for (x1, y1, x2, y2, _hull) in pipes_color:
                pipe_items.append(to_item(x1, y1, x2, y2, self.ok_id, 0.5, is_pipe=True))

        annotated = None
        if annotate:
            annotated = bgr.copy()
            for (x1, y1, x2, y2, hull) in pipes_color:
                cv2.drawContours(annotated, [hull], -1, (80, 220, 80), 2)
            for item in pipe_items + defect_items:
                color = CLASS_COLORS.get(item.class_name, (200, 200, 200))
                thick = 1 if item.is_pipe else 2
                label = f"{item.class_name} {item.confidence:.2f}"
                if item.distance_m is not None:
                    label += f" {item.distance_m:.2f}m"
                cv2.rectangle(annotated, (item.x1, item.y1), (item.x2, item.y2), color, thick)
                cv2.putText(
                    annotated,
                    label,
                    (item.x1, max(16, item.y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    color,
                    2,
                )
            banner_color = {
                "DEFECT": (0, 0, 255),
                "NORMAL": (60, 200, 60),
                "NO_PIPE": (140, 140, 140),
            }[status]
            cv2.rectangle(annotated, (0, 0), (W, 30), banner_color, -1)
            cv2.putText(
                annotated,
                f"PIPE: {status}   FPS {fps:.1f}   [{self.model.backend_name}]",
                (8, 21),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (255, 255, 255),
                2,
            )

        return FrameResult(
            status=status,
            pipes=pipe_items,
            defects=defect_items,
            rejected=rejected,
            annotated=annotated,
        )
