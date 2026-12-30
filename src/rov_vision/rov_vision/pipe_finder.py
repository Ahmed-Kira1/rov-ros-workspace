"""Stage 1 of PipeSonar: FIND THE PIPE first (by its colour), before looking for cracks/leaks.

The pipe colour is calibrated once from the dashboard ("🎯 Set pipe colour": point the camera so the pipe
fills the centre square, press the button). Saved in pipe_color.json next to this file.
"""
import json
import os
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
CFG = HERE / "pipe_color.json"
DEFAULT = {"h_min": 84, "h_max": 97, "s_min": 140, "v_min": 105}   # teal tube measured in the field (H≈90, S≈200)


class PipeFinder:
    def __init__(self, min_area=0.015, max_pipes=2, cfg_path=None):
        self.min_area, self.max_pipes = min_area, max_pipes
        self.cfg_path = Path(cfg_path) if cfg_path else CFG
        self._mtime, self.cfg = None, dict(DEFAULT)
        self.reload()

    def reload(self):
        try:
            m = os.path.getmtime(self.cfg_path)
        except OSError:
            return
        if m != self._mtime:
            try:
                self.cfg = {**DEFAULT, **json.loads(self.cfg_path.read_text())}
                self._mtime = m
            except Exception:
                pass

    def mask(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        c = self.cfg
        lo_s, lo_v = int(c["s_min"]), int(c["v_min"])
        h1, h2 = int(c["h_min"]), int(c["h_max"])
        if c.get("dark"):                     # black / dark-grey pipe on a lighter background
            m = cv2.inRange(hsv, (0, 0, 0), (179, int(c.get("s_max", 90)), int(c.get("v_max", 90))))
        elif c.get("grey"):                   # white / light-grey pipe
            m = cv2.inRange(hsv, (0, 0, int(c.get("v_min", 140))), (179, int(c.get("s_max", 40)), 255))
        elif h1 < 0:                          # hue wraps around 0 (red pipes)
            m = cv2.inRange(hsv, (0, lo_s, lo_v), (h2, 255, 255)) | cv2.inRange(hsv, (180 + h1, lo_s, lo_v), (179, 255, 255))
        elif h2 > 179:
            m = cv2.inRange(hsv, (h1, lo_s, lo_v), (179, 255, 255)) | cv2.inRange(hsv, (0, lo_s, lo_v), (h2 - 180, 255, 255))
        else:
            m = cv2.inRange(hsv, (h1, lo_s, lo_v), (h2, 255, 255))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
        return m

    @staticmethod
    def pipe_shaped(c, min_aspect=2.0, min_solidity=0.6):
        """A pipe looks like a long, solid bar: length/width >= 2 and it fills its rotated rectangle well."""
        (_, _), (w, h), _ = cv2.minAreaRect(c)
        if min(w, h) < 1:
            return False
        aspect = max(w, h) / min(w, h)
        solidity = cv2.contourArea(c) / (w * h)
        return aspect >= min_aspect and solidity >= min_solidity

    def find(self, bgr):
        """Returns (pipes, mask). pipes = [(x1, y1, x2, y2, contour)], largest first. Mask = filled pipe regions."""
        self.reload()
        H, W = bgr.shape[:2]
        m = self.mask(bgr)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cnts = sorted([c for c in cnts if cv2.contourArea(c) >= self.min_area * H * W and self.pipe_shaped(c)],
                      key=cv2.contourArea, reverse=True)[:self.max_pipes]
        region = np.zeros((H, W), np.uint8)
        pipes = []
        for c in cnts:
            hull = cv2.convexHull(c)          # fill dark marks / cracks inside the pipe
            cv2.drawContours(region, [hull], -1, 255, -1)
            x, y, w, h = cv2.boundingRect(hull)
            pipes.append((x, y, x + w, y + h, hull))
        return pipes, region


def find_marks(bgr, region, rel_dark=0.5, min_area=0.0006):
    """Stage-2 helper: dark, line-like marks ON the pipe surface (crack lines / marker 'cracks').
    A pixel is 'dark' if it is darker than rel_dark x the pipe's median brightness.
    Returns boxes [(x1, y1, x2, y2, score)]."""
    H, W = bgr.shape[:2]
    if region is None or not region.any():
        return []
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    inner = cv2.erode(region, np.ones((7, 7), np.uint8))          # ignore the pipe's dark outline/shadow
    vals = gray[inner > 0]
    if vals.size < 50:
        return []
    med = float(np.median(vals))
    if med < 110:  # dark/black pipe: cracks, scratches and wet spots show up BRIGHTER than the pipe
        dark = ((gray > med * 1.45 + 20) & (inner > 0)).astype(np.uint8) * 255
    else:          # light pipe: cracks show up DARKER than the pipe
        dark = ((gray < med * rel_dark) & (inner > 0)).astype(np.uint8) * 255
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    cnts, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        area = cv2.contourArea(c)
        if area < min_area * H * W:
            continue
        (_, _), (w, h), _ = cv2.minAreaRect(c)
        elong = max(w, h) / max(1.0, min(w, h))
        if elong < 2.5:          # cracks are long and thin; round blobs (dirt, holes) are skipped
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        score = float(min(0.95, 0.5 + 0.05 * elong))
        out.append((x, y, x + bw, y + bh, score))
    return out


def calibrate(bgr, box_frac=0.15):
    """Learn the pipe colour from the centre square of the image and save it."""
    H, W = bgr.shape[:2]
    bw, bh = int(W * box_frac), int(H * box_frac)
    roi = bgr[H // 2 - bh // 2:H // 2 + bh // 2, W // 2 - bw // 2:W // 2 + bw // 2]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    # thin pipes do not fill the square: split the square's pixels into 2 groups (pipe / background)
    # and keep the group that the exact CENTRE pixel belongs to
    data = hsv.astype(np.float32)
    _, labels, _ = cv2.kmeans(data, 2, None, (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 1.0),
                              3, cv2.KMEANS_PP_CENTERS)
    labels = labels.reshape(roi.shape[:2])
    cy, cx = roi.shape[0] // 2, roi.shape[1] // 2
    centre_lbl = np.bincount(labels[cy - 2:cy + 3, cx - 2:cx + 3].ravel()).argmax()
    hsv = hsv[labels.ravel() == centre_lbl]
    h, s, v = np.median(hsv[:, 0]), np.median(hsv[:, 1]), np.median(hsv[:, 2])
    bg_v = float(np.median(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[..., 2]))      # brightness of the whole scene
    if v < 90 or v < 0.65 * bg_v:   # BLACK / dark pipe (darker than its surroundings) -> "darker than background"
        cfg = {"dark": True, "v_max": int(min(0.85 * bg_v, v * 1.35 + 20)), "s_max": 255,
               "h_min": 0, "h_max": 179, "s_min": 0}
    elif s < 45:             # white / light-grey pipe -> brightness based
        cfg = {"grey": True, "v_min": int(max(30, v * 0.7)), "s_max": int(min(80, s + 30)),
               "h_min": 0, "h_max": 179, "s_min": 0}
    else:
        cfg = {"h_min": int(h - 7), "h_max": int(h + 7), "s_min": int(max(60, s * 0.65)),
               "v_min": int(max(50, v * 0.6))}
    CFG.write_text(json.dumps(cfg))
    return cfg

# ======================================================================================
#  SHAPE-BASED pipe finder (colour independent)
#  A pipe seen from the side = a long band bounded by TWO LONG, (almost) PARALLEL straight edges.
#  Optional depth check: the band is a solid object closer than / separated from the background.
# ======================================================================================
class ShapePipeFinder:
    def __init__(self, min_len_frac=0.30, max_angle_deg=7.0, min_width_frac=0.02, max_width_frac=0.45,
                 min_overlap=0.6, max_pipes=2):
        self.min_len_frac, self.max_angle = min_len_frac, max_angle_deg
        self.min_w, self.max_w, self.min_overlap, self.max_pipes = min_width_frac, max_width_frac, min_overlap, max_pipes

    @staticmethod
    def _segments(gray, min_len):
        g = cv2.GaussianBlur(gray, (5, 5), 0)
        v = float(np.median(g))
        edges = cv2.Canny(g, int(max(10, 0.5 * v)), int(min(255, 1.3 * v + 20)))
        edges = cv2.dilate(edges, np.ones((3, 3), np.uint8))
        lines = cv2.HoughLinesP(edges, 1, np.pi / 360, threshold=60, minLineLength=int(min_len), maxLineGap=12)
        return [] if lines is None else [tuple(map(float, l)) for l in np.asarray(lines).reshape(-1, 4)]

    def find(self, bgr, depth=None, depth_scale=0.001):
        H, W = bgr.shape[:2]
        diag = float(np.hypot(H, W))
        segs = self._segments(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), self.min_len_frac * min(H, W))
        info = []
        for (x1, y1, x2, y2) in segs:
            ang = np.degrees(np.arctan2(y2 - y1, x2 - x1)) % 180.0
            L = np.hypot(x2 - x1, y2 - y1)
            info.append((x1, y1, x2, y2, ang, L))
        cands = []
        for i in range(len(info)):
            for j in range(i + 1, len(info)):
                a, b = info[i], info[j]
                d_ang = abs(a[4] - b[4]); d_ang = min(d_ang, 180 - d_ang)
                if d_ang > self.max_angle:
                    continue
                # direction unit vector & normal of segment a
                th = np.radians(a[4]); u = np.array([np.cos(th), np.sin(th)]); nrm = np.array([-u[1], u[0]])
                pa1, pa2 = np.array(a[:2]), np.array(a[2:4]); pb1, pb2 = np.array(b[:2]), np.array(b[2:4])
                width = abs(np.dot((pb1 + pb2) / 2 - (pa1 + pa2) / 2, nrm))
                if not (self.min_w * diag <= width <= self.max_w * diag):
                    continue
                # overlap of the two segments along the pipe direction
                ta = sorted([np.dot(pa1, u), np.dot(pa2, u)]); tb = sorted([np.dot(pb1, u), np.dot(pb2, u)])
                ov = min(ta[1], tb[1]) - max(ta[0], tb[0])
                if ov < self.min_overlap * min(a[5], b[5]):
                    continue
                poly = np.array([pa1, pa2, pb2, pb1], np.int32) if np.dot(pa2 - pa1, pb2 - pb1) > 0 \
                    else np.array([pa1, pa2, pb1, pb2], np.int32)
                hull = cv2.convexHull(poly)
                score = ov * (1 - d_ang / (self.max_angle + 1e-6) * 0.5)
                cands.append((score, hull, width))
        # depth check: the band must be one solid object (consistent depth, not a flat picture on a far wall edge)
        out, region = [], np.zeros((H, W), np.uint8)
        for score, hull, width in sorted(cands, key=lambda c: -c[0]):
            m = np.zeros((H, W), np.uint8); cv2.drawContours(m, [hull], -1, 255, -1)
            if (m & region).sum() > 0.3 * m.sum():
                continue                                  # overlaps an already accepted pipe
            if depth is not None:
                dz = depth[m > 0].astype(np.float32) * depth_scale
                dz = dz[(dz > 0.1) & (dz < 10)]
                if dz.size < 0.2 * (m > 0).sum():
                    continue                              # no depth on the band -> probably a reflection / screen
                if np.std(dz) > max(0.05, 0.25 * np.median(dz)):
                    continue                              # band spans very different depths -> not one object
            region |= m
            x, y, w, h = cv2.boundingRect(hull)
            out.append((x, y, x + w, y + h, hull))
            if len(out) >= self.max_pipes:
                break
        return out, region
