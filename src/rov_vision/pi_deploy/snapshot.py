#!/usr/bin/env python3
"""Grab a few frames, run detection, save color+detections | colorized depth side by side."""
import sys, time
import cv2, numpy as np
sys.path.insert(0, "/home/pi/pipe")
import detect_realsense as d

cam = d.RealSense(640, 480, 15)
model = d.NcnnModel("/home/pi/pipe/models/pipe_ncnn_model", 320, 4)
for _ in range(15):          # let auto-exposure settle
    color, depth = cam.read()
t = time.time()
blob, r, px, py = d.letterbox(color, 320)
dets = d.postprocess(model(blob), r, px, py, color.shape, 0.35, 0.5)
ms = (time.time() - t) * 1000
h, w = depth.shape
c = depth[h//2-5:h//2+5, w//2-5:w//2+5]; c = c[c > 0]
center = float(np.median(c)) * cam.scale if c.size else 0
for x1, y1, x2, y2, k, s in dets:
    dist = d.box_distance(depth, cam.scale, (x1, y1, x2, y2))
    lbl = f"{d.NAMES[k]} {s:.2f}" + (f" {dist:.2f}m" if dist else "")
    print("DET", lbl)
    cv2.rectangle(color, (x1, y1), (x2, y2), d.COLORS[k], 2)
    cv2.putText(color, lbl, (x1, max(15, y1-6)), cv2.FONT_HERSHEY_SIMPLEX, .55, d.COLORS[k], 2)
dc = cv2.applyColorMap(cv2.convertScaleAbs(depth, alpha=255/4000), cv2.COLORMAP_JET)
cv2.drawMarker(dc, (w//2, h//2), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)
cv2.putText(dc, f"center {center:.2f} m", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
cv2.imwrite("/home/pi/pipe/snapshot.jpg", np.hstack([color, dc]), [cv2.IMWRITE_JPEG_QUALITY, 80])
valid = 100 * (depth > 0).mean()
print(f"OK detections={len(dets)} infer={ms:.0f}ms center_depth={center:.2f}m valid_depth={valid:.0f}%")
cam.close()
