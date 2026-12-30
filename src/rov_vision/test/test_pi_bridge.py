"""Unit tests for the Raspberry Pi PipeSonar -> ROS 2 bridge helpers."""
import math
import cv2
import numpy as np

from rov_vision.pi_bridge_node import (
    decode_jpeg_to_bgr,
    defects_to_3d_points,
    normalize_pi_status,
    parse_pi_status_payload,
)


def test_normalize_pi_status():
    assert normalize_pi_status("DEFECT") == "DEFECT"
    assert normalize_pi_status("PIPE NORMAL") == "NORMAL"
    assert normalize_pi_status("NORMAL") == "NORMAL"
    assert normalize_pi_status("NO PIPE") == "NO_PIPE"
    assert normalize_pi_status("NO CAMERA") == "NO_PIPE"
    assert normalize_pi_status(None) == "NO_PIPE"


def test_parse_pi_status_payload_defect():
    raw = {
        "fps": 7.5,
        "pipe_status": "DEFECT",
        "camera": "OK",
        "rejected": 1,
        "counts": {"Leak": 2, "Crack": 1},
        "dets": ["Leak 0.85 0.62m"],
        "radar": [{"c": "Leak", "conf": 0.85, "x": 0.75, "d": 0.62}],
    }
    status, payload, offset, defects = parse_pi_status_payload(
        raw, 123.4, "camera_mount", "http://10.10.10.1"
    )
    assert status == "DEFECT"
    assert offset == (0.0, 0.0, 1.0)
    assert payload["fps"] == 7.5
    assert payload["source"] == "pi_bridge"
    assert len(defects) == 1
    assert defects[0]["class_name"] == "Leak"
    assert abs(defects[0]["x_err"] - 0.5) < 1e-4
    assert defects[0]["distance_m"] == 0.62


def test_defects_to_3d_points_center():
    pts = defects_to_3d_points(
        [{"x_err": 0.0, "y_err": 0.0, "distance_m": 1.2}],
        hfov_rad=math.radians(60.0),
        default_range_m=1.0,
    )
    assert len(pts) == 1
    x, y, z = pts[0]
    assert abs(x - 1.2) < 1e-6
    assert abs(y) < 1e-6
    assert abs(z) < 1e-6


def test_decode_jpeg_to_bgr():
    img = np.zeros((24, 32, 3), dtype=np.uint8)
    img[:, :, 2] = 200
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    dec = decode_jpeg_to_bgr(buf.tobytes())
    assert dec is not None
    assert dec.shape == (24, 32, 3)
