"""Unit tests for PipeDefectDetector and ROS image conversion helpers."""
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from rov_vision.detector import (
    DetectorConfig,
    PipeDefectDetector,
    box_distance_m,
    iou,
    on_pipe,
)
from rov_vision.image_utils import bgr_to_ros_image, ros_depth_to_meters, ros_image_to_bgr

PKG_ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = PKG_ROOT / "models"


def test_iou_and_on_pipe():
    assert abs(iou((0, 0, 10, 10), (0, 0, 10, 10)) - 1.0) < 1e-6
    assert iou((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0
    assert on_pipe((45, 45, 55, 55), [(0, 0, 100, 100)])
    assert not on_pipe((200, 200, 220, 220), [(0, 0, 100, 100)])


def test_box_distance_m_ignores_invalid_depth():
    depth = np.zeros((100, 100), dtype=np.float32)
    depth[20:80, 20:80] = 1.25
    assert abs(box_distance_m(depth, (20, 20, 80, 80)) - 1.25) < 1e-4
    # All zeros -> invalid -> None
    assert box_distance_m(np.zeros((100, 100), dtype=np.float32), (20, 20, 80, 80)) is None


def test_ros_image_roundtrip():
    class FakeMsg:
        def __init__(self):
            self.header = None
            self.height = 0
            self.width = 0
            self.encoding = ""
            self.is_bigendian = False
            self.step = 0
            self.data = b""

    bgr = np.zeros((40, 60, 3), dtype=np.uint8)
    bgr[:, :, 2] = 200  # red channel in BGR
    msg = bgr_to_ros_image(bgr, header="hdr", msg_cls=FakeMsg)
    assert msg.encoding == "bgr8"
    assert msg.height == 40 and msg.width == 60
    recovered = ros_image_to_bgr(msg)
    assert np.array_equal(recovered, bgr)

    # Test rgb8 conversion
    rgb_msg = SimpleNamespace(
        height=40,
        width=60,
        encoding="rgb8",
        data=bgr[:, :, ::-1].tobytes(),
    )
    assert np.array_equal(ros_image_to_bgr(rgb_msg), bgr)

    # Test 16UC1 depth conversion (1500 mm -> 1.5 m)
    depth_mm = np.full((20, 30), 1500, dtype=np.uint16)
    depth_msg = SimpleNamespace(height=20, width=30, encoding="16UC1", data=depth_mm.tobytes())
    depth_m = ros_depth_to_meters(depth_msg)
    assert depth_m is not None
    assert np.allclose(depth_m, 1.5, atol=1e-4)


def test_detector_runs_with_bundled_models(tmp_path):
    cfg = DetectorConfig(
        model_path=str(MODELS_DIR / "pipe3_ncnn_model"),
        fallback_onnx_path=str(MODELS_DIR / "pipe.onnx"),
        pipe_detect_mode="auto",
        persist=1,
        pipe_color_cfg=str(tmp_path / "pipe_color.json"),
    )
    det = PipeDefectDetector(cfg)
    assert det.model.backend_name in ("ncnn", "onnx")

    blank = np.full((480, 640, 3), 120, dtype=np.uint8)
    res = det.process(blank, depth_m=None, annotate=True, fps=10.0)
    assert res.status in ("NO_PIPE", "NORMAL", "DEFECT")
    assert res.annotated is not None
    assert res.annotated.shape == (480, 640, 3)


def test_detector_onnx_fallback_explicit(tmp_path):
    cfg = DetectorConfig(
        model_path=str(MODELS_DIR / "pipe.onnx"),
        pipe_detect_mode="color",
        persist=1,
        pipe_color_cfg=str(tmp_path / "pipe_color.json"),
    )
    det = PipeDefectDetector(cfg)
    assert det.model.backend_name == "onnx"
    blank = np.full((320, 320, 3), 100, dtype=np.uint8)
    res = det.process(blank, annotate=False)
    assert res.status == "NO_PIPE"
    assert res.defects == []
