"""Unit tests for PipeFinder and find_marks."""
import cv2
import numpy as np

from rov_vision.pipe_finder import PipeFinder, find_marks


def _make_teal_pipe_image(with_crack=True):
    """Create a synthetic 480x640 BGR image with a teal pipe and optional dark crack."""
    img = np.full((480, 640, 3), (200, 195, 190), dtype=np.uint8)
    # HSV (90, 200, 175) -> BGR teal
    hsv_swatch = np.uint8([[[90, 200, 175]]])
    teal_bgr = tuple(int(c) for c in cv2.cvtColor(hsv_swatch, cv2.COLOR_HSV2BGR)[0, 0])
    cv2.rectangle(img, (60, 190), (580, 290), teal_bgr, -1)
    if with_crack:
        cv2.line(img, (260, 235), (380, 245), (15, 15, 15), 5)
    return img


def test_pipe_finder_detects_teal_pipe(tmp_path):
    img = _make_teal_pipe_image(with_crack=False)
    finder = PipeFinder(cfg_path=tmp_path / "nonexistent.json")
    pipes, region = finder.find(img)
    assert len(pipes) == 1
    x1, y1, x2, y2, _ = pipes[0]
    assert x2 - x1 > 400
    assert y2 - y1 > 60
    assert region.any()


def test_pipe_finder_rejects_empty_scene(tmp_path):
    img = np.full((480, 640, 3), (120, 120, 120), dtype=np.uint8)
    finder = PipeFinder(cfg_path=tmp_path / "nonexistent.json")
    pipes, region = finder.find(img)
    assert pipes == []
    assert not region.any()


def test_find_marks_detects_crack_on_pipe(tmp_path):
    img = _make_teal_pipe_image(with_crack=True)
    finder = PipeFinder(cfg_path=tmp_path / "nonexistent.json")
    pipes, region = finder.find(img)
    assert len(pipes) == 1
    marks = find_marks(img, region)
    assert len(marks) >= 1
    x1, y1, x2, y2, score = marks[0]
    assert score >= 0.5
    assert 240 <= (x1 + x2) // 2 <= 400
