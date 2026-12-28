"""Zero-dependency ROS 2 sensor_msgs/Image <-> NumPy/OpenCV conversions.

Avoids cv_bridge binary/NumPy ABI mismatches across ROS 2 Humble/Jazzy and Raspberry Pi OS.
"""
from typing import Optional

import cv2
import numpy as np


def ros_image_to_bgr(msg) -> np.ndarray:
    """Convert a ROS 2 sensor_msgs/Image (rgb8, bgr8, rgba8, bgra8, mono8) to OpenCV BGR."""
    enc = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    buf = np.frombuffer(msg.data, dtype=np.uint8)

    if enc == "bgr8":
        return buf.reshape((h, w, 3)).copy()
    if enc == "rgb8":
        return cv2.cvtColor(buf.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    if enc == "bgra8":
        return cv2.cvtColor(buf.reshape((h, w, 4)), cv2.COLOR_BGRA2BGR)
    if enc == "rgba8":
        return cv2.cvtColor(buf.reshape((h, w, 4)), cv2.COLOR_RGBA2BGR)
    if enc in ("mono8", "8uc1"):
        return cv2.cvtColor(buf.reshape((h, w)), cv2.COLOR_GRAY2BGR)
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


def ros_depth_to_meters(msg) -> Optional[np.ndarray]:
    """Convert a ROS 2 depth sensor_msgs/Image (16UC1 mm or 32FC1 m) to float32 metres."""
    enc = msg.encoding.lower()
    h, w = int(msg.height), int(msg.width)
    if enc in ("16uc1", "mono16"):
        raw = np.frombuffer(msg.data, dtype=np.uint16).reshape((h, w))
        return raw.astype(np.float32) * 0.001
    if enc == "32fc1":
        return np.frombuffer(msg.data, dtype=np.float32).reshape((h, w)).copy()
    return None


def bgr_to_ros_image(bgr: np.ndarray, header, msg_cls):
    """Pack an OpenCV BGR image into a ROS 2 sensor_msgs/Image message."""
    img = np.ascontiguousarray(bgr, dtype=np.uint8)
    h, w = img.shape[:2]
    msg = msg_cls()
    msg.header = header
    msg.height = h
    msg.width = w
    msg.encoding = "bgr8"
    msg.is_bigendian = False
    msg.step = w * 3
    msg.data = img.tobytes()
    return msg
