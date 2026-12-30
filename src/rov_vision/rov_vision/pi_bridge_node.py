"""ROS 2 bridge node connecting the live Raspberry Pi PipeSonar server to ROS 2 topics.

Polls the Raspberry Pi's HTTP endpoints (`/api/status` and `/frame.jpg`) over
Ethernet (`http://10.10.10.1`) or PipeROV Wi-Fi (`http://10.42.0.1`) and publishes
the exact same ROS 2 topic contracts as `rov_vision_node`:
  - /rov/vision/status          (std_msgs/String)
  - /rov/vision/detections      (std_msgs/String, JSON)
  - /rov/vision/pipe_offset     (geometry_msgs/PointStamped)
  - /rov/vision/obstacles       (geometry_msgs/PoseArray)
  - /rov/vision/annotated_image (sensor_msgs/Image, bgr8)
  - /rov/camera/image_raw       (sensor_msgs/Image, bgr8, optional)
"""
import json
import math
import time
import urllib.error
import urllib.request
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from rov_vision.image_utils import bgr_to_ros_image

DEFAULT_FALLBACK_URLS = ("http://10.10.10.1", "http://10.42.0.1")


def normalize_pi_status(pipe_status: Optional[str]) -> str:
    """Map Pi dashboard pipe_status strings to the ROS 2 vision contract."""
    s = (pipe_status or "").strip().upper()
    if s == "DEFECT":
        return "DEFECT"
    if s in ("PIPE NORMAL", "NORMAL"):
        return "NORMAL"
    return "NO_PIPE"


def decode_jpeg_to_bgr(jpg_bytes: bytes) -> Optional[np.ndarray]:
    """Decode JPEG bytes from `/frame.jpg` into an OpenCV BGR array."""
    if not jpg_bytes:
        return None
    arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    return img


def parse_pi_status_payload(
    raw: Dict,
    timestamp_sec: float,
    frame_id: str,
    pi_url: str,
) -> Tuple[str, Dict, Tuple[float, float, float], List[Dict]]:
    """Convert Pi `/api/status` JSON into ROS 2 contract fields.

    Returns:
      (status_str, detections_payload, (x_err, y_err, visible), defects_list)
    """
    status = normalize_pi_status(raw.get("pipe_status"))
    radar = raw.get("radar") or []
    defects = []
    for item in radar:
        x_norm = float(item.get("x", 0.5))
        x_err = max(-1.0, min(1.0, (x_norm - 0.5) * 2.0))
        y_err = float(item.get("y_err", 0.0))
        dist = item.get("d")
        defects.append({
            "class_name": str(item.get("c", "Defect")),
            "confidence": float(item.get("conf", 0.0)),
            "x_err": round(x_err, 4),
            "y_err": round(y_err, 4),
            "distance_m": float(dist) if dist is not None else None,
        })

    pipe_visible = status in ("DEFECT", "NORMAL")
    po = raw.get("pipe_offset")
    if isinstance(po, dict) and pipe_visible:
        offset = (
            float(po.get("x_err", 0.0)),
            float(po.get("y_err", 0.0)),
            1.0,
        )
    elif pipe_visible:
        offset = (0.0, 0.0, 1.0)
    else:
        offset = (0.0, 0.0, 0.0)

    payload = {
        "timestamp_sec": timestamp_sec,
        "frame_id": frame_id,
        "source": "pi_bridge",
        "pi_url": pi_url,
        "camera": raw.get("camera", "UNKNOWN"),
        "status": status,
        "fps": float(raw.get("fps", 0.0)),
        "rejected": int(raw.get("rejected", 0)),
        "counts": raw.get("counts") or {},
        "pipes": [{"visible": True, "x_err": offset[0], "y_err": offset[1]}] if pipe_visible else [],
        "defects": defects,
        "raw_dets": raw.get("dets") or [],
    }
    return status, payload, offset, defects


def defects_to_3d_points(
    defects: List[Dict],
    hfov_rad: float,
    default_range_m: float,
) -> List[Tuple[float, float, float]]:
    """Project defect bearings & ranges into camera_mount (+X forward, +Y left, +Z up)."""
    half_fov = hfov_rad / 2.0
    pts = []
    for d in defects:
        r = d["distance_m"] if d.get("distance_m") is not None else default_range_m
        bearing = -float(d.get("x_err", 0.0)) * half_fov
        elev = -float(d.get("y_err", 0.0)) * (half_fov * 0.75)
        x = float(r * math.cos(bearing) * math.cos(elev))
        y = float(r * math.sin(bearing) * math.cos(elev))
        z = float(r * math.sin(elev))
        pts.append((x, y, z))
    return pts


def _http_get(url: str, timeout: float) -> bytes:
    req = urllib.request.Request(url, headers={"Cache-Control": "no-cache"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PointStamped, Pose, PoseArray
    from rclpy.node import Node
    from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Header, String

    class PiVisionBridgeNode(Node):
        def __init__(self):
            super().__init__("pi_vision_bridge_node")

            self.declare_parameter("pi_url", "http://10.10.10.1")
            self.declare_parameter("auto_discover", True)
            self.declare_parameter("poll_hz", 10.0)
            self.declare_parameter("timeout_sec", 1.5)
            self.declare_parameter("frame_id", "camera_mount")
            self.declare_parameter("publish_annotated", True)
            self.declare_parameter("publish_camera_raw", True)
            self.declare_parameter("camera_raw_topic", "/rov/camera/image_raw")
            self.declare_parameter("horizontal_fov_deg", 60.0)
            self.declare_parameter("default_defect_range_m", 1.0)

            self.pi_url = str(self.get_parameter("pi_url").value).rstrip("/")
            self.auto_discover = bool(self.get_parameter("auto_discover").value)
            self.poll_hz = max(0.5, float(self.get_parameter("poll_hz").value))
            self.timeout_sec = max(0.2, float(self.get_parameter("timeout_sec").value))
            self.frame_id = str(self.get_parameter("frame_id").value) or "camera_mount"
            self.publish_annotated = bool(self.get_parameter("publish_annotated").value)
            self.publish_camera_raw = bool(self.get_parameter("publish_camera_raw").value)
            self.camera_raw_topic = str(self.get_parameter("camera_raw_topic").value)
            self.hfov_rad = math.radians(float(self.get_parameter("horizontal_fov_deg").value))
            self.default_range_m = float(self.get_parameter("default_defect_range_m").value)

            cam_qos = QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
            )

            self.status_pub = self.create_publisher(String, "/rov/vision/status", 10)
            self.dets_pub = self.create_publisher(String, "/rov/vision/detections", 10)
            self.offset_pub = self.create_publisher(PointStamped, "/rov/vision/pipe_offset", 10)
            self.obstacles_pub = self.create_publisher(PoseArray, "/rov/vision/obstacles", 10)
            self.annotated_pub = (
                self.create_publisher(Image, "/rov/vision/annotated_image", 10)
                if self.publish_annotated
                else None
            )
            self.raw_pub = (
                self.create_publisher(Image, self.camera_raw_topic, cam_qos)
                if self.publish_camera_raw and self.camera_raw_topic
                else None
            )

            self._connected = False
            self._last_err_log = 0.0
            self._timer = self.create_timer(1.0 / self.poll_hz, self._poll_once)

            self.get_logger().info(
                f"pi_vision_bridge_node started | pi_url={self.pi_url} "
                f"poll_hz={self.poll_hz} auto_discover={self.auto_discover}"
            )

        def _candidate_urls(self) -> List[str]:
            urls = [self.pi_url]
            if self.auto_discover:
                for u in DEFAULT_FALLBACK_URLS:
                    if u not in urls:
                        urls.append(u)
            return urls

        def _fetch_status_and_frame(self) -> Tuple[Optional[Dict], Optional[bytes]]:
            for url in self._candidate_urls():
                try:
                    raw_status = json.loads(_http_get(f"{url}/api/status", self.timeout_sec).decode("utf-8"))
                    jpg = None
                    if self.annotated_pub is not None or self.raw_pub is not None:
                        try:
                            jpg = _http_get(f"{url}/frame.jpg", self.timeout_sec)
                        except (urllib.error.URLError, TimeoutError, OSError):
                            jpg = None
                    if url != self.pi_url:
                        self.get_logger().info(f"Switched active Pi URL to {url}")
                        self.pi_url = url
                    if not self._connected:
                        self.get_logger().info(f"Connected to Raspberry Pi PipeSonar at {self.pi_url}")
                        self._connected = True
                    return raw_status, jpg
                except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError):
                    continue
            return None, None

        def _poll_once(self):
            raw_status, jpg = self._fetch_status_and_frame()
            if raw_status is None:
                now = time.monotonic()
                if self._connected or now - self._last_err_log >= 5.0:
                    self.get_logger().warn(
                        f"Pi unreachable at {self._candidate_urls()} — retrying..."
                    )
                    self._last_err_log = now
                self._connected = False
                return

            stamp = self.get_clock().now().to_msg()
            header = Header()
            header.stamp = stamp
            header.frame_id = self.frame_id
            ts = stamp.sec + stamp.nanosec * 1e-9

            status, payload, offset, defects = parse_pi_status_payload(
                raw_status, ts, self.frame_id, self.pi_url
            )

            # 1. /rov/vision/status
            status_msg = String()
            status_msg.data = status
            self.status_pub.publish(status_msg)

            # 2. /rov/vision/detections
            det_msg = String()
            det_msg.data = json.dumps(payload)
            self.dets_pub.publish(det_msg)

            # 3. /rov/vision/pipe_offset
            offset_msg = PointStamped()
            offset_msg.header = header
            offset_msg.point.x, offset_msg.point.y, offset_msg.point.z = offset
            self.offset_pub.publish(offset_msg)

            # 4. /rov/vision/obstacles
            obs_msg = PoseArray()
            obs_msg.header = header
            for x, y, z in defects_to_3d_points(defects, self.hfov_rad, self.default_range_m):
                pose = Pose()
                pose.position.x = x
                pose.position.y = y
                pose.position.z = z
                pose.orientation.w = 1.0
                obs_msg.poses.append(pose)
            self.obstacles_pub.publish(obs_msg)

            # 5. Live camera frames
            if jpg:
                bgr = decode_jpeg_to_bgr(jpg)
                if bgr is not None:
                    img_msg = bgr_to_ros_image(bgr, header, Image)
                    if self.annotated_pub is not None:
                        self.annotated_pub.publish(img_msg)
                    if self.raw_pub is not None:
                        self.raw_pub.publish(img_msg)

    rclpy.init(args=args)
    node = PiVisionBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
