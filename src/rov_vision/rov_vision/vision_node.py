"""ROS 2 node for ROV underwater pipeline and defect (Leak/Crack) detection."""
import json
import math
import time
from dataclasses import asdict
from pathlib import Path

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PointStamped, Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rov_vision.detector import DetectorConfig, PipeDefectDetector
from rov_vision.image_utils import bgr_to_ros_image, ros_depth_to_meters, ros_image_to_bgr


def _default_models_dir() -> Path:
    try:
        return Path(get_package_share_directory("rov_vision")) / "models"
    except PackageNotFoundError:
        return Path(__file__).resolve().parent.parent / "models"


class RovVisionNode(Node):
    def __init__(self):
        super().__init__("rov_vision_node")

        models_dir = _default_models_dir()
        default_ncnn = str(models_dir / "pipe3_ncnn_model")
        default_onnx = str(models_dir / "pipe.onnx")

        self.declare_parameter("image_topic", "/rov/camera/image_raw")
        self.declare_parameter("depth_topic", "/rov/camera/depth/image_raw")
        self.declare_parameter("mode_topic", "/rov/system/mode")
        self.declare_parameter("model_path", default_ncnn)
        self.declare_parameter("fallback_onnx_path", default_onnx)
        self.declare_parameter("imgsz", 320)
        self.declare_parameter("threads", 4)
        self.declare_parameter("conf_leak", 0.50)
        self.declare_parameter("conf_crack", 0.30)
        self.declare_parameter("conf_pipe", 0.40)
        self.declare_parameter("iou", 0.50)
        self.declare_parameter("pipe_detect_mode", "auto")
        self.declare_parameter("use_refine", True)
        self.declare_parameter("use_marks", True)
        self.declare_parameter("use_pipe_gate", True)
        self.declare_parameter("persist", 2)
        self.declare_parameter("min_area", 0.002)
        self.declare_parameter("max_area", 0.60)
        self.declare_parameter("min_dist", 0.10)
        self.declare_parameter("max_dist", 2.0)
        self.declare_parameter("require_depth", False)
        self.declare_parameter("publish_annotated", True)
        self.declare_parameter("horizontal_fov_deg", 60.0)
        self.declare_parameter("default_defect_range_m", 1.0)
        self.declare_parameter("pipe_color_cfg", "")

        cfg = DetectorConfig(
            model_path=self.get_parameter("model_path").value,
            fallback_onnx_path=self.get_parameter("fallback_onnx_path").value,
            imgsz=int(self.get_parameter("imgsz").value),
            threads=int(self.get_parameter("threads").value),
            conf_leak=float(self.get_parameter("conf_leak").value),
            conf_crack=float(self.get_parameter("conf_crack").value),
            conf_pipe=float(self.get_parameter("conf_pipe").value),
            iou=float(self.get_parameter("iou").value),
            pipe_detect_mode=str(self.get_parameter("pipe_detect_mode").value),
            use_refine=bool(self.get_parameter("use_refine").value),
            use_marks=bool(self.get_parameter("use_marks").value),
            use_pipe_gate=bool(self.get_parameter("use_pipe_gate").value),
            persist=int(self.get_parameter("persist").value),
            min_area=float(self.get_parameter("min_area").value),
            max_area=float(self.get_parameter("max_area").value),
            min_dist=float(self.get_parameter("min_dist").value),
            max_dist=float(self.get_parameter("max_dist").value),
            require_depth=bool(self.get_parameter("require_depth").value),
            pipe_color_cfg=self.get_parameter("pipe_color_cfg").value or None,
        )

        self.publish_annotated = bool(self.get_parameter("publish_annotated").value)
        self.hfov_rad = math.radians(float(self.get_parameter("horizontal_fov_deg").value))
        self.default_range_m = float(self.get_parameter("default_defect_range_m").value)

        self.detector = PipeDefectDetector(cfg)
        self.latest_depth = None
        self.system_mode = "ACTIVE"
        self._frame_count = 0
        self._t0 = time.monotonic()
        self._fps = 0.0

        # BEST_EFFORT + depth=1 receives from both RELIABLE (Gazebo) and BEST_EFFORT (RealSense)
        # camera publishers while always keeping the newest frame with zero queue lag.
        cam_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
        )

        image_topic = str(self.get_parameter("image_topic").value)
        depth_topic = str(self.get_parameter("depth_topic").value)
        mode_topic = str(self.get_parameter("mode_topic").value)

        self.image_sub = self.create_subscription(Image, image_topic, self._on_image, cam_qos)
        if depth_topic:
            self.depth_sub = self.create_subscription(Image, depth_topic, self._on_depth, cam_qos)
        if mode_topic:
            self.mode_sub = self.create_subscription(String, mode_topic, self._on_mode, 10)

        self.status_pub = self.create_publisher(String, "/rov/vision/status", 10)
        self.dets_pub = self.create_publisher(String, "/rov/vision/detections", 10)
        self.offset_pub = self.create_publisher(PointStamped, "/rov/vision/pipe_offset", 10)
        self.obstacles_pub = self.create_publisher(PoseArray, "/rov/vision/obstacles", 10)
        self.annotated_pub = (
            self.create_publisher(Image, "/rov/vision/annotated_image", 10)
            if self.publish_annotated
            else None
        )

        self.get_logger().info(
            f"rov_vision_node ready | backend={self.detector.model.backend_name} "
            f"model={self.detector.model_path} classes={self.detector.names} "
            f"pipe_mode={self.detector.pipe_mode} image_topic={image_topic}"
        )

    def _on_mode(self, msg: String):
        self.system_mode = msg.data

    def _on_depth(self, msg: Image):
        depth_m = ros_depth_to_meters(msg)
        if depth_m is not None:
            self.latest_depth = depth_m

    def _on_image(self, msg: Image):
        try:
            bgr = ros_image_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return

        self._frame_count += 1
        if self._frame_count % 10 == 0:
            now = time.monotonic()
            dt = max(1e-3, now - self._t0)
            self._fps = 10.0 / dt
            self._t0 = now

        res = self.detector.process(
            bgr,
            depth_m=self.latest_depth,
            annotate=self.publish_annotated,
            fps=self._fps,
        )

        # 1. Pipe status ("DEFECT" | "NORMAL" | "NO_PIPE")
        status_msg = String()
        status_msg.data = res.status
        self.status_pub.publish(status_msg)

        # 2. Structured detections JSON
        payload = {
            "timestamp_sec": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            "frame_id": msg.header.frame_id or "camera_mount",
            "system_mode": self.system_mode,
            "status": res.status,
            "fps": round(self._fps, 2),
            "rejected": res.rejected,
            "pipes": [asdict(p) for p in res.pipes],
            "defects": [asdict(d) for d in res.defects],
        }
        det_msg = String()
        det_msg.data = json.dumps(payload)
        self.dets_pub.publish(det_msg)

        # 3. Normalized pipe centre offset for visual servoing / control
        offset_msg = PointStamped()
        offset_msg.header = msg.header
        if res.pipes:
            primary = max(res.pipes, key=lambda p: (p.x2 - p.x1) * (p.y2 - p.y1))
            offset_msg.point.x = float(primary.x_err)
            offset_msg.point.y = float(primary.y_err)
            offset_msg.point.z = 1.0
        else:
            offset_msg.point.x = 0.0
            offset_msg.point.y = 0.0
            offset_msg.point.z = 0.0
        self.offset_pub.publish(offset_msg)

        # 4. Obstacles / defect positions in camera_mount frame (+X forward, +Y left, +Z up)
        obs_msg = PoseArray()
        obs_msg.header = msg.header
        if not obs_msg.header.frame_id:
            obs_msg.header.frame_id = "camera_mount"
        half_fov = self.hfov_rad / 2.0
        for d in res.defects:
            r = d.distance_m if d.distance_m is not None else self.default_range_m
            bearing = -d.x_err * half_fov  # +x_err is right in image -> -Y in camera_mount
            elev = -d.y_err * (half_fov * 0.75)
            pose = Pose()
            pose.position.x = float(r * math.cos(bearing) * math.cos(elev))
            pose.position.y = float(r * math.sin(bearing) * math.cos(elev))
            pose.position.z = float(r * math.sin(elev))
            pose.orientation.w = 1.0
            obs_msg.poses.append(pose)
        self.obstacles_pub.publish(obs_msg)

        # 5. Annotated image for RViz / monitoring
        if self.annotated_pub is not None and res.annotated is not None:
            self.annotated_pub.publish(bgr_to_ros_image(res.annotated, msg.header, Image))


def main(args=None):
    rclpy.init(args=args)
    node = RovVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
