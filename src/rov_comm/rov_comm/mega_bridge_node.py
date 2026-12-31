"""ROS 2 hardware bridge node: ROS 2 (rov_control / rov_vision) <-> Raspberry Pi <-> Arduino Mega.

Connects to the Raspberry Pi PipeSonar server (`http://10.10.10.1` over Ethernet or
`http://10.42.0.1` over PipeROV Wi-Fi) so ROS 2 nodes can read live Arduino Mega sensors
and send thruster commands without requiring ROS 2 to be installed on the Pi.

Publishes:
  /rov/mega/telemetry  (std_msgs/String)   - raw JSON from Pi /api/status ["rov"]
  /rov/mega/depth_cm   (std_msgs/Float32)  - depth estimate [cm]
  /rov/mega/leak       (std_msgs/Bool)     - leak sensor state
  /rov/mega/imu        (sensor_msgs/Imu)   - orientation from MPU-9250/6500 (roll/pitch)

Subscribes:
  /rov/cmd_wrench         (geometry_msgs/Wrench)      - body FLU wrench from rov_control
  /rov/thruster_cmd       (std_msgs/Int16MultiArray)  - direct [m0, m1, m2, m3] in -100..100
  /rov/auto_follow        (std_msgs/Bool)             - toggle Pi PID auto pipe-following
  /rov/led_pwm            (std_msgs/UInt8)            - LED brightness (0..255)
  /rov/emergency_floatie  (std_msgs/Bool)             - True=trigger EMG, False=reset EMG
"""
import json
import math
import urllib.error
import urllib.request
from typing import Dict, List, Optional, Tuple

DEFAULT_PI_URLS = ("http://10.10.10.1", "http://10.42.0.1")


def clamp_motor(val: float) -> int:
    return max(-100, min(100, int(round(val))))


def wrench_to_motors(
    force_x: float,
    force_z: float,
    torque_z: float,
    torque_x: float = 0.0,
    max_force_x: float = 20.0,
    max_force_z: float = 40.0,
    max_torque_z: float = 3.0,
    max_torque_x: float = 3.0,
) -> List[int]:
    """Convert body FLU Wrench (from rov_control / rov_pid_pipe_node) into 4x BTS7960 commands [-100..100].

    Thruster order matches rov_mega.ino:
      [0] Left Surge, [1] Right Surge, [2] Front-Left Heave, [3] Front-Right Heave
    FLU convention: +force_x = forward, +force_z = up, +torque_z = yaw left (CCW), +torque_x = roll right.
    """
    surge = (force_x / max(1e-6, max_force_x)) * 100.0
    heave = (force_z / max(1e-6, max_force_z)) * 100.0
    yaw_ccw = (torque_z / max(1e-6, max_torque_z)) * 100.0
    roll_cmd = (torque_x / max(1e-6, max_torque_x)) * 100.0

    left_surge = clamp_motor(surge - yaw_ccw)
    right_surge = clamp_motor(surge + yaw_ccw)
    fl_heave = clamp_motor(heave + roll_cmd)
    fr_heave = clamp_motor(heave - roll_cmd)
    return [left_surge, right_surge, fl_heave, fr_heave]


def roll_pitch_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float = 0.0) -> Tuple[float, float, float, float]:
    """Convert Euler angles (deg) to quaternion (x, y, z, w)."""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (qx, qy, qz, qw)


def parse_rov_status(status_json: Dict) -> Optional[Dict]:
    """Extract normalized ROV telemetry dict from Pi /api/status response."""
    rov = status_json.get("rov")
    if not isinstance(rov, dict):
        return None
    tel = rov.get("tel") or {}
    return {
        "connected": bool(rov.get("connected", False)),
        "port": rov.get("port"),
        "mode": rov.get("mode", "MANUAL"),
        "auto_state": rov.get("auto_state", "IDLE"),
        "motors": list(rov.get("motors") or [0, 0, 0, 0]),
        "depth_cm": float(tel.get("depth_cm", 0.0)),
        "pressure_raw": int(tel.get("pressure_raw", 0)),
        "temp_water_raw": int(tel.get("temp_water_raw", 0)),
        "temp_inner_raw": int(tel.get("temp_inner_raw", 0)),
        "current_is0": int(tel.get("current_is0", 0)),
        "leak": bool(tel.get("leak", False)),
        "floatie_state": int(tel.get("floatie_state", 0)),
        "imu_ok": bool(tel.get("imu_ok", False)),
        "roll_deg": float(tel.get("roll_deg", 0.0)),
        "pitch_deg": float(tel.get("pitch_deg", 0.0)),
        "pid": rov.get("pid") or {},
    }


def main(args=None):
    import rclpy
    from geometry_msgs.msg import Wrench
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool, Float32, Int16MultiArray, String, UInt8

    class RovMegaBridgeNode(Node):
        def __init__(self):
            super().__init__("rov_mega_bridge_node")
            self.declare_parameter("pi_url", "http://10.10.10.1")
            self.declare_parameter("poll_hz", 10.0)
            self.declare_parameter("timeout_sec", 0.5)
            self.declare_parameter("max_force_x", 20.0)
            self.declare_parameter("max_force_z", 40.0)
            self.declare_parameter("max_torque_z", 3.0)

            self.pi_url = str(self.get_parameter("pi_url").value).rstrip("/")
            self.timeout = float(self.get_parameter("timeout_sec").value)
            poll_hz = max(1.0, float(self.get_parameter("poll_hz").value))

            self.pub_tel = self.create_publisher(String, "/rov/mega/telemetry", 10)
            self.pub_depth = self.create_publisher(Float32, "/rov/mega/depth_cm", 10)
            self.pub_leak = self.create_publisher(Bool, "/rov/mega/leak", 10)
            self.pub_imu = self.create_publisher(Imu, "/rov/mega/imu", 10)

            self.create_subscription(Wrench, "/rov/cmd_wrench", self._on_wrench, 10)
            self.create_subscription(Int16MultiArray, "/rov/thruster_cmd", self._on_thrusters, 10)
            self.create_subscription(Bool, "/rov/auto_follow", self._on_auto, 10)
            self.create_subscription(UInt8, "/rov/led_pwm", self._on_led, 10)
            self.create_subscription(Bool, "/rov/emergency_floatie", self._on_emg, 10)

            self.create_timer(1.0 / poll_hz, self._poll_pi)
            self.get_logger().info(f"ROV Mega ROS 2 Bridge started -> {self.pi_url}")

        def _http_get(self, path: str) -> Optional[Dict]:
            url = f"{self.pi_url}{path}"
            try:
                with urllib.request.urlopen(url, timeout=self.timeout) as resp:
                    return json.loads(resp.read().decode("utf-8", errors="ignore"))
            except Exception:
                return None

        def _poll_pi(self):
            raw = self._http_get("/api/status")
            if not raw:
                return
            rov = parse_rov_status(raw)
            if not rov:
                return

            msg_tel = String()
            msg_tel.data = json.dumps(rov)
            self.pub_tel.publish(msg_tel)

            msg_d = Float32()
            msg_d.data = rov["depth_cm"]
            self.pub_depth.publish(msg_d)

            msg_l = Bool()
            msg_l.data = rov["leak"]
            self.pub_leak.publish(msg_l)

            if rov["imu_ok"]:
                imu = Imu()
                imu.header.stamp = self.get_clock().now().to_msg()
                imu.header.frame_id = "base_link"
                qx, qy, qz, qw = roll_pitch_to_quat(rov["roll_deg"], rov["pitch_deg"])
                imu.orientation.x = qx
                imu.orientation.y = qy
                imu.orientation.z = qz
                imu.orientation.w = qw
                self.pub_imu.publish(imu)

        def _on_wrench(self, msg: Wrench):
            m = wrench_to_motors(
                msg.force.x,
                msg.force.z,
                msg.torque.z,
                torque_x=msg.torque.x,
                max_force_x=float(self.get_parameter("max_force_x").value),
                max_force_z=float(self.get_parameter("max_force_z").value),
                max_torque_z=float(self.get_parameter("max_torque_z").value),
            )
            self._http_get(f"/api/rov/cmd?m0={m[0]}&m1={m[1]}&m2={m[2]}&m3={m[3]}")

        def _on_thrusters(self, msg: Int16MultiArray):
            if len(msg.data) >= 4:
                m = [clamp_motor(v) for v in msg.data[:4]]
                self._http_get(f"/api/rov/cmd?m0={m[0]}&m1={m[1]}&m2={m[2]}&m3={m[3]}")

        def _on_auto(self, msg: Bool):
            self._http_get(f"/api/rov/cmd?auto={1 if msg.data else 0}")

        def _on_led(self, msg: UInt8):
            self._http_get(f"/api/rov/cmd?led={int(msg.data)}")

        def _on_emg(self, msg: Bool):
            self._http_get("/api/rov/cmd?emg=1" if msg.data else "/api/rov/cmd?rst_emg=1")

    rclpy.init(args=args)
    node = RovMegaBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._http_get("/api/rov/cmd?stop=1")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
