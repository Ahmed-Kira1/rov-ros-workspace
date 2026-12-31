"""ROS 2 Closed-Loop PID Pipe-Following Controller Node.

Closes the Vision -> PID Control -> Arduino Mega 4x BTS7960 Thrusters loop natively in ROS 2:
  Subscribes:
    /rov/vision/pipe_offset (geometry_msgs/PointStamped)  x=x_err (-1..1), z=1.0 if visible
    /rov/mega/depth_cm      (std_msgs/Float32)            depth from Arduino Mega [cm]
    /rov/mega/leak          (std_msgs/Bool)               leak sensor safety override
    /rov/pid_enable         (std_msgs/Bool)               enable/disable closed-loop PID
  Publishes:
    /rov/cmd_wrench         (geometry_msgs/Wrench)        body FLU wrench -> rov_mega_bridge_node
    /rov/pid/debug          (std_msgs/String, JSON)       live error & PID terms for monitoring
"""
import json
import math
import time
from typing import Dict, Optional, Tuple

try:
    from rov_control.pid import PID
except ImportError:
    class PID:
        """Discrete PID with output saturation and clamping anti-windup (matches rov_control.pid.PID)."""

        def __init__(self, kp, ki, kd, output_limit, integral_limit, anti_windup=True):
            self.kp = float(kp)
            self.ki = float(ki)
            self.kd = float(kd)
            self.output_limit = float(output_limit)
            self.integral_limit = float(integral_limit)
            self.anti_windup = bool(anti_windup)
            self.integral = 0.0
            self.p = self.d = self.output = 0.0
            self.saturated = False

        def reset(self, integral=0.0):
            self.integral = max(-self.integral_limit, min(self.integral_limit, float(integral)))
            self.p = self.d = self.output = 0.0
            self.saturated = False

        def update(self, error, error_rate, dt, feedforward=0.0):
            self.p = self.kp * error
            self.d = self.kd * error_rate
            if dt > 0.0:
                unsat = self.p + self.integral + self.d + feedforward
                winding = abs(unsat) > self.output_limit and error * unsat > 0.0
                if not (self.anti_windup and winding):
                    self.integral += self.ki * error * dt
                if self.anti_windup:
                    self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))
            unsat = self.p + self.integral + self.d + feedforward
            self.output = max(-self.output_limit, min(self.output_limit, unsat))
            self.saturated = self.output != unsat
            return self.output


class PidPipeController:
    """Pure-Python closed-loop PID controller (testable without ROS runtime)."""

    def __init__(
        self,
        cruise_force_x: float = 6.0,
        search_force_x: float = 3.0,
        depth_hold: bool = False,
        yaw_kp: float = 1.6,
        yaw_ki: float = 0.2,
        yaw_kd: float = 0.4,
        depth_kp: float = 0.4,
        depth_ki: float = 0.05,
        depth_kd: float = 0.15,
    ):
        self.cruise_force_x = float(cruise_force_x)
        self.search_force_x = float(search_force_x)
        self.depth_hold = bool(depth_hold)
        self.yaw_pid = PID(yaw_kp, yaw_ki, yaw_kd, output_limit=3.0, integral_limit=0.8, anti_windup=True)
        self.depth_pid = PID(depth_kp, depth_ki, depth_kd, output_limit=20.0, integral_limit=5.0, anti_windup=True)

        self.enabled = False
        self.leak = False
        self.state = "DISABLED"
        self.target_depth_cm: Optional[float] = None
        self._prev_x_err = 0.0
        self._prev_d_err = 0.0
        self._last_t: Optional[float] = None
        self._last_pipe_seen: Optional[float] = None
        self._follow_start: Optional[float] = None

    def set_enabled(self, on: bool, current_depth_cm: Optional[float] = None):
        self.enabled = bool(on) and not self.leak
        self.yaw_pid.reset()
        self.depth_pid.reset()
        self._last_t = None
        self._follow_start = None
        self._last_pipe_seen = None
        if self.enabled:
            self.state = "SEARCH"
            self.target_depth_cm = current_depth_cm
        else:
            self.state = "DISABLED"

    def step(
        self,
        pipe_x_err: Optional[float],
        depth_cm: Optional[float],
        now: Optional[float] = None,
    ) -> Tuple[float, float, float, Dict]:
        """Compute body FLU wrench (force_x, force_z, torque_z) + debug dict."""
        now = time.time() if now is None else now
        if self.leak or not self.enabled:
            self.state = "LEAK_STOP" if self.leak else "DISABLED"
            return 0.0, 0.0, 0.0, {"state": self.state, "x_err": pipe_x_err, "yaw_out": 0.0, "depth_out": 0.0}

        dt = 0.0 if self._last_t is None else min(0.2, max(0.0, now - self._last_t))
        self._last_t = now

        # Depth PID (optional; positive error = too deep -> +force_z upward)
        force_z = 0.0
        d_err = 0.0
        if self.depth_hold and depth_cm is not None:
            if self.target_depth_cm is None:
                self.target_depth_cm = depth_cm
                self._prev_d_err = 0.0
            d_err = float(depth_cm - self.target_depth_cm)
            d_rate = (d_err - self._prev_d_err) / dt if dt > 1e-4 else 0.0
            self._prev_d_err = d_err
            force_z = self.depth_pid.update(d_err, d_rate, dt)

        # Yaw PID on pipe horizontal offset:
        # pipe_x_err > 0 (pipe to right) -> need clockwise yaw (-torque_z in FLU)
        torque_z = 0.0
        if pipe_x_err is not None and math.isfinite(pipe_x_err):
            self._last_pipe_seen = now
            if self.state != "FOLLOW":
                self.state = "FOLLOW"
                self._follow_start = now
                self.yaw_pid.reset()
                self._prev_x_err = float(pipe_x_err)
            x_err = float(pipe_x_err)
            x_rate = (x_err - self._prev_x_err) / dt if dt > 1e-4 else 0.0
            self._prev_x_err = x_err
            torque_z = -self.yaw_pid.update(x_err, x_rate, dt)
            force_x = self.cruise_force_x
        elif self.state == "FOLLOW":
            lost_for = now - (self._last_pipe_seen or now)
            followed_for = now - (self._follow_start or now)
            if lost_for > 3.0 and followed_for >= 2.0:
                self.state = "LOST_STOP"
                self.enabled = False
                self.yaw_pid.reset()
                force_x = 0.0
            else:
                force_x = self.search_force_x
        else:
            self.state = "SEARCH"
            force_x = self.search_force_x

        dbg = {
            "state": self.state,
            "x_err": pipe_x_err,
            "depth_err_cm": round(d_err, 2),
            "force_x": round(force_x, 3),
            "force_z": round(force_z, 3),
            "torque_z": round(torque_z, 3),
            "yaw_p": round(self.yaw_pid.p, 3),
            "yaw_i": round(self.yaw_pid.integral, 3),
            "yaw_d": round(self.yaw_pid.d, 3),
        }
        return force_x, force_z, torque_z, dbg


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PointStamped, Wrench
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32, String

    class RovPidPipeNode(Node):
        def __init__(self):
            super().__init__("rov_pid_pipe_node")
            self.declare_parameter("rate_hz", 10.0)
            self.declare_parameter("autostart", False)
            self.declare_parameter("depth_hold", False)
            self.declare_parameter("cruise_force_x", 6.0)
            self.declare_parameter("yaw_kp", 1.6)
            self.declare_parameter("yaw_ki", 0.2)
            self.declare_parameter("yaw_kd", 0.4)

            self.ctrl = PidPipeController(
                cruise_force_x=float(self.get_parameter("cruise_force_x").value),
                depth_hold=bool(self.get_parameter("depth_hold").value),
                yaw_kp=float(self.get_parameter("yaw_kp").value),
                yaw_ki=float(self.get_parameter("yaw_ki").value),
                yaw_kd=float(self.get_parameter("yaw_kd").value),
            )
            self.pipe_x_err: Optional[float] = None
            self.depth_cm: Optional[float] = None
            if bool(self.get_parameter("autostart").value):
                self.ctrl.set_enabled(True)

            self.pub_wrench = self.create_publisher(Wrench, "/rov/cmd_wrench", 10)
            self.pub_dbg = self.create_publisher(String, "/rov/pid/debug", 10)

            self.create_subscription(PointStamped, "/rov/vision/pipe_offset", self._on_pipe, 10)
            self.create_subscription(Float32, "/rov/mega/depth_cm", self._on_depth, 10)
            self.create_subscription(Bool, "/rov/mega/leak", self._on_leak, 10)
            self.create_subscription(Bool, "/rov/pid_enable", self._on_enable, 10)

            hz = max(1.0, float(self.get_parameter("rate_hz").value))
            self.create_timer(1.0 / hz, self._tick)
            self.get_logger().info("ROV ROS 2 PID Pipe Controller ready (enable via /rov/pid_enable)")

        def _on_pipe(self, msg: PointStamped):
            self.pipe_x_err = float(msg.point.x) if msg.point.z > 0.5 else None

        def _on_depth(self, msg: Float32):
            self.depth_cm = float(msg.data)

        def _on_leak(self, msg: Bool):
            self.ctrl.leak = bool(msg.data)
            if self.ctrl.leak:
                self.ctrl.set_enabled(False)

        def _on_enable(self, msg: Bool):
            self.ctrl.set_enabled(bool(msg.data), self.depth_cm)
            self.get_logger().info(f"ROS 2 PID Pipe Control -> {'ENABLED' if self.ctrl.enabled else 'DISABLED'}")

        def _tick(self):
            fx, fz, tz, dbg = self.ctrl.step(self.pipe_x_err, self.depth_cm)
            if self.ctrl.enabled or dbg["state"] in ("LEAK_STOP", "LOST_STOP"):
                w = Wrench()
                w.force.x = float(fx)
                w.force.z = float(fz)
                w.torque.z = float(tz)
                self.pub_wrench.publish(w)
            s = String()
            s.data = json.dumps(dbg)
            self.pub_dbg.publish(s)

    rclpy.init(args=args)
    node = RovPidPipeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        w = Wrench()
        node.pub_wrench.publish(w)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
