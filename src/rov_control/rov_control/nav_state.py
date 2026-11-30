"""Navigation state: the one place where the follower interprets /<name>/state.

Convention of /<name>/state (nav_msgs/Odometry), shared by every state source
(ground_truth_state today, a sensor-based estimator later):
  header.frame_id   frame of the pose; must equal the route frame_id
  pose              position and orientation of base_link in that frame (z up, ENU yaw)
  twist             body frame (FLU): linear.x = surge speed u, angular.z = yaw rate r
"""

import math
from dataclasses import dataclass

from rov_control.geometry import quat_to_rpy, yaw_rate


@dataclass
class NavState:
    stamp: float     # [s]
    frame_id: str
    x: float
    y: float
    z: float         # world, up [m]
    roll: float
    pitch: float
    yaw: float       # ENU yaw [rad]
    u: float         # body forward speed [m/s]
    v: float         # body left speed [m/s]
    w: float         # body up speed [m/s]
    yaw_rate: float  # Euler yaw rate [rad/s]

    @classmethod
    def from_odometry(cls, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return cls(stamp, msg.header.frame_id, p.x, p.y, p.z, roll, pitch, yaw,
                   lin.x, lin.y, lin.z, yaw_rate(roll, pitch, ang.y, ang.z))

    def is_finite(self):
        values = (self.x, self.y, self.z, self.roll, self.pitch, self.yaw,
                  self.u, self.v, self.w, self.yaw_rate)
        return all(math.isfinite(v) for v in values)
