#!/usr/bin/env python3
"""Print vehicle state once per simulated period, for checks and debugging.

Usage: ros2 run inspection_sim odom_logger.py [duration_s] [period_s] [model_name]

Columns: sim time, world position, roll/pitch/yaw, body-frame velocity,
ground-truth yaw rate, IMU yaw rate and IMU vertical specific force.
"""

import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def quat_to_rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class OdomLogger(Node):
    def __init__(self, duration, period, model):
        super().__init__('odom_logger')
        self.duration = duration
        self.period = period
        self.start = None
        self.next_print = 0.0
        self.done = False
        self.imu = None
        self.create_subscription(Odometry, f'/{model}/odometry/ground_truth', self.on_odom, 10)
        self.create_subscription(Imu, f'/{model}/imu', self.on_imu, 10)

    def on_imu(self, msg):
        self.imu = msg

    def on_odom(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start is None:
            self.start = t
        rel = t - self.start
        if rel + 1e-9 >= self.next_print:
            p = msg.pose.pose.position
            r, pi, y = quat_to_rpy(msg.pose.pose.orientation)
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            imu = (f'imu_wz={self.imu.angular_velocity.z:7.4f} imu_az={self.imu.linear_acceleration.z:6.3f}'
                   if self.imu else 'imu=none')
            print(f't={t:8.2f} x={p.x:7.3f} y={p.y:7.3f} z={p.z:7.3f} '
                  f'roll={r:7.4f} pitch={pi:7.4f} yaw={y:7.4f} '
                  f'u={v.x:7.4f} v={v.y:7.4f} w={v.z:7.4f} wz={w.z:7.4f} {imu}', flush=True)
            self.next_print += self.period
        if rel >= self.duration:
            self.done = True


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    period = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
    model = sys.argv[3] if len(sys.argv) > 3 else 'rov'
    rclpy.init()
    node = OdomLogger(duration, period, model)
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
