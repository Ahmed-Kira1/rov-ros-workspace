"""Convert absolute pressure to an odom-frame vertical position and its variance."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import FluidPressure

from rov_localization.pressure import depth_m, depth_variance, vertical_position


class DepthCalibration(Node):

    def __init__(self, **kwargs):
        super().__init__('depth_calibration', **kwargs)
        self.declare_parameter('p_atm', 101325.0)
        self.declare_parameter('rho', 1000.0)
        self.declare_parameter('gravity', 9.80665)
        self.declare_parameter('scale', 1.0)
        self.declare_parameter('bias', 0.0)
        self.declare_parameter('surface_z', 0.0)
        self.declare_parameter('frame_id', 'odom')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/rov/sensors/depth_pose', 10)
        self.create_subscription(FluidPressure, '/rov/sensors/pressure', self.on_pressure, 10)

    def on_pressure(self, message):
        if not math.isfinite(message.fluid_pressure):
            return
        args = (self.get_parameter('p_atm').value, self.get_parameter('rho').value,
                self.get_parameter('gravity').value, self.get_parameter('scale').value,
                self.get_parameter('bias').value)
        try:
            depth = depth_m(message.fluid_pressure, *args)
            variance = depth_variance(message.variance, args[1], args[2], args[3])
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = message.header.stamp
        pose.header.frame_id = self.get_parameter('frame_id').value
        pose.pose.pose.position.z = vertical_position(depth, self.get_parameter('surface_z').value)
        pose.pose.pose.orientation.w = 1.0
        covariance = [0.0] * 36
        for index in (0, 7, 21, 28, 35):
            covariance[index] = 1.0e6
        covariance[14] = variance if message.variance > 0.0 else 0.05
        pose.pose.covariance = covariance
        self.pub.publish(pose)


def main():
    rclpy.init()
    node = DepthCalibration()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
