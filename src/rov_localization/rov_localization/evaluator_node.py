"""Score the estimate against ground truth. This node publishes errors only."""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

from rov_localization.evaluation import (
    ERROR_FIELDS, HorizontalDrift, attitude_errors, depth_error, error_row)


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _xyzw(orientation):
    return (orientation.x, orientation.y, orientation.z, orientation.w)


class LocalizationEvaluator(Node):

    def __init__(self):
        super().__init__('localization_evaluator')
        self.declare_parameter('surface_z', 0.0)
        self.declare_parameter('ground_truth_topic', '/rov/odometry/ground_truth')
        self.truth = None
        self.drift = HorizontalDrift()
        self.pub = self.create_publisher(Float64MultiArray, '/rov/localization/error', 10)
        self.create_subscription(
            Odometry, self.get_parameter('ground_truth_topic').value, self.on_truth, 20)
        self.create_subscription(Odometry, '/rov/localization/odometry', self.on_estimate, 20)

    def on_truth(self, message):
        self.truth = message

    def on_estimate(self, message):
        if self.truth is None:
            return
        surface = self.get_parameter('surface_z').value
        estimate = message.pose.pose
        truth = self.truth.pose.pose
        try:
            roll, pitch, yaw = attitude_errors(_xyzw(estimate.orientation), _xyzw(truth.orientation))
        except ValueError:
            return
        horizontal = self.drift.update(
            (estimate.position.x, estimate.position.y), (truth.position.x, truth.position.y))
        values = error_row(
            depth_error(estimate.position.z, truth.position.z, surface),
            roll, pitch, yaw, horizontal,
            _seconds(message.header.stamp), _seconds(self.truth.header.stamp))
        out = Float64MultiArray(data=values)
        out.layout.dim = [MultiArrayDimension(
            label=','.join(ERROR_FIELDS), size=len(ERROR_FIELDS), stride=len(ERROR_FIELDS))]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LocalizationEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
