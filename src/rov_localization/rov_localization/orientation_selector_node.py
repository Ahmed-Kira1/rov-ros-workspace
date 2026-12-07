"""Publish one IMU orientation for the EKF from the two Madgwick outputs.

The 6-axis filter is the continuous source. A fresh, accepted 9-axis yaw is used
only after it has stayed consistent with that gyro yaw, or by slewing toward it.
This node does not change Madgwick's use_mag parameter and does not read ground truth.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from rov_localization.frames import quat_to_rpy
from rov_localization.orientation_select import (
    YawRecovery, nine_axis_is_fresh, orientation_covariance, replace_yaw)


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _xyzw(orientation):
    return (orientation.x, orientation.y, orientation.z, orientation.w)


class OrientationSelector(Node):

    def __init__(self):
        super().__init__('orientation_selector')
        self.declare_parameter('nine_axis_timeout', 0.05)
        self.declare_parameter('yaw_agree', 0.08)
        self.declare_parameter('yaw_stable_time', 0.50)
        self.declare_parameter('yaw_settled_rate', 0.05)
        self.declare_parameter('yaw_correction_rate', 0.10)
        self.recovery = YawRecovery(
            agree=self.get_parameter('yaw_agree').value,
            stable_time=self.get_parameter('yaw_stable_time').value,
            settled_rate=self.get_parameter('yaw_settled_rate').value,
            correction_rate=self.get_parameter('yaw_correction_rate').value)
        self.latest_6 = None
        self.latest_9 = None
        self.magnetometer_accepted = False
        self.pub = self.create_publisher(Imu, '/rov/sensors/imu_orientation', 10)
        self.create_subscription(Imu, '/rov/sensors/imu_6axis', self.on_six, 20)
        self.create_subscription(Imu, '/rov/sensors/imu_9axis', self.on_nine, 20)
        self.create_subscription(String, '/rov/sensors/magnetic_gate', self.on_gate, 10)

    def on_gate(self, message):
        self.magnetometer_accepted = message.data == 'ACCEPTED'

    def on_nine(self, message):
        self.latest_9 = message

    def on_six(self, message):
        self.latest_6 = message
        self._publish(message)

    def _publish(self, six):
        try:
            yaw6 = quat_to_rpy(*_xyzw(six.orientation))[2]
        except ValueError:
            return
        yaw9 = None
        nine_fresh = False
        limit = float(self.get_parameter('nine_axis_timeout').value)
        nine = self.latest_9
        six_stamp = _seconds(six.header.stamp)
        if nine is not None and nine_axis_is_fresh(
                six_stamp, _seconds(nine.header.stamp), limit):
            try:
                yaw9 = quat_to_rpy(*_xyzw(nine.orientation))[2]
                nine_fresh = True
            except ValueError:
                nine_fresh = False
        yaw, yaw_std, _mode = self.recovery.update(
            six_stamp, yaw6, yaw9, nine_fresh, self.magnetometer_accepted)
        try:
            quaternion = replace_yaw(_xyzw(six.orientation), yaw)
        except ValueError:
            return
        out = Imu()
        out.header = six.header
        out.angular_velocity = six.angular_velocity
        out.linear_acceleration = six.linear_acceleration
        out.angular_velocity_covariance = six.angular_velocity_covariance
        out.linear_acceleration_covariance = six.linear_acceleration_covariance
        out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = quaternion
        out.orientation_covariance = orientation_covariance(yaw_std)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = OrientationSelector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
