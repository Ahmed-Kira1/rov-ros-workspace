"""Forward a magnetic field only while it passes the magnitude and inclination checks."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import String

from rov_localization.magnetic import MagneticMonitor


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class MagneticGate(Node):

    def __init__(self, **kwargs):
        super().__init__('magnetic_gate', **kwargs)
        self.declare_parameter('expected_field', [0.0, 50e-6, 0.0])
        self.declare_parameter('magnitude_tolerance', 0.10)
        self.declare_parameter('inclination_tolerance_deg', 10.0)
        self.declare_parameter('reject_after', 0.20)
        self.declare_parameter('recover_after', 0.50)
        self.declare_parameter('gravity', 9.80665)
        field = self.get_parameter('expected_field').value
        self.monitor = MagneticMonitor(
            field,
            magnitude_tolerance=self.get_parameter('magnitude_tolerance').value,
            inclination_tolerance=math.radians(
                self.get_parameter('inclination_tolerance_deg').value),
            reject_after=self.get_parameter('reject_after').value,
            recover_after=self.get_parameter('recover_after').value,
            g=self.get_parameter('gravity').value)
        self.specific_force = (0.0, 0.0, self.get_parameter('gravity').value)
        self.pub = self.create_publisher(
            MagneticField, '/rov/sensors/magnetic_field', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/rov/sensors/magnetic_gate', 10)
        self.create_subscription(Imu, '/rov/sensors/imu_raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(
            MagneticField, '/rov/sensors/magnetic_field_raw', self.on_mag, qos_profile_sensor_data)
        self.create_timer(0.05, self.on_timer)
        self._publish_status()

    def on_imu(self, message):
        accel = message.linear_acceleration
        self.specific_force = (accel.x, accel.y, accel.z)

    def on_mag(self, message):
        field = message.magnetic_field
        status, forward = self.monitor.update(
            _seconds(message.header.stamp), (field.x, field.y, field.z), self.specific_force)
        if forward:
            self.pub.publish(message)
        self._publish_status(status)

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        self._publish_status(self.monitor.timeout(now))

    def _publish_status(self, status=None):
        self.status_pub.publish(String(data=status or self.monitor.status))


def main():
    rclpy.init()
    node = MagneticGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
