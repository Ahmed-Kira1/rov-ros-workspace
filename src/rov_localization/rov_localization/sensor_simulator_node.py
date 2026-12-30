"""Publish noisy IMU, magnetometer, and pressure messages from ground-truth odometry.

This node and the evaluator are the only localization nodes that subscribe to ground truth. The quaternion
in the raw IMU is marked invalid so it cannot be used as an orientation measurement.
"""

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu, MagneticField

from rov_localization.imu_model import SensorSynthesizer


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _vector3(values):
    message = Vector3()
    message.x, message.y, message.z = (float(v) for v in values)
    return message


class SensorSimulator(Node):

    def __init__(self, **kwargs):
        super().__init__('sensor_simulator', **kwargs)
        self.declare_parameter('ground_truth_topic', '/rov/odometry/ground_truth')
        self.declare_parameter('twist_frame', 'world')
        self.declare_parameter('surface_z', 0.0)
        self.declare_parameter('rho', 1000.0)
        self.declare_parameter('gravity', 9.80665)
        self.declare_parameter('p_atm', 101325.0)
        self.declare_parameter('pressure_scale', 1.0)
        self.declare_parameter('pressure_bias', 0.0)
        self.declare_parameter('pressure_noise', 200.0)
        self.declare_parameter('gyro_noise', 0.0)
        self.declare_parameter('accel_noise', 0.0)
        self.declare_parameter('mag_noise', 0.0)
        self.declare_parameter('magnetic_field', [0.0, 50e-6, 0.0])
        self.declare_parameter('seed', 1)
        # Negative disables the gate and preserves the previous "consume every sample" behavior.
        # A non-negative value skips ground-truth samples before that stamp and does not draw
        # noise for them, so a later start still begins the seed at the same simulation time.
        self.declare_parameter('consume_after_stamp', -1.0)
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('dropout_imu', False)
        self.declare_parameter('dropout_pressure', False)
        self.declare_parameter('dropout_mag', False)
        field = self.get_parameter('magnetic_field').value
        self.model = SensorSynthesizer(
            surface_z=self.get_parameter('surface_z').value,
            rho=self.get_parameter('rho').value,
            g=self.get_parameter('gravity').value,
            p_atm=self.get_parameter('p_atm').value,
            pressure_scale=self.get_parameter('pressure_scale').value,
            pressure_bias=self.get_parameter('pressure_bias').value,
            pressure_noise=self.get_parameter('pressure_noise').value,
            gyro_noise=self.get_parameter('gyro_noise').value,
            accel_noise=self.get_parameter('accel_noise').value,
            magnetic_field=field,
            mag_noise=self.get_parameter('mag_noise').value,
            seed=self.get_parameter('seed').value)
        self.consume_after_stamp = float(self.get_parameter('consume_after_stamp').value)
        self.first_consumed_stamp = None
        self.twist_frame = self.get_parameter('twist_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        topic = self.get_parameter('ground_truth_topic').value
        self.imu_pub = self.create_publisher(Imu, '/rov/sensors/imu_raw', qos_profile_sensor_data)
        self.mag_pub = self.create_publisher(
            MagneticField, '/rov/sensors/magnetic_field_raw', qos_profile_sensor_data)
        self.pressure_pub = self.create_publisher(FluidPressure, '/rov/sensors/pressure', 10)
        self.create_subscription(Odometry, topic, self.on_odometry, 50)
        self.get_logger().info(
            f'Synthesizing sensors from {topic} (twist frame {self.twist_frame}). '
            'Raw IMU orientation is invalid.')

    def on_odometry(self, message):
        stamp = _stamp_seconds(message.header.stamp)
        if self.consume_after_stamp >= 0.0 and stamp < self.consume_after_stamp:
            return
        if self.first_consumed_stamp is None:
            self.first_consumed_stamp = stamp
            self.get_logger().info(
                f'Consuming ground truth from stamp {stamp:.3f} s '
                f'(gate {self.consume_after_stamp:.3f} s).')
        pose = message.pose.pose
        quat = (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
        position = (pose.position.x, pose.position.y, pose.position.z)
        linear = (message.twist.twist.linear.x, message.twist.twist.linear.y,
                  message.twist.twist.linear.z)
        angular = (message.twist.twist.angular.x, message.twist.twist.angular.y,
                   message.twist.twist.angular.z)
        try:
            sample = self.model.synthesize(
                _stamp_seconds(message.header.stamp), position, quat, linear, angular,
                self.twist_frame)
        except ValueError as exc:
            self.get_logger().error(f'skipping ground-truth sample: {exc}', throttle_duration_sec=2.0)
            return
        if not self.get_parameter('dropout_imu').value:
            self.imu_pub.publish(self._imu(message.header, sample))
        if not self.get_parameter('dropout_mag').value:
            self.mag_pub.publish(self._magnetic(message.header, sample))
        if not self.get_parameter('dropout_pressure').value:
            pressure = FluidPressure()
            pressure.header = message.header
            pressure.fluid_pressure = sample['pressure']
            noise = self.get_parameter('pressure_noise').value
            pressure.variance = float(noise * noise)
            self.pressure_pub.publish(pressure)

    def _imu(self, header, sample):
        message = Imu()
        message.header.stamp = header.stamp
        message.header.frame_id = self.imu_frame
        message.angular_velocity = _vector3(sample['gyro'])
        message.linear_acceleration = _vector3(sample['specific_force'])
        message.orientation_covariance[0] = -1.0
        gyro_var = self.get_parameter('gyro_noise').value ** 2
        accel_var = self.get_parameter('accel_noise').value ** 2
        for index in (0, 4, 8):
            message.angular_velocity_covariance[index] = float(gyro_var)
            message.linear_acceleration_covariance[index] = float(accel_var)
        return message

    def _magnetic(self, header, sample):
        message = MagneticField()
        message.header.stamp = header.stamp
        message.header.frame_id = self.imu_frame
        message.magnetic_field = _vector3(sample['magnetic_field'])
        variance = self.get_parameter('mag_noise').value ** 2
        for index in (0, 4, 8):
            message.magnetic_field_covariance[index] = float(variance)
        return message


def main():
    rclpy.init()
    node = SensorSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
