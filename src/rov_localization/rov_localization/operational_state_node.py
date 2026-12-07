"""Publish the controller state only while the IMU and pressure sensor are fresh.

The controller-facing vertical rate comes from DepthRateFilter on
/rov/sensors/depth_pose. It is not the twist of /rov/localization/odometry.
The EKF keeps publishing that odometry for evaluation; this node stores the
latest message and does not use it as the vertical measurement.

Orientation and body gyro come from /rov/sensors/imu_orientation, and only
when that sample is within max_pair_skew of the depth stamp. The output stamp
is the depth measurement's own stamp. Surge and sway are not measurements.
"""

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu
from std_msgs.msg import String

from rov_localization.depth_rate import DepthRateFilter, stamps_are_synchronized
from rov_localization.frames import operational_body_velocity, quat_to_rpy, rpy_to_quat
from rov_localization.health import HealthGate


def _seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class OperationalState(Node):

    def __init__(self, **kwargs):
        super().__init__('operational_state', **kwargs)
        self.declare_parameter('imu_timeout', 0.05)
        self.declare_parameter('pressure_timeout', 0.15)
        self.declare_parameter('recover_after', 0.50)
        self.declare_parameter('output_frame', 'odom')
        self.declare_parameter('body_frame', 'base_link')
        self.declare_parameter('gyro_variance', 1.0e-4)
        self.declare_parameter('acceleration_spectral_density', 0.01)
        self.declare_parameter('max_measurement_gap', 0.20)
        self.declare_parameter('max_pair_skew', 0.05)
        self.gate = HealthGate(
            self.get_parameter('imu_timeout').value,
            self.get_parameter('pressure_timeout').value,
            self.get_parameter('recover_after').value)
        self.depth_filter = DepthRateFilter(
            self.get_parameter('acceleration_spectral_density').value,
            self.get_parameter('max_measurement_gap').value)
        self.max_pair_skew = float(self.get_parameter('max_pair_skew').value)
        self.pose = None
        self.depth_sample = None
        self.depth_stamp_msg = None
        self.orientation_sample = None
        self.last_published = None
        self.state_pub = self.create_publisher(Odometry, '/rov/localization/state', 10)
        self.health_pub = self.create_publisher(DiagnosticArray, '/rov/localization/health', 10)
        self.create_subscription(Imu, '/rov/sensors/imu_raw', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(FluidPressure, '/rov/sensors/pressure', self.on_pressure, 10)
        self.create_subscription(String, '/rov/sensors/magnetic_gate', self.on_gate, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/rov/sensors/depth_pose', self.on_depth, 10)
        self.create_subscription(Imu, '/rov/sensors/imu_orientation', self.on_orientation, 20)
        self.create_subscription(Odometry, '/rov/localization/odometry', self.on_estimate, 20)
        self.create_timer(0.02, self.on_timer)

    def on_imu(self, message):
        self.gate.note_imu(_seconds(message.header.stamp))
        self._release_same_clock_withhold()

    def on_pressure(self, message):
        self.gate.note_pressure(_seconds(message.header.stamp))
        self._release_same_clock_withhold()

    def _release_same_clock_withhold(self):
        """Re-evaluate after a sample that belongs to the clock reading already withheld.

        The single-threaded executor runs timers before subscriptions. A fresh
        header queued for this same /clock sample reverses that withhold here,
        before the next timer. A header that is still outside the freshness
        limits leaves the withhold in place.
        """
        if not self.gate.has_same_clock_withhold():
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        report = self.gate.update(now)
        if not report['publish']:
            return
        self.health_pub.publish(self._health(now, report))
        self._publish_state_if_ready()

    def on_gate(self, message):
        self.gate.note_magnetometer(message.data == 'ACCEPTED')

    def on_estimate(self, message):
        # Retained so a continuing EKF prediction is visible. It is not the
        # controller's vertical measurement.
        self.pose = message

    def on_depth(self, message):
        variance = message.pose.covariance[14] if len(message.pose.covariance) > 14 else float('nan')
        result = self.depth_filter.update(
            _seconds(message.header.stamp), message.pose.pose.position.z, variance)
        if not result.accepted:
            return
        self.depth_sample = result
        self.depth_stamp_msg = (message.header.stamp.sec, message.header.stamp.nanosec)
        self._publish_state_if_ready()

    def on_orientation(self, message):
        quaternion = (message.orientation.x, message.orientation.y,
                      message.orientation.z, message.orientation.w)
        gyro = (message.angular_velocity.x, message.angular_velocity.y,
                message.angular_velocity.z)
        self.orientation_sample = (_seconds(message.header.stamp), quaternion, gyro)
        self._publish_state_if_ready()

    def on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        report = self.gate.update(now)
        self.health_pub.publish(self._health(now, report))
        self._publish_state_if_ready()

    def _publish_state_if_ready(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        report = self.gate.update(now)
        if not report['publish'] or self.depth_sample is None or self.orientation_sample is None:
            return
        orientation_stamp = self.orientation_sample[0]
        if not stamps_are_synchronized(
                self.depth_sample.stamp, orientation_stamp, self.max_pair_skew):
            return
        key = self.depth_stamp_msg
        if key == self.last_published:
            return
        try:
            message = self._state()
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=2.0)
            return
        self.state_pub.publish(message)
        self.last_published = key

    def _state(self):
        depth = self.depth_sample
        _stamp, quaternion, gyro = self.orientation_sample
        roll, pitch, yaw = quat_to_rpy(*quaternion)
        quaternion = rpy_to_quat(roll, pitch, yaw)
        body = operational_body_velocity(quaternion, depth.vertical_rate)
        out = Odometry()
        out.header.stamp.sec = self.depth_stamp_msg[0]
        out.header.stamp.nanosec = self.depth_stamp_msg[1]
        out.header.frame_id = self.get_parameter('output_frame').value
        out.child_frame_id = self.get_parameter('body_frame').value
        out.pose.pose.position.z = float(depth.z)
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = quaternion
        out.pose.covariance[0] = 1.0e6
        out.pose.covariance[7] = 1.0e6
        out.pose.covariance[14] = float(depth.covariance[0][0])
        out.twist.twist.linear.x = float(body[0])
        out.twist.twist.linear.y = float(body[1])
        out.twist.twist.linear.z = float(body[2])
        (out.twist.twist.angular.x, out.twist.twist.angular.y,
         out.twist.twist.angular.z) = (float(value) for value in gyro)
        covariance = [0.0] * 36
        covariance[0] = 1.0e6
        covariance[7] = 1.0e6
        # World-vertical variance of the depth filter. Horizontal axes are not measured.
        covariance[14] = float(depth.covariance[1][1])
        gyro_var = float(self.get_parameter('gyro_variance').value)
        covariance[21] = gyro_var
        covariance[28] = gyro_var
        covariance[35] = gyro_var
        out.twist.covariance = covariance
        return out

    def _health(self, now, report):
        status = DiagnosticStatus()
        status.name = 'rov_localization'
        status.message = report['level']
        status.level = {
            'NOMINAL': DiagnosticStatus.OK,
            'HEADING_COASTING': DiagnosticStatus.WARN,
            'ERROR': DiagnosticStatus.ERROR,
        }[report['level']]
        status.values = [
            KeyValue(key='publish', value='true' if report['publish'] else 'false'),
            KeyValue(key='imu_age', value=f"{report['imu_age']:.4f}"),
            KeyValue(key='pressure_age', value=f"{report['pressure_age']:.4f}"),
            KeyValue(key='recover_remaining', value=f"{report['recover_remaining']:.3f}"),
            KeyValue(key='vertical_rate_source', value='depth_filter'),
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        return array


def main():
    rclpy.init()
    node = OperationalState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
