"""Node wiring and the health gate, without Gazebo."""

import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Imu
from std_msgs.msg import Float64MultiArray, String

from rov_localization.evaluation import depth_error
from rov_localization.frames import quat_to_rpy, rpy_to_quat
from rov_localization.depth_node import DepthCalibration
from rov_localization.evaluator_node import LocalizationEvaluator
from rov_localization.magnetic_gate_node import MagneticGate
from rov_localization.operational_state_node import OperationalState
from rov_localization.orientation_selector_node import OrientationSelector
from rov_localization.frames import vertical_rate
from rov_localization.pressure import G_STANDARD, P_ATM_STANDARD, pressure_pa
from rov_localization.sensor_simulator_node import SensorSimulator

pytestmark = pytest.mark.usefixtures('ros')


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _spin_until(nodes, predicate, timeout=1.0):
    executor = rclpy.executors.SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    deadline = time.time() + timeout
    try:
        while time.time() < deadline:
            if predicate():
                return True
            executor.spin_once(timeout_sec=0.02)
        return False
    finally:
        executor.shutdown()


def _subscriptions(node):
    return [subscription.topic_name for subscription in node.subscriptions]


def test_estimator_nodes_do_not_consume_ground_truth():
    nodes = [DepthCalibration(), MagneticGate(), OrientationSelector(), OperationalState()]
    try:
        for node in nodes:
            assert all('ground_truth' not in name for name in _subscriptions(node))
        simulator = SensorSimulator(parameter_overrides=[Parameter('pressure_noise', value=0.0)])
        evaluator = LocalizationEvaluator()
        nodes.extend([simulator, evaluator])
        assert '/rov/odometry/ground_truth' in _subscriptions(simulator)
        assert '/rov/odometry/ground_truth' in _subscriptions(evaluator)
    finally:
        for node in nodes:
            node.destroy_node()


def test_sensor_simulator_marks_the_quaternion_invalid_and_converts_depth():
    received = {}
    simulator = SensorSimulator(parameter_overrides=[
        Parameter('pressure_noise', value=0.0),
        Parameter('gyro_noise', value=0.0),
        Parameter('accel_noise', value=0.0),
        Parameter('mag_noise', value=0.0),
    ])
    probe = rclpy.create_node('sensor_probe')
    probe.create_subscription(Imu, '/rov/sensors/imu_raw',
                              lambda msg: received.setdefault('imu', msg), qos_profile_sensor_data)
    probe.create_subscription(FluidPressure, '/rov/sensors/pressure',
                              lambda msg: received.setdefault('pressure', msg), 10)

    def publish():
        message = Odometry()
        message.header.stamp = simulator.get_clock().now().to_msg()
        message.header.frame_id = 'world'
        message.child_frame_id = 'base_link'
        message.pose.pose.position.z = -8.0
        message.pose.pose.orientation.w = 1.0
        simulator.on_odometry(message)

    try:
        assert _spin_until(
            [simulator, probe],
            lambda: publish() or ('imu' in received and 'pressure' in received))
        assert received['imu'].orientation_covariance[0] == -1.0
        assert received['imu'].header.frame_id == 'imu_link'
        expected = pressure_pa(8.0, P_ATM_STANDARD, 1000.0, G_STANDARD)
        assert received['pressure'].fluid_pressure == pytest.approx(expected)
    finally:
        probe.destroy_node()
        simulator.destroy_node()


def test_depth_calibration_reports_z_up():
    received = {}
    node = DepthCalibration()
    probe = rclpy.create_node('depth_probe')
    probe.create_subscription(
        PoseWithCovarianceStamped, '/rov/sensors/depth_pose',
        lambda msg: received.setdefault('pose', msg), 10)
    pressure = FluidPressure()
    pressure.header.stamp = node.get_clock().now().to_msg()
    pressure.fluid_pressure = pressure_pa(8.0, P_ATM_STANDARD, 1000.0, G_STANDARD)
    pressure.variance = (1000.0 * G_STANDARD) ** 2
    try:
        assert _spin_until([node, probe], lambda: node.on_pressure(pressure) or 'pose' in received)
        pose = received['pose']
        assert pose.header.frame_id == 'odom'
        assert pose.pose.pose.position.z == pytest.approx(-8.0)
        assert pose.pose.covariance[14] == pytest.approx(1.0)
        assert pose.pose.covariance[0] > 1.0e5
    finally:
        probe.destroy_node()
        node.destroy_node()


def _stamp(node, offset=0.0):
    message = node.get_clock().now().to_msg()
    if offset == 0.0:
        return message
    shifted = message.sec + message.nanosec * 1e-9 + offset
    whole = int(shifted)
    nanos = int(round((shifted - whole) * 1e9))
    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000
    if nanos < 0:
        whole -= 1
        nanos += 1_000_000_000
    message.sec = whole
    message.nanosec = nanos
    return message


def _depth_pose(stamp, z=-8.0, variance=4.0e-4):
    message = PoseWithCovarianceStamped()
    message.header.stamp = stamp
    message.pose.pose.position.z = z
    message.pose.covariance[14] = variance
    return message


def _orientation(stamp, roll=0.0, pitch=0.0, yaw=0.0, gyro_z=0.01):
    message = Imu()
    message.header.stamp = stamp
    quaternion = rpy_to_quat(roll, pitch, yaw)
    (message.orientation.x, message.orientation.y,
     message.orientation.z, message.orientation.w) = quaternion
    message.angular_velocity.z = gyro_z
    return message


def test_operational_state_stops_when_the_imu_stops():
    received = []
    node = OperationalState(parameter_overrides=[
        Parameter('recover_after', value=0.10),
        Parameter('imu_timeout', value=0.05),
        Parameter('pressure_timeout', value=0.15),
    ])
    probe = rclpy.create_node('state_probe')
    probe.create_subscription(Odometry, '/rov/localization/state',
                              lambda msg: received.append(msg), 10)

    def publish(include_imu):
        now = node.get_clock().now().to_msg()
        if include_imu:
            imu = Imu()
            imu.header.stamp = now
            imu.angular_velocity.z = 9.0
            node.on_imu(imu)
        pressure = FluidPressure()
        pressure.header.stamp = now
        node.on_pressure(pressure)
        node.on_gate(String(data='ACCEPTED'))
        estimate = Odometry()
        estimate.header.stamp = now
        estimate.pose.pose.orientation.w = 1.0
        estimate.pose.pose.position.z = -3.0
        node.on_estimate(estimate)
        node.on_orientation(_orientation(now, gyro_z=0.01))
        node.on_depth(_depth_pose(now, z=-8.0))
        node.on_timer()

    try:
        deadline = time.time() + 0.4
        executor = rclpy.executors.SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(probe)
        while time.time() < deadline and not received:
            publish(True)
            executor.spin_once(timeout_sec=0.01)
        assert received, 'operational state was not published after the recovery interval'
        assert received[-1].header.frame_id == 'odom'
        assert received[-1].child_frame_id == 'base_link'
        assert received[-1].twist.covariance[0] == pytest.approx(1.0e6)
        started_quiet = time.time()
        quiet_until = started_quiet + 0.20
        count_after_loss = None
        while time.time() < quiet_until:
            publish(False)
            executor.spin_once(timeout_sec=0.01)
            if count_after_loss is None and time.time() > started_quiet + 0.08:
                count_after_loss = len(received)
        assert count_after_loss is not None
        assert len(received) == count_after_loss
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def _operational_node():
    node = OperationalState(parameter_overrides=[
        Parameter('recover_after', value=0.10),
        Parameter('imu_timeout', value=0.05),
        Parameter('pressure_timeout', value=0.15),
    ])
    state = []
    health = []
    probe = rclpy.create_node('dropout_probe')
    probe.create_subscription(Odometry, '/rov/localization/state',
                              lambda message: state.append(message), 10)
    probe.create_subscription(
        DiagnosticArray, '/rov/localization/health',
        lambda message: health.append(message), 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    return node, probe, executor, state, health


def _feed(node, include_imu=True, include_pressure=True, magnetometer='ACCEPTED', z=-8.0,
          orientation_offset=0.0, depth_variance=4.0e-4, roll=0.0, pitch=0.0, gyro_z=0.01):
    now = node.get_clock().now().to_msg()
    if include_imu:
        imu = Imu()
        imu.header.stamp = now
        imu.angular_velocity.z = 9.0
        node.on_imu(imu)
    if include_pressure:
        pressure = FluidPressure()
        pressure.header.stamp = now
        node.on_pressure(pressure)
    node.on_gate(String(data=magnetometer))
    estimate = Odometry()
    estimate.header.stamp = now
    estimate.pose.pose.orientation.w = 1.0
    estimate.pose.pose.position.z = -3.0
    node.on_estimate(estimate)
    node.on_orientation(_orientation(
        _stamp(node, orientation_offset), roll=roll, pitch=pitch, gyro_z=gyro_z))
    node.on_depth(_depth_pose(now, z=z, variance=depth_variance))
    node.on_timer()
    return now


def _spin_feed(node, executor, duration, **feed):
    deadline = time.time() + duration
    while time.time() < deadline:
        _feed(node, **feed)
        executor.spin_once(timeout_sec=0.01)


def _health_text(message):
    return message.status[0].message if message.status else ''


def test_predicted_odometry_does_not_hide_a_pressure_or_imu_dropout():
    node, probe, executor, state, health = _operational_node()
    node.gate.recover_after = 0.20
    try:
        _spin_feed(node, executor, 0.45)
        assert state, 'operational state was not published after recovery'
        assert _health_text(health[-1]) == 'NOMINAL'
        _spin_feed(node, executor, 0.08, include_imu=False)
        imu_count = len(state)
        before = (node.pose.header.stamp.sec, node.pose.header.stamp.nanosec)
        _spin_feed(node, executor, 0.15, include_imu=False)
        assert len(state) == imu_count
        assert _health_text(health[-1]) == 'ERROR'
        after = (node.pose.header.stamp.sec, node.pose.header.stamp.nanosec)
        assert after != before
        held = len(state)
        _spin_feed(node, executor, 0.10)
        assert len(state) == held
        _spin_feed(node, executor, 0.25)
        assert len(state) > held
        assert _health_text(health[-1]) == 'NOMINAL'
        _spin_feed(node, executor, 0.20, include_pressure=False)
        pressure_count = len(state)
        _spin_feed(node, executor, 0.15, include_pressure=False)
        assert len(state) == pressure_count
        assert _health_text(health[-1]) == 'ERROR'
        _spin_feed(node, executor, 0.40)
        assert _health_text(health[-1]) == 'NOMINAL'
        _spin_feed(node, executor, 0.08, include_imu=False, include_pressure=False)
        both_count = len(state)
        _spin_feed(node, executor, 0.15, include_imu=False, include_pressure=False)
        assert len(state) == both_count
        assert _health_text(health[-1]) == 'ERROR'
        assert node.pose.pose.pose.position.z == pytest.approx(-3.0)
        assert state[-1].pose.pose.position.z == pytest.approx(-8.0)
        _spin_feed(node, executor, 0.40)
        assert len(state) > both_count
        coast_count = len(state)
        _spin_feed(node, executor, 0.12, magnetometer='REJECTED')
        assert len(state) > coast_count
        assert _health_text(health[-1]) == 'HEADING_COASTING'
        assert state[-1].pose.pose.position.z == pytest.approx(-8.0)
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def _stamped_imu(stamp, yaw):
    message = Imu()
    whole = int(stamp)
    nanos = int(round((stamp - whole) * 1e9))
    if nanos >= 1_000_000_000:
        whole += 1
        nanos -= 1_000_000_000
    message.header.stamp.sec = whole
    message.header.stamp.nanosec = nanos
    quaternion = rpy_to_quat(0.0, 0.0, yaw)
    (message.orientation.x, message.orientation.y,
     message.orientation.z, message.orientation.w) = quaternion
    return message


def test_depth_filter_state_uses_the_depth_stamp_and_not_the_ekf_pose():
    received = []
    node = OperationalState(parameter_overrides=[
        Parameter('recover_after', value=0.0),
        Parameter('max_pair_skew', value=0.05),
    ])
    probe = rclpy.create_node('depth_rate_probe')
    probe.create_subscription(Odometry, '/rov/localization/state',
                              lambda message: received.append(message), 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    try:
        first = _feed(node, z=-8.0, roll=0.1, pitch=-0.2, gyro_z=0.2)
        executor.spin_once(timeout_sec=0.05)
        assert len(received) == 1
        node.on_depth(_depth_pose(first, z=-1.0))
        executor.spin_once(timeout_sec=0.01)
        assert len(received) == 1, 'a repeated depth stamp was published again'
        assert received[0].pose.pose.position.z == pytest.approx(-8.0)
        _feed(node, z=-8.004, roll=0.1, pitch=-0.2, gyro_z=0.2)
        executor.spin_once(timeout_sec=0.05)
        assert len(received) == 2
        state = received[-1]
        assert (state.header.stamp.sec, state.header.stamp.nanosec) == node.depth_stamp_msg
        assert node.pose.pose.pose.position.z == pytest.approx(-3.0)
        assert state.pose.pose.position.z != pytest.approx(-3.0)
        assert state.twist.twist.angular.z == pytest.approx(0.2)
        roll, pitch, _yaw = quat_to_rpy(
            state.pose.pose.orientation.x, state.pose.pose.orientation.y,
            state.pose.pose.orientation.z, state.pose.pose.orientation.w)
        body = (state.twist.twist.linear.x, state.twist.twist.linear.y,
                state.twist.twist.linear.z)
        assert vertical_rate(roll, pitch, *body) == pytest.approx(
            node.depth_sample.vertical_rate, abs=1e-9)
        assert abs(node.depth_sample.vertical_rate) > 1e-4
        assert state.twist.covariance[0] == pytest.approx(1.0e6)
        assert state.twist.covariance[14] == pytest.approx(node.depth_sample.covariance[1][1])
        assert state.header.frame_id == 'odom'
        assert state.child_frame_id == 'base_link'
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def test_distant_orientation_is_not_combined_with_a_depth_measurement():
    received = []
    node = OperationalState(parameter_overrides=[
        Parameter('recover_after', value=0.0),
        Parameter('max_pair_skew', value=0.05),
    ])
    probe = rclpy.create_node('pair_skew_probe')
    probe.create_subscription(Odometry, '/rov/localization/state',
                              lambda message: received.append(message), 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    try:
        now = node.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = now
        node.on_imu(imu)
        pressure = FluidPressure()
        pressure.header.stamp = now
        node.on_pressure(pressure)
        node.on_gate(String(data='ACCEPTED'))
        node.on_orientation(_orientation(_stamp(node, -0.08), gyro_z=0.2))
        node.on_depth(_depth_pose(now, z=-8.0))
        node.on_timer()
        executor.spin_once(timeout_sec=0.05)
        assert received == []
        node.on_orientation(_orientation(now, gyro_z=0.2))
        executor.spin_once(timeout_sec=0.05)
        assert len(received) == 1
        assert received[0].header.stamp.sec == now.sec
        assert received[0].header.stamp.nanosec == now.nanosec
        assert received[0].twist.twist.angular.z == pytest.approx(0.2)
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()


def test_selector_returns_to_magnetic_yaw_when_headers_agree_ahead_of_the_clock():
    received = []
    selector = OrientationSelector()
    probe = rclpy.create_node('selector_clock_probe')
    pub6 = probe.create_publisher(Imu, '/rov/sensors/imu_6axis', 20)
    pub9 = probe.create_publisher(Imu, '/rov/sensors/imu_9axis', 20)
    gate = probe.create_publisher(String, '/rov/sensors/magnetic_gate', 10)
    probe.create_subscription(
        Imu, '/rov/sensors/imu_orientation', lambda message: received.append(message), 20)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(selector)
    executor.add_node(probe)
    stamp = 1000.0
    try:
        deadline = time.time() + 2.0
        while time.time() < deadline and not (
                received and received[-1].orientation_covariance[8] < 0.01):
            stamp += 0.02
            pub6.publish(_stamped_imu(stamp, 0.2))
            pub9.publish(_stamped_imu(stamp, 0.2))
            gate.publish(String(data='ACCEPTED'))
            for _ in range(8):
                executor.spin_once(timeout_sec=0.0)
        assert received, 'selector published nothing'
        assert received[-1].orientation_covariance[8] == pytest.approx(0.0025)
        assert abs(stamp - 1000.0) > 0.50
        clock = selector.get_clock().now().nanoseconds * 1e-9
        assert abs(clock - stamp) > 1.0

        stale = list(received)
        for _ in range(10):
            stamp += 0.02
            pub6.publish(_stamped_imu(stamp, 0.2))
            pub9.publish(_stamped_imu(stamp - 0.20, 0.2))
            gate.publish(String(data='ACCEPTED'))
            for _ in range(8):
                executor.spin_once(timeout_sec=0.0)
        assert len(received) > len(stale)
        assert received[-1].orientation_covariance[8] == pytest.approx(0.25)
    finally:
        executor.shutdown()
        probe.destroy_node()
        selector.destroy_node()


def test_evaluator_publishes_the_stamps_of_the_pair_it_scored():
    received = []
    node = LocalizationEvaluator()
    probe = rclpy.create_node('evaluator_stamp_probe')
    probe.create_subscription(
        Float64MultiArray, '/rov/localization/error',
        lambda message: received.append(list(message.data)), 10)
    truth = Odometry()
    truth.header.stamp.sec = 5
    truth.pose.pose.position.z = -8.0
    truth.pose.pose.orientation.w = 1.0
    estimate = Odometry()
    estimate.header.stamp.sec = 5
    estimate.header.stamp.nanosec = 20_000_000
    estimate.pose.pose.position.z = -8.01
    estimate.pose.pose.orientation.w = 1.0
    node.on_truth(truth)

    def publish():
        node.on_estimate(estimate)
        return False

    try:
        assert _spin_until([node, probe], lambda: publish() or bool(received))
        row = received[-1]
        assert len(row) == 9
        assert row[0] == pytest.approx(depth_error(-8.01, -8.0))
        assert row[7] == pytest.approx(5.02)
        assert row[8] == pytest.approx(5.0)
    finally:
        probe.destroy_node()
        node.destroy_node()
