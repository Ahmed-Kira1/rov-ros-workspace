"""Sensor-simulator consumption gate, without Gazebo."""

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import FluidPressure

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
    deadline = __import__('time').time() + timeout
    try:
        while __import__('time').time() < deadline:
            if predicate():
                return True
            executor.spin_once(timeout_sec=0.02)
        return False
    finally:
        executor.shutdown()


def _odometry(stamp, depth=8.0):
    message = Odometry()
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    message.header.frame_id = 'world'
    message.child_frame_id = 'base_link'
    message.pose.pose.position.z = -depth
    message.pose.pose.orientation.w = 1.0
    return message


def _pressures(overrides, stamps, expected):
    received = []
    node = SensorSimulator(parameter_overrides=overrides)
    probe = rclpy.create_node('consumption_probe')
    probe.create_subscription(
        FluidPressure, '/rov/sensors/pressure', lambda message: received.append(message), 10)
    for stamp in stamps:
        node.on_odometry(_odometry(stamp))
    try:
        assert _spin_until([node, probe], lambda: len(received) >= expected)
        return [(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                 message.fluid_pressure) for message in received], node.first_consumed_stamp
    finally:
        probe.destroy_node()
        node.destroy_node()


def test_samples_before_the_gate_do_not_advance_the_noise_sequence():
    overrides = [
        Parameter('seed', value=7),
        Parameter('pressure_noise', value=200.0),
        Parameter('gyro_noise', value=0.0),
        Parameter('accel_noise', value=0.0),
        Parameter('mag_noise', value=0.0),
        Parameter('consume_after_stamp', value=2.0),
    ]
    gated, first = _pressures(overrides, (0.50, 1.50, 2.00, 2.02), 2)
    assert first == pytest.approx(2.00)
    assert [stamp for stamp, _pressure in gated] == pytest.approx((2.00, 2.02))

    plain_overrides = [item for item in overrides if item.name != 'consume_after_stamp']
    aligned, aligned_first = _pressures(plain_overrides, (2.00, 2.02), 2)
    shifted, _shifted_first = _pressures(plain_overrides, (0.50, 1.50, 2.00, 2.02), 4)
    assert aligned_first == pytest.approx(2.00)
    assert [pressure for _stamp, pressure in gated] == pytest.approx(
        [pressure for _stamp, pressure in aligned])
    assert shifted[-2][1] != pytest.approx(gated[0][1])


def test_a_negative_gate_consumes_the_first_sample():
    received, first = _pressures([
        Parameter('seed', value=1),
        Parameter('pressure_noise', value=0.0),
        Parameter('consume_after_stamp', value=-1.0),
    ], (0.50,), 1)
    assert first == pytest.approx(0.50)
    assert received[0][0] == pytest.approx(0.50)
