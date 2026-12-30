"""Run the official Madgwick node and check that use_mag does not switch it live."""

import os
import signal
import subprocess
import time

import pytest
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField

from rov_localization.frames import quat_to_rpy, wrap_angle

pytestmark = pytest.mark.usefixtures('ros')

G = 9.80665
B = 50e-6


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _overlay_env():
    overlay = '/home/ziad/.local/opt/ros-humble-user/opt/ros/humble'
    geographic = '/home/ziad/.local/opt/ros-humble-user/usr/lib/x86_64-linux-gnu'
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '73'
    env['AMENT_PREFIX_PATH'] = overlay + os.pathsep + env.get('AMENT_PREFIX_PATH', '')
    env['LD_LIBRARY_PATH'] = os.pathsep.join(
        [f'{overlay}/lib', geographic, env.get('LD_LIBRARY_PATH', '')])
    return env


class Probe:
    def __init__(self, name):
        # The probe must not reuse the filter node name, or set_parameters hits the probe.
        self.node = rclpy.create_node(f'{name}_probe')
        self.messages = []
        self.imu_pub = self.node.create_publisher(Imu, f'/{name}/imu_raw', qos_profile_sensor_data)
        self.mag_pub = self.node.create_publisher(
            MagneticField, f'/{name}/mag', qos_profile_sensor_data)
        self.node.create_subscription(Imu, f'/{name}/imu', self._save, 20)
        self.time = 0.0

    def _save(self, message):
        self.messages.append(message)

    def publish(self, gyro_z=0.0, mag=None):
        stamp = rclpy.time.Time(seconds=self.time).to_msg()
        self.time += 0.01
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        imu.linear_acceleration.z = G
        imu.angular_velocity.z = gyro_z
        imu.orientation_covariance[0] = -1.0
        self.imu_pub.publish(imu)
        if mag is not None:
            field = MagneticField()
            field.header.stamp = stamp
            field.header.frame_id = 'imu_link'
            field.magnetic_field.x, field.magnetic_field.y, field.magnetic_field.z = mag
            self.mag_pub.publish(field)

    def spin(self, seconds):
        rclpy.spin_once(self.node, timeout_sec=seconds)

    def close(self):
        self.node.destroy_node()


def _start_filter(name, use_mag):
    command = [
        'ros2', 'run', 'imu_filter_madgwick', 'imu_filter_madgwick_node',
        '--ros-args', '-r', f'__node:={name}',
        '-r', f'imu/data_raw:=/{name}/imu_raw',
        '-r', f'imu/mag:=/{name}/mag',
        '-r', f'imu/data:=/{name}/imu',
        '-p', f'use_mag:={str(use_mag).lower()}',
        '-p', 'publish_tf:=false',
        '-p', 'world_frame:=enu',
        '-p', 'use_sim_time:=false',
        '-p', 'gain:=0.1',
    ]
    log = open(f'/tmp/madgwick_{name}.log', 'w', encoding='utf-8')
    process = subprocess.Popen(
        command, env=_overlay_env(), stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    return process, log


def _stop(process, log):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)
    log.close()


def _yaw(message):
    orientation = message.orientation
    return quat_to_rpy(orientation.x, orientation.y, orientation.z, orientation.w)[2]


def test_six_axis_integrates_yaw_and_nine_axis_uses_the_field():
    six, six_log = _start_filter('madgwick_six', False)
    nine, nine_log = _start_filter('madgwick_nine', True)
    probes = [Probe('madgwick_six'), Probe('madgwick_nine')]
    try:
        deadline = time.time() + 4.0
        while time.time() < deadline and (not probes[0].messages or not probes[1].messages):
            probes[0].publish(0.0, None)
            # North is +Y in this filter's ENU frame, so a field along body +Y is yaw 0.
            probes[1].publish(0.0, (0.0, B, 0.0))
            for probe in probes:
                probe.spin(0.02)
        assert probes[0].messages, '6-axis Madgwick published nothing'
        assert probes[1].messages, '9-axis Madgwick published nothing'
        assert abs(wrap_angle(_yaw(probes[1].messages[-1]))) < 0.35
        before = _yaw(probes[0].messages[-1])
        for _ in range(40):
            probes[0].publish(0.5, None)
            probes[0].spin(0.01)
        after = _yaw(probes[0].messages[-1])
        assert abs(wrap_angle(after - before)) == pytest.approx(0.2, abs=0.08)
    finally:
        for probe in probes:
            probe.close()
        _stop(six, six_log)
        _stop(nine, nine_log)


def test_setting_use_mag_false_does_not_start_six_axis_integration():
    process, log = _start_filter('madgwick_switch', True)
    probe = Probe('madgwick_switch')
    client = probe.node.create_client(SetParameters, '/madgwick_switch/set_parameters')
    try:
        deadline = time.time() + 4.0
        while time.time() < deadline and not probe.messages:
            probe.publish(0.0, (0.0, B, 0.0))
            probe.spin(0.02)
        assert probe.messages, '9-axis filter did not publish before the parameter change'
        assert client.wait_for_service(timeout_sec=2.0)
        parameter = Parameter()
        parameter.name = 'use_mag'
        parameter.value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False)
        future = client.call_async(SetParameters.Request(parameters=[parameter]))
        answered = time.time() + 2.0
        while time.time() < answered and not future.done():
            probe.spin(0.05)
        assert future.done(), 'set_parameters did not answer'
        outcome = future.result().results[0]
        assert not outcome.successful, outcome.reason
        held = _yaw(probe.messages[-1])
        count = len(probe.messages)
        for _ in range(40):
            probe.publish(1.0, None)
            probe.spin(0.01)
        if len(probe.messages) > count:
            delta = abs(wrap_angle(_yaw(probe.messages[-1]) - held))
            assert delta < 0.15, f'yaw moved {delta:.3f} rad after use_mag was set false'
    finally:
        probe.close()
        _stop(process, log)
