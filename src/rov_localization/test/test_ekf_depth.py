"""Run the official EKF on depth and attitude only. No Gazebo and no ground truth."""

import os
import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

pytestmark = pytest.mark.usefixtures('ros')


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def _env():
    overlay = '/home/ziad/.local/opt/ros-humble-user/opt/ros/humble'
    geographic = '/home/ziad/.local/opt/ros-humble-user/usr/lib/x86_64-linux-gnu'
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '73'
    env['AMENT_PREFIX_PATH'] = overlay + os.pathsep + env.get('AMENT_PREFIX_PATH', '')
    env['LD_LIBRARY_PATH'] = os.pathsep.join(
        [f'{overlay}/lib', geographic, env.get('LD_LIBRARY_PATH', '')])
    return env


def test_ekf_follows_depth_and_keeps_horizontal_position_uncertain():
    config = Path(__file__).resolve().parents[1] / 'config' / 'ekf.yaml'
    log = open('/tmp/ekf_depth_test.log', 'w', encoding='utf-8')
    process = subprocess.Popen(
        ['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args',
         '-r', '__node:=ekf_filter_node',
         '-r', 'odometry/filtered:=/rov/localization/odometry',
         '-p', 'use_sim_time:=false',
         '--params-file', str(config)],
        env=_env(), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = rclpy.create_node('ekf_depth_probe')
    received = []
    node.create_subscription(Odometry, '/rov/localization/odometry', received.append, 10)
    imu_pub = node.create_publisher(Imu, '/rov/sensors/imu_orientation', 10)
    depth_pub = node.create_publisher(
        PoseWithCovarianceStamped, '/rov/sensors/depth_pose', 10)
    stamp = 0.0
    try:
        deadline = time.time() + 3.0
        while time.time() < deadline and not _depth_ok(received):
            stamp += 0.02
            now = rclpy.time.Time(seconds=stamp).to_msg()
            imu = Imu()
            imu.header.stamp = now
            imu.header.frame_id = 'base_link'
            imu.orientation.w = 1.0
            imu.orientation_covariance[0] = 0.03 ** 2
            imu.orientation_covariance[4] = 0.03 ** 2
            imu.orientation_covariance[8] = 0.05 ** 2
            imu.angular_velocity_covariance[0] = 1.0e-4
            imu.angular_velocity_covariance[4] = 1.0e-4
            imu.angular_velocity_covariance[8] = 1.0e-4
            depth = PoseWithCovarianceStamped()
            depth.header.stamp = now
            depth.header.frame_id = 'odom'
            depth.pose.pose.position.z = -8.0
            depth.pose.pose.orientation.w = 1.0
            depth.pose.covariance[14] = 0.01
            imu_pub.publish(imu)
            depth_pub.publish(depth)
            rclpy.spin_once(node, timeout_sec=0.02)
        assert process.poll() is None, log_tail(log)
        assert _depth_ok(received), log_tail(log)
        latest = received[-1]
        assert latest.header.frame_id == 'odom'
        assert latest.child_frame_id == 'base_link'
        assert latest.pose.covariance[0] >= 1.0
        assert latest.pose.covariance[7] >= 1.0
    finally:
        node.destroy_node()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        log.close()


def _depth_ok(messages):
    return bool(messages) and abs(messages[-1].pose.pose.position.z + 8.0) < 0.3


def log_tail(handle):
    handle.flush()
    with open(handle.name, encoding='utf-8', errors='replace') as source:
        return source.read()[-2000:]
