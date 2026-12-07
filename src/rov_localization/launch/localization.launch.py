"""Depth and attitude estimation. This launch does not start Gazebo or the controller.

The 6-axis Madgwick node is created with use_mag:=false. The 9-axis node is created
with use_mag:=true. The official filter does not switch that parameter after startup,
so the orientation selector combines the two outputs.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rov_localization')
    sensors = os.path.join(share, 'config', 'sensors.yaml')
    ekf = os.path.join(share, 'config', 'ekf.yaml')
    use_sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                              value_type=bool)}
    madgwick = {
        'publish_tf': False,
        'world_frame': 'enu',
        'gain': 0.1,
        'zeta': 0.0,
        'publish_debug_topics': False,
        'remove_gravity_vector': False,
        **use_sim,
    }

    def filter_node(name, use_mag, remaps):
        return Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name=name,
            output='screen',
            parameters=[{**madgwick, 'use_mag': use_mag}],
            remappings=remaps,
        )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_sensor_sim', default_value='true',
                              description='Synthesize sensors from ground-truth odometry.'),
        DeclareLaunchArgument('start_rviz', default_value='false'),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_imu_link',
            arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link',
                       '--x', '0', '--y', '0', '--z', '0',
                       '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1'],
            parameters=[use_sim],
        ),
        Node(
            package='rov_localization',
            executable='sensor_simulator',
            name='sensor_simulator',
            output='screen',
            parameters=[sensors, use_sim],
            condition=IfCondition(LaunchConfiguration('start_sensor_sim')),
        ),
        Node(
            package='rov_localization',
            executable='magnetic_gate',
            name='magnetic_gate',
            output='screen',
            parameters=[sensors, use_sim],
        ),
        Node(
            package='rov_localization',
            executable='depth_calibration',
            name='depth_calibration',
            output='screen',
            parameters=[sensors, use_sim],
        ),
        filter_node('imu_filter_6axis', False, [
            ('imu/data_raw', '/rov/sensors/imu_raw'),
            ('imu/data', '/rov/sensors/imu_6axis'),
        ]),
        filter_node('imu_filter_9axis', True, [
            ('imu/data_raw', '/rov/sensors/imu_raw'),
            ('imu/mag', '/rov/sensors/magnetic_field'),
            ('imu/data', '/rov/sensors/imu_9axis'),
        ]),
        Node(
            package='rov_localization',
            executable='orientation_selector',
            name='orientation_selector',
            output='screen',
            parameters=[sensors, use_sim],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf, use_sim],
            remappings=[('odometry/filtered', '/rov/localization/odometry')],
        ),
        Node(
            package='rov_localization',
            executable='operational_state',
            name='operational_state',
            output='screen',
            parameters=[sensors, use_sim],
        ),
        Node(
            package='rov_localization',
            executable='localization_evaluator',
            name='localization_evaluator',
            output='screen',
            parameters=[sensors, use_sim],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='localization_rviz',
            arguments=['-d', os.path.join(share, 'rviz', 'localization.rviz')],
            parameters=[use_sim],
            condition=IfCondition(LaunchConfiguration('start_rviz')),
        ),
    ])
