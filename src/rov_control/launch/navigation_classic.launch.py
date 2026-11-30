"""Gazebo Classic pipeline world + controller with the surge loop + waypoint follower.

Includes control_classic.launch.py with surge_enabled:=true (sim, allocator,
state source, controller) and adds the waypoint follower. Typical use:
  ros2 launch rov_control navigation_classic.launch.py autostart:=true
  ros2 service call /rov/navigation/start std_srvs/srv/Trigger
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    control_share = get_package_share_directory('rov_control')
    default_veh = os.path.join(get_package_share_directory('rov_description'),
                               'config', 'simple_rov.yaml')
    passthrough = ('gui', 'start_sim', 'state_source', 'twist_frame', 'autostart',
                   'controller_config', 'vehicle_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('state_source', default_value='ground_truth',
                              description="'ground_truth' or 'external' (future estimator)."),
        DeclareLaunchArgument('twist_frame', default_value='world'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Enable the controller as soon as it is ready.'),
        DeclareLaunchArgument('controller_config', default_value=os.path.join(
            control_share, 'config', 'depth_heading_controller.yaml')),
        DeclareLaunchArgument('vehicle_params_file', default_value=default_veh),
        DeclareLaunchArgument('follower_config', default_value=os.path.join(
            control_share, 'config', 'waypoint_follower.yaml')),
        DeclareLaunchArgument('route_file', default_value='',
                              description='Route YAML/CSV; empty: classic_pipeline.yaml.'),
        DeclareLaunchArgument('start_mode', default_value='approach',
                              description='approach or join_nearest.'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(control_share, 'launch', 'control_classic.launch.py')),
            launch_arguments=dict({k: LaunchConfiguration(k) for k in passthrough},
                                  surge_enabled='true').items(),
        ),
        Node(
            package='rov_control', executable='waypoint_follower', output='screen',
            parameters=[LaunchConfiguration('follower_config'),
                        {'use_sim_time': True,
                         'vehicle_params_file': LaunchConfiguration('vehicle_params_file'),
                         'route_file': LaunchConfiguration('route_file'),
                         'start_mode': LaunchConfiguration('start_mode')}],
        ),
    ])
