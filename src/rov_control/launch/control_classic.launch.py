"""Gazebo Classic pipeline world + thrust allocator + depth/heading controller.

Includes inspection_sim/launch/sim_classic.launch.py unchanged (it starts the
allocator), then starts the state source and the controller. The controller
starts in WAITING/IDLE; enable it with
  ros2 service call /rov/controller/enable std_srvs/srv/SetBool "{data: true}"
or launch with autostart:=true.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control_share = get_package_share_directory('rov_control')
    default_veh = os.path.join(get_package_share_directory('rov_description'),
                               'config', 'simple_rov.yaml')
    sim_launch = os.path.join(get_package_share_directory('inspection_sim'),
                              'launch', 'sim_classic.launch.py')
    veh = LaunchConfiguration('vehicle_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Start the Gazebo client.'),
        DeclareLaunchArgument('start_sim', default_value='true',
                              description='false: only state source + controller, '
                                          'for a simulation that is already running.'),
        DeclareLaunchArgument('state_source', default_value='ground_truth',
                              description="'ground_truth': simulator odometry via "
                                          "ground_truth_state. 'external': another node "
                                          'publishes /rov/state (future estimator).'),
        DeclareLaunchArgument('twist_frame', default_value='world',
                              description='Frame of the ground-truth twist: world (Classic '
                                          'p3d) or body (Gazebo Sim).'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Enable the controller as soon as it is ready.'),
        DeclareLaunchArgument('surge_enabled', default_value='false',
                              description='Switch on the surge-speed loop (force.x).'),
        DeclareLaunchArgument('controller_config', default_value=os.path.join(
            control_share, 'config', 'depth_heading_controller.yaml')),
        DeclareLaunchArgument('vehicle_params_file', default_value=default_veh),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sim_launch),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'allocator': 'true',
                              'vehicle_params_file': veh}.items(),
            condition=IfCondition(LaunchConfiguration('start_sim')),
        ),
        Node(
            package='rov_control', executable='ground_truth_state', output='screen',
            parameters=[{'use_sim_time': True,
                         'twist_frame': LaunchConfiguration('twist_frame')}],
            condition=LaunchConfigurationEquals('state_source', 'ground_truth'),
        ),
        Node(
            package='rov_control', executable='depth_heading_controller', output='screen',
            parameters=[LaunchConfiguration('controller_config'),
                        {'use_sim_time': True, 'vehicle_params_file': veh,
                         'autostart': LaunchConfiguration('autostart'),
                         'surge.enabled': ParameterValue(LaunchConfiguration('surge_enabled'),
                                                         value_type=bool)}],
        ),
    ])
