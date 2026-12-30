"""Short Classic pipeline inspection demo.

Starts navigation_classic on config/routes/pipeline_demo.yaml. /rov/state comes
from ground_truth_state (Gazebo ground truth). It is not /rov/localization/state.
Horizontal position, depth, heading, and surge in this demo are all simulation
ground truth.

  ros2 launch rov_control pipeline_mission.launch.py gui:=true autostart:=true
  ros2 service call /rov/navigation/start std_srvs/srv/Trigger
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    control_share = get_package_share_directory('rov_control')
    route = os.path.join(control_share, 'config', 'routes', 'pipeline_demo.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Start the Gazebo client.'),
        DeclareLaunchArgument('autostart', default_value='false',
                              description='Enable the controller as soon as it is ready.'),
        LogInfo(msg=(
            'pipeline_mission: /rov/state is Gazebo ground truth (simulation only), '
            'not /rov/localization/state. Horizontal position, depth, heading, and '
            'surge in this demo all come from that ground truth.')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(control_share, 'launch', 'navigation_classic.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'autostart': LaunchConfiguration('autostart'),
                'state_source': 'ground_truth',
                'route_file': route,
                'start_mode': 'approach',
            }.items(),
        ),
    ])
