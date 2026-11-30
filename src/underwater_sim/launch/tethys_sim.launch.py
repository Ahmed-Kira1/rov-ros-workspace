"""Launch the local Tethys AUV world in Gazebo Harmonic plus the ROS 2 bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('underwater_sim')

    gui = LaunchConfiguration('gui')
    bridge = LaunchConfiguration('bridge')
    world = LaunchConfiguration('world')
    verbosity = LaunchConfiguration('verbosity')

    server_only_flag = PythonExpression(["'' if '", gui, "'.lower() == 'true' else '-s '"])

    gz_sim = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={
            'gz_args': ['-r -v ', verbosity, ' ', server_only_flag, world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='tethys_bridge',
        parameters=[{
            'config_file': PathJoinSubstitution([pkg_share, 'config', 'bridge.yaml']),
            'use_sim_time': True,
        }],
        output='screen',
        condition=IfCondition(bridge),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo GUI. Use false for a headless server.'),
        DeclareLaunchArgument(
            'bridge', default_value='true',
            description='Start the ros_gz_bridge for odometry, clock and commands.'),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([pkg_share, 'worlds', 'tethys_auv.sdf']),
            description='Path to the SDF world file.'),
        DeclareLaunchArgument(
            'verbosity', default_value='3',
            description='Gazebo console verbosity (0-4).'),
        gz_sim,
        ros_gz_bridge,
    ])
