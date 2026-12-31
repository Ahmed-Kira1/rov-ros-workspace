from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("pi_url", default_value="http://10.10.10.1"),
        DeclareLaunchArgument("poll_hz", default_value="10.0"),
        Node(
            package="rov_comm",
            executable="rov_mega_bridge_node",
            name="rov_mega_bridge_node",
            output="screen",
            parameters=[{
                "pi_url": LaunchConfiguration("pi_url"),
                "poll_hz": LaunchConfiguration("poll_hz"),
            }],
        ),
    ])
