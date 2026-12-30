"""Launch the Raspberry Pi PipeSonar -> ROS 2 live bridge node.

Usage:
  ros2 launch rov_vision pi_bridge.launch.py
  ros2 launch rov_vision pi_bridge.launch.py pi_url:=http://10.10.10.1 poll_hz:=10.0
  ros2 launch rov_vision pi_bridge.launch.py pi_url:=http://10.42.0.1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "pi_url",
            default_value="http://10.10.10.1",
            description="Base URL of the Raspberry Pi PipeSonar dashboard (Ethernet: 10.10.10.1, Wi-Fi: 10.42.0.1).",
        ),
        DeclareLaunchArgument(
            "auto_discover",
            default_value="true",
            description="Automatically fall back between Ethernet (10.10.10.1) and PipeROV Wi-Fi (10.42.0.1).",
        ),
        DeclareLaunchArgument(
            "poll_hz",
            default_value="10.0",
            description="Polling rate in Hz for Pi status and frames.",
        ),
        DeclareLaunchArgument(
            "publish_camera_raw",
            default_value="true",
            description="Also publish the Pi frame to /rov/camera/image_raw.",
        ),
        Node(
            package="rov_vision",
            executable="pi_vision_bridge_node",
            name="pi_vision_bridge_node",
            output="screen",
            parameters=[{
                "pi_url": LaunchConfiguration("pi_url"),
                "auto_discover": LaunchConfiguration("auto_discover"),
                "poll_hz": LaunchConfiguration("poll_hz"),
                "publish_camera_raw": LaunchConfiguration("publish_camera_raw"),
            }],
        ),
    ])
