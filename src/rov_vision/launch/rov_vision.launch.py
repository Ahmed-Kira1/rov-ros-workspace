"""Launch the ROV Vision pipeline defect detector node.

Usage:
  ros2 launch rov_vision rov_vision.launch.py
  ros2 launch rov_vision rov_vision.launch.py image_topic:=/rov/camera/image_raw pipe_detect_mode:=hybrid
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rov_vision")
    default_config = os.path.join(pkg_share, "config", "rov_vision.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=default_config,
            description="Path to the rov_vision YAML parameter file.",
        ),
        DeclareLaunchArgument(
            "image_topic",
            default_value="/rov/camera/image_raw",
            description="Input RGB/BGR camera image topic.",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="/rov/camera/depth/image_raw",
            description="Optional aligned depth image topic (16UC1 mm or 32FC1 m).",
        ),
        DeclareLaunchArgument(
            "pipe_detect_mode",
            default_value="auto",
            description="Pipe detection mode: auto, hybrid, color, model, or off.",
        ),
        Node(
            package="rov_vision",
            executable="rov_vision_node",
            name="rov_vision_node",
            output="screen",
            parameters=[
                LaunchConfiguration("config_file"),
                {
                    "image_topic": LaunchConfiguration("image_topic"),
                    "depth_topic": LaunchConfiguration("depth_topic"),
                    "pipe_detect_mode": LaunchConfiguration("pipe_detect_mode"),
                },
            ],
        ),
    ])
