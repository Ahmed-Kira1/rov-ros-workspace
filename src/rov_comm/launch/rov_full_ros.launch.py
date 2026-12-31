"""Launch the full ROS 2 hardware loop: Vision Bridge + Arduino Mega Bridge + PID Pipe Controller."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("pi_url", default_value="http://10.10.10.1"),
        DeclareLaunchArgument("poll_hz", default_value="10.0"),
        DeclareLaunchArgument("autostart_pid", default_value="false"),
        DeclareLaunchArgument("depth_hold", default_value="false"),

        # 1. Vision bridge (Pi RealSense + YOLOv8n -> /rov/vision/pipe_offset & /rov/vision/annotated_image)
        Node(
            package="rov_vision",
            executable="pi_vision_bridge_node",
            name="pi_vision_bridge_node",
            output="screen",
            parameters=[{
                "pi_url": LaunchConfiguration("pi_url"),
                "poll_hz": LaunchConfiguration("poll_hz"),
            }],
        ),

        # 2. Hardware bridge (Pi <-> Arduino Mega 4x BTS7960 + Sensors)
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

        # 3. Closed-loop PID controller (/rov/vision/pipe_offset + /rov/mega/depth_cm -> /rov/cmd_wrench)
        Node(
            package="rov_comm",
            executable="rov_pid_pipe_node",
            name="rov_pid_pipe_node",
            output="screen",
            parameters=[{
                "autostart": LaunchConfiguration("autostart_pid"),
                "depth_hold": LaunchConfiguration("depth_hold"),
            }],
        ),
    ])
