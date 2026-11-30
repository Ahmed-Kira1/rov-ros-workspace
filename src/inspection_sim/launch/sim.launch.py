"""Launch the pipeline inspection world, spawn the ROV, and start the ROS 2 interface.

Everything is generated from two parameter files:
  environment_file    (default: inspection_sim/config/environment.yaml)
  vehicle_params_file (default: rov_description/config/simple_rov.yaml)
The generated world, vehicle and bridge files are written to a temporary
directory whose path is printed at start-up.
"""

import os
import re
import subprocess
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Matches "gz sim server", "gz sim gui" and ".../bin/gz sim <args>".
GZ_SIM_PATTERN = r'(^|/)gz sim( |$)'


def running_gz_sims():
    result = subprocess.run(['pgrep', '-af', GZ_SIM_PATTERN], capture_output=True, text=True)
    return [line for line in result.stdout.splitlines() if re.search(GZ_SIM_PATTERN, line)]


def load_yaml(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def make_bridge_config(model_name, thrusters):
    entries = [
        {'ros_topic_name': '/clock', 'gz_topic_name': '/clock',
         'ros_type_name': 'rosgraph_msgs/msg/Clock', 'gz_type_name': 'gz.msgs.Clock',
         'direction': 'GZ_TO_ROS'},
        {'ros_topic_name': f'/{model_name}/odometry/ground_truth',
         'gz_topic_name': f'/model/{model_name}/odometry',
         'ros_type_name': 'nav_msgs/msg/Odometry', 'gz_type_name': 'gz.msgs.Odometry',
         'direction': 'GZ_TO_ROS'},
        {'ros_topic_name': f'/{model_name}/imu', 'gz_topic_name': f'/{model_name}/imu',
         'ros_type_name': 'sensor_msgs/msg/Imu', 'gz_type_name': 'gz.msgs.IMU',
         'direction': 'GZ_TO_ROS'},
    ]
    for t in thrusters:
        entries.append({
            'ros_topic_name': f"/{model_name}/thrusters/{t['name']}/cmd_thrust",
            'gz_topic_name': f"/model/{model_name}/joint/thruster_{t['name']}_joint/cmd_thrust",
            'ros_type_name': 'std_msgs/msg/Float64', 'gz_type_name': 'gz.msgs.Double',
            'direction': 'ROS_TO_GZ'})
    return entries


def launch_setup(context):
    others = running_gz_sims()
    if others:
        return [
            LogInfo(msg='Another Gazebo simulation is already running. Stop it first '
                        '(Ctrl+C in its terminal), then launch again. Running processes:\n  '
                        + '\n  '.join(others)),
            Shutdown(reason='another gz sim is running'),
        ]

    env_file = LaunchConfiguration('environment_file').perform(context)
    veh_file = LaunchConfiguration('vehicle_params_file').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    use_allocator = LaunchConfiguration('allocator').perform(context).lower() == 'true'
    pose = {k: LaunchConfiguration(k).perform(context) for k in ('x', 'y', 'z', 'R', 'P', 'Y')}

    env = load_yaml(env_file)
    veh = load_yaml(veh_file)
    model_name = veh['name']
    current = env['current']

    out_dir = tempfile.mkdtemp(prefix='inspection_sim_')
    world_path = os.path.join(out_dir, env['world_name'] + '.sdf')
    vehicle_path = os.path.join(out_dir, model_name + '.sdf')
    bridge_path = os.path.join(out_dir, 'bridge.yaml')

    world_xacro = os.path.join(get_package_share_directory('inspection_sim'),
                               'worlds', 'pipeline_baseline.sdf.xacro')
    vehicle_xacro = os.path.join(get_package_share_directory('rov_description'),
                                 'xacro', 'simple_rov.sdf.xacro')

    with open(world_path, 'w') as f:
        f.write(xacro.process_file(
            world_xacro, mappings={'environment_file': env_file}).toprettyxml(indent='  '))
    with open(vehicle_path, 'w') as f:
        f.write(xacro.process_file(vehicle_xacro, mappings={
            'params_file': veh_file,
            'water_density': str(env['water_density']),
            'current_x': str(current[0]),
            'current_y': str(current[1]),
            'current_z': str(current[2]),
        }).toprettyxml(indent='  '))
    with open(bridge_path, 'w') as f:
        yaml.safe_dump(make_bridge_config(model_name, veh['thrusters']), f, sort_keys=False)

    gz_args = f"-r -v 3 {'' if gui else '-s '}{world_path}"
    actions = [
        LogInfo(msg=f'Generated world, vehicle and bridge files in {out_dir}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            parameters=[{'world': env['world_name'], 'file': vehicle_path, 'name': model_name,
                         **{k: float(v) for k, v in pose.items()}}],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='rov_bridge',
            output='screen',
            parameters=[{'config_file': bridge_path, 'use_sim_time': True}],
        ),
    ]
    if use_allocator:
        actions.append(Node(
            package='rov_thrust_allocator', executable='thrust_allocator', output='screen',
            parameters=[{'vehicle_params_file': veh_file, 'use_sim_time': True}],
        ))
    return actions


def generate_launch_description():
    default_env = os.path.join(get_package_share_directory('inspection_sim'),
                               'config', 'environment.yaml')
    default_veh = os.path.join(get_package_share_directory('rov_description'),
                               'config', 'simple_rov.yaml')
    spawn_defaults = {'x': '0.0', 'y': '0.0', 'z': '-8.0', 'R': '0.0', 'P': '0.0', 'Y': '0.0'}

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='Start the Gazebo GUI (false = headless server).'),
        DeclareLaunchArgument('allocator', default_value='true',
                              description='Start the thrust allocator (/rov/cmd_wrench). '
                                          'Use false when commanding thrusters directly.'),
        DeclareLaunchArgument('environment_file', default_value=default_env),
        DeclareLaunchArgument('vehicle_params_file', default_value=default_veh),
        *[DeclareLaunchArgument(k, default_value=v,
                                description=f'Vehicle spawn pose {k} [m or rad]')
          for k, v in spawn_defaults.items()],
        OpaqueFunction(function=launch_setup),
    ])
