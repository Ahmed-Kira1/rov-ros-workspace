"""Launch the Gazebo Classic pipeline world and spawn the box ROV.

The vehicle SDF is generated from simple_rov_classic.sdf.xacro and the same
vehicle YAML the Harmonic model uses. Thruster forces are applied by
rov_gazebo_plugins (Classic ModelPlugin). Optionally starts the thrust allocator.
Does not start the Gazebo Sim (Harmonic) bridge.
"""

import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    gui = LaunchConfiguration('gui').perform(context)
    veh_file = LaunchConfiguration('vehicle_params_file').perform(context)
    use_allocator = LaunchConfiguration('allocator').perform(context).lower() == 'true'

    with open(veh_file, 'r') as f:
        veh = yaml.safe_load(f)
    model_name = veh['name']

    out_dir = tempfile.mkdtemp(prefix='inspection_sim_classic_')
    vehicle_path = os.path.join(out_dir, model_name + '.sdf')
    vehicle_xacro = os.path.join(
        get_package_share_directory('rov_description'),
        'xacro', 'simple_rov_classic.sdf.xacro')

    with open(vehicle_path, 'w') as f:
        f.write(xacro.process_file(
            vehicle_xacro, mappings={'params_file': veh_file}).toprettyxml(indent='  '))

    world_path = os.path.join(
        get_package_share_directory('inspection_sim'),
        'worlds', 'pipeline_classic.sdf')

    actions = [
        LogInfo(msg=f'Generated Classic vehicle SDF in {out_dir}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world_path, 'gui': gui}.items(),
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-entity', model_name,
                '-file', vehicle_path,
                '-x', '0', '-y', '0', '-z', '-8',
            ],
        ),
    ]
    if use_allocator:
        actions.append(Node(
            package='rov_thrust_allocator',
            executable='thrust_allocator',
            output='screen',
            parameters=[{'vehicle_params_file': veh_file, 'use_sim_time': True}],
        ))
    return actions


def generate_launch_description():
    default_veh = os.path.join(
        get_package_share_directory('rov_description'),
        'config', 'simple_rov.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Start the Gazebo client. false runs gzserver only.'),
        DeclareLaunchArgument(
            'allocator', default_value='true',
            description='Start the thrust allocator (/rov/cmd_wrench). '
                        'Use false when commanding thrusters directly.'),
        DeclareLaunchArgument(
            'vehicle_params_file', default_value=default_veh,
            description='Vehicle YAML. Geometry is shared with the Harmonic model.'),
        OpaqueFunction(function=launch_setup),
    ])
