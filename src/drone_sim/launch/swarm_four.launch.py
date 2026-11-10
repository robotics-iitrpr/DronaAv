#!/usr/bin/env python3
import os
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node


def _launch_for_count(context, package_dir, package_prefix):
    count = int(context.launch_configurations['num_drones'])
    if not 1 <= count <= 50:
        raise RuntimeError('num_drones must be between 1 and 50 (DICT_4X4_50 supports IDs 0–49)')

    generated_dir = tempfile.mkdtemp(prefix=f'dronav_swarm_{count}_')
    models_dir = os.path.join(package_dir, 'models')
    generator = os.path.join(package_prefix, 'lib', 'drone_sim', 'swarm_world_generator.py')
    world_template = os.path.join(package_dir, 'worlds', 'swarm_four.sdf')
    model_template = os.path.join(package_dir, 'models', 'X3_1', 'model.sdf')
    subprocess.run([
        sys.executable, generator,
        '--num-drones', str(count),
        '--world-template', world_template,
        '--model-template', model_template,
        '--output-dir', generated_dir,
    ], check=True)

    world_file = os.path.join(generated_dir, 'swarm_world.sdf')
    config_file = os.path.join(generated_dir, 'gz_bridge.yaml')
    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_paths = [os.path.join(generated_dir, 'models'), models_dir]
    if existing_path:
        resource_paths.append(existing_path)
    gz_resource_path = ':'.join(resource_paths)

    return [
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
        SetEnvironmentVariable(name='GZ_SIM_VERSION', value='8'),
        ExecuteProcess(cmd=['gz', 'sim', '-v', '4', '-r', world_file], output='screen'),
        Node(
            package='ros_gz_bridge',
            executable='bridge_node',
            name='swarm_bridge',
            parameters=[{'config_file': config_file}],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='aruco_localizer.py',
            name='aruco_localizer',
            parameters=[{'num_drones': count}],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='swarm_camera_monitor.py',
            name='swarm_camera_monitor',
            parameters=[{'num_drones': count}],
            output='screen'
        ),
    ]


def generate_launch_description():
    package_dir = get_package_share_directory('drone_sim')
    package_prefix = get_package_prefix('drone_sim')
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_drones', default_value='4',
            description='Number of X3 drones and ArUco markers (1–50)'
        ),
        OpaqueFunction(function=lambda context: _launch_for_count(context, package_dir, package_prefix)),
    ])
