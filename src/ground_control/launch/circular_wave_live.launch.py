from __future__ import annotations

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_sim_package() -> tuple[str, str]:
    for pkg_name in ('circular_wave_sim', 'drone_sim'):
        try:
            return pkg_name, get_package_share_directory(pkg_name)
        except PackageNotFoundError:
            continue
    raise PackageNotFoundError(
        "Neither 'circular_wave_sim' nor 'drone_sim' package was found in the sourced ROS 2 workspace."
    )


def generate_launch_description() -> LaunchDescription:
    sim_pkg_name, sim_share = _resolve_sim_package()
    ground_control_share = get_package_share_directory('ground_control')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='true',
        description='Run Gazebo server headless without opening a separate Gazebo GUI window',
    )
    show_hud_arg = DeclareLaunchArgument(
        'show_hud',
        default_value='false',
        description='Open standalone OpenCV HUD window alongside the Web Portal',
    )
    num_drones_arg = DeclareLaunchArgument(
        'num_drones',
        default_value='4',
        description='Number of quadrotors to spawn in the circular wave formation',
    )
    localization_arg = DeclareLaunchArgument(
        'localization',
        default_value='sim',
        description="Localization source: 'sim' (/X3_i/odometry) or 'vision' (/X3_i/vision/odom)",
    )
    task_mode_arg = DeclareLaunchArgument(
        'task_mode',
        default_value='circle_wave',
        description="Initial formation mode: 'circle_wave' or 'line_wave'",
    )
    enable_line_wave_arg = DeclareLaunchArgument(
        'enable_line_wave',
        default_value='true',
        description='Allow live /swarm/set_task switching into Task 1 Line Wave',
    )
    ws_port_arg = DeclareLaunchArgument(
        'port',
        default_value='8765',
        description='Localhost port for the JSON WebSocket telemetry/command bridge',
    )
    video_port_arg = DeclareLaunchArgument(
        'video_port',
        default_value='8080',
        description='Localhost port for the MJPEG overhead camera bridge',
    )

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'x3_sim.launch.py')
        ),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'show_hud': LaunchConfiguration('show_hud'),
            'num_drones': LaunchConfiguration('num_drones'),
            'localization': LaunchConfiguration('localization'),
        }.items(),
    )

    circular_wave_node = Node(
        package=sim_pkg_name,
        executable='circular_wave_generator',
        name='circular_structure_generator',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('num_drones'),
            'localization_source': LaunchConfiguration('localization'),
            'task_mode': LaunchConfiguration('task_mode'),
            'enable_line_wave': LaunchConfiguration('enable_line_wave'),
        }],
    )

    ground_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ground_control_share, 'launch', 'ground_control.launch.py')
        ),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'video_port': LaunchConfiguration('video_port'),
        }.items(),
    )

    return LaunchDescription([
        headless_arg,
        show_hud_arg,
        num_drones_arg,
        localization_arg,
        task_mode_arg,
        enable_line_wave_arg,
        ws_port_arg,
        video_port_arg,
        sim_launch,
        circular_wave_node,
        ground_control_launch,
    ])
