"""Unified 1..4 Drone Physical Pluto Hardware + Self-Healing Swarm + GCS Launch File.

Launches:
  - plutodrone + plutoserver (d1..dN) with unified /dN_fc_status, safe motor test & ACC cal
  - pluto_localization (single-node multi-marker ArUco tracking -> /d1..dN_odom + /overhead_camera/aruco_debug + /aruco/diagnostics)
  - pluto_trajectory_controller (d1..dN) using flight-validated controller_node PID & battery-comp rc_hover
  - circular_wave_sim/unified_healing_swarm (Task 1 Line Wave & Task 2 Circular Wave -> /d1..dN_trajectory_setpoint)
  - ground_control (WebSocket :8765, MJPEG :8080, Pre-Flight Validator profile:=hardware_pluto)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_nodes(context):
    num_drones = max(1, min(4, int(LaunchConfiguration('num_drones').perform(context))))
    task = LaunchConfiguration('task').perform(context)
    camera_topic = LaunchConfiguration('camera_topic').perform(context)
    camera_index = int(LaunchConfiguration('camera_index').perform(context))
    marker_ids = LaunchConfiguration('marker_ids').perform(context)
    marker_size_cm = float(LaunchConfiguration('marker_size_cm').perform(context))
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    use_camera_bridge = LaunchConfiguration('use_camera_bridge').perform(context).lower() == 'true'
    enable_planner = LaunchConfiguration('enable_planner').perform(context).lower() == 'true'

    actions = []

    if use_camera_bridge:
        actions.append(
            Node(
                package='camera_bridge',
                executable='camera_server',
                name='camera_bridge',
                parameters=[{'port': 8082}],
                output='screen',
            )
        )

    for did in range(1, num_drones + 1):
        ip = LaunchConfiguration(f'drone{did}_ip_address').perform(context)
        actions.append(
            Node(
                package='plutodrone',
                executable='plutonode',
                name=f'pluto_node_d{did}',
                parameters=[{'drone_id': did, 'ip_address': ip}],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='plutoserver',
                executable='plutoserver',
                name=f'pluto_server_d{did}',
                parameters=[{'drone_id': did}],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='pluto_trajectory_controller',
                executable='trajectory_controller',
                name=f'pluto_trajectory_controller_d{did}',
                parameters=[{'drone_id': did}],
                output='screen',
            )
        )

    actions.append(
        Node(
            package='pluto_localization',
            executable='aruco_localization',
            name='aruco_localization_swarm',
            parameters=[{
                'drone_id': 1,
                'marker_ids': marker_ids,
                'marker_size_cm': marker_size_cm,
                'camera_index': camera_index,
                'camera_topic': '/camera/image_raw' if (use_camera_bridge and not camera_topic) else camera_topic,
                'calibration_file': calibration_file,
                'headless': headless,
            }],
            output='screen',
        )
    )

    if enable_planner:
        actions.append(
            Node(
                package='circular_wave_sim',
                executable='unified_healing_swarm',
                name='unified_healing_swarm',
                parameters=[{
                    'task': task,
                    'num_drones': num_drones,
                    'localization_source': 'pluto',
                    'radius': 0.55,
                }],
                output='screen',
            )
        )

    gc_launch = os.path.join(
        get_package_share_directory('ground_control'),
        'launch',
        'ground_control.launch.py',
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gc_launch),
            launch_arguments={
                'port': '8765',
                'video_port': '8080',
                'profile': 'hardware_pluto',
                'num_drones': str(num_drones),
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_drones', default_value='4'),
        DeclareLaunchArgument('task', default_value='circular_wave', description='circular_wave | line_wave'),
        DeclareLaunchArgument('drone1_ip_address', default_value='192.168.1.101'),
        DeclareLaunchArgument('drone2_ip_address', default_value='192.168.1.102'),
        DeclareLaunchArgument('drone3_ip_address', default_value='192.168.1.103'),
        DeclareLaunchArgument('drone4_ip_address', default_value='192.168.1.104'),
        DeclareLaunchArgument('marker_ids', default_value='0,1,2,3'),
        DeclareLaunchArgument('marker_size_cm', default_value='8.5'),
        DeclareLaunchArgument('camera_index', default_value='2'),
        DeclareLaunchArgument('camera_topic', default_value=''),
        DeclareLaunchArgument('calibration_file', default_value='camera_calibration.npz'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_camera_bridge', default_value='false'),
        DeclareLaunchArgument('enable_planner', default_value='true'),
        OpaqueFunction(function=_build_nodes),
    ])
