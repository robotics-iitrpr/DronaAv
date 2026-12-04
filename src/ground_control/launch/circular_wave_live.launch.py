import os
from typing import Tuple

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_sim_package() -> Tuple[str, str]:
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
        description='Number of quadrotors to spawn in the swarm formation',
    )
    localization_arg = DeclareLaunchArgument(
        'localization',
        default_value='sim',
        description="Localization source: 'sim' (/X3_i/odometry) or 'vision' (/X3_i/vision/odom)",
    )
    task_arg = DeclareLaunchArgument(
        'task',
        default_value='circular_wave',
        description="Initial formation task: 'circular_wave' or 'line_wave'",
    )
    task_mode_arg = DeclareLaunchArgument(
        'task_mode',
        default_value='',
        description="Backward-compatible alias for 'task' ('circle_wave' or 'line_wave')",
    )
    enable_line_wave_arg = DeclareLaunchArgument(
        'enable_line_wave',
        default_value='true',
        description='Allow live /swarm/set_task switching into Task 1 Line Wave',
    )
    line_spacing_arg = DeclareLaunchArgument(
        'line_spacing',
        default_value='0.56',
        description='Inter-drone spacing d (m) for Task 1 Line Wave along X-axis (0.56 m fits Gazebo 4:3 X-VFOV)',
    )
    line_axis_deg_arg = DeclareLaunchArgument(
        'line_axis_deg',
        default_value='0.0',
        description='Line Wave orientation angle in degrees (0.0 = +X, 90.0 = +Y)',
    )
    z_base_arg = DeclareLaunchArgument(
        'z_base',
        default_value='1.30',
        description='Nominal formation altitude z_base (m)',
    )
    amplitude_arg = DeclareLaunchArgument(
        'amplitude',
        default_value='0.25',
        description='Vertical traveling wave amplitude A (m)',
    )
    camera_wide_axis_arg = DeclareLaunchArgument(
        'camera_wide_axis',
        default_value='Y_AXIS',
        description="World axis mapped to camera image width HFOV: 'Y_AXIS' or 'X_AXIS' (also accepts 'Y'/'X')",
    )
    camera_aspect_ratio_arg = DeclareLaunchArgument(
        'camera_aspect_ratio',
        default_value='1.3333333333',
        description='Camera width/height aspect ratio (4/3 = 1.3333 for swarm_four.sdf)',
    )
    wait_for_start_cmd_arg = DeclareLaunchArgument(
        'wait_for_start_cmd',
        default_value='true',
        description='Hold drones grounded in READY_TO_START until Web Portal START_SWARM',
    )
    floor_z_threshold_arg = DeclareLaunchArgument(
        'floor_z_threshold',
        default_value='0.12',
        description='Floor clearance Z threshold (m) for Branch A / touchdown latch',
    )
    d_safe_xy_arg = DeclareLaunchArgument(
        'd_safe_xy',
        default_value='0.40',
        description='Circular-Wave-only 2D XY planar separation guard (m)',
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

    swarm_node = Node(
        package=sim_pkg_name,
        executable='unified_healing_swarm',
        name='unified_healing_swarm',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('num_drones'),
            'localization_source': LaunchConfiguration('localization'),
            'task': LaunchConfiguration('task'),
            'task_mode': LaunchConfiguration('task_mode'),
            'enable_line_wave': LaunchConfiguration('enable_line_wave'),
            'line_spacing': ParameterValue(LaunchConfiguration('line_spacing'), value_type=float),
            'line_axis_deg': ParameterValue(LaunchConfiguration('line_axis_deg'), value_type=float),
            'z_base': ParameterValue(LaunchConfiguration('z_base'), value_type=float),
            'amplitude': ParameterValue(LaunchConfiguration('amplitude'), value_type=float),
            'camera_wide_axis': LaunchConfiguration('camera_wide_axis'),
            'camera_aspect_ratio': ParameterValue(LaunchConfiguration('camera_aspect_ratio'), value_type=float),
            'wait_for_start_cmd': ParameterValue(LaunchConfiguration('wait_for_start_cmd'), value_type=bool),
            'floor_z_threshold': ParameterValue(LaunchConfiguration('floor_z_threshold'), value_type=float),
            'd_safe_xy': ParameterValue(LaunchConfiguration('d_safe_xy'), value_type=float),
        }],
    )

    ground_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ground_control_share, 'launch', 'ground_control.launch.py')
        ),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'video_port': LaunchConfiguration('video_port'),
            'num_drones': LaunchConfiguration('num_drones'),
            'profile': 'sim_circular_x3',
        }.items(),
    )

    return LaunchDescription([
        headless_arg,
        show_hud_arg,
        num_drones_arg,
        localization_arg,
        task_arg,
        task_mode_arg,
        enable_line_wave_arg,
        line_spacing_arg,
        line_axis_deg_arg,
        z_base_arg,
        amplitude_arg,
        camera_wide_axis_arg,
        camera_aspect_ratio_arg,
        wait_for_start_cmd_arg,
        floor_z_threshold_arg,
        d_safe_xy_arg,
        ws_port_arg,
        video_port_arg,
        sim_launch,
        swarm_node,
        ground_control_launch,
    ])
