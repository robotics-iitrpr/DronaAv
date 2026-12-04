import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    sim_share = get_package_share_directory('circular_wave_sim')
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
        description="Active swarm formation task: 'line_wave' or 'circular_wave'",
    )
    task_mode_arg = DeclareLaunchArgument(
        'task_mode',
        default_value='',
        description="Backward-compatible alias for 'task' ('line_wave' or 'circle_wave')",
    )
    enable_line_wave_arg = DeclareLaunchArgument(
        'enable_line_wave',
        default_value='true',
        description='Allow live /swarm/set_task switching into Task 1 Line Wave',
    )
    line_spacing_arg = DeclareLaunchArgument(
        'line_spacing',
        default_value='0.56',
        description='Inter-drone spacing d (m) for Task 1 Line Wave along X-axis (total span = (N-1)*d)',
    )
    line_axis_deg_arg = DeclareLaunchArgument(
        'line_axis_deg',
        default_value='0.0',
        description='Line Wave orientation angle in degrees (0.0 = +X, 90.0 = +Y)',
    )
    camera_wide_axis_arg = DeclareLaunchArgument(
        'camera_wide_axis',
        default_value='Y_AXIS',
        description="World axis mapped to camera image width HFOV: 'Y_AXIS' or 'X_AXIS' (also accepts 'Y'/'X')",
    )
    radius_arg = DeclareLaunchArgument(
        'radius',
        default_value='0.0',
        description='Requested Circular Wave radius R (m) (0.0 = automatic collision-safe table)',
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
    wave_cycles_arg = DeclareLaunchArgument(
        'wave_cycles',
        default_value='0',
        description='Wave cycles before auto Safe Land (0 = continuous)',
    )
    wait_for_start_cmd_arg = DeclareLaunchArgument(
        'wait_for_start_cmd',
        default_value='true',
        description='Hold drones grounded in READY_TO_START until Web Portal START_SWARM (or /swarm/takeoff)',
    )
    floor_z_threshold_arg = DeclareLaunchArgument(
        'floor_z_threshold',
        default_value='0.12',
        description='Floor clearance Z threshold (m) for KILL_AND_CLEAR Branch A / single-drone touchdown (-1.0 = localization auto)',
    )
    d_safe_xy_arg = DeclareLaunchArgument(
        'd_safe_xy',
        default_value='0.40',
        description='Circular-Wave-only 2D XY planar minimum separation guard (m, >= 0.35)',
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
        package='circular_wave_sim',
        executable='unified_healing_swarm',
        name='unified_healing_swarm',
        output='screen',
        parameters=[{
            'num_drones': LaunchConfiguration('num_drones'),
            'localization_source': LaunchConfiguration('localization'),
            'task': LaunchConfiguration('task'),
            'task_mode': LaunchConfiguration('task_mode'),
            'enable_line_wave': LaunchConfiguration('enable_line_wave'),
            'line_spacing': LaunchConfiguration('line_spacing'),
            'line_axis_deg': LaunchConfiguration('line_axis_deg'),
            'camera_wide_axis': LaunchConfiguration('camera_wide_axis'),
            'radius': LaunchConfiguration('radius'),
            'z_base': LaunchConfiguration('z_base'),
            'amplitude': LaunchConfiguration('amplitude'),
            'wave_cycles': LaunchConfiguration('wave_cycles'),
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
        camera_wide_axis_arg,
        radius_arg,
        z_base_arg,
        amplitude_arg,
        wave_cycles_arg,
        wait_for_start_cmd_arg,
        floor_z_threshold_arg,
        d_safe_xy_arg,
        ws_port_arg,
        video_port_arg,
        sim_launch,
        swarm_node,
        ground_control_launch,
    ])
