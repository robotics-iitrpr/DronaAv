import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    sim_share = get_package_share_directory('circular_wave_sim')
    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Run Gazebo server headless without opening a separate Gazebo GUI window',
        ),
        DeclareLaunchArgument(
            'show_hud',
            default_value='false',
            description='Open standalone OpenCV HUD window alongside the Web Portal',
        ),
        DeclareLaunchArgument(
            'num_drones',
            default_value='4',
            description='Number of quadrotors to spawn in the Line Wave formation',
        ),
        DeclareLaunchArgument(
            'localization',
            default_value='sim',
            description="Localization source: 'sim' (/X3_i/odometry) or 'vision' (/X3_i/vision/odom)",
        ),
        DeclareLaunchArgument(
            'task',
            default_value='line_wave',
            description="Active swarm formation task: 'line_wave' or 'circular_wave'",
        ),
        DeclareLaunchArgument(
            'line_spacing',
            default_value='0.56',
            description='Inter-drone spacing d (m) for Task 1 Line Wave along X-axis (total span = (N-1)*d)',
        ),
        DeclareLaunchArgument(
            'line_axis_deg',
            default_value='0.0',
            description='Line Wave orientation angle in degrees (0.0 = +X, 90.0 = +Y)',
        ),
        DeclareLaunchArgument(
            'camera_wide_axis',
            default_value='Y_AXIS',
            description="World axis mapped to camera image width HFOV: 'Y_AXIS' or 'X_AXIS' (also accepts 'Y'/'X')",
        ),
        DeclareLaunchArgument(
            'z_base',
            default_value='1.30',
            description='Nominal formation altitude z_base (m)',
        ),
        DeclareLaunchArgument(
            'amplitude',
            default_value='0.25',
            description='Vertical traveling wave amplitude A (m)',
        ),
        DeclareLaunchArgument(
            'wave_cycles',
            default_value='0',
            description='Wave cycles before auto Safe Land (0 = continuous)',
        ),
        DeclareLaunchArgument(
            'wait_for_start_cmd',
            default_value='true',
            description='Hold drones grounded in READY_TO_START until Web Portal START_SWARM',
        ),
        DeclareLaunchArgument(
            'floor_z_threshold',
            default_value='0.12',
            description='Floor clearance Z threshold (m) for Branch A / touchdown latch',
        ),
        DeclareLaunchArgument(
            'd_safe_xy',
            default_value='0.40',
            description='Circular-Wave-only 2D XY planar separation guard (m)',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8765',
            description='Localhost port for the JSON WebSocket telemetry/command bridge',
        ),
        DeclareLaunchArgument(
            'video_port',
            default_value='8080',
            description='Localhost port for the MJPEG overhead camera bridge',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(sim_share, 'launch', 'unified_swarm_live.launch.py')
            ),
            launch_arguments={
                'headless': LaunchConfiguration('headless'),
                'show_hud': LaunchConfiguration('show_hud'),
                'num_drones': LaunchConfiguration('num_drones'),
                'localization': LaunchConfiguration('localization'),
                'task': LaunchConfiguration('task'),
                'line_spacing': LaunchConfiguration('line_spacing'),
                'line_axis_deg': LaunchConfiguration('line_axis_deg'),
                'camera_wide_axis': LaunchConfiguration('camera_wide_axis'),
                'z_base': LaunchConfiguration('z_base'),
                'amplitude': LaunchConfiguration('amplitude'),
                'wave_cycles': LaunchConfiguration('wave_cycles'),
                'wait_for_start_cmd': LaunchConfiguration('wait_for_start_cmd'),
                'floor_z_threshold': LaunchConfiguration('floor_z_threshold'),
                'd_safe_xy': LaunchConfiguration('d_safe_xy'),
                'port': LaunchConfiguration('port'),
                'video_port': LaunchConfiguration('video_port'),
            }.items(),
        ),
    ])
