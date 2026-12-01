import os
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    package_dir = get_package_share_directory('circular_wave_sim')
    package_prefix = get_package_prefix('circular_wave_sim')

    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    num_drones = int(LaunchConfiguration('num_drones').perform(context))
    localization = LaunchConfiguration('localization').perform(context).lower()
    show_hud_raw = LaunchConfiguration('show_hud').perform(context).lower()
    show_hud = (show_hud_raw in ('true', '1', 'yes')) and (not headless)
    enable_hw_bridges = (
        LaunchConfiguration('enable_hardware_bridges').perform(context).lower()
        in ('true', '1', 'yes')
    )

    models_dir = os.path.join(package_dir, 'models')
    resource_dirs = [models_dir]

    if num_drones == 4:
        world_file = os.path.join(package_dir, 'worlds', 'swarm_four.sdf')
        bridge_config = os.path.join(package_dir, 'config', 'gz_bridge_swarm.yaml')
    else:
        generated_dir = tempfile.mkdtemp(prefix=f'swarm_sim_{num_drones}_')
        generator_script = os.path.join(
            package_prefix, 'lib', 'circular_wave_sim', 'swarm_world_generator.py'
        )
        world_template = os.path.join(package_dir, 'worlds', 'swarm_four.sdf')
        model_template = os.path.join(models_dir, 'X3_1', 'model.sdf')
        subprocess.run(
            [
                sys.executable,
                generator_script,
                '--num-drones', str(num_drones),
                '--world-template', world_template,
                '--model-template', model_template,
                '--output-dir', generated_dir,
            ],
            check=True,
        )
        world_file = os.path.join(generated_dir, 'swarm_world.sdf')
        bridge_config = os.path.join(generated_dir, 'gz_bridge.yaml')
        resource_dirs.insert(0, os.path.join(generated_dir, 'models'))

    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if existing_path:
        resource_dirs.append(existing_path)
    gz_resource_path = ':'.join(resource_dirs)

    start_gazebo_script = os.path.join(
        package_prefix, 'lib', 'circular_wave_sim', 'start_gazebo.sh'
    )
    headless_arg = 'true' if headless else 'false'
    gz_env = {
        'GZ_SIM_RESOURCE_PATH': gz_resource_path,
        'GZ_IP': '127.0.0.1',
        'GZ_PARTITION': 'swarm_sim',
    }

    actions = [
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
        SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1'),
        SetEnvironmentVariable(name='GZ_PARTITION', value='swarm_sim'),
        ExecuteProcess(
            cmd=['bash', start_gazebo_script, world_file, headless_arg],
            additional_env=gz_env,
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='bridge_node',
            name='x3_swarm_gazebo_bridge',
            parameters=[{'config_file': bridge_config}],
            additional_env=gz_env,
            output='screen',
        ),
        Node(
            package='circular_wave_sim',
            executable='x3_swarm_gazebo_controller.py',
            name='x3_swarm_gazebo_controller',
            parameters=[{
                'num_drones': num_drones,
                'localization_source': localization,
            }],
            output='screen',
        ),
    ]

    if show_hud or localization == 'vision':
        if num_drones == 4:
            cam_topics = ['/overhead_camera/image']
            cam_positions = [0.0, 0.0, 3.048]
        else:
            cam_topics = ['/overhead_camera/image', '/overhead_camera_2/image']
            cam_positions = [-0.30, 0.0, 3.048, 0.30, 0.0, 3.048]

        actions.append(
            Node(
                package='circular_wave_sim',
                executable='aruco_odometry_bridge',
                name='aruco_vision_hud_bridge',
                additional_env=gz_env,
                parameters=[{
                    'num_drones': num_drones,
                    'use_mock': False,
                    'use_gazebo_vision': True,
                    'show_gui': show_hud,
                    'world_name': 'swarm_four',
                    'image_topics': cam_topics,
                    'camera_positions': cam_positions,
                }],
                output='screen',
            )
        )

    if enable_hw_bridges:
        actions.extend([
            Node(
                package='circular_wave_sim',
                executable='pluto_cascaded_rc_controller',
                name='pluto_cascaded_rc_controller',
                parameters=[{
                    'num_drones': num_drones,
                    'localization_source': localization,
                }],
                output='screen',
            ),
            Node(
                package='circular_wave_sim',
                executable='px4_rpyt_bridge',
                name='px4_rpyt_bridge',
                parameters=[{
                    'num_drones': num_drones,
                    'localization_source': localization,
                }],
                output='screen',
            ),
        ])

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server headless (-s) without GUI window.',
        ),
        DeclareLaunchArgument(
            'num_drones',
            default_value='4',
            description='Number of Pluto-scaled X3 quadrotors to spawn (1-50).',
        ),
        DeclareLaunchArgument(
            'localization',
            default_value='sim',
            description="Feedback source: 'sim' (Gazebo ground truth) or 'vision' (overhead ArUco PnP).",
        ),
        DeclareLaunchArgument(
            'show_hud',
            default_value='true',
            description='Open the live Overhead ArUco Camera & Circular Wave HUD window.',
        ),
        DeclareLaunchArgument(
            'enable_hardware_bridges',
            default_value='true',
            description='Run cascaded MagisV2 RC controller and PX4 NED attitude bridge alongside Gazebo.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
