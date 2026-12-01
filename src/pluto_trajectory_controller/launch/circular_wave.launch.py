import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from pluto_trajectory_controller.pid_config import ensure_config


def generate_launch_description():
    pid_config = ensure_config()
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value='1',
        description='Drone ID (1..4) used to namespace topics and services',
    )
    radius_arg = DeclareLaunchArgument('radius', default_value='0.45')
    z_center_arg = DeclareLaunchArgument('z_center', default_value='1.0')
    wave_amp_arg = DeclareLaunchArgument('wave_amp', default_value='0.15')
    omega_arg = DeclareLaunchArgument('omega', default_value='0.65')

    controller_node = Node(
        package='pluto_trajectory_controller',
        executable='trajectory_controller',
        name=['pluto_trajectory_controller_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[pid_config, {'drone_id': LaunchConfiguration('drone_id')}],
    )

    pid_tuner_node = Node(
        package='pluto_trajectory_controller',
        executable='pid_tuner_gui',
        name=['pid_tuner_gui_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
            'controller_node_name': PythonExpression([
                "'/pluto_trajectory_controller_d", LaunchConfiguration('drone_id'), "'"
            ]),
            'config_path': pid_config,
        }],
    )

    planner_node = Node(
        package='pluto_trajectory_controller',
        executable='circular_wave_planner',
        name=['circular_wave_planner_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
            'radius': LaunchConfiguration('radius'),
            'z_center': LaunchConfiguration('z_center'),
            'wave_amp': LaunchConfiguration('wave_amp'),
            'omega': LaunchConfiguration('omega'),
        }],
    )

    logger_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('pluto_trajectory_controller'),
            'launch', 'test_logger.launch.py')),
        launch_arguments={'drone_id': LaunchConfiguration('drone_id')}.items(),
    )

    return LaunchDescription([
        drone_id_arg,
        radius_arg,
        z_center_arg,
        wave_amp_arg,
        omega_arg,
        controller_node,
        pid_tuner_node,
        planner_node,
        logger_launch,
    ])
