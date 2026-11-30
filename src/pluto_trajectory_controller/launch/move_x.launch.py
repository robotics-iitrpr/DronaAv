import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value='1',
        description='Drone ID (1..4) used to namespace topics and services',
    )
    delta_x_arg = DeclareLaunchArgument('delta_x', default_value='0.40')
    z_hover_arg = DeclareLaunchArgument('z_hover', default_value='0.80')

    controller_node = Node(
        package='pluto_trajectory_controller',
        executable='trajectory_controller',
        name=['pluto_trajectory_controller_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{'drone_id': LaunchConfiguration('drone_id')}],
    )

    planner_node = Node(
        package='pluto_trajectory_controller',
        executable='move_x_planner',
        name=['move_x_planner_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
            'delta_x': LaunchConfiguration('delta_x'),
            'z_hover': LaunchConfiguration('z_hover'),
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
        delta_x_arg,
        z_hover_arg,
        controller_node,
        planner_node,
        logger_launch,
    ])