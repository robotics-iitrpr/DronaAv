from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value='1',
        description='Drone ID (1..4) used to namespace topics and services',
    )

    controller_node = Node(
        package='pluto_trajectory_controller',
        executable='trajectory_controller',
        name=['pluto_trajectory_controller_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
        }],
    )

    return LaunchDescription([
        drone_id_arg,
        controller_node,
    ])
