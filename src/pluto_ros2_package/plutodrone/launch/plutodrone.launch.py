from launch.actions import DeclareLaunchArgument
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            f'drone{drone_id}_ip_address',
            default_value='192.168.1.143',
            description=f'IP address of drone {drone_id}',
        )
        for drone_id in range(1, 5)
    ] + [
        Node(
            package='plutodrone',
            executable='plutonode',
            name=f'pluto_node_d{drone_id}',
            parameters=[{
                'drone_id': drone_id,
                'ip_address': LaunchConfiguration(f'drone{drone_id}_ip_address'),
            }],
            output='screen',
        )
        for drone_id in range(1, 5)
    ])
