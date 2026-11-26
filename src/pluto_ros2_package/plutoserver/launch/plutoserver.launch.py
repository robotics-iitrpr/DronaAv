from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='plutoserver',
            executable='plutoserver',
            name=f'pluto_server_d{drone_id}',
            parameters=[{'drone_id': drone_id}],
            output='screen',
        )
        for drone_id in range(1, 5)
    ])
