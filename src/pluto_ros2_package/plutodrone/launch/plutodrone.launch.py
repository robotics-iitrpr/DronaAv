from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_drones(context):

    num_drones = int(LaunchConfiguration('num_drones').perform(context))

    nodes = []

    for drone_id in range(1, num_drones + 1):

        nodes.append(
            Node(
                package='plutodrone',
                executable='plutonode',
                name=f'pluto_node_d{drone_id}',
                parameters=[{
                    'drone_id': drone_id,
                    'ip_address': LaunchConfiguration(
                        f'drone{drone_id}_ip_address'
                    ),
                }],
                output='screen',
            )
        )

    return nodes


def generate_launch_description():

    arguments = [
        DeclareLaunchArgument('num_drones', default_value='2'),
    ]

    for drone_id in range(1, 5):
        arguments.append(
            DeclareLaunchArgument(
                f'drone{drone_id}_ip_address',
                default_value='192.168.1.143'
            )
        )

    arguments.append(OpaqueFunction(function=launch_drones))

    return LaunchDescription(arguments)