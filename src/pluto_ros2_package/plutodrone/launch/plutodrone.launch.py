from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _launch_nodes(context, *args, **kwargs):
    num_drones = int(context.launch_configurations.get('num_drones', '2'))
    num_drones = max(1, min(4, num_drones))

    nodes = []
    for drone_id in range(1, num_drones + 1):
        nodes.append(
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
        )
    return nodes


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'num_drones',
            default_value='2',
            description='Number of Pluto drones to connect (1..4)',
        ),
    ]
    for drone_id in range(1, 5):
        args.append(
            DeclareLaunchArgument(
                f'drone{drone_id}_ip_address',
                default_value='192.168.1.143',
                description=f'IP address of drone {drone_id}',
            )
        )
    args.append(OpaqueFunction(function=_launch_nodes))
    return LaunchDescription(args)
