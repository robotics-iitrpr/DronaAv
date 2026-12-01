from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_controllers(context):
    num_drones = int(LaunchConfiguration('num_drones').perform(context))
    base_drone_id = int(LaunchConfiguration('drone_id').perform(context))

    ids = [base_drone_id] if num_drones <= 1 else list(range(1, num_drones + 1))
    nodes = []
    for did in ids:
        nodes.append(
            Node(
                package='pluto_trajectory_controller',
                executable='trajectory_controller',
                name=f'pluto_trajectory_controller_d{did}',
                output='screen',
                parameters=[{
                    'drone_id': did,
                }],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'drone_id',
            default_value='1',
            description='Drone ID (1..4) when num_drones == 1',
        ),
        DeclareLaunchArgument(
            'num_drones',
            default_value='1',
            description='Number of controller instances to launch (1 uses drone_id; >1 launches d1..dN)',
        ),
        OpaqueFunction(function=_launch_controllers),
    ])
