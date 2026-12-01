from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    controller_node = Node(
        package='pluto_trajectory_controller',
        executable='trajectory_controller',
        name=['pluto_trajectory_controller_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[pid_config, {
            'drone_id': LaunchConfiguration('drone_id'),
        }],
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

    return LaunchDescription([
        drone_id_arg,
        controller_node,
        pid_tuner_node,
    ])
