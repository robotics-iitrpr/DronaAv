from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from pluto_trajectory_controller.pid_config import resolve_output_dir


def generate_launch_description():
    """Starts the test logger + the PID tuner GUI. Included by every test launch file (hover, move_x, circular_wave).

    Each run is saved as <log_dir>/test_logger_<N>.csv, N auto-incremented.
    """
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value='1',
        description='Drone ID (1..4) used to namespace topics',
    )
    log_dir_arg = DeclareLaunchArgument(
        'log_dir',
        default_value=resolve_output_dir('logger'),
        description='Folder for test logs (defaults to <workspace>/logger)',
    )
    pid_gui_arg = DeclareLaunchArgument(
        'pid_gui',
        default_value='true',
        description='Open the live PID tuner window',
    )

    logger_node = Node(
        package='pluto_trajectory_controller',
        executable='test_logger',
        name=['test_logger_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
            'log_dir': LaunchConfiguration('log_dir'),
        }],
    )

    pid_gui_node = Node(
        package='pluto_trajectory_controller',
        executable='pid_tuner_gui',
        name=['pid_tuner_gui_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{'drone_id': LaunchConfiguration('drone_id')}],
        condition=IfCondition(LaunchConfiguration('pid_gui')),
    )

    return LaunchDescription([drone_id_arg, log_dir_arg, pid_gui_arg, logger_node, pid_gui_node])