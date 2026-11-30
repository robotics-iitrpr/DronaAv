from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Starts the test logger. Included by every test launch file (hover, move_x, circular_wave).

    Each run is saved as <log_dir>/test_logger_<N>.csv, N auto-incremented.
    """
    drone_id_arg = DeclareLaunchArgument(
        'drone_id',
        default_value='1',
        description='Drone ID (1..4) used to namespace topics',
    )
    log_dir_arg = DeclareLaunchArgument(
        'log_dir',
        default_value='logger',
        description='Folder for test logs (relative to where you run ros2 launch)',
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

    return LaunchDescription([drone_id_arg, log_dir_arg, logger_node])
