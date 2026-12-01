from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    vehicle_name_arg = DeclareLaunchArgument(
        "vehicle_name",
        default_value="x500_0",
        description="Gazebo vehicle name and localization topic namespace",
    )
    log_dir_arg = DeclareLaunchArgument(
        "log_dir",
        default_value="trajectory_logs",
        description="Folder for CSV logs, relative to the launch working directory",
    )

    logger_node = Node(
        package="pluto_trajectory_controller",
        executable="test_logger",
        name=["trajectory_logger_", LaunchConfiguration("vehicle_name")],
        output="screen",
        parameters=[
            {
                "vehicle_name": LaunchConfiguration("vehicle_name"),
                "log_dir": LaunchConfiguration("log_dir"),
            }
        ],
    )
    return LaunchDescription([vehicle_name_arg, log_dir_arg, logger_node])
