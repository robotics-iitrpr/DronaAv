from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    auto_arm_arg = DeclareLaunchArgument(
        "auto_arm",
        default_value="true",
        description="Request Offboard mode and arm each drone when its state is fresh",
    )
    hover_thrust_arg = DeclareLaunchArgument(
        "hover_thrust",
        default_value="0.76",
        description="Normalized thrust calibrated for the PX4 Gazebo X500",
    )
    z_hover_arg = DeclareLaunchArgument(
        "z_hover",
        default_value="0.8",
        description="Hover altitude in the localization world frame",
    )
    log_dir_arg = DeclareLaunchArgument(
        "log_dir",
        default_value="trajectory_logs",
        description="Base folder for per-drone CSV logs",
    )

    nodes = []
    for drone_id in range(4):
        vehicle_name = f"x500_{drone_id}"
        nodes.extend(
            [
                Node(
                    package="pluto_trajectory_controller",
                    executable="trajectory_controller",
                    name=f"px4_trajectory_controller_{vehicle_name}",
                    output="screen",
                    parameters=[
                        {
                            "vehicle_name": vehicle_name,
                            "auto_arm": LaunchConfiguration("auto_arm"),
                            "hover_thrust": LaunchConfiguration("hover_thrust"),
                        }
                    ],
                ),
                Node(
                    package="pluto_trajectory_controller",
                    executable="hover_planner",
                    name=f"hover_planner_{vehicle_name}",
                    output="screen",
                    parameters=[
                        {
                            "vehicle_name": vehicle_name,
                            "z_hover": LaunchConfiguration("z_hover"),
                        }
                    ],
                ),
                Node(
                    package="pluto_trajectory_controller",
                    executable="test_logger",
                    name=f"trajectory_logger_{vehicle_name}",
                    output="screen",
                    parameters=[
                        {
                            "vehicle_name": vehicle_name,
                            "log_dir": PathJoinSubstitution(
                                [
                                    LaunchConfiguration("log_dir"),
                                    f"drone_{drone_id}",
                                ]
                            ),
                        }
                    ],
                ),
            ]
        )

    return LaunchDescription(
        [auto_arm_arg, hover_thrust_arg, z_hover_arg, log_dir_arg, *nodes]
    )
