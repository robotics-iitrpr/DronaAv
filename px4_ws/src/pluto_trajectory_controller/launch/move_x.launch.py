import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    vehicle_name_arg = DeclareLaunchArgument(
        'vehicle_name',
        default_value='x500_0',
        description='Gazebo vehicle name and localization topic namespace',
    )
    auto_arm_arg = DeclareLaunchArgument(
        'auto_arm',
        default_value='true',
        description='Request PX4 Offboard mode and arming when required state is fresh',
    )
    hover_thrust_arg = DeclareLaunchArgument(
        'hover_thrust',
        default_value='0.76',
        description='Normalized thrust calibrated for the PX4 Gazebo X500',
    )
    delta_x_arg = DeclareLaunchArgument('delta_x', default_value='0.40')
    z_hover_arg = DeclareLaunchArgument('z_hover', default_value='0.80')

    controller_node = Node(
        package='pluto_trajectory_controller',
        executable='trajectory_controller',
        name=['px4_trajectory_controller_', LaunchConfiguration('vehicle_name')],
        output='screen',
        parameters=[{
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'auto_arm': LaunchConfiguration('auto_arm'),
            'hover_thrust': LaunchConfiguration('hover_thrust'),
        }],
    )

    planner_node = Node(
        package='pluto_trajectory_controller',
        executable='move_x_planner',
        name=['move_x_planner_', LaunchConfiguration('vehicle_name')],
        output='screen',
        parameters=[{
            'vehicle_name': LaunchConfiguration('vehicle_name'),
            'delta_x': LaunchConfiguration('delta_x'),
            'z_hover': LaunchConfiguration('z_hover'),
        }],
    )

    logger_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('pluto_trajectory_controller'),
                'launch',
                'trajectory_logger.launch.py',
            )
        ),
        launch_arguments={'vehicle_name': LaunchConfiguration('vehicle_name')}.items(),
    )

    return LaunchDescription(
        [
            vehicle_name_arg,
            auto_arm_arg,
            hover_thrust_arg,
            delta_x_arg,
            z_hover_arg,
            controller_node,
            planner_node,
            logger_launch,
        ]
    )
