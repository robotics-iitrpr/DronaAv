from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    return LaunchDescription([
        vehicle_name_arg,
        auto_arm_arg,
        hover_thrust_arg,
        controller_node,
    ])
