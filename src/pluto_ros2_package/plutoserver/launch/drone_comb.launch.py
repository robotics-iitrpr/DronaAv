from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    drone_id = LaunchConfiguration('drone_id')
    drone_id_parameter = ParameterValue(drone_id, value_type=int)

    return LaunchDescription([
        DeclareLaunchArgument(
            'drone_id',
            default_value='1',
            description='ID of the drone controlled by the keyboard nodes',
        ),
        Node(
            package='plutoserver',
            executable='keyCommand',
            name=['key_command_d', drone_id],
            parameters=[{'drone_id': drone_id_parameter}],
            output='screen',
        ),
        Node(
            package='plutoserver',
            executable='keyHandling',
            name=['key_handling_d', drone_id],
            parameters=[{'drone_id': drone_id_parameter}],
            output='screen',
        ),
    ])
