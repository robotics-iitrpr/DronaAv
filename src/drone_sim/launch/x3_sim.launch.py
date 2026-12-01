import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('drone_sim')

    world_file = os.path.join(
        package_dir,
        'worlds',
        'multicopter_velocity_control.sdf'
    )

    models_dir = os.path.join(package_dir, 'models')

    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')

    gz_resource_path = (
        models_dir + ':' + existing_path
        if existing_path
        else models_dir
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=gz_resource_path
        ),

        ExecuteProcess(
            cmd=['gz', 'sim', '-v', '4', '-r', world_file],
            output='screen'
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='x3_gazebo_bridge',
            arguments=[
                '/X3/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist'
            ],
            output='screen'
        ),
    ])
