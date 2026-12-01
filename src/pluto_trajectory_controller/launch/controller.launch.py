import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pluto_trajectory_controller.pid_config import ensure_config


def _launch_controllers(context):
    pid_config = ensure_config()
    num_drones = int(LaunchConfiguration('num_drones').perform(context))
    base_drone_id = int(LaunchConfiguration('drone_id').perform(context))
    gui_mode = LaunchConfiguration('launch_pid_gui').perform(context).strip().lower()
    bypass_odom = LaunchConfiguration('bypass_odom_to_arm').perform(context).strip().lower() in ('1', 'true', 'yes')

    ids = [base_drone_id] if num_drones <= 1 else list(range(1, num_drones + 1))
    nodes = []
    for did in ids:
        nodes.append(
            Node(
                package='pluto_trajectory_controller',
                executable='trajectory_controller',
                name=f'pluto_trajectory_controller_d{did}',
                output='screen',
                parameters=[pid_config, {
                    'drone_id': did,
                    'bypass_odom_to_arm': bypass_odom,
                }],
            )
        )

    want_gui = (
        gui_mode in ('1', 'true', 'yes')
        or (gui_mode == 'auto' and num_drones <= 1 and bool(os.environ.get('DISPLAY')))
    )
    if want_gui:
        nodes.append(
            Node(
                package='pluto_trajectory_controller',
                executable='pid_tuner_gui',
                name=f'pid_tuner_gui_d{ids[0]}',
                output='screen',
                parameters=[{
                    'drone_id': ids[0],
                    'controller_node_name': f'/pluto_trajectory_controller_d{ids[0]}',
                    'config_path': pid_config,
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
        DeclareLaunchArgument(
            'launch_pid_gui',
            default_value='auto',
            description="Launch live PID tuner GUI: 'auto' (single drone + DISPLAY), 'true', or 'false'",
        ),
        DeclareLaunchArgument(
            'bypass_odom_to_arm',
            default_value='false',
            description='Allow arming in place without /dN_odom localization (can also be toggled live via GCS)',
        ),
        OpaqueFunction(function=_launch_controllers),
    ])
