import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('ground_control')
    default_cfg = os.path.join(pkg_share, 'config', 'preflight_thresholds.yaml')

    args = [
        DeclareLaunchArgument('port', default_value='8765',
                              description='WebSocket server port (127.0.0.1)'),
        DeclareLaunchArgument('http_port', default_value='8080',
                              description='Local HTTP port serving web/index.html (0 to disable)'),
        DeclareLaunchArgument('drone_ids', default_value='[1]',
                              description='List of drone IDs to validate, e.g. [1] or [1,2,3,4]'),
        DeclareLaunchArgument('config_file', default_value=default_cfg,
                              description='Path to preflight_thresholds.yaml'),
        DeclareLaunchArgument('log_dir', default_value='preflight_logs',
                              description='Directory for timestamped JSONL pre-flight/event logs'),
        DeclareLaunchArgument('strict_mode', default_value='false',
                              description='If true, WARNING checks also block arming'),
        DeclareLaunchArgument('allow_missing_fc_status', default_value='false',
                              description='Allow running without /dN_fc_status from updated plutodrone'),
        DeclareLaunchArgument('bench_only_mode', default_value='false',
                              description='true = validate Wi-Fi/FC hardware only (no camera/controller/planner); ARM is locked'),
        DeclareLaunchArgument('require_trajectory_path', default_value='true',
                              description='Require /dN_trajectory_path before GO verdict'),
        DeclareLaunchArgument('publish_allowlist', default_value='',
                              description='Extra comma-separated topics allowed for raw JSON publish'),
    ]

    ws_node = Node(
        package='ground_control',
        executable='websocket_server',
        name='ground_control_websocket_server',
        output='screen',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
            'http_port': ParameterValue(LaunchConfiguration('http_port'), value_type=int),
            'drone_ids': ParameterValue(LaunchConfiguration('drone_ids'), value_type=str),
            'config_file': ParameterValue(LaunchConfiguration('config_file'), value_type=str),
            'log_dir': ParameterValue(LaunchConfiguration('log_dir'), value_type=str),
            'strict_mode': ParameterValue(LaunchConfiguration('strict_mode'), value_type=bool),
            'allow_missing_fc_status': ParameterValue(LaunchConfiguration('allow_missing_fc_status'), value_type=bool),
            'bench_only_mode': ParameterValue(LaunchConfiguration('bench_only_mode'), value_type=bool),
            'require_trajectory_path': ParameterValue(LaunchConfiguration('require_trajectory_path'), value_type=bool),
            'publish_allowlist': ParameterValue(LaunchConfiguration('publish_allowlist'), value_type=str),
        }],
    )

    return LaunchDescription(args + [ws_node])
