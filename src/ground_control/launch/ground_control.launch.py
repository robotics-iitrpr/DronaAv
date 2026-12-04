import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_PUBLISH_ALLOWLIST = ','.join([
    '/swarm/command:std_msgs/msg/String',
    '/swarm/mock_fault:std_msgs/msg/String',
    '/swarm/emergency_stop:std_msgs/msg/Empty',
    '/swarm/arm:std_msgs/msg/Bool',
    '/swarm/takeoff:std_msgs/msg/Empty',
    '/swarm/align:std_msgs/msg/Empty',
    '/swarm/start_wave:std_msgs/msg/Empty',
    '/swarm/hover_freeze:std_msgs/msg/Bool',
    '/swarm/land:std_msgs/msg/Empty',
    '/swarm/reset:std_msgs/msg/Empty',
    '/swarm/set_task:std_msgs/msg/String',
    '/swarm/set_num_drones:std_msgs/msg/Int32',
    '/swarm/preflight_ack:std_msgs/msg/String',
    '/swarm/bypass_localization:std_msgs/msg/Bool',
    '/swarm/motor_test:std_msgs/msg/String',
    '/swarm/preflight_dryrun:std_msgs/msg/String',
    '/aruco/floor_cal_cmd:std_msgs/msg/String',
    *[f'/d{i}_arm:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/d{i}_takeoff:std_msgs/msg/Empty' for i in range(1, 11)],
    *[f'/d{i}_land:std_msgs/msg/Empty' for i in range(1, 11)],
    *[f'/d{i}_bypass_localization:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/d{i}_motor_test:std_msgs/msg/String' for i in range(1, 11)],
    *[f'/d{i}_align_nose:std_msgs/msg/String' for i in range(1, 11)],
    *[f'/drone_{i}/enable:std_msgs/msg/Bool' for i in range(0, 10)],
    *[f'/X3_{i}/arm:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/X3_{i}/enable:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/X3_{i}_land:std_msgs/msg/Empty' for i in range(1, 11)],
])

DEFAULT_SERVICE_ALLOWLIST = ','.join([
    *[f'/d{i}_arm:std_srvs/srv/SetBool' for i in range(1, 11)],
    *[f'/d{i}_calibrate_acc:std_srvs/srv/Trigger' for i in range(1, 11)],
])


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('ground_control')
    default_cfg = os.path.join(pkg_share, 'config', 'preflight_config.yaml')

    ws_port_arg = DeclareLaunchArgument(
        'port',
        default_value='8765',
        description='Localhost port for the JSON WebSocket bridge',
    )
    video_port_arg = DeclareLaunchArgument(
        'video_port',
        default_value='8080',
        description='Localhost port for the MJPEG video server',
    )
    default_fps_arg = DeclareLaunchArgument(
        'default_fps',
        default_value='24',
        description='Default MJPEG streaming FPS (clamped to 5..30)',
    )
    enable_preflight_arg = DeclareLaunchArgument(
        'enable_preflight',
        default_value='true',
        description='Launch the Pre-Flight Validator & ROS 2 Pipeline Health node',
    )
    serve_static_ui_arg = DeclareLaunchArgument(
        'serve_static_ui',
        default_value='false',
        description='Serve built web_portal/dist (or zero-Node fallback console) on ui_port',
    )
    ui_port_arg = DeclareLaunchArgument(
        'ui_port',
        default_value='5173',
        description='HTTP port for static/fallback GCS Web UI when serve_static_ui:=true',
    )
    profile_arg = DeclareLaunchArgument(
        'profile',
        default_value='sim_circular_x3',
        description='Active validator profile (sim_circular_x3 | hardware_pluto | sim_aruco_line)',
    )
    num_drones_arg = DeclareLaunchArgument(
        'num_drones',
        default_value='4',
        description='Number of active swarm drones to audit',
    )
    mock_preflight_arg = DeclareLaunchArgument(
        'mock_preflight',
        default_value='false',
        description='Run preflight_validator in standalone synthetic scenario mode',
    )
    mock_scenario_arg = DeclareLaunchArgument(
        'mock_scenario',
        default_value='all_pass',
        description='Mock scenario name when mock_preflight:=true',
    )
    publish_allowlist_arg = DeclareLaunchArgument(
        'publish_allowlist',
        default_value=DEFAULT_PUBLISH_ALLOWLIST,
        description='Comma-separated ROS topics allowed for WebSocket publishing',
    )
    service_allowlist_arg = DeclareLaunchArgument(
        'service_allowlist',
        default_value=DEFAULT_SERVICE_ALLOWLIST,
        description='Comma-separated ROS services allowed for WebSocket invocation',
    )

    websocket_node = Node(
        package='ground_control',
        executable='websocket_server',
        name='ground_control_websocket_server',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'publish_allowlist': LaunchConfiguration('publish_allowlist'),
            'service_allowlist': LaunchConfiguration('service_allowlist'),
        }],
    )

    video_node = Node(
        package='ground_control',
        executable='video_server',
        name='ground_control_video_server',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('video_port'),
            'default_fps': LaunchConfiguration('default_fps'),
        }],
    )

    preflight_node = Node(
        package='ground_control',
        executable='preflight_validator',
        name='preflight_validator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_preflight')),
        parameters=[{
            'config_file': default_cfg,
            'profile': LaunchConfiguration('profile'),
            'num_drones': LaunchConfiguration('num_drones'),
            'mock_mode': LaunchConfiguration('mock_preflight'),
            'mock_scenario': LaunchConfiguration('mock_scenario'),
        }],
    )

    web_ui_node = Node(
        package='ground_control',
        executable='web_server',
        name='ground_control_web_server',
        output='screen',
        condition=IfCondition(LaunchConfiguration('serve_static_ui')),
        arguments=['--port', LaunchConfiguration('ui_port')],
    )

    return LaunchDescription([
        ws_port_arg,
        video_port_arg,
        default_fps_arg,
        enable_preflight_arg,
        serve_static_ui_arg,
        ui_port_arg,
        profile_arg,
        num_drones_arg,
        mock_preflight_arg,
        mock_scenario_arg,
        publish_allowlist_arg,
        service_allowlist_arg,
        websocket_node,
        video_node,
        preflight_node,
        web_ui_node,
    ])
