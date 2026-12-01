from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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
    *[f'/d{i}_arm:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/drone_{i}/enable:std_msgs/msg/Bool' for i in range(0, 10)],
    *[f'/X3_{i}/arm:std_msgs/msg/Bool' for i in range(1, 11)],
    *[f'/X3_{i}/enable:std_msgs/msg/Bool' for i in range(1, 11)],
])

DEFAULT_SERVICE_ALLOWLIST = ','.join([
    *[f'/d{i}_arm:std_srvs/srv/SetBool' for i in range(1, 11)],
])


def generate_launch_description() -> LaunchDescription:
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

    return LaunchDescription([
        ws_port_arg,
        video_port_arg,
        default_fps_arg,
        publish_allowlist_arg,
        service_allowlist_arg,
        websocket_node,
        video_node,
    ])
