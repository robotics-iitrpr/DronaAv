"""Unified 1..4 Drone Physical Pluto Hardware + Self-Healing Swarm + GCS Launch File.

Launches:
  - plutodrone + plutoserver (d1..dN) with unified /dN_fc_status, safe motor test & ACC cal
  - pluto_localization (single-node multi-marker ArUco tracking -> /d1..dN_odom + /overhead_camera/aruco_debug + /aruco/diagnostics)
  - pluto_trajectory_controller (d1..dN) using flight-validated controller_node PID & battery-comp rc_hover
  - circular_wave_sim/unified_healing_swarm (Task 1 Line Wave & Task 2 Circular Wave -> /d1..dN_trajectory_setpoint)
  - ground_control (WebSocket :8765, MJPEG :8080, Pre-Flight Validator profile:=hardware_pluto)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

try:
    from camera_calibration.paths import resolve_project_path
except ImportError:
    def resolve_project_path(path, default_subdir='config'):
        """Fallback workspace-aware path resolver when camera_calibration.paths is unavailable."""
        raw = os.path.expanduser(str(path or '').strip())
        if not raw or os.path.isabs(raw):
            return raw

        roots = []
        for var in ('DRONAAV_ROOT', 'DRONAAV_WS', 'DRONAAV_CONFIG_DIR'):
            val = os.environ.get(var, '').strip()
            if val:
                p = os.path.abspath(os.path.expanduser(val))
                if var == 'DRONAAV_CONFIG_DIR':
                    roots.append(os.path.dirname(p))
                roots.append(p)
        if not roots:
            for base in (os.path.dirname(os.path.realpath(__file__)), os.getcwd()):
                cur = os.path.abspath(base)
                while True:
                    if os.path.isdir(os.path.join(cur, 'src', 'bringup')) or (
                        os.path.isdir(os.path.join(cur, 'config')) and os.path.isdir(os.path.join(cur, 'src'))
                    ):
                        roots.append(cur)
                        break
                    parent = os.path.dirname(cur)
                    if parent == cur:
                        break
                    cur = parent
            roots.append(os.getcwd())

        for root in roots:
            cand = os.path.abspath(os.path.join(root, raw))
            if os.path.isfile(cand):
                return cand
        base_root = roots[0] if roots else os.getcwd()
        if os.path.dirname(raw):
            return os.path.abspath(os.path.join(base_root, raw))
        target_dir = os.path.join(base_root, default_subdir) if default_subdir else base_root
        return os.path.abspath(os.path.join(target_dir, os.path.basename(raw) or raw))


def _resolve_pid_config_list():
    try:
        from pluto_trajectory_controller.pid_config import ensure_config
        return [ensure_config()]
    except ImportError:
        path = os.path.expanduser('~/.ros/pluto_trajectory_controller/pid_gains.yaml')
        return [path] if os.path.isfile(path) else []


def _build_nodes(context):
    num_drones = max(1, min(4, int(LaunchConfiguration('num_drones').perform(context))))
    task = LaunchConfiguration('task').perform(context)
    z_base = float(LaunchConfiguration('z_base').perform(context))
    radius = float(LaunchConfiguration('radius').perform(context))
    camera_topic = LaunchConfiguration('camera_topic').perform(context)
    camera_index = int(LaunchConfiguration('camera_index').perform(context))
    camera_device = LaunchConfiguration('camera_device').perform(context)
    marker_ids = LaunchConfiguration('marker_ids').perform(context).strip()
    if not marker_ids:
        # Keep the marker map consistent with the requested swarm size.
        marker_ids = ','.join(str(marker_id) for marker_id in range(num_drones))
    marker_size_cm = float(LaunchConfiguration('marker_size_cm').perform(context))
    calibration_file = LaunchConfiguration('calibration_file').perform(context)
    camera_settings_file = LaunchConfiguration('camera_settings_file').perform(context)
    floor_calibration_file = LaunchConfiguration('floor_calibration_file').perform(context)
    north_angle_deg = float(LaunchConfiguration('north_angle_deg').perform(context))
    marker_nose_deg = float(LaunchConfiguration('marker_nose_deg').perform(context))
    roi_size_px = int(LaunchConfiguration('roi_size_px').perform(context))
    corner_refine = LaunchConfiguration('corner_refine').perform(context)
    restore_camera_settings = (
        LaunchConfiguration('restore_camera_settings').perform(context).lower() == 'true'
    )
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    use_odom_yaw = LaunchConfiguration('use_odom_yaw').perform(context).lower() == 'true'
    require_takeoff_to_fly = (
        LaunchConfiguration('require_takeoff_to_fly').perform(context).lower() == 'true'
    )
    telemetry_poll_divider = int(LaunchConfiguration('telemetry_poll_divider').perform(context))
    use_camera_bridge = LaunchConfiguration('use_camera_bridge').perform(context).lower() == 'true'
    enable_planner = LaunchConfiguration('enable_planner').perform(context).lower() == 'true'
    serve_static_ui = LaunchConfiguration('serve_static_ui').perform(context)
    ui_port = LaunchConfiguration('ui_port').perform(context)
    pid_params = _resolve_pid_config_list()

    actions = []

    if use_camera_bridge:
        actions.append(
            Node(
                package='camera_bridge',
                executable='camera_server',
                name='camera_bridge',
                parameters=[{'port': 8082}],
                output='screen',
            )
        )

    for did in range(1, num_drones + 1):
        ip = LaunchConfiguration(f'drone{did}_ip_address').perform(context)
        rc_hover = int(LaunchConfiguration(f'drone{did}_rc_hover').perform(context))
        actions.append(
            Node(
                package='plutodrone',
                executable='plutonode',
                name=f'pluto_node_d{did}',
                parameters=[{
                    'drone_id': did,
                    'ip_address': ip,
                    'telemetry_poll_divider': telemetry_poll_divider,
                }],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='plutoserver',
                executable='plutoserver',
                name=f'pluto_server_d{did}',
                parameters=[{'drone_id': did}],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='pluto_trajectory_controller',
                executable='trajectory_controller',
                name=f'pluto_trajectory_controller_d{did}',
                parameters=pid_params + [{
                    'drone_id': did,
                    'rc_hover': rc_hover,
                    'use_odom_yaw': use_odom_yaw,
                    # Optional gate: true holds motors idle until /swarm/takeoff.
                    'require_takeoff_to_fly': require_takeoff_to_fly,
                }],
                output='screen',
            )
        )

    actions.append(
        Node(
            package='pluto_localization',
            executable='aruco_localization',
            name='aruco_localization_swarm',
            parameters=[{
                'drone_id': 1,
                'marker_ids': marker_ids,
                'marker_size_cm': marker_size_cm,
                'camera_index': camera_index,
                'camera_device': camera_device,
                'camera_topic': '/camera/image_raw' if (use_camera_bridge and not camera_topic) else camera_topic,
                'calibration_file': calibration_file,
                'camera_settings_file': camera_settings_file,
                'floor_calibration_file': floor_calibration_file,
                'north_angle_deg': north_angle_deg,
                'marker_nose_deg': marker_nose_deg,
                'roi_size_px': roi_size_px,
                'corner_refine': corner_refine,
                'restore_camera_settings': restore_camera_settings,
                'headless': headless,
            }],
            output='screen',
        )
    )

    if enable_planner:
        actions.append(
            Node(
                package='circular_wave_sim',
                executable='unified_healing_swarm',
                name='unified_healing_swarm',
                parameters=[{
                    'task': task,
                    'num_drones': num_drones,
                    'drone_prefix': 'd',
                    'localization_source': 'pluto',
                    'require_arm_for_takeoff': True,
                    'z_base': z_base,
                    # 0 = automatic collision-safe R(N): 0.50 / 0.65 / 0.80 m.
                    'radius': radius,
                }],
                output='screen',
            )
        )

    gc_launch = os.path.join(
        get_package_share_directory('ground_control'),
        'launch',
        'ground_control.launch.py',
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gc_launch),
            launch_arguments={
                'port': '8765',
                'video_port': '8080',
                'profile': 'hardware_pluto',
                'num_drones': str(num_drones),
                'serve_static_ui': serve_static_ui,
                'ui_port': ui_port,
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_drones', default_value='4'),
        DeclareLaunchArgument('task', default_value='hover', description='hover | move_x | line_wave | circular_wave'),
        DeclareLaunchArgument('z_base', default_value='0.50', description='Nominal hover/formation height (m)'),
        DeclareLaunchArgument('radius', default_value='0.0',
                              description='Circle radius in m; 0 selects the collision-safe R(N) schedule'),
        DeclareLaunchArgument('drone1_ip_address', default_value='192.168.1.101'),
        DeclareLaunchArgument('drone2_ip_address', default_value='192.168.1.102'),
        DeclareLaunchArgument('drone3_ip_address', default_value='192.168.1.103'),
        DeclareLaunchArgument('drone4_ip_address', default_value='192.168.1.104'),
        DeclareLaunchArgument('drone1_rc_hover', default_value='1730'),
        DeclareLaunchArgument('drone2_rc_hover', default_value='1730'),
        DeclareLaunchArgument('drone3_rc_hover', default_value='1730'),
        DeclareLaunchArgument('drone4_rc_hover', default_value='1730'),
        DeclareLaunchArgument('marker_ids', default_value='',
                              description='CSV marker IDs for d1..dN; empty derives 0..N-1'),
        DeclareLaunchArgument('marker_size_cm', default_value='8.5'),
        DeclareLaunchArgument('camera_index', default_value='2'),
        DeclareLaunchArgument('camera_device', default_value=''),
        DeclareLaunchArgument('camera_topic', default_value=''),
        DeclareLaunchArgument(
            'calibration_file',
            default_value=resolve_project_path('config/camera_calibration.npz'),
            description='Absolute camera calibration NPZ (defaults to <workspace>/config)'),
        DeclareLaunchArgument(
            'camera_settings_file',
            default_value=resolve_project_path('config/camera_settings.yaml'),
            description='Absolute YAML with saved V4L2 camera controls'),
        DeclareLaunchArgument(
            'floor_calibration_file',
            default_value=resolve_project_path('floor_calibration.json', default_subdir=''),
            description='Absolute JSON used to persist floor calibration'),
        DeclareLaunchArgument('north_angle_deg', default_value='0.0'),
        DeclareLaunchArgument('marker_nose_deg', default_value='90.0'),
        DeclareLaunchArgument('roi_size_px', default_value='220'),
        DeclareLaunchArgument('corner_refine', default_value='apriltag'),
        DeclareLaunchArgument('restore_camera_settings', default_value='true'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('use_odom_yaw', default_value='true'),
        DeclareLaunchArgument('require_takeoff_to_fly', default_value='false',
                              description='Optionally keep motors at idle after ARM until /swarm/takeoff'),
        DeclareLaunchArgument('telemetry_poll_divider', default_value='3'),
        DeclareLaunchArgument('use_camera_bridge', default_value='false'),
        DeclareLaunchArgument('enable_planner', default_value='true'),
        DeclareLaunchArgument('serve_static_ui', default_value='true', description='Serve built Web Portal on ui_port'),
        DeclareLaunchArgument('ui_port', default_value='5173', description='HTTP port for static GCS Web Portal'),
        OpaqueFunction(function=_build_nodes),
    ])
