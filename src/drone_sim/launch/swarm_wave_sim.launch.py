import os
import subprocess

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    package_dir = get_package_share_directory('drone_sim')
    package_prefix = get_package_prefix('drone_sim')

    n_drones = max(1, min(10, int(LaunchConfiguration('num_drones').perform(context))))
    task_mode = LaunchConfiguration('task_mode').perform(context)
    use_multi = LaunchConfiguration('use_multi_cam').perform(context).lower() in ('true', '1', 'yes')
    show_gui = LaunchConfiguration('show_gui').perform(context).lower() in ('true', '1', 'yes')
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1', 'yes')
    hardware_only = LaunchConfiguration('hardware_only').perform(context).lower() in ('true', '1', 'yes')
    port_num = int(LaunchConfiguration('port').perform(context))
    drone_ips = LaunchConfiguration('drone_ips').perform(context)
    ceiling_h = float(LaunchConfiguration('ceiling_height_m').perform(context))
    marker_sz = float(LaunchConfiguration('marker_size_m').perform(context))
    camera_dev = LaunchConfiguration('camera_device').perform(context)
    camera_calib = LaunchConfiguration('camera_calib_yaml').perform(context)
    hold_cfg = LaunchConfiguration('hold_until_command').perform(context).lower()
    hold_until_cmd = hardware_only if hold_cfg == 'auto' else (hold_cfg in ('true', '1', 'yes'))

    scripts_dir = os.path.join(package_prefix, 'lib', 'drone_sim')
    start_gazebo_script = os.path.join(scripts_dir, 'start_gazebo.sh')
    gen_world_script = os.path.join(scripts_dir, 'generate_swarm_world.py')

    circle_r = 0.45 if n_drones == 1 else min(1.05, max(0.74, (n_drones * 0.36) / 6.2831853))
    actions = []

    if not hardware_only:
        if n_drones == 4 and use_multi:
            world_file = os.path.join(package_dir, 'worlds', 'multicopter_4drones.sdf')
        else:
            cam_tag = '3cam' if use_multi else '1cam'
            world_file = f'/tmp/multicopter_{n_drones}drones_{cam_tag}.sdf'
            gen_cmd = ['python3', gen_world_script, '--num-drones', str(n_drones), '--output', world_file]
            if not use_multi:
                gen_cmd.append('--single-cam')
            subprocess.run(gen_cmd, check=True)

        models_dir = os.path.join(package_dir, 'models')
        existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        gz_resource_path = models_dir + ':' + existing_path if existing_path else models_dir

        gz_env = {
            'GZ_SIM_RESOURCE_PATH': gz_resource_path,
            'GZ_IP': '127.0.0.1',
            'GZ_PARTITION': 'drona_swarm',
        }

        bridge_args = [
            '/overhead_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ]
        if use_multi:
            bridge_args.extend([
                '/side_camera_east/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/side_camera_east/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/side_camera_west/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/side_camera_west/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ])

        # Pre-bridge all 10 drone slots (0..9) so live GUI +/- drone scaling works without restarting Gazebo
        for i in range(10):
            bridge_args.append(f'/drone_{i}/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist')
            bridge_args.append(f'/drone_{i}/enable@std_msgs/msg/Bool]gz.msgs.Boolean')
            bridge_args.append(f'/model/drone_{i}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')

        actions.extend([
            SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
            SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1'),
            SetEnvironmentVariable(name='GZ_PARTITION', value='drona_swarm'),
            ExecuteProcess(
                cmd=['bash', start_gazebo_script, world_file, 'true' if headless else 'false'],
                additional_env=gz_env,
                output='screen',
                on_exit=Shutdown()
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='swarm_gazebo_bridge',
                arguments=bridge_args,
                additional_env=gz_env,
                output='screen'
            ),
            Node(
                package='drone_sim',
                executable='pluto_to_gazebo_adapter.py',
                name='pluto_to_gazebo_adapter',
                parameters=[{'num_drones': n_drones}],
                output='screen'
            ),
        ])
    else:
        gz_env = {}

    actions.extend([
        Node(
            package='drone_sim',
            executable='aruco_vision_localizer.py',
            name='aruco_vision_localizer',
            additional_env=gz_env,
            parameters=[{
                'num_drones': n_drones,
                'ceiling_height_m': ceiling_h,
                'marker_size_m': marker_sz,
                'marker_z_offset_m': 0.028,
                'circle_radius_m': circle_r,
                'show_gui': show_gui,
                'use_multi_cam': use_multi,
            }],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='pluto_drift_controller.py',
            name='pluto_drift_controller',
            parameters=[{
                'num_drones': n_drones,
                'min_separation_m': 0.70,
                'hard_separation_m': 0.42,
                'repulsion_gain': 0.85,
                'cbf_gamma': 3.0,
            }],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='virtual_structure_generator.py',
            name='virtual_structure_generator',
            parameters=[{
                'num_drones': n_drones,
                'task_mode': task_mode,
                'spacing': 0.74,
                'line_travel_amp': 0.0,
                'line_travel_freq': 0.08,
                'circle_radius': 0.74,
                'circle_omega': 0.35,
                'z_hover': 1.0,
                'wave_amplitude': 0.22,
                'wave_freq': 0.16,
                't_takeoff': 3.5,
                't_formation': 4.2,
                't_settle': 1.3,
                't_land': 3.5,
                'auto_discover_drones': True,
                'discovery_timeout_s': 1.5,
                'hold_until_command': hold_until_cmd,
            }],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='web_camera_hud_server.py',
            name='web_camera_hud_server',
            parameters=[{
                'port': port_num,
                'num_drones': n_drones,
                'camera_device': camera_dev,
                'camera_calib_yaml': camera_calib,
            }],
            output='screen'
        ),
        Node(
            package='drone_sim',
            executable='pluto_hardware_bridge.py',
            name='pluto_hardware_bridge',
            parameters=[{
                'num_drones': n_drones,
                'drone_ips': drone_ips,
            }],
            output='screen'
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_drones',
            default_value=os.environ.get('NUM_DRONES', '4'),
            description='Number of swarm drones (1..10; auto-generates world when != 4)'
        ),
        DeclareLaunchArgument(
            'task_mode',
            default_value='line_wave',
            description='Initial swarm task: line_wave | circle_wave'
        ),
        DeclareLaunchArgument(
            'use_multi_cam',
            default_value='true',
            description='Enable 3-camera single-mount T-bar stereo fusion (false for single webcam Airlink)'
        ),
        DeclareLaunchArgument(
            'show_gui',
            default_value='true',
            description='Display OpenCV Drona Swarm Monitor window'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo server without 3D Qt GUI (OpenCV & Web HUD remain active)'
        ),
        DeclareLaunchArgument(
            'hardware_only',
            default_value='false',
            description='Skip Gazebo physics and run pure physical Pluto + real webcam/Airlink stack'
        ),
        DeclareLaunchArgument(
            'hold_until_command',
            default_value='auto',
            description='Require explicit Task 1/2 operator click before liftoff (auto = true on hardware_only)'
        ),
        DeclareLaunchArgument(
            'ceiling_height_m',
            default_value=os.environ.get('CEILING_HEIGHT_M', '3.048'),
            description='Initial ceiling camera height in meters (can also calibrate live via /aruco/calibrate_floor)'
        ),
        DeclareLaunchArgument(
            'marker_size_m',
            default_value=os.environ.get('MARKER_SIZE_M', '0.070'),
            description='ArUco black square outer width in meters (0.040, 0.050, or 0.070)'
        ),
        DeclareLaunchArgument(
            'camera_device',
            default_value=os.environ.get('CAMERA_DEVICE', ''),
            description='Optional V4L2 camera device (e.g. /dev/video0) for direct low-latency USB capture'
        ),
        DeclareLaunchArgument(
            'camera_calib_yaml',
            default_value=os.environ.get('CAMERA_CALIB_YAML', ''),
            description='Optional OpenCV/ROS camera calibration YAML/JSON file'
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8080',
            description='HTTP port for browser webcam bridge & live web HUD'
        ),
        DeclareLaunchArgument(
            'drone_ips',
            default_value=os.environ.get('DRONE_IPS', ''),
            description='Comma-separated Pluto endpoints (ip, ip:port, or ip@iface) for physical MSP execution'
        ),
        OpaqueFunction(function=_launch_setup),
    ])
