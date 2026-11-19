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
    port_num = int(LaunchConfiguration('port').perform(context))

    scripts_dir = os.path.join(package_prefix, 'lib', 'drone_sim')
    start_gazebo_script = os.path.join(scripts_dir, 'start_gazebo.sh')
    gen_world_script = os.path.join(scripts_dir, 'generate_swarm_world.py')

    if n_drones == 4:
        world_file = os.path.join(package_dir, 'worlds', 'multicopter_4drones.sdf')
    else:
        world_file = f'/tmp/multicopter_{n_drones}drones.sdf'
        subprocess.run(
            ['python3', gen_world_script, '--num-drones', str(n_drones), '--output', world_file],
            check=True,
        )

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

    for i in range(n_drones):
        bridge_args.append(f'/drone_{i}/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist')
        bridge_args.append(f'/drone_{i}/enable@std_msgs/msg/Bool]gz.msgs.Boolean')
        bridge_args.append(f'/model/drone_{i}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')

    circle_r = 0.45 if n_drones == 1 else min(1.05, max(0.74, (n_drones * 0.36) / 6.2831853))

    return [
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
        SetEnvironmentVariable(name='GZ_IP', value='127.0.0.1'),
        SetEnvironmentVariable(name='GZ_PARTITION', value='drona_swarm'),

        # 1. Gazebo Harmonic Launcher (Staggered Server + GUI, Auto Zombie Cleanup on Start & Ctrl+C)
        ExecuteProcess(
            cmd=['bash', start_gazebo_script, world_file],
            additional_env=gz_env,
            output='screen',
            on_exit=Shutdown()
        ),

        # 2. ROS-Gazebo Bidirectional Parameter Bridge (Camera, Commands, Enable Disarm & Odom)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='swarm_gazebo_bridge',
            arguments=bridge_args,
            additional_env=gz_env,
            output='screen'
        ),

        # 3. 10-Foot Ceiling Camera ArUco Vision Localization, Multi-Task HUD & CSV Logger Node
        Node(
            package='drone_sim',
            executable='aruco_vision_localizer.py',
            name='aruco_vision_localizer',
            additional_env=gz_env,
            parameters=[{
                'num_drones': n_drones,
                'ceiling_height_m': 3.048,
                'marker_size_m': 0.070,
                'marker_z_offset_m': 0.028,
                'circle_radius_m': circle_r,
                'show_gui': show_gui,
                'use_multi_cam': use_multi,
            }],
            output='screen'
        ),

        # 4. Pluto-to-Gazebo Command Adapter Node
        Node(
            package='drone_sim',
            executable='pluto_to_gazebo_adapter.py',
            name='pluto_to_gazebo_adapter',
            parameters=[{'num_drones': n_drones}],
            output='screen'
        ),

        # 5. Pluto Closed-Loop Drift Compensation Controller Node (CBF + Auto-Disarm + Watchdog + MagisV2 RC)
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

        # 6. Virtual Structure Swarm Trajectory Generator Node (Task 1 Line Wave + Task 2 Circle Wave + Land)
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
                't_takeoff': 4.5,
                't_formation': 5.0,
                't_settle': 2.0,
                't_land': 4.0,
                'auto_discover_drones': True,
                'discovery_timeout_s': 1.5,
            }],
            output='screen'
        ),

        # 7. Browser Webcam (getUserMedia) Bridge & Live Web HUD Server
        Node(
            package='drone_sim',
            executable='web_camera_hud_server.py',
            name='web_camera_hud_server',
            parameters=[{
                'port': port_num,
            }],
            output='screen'
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_drones',
            default_value='4',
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
            'port',
            default_value='8080',
            description='HTTP port for browser webcam bridge & live web HUD'
        ),
        OpaqueFunction(function=_launch_setup),
    ])
