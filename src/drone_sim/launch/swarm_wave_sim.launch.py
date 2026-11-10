import os

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('drone_sim')
    package_prefix = get_package_prefix('drone_sim')

    world_file = os.path.join(
        package_dir,
        'worlds',
        'multicopter_4drones.sdf'
    )

    start_gazebo_script = os.path.join(
        package_prefix,
        'lib',
        'drone_sim',
        'start_gazebo.sh'
    )

    models_dir = os.path.join(package_dir, 'models')
    existing_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')

    gz_resource_path = (
        models_dir + ':' + existing_path
        if existing_path
        else models_dir
    )

    gz_env = {
        'GZ_SIM_RESOURCE_PATH': gz_resource_path,
        'GZ_IP': '127.0.0.1',
        'GZ_PARTITION': 'drona_swarm',
    }

    # 4-drone bridge arguments + 10ft Overhead Ceiling Camera bridge (GZ->ROS)
    bridge_args = [
        '/overhead_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
    ]
    for i in range(4):
        bridge_args.append(f'/drone_{i}/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist')
        bridge_args.append(f'/model/drone_{i}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')

    return LaunchDescription([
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

        # 2. ROS-Gazebo Bidirectional Parameter Bridge (Camera + Commands)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='swarm_gazebo_bridge',
            arguments=bridge_args,
            additional_env=gz_env,
            output='screen'
        ),

        # 3. 10-Foot Ceiling Camera ArUco Vision Localization & Live GUI Reset Node
        Node(
            package='drone_sim',
            executable='aruco_vision_localizer.py',
            name='aruco_vision_localizer',
            additional_env=gz_env,
            parameters=[{
                'num_drones': 4,
                'ceiling_height_m': 3.048,
                'marker_size_m': 0.330,
                'marker_z_offset_m': 0.065,
                'show_gui': True,
            }],
            output='screen'
        ),

        # 4. Pluto-to-Gazebo Command Adapter Node
        Node(
            package='drone_sim',
            executable='pluto_to_gazebo_adapter.py',
            name='pluto_to_gazebo_adapter',
            parameters=[{'num_drones': 4}],
            output='screen'
        ),

        # 5. Pluto Closed-Loop Drift Compensation Controller Node
        Node(
            package='drone_sim',
            executable='pluto_drift_controller.py',
            name='pluto_drift_controller',
            parameters=[{'num_drones': 4}],
            output='screen'
        ),

        # 6. Virtual Structure Swarm Trajectory Generator Node
        Node(
            package='drone_sim',
            executable='virtual_structure_generator.py',
            name='virtual_structure_generator',
            parameters=[{
                'num_drones': 4,
                'spacing': 1.0,
                'z_hover': 1.0,
                'wave_amplitude': 0.28,
                'wave_freq': 0.20,
                't_takeoff': 3.0,
                't_formation': 3.5,
                't_settle': 1.5
            }],
            output='screen'
        ),
    ])
