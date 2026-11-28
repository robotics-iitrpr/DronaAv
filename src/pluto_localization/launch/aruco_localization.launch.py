from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('drone_id', default_value='1',
                              description='Drone ID (1..4); publishes /d<ID>_odom'),
        DeclareLaunchArgument('marker_id', default_value='-1',
                              description='ArUco id on the drone (-1 = the only marker in view)'),
        DeclareLaunchArgument('camera_index', default_value='2',
                              description='OpenCV camera index of the overhead camera'),
        DeclareLaunchArgument('calibration_file', default_value='camera_calibration.npz',
                              description='npz with camera_matrix + dist_coeffs (path or relative to cwd)'),
        DeclareLaunchArgument('north_angle_deg', default_value='0.0',
                              description='Angle of Magnetic North from the floor +X axis (deg, CCW from above)'),
    ]

    node = Node(
        package='pluto_localization',
        executable='aruco_localization',
        name=['aruco_localization_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': LaunchConfiguration('drone_id'),
            'marker_id': LaunchConfiguration('marker_id'),
            'camera_index': LaunchConfiguration('camera_index'),
            'calibration_file': LaunchConfiguration('calibration_file'),
            'north_angle_deg': LaunchConfiguration('north_angle_deg'),
        }],
    )

    return LaunchDescription(args + [node])
