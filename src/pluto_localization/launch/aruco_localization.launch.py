from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('drone_id', default_value='1',
                              description='Drone ID (1..4); publishes /d<ID>_odom'),
        DeclareLaunchArgument('marker_id', default_value='-1',
                              description='ArUco id on the drone (-1 = the only marker in view)'),
        DeclareLaunchArgument('marker_size_cm', default_value='8.5',
                              description='Outer black square of the ArUco tag, in cm'),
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
        # ParameterValue forces the declared type, so e.g. north_angle_deg:=0 is read as 0.0
        parameters=[{
            'drone_id': ParameterValue(LaunchConfiguration('drone_id'), value_type=int),
            'marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int),
            'marker_size_cm': ParameterValue(LaunchConfiguration('marker_size_cm'), value_type=float),
            'camera_index': ParameterValue(LaunchConfiguration('camera_index'), value_type=int),
            'calibration_file': ParameterValue(LaunchConfiguration('calibration_file'), value_type=str),
            'north_angle_deg': ParameterValue(LaunchConfiguration('north_angle_deg'), value_type=float),
        }],
    )

    return LaunchDescription(args + [node])