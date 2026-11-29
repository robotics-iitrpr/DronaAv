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
        DeclareLaunchArgument('marker_size_cm', default_value='6.5',
                              description='Outer black square size of the printed ArUco marker (cm)'),
        DeclareLaunchArgument('camera_index', default_value='1',
                              description='OpenCV camera index of the overhead camera (/dev/video1)'),
        DeclareLaunchArgument('frame_width', default_value='1280',
                              description='Fallback capture width if the NPZ has no image_size'),
        DeclareLaunchArgument('frame_height', default_value='720',
                              description='Fallback capture height if the NPZ has no image_size'),
        DeclareLaunchArgument('fps', default_value='30',
                              description='Requested capture frame rate'),
        DeclareLaunchArgument('image_format', default_value='MJPG',
                              description='Requested pixel format'),
        DeclareLaunchArgument('use_calibration_resolution', default_value='true',
                              description='Use image_size from the calibration NPZ when present'),
        DeclareLaunchArgument('calibration_file', default_value='camera_calibration.npz',
                              description='npz with camera_matrix + dist_coeffs (path or relative to cwd)'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video1',
                              description='V4L2 device whose saved controls are restored'),
        DeclareLaunchArgument('camera_settings_file', default_value='camera_settings.yaml',
                              description='YAML with the tuned V4L2 controls'),
        DeclareLaunchArgument('restore_camera_settings', default_value='true',
                              description='Apply saved V4L2 controls once at startup'),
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
            'marker_size_cm': ParameterValue(
                LaunchConfiguration('marker_size_cm'), value_type=float),
            'camera_index': ParameterValue(LaunchConfiguration('camera_index'), value_type=int),
            'frame_width': ParameterValue(LaunchConfiguration('frame_width'), value_type=int),
            'frame_height': ParameterValue(LaunchConfiguration('frame_height'), value_type=int),
            'fps': ParameterValue(LaunchConfiguration('fps'), value_type=int),
            'image_format': ParameterValue(LaunchConfiguration('image_format'), value_type=str),
            'use_calibration_resolution': ParameterValue(
                LaunchConfiguration('use_calibration_resolution'), value_type=bool),
            'calibration_file': ParameterValue(LaunchConfiguration('calibration_file'), value_type=str),
            'camera_device': ParameterValue(LaunchConfiguration('camera_device'), value_type=str),
            'camera_settings_file': ParameterValue(
                LaunchConfiguration('camera_settings_file'), value_type=str),
            'restore_camera_settings': ParameterValue(
                LaunchConfiguration('restore_camera_settings'), value_type=bool),
            'north_angle_deg': ParameterValue(LaunchConfiguration('north_angle_deg'), value_type=float),
        }],
    )

    return LaunchDescription(args + [node])
