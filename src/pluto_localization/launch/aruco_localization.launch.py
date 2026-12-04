from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from camera_calibration.paths import resolve_project_path


def generate_launch_description():
    args = [
        DeclareLaunchArgument('drone_id', default_value='1',
                              description='Drone ID (1..4); publishes /d<ID>_odom'),
        DeclareLaunchArgument('marker_id', default_value='-1',
                              description='ArUco id on the drone (-1 = the only marker in view)'),
        DeclareLaunchArgument('drone_ids', default_value='',
                              description='Optional CSV of drone IDs for one-camera multi-drone localization (defaults 1..N when marker_ids is set)'),
        DeclareLaunchArgument('marker_ids', default_value='',
                              description='Optional CSV of marker IDs for multi-drone tracking (e.g. "0,1,2,3" -> /d1..d4_odom)'),
        DeclareLaunchArgument('marker_size_cm', default_value='8.5',
                              description='Outer black square of the ArUco tag, in cm'),
        DeclareLaunchArgument('camera_index', default_value='2',
                              description='OpenCV camera index of the overhead camera (ignored if camera_topic is set)'),
        DeclareLaunchArgument('camera_topic', default_value='',
                              description='Optional ROS 2 sensor_msgs/Image topic (e.g. /camera/image_raw for Docker/Airlink)'),
        DeclareLaunchArgument('frame_width', default_value='1280',
                              description='Camera capture width in pixels'),
        DeclareLaunchArgument('frame_height', default_value='720',
                              description='Camera capture height in pixels'),
        DeclareLaunchArgument('fps', default_value='30',
                              description='Camera capture frame rate'),
        DeclareLaunchArgument('image_format', default_value='MJPG',
                              description='Camera pixel format (e.g., MJPG, YUYV)'),
        DeclareLaunchArgument('use_calibration_resolution', default_value='true',
                              description='Use resolution stored in calibration file'),
        DeclareLaunchArgument('calibration_file',
                              default_value=resolve_project_path('config/camera_calibration.npz'),
                              description='Absolute npz with camera_matrix + dist_coeffs (defaults to <workspace>/config)'),
        DeclareLaunchArgument('camera_device', default_value='',
                              description='V4L2 device whose saved controls are restored; empty derives /dev/video<index>'),
        DeclareLaunchArgument('camera_settings_file',
                              default_value=resolve_project_path('config/camera_settings.yaml'),
                              description='Absolute YAML with the tuned V4L2 controls'),
        DeclareLaunchArgument('restore_camera_settings', default_value='true',
                              description='Apply saved V4L2 controls once at startup'),
        DeclareLaunchArgument('north_angle_deg', default_value='0.0',
                              description='Angle of Magnetic North from the floor +X axis (deg, CCW from above)'),
        DeclareLaunchArgument('marker_nose_deg', default_value='90.0',
                              description='Physical drone nose angle CCW from ArUco +X (90 = tag top +Y is nose)'),
        DeclareLaunchArgument('floor_calibration_file',
                              default_value=resolve_project_path('floor_calibration.json', default_subdir=''),
                              description='Absolute JSON for persisting floor plane calibration and nose offset'),
        DeclareLaunchArgument('roi_size_px', default_value='220',
                              description='Kalman-predicted ROI crop size in pixels (<=0 disables ROI)'),
        DeclareLaunchArgument('corner_refine', default_value='apriltag',
                              description="Corner refinement mode: 'apriltag' (parallel ROI line-fit, best Z) or 'subpix'"),
        DeclareLaunchArgument('headless', default_value='false',
                              description='Disable local OpenCV GUI window (recommended inside Docker/Airlink)'),
        DeclareLaunchArgument('debug_image_fps', default_value='15.0',
                              description='Max FPS for /overhead_camera/aruco_debug CompressedImage stream'),
    ]

    node = Node(
        package='pluto_localization',
        executable='aruco_localization',
        name=['aruco_localization_d', LaunchConfiguration('drone_id')],
        output='screen',
        parameters=[{
            'drone_id': ParameterValue(LaunchConfiguration('drone_id'), value_type=int),
            'marker_id': ParameterValue(LaunchConfiguration('marker_id'), value_type=int),
            'drone_ids': ParameterValue(LaunchConfiguration('drone_ids'), value_type=str),
            'marker_ids': ParameterValue(LaunchConfiguration('marker_ids'), value_type=str),
            'marker_size_cm': ParameterValue(LaunchConfiguration('marker_size_cm'), value_type=float),
            'camera_index': ParameterValue(LaunchConfiguration('camera_index'), value_type=int),
            'camera_topic': ParameterValue(LaunchConfiguration('camera_topic'), value_type=str),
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
            'marker_nose_deg': ParameterValue(LaunchConfiguration('marker_nose_deg'), value_type=float),
            'floor_calibration_file': ParameterValue(
                LaunchConfiguration('floor_calibration_file'), value_type=str),
            'roi_size_px': ParameterValue(LaunchConfiguration('roi_size_px'), value_type=int),
            'corner_refine': ParameterValue(LaunchConfiguration('corner_refine'), value_type=str),
            'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool),
            'debug_image_fps': ParameterValue(LaunchConfiguration('debug_image_fps'), value_type=float),
        }],
    )

    return LaunchDescription(args + [node])
