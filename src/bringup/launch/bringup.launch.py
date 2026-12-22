from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from camera_calibration.paths import resolve_project_path


def generate_launch_description():

    drone_id = LaunchConfiguration('drone_id')

    arguments = [
        DeclareLaunchArgument(
            'drone_id',
            default_value='1',
            description='Drone ID (1..4)'
        ),

        DeclareLaunchArgument(
            'ip_address',
            default_value='192.168.1.143',
            description='IP address of the Pluto drone',
        ),

        DeclareLaunchArgument(
            'marker_id',
            default_value='-1',
            description='ArUco marker ID (-1 selects the only marker in view)',
        ),

        DeclareLaunchArgument(
            'camera_topic',
            default_value='/camera/image_raw',
            description='ROS 2 camera image topic',
        ),

        DeclareLaunchArgument(
            'camera_index',
            default_value='2',
            description='OpenCV camera index used when camera_topic is empty',
        ),

        DeclareLaunchArgument(
            'camera_device',
            default_value='',
            description='V4L2 device for saved controls; empty derives /dev/video<index>',
        ),

        DeclareLaunchArgument(
            'calibration_file',
            default_value=resolve_project_path('config/camera_calibration.npz'),
            description='Absolute camera calibration NPZ path (defaults to the workspace config/)',
        ),

        DeclareLaunchArgument(
            'camera_settings_file',
            default_value=resolve_project_path('config/camera_settings.yaml'),
            description='Absolute YAML with saved V4L2 camera controls',
        ),

        DeclareLaunchArgument(
            'floor_calibration_file',
            default_value=resolve_project_path('floor_calibration.json', default_subdir=''),
            description='Absolute JSON used to persist floor calibration',
        ),

        DeclareLaunchArgument(
            'restore_camera_settings',
            default_value='true',
            description='Apply saved V4L2 controls once at startup',
        ),

        DeclareLaunchArgument(
            'marker_size_cm',
            default_value='8.5',
            description='Outer black square of the ArUco tag, in cm',
        ),

        DeclareLaunchArgument(
            'north_angle_deg',
            default_value='0.0',
            description='Magnetic North angle from the floor +X axis in degrees',
        ),

        DeclareLaunchArgument(
            'z_hover',
            default_value='0.40',
            description='Hover height in meters'
        ),
    ]

    drone_id_param = ParameterValue(
        drone_id,
        value_type=int
    )

    nodes = [

        # -----------------------------------------
        # Browser Camera Bridge
        # -----------------------------------------

        Node(
            package='camera_bridge',
            executable='camera_server',
            name='camera_bridge',
            output='screen',
        ),

        # -----------------------------------------
        # Pluto Drone Node
        # -----------------------------------------

        Node(
            package='plutodrone',
            executable='plutonode',
            name=['pluto_node_d', drone_id],
            parameters=[{
                'drone_id': drone_id_param,
                'ip_address': LaunchConfiguration('ip_address'),
            }],
            output='screen',
        ),

        # -----------------------------------------
        # Pluto Server
        # -----------------------------------------

        Node(
            package='plutoserver',
            executable='plutoserver',
            name=['pluto_server_d', drone_id],
            parameters=[{
                'drone_id': drone_id_param
            }],
            output='screen',
        ),

        # -----------------------------------------
        # ArUco Localization
        # -----------------------------------------

        Node(
            package='pluto_localization',
            executable='aruco_localization',
            name=['aruco_localization_d', drone_id],
            parameters=[{
                'drone_id': drone_id_param,

                'marker_id': ParameterValue(
                    LaunchConfiguration('marker_id'),
                    value_type=int
                ),

                'camera_topic': LaunchConfiguration('camera_topic'),

                'camera_index': ParameterValue(
                    LaunchConfiguration('camera_index'),
                    value_type=int
                ),

                'camera_device': LaunchConfiguration('camera_device'),

                'calibration_file': LaunchConfiguration('calibration_file'),

                'camera_settings_file': LaunchConfiguration('camera_settings_file'),

                'floor_calibration_file': LaunchConfiguration('floor_calibration_file'),

                'restore_camera_settings': ParameterValue(
                    LaunchConfiguration('restore_camera_settings'),
                    value_type=bool,
                ),

                'marker_size_cm': ParameterValue(
                    LaunchConfiguration('marker_size_cm'),
                    value_type=float,
                ),

                'north_angle_deg': ParameterValue(
                    LaunchConfiguration('north_angle_deg'),
                    value_type=float,
                ),
            }],
            output='screen',
        ),

        # -----------------------------------------
        # Trajectory Controller
        # -----------------------------------------

        Node(
            package='pluto_trajectory_controller',
            executable='trajectory_controller',
            name=['pluto_trajectory_controller_d', drone_id],
            parameters=[{
                'drone_id': drone_id_param
            }],
            output='screen',
        ),

        # -----------------------------------------
        # Hover Planner
        # -----------------------------------------

        Node(
            package='pluto_trajectory_controller',
            executable='hover_planner',
            name=['hover_planner_d', drone_id],
            parameters=[{
                'drone_id': drone_id_param,

                'z_hover': ParameterValue(
                    LaunchConfiguration('z_hover'),
                    value_type=float
                ),
            }],
            output='screen',
        ),
    ]

    return LaunchDescription(arguments + nodes)