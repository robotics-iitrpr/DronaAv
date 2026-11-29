from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
            'calibration_file',
            default_value='camera_calibration.npz',
            description='Camera calibration file path',
        ),

        DeclareLaunchArgument(
            'north_angle_deg',
            default_value='0.0',
            description='Magnetic North angle from the floor +X axis in degrees',
        ),

        DeclareLaunchArgument(
            'z_hover',
            default_value='0.80',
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

                'calibration_file': LaunchConfiguration('calibration_file'),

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