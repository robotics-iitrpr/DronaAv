"""Headless ChArUco camera calibration launch file.

Camera images are received exclusively through a ROS 2 Image topic.
No direct video-device access, V4L2 controls, or GUI is used.

CLI commands:
    c       Capture current ChArUco detection
    u       Undo last capture
    q       Finish calibration and save
    a       Abort without saving
    Ctrl+C  Finish calibration and save
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    string_args = {
        'camera_topic': (
            '/camera/image_raw',
            'ROS 2 topic carrying camera images'
        ),
        'output': (
            'camera_calibration.npz',
            'Calibration NPZ output'
        ),
        'log_file': (
            'camera_calibration_log.csv',
            'Per-view calibration log'
        ),
    }

    int_args = {
        'width': (
            '1280',
            'Expected image width; must match localization'
        ),
        'height': (
            '720',
            'Expected image height; must match localization'
        ),
        'squares_x': (
            '5',
            'ChArUco squares across'
        ),
        'squares_y': (
            '7',
            'ChArUco squares down'
        ),
        'min_views': (
            '25',
            'Recommended number of captures'
        ),
    }

    float_args = {
        'square_len': (
            '0.040',
            'Printed checker square side in metres'
        ),
        'marker_len': (
            '0.030',
            'Printed ArUco marker side in metres'
        ),
        'detect_scale': (
            '1.0',
            'Detection scale (1.0 = full resolution)'
        ),
        'gamma': (
            '1.0',
            'Fallback gamma if plain detection finds nothing'
        ),
    }

    bool_args = {
        'clahe': (
            'false',
            'Fallback CLAHE if plain detection finds nothing'
        ),
    }

    args = []

    for name, (default, description) in string_args.items():
        args.append(
            DeclareLaunchArgument(
                name,
                default_value=default,
                description=description
            )
        )

    for name, (default, description) in int_args.items():
        args.append(
            DeclareLaunchArgument(
                name,
                default_value=default,
                description=description
            )
        )

    for name, (default, description) in float_args.items():
        args.append(
            DeclareLaunchArgument(
                name,
                default_value=default,
                description=description
            )
        )

    for name, (default, description) in bool_args.items():
        args.append(
            DeclareLaunchArgument(
                name,
                default_value=default,
                description=description
            )
        )

    def param(name, value_type):
        return ParameterValue(
            LaunchConfiguration(name),
            value_type=value_type
        )

    calibration_node = Node(
        package='camera_calibration',
        executable='calibrate_charuco',
        name='calibrate_charuco',
        output='screen',
        parameters=[{
            'camera_topic': param('camera_topic', str),

            'width': param('width', int),
            'height': param('height', int),

            'squares_x': param('squares_x', int),
            'squares_y': param('squares_y', int),

            'square_len': param('square_len', float),
            'marker_len': param('marker_len', float),

            'min_views': param('min_views', int),

            'output': param('output', str),
            'log_file': param('log_file', str),

            'detect_scale': param('detect_scale', float),
            'gamma': param('gamma', float),
            'clahe': param('clahe', bool),
        }],
    )

    return LaunchDescription(
        args + [calibration_node]
    )
