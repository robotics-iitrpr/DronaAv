"""Launch ChArUco calibration plus the qv4l2 hardware control GUI.

qv4l2 is opened with the configured ``camera_device`` (``/dev/video2`` by
default) only.  Do NOT press its Start capture hotkey (Ctrl+V): calibration
already owns the video stream.  The controls panel alone can change
brightness/contrast/sharpness/exposure/gain while the calibration window is
visible.  Closing qv4l2 never shuts down calibration.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from camera_calibration.paths import resolve_project_path


def generate_launch_description():
    string_args = {
        'camera_device': ('/dev/video2', 'V4L2 device used for streaming and controls'),
        'backend': ('v4l2', 'OpenCV capture backend (v4l2, dshow, any, auto)'),
        'image_format': ('MJPG', 'Pixel format requested from the camera'),
        'camera_settings_file': (
            resolve_project_path('config/camera_settings.yaml'),
            'YAML file holding the real V4L2 controls'),
        'output': (
            resolve_project_path('config/camera_calibration.npz'),
            'Calibration NPZ output (absolute workspace path)'),
        'log_file': (
            resolve_project_path('config/camera_calibration_log.csv'),
            'Per-view calibration log (absolute workspace path)'),
    }
    int_args = {
        'camera_index': ('2', 'OpenCV camera index (/dev/video2)'),
        'width': ('1280', 'Capture width; must match localization'),
        'height': ('720', 'Capture height; must match localization'),
        'fps': ('30', 'Requested capture frame rate'),
        'squares_x': ('5', 'ChArUco squares across'),
        'squares_y': ('7', 'ChArUco squares down'),
        'min_views': ('25', 'Recommended number of captures'),
    }
    float_args = {
        'square_len': ('0.040', 'Printed checker square side in metres'),
        'marker_len': ('0.030', 'Printed ArUco marker side in metres'),
        'detect_scale': ('1.0', 'Detection scale (1.0 = full resolution)'),
        'gamma': ('1.0', 'Fallback gamma if plain detection finds nothing'),
    }
    bool_args = {
        'enable_camera_gui': ('true', 'Open qv4l2 alongside calibration'),
        'clahe': ('false', 'Fallback CLAHE if plain detection finds nothing'),
        'restore_camera_settings': ('true', 'Apply saved V4L2 settings once at startup'),
        'save_camera_settings_on_finish': (
            'false', 'Save settings on q/Ctrl+C (normally use the file trigger)'),
    }

    args = []
    for name, (default, description) in string_args.items():
        args.append(DeclareLaunchArgument(name, default_value=default, description=description))
    for name, (default, description) in int_args.items():
        args.append(DeclareLaunchArgument(name, default_value=default, description=description))
    for name, (default, description) in float_args.items():
        args.append(DeclareLaunchArgument(name, default_value=default, description=description))
    for name, (default, description) in bool_args.items():
        args.append(DeclareLaunchArgument(name, default_value=default, description=description))

    def param(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    node = Node(
        package='camera_calibration',
        executable='calibrate_charuco',
        name='calibrate_charuco',
        output='screen',
        parameters=[{
            'camera_index': param('camera_index', int),
            'camera_device': param('camera_device', str),
            'backend': param('backend', str),
            'image_format': param('image_format', str),
            'width': param('width', int),
            'height': param('height', int),
            'fps': param('fps', int),
            'squares_x': param('squares_x', int),
            'squares_y': param('squares_y', int),
            'square_len': param('square_len', float),
            'marker_len': param('marker_len', float),
            'min_views': param('min_views', int),
            'output': param('output', str),
            'log_file': param('log_file', str),
            'camera_settings_file': param('camera_settings_file', str),
            'detect_scale': param('detect_scale', float),
            'gamma': param('gamma', float),
            'clahe': param('clahe', bool),
            'restore_camera_settings': param('restore_camera_settings', bool),
            'save_camera_settings_on_finish': param('save_camera_settings_on_finish', bool),
        }],
    )

    # Start qv4l2 after the node has restored settings and opened the stream.
    # No on_exit=Shutdown(): closing the GUI must not kill calibration.
    qv4l2 = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=['qv4l2', '-d', LaunchConfiguration('camera_device')],
                output='screen',
                condition=IfCondition(LaunchConfiguration('enable_camera_gui')),
            ),
        ],
    )

    notice = LogInfo(
        msg=[
            'qv4l2 opens ', LaunchConfiguration('camera_device'),
            ' for controls only. Do NOT press Start capture (Ctrl+V); '
            'that would compete with the calibration stream.',
        ])

    return LaunchDescription(args + [notice, node, qv4l2])
