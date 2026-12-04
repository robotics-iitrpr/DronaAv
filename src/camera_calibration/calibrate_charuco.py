#!/usr/bin/env python3
"""Standalone CLI wrapper for the ChArUco calibration ROS2 node.

This lets the same code be launched either with

    ros2 run camera_calibration calibrate_charuco --ros-args -p camera_index:=2

or directly, without sourcing the ROS2 package:

    python3 src/camera_calibration/calibrate_charuco.py --camera-index 2

CLI options are translated to ROS2 parameters, so behaviour is identical.
"""

import os
import sys

# Make the sibling camera_calibration/ python package importable when this
# file is executed directly from the repository root.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from camera_calibration.calibrate_charuco import main  # noqa: E402

# CLI flag -> ROS2 parameter name
_PARAM_MAP = {
    '--camera-index': 'camera_index',
    '--camera-device': 'camera_device',
    '--backend': 'backend',
    '--image-format': 'image_format',
    '--width': 'width',
    '--height': 'height',
    '--fps': 'fps',
    '--detect-scale': 'detect_scale',
    '--gamma': 'gamma',
    '--adaptive-thresh-constant': 'adaptive_thresh_constant',
    '--min-marker-perimeter-rate': 'min_marker_perimeter_rate',
    '--corner-refinement': 'corner_refinement',
    '--clahe': 'clahe',
    '--auto-exposure': 'auto_exposure',
    '--exposure': 'exposure',
    '--gain': 'gain',
    '--power-line-frequency': 'power_line_frequency',
    '--squares-x': 'squares_x',
    '--squares-y': 'squares_y',
    '--square-len': 'square_len',
    '--marker-len': 'marker_len',
    '--min-views': 'min_views',
    '--output': 'output',
    '--log-file': 'log_file',
    '--camera-settings-file': 'camera_settings_file',
    '--restore-camera-settings': 'restore_camera_settings',
    '--save-camera-settings-on-finish': 'save_camera_settings_on_finish',
}


def to_ros_args(argv):
    out = []
    i = 0
    while i < len(argv):
        arg = argv[i]
        if arg in _PARAM_MAP and i + 1 < len(argv):
            out += ['--ros-args', '-p', f'{_PARAM_MAP[arg]}:={argv[i + 1]}']
            i += 2
        elif arg == '--no-clahe':
            out += ['--ros-args', '-p', 'clahe:=false']
            i += 1
        elif arg == '--no-restore-camera-settings':
            out += ['--ros-args', '-p', 'restore_camera_settings:=false']
            i += 1
        else:
            out.append(arg)
            i += 1
    return out


if __name__ == '__main__':
    main(to_ros_args(sys.argv[1:]) or None)
