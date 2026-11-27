#!/usr/bin/env python3
"""
Dynamic N-Drone Gazebo World, ArUco Marker Model, and ROS-GZ Bridge Generator.

Generates count-specific Pluto-scaled X3 quadrotor models (X3_1 .. X3_N, up to
50 drones using DICT_4X4_50 markers), a Gazebo Harmonic world file, and a
matching ros_gz_bridge YAML configuration when launching N != 4 drones.
"""

import argparse
import math
from pathlib import Path
import re
import shutil

import cv2


MARKER_SIZE = 0.095319
MARKER_BACKING_SIZE = 0.102128
MARKER_Z = 0.022128
MARKER_CELL_Z = 0.022478


def generate_marker_visuals(marker_id: int, dictionary) -> str:
    """Create SDF box visuals encoding a 6x6 (4x4 + 1-bit border) ArUco marker."""
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 512, borderBits=1)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 512, borderBits=1)

    cell = MARKER_SIZE / 6.0
    visuals = [
        f'''      <visual name="aruco_marker_{marker_id}_backing">
        <pose>0 0 {MARKER_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{MARKER_BACKING_SIZE:.6f} {MARKER_BACKING_SIZE:.6f} 0.0005</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>'''
    ]
    for row in range(6):
        for col in range(6):
            bit_x = round((col + 0.5) * marker.shape[1] / 6)
            bit_y = round((row + 0.5) * marker.shape[0] / 6)
            if marker[bit_y, bit_x] >= 128:
                continue
            x = (col - 2.5) * cell
            y = (2.5 - row) * cell
            visuals.append(
                f'''      <visual name="aruco_marker_{marker_id}_cell_{row}_{col}">
        <pose>{x:.6f} {y:.6f} {MARKER_CELL_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{cell:.6f} {cell:.6f} 0.0002</size></box></geometry>
        <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>'''
            )
    return '\n'.join(visuals) + '\n'


def compute_ccw_spawn_positions(count: int, min_spacing: float = 0.65):
    """Compute non-crossing CCW polygon ground spawns around (0, 0)."""
    if count == 1:
        return [(0.0, 0.0)]
    radius = max(0.75, min_spacing / (2.0 * math.sin(math.pi / count)))
    return [
        (
            radius * math.cos(-math.pi / 4.0 + (2.0 * math.pi * i) / count),
            radius * math.sin(-math.pi / 4.0 + (2.0 * math.pi * i) / count),
        )
        for i in range(count)
    ]


def create_drone_model(template_sdf: Path, models_out: Path, idx: int, dictionary) -> None:
    """Instantiate X3_{idx+1} model directory with unique ArUco visual cells."""
    model_name = f'X3_{idx + 1}'
    model_dir = models_out / model_name
    model_dir.mkdir(parents=True, exist_ok=True)
    shutil.copytree(template_sdf.parent / 'meshes', model_dir / 'meshes', dirs_exist_ok=True)

    text = template_sdf.read_text().replace('X3_1', model_name)
    marker_pattern = re.compile(
        r'      <visual name="aruco_marker_0_backing">.*?'
        r'(?:      <visual name="aruco_marker_0[^"]*">.*?      </visual>\n)+',
        re.DOTALL,
    )
    text, replaced = marker_pattern.subn(generate_marker_visuals(idx, dictionary), text, count=1)
    if replaced != 1:
        raise RuntimeError(f'Could not replace ArUco visuals in template {template_sdf}')

    (model_dir / 'model.sdf').write_text(text)
    (model_dir / 'model.config').write_text(
        f'''<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Generated Pluto-scaled X3 drone with ArUco marker ID {idx}.</description>
</model>
'''
    )


def create_bridge_yaml(count: int, out_yaml: Path) -> None:
    """Write ros_gz_bridge YAML configuration for N drones and dual cameras."""
    entries = [
        '''- ros_topic_name: "/clock"
  gz_topic_name: "/clock"
  ros_type_name: "rosgraph_msgs/msg/Clock"
  gz_type_name: "gz.msgs.Clock"
  direction: GZ_TO_ROS''',
        '''- ros_topic_name: "/overhead_camera/image"
  gz_topic_name: "/overhead_camera/image"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS''',
        '''- ros_topic_name: "/overhead_camera_2/image"
  gz_topic_name: "/overhead_camera_2/image"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS''',
    ]
    for i in range(1, count + 1):
        entries.extend([
            f'''- ros_topic_name: "/X3_{i}/gazebo/command/twist"
  gz_topic_name: "/X3_{i}/gazebo/command/twist"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ''',
            f'''- ros_topic_name: "/X3_{i}/odometry"
  gz_topic_name: "/model/X3_{i}/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  direction: GZ_TO_ROS''',
            f'''- ros_topic_name: "/X3_{i}/odom"
  gz_topic_name: "/model/X3_{i}/odometry_with_covariance"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.OdometryWithCovariance"
  direction: GZ_TO_ROS''',
            f'''- ros_topic_name: "/X3_{i}/imu"
  gz_topic_name: "/X3_{i}/imu"
  ros_type_name: "sensor_msgs/msg/Imu"
  gz_type_name: "gz.msgs.IMU"
  direction: GZ_TO_ROS''',
        ])
    out_yaml.write_text('\n\n'.join(entries) + '\n')


def main() -> None:
    parser = argparse.ArgumentParser(description='Generate N-drone Gazebo world and bridge files.')
    parser.add_argument('--num-drones', type=int, required=True)
    parser.add_argument('--world-template', type=Path, required=True)
    parser.add_argument('--model-template', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()

    if not 1 <= args.num_drones <= 50:
        raise ValueError('num-drones must be in [1, 50] for DICT_4X4_50 markers.')

    models_dir = args.output_dir / 'models'
    models_dir.mkdir(parents=True, exist_ok=True)
    dictionary = (
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector')
        else cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    )

    for idx in range(args.num_drones):
        create_drone_model(args.model_template, models_dir, idx, dictionary)

    world_text = args.world_template.read_text()
    includes = ['    <!-- Generated X3 swarm quadrotors -->']
    for i, (sx, sy) in enumerate(compute_ccw_spawn_positions(args.num_drones), start=1):
        includes.append(
            f'''    <include>
      <name>X3_{i}</name>
      <uri>model://X3_{i}</uri>
      <pose>{sx:.3f} {sy:.3f} 0.08 0 0 0</pose>
    </include>'''
        )

    include_pattern = re.compile(
        r'    <!-- Four independent X3 quadrotors.*?(?=\n  </world>)',
        re.DOTALL,
    )
    world_text, replaced = include_pattern.subn('\n'.join(includes), world_text, count=1)
    if replaced != 1:
        raise RuntimeError(f'Could not locate include block in {args.world_template}')

    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / 'swarm_world.sdf').write_text(world_text)
    create_bridge_yaml(args.num_drones, args.output_dir / 'gz_bridge.yaml')


if __name__ == '__main__':
    main()
