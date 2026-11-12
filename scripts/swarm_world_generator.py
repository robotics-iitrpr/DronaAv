#!/usr/bin/env python3
"""Create a count-specific Gazebo world, X3 marker models, and ROS-GZ bridge config."""
import argparse
import math
from pathlib import Path
import re
import shutil

import cv2


# Pluto 1.2 is 16 cm wide; the original X3 marker design was for a 47 cm drone.
DRONE_SCALE = 0.16 / 0.47
MARKER_SIZE = 0.035
MARKER_BACKING_SIZE = MARKER_SIZE*0.30/0.28
MARKER_Z = 0.065 * DRONE_SCALE
MARKER_CELL_Z = MARKER_Z + 0.00035
DEFAULT_SPACING = 0.3  # metres between neighbouring drones


def marker_visuals(marker_id, dictionary):
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 512, borderBits=1)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 512, borderBits=1)

    cell = MARKER_SIZE / 6.0
    visuals = [f'''      <visual name="aruco_marker_{marker_id}_backing">
        <pose>0 0 {MARKER_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{MARKER_BACKING_SIZE:.6f} {MARKER_BACKING_SIZE:.6f} 0.0005</size></box></geometry>
        <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>''']
    for row in range(6):
        for col in range(6):
            bit_x = round((col + 0.5) * marker.shape[1] / 6)
            bit_y = round((row + 0.5) * marker.shape[0] / 6)
            if marker[bit_y, bit_x] >= 128:
                continue
            x = (col - 2.5) * cell
            y = (2.5 - row) * cell
            visuals.append(f'''      <visual name="aruco_marker_{marker_id}_cell_{row}_{col}">
        <pose>{x:.8f} {y:.8f} {MARKER_CELL_Z:.6f} 0 0 0</pose>
        <geometry><box><size>{cell:.8f} {cell:.8f} 0.0002</size></box></geometry>
        <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse></material>
        <cast_shadows>false</cast_shadows>
      </visual>''')
    return '\n'.join(visuals) + '\n'


def spawn_positions(count, spacing=DEFAULT_SPACING):
    if count == 4:
        h = spacing / 2.0
        return [(-h, -h), (h, -h), (h, h), (-h, h)]
    cols = math.ceil(math.sqrt(count))
    rows = math.ceil(count / cols)
    return [
        ((col - (cols - 1) / 2.0) * spacing, (row - (rows - 1) / 2.0) * spacing)
        for row in range(rows)
        for col in range(cols)
    ][:count]


def make_model(template_path, model_root, drone_index, dictionary):
    model_name = f'X3_{drone_index + 1}'
    model_dir = model_root / model_name
    model_dir.mkdir(parents=True, exist_ok=True)
    shutil.copytree(template_path.parent / 'meshes', model_dir / 'meshes', dirs_exist_ok=True)

    text = template_path.read_text().replace('X3_1', model_name)
    marker_pattern = re.compile(
        r'      <visual name="aruco_marker_0_backing">.*?'
        r'(?:      <visual name="aruco_marker_0[^"]*">.*?      </visual>\n)+',
        re.DOTALL,
    )
    text, replaced = marker_pattern.subn(marker_visuals(drone_index, dictionary), text, count=1)
    if replaced != 1:
        raise RuntimeError(f'Could not replace marker visuals in {template_path}')
    (model_dir / 'model.sdf').write_text(text)
    (model_dir / 'model.config').write_text(f'''<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Count-generated X3 swarm drone with ArUco marker {drone_index}.</description>
</model>
''')


def make_bridge_config(count, output_path):
    entries = []
    for i in range(1, count + 1):
        entries.extend([
            f'''- ros_topic_name: "/X3_{i}/cmd_vel"
  gz_topic_name: "/X3_{i}/cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ''',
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
    for cam in ('overhead_camera', 'overhead_camera_2'):
        entries.append(f'''- ros_topic_name: "/{cam}/image"
  gz_topic_name: "/{cam}/image"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS''')
    output_path.write_text('\n\n'.join(entries) + '\n')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--num-drones', type=int, required=True)
    parser.add_argument('--world-template', type=Path, required=True)
    parser.add_argument('--model-template', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--spacing', type=float, default=DEFAULT_SPACING,
                        help='distance in metres between neighbouring drones (default: %(default)s)')
    args = parser.parse_args()
    if not 1 <= args.num_drones <= 50:
        parser.error('num-drones must be between 1 and 50 (DICT_4X4_50 marker IDs)')

    models_dir = args.output_dir / 'models'
    models_dir.mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for i in range(args.num_drones):
        make_model(args.model_template, models_dir, i, dictionary)

    world = args.world_template.read_text()
    includes = ['    <!-- Generated X3 swarm models -->']
    for i, (x, y) in enumerate(spawn_positions(args.num_drones, args.spacing), start=1):
        includes.append(f'''    <include>
      <name>X3_{i}</name>
      <uri>model://X3_{i}</uri>
      <pose>{x:.3f} {y:.3f} 0.1 0 0 0</pose>
    </include>''')
    include_block = re.compile(
        r'    <!-- Four independent X3 quadrotors.*?(?=\n  </world>)', re.DOTALL
    )
    world, replaced = include_block.subn('\n'.join(includes) + '\n', world, count=1)
    if replaced != 1:
        raise RuntimeError(f'Could not find drone include block in {args.world_template}')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / 'swarm_world.sdf').write_text(world)
    make_bridge_config(args.num_drones, args.output_dir / 'gz_bridge.yaml')


if __name__ == '__main__':
    main()
