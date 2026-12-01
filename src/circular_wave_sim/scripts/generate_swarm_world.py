#!/usr/bin/env python3
"""
Scalable Gazebo Harmonic World Generator for the Pluto 1.2 ArUco Swarm (N = 1..10 drones).
Generates:
  - Single-Mount 56 cm Central Ceiling T-Bar Camera Rig (3 downward cameras on 1 mount @ ceiling_height)
  - N Pluto 1.2 quadcopters with 0.165m collision box, top-mounted DICT_4X4_50 ArUco tags,
    MulticopterMotorModel, MulticopterVelocityControl (<enableSubTopic>enable</enableSubTopic>),
    and OdometryPublisher.
"""

import argparse
import math
import random
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2


def generate_aruco_matrix(marker_id: int):
    """Return 6x6 uint8 matrix for DICT_4X4_50 with borderBits=1."""
    if hasattr(cv2.aruco, 'ArucoDetector'):
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, 6, borderBits=1)
    aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.drawMarker(aruco_dict, marker_id, 6, borderBits=1)


def get_scattered_spawns(num_drones: int):
    """Return deterministic well-separated scattered ground poses (x, y) inside [-1.05, 1.05] x [-1.15, 1.15]."""
    if num_drones == 4:
        return [(-0.85, -1.00), (0.90, -0.35), (-0.85, 0.40), (0.80, 1.05)]
    if num_drones == 1:
        return [(-0.45, -0.35)]

    rng = random.Random(100 + num_drones)
    pts = []
    min_sep = 0.55 if num_drones <= 8 else 0.52
    for _ in range(num_drones):
        placed = False
        for _attempt in range(300):
            rx = round(rng.uniform(-1.05, 1.05), 2)
            ry = round(rng.uniform(-1.15, 1.15), 2)
            if all(math.hypot(rx - px, ry - py) >= min_sep for px, py in pts):
                pts.append((rx, ry))
                placed = True
                break
        if not placed:
            # Deterministic 3-column x 4-row staggered fallback inside arena bounds
            cols = [-0.95, 0.0, 0.95]
            rows = [-1.10, -0.37, 0.37, 1.10]
            candidates = [(cx, cy) for cy in rows for cx in cols]
            for cx, cy in candidates:
                if all(math.hypot(cx - px, cy - py) >= 0.52 for px, py in pts):
                    pts.append((cx, cy))
                    break
    return pts


def build_aruco_visuals_xml(drone_idx: int, marker_size: float) -> str:
    """Build SDF visual elements for a top-mounted DICT_4X4_50 marker."""
    qz_size = marker_size + 0.010
    cell_size = marker_size / 6.0
    bit_box = 1.013 * cell_size
    mat = generate_aruco_matrix(drone_idx)

    lines = [
        f'            <visual name="aruco_qz_{drone_idx}">',
        f'              <pose>0 0 0.0276 0 0 0</pose>',
        f'              <cast_shadows>false</cast_shadows>',
        f'              <geometry><box><size>{qz_size:.4f} {qz_size:.4f} 0.0002</size></box></geometry>',
        f'              <material>',
        f'                <ambient>1 1 1 1</ambient>',
        f'                <diffuse>1 1 1 1</diffuse>',
        f'                <specular>0 0 0 1</specular>',
        f'                <emissive>0.92 0.92 0.92 1</emissive>',
        f'              </material>',
        f'            </visual>',
        f'            <visual name="aruco_black_{drone_idx}">',
        f'              <pose>0 0 0.0280 0 0 0</pose>',
        f'              <cast_shadows>false</cast_shadows>',
        f'              <geometry><box><size>{marker_size:.4f} {marker_size:.4f} 0.0002</size></box></geometry>',
        f'              <material>',
        f'                <ambient>0 0 0 1</ambient>',
        f'                <diffuse>0 0 0 1</diffuse>',
        f'                <specular>0 0 0 1</specular>',
        f'                <emissive>0 0 0 1</emissive>',
        f'              </material>',
        f'            </visual>',
    ]

    for r in range(1, 5):
        for c in range(1, 5):
            if int(mat[r, c]) > 127:
                bx = (2.5 - r) * cell_size
                by = (2.5 - c) * cell_size
                lines.extend([
                    f'            <visual name="aruco_bit_{drone_idx}_{r}_{c}">',
                    f'              <pose>{bx:.5f} {by:.5f} 0.0284 0 0 0</pose>',
                    f'              <cast_shadows>false</cast_shadows>',
                    f'              <geometry><box><size>{bit_box:.5f} {bit_box:.5f} 0.0002</size></box></geometry>',
                    f'              <material>',
                    f'                <ambient>1 1 1 1</ambient>',
                    f'                <diffuse>1 1 1 1</diffuse>',
                    f'                <specular>0 0 0 1</specular>',
                    f'                <emissive>0.92 0.92 0.92 1</emissive>',
                    f'              </material>',
                    f'            </visual>',
                ])
    return '\n'.join(lines)


def build_drone_model_xml(drone_idx: int, x: float, y: float, marker_size: float) -> str:
    aruco_xml = build_aruco_visuals_xml(drone_idx, marker_size)

    rotor_specs = [
        (0, '0.13 -0.22 0.023 0 -0 0', 'ccw', 1),
        (1, '-0.13 0.2 0.023 0 -0 0', 'ccw', 1),
        (2, '0.13 0.22 0.023 0 -0 0', 'cw', -1),
        (3, '-0.13 -0.2 0.023 0 -0 0', 'cw', -1),
    ]

    rotor_links = []
    motor_plugins = []
    ctrl_rotors = []
    for r_idx, r_pose, turn_dir, ctrl_dir in rotor_specs:
        rotor_links.append(f"""        <link name="X3/rotor_{r_idx}">
            <pose frame="">{r_pose}</pose>
            <inertial>
                <pose frame="">0 0 0 0 -0 0</pose>
                <mass>0.005</mass>
                <inertia>
                    <ixx>9.75e-07</ixx>
                    <ixy>0</ixy>
                    <ixz>0</ixz>
                    <iyy>4.17041e-05</iyy>
                    <iyz>0</iyz>
                    <izz>4.26041e-05</izz>
                </inertia>
            </inertial>
            <gravity>1</gravity>
            <velocity_decay/>
        </link>
        <joint name="X3/rotor_{r_idx}_joint" type="revolute">
            <child>X3/rotor_{r_idx}</child>
            <parent>X3/base_link</parent>
            <axis>
                <xyz>0 0 1</xyz>
                <limit>
                    <lower>-1e+16</lower>
                    <upper>1e+16</upper>
                </limit>
                <dynamics>
                    <spring_reference>0</spring_reference>
                    <spring_stiffness>0</spring_stiffness>
                </dynamics>
                <use_parent_model_frame>1</use_parent_model_frame>
            </axis>
        </joint>""")

        motor_plugins.append(f"""      <plugin
        filename="gz-sim-multicopter-motor-model-system"
        name="gz::sim::systems::MulticopterMotorModel">
        <robotNamespace>drone_{drone_idx}</robotNamespace>
        <jointName>X3/rotor_{r_idx}_joint</jointName>
        <linkName>X3/rotor_{r_idx}</linkName>
        <turningDirection>{turn_dir}</turningDirection>
        <timeConstantUp>0.0125</timeConstantUp>
        <timeConstantDown>0.025</timeConstantDown>
        <maxRotVelocity>800.0</maxRotVelocity>
        <motorConstant>8.54858e-06</motorConstant>
        <momentConstant>0.016</momentConstant>
        <commandSubTopic>gazebo/command/motor_speed</commandSubTopic>
        <actuator_number>{r_idx}</actuator_number>
        <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
        <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
        <motorSpeedPubTopic>motor_speed/{r_idx}</motorSpeedPubTopic>
        <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
        <motorType>velocity</motorType>
      </plugin>""")

        ctrl_rotors.append(f"""          <rotor>
            <jointName>X3/rotor_{r_idx}_joint</jointName>
            <forceConstant>8.54858e-06</forceConstant>
            <momentConstant>0.016</momentConstant>
            <direction>{ctrl_dir}</direction>
          </rotor>""")

    return f"""    <!-- Drone {drone_idx} with Top-Mounted ArUco Marker ID {drone_idx} -->
    <model name="drone_{drone_idx}">
      <pose>{x:.2f} {y:.2f} 0.035 0 0 0</pose>
        <link name="X3/base_link">
            <pose frame="">0 0 0 0 -0 0</pose>
            <inertial>
                <pose frame="">0 0 0 0 -0 0</pose>
                <mass>1.5</mass>
                <inertia>
                    <ixx>0.0347563</ixx>
                    <ixy>0</ixy>
                    <ixz>0</ixz>
                    <iyy>0.07</iyy>
                    <iyz>0</iyz>
                    <izz>0.0977</izz>
                </inertia>
            </inertial>
            <collision name="X3/base_link_inertia_collision">
                <pose frame="">0 0 0 0 -0 0</pose>
                <geometry>
                    <box>
                        <size>0.165 0.165 0.050</size>
                    </box>
                </geometry>
            </collision>
            <visual name="pluto_body_visual">
                <pose>0 0 0 0 0 0</pose>
                <geometry>
                    <mesh><uri>model://pluto_1_2/meshes/base_link.dae</uri></mesh>
                </geometry>
            </visual>
            <visual name="pluto_rotor_0_visual">
                <pose>0.045477 -0.046310 0.011028 0 0 0</pose>
                <geometry>
                    <mesh><uri>model://pluto_1_2/meshes/rotor_0.dae</uri></mesh>
                </geometry>
            </visual>
            <visual name="pluto_rotor_1_visual">
                <pose>0.045477 0.045623 0.011027 0 0 0</pose>
                <geometry>
                    <mesh><uri>model://pluto_1_2/meshes/rotor_1.dae</uri></mesh>
                </geometry>
            </visual>
            <visual name="pluto_rotor_2_visual">
                <pose>-0.046394 0.045623 0.011244 0 0 0</pose>
                <geometry>
                    <mesh><uri>model://pluto_1_2/meshes/rotor_2.dae</uri></mesh>
                </geometry>
            </visual>
            <visual name="pluto_rotor_3_visual">
                <pose>-0.046394 -0.046310 0.010243 0 0 0</pose>
                <geometry>
                    <mesh><uri>model://pluto_1_2/meshes/rotor_3.dae</uri></mesh>
                </geometry>
            </visual>
{aruco_xml}
        </link>
{chr(10).join(rotor_links)}
{chr(10).join(motor_plugins)}
      <plugin
        filename="gz-sim-multicopter-control-system"
        name="gz::sim::systems::MulticopterVelocityControl">
        <robotNamespace>drone_{drone_idx}</robotNamespace>
        <commandSubTopic>gazebo/command/twist</commandSubTopic>
        <enableSubTopic>enable</enableSubTopic>
        <comLinkName>X3/base_link</comLinkName>
        <velocityGain>2.7 2.7 2.7</velocityGain>
        <attitudeGain>2 3 0.15</attitudeGain>
        <angularRateGain>0.4 0.52 0.18</angularRateGain>
        <maximumLinearAcceleration>2 2 2</maximumLinearAcceleration>
        <rotorConfiguration>
{chr(10).join(ctrl_rotors)}
        </rotorConfiguration>
      </plugin>
      <plugin
        filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
        <dimensions>3</dimensions>
      </plugin>
    </model>"""


def build_world_sdf(num_drones: int, ceiling_height: float, marker_size: float, single_cam: bool = False) -> str:
    spawns = get_scattered_spawns(num_drones)
    drones_xml = '\n'.join(
        build_drone_model_xml(i, x, y, marker_size) for i, (x, y) in enumerate(spawns)
    )
    tbar_z = ceiling_height + 0.035

    side_cams_xml = '' if single_cam else f"""
    <!-- East Stereo Camera on Single 56 cm Central T-Bar Mount (+0.28m X, Looking Straight Down) -->
    <model name="side_camera_east">
      <static>true</static>
      <pose>0.28 0 {ceiling_height:.3f} 0 1.5707963267948966 0</pose>
      <link name="camera_link">
        <visual name="camera_housing">
          <geometry>
            <box>
              <size>0.05 0.08 0.08</size>
            </box>
          </geometry>
          <material>
            <ambient>0.15 0.15 0.15 1</ambient>
            <diffuse>0.2 0.2 0.2 1</diffuse>
          </material>
        </visual>
        <sensor name="side_cam_east" type="camera">
          <always_on>1</always_on>
          <update_rate>12.5</update_rate>
          <visualize>false</visualize>
          <topic>/side_camera_east/image_raw</topic>
          <camera>
            <horizontal_fov>1.34</horizontal_fov>
            <image>
              <width>1152</width>
              <height>1152</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.1</near>
              <far>15.0</far>
            </clip>
          </camera>
        </sensor>
      </link>
    </model>

    <!-- West Stereo Camera on Single 56 cm Central T-Bar Mount (-0.28m X, Looking Straight Down) -->
    <model name="side_camera_west">
      <static>true</static>
      <pose>-0.28 0 {ceiling_height:.3f} 0 1.5707963267948966 0</pose>
      <link name="camera_link">
        <visual name="camera_housing">
          <geometry>
            <box>
              <size>0.05 0.08 0.08</size>
            </box>
          </geometry>
          <material>
            <ambient>0.15 0.15 0.15 1</ambient>
            <diffuse>0.2 0.2 0.2 1</diffuse>
          </material>
        </visual>
        <sensor name="side_cam_west" type="camera">
          <always_on>1</always_on>
          <update_rate>12.5</update_rate>
          <visualize>false</visualize>
          <topic>/side_camera_west/image_raw</topic>
          <camera>
            <horizontal_fov>1.34</horizontal_fov>
            <image>
              <width>1152</width>
              <height>1152</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.1</near>
              <far>15.0</far>
            </clip>
          </camera>
        </sensor>
      </link>
    </model>"""

    return f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="multicopter">
    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin
      filename="gz-sim-physics-system"
      name="gz::sim::systems::Physics">
    </plugin>
    <plugin
      filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster">
    </plugin>
    <plugin
      filename="gz-sim-user-commands-system"
      name="gz::sim::systems::UserCommands">
    </plugin>
    <plugin
      filename="gz-sim-sensors-system"
      name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.75 0.75 0.75 1</ambient>
            <diffuse>0.75 0.75 0.75 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- 3.0m x 3.0m Arena Perimeter Boundary Markings (Collision-Free) -->
    <model name="arena_boundary">
      <static>true</static>
      <pose>0 0 0.0015 0 0 0</pose>
      <link name="border_link">
        <visual name="border_north">
          <pose>1.50 0 0 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>0.035 3.035 0.001</size></box></geometry>
          <material>
            <ambient>0.12 0.55 0.78 1</ambient>
            <diffuse>0.15 0.65 0.90 1</diffuse>
          </material>
        </visual>
        <visual name="border_south">
          <pose>-1.50 0 0 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>0.035 3.035 0.001</size></box></geometry>
          <material>
            <ambient>0.12 0.55 0.78 1</ambient>
            <diffuse>0.15 0.65 0.90 1</diffuse>
          </material>
        </visual>
        <visual name="border_east">
          <pose>0 -1.50 0 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>3.035 0.035 0.001</size></box></geometry>
          <material>
            <ambient>0.12 0.55 0.78 1</ambient>
            <diffuse>0.15 0.65 0.90 1</diffuse>
          </material>
        </visual>
        <visual name="border_west">
          <pose>0 1.50 0 0 0 0</pose>
          <cast_shadows>false</cast_shadows>
          <geometry><box><size>3.035 0.035 0.001</size></box></geometry>
          <material>
            <ambient>0.12 0.55 0.78 1</ambient>
            <diffuse>0.15 0.65 0.90 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Single-Mount 56 cm Central Ceiling T-Bar Bracket at 10 ft (Z={ceiling_height:.3f}m) -->
    <model name="ceiling_tbar_mount">
      <static>true</static>
      <pose>0 0 {tbar_z:.3f} 0 0 0</pose>
      <link name="mount_link">
        <visual name="tbar_crossbeam">
          <cast_shadows>false</cast_shadows>
          <geometry>
            <box>
              <size>0.64 0.05 0.025</size>
            </box>
          </geometry>
          <material>
            <ambient>0.12 0.14 0.18 1</ambient>
            <diffuse>0.18 0.20 0.24 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- Center Overhead Camera on Single Ceiling Mount Looking Straight Down (-Z) -->
    <model name="overhead_camera">
      <static>true</static>
      <pose>0 0 {ceiling_height:.3f} 0 1.5707963267948966 0</pose>
      <link name="camera_link">
        <visual name="camera_housing">
          <geometry>
            <box>
              <size>0.06 0.10 0.10</size>
            </box>
          </geometry>
          <material>
            <ambient>0.15 0.15 0.15 1</ambient>
            <diffuse>0.2 0.2 0.2 1</diffuse>
          </material>
        </visual>
        <sensor name="overhead_cam" type="camera">
          <always_on>1</always_on>
          <update_rate>12.5</update_rate>
          <visualize>false</visualize>
          <topic>/overhead_camera/image_raw</topic>
          <camera>
            <horizontal_fov>1.28</horizontal_fov>
            <image>
              <width>1280</width>
              <height>1280</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.1</near>
              <far>15.0</far>
            </clip>
          </camera>
        </sensor>
      </link>
    </model>
{side_cams_xml}

{drones_xml}

  </world>
</sdf>
"""


def main():
    default_out = Path(__file__).resolve().parents[1] / 'worlds' / 'multicopter_4drones.sdf'
    parser = argparse.ArgumentParser(description='Generate Gazebo world SDF for 1..10 Pluto ArUco swarm drones')
    parser.add_argument('--num-drones', type=int, default=4, help='Number of drones (1..10)')
    parser.add_argument('--output', type=Path, default=default_out, help='Output SDF path')
    parser.add_argument('--ceiling-height', type=float, default=3.048, help='Ceiling camera height in meters')
    parser.add_argument('--marker-size', type=float, default=0.070, help='Top ArUco black border size in meters')
    parser.add_argument('--single-cam', action='store_true', help='Omit East/West stereo cameras for fast 1-cam mode')
    args = parser.parse_args()

    n_drones = max(1, min(10, int(args.num_drones)))
    sdf_text = build_world_sdf(
        n_drones, float(args.ceiling_height), float(args.marker_size), single_cam=bool(args.single_cam)
    )
    ET.fromstring(sdf_text)  # Validate well-formed XML

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with open(args.output, 'w', encoding='utf-8', newline='\n') as f:
        f.write(sdf_text)

    print(f'Generated {n_drones}-drone SDF world (Single-Mount T-Bar): {args.output}')


if __name__ == '__main__':
    main()
