# 🚁 Multi-Drone Swarm Algorithms

**Inter IIT Tech Meet 15.0 — Drona Aviation Problem Statement**

A complete ROS 2 + Gazebo Harmonic simulation workspace for configurable X3 swarm coordination, featuring synchronized formation control, dynamic travelling vertical waves, and closed-loop 3D PID control. The camera-backed launch supports 1–50 drones, subject to camera coverage and marker detection.

---

## 📑 Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [Prerequisites](#prerequisites)
- [Workspace Structure](#workspace-structure)
- [Build Instructions](#build-instructions)
- [Running the Simulation](#running-the-simulation)
  - [Launch the Swarm](#1-launch-the-swarm-terminal-1)
  - [Mission A: Square Formation Translation](#mission-a-square-formation-translation)
  - [Mission B: Line Formation + Travelling Wave](#mission-b-line-formation--travelling-vertical-wave)
  - [Mission C: Circular Formation + Rotating Wave](#mission-c-circular-formation--rotating-vertical-wave)
- [Single Drone Testing](#single-drone-testing)
- [Control Theory & Math](#control-theory--math)
- [Script Reference](#script-reference)
- [Configuration Reference](#configuration-reference)
- [Troubleshooting](#troubleshooting)
- [Contributors](#contributors)

---

## Overview

This package implements a **Virtual Structure** based swarm controller for X3 quadcopters in Gazebo Harmonic. The camera-backed launch generates fleets of 1–50 drones. The drones autonomously:

1. **Take off** to a synchronized altitude (1.5 m)
2. **Assemble** into the target formation (square / line / circle)
3. **Execute** the coordinated mission (translation / travelling wave / rotating wave)
4. **Hold** formation at the final position

All motion is governed by **closed-loop 3D PID controllers** with collision avoidance, yaw-compensated body-frame velocity transforms, and smooth trajectory envelopes.

---

## Architecture

### State Machine

```
WAITING_ODOM → TAKEOFF → ASSEMBLE_FORMATION → EXECUTE_MISSION → HOLD_FORMATION
```

| State | Description |
|-------|-------------|
| `WAITING_ODOM` | Wait for odometry telemetry from all configured drones |
| `TAKEOFF` | Synchronized climb to flight altitude (1.5 m) |
| `ASSEMBLE_FORMATION` | Transition from spawn positions to target formation |
| `EXECUTE_MISSION` | Run the selected task (square / line_wave / circle_wave) |
| `HOLD_FORMATION` | Maintain final formation position indefinitely |

### Control Loop (20 Hz)

```
For each drone i at every timestep:
  1. Compute target position: p_target = center(t) + offset_i(t)
  2. Compute position error: e_i = p_target - p_actual
  3. PID output: v_pid = Kp·e + Ki·∫e·dt + Kd·de/dt
  4. Add feedforward velocity (for moving formations)
  5. Add repulsion velocity (collision avoidance)
  6. Transform world velocity → body frame using yaw rotation
  7. Publish body-frame Twist command
```

### ROS 2 Topics (per drone)

| Topic | Direction | Type | Purpose |
|-------|-----------|------|---------|
| `/{X3_N}/cmd_vel` | ROS → Gazebo | `geometry_msgs/Twist` | Velocity commands |
| `/{X3_N}/odom` | Gazebo → ROS | `nav_msgs/Odometry` | Position & orientation feedback |
| `/{X3_N}/vision/odom` | ArUco localizer → ROS | `nav_msgs/Odometry` | Camera feedback when `--localization vision` is selected |
| `/{X3_N}/imu` | Gazebo → ROS | `sensor_msgs/Imu` | Inertial measurement data |

*(where N is the configured drone number; the camera-backed launch supports N = 1–50)*

---

## Prerequisites

| Dependency | Version | Install |
|------------|---------|---------|
| **Ubuntu** | 22.04+ | — |
| **ROS 2** | Jazzy (or Humble) | [docs.ros.org](https://docs.ros.org/en/jazzy/Installation.html) |
| **Gazebo Harmonic** | GZ Sim 8 | [gazebosim.org](https://gazebosim.org/docs/harmonic/install) |
| **ros_gz_bridge** | Compatible | `sudo apt install ros-jazzy-ros-gz-bridge` |
| **Python 3** | 3.10+ | Included with Ubuntu |
| **NumPy** | Any | `pip3 install numpy` |

---

## Workspace Structure

```
DronaAv/
├── swarm-algorithms/
│   └── README.md                          ← You are here
├── scripts/
│   ├── x3_unified_swarm_controller.py     # ★ Main configurable swarm controller
│   ├── x3_square_swarm.py                 # Standalone square formation controller
│   ├── formation_generator.py             # Mathematical formation geometry utility
│   ├── x3_trajectory_tracking.py          # Sinusoidal trajectory tracker (single drone)
│   ├── x3_3d_position_controller.py       # 3D waypoint P-controller (single drone)
│   ├── x3_position_controller.py          # 1D position P-controller (single drone)
│   ├── x3_velocity_controller.py          # Open-loop velocity test (single drone)
│   ├── x3_takeoff_test.py                 # Basic takeoff test (single drone)
│   └── test_drone.py                      # Individual swarm drone test
└── src/drone_sim/                         # ROS 2 Package
    ├── package.xml
    ├── CMakeLists.txt
    ├── launch/
    │   ├── swarm_four.launch.py           # Generated swarm, bridge, localizer, and monitor
    │   └── x3_sim.launch.py               # Single-drone launch
    ├── config/
    │   └── gz_bridge_swarm.yaml           # GZ ↔ ROS bridge config (12 topics)
    ├── worlds/
    │   ├── swarm_four.sdf                 # Swarm world template
    │   └── multicopter_velocity_control.sdf
    └── models/
        ├── X3/                            # Base X3 quadcopter model
        ├── X3_1/ ... X3_4/                # Swarm drone models (1-4)
```

---

## Build Instructions

```bash
# 1. Source ROS 2
source /opt/ros/jazzy/setup.bash       # or /opt/ros/humble/setup.bash

# 2. Navigate to workspace root
cd ~/Downloads/DronaAv-work             # adjust path as needed

# 3. Build the workspace
colcon build --symlink-install

# 4. Source the workspace overlay
source install/setup.bash
```

> **Note**: Always run steps 1 and 4 in every new terminal before running any command.

---

## Running the Simulation

### 1. Launch the Swarm (Terminal 1)

For camera-based localization and the monitor window, first complete **[Simulation using the external ArUco camera](#simulation-using-the-external-aruco-camera)** below. It creates the required `.venv-camera` environment and builds the updated package.

```bash
cd ~/Downloads/DronaAv-work
source /opt/ros/jazzy/setup.bash
source .venv-camera/bin/activate
source install/setup.bash
ros2 launch drone_sim swarm_four.launch.py num_drones:=4
```

This spawns 4 X3 quadcopters on the ground in a **3.0 m × 3.0 m** square:

| Drone | Spawn Position (X, Y, Z) |
|-------|--------------------------|
| X3_1 | (-1.5, -1.5, 0.1) |
| X3_2 | (+1.5, -1.5, 0.1) |
| X3_3 | (+1.5, +1.5, 0.1) |
| X3_4 | (-1.5, +1.5, 0.1) |

The launch generates the requested fleet and bridge configuration, then starts Gazebo, the ArUco localizer, and a camera monitor window. Wait for Gazebo and the monitor to open and for the drones to appear before starting the controller. The `num_drones` argument accepts 1–50; marker detection and camera coverage can limit practical fleet size.

---

### Run a Swarm Mission (Terminal 2)

Open a **new terminal** and source the workspace:

```bash
cd ~/Downloads/DronaAv-work
source /opt/ros/jazzy/setup.bash
source .venv-camera/bin/activate
source install/setup.bash
```

Then choose one of the following missions:

---

#### Mission A: Square Formation Translation

For four drones, maintains the rigid 3 m × 3 m square and translates the entire formation **+3.0 m along X**, then holds.

```bash
python3 scripts/x3_unified_swarm_controller.py --task square --localization vision --num-drones 4
```

**What happens:**
1. All 4 drones take off to 1.5 m
2. Square formation is verified
3. Entire square translates +3.0 m in X at 0.25 m/s
4. Formation holds at final position

---

#### Mission B: Line Formation + Travelling Vertical Wave

Reconfigures into a **straight line along Y** (1.0 m spacing), then translates along the line in **+Y** while a sinusoidal vertical wave travels through the drones. Translation uses a smooth profile and is capped against the configured overhead camera footprint; the requested distance may be reduced to keep the line in view. The swarm holds its final line position.

```bash
python3 scripts/x3_unified_swarm_controller.py --task line_wave --localization vision --num-drones 4
```

**What happens:**
1. All 4 drones take off to 1.5 m
2. Drones reconfigure into a straight line (Y-axis)
3. Line translates along +Y, with distance limited by available camera view, as the vertical wave propagates (3 cycles)
4. Translation and wave smoothly stop; drones hold the translated line

Set the requested travel distance with `--move-dist` (meters); the camera-based cap may reduce it.

**Wave Parameters:**
- Amplitude: 0.35 m
- Period: 6.0 s
- Cycles: 3
- Phase lag: 360°/N between adjacent drones (90° for four drones)

---

#### Mission C: Circular Formation + Rotating Vertical Wave

Reconfigures into a **circular ring** (R = 1.2 m), then executes a continuous rotating vertical wave around the ring.

```bash
python3 scripts/x3_unified_swarm_controller.py --task circle_wave --localization vision --num-drones 4
```

**What happens:**
1. All 4 drones take off to 1.5 m
2. Drones reconfigure into a circle (radius 1.2 m)
3. Rotating vertical wave sweeps around the ring (3 cycles)
4. Wave smoothly ramps out, drones hold final circular positions

---

## Single Drone Testing

For testing individual drones or basic controllers:

### Launch single drone
```bash
ros2 launch drone_sim x3_sim.launch.py
```

### Quick velocity command
```bash
ros2 topic pub --once /X3/gazebo/command/twist geometry_msgs/msg/Twist "{linear: {z: 0.5}}"
```

### Test scripts (increasing complexity)

| Script | Purpose | Command |
|--------|---------|---------|
| `x3_takeoff_test.py` | Basic vertical takeoff (2s) | `python3 scripts/x3_takeoff_test.py` |
| `x3_velocity_controller.py` | Open-loop forward motion (3s) | `python3 scripts/x3_velocity_controller.py` |
| `x3_position_controller.py` | 1D position control (+0.3m in X) | `python3 scripts/x3_position_controller.py` |
| `x3_3d_position_controller.py` | 3D position control (+0.3x, +0.2y, +0.2z) | `python3 scripts/x3_3d_position_controller.py` |
| `x3_trajectory_tracking.py` | Sinusoidal trajectory tracking (15s) | `python3 scripts/x3_trajectory_tracking.py` |
| `test_drone.py` | Test individual swarm drone (1-4) | `python3 scripts/test_drone.py <drone_id>` |

---

## Control Theory & Math

### 1. 3D Closed-Loop PID + Feedforward

The velocity command for each drone *i* is:

```
v_i(t) = v_ff(t) + Kp·e_i(t) + Ki·∫e_i(τ)dτ + Kd·(de_i/dt) + v_repulsion
```

**PID Gains (Unified Controller):**

| Parameter | Value |
|-----------|-------|
| Kp | 1.1 |
| Ki | 0.03 |
| Kd | 0.22 |
| Max Output | 0.60 m/s |
| Max Integral | 0.30 |

### 2. Body-Frame Velocity Transform

World-frame velocities are rotated into the drone's body frame using the yaw angle ψ:

```
v_x_body =  cos(ψ)·v_x_world + sin(ψ)·v_y_world
v_y_body = -sin(ψ)·v_x_world + cos(ψ)·v_y_world
```

### 3. Collision Avoidance (Artificial Potential Field)

When inter-drone distance drops below **d_min = 0.8 m**, a repulsive velocity is applied:

```
v_repulsion = gain × (d_min - d) / d × (p_i - p_j)
```

- Repulsion gain: 0.4
- Minimum separation threshold: 0.8 m

### 4. Smooth Trajectory Envelope

Zero-jerk quintic polynomial for ramp-in / ramp-out of wave oscillations:

```
s(u) = u² × (3 - 2u)        (Hermite smooth step, C¹ continuous)
```

### 5. Formation Geometries

| Formation | Parameters | Description |
|-----------|------------|-------------|
| **Square** | side = 3.0 m | 4 drones at corners of a square |
| **Line** | spacing = 1.0 m, axis = Y | 4 drones equally spaced along Y-axis |
| **Circle** | radius = 1.2 m | 4 drones equally spaced on a circle |

### 6. Non-Crossing Slot Assignment

Formation slots are assigned to match the original spawn quadrants, minimizing path crossings during transitions:

| Drone | Spawn Quadrant | Line Slot | Circle Angle |
|-------|---------------|-----------|-------------|
| X3_1 | (-1.5, -1.5) | Y = -1.5 | -135° |
| X3_2 | (+1.5, -1.5) | Y = -0.5 | -45° |
| X3_3 | (+1.5, +1.5) | Y = +0.5 | +45° |
| X3_4 | (-1.5, +1.5) | Y = +1.5 | +135° |

---

## Script Reference

### Main Controller

| Script | Lines | Description |
|--------|-------|-------------|
| **`x3_unified_swarm_controller.py`** | 622 | ★ Production swarm controller — all 3 missions (square, line_wave, circle_wave) |

### Supporting Scripts

| Script | Lines | Description |
|--------|-------|-------------|
| `x3_square_swarm.py` | 437 | Standalone square formation + translation controller |
| `formation_generator.py` | 85 | Pure geometry utility — generates square/line/circle coordinates |

### Development & Testing Scripts

| Script | Lines | Description |
|--------|-------|-------------|
| `x3_takeoff_test.py` | 96 | Open-loop vertical takeoff (vz = 0.2 m/s for 2s) |
| `x3_velocity_controller.py` | 84 | Open-loop forward motion (vx = 0.3 m/s for 3s) |
| `x3_position_controller.py` | 173 | Closed-loop 1D P-controller (X-axis only) |
| `x3_3d_position_controller.py` | 211 | Closed-loop 3D P-controller (X, Y, Z) |
| `x3_trajectory_tracking.py` | 198 | Feedforward + P-control sinusoidal trajectory tracker |
| `test_drone.py` | 71 | Quick test — move a specific swarm drone forward |

### Development Progression

```
x3_takeoff_test → x3_velocity_controller → x3_position_controller → x3_3d_position_controller
    → x3_trajectory_tracking → test_drone → x3_square_swarm → x3_unified_swarm_controller ★
```

---

## Configuration Reference

### Key Parameters (Unified Swarm Controller)

| Parameter | Default | CLI Override | Description |
|-----------|---------|-------------|-------------|
| `--task` | `line_wave` | `square`, `line_wave`, `circle_wave` | Mission to execute |
| `--altitude` | `1.5` | float | Flight altitude (m) |
| `--spacing` | `1.0` | float | Line formation inter-drone distance (m) |
| `--radius` | `1.2` | float | Circular formation radius (m) |
| `--wave-amp` | `0.35` | float | Wave oscillation amplitude (m) |
| `--wave-period` | `6.0` | float | Wave oscillation period (s) |
| `--wave-cycles` | `3` | int | Number of complete wave cycles |
| `--move-dist` | `3.0` | float | Requested translation distance (m); line-wave distance is camera-capped |
| `--speed` | `0.25` | float | Cruise speed for translation (m/s) |
| `--num-drones` | `4` | int | Drone count; must match `num_drones` in the launch command |
| `--localization` | `sim` | `sim`, `vision` | Gazebo or camera-derived odometry |

### Safety Parameters (Hardcoded)

| Parameter | Value | Description |
|-----------|-------|-------------|
| Min separation | 0.8 m | Collision avoidance trigger distance |
| Repulsion gain | 0.4 | Strength of repulsive velocity |
| Max horizontal speed | 0.60 m/s | Velocity saturation (XY) |
| Max vertical speed | 0.40 m/s | Velocity saturation (Z) |
| Odom watchdog timeout | 0.5 s | Emergency stop if telemetry lost |
| Control rate | 20 Hz | Main control loop frequency |

---

## Troubleshooting

| Issue | Solution |
|-------|----------|
| `gz: command not found` | Source ROS 2: `source /opt/ros/jazzy/setup.bash` |
| `Package 'drone_sim' not found` | Build and source: `colcon build && source install/setup.bash` |
| Drones don't move | Check `ros2 topic list` — ensure `/X3_1/cmd_vel` etc. exist |
| Drones drift / oscillate | Reduce PID gains (Kp, Ki) in the controller script |
| Odometry watchdog triggers | Ensure Gazebo is running and not paused |
| Formation assembly timeout | Increase the timeout threshold in `ASSEMBLE_FORMATION` state |
| `numpy` not found | `pip3 install numpy` |

### Useful Debug Commands

```bash
# List all active topics
ros2 topic list

# Monitor a drone's position
ros2 topic echo /X3_1/odom --field pose.pose.position

# Check topic publishing rate
ros2 topic hz /X3_1/odom

# Manually command a drone
ros2 topic pub --once /X3_1/cmd_vel geometry_msgs/msg/Twist "{linear: {z: 0.3}}"
```

---

## Contributors

- **Team**: Robotics Club, IIT Ropar
- **Competition**: Inter IIT Tech Meet 15.0 — Drona Aviation Swarm Challenge

---

*Built with ❤️ using ROS 2 Jazzy + Gazebo Harmonic*

## Simulation using the external ArUco camera

The localizer and camera monitor require OpenCV's `ArucoDetector` API
(OpenCV 4.7 or newer). On Ubuntu ROS Jazzy, create a venv that can still see
ROS's Python packages, then install OpenCV contrib without changing ROS's NumPy:

```bash
sudo apt install python3-venv python3-tk
python3 -m venv --system-site-packages .venv-camera
source /opt/ros/jazzy/setup.bash
source .venv-camera/bin/activate
python -m pip install --no-deps opencv-contrib-python==4.10.0.84
python3 -c 'import cv2; print(cv2.__version__, hasattr(cv2.aruco, "ArucoDetector"))'
```

The check should report version `4.10.0` and `True`.

The launch argument `num_drones` generates a world, drone models with unique
DICT_4X4_50 marker IDs, and a matching bridge config at startup. Counts from
1 to 50 are supported by the marker dictionary. `aruco_localizer.py` publishes
camera-derived odometry for each generated drone. The controller's
`--num-drones` value must match the launch argument. Gazebo odometry remains
available as reference data. The simulated overhead camera remains fixed at
7 m; the usable fleet size is also limited by camera coverage and marker image
size, so the software limit does not guarantee all markers are detectable at
once.

Launching the world also opens a camera monitor window. It shows detected
marker IDs and a virtual line connecting their image centers. Use **Reset
simulation** to reset Gazebo and return the swarm controller to its startup
state. The monitor requires the desktop Tk package (`python3-tk`).

Rebuild and source the workspace, then start the swarm world from the activated
camera venv so the localizer and monitor both use the contrib OpenCV:

```bash
cd ~/Downloads/DronaAv-work
source /opt/ros/jazzy/setup.bash
source .venv-camera/bin/activate
colcon build --packages-select drone_sim --symlink-install
source install/setup.bash
ros2 launch drone_sim swarm_four.launch.py num_drones:=4
```

In another terminal, source ROS, the workspace, and the same venv, then select
camera feedback for a mission:

```bash
python3 scripts/x3_unified_swarm_controller.py --task line_wave --localization vision --num-drones 4
python3 scripts/x3_unified_swarm_controller.py --task circle_wave --localization vision --num-drones 4
```

For six drones, set the same count in both terminals:

```bash
ros2 launch drone_sim swarm_four.launch.py num_drones:=6
python3 scripts/x3_unified_swarm_controller.py --task line_wave --localization vision --num-drones 6
```

Use `--localization sim` (the default) to use Gazebo odometry. The simulated
camera pose and intrinsics match the current SDF world; recalibrate them when
switching to a physical camera.
