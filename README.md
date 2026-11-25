# Multi-Quadrotor Circular Rotating Wave Simulation (ROS 2 Jazzy + Gazebo Harmonic)

A scalable ROS 2 Jazzy and Gazebo Harmonic multi-UAV simulation, overhead ArUco vision localization, trajectory generation, and closed-loop control stack for coordinated **3D Circular Rotating Wave** swarm flight (`X3_1` to `X3_N`, default `N = 4`).

---

## 1. Repository Structure

```text
DronaAv/
└── src/
    └── drone_sim/
        ├── circular_motion/
        │   ├── circular_structure_generator.py     # 50 Hz FSM & decoupled circular wave planner
        │   ├── aruco_odometry_bridge.py            # Dual-cam 6-DoF ArUco PnP + Live HUD + Mock bridge
        │   ├── preflight_circular_wave_validator.py# Offline kinematic, separation & frustum verifier
        │   ├── circular_wave_validation.png        # Generated 3D trajectory & safety verification plot
        │   ├── OVERVIEW_FOR_REVIEW.md              # Deep-dive mathematical & architectural reference
        │   └── README.md                           # Module-specific quick reference
        ├── config/
        │   └── gz_bridge_swarm.yaml                # ROS 2 <-> Gazebo Harmonic topic bridge mapping
        ├── launch/
        │   └── x3_sim.launch.py                    # 4-drone (or dynamic N-drone) Gazebo + HUD launcher
        ├── models/
        │   ├── X3_1/ .. X3_4/                      # Pluto-scaled (16 cm, 59 g) quadrotors + ArUco IDs 0..3
        │   ├── X3/                                 # Base quadrotor model assets
        │   └── aruco_markers/                      # ArUco marker material resources
        ├── scripts/
        │   ├── x3_swarm_gazebo_controller.py       # 50 Hz 3D PID + feedforward + APF repulsion controller
        │   ├── swarm_world_generator.py            # Dynamic 1..50 drone world, model & bridge generator
        │   └── start_gazebo.sh                     # Orphan-free staggered Gazebo Server -> GUI launcher
        ├── worlds/
        │   ├── swarm_four.sdf                      # 4-drone arena with dual 10 ft overhead cameras
        │   └── multicopter_velocity_control.sdf    # Legacy single-drone velocity demo world
        ├── CMakeLists.txt
        └── package.xml
```

---

## 2. Key Features

1. **Decoupled 3D Circular Rotating Wave Kinematics (`N >= 4` Scalable)**
   - Simultaneously executes uniform planar orbital rotation (`T_rot = 12.0 s`, `R = 0.80 m`) and a phase-shifted vertical travelling sine wave (`T_wave = 6.0 s`, `z_base = 1.30 m`, `amplitude = 0.30 m`), producing a smooth rotating saddle wave in 3D space.
   - Automatically scales circle radius for larger swarms (`N > 4`) to guarantee collision-free chord and arc spacing.

2. **5-Stage Finite State Machine with Minimum-Jerk Quintic Transitions**
   - Transitions deterministically through `WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE -> LAND` (`-> COMPLETED`).
   - Uses 5th-order minimum-jerk splines (`s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5`) for takeoff, circle entry, landing, and a **symmetric quintic wave envelope** (smooth ramp-in on wave entry and smooth ramp-out to flat `z_base` prior to landing) for continuous velocity and zero jerk spikes.

3. **Non-Crossing Optimal Circular Slot Assignment**
   - Locks the formation center `(x_c, y_c)` to the initial ground centroid, sorts drones counterclockwise by polar angle `atan2(y_0 - y_c, x_0 - x_c)`, and selects the cyclic slot shift minimizing total squared chord travel to perimeter slots `theta_k = k * (2*pi/N)`.
   - Guarantees zero path intersections during `ALIGN_CIRCLE`, even from randomized scattered ground spawns.

4. **Dual 10 ft (`3.048 m`) Overhead ArUco Vision Localization & Weighted Sensor Fusion**
   - Two overlapping overhead ceiling cameras (`(-0.30, 0, 3.048)` and `(+0.30, 0, 3.048)`) ensure 100% arena frustum visibility even at the `z = 1.60 m` wave crest.
   - Runs `cv2.solvePnP(..., SOLVEPNP_IPPE_SQUARE)` on top-mounted `DICT_4X4_50` markers (compatible with both OpenCV 4.6 and OpenCV 4.7+), compensates for 3D `base_link` marker offsets, and fuses multi-camera poses using inverse radial-distance weights `1 / (0.20 + d^2)` on `/<ns>/vision/odom`.
   - Runtime toggle (`localization:=sim|vision`) switches seamlessly between Gazebo ground truth and overhead camera vision.

5. **Interactive OpenCV Vision & Wave Telemetry HUD**
   - Displays live dual-camera overhead feeds with ArUco bounding boxes, projected 3D target bullseyes, and tracking drift vectors alongside a scrolling `Z(t)` wave graph and per-drone telemetry cards.
   - Includes clickable **`[RESTART (R)]`**, **`[RANDOMIZE (N)]`**, and **`[LAND (L)]`** controls (also bound to keys `R`, `N`, `L`) to reset Gazebo physics or scatter drones to random floor coordinates and restart the mission without restarting any terminal.

6. **Closed-Loop 3D PID + Feedforward + APF Repulsion Controller**
   - Combines analytical feedforward velocities (`/<ns>/cmd_vel`) with 3D PID position feedback (`/<ns>/target_pose`), yaw-compensated world-to-body velocity rotation, and pairwise **Artificial Potential Field (APF)** repulsion (`d_ij < 0.55 m`).

7. **Multi-Layer 50 Hz Safety Architecture & Auto-Reset Recovery**
   - **250 ms Telemetry Watchdog:** Holds last commanded hover setpoints with zero velocity if odometry drops on any vehicle.
   - **3D Pairwise Collision Guard (`d_safe = 0.40 m`):** Freezes orbital and wave phase accumulators on separation breach and resumes cleanly without phase jumps once clear.
   - **10 ft Camera Frustum Check & Offline Pre-Flight Validator:** Verifies separation (`min d_ij = 1.131 m >= 0.40 m`), speed (`0.524 m/s <= 1.50 m/s`), acceleration (`0.395 m/s^2 <= 2.00 m/s^2`), and ceiling clearance before flight.
   - **Gazebo Clock-Rollback Detection:** Automatically detects Gazebo's native `|<<` reset button and re-initializes all stateful ROS 2 nodes cleanly.

---

## 3. Prerequisites

- **OS:** Ubuntu 24.04 LTS
- **Middleware:** ROS 2 Jazzy Jalisco (`ros-jazzy-desktop`, `ros-jazzy-ros-gz-bridge`)
- **Simulator:** Gazebo Harmonic (`gz-sim` 8.x)
- **Python Libraries:** `python3-numpy`, `python3-matplotlib`, `python3-opencv`

---

## 4. Build & Run Instructions

Every block below automatically locates and enters the `DronaAv` repository root, so you can paste any block directly into a brand-new terminal window.

### Step 1: Build the Workspace

```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drone_sim
source install/setup.bash
```

### Step 2: Run Offline Pre-Flight Validation (Optional)

Verifies minimum 3D inter-drone distance, velocity/acceleration limits, and 10 ft camera frustum geometry, and saves `src/drone_sim/circular_motion/circular_wave_validation.png`:

```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim preflight_circular_wave_validator
```

*(Or directly via Python from the repository root: `python3 src/drone_sim/circular_motion/preflight_circular_wave_validator.py`)*

### Step 3: Launch 4-Drone Gazebo Simulation + Circular Wave

Open **two terminals**:

**Terminal 1 — Launch 4-Drone Gazebo Harmonic Simulation & Live HUD:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py
```

**Terminal 2 — Start the Circular Rotating Wave Trajectory Generator:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run drone_sim circular_wave_generator
```

---

## 5. Advanced Execution Modes

### A. Pure Vision-Localized Closed-Loop Flight (`localization:=vision`)
Fly all 4 quadrotors using 6-DoF ArUco pose estimates fused from the dual 10 ft overhead Gazebo cameras:

```bash
# Terminal 1:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py localization:=vision

# Terminal 2:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator --ros-args -p localization_source:=vision
```

### B. Dynamic `N`-Drone Swarm Scaling (`num_drones:=N`, `1..50`)
Automatically generates `N` ArUco-tagged models, world SDF, and bridge mappings, and auto-scales the safe circle radius (`radius:=-1.0`):

```bash
# Terminal 1:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py num_drones:=6

# Terminal 2:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator --ros-args -p num_drones:=6 -p radius:=-1.0
```

### C. Standalone Offline Testing (Without Gazebo)
Test the 50 Hz trajectory generator and FSM transitions headlessly using the mock odometry responder:

```bash
# Terminal 1 (Mock Odometry Publisher at 30 Hz):
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim aruco_odometry_bridge

# Terminal 2 (Circular Wave Generator at 50 Hz):
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator

# Terminal 3 (Inspect Published Setpoints & Rate):
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 topic hz /X3_1/target_pose
ros2 topic echo /X3_1/cmd_vel --once
```

---

## 6. Interactive Controls & Mission Topics

- **HUD Keyboard / Mouse Shortcuts** (when the HUD window is focused):
  - **`R` / `RESTART (R)`:** Resets Gazebo world to default spawns and restarts the FSM from `WAITING_ODOM`.
  - **`N` / `RANDOMIZE (N)`:** Scatters all drones to random collision-free ground poses inside the camera FOV and restarts non-crossing circle formation.
  - **`L` / `LAND (L)`:** Smoothly ramps wave amplitude to zero (`z_base`) and lands all drones.
- **CLI Mission Triggers:**
  ```bash
  # Trigger smooth wave ramp-down and landing:
  ros2 topic pub --once /swarm/land std_msgs/msg/Empty "{}"

  # Reset the trajectory FSM:
  ros2 topic pub --once /swarm/reset std_msgs/msg/Empty "{}"
  ```

---

## 7. Key Parameters (`circular_wave_generator`)

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `num_drones` | `4` | Number of quadrotors (`X3_1` .. `X3_N`) |
| `localization_source` | `'sim'` | `'sim'` (`/<ns>/odometry`) or `'vision'` (`/<ns>/vision/odom`) |
| `radius` | `0.80` | Circle radius (m); auto-scales via `max(0.80, (N * 0.45) / (2 * pi))` when `<= 0` |
| `z_base` | `1.30` | Nominal hover altitude (m) |
| `amplitude` | `0.30` | Vertical sine wave amplitude (m) (`[1.00 m, 1.60 m]` altitude band) |
| `t_rot` | `12.0` | Planar orbital revolution period (s) |
| `t_wave` | `6.0` | Vertical travelling sine wave period (s) |
| `rate_hz` | `50.0` | Control loop and setpoint publish frequency (Hz) |
| `d_safe` | `0.40` | Hard 3D Euclidean collision-freeze threshold (m) |
| `align_duration` | `5.0` | Quintic minimum-jerk circle entry duration (s) |
| `wave_ramp_duration` | `2.0` | Symmetric quintic wave ramp-in / ramp-out duration (s) |
| `watchdog_timeout` | `0.25` | Per-drone odometry timeout before hover hold (`250 ms`) |
