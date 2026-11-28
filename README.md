# Multi-Quadrotor Circular Rotating Wave Simulation & Hardware Control Stack

A scalable ROS 2 Jazzy and Gazebo Harmonic multi-UAV simulation, anti-flip overhead ArUco vision localization, trajectory generation, closed-loop Gazebo control, **Cascaded Thrust-Vectoring MagisV2 RC hardware control**, and **PX4 NED/FRD Attitude Offboard bridge** stack for coordinated **3D Circular Rotating Wave** swarm flight (`X3_1` to `X3_N`, default `N = 4`).

---

## 1. Repository Structure

```text
DronaAv/
└── src/
    └── drone_sim/
        ├── circular_motion/
        │   ├── circular_structure_generator.py     # 50 Hz FSM & decoupled circular wave planner
        │   ├── aruco_odometry_bridge.py            # Single/dual-cam anti-flip solvePnPGeneric + HUD + Mock bridge
        │   ├── pluto_cascaded_rc_controller.py     # 2-stage Cascaded PI-PID + 3D thrust vectoring + MagisV2 RC
        │   ├── px4_rpyt_bridge.py                  # ENU/FLU -> PX4 NED/FRD Offboard Attitude Setpoint bridge
        │   ├── preflight_circular_wave_validator.py# Offline kinematic, separation & frustum verifier
        │   ├── circular_wave_validation.png        # Generated 3D trajectory & safety verification plot
        │   ├── OVERVIEW_FOR_REVIEW.md              # Deep-dive mathematical & architectural reference
        │   └── README.md                           # Module-specific quick reference
        ├── config/
        │   └── gz_bridge_swarm.yaml                # ROS 2 <-> Gazebo Harmonic topic bridge mapping
        ├── launch/
        │   └── x3_sim.launch.py                    # Multi-drone Gazebo + HUD + RC/PX4 bridges launcher
        ├── models/
        │   ├── X3_1/ .. X3_4/                      # Pluto-scaled (16 cm, 59 g) quadrotors + ArUco IDs 0..3
        │   ├── X3/                                 # Base quadrotor model assets
        │   └── aruco_markers/                      # ArUco marker material resources
        ├── scripts/
        │   ├── x3_swarm_gazebo_controller.py       # 50 Hz 3D PID + feedforward + APF repulsion controller
        │   ├── swarm_world_generator.py            # Dynamic 1..50 drone world, model & bridge generator
        │   └── start_gazebo.sh                     # Orphan-free staggered Gazebo Server -> GUI launcher
        ├── worlds/
        │   ├── swarm_four.sdf                      # 4-drone arena with single centered 10 ft camera (R=0.60m)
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

4. **Dual 10 ft (`3.048 m`) Overhead Anti-Flip ArUco Vision Localization & Fusion**
   - Two overlapping overhead ceiling cameras (`(-0.30, 0, 3.048)` and `(+0.30, 0, 3.048)`) ensure 100% arena frustum visibility even at the `z = 1.60 m` wave crest.
   - Uses `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` with an **upright-normal gate (`R_cam[2, 2] <= 0`)** to eliminate planar ArUco mirror-flip ambiguity, a `0.50 m` outlier jump gate with `> 15`-frame dropout re-acquisition, and inverse radial-distance multi-camera fusion on `/<ns>/vision/odom`.

5. **Cascaded Thrust-Vectoring & Physical MagisV2 RC Output (`pluto_cascaded_rc_controller`)**
   - Implements a 50 Hz **2-stage Cascaded Position PI + Velocity PID** loop with IIR low-pass velocity estimation (`alpha = 0.20`), analytical acceleration feedforward, and **exact nonlinear 3D Thrust-Vectoring Inversion (`Frame W -> Frame C -> Frame B`)**.
   - Outputs desired `(roll, pitch, thrust)` on `/<ns>/attitude_thrust_sp` and 8-channel `1000–2000` MagisV2 MSP RC commands on `/<ns>/magis_rc` (plus `/drone_command` `PlutoMsg` automatically when `custom_msgs` is built).

6. **PX4 NED/FRD Attitude Offboard Bridge (`px4_rpyt_bridge`)**
   - Transforms ENU/FLU attitude & thrust setpoints into PX4's **World NED / Body FRD** convention (`phi_FRD = +phi_FLU`, `theta_FRD = -theta_FLU`, `psi_NED = pi/2 - psi_ENU`, `thrust_body = [0, 0, -u_thr]`).
   - Streams `OffboardControlMode(attitude=True)` and `VehicleAttitudeSetpoint` with `BEST_EFFORT` + `TRANSIENT_LOCAL` QoS and performs automatic `1.5 s` pre-arm streaming before switching PX4 into Offboard mode and arming (while always mirroring standard ROS 2 topics `/<ns>/px4_ned/attitude_setpoint` and `/<ns>/px4_ned/thrust_z`).

7. **Interactive OpenCV HUD, APF Repulsion & Multi-Layer 50 Hz Safety Guards**
   - Live OpenCV HUD with clickable **`[RESTART (R)]`**, **`[RANDOMIZE (N)]`**, and **`[LAND (L)]`** controls, `250 ms` telemetry watchdog, `0.40 m` 3D collision-freeze guard, pairwise APF repulsion (`d_ij < 0.55 m`), and automatic Gazebo `|<<` clock-rollback recovery.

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

### Step 3: Launch 4-Drone Gazebo Simulation + Circular Wave

Open **two terminals**:

**Terminal 1 — Launch 4-Drone Gazebo Harmonic, Live HUD, MagisV2 RC & PX4 Bridges:**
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

## 5. Advanced Execution Modes & Hardware Telemetry Inspection

### A. Pure Vision-Localized Closed-Loop Flight (`localization:=vision`)
Fly all 4 quadrotors using anti-flip 6-DoF ArUco pose estimates fused from the single centered 10 ft overhead Gazebo camera in 4-drone mode (dual cameras for N != 4):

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

### B. Inspect Live MagisV2 RC (`1000–2000`) & PX4 NED/FRD Setpoints
While the simulation (or offline bridge) is running, inspect the live hardware-ready controller streams:

```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# 8-channel MagisV2 MSP RC [roll, pitch, throttle, yaw, aux1..aux4]:
ros2 topic echo /X3_1/magis_rc --once

# Desired ENU/FLU (roll_rad, pitch_rad, thrust_N) from nonlinear 3D thrust vectoring:
ros2 topic echo /X3_1/attitude_thrust_sp --once

# PX4 NED attitude quaternion & FRD upward thrust (-Z):
ros2 topic echo /X3_1/px4_ned/attitude_setpoint --once
ros2 topic echo /X3_1/px4_ned/thrust_z --once
```

### C. Dynamic `N`-Drone Swarm Scaling (`num_drones:=N`, `1..50`)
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

### D. Standalone Offline Testing (Without Gazebo)
```bash
# Terminal 1 (Mock Odometry Publisher at 30 Hz):
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim aruco_odometry_bridge

# Terminal 2 (Circular Wave Generator at 50 Hz):
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator
```

---

## 6. Interactive Controls & Key Parameters

- **HUD Keyboard / Mouse Shortcuts:** `R` (`RESTART`), `N` (`RANDOMIZE`), `L` (`LAND`).
- **CLI Mission Triggers:** `ros2 topic pub --once /swarm/land std_msgs/msg/Empty "{}"` and `ros2 topic pub --once /swarm/reset std_msgs/msg/Empty "{}"`.

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `num_drones` | `4` | Number of quadrotors (`X3_1` .. `X3_N`) |
| `localization_source` | `'sim'` | `'sim'` (`/<ns>/odometry`) or `'vision'` (`/<ns>/vision/odom`) |
| `radius` | `0.0` (auto) | `0.60 m` in 4-drone single-camera mode; `max(0.80, (N * 0.45) / (2 * pi))` for `N != 4` |
| `z_base` | `1.30` | Nominal hover altitude (m) |
| `amplitude` | `0.30` | Vertical sine wave amplitude (m) (`[1.00 m, 1.60 m]` altitude band) |
| `t_rot` | `12.0` | Planar orbital revolution period (s) |
| `t_wave` | `6.0` | Vertical travelling sine wave period (s) |
| `rate_hz` | `50.0` | Control loop and setpoint publish frequency (Hz) |
| `d_safe` | `0.40` | Hard 3D Euclidean collision-freeze threshold (m) |
| `watchdog_timeout` | `0.25` | Per-drone odometry timeout before hover hold (`250 ms`) |
