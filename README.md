# Fault-Tolerant, Self-Healing Multi-Quadrotor Circular Rotating Wave Stack (`drone_sim`)

A production ROS 2 Jazzy / Humble (Python 3.10-compatible) and Gazebo Harmonic multi-UAV simulation, anti-flip overhead ArUco vision localization, **fault-tolerant self-healing Circular Rotating Wave (`4 -> 3 -> 2 -> 1`, generalizable to any initial `N >= 2`)** trajectory planner, closed-loop Gazebo true-kill controller, **Cascaded Thrust-Vectoring MagisV2 RC hardware controller**, and **PX4 NED/FRD Attitude Offboard bridge** stack (`X3_1` to `X3_N`, default `N = 4`).

For full mathematical derivations, kinematic proofs, timing derivations, Gazebo physics audits, and JSON wire schemas, see [`src/drone_sim/circular_motion/OVERVIEW_FOR_REVIEW.md`](src/drone_sim/circular_motion/OVERVIEW_FOR_REVIEW.md).

---

## 1. Repository Structure

```text
.
├── requirements.txt                                   # Python dependency manifest (NumPy <2.0, OpenCV-ArUco, Matplotlib, WebSockets, Pytest)
├── README.md                                          # Root installation, verification & execution guide
└── src/
    └── drone_sim/
        ├── circular_motion/
        │   ├── ring_geometry.py                       # Pure-Python geometry, wrap_angle_pi, CCW slot solver, quintic/Hermite & polar/wave FF
        │   ├── fault_monitor.py                       # Pure-Python 50 Hz fault triggers, ArUco Z-spike filter, hysteresis & safety guards
        │   ├── circular_structure_generator.py        # 50 Hz 3s+3s self-healing FSM, /swarm/command & /swarm/state JSON, Task 1 LINE_WAVE
        │   ├── circular_structure_generator_baseline.py # Verbatim preserved competition 4-drone baseline backup
        │   ├── aruco_odometry_bridge.py               # Centered 10 ft (80 deg HFOV) solvePnPGeneric localizer + HUD + /swarm/mock_fault harness
        │   ├── pluto_cascaded_rc_controller.py        # 2-stage Cascaded PI-PID + 3D thrust vectoring + MagisV2 RC PWM bridge
        │   ├── px4_rpyt_bridge.py                     # ENU/FLU -> PX4 NED/FRD Offboard Attitude Setpoint bridge
        │   ├── preflight_circular_wave_validator.py   # Multi-ring (N=4,3,2) & polar shrink (4->3->2) offline kinematic & FOV validator
        │   ├── test_self_healing_circular_swarm.py    # 8-part offline pure-Python unit test suite (pytest / unittest)
        │   ├── circular_wave_validation.png           # Generated 3D trajectory & pairwise clearance verification plot
        │   ├── OVERVIEW_FOR_REVIEW.md                 # In-depth mathematical, control & systems engineering reference
        │   └── README.md                              # Module-specific quick reference
        ├── config/
        │   └── gz_bridge_swarm.yaml                   # ROS 2 <-> Gazebo Harmonic topic bridge (/enable + /gazebo/command/twist + odom + cam)
        ├── launch/
        │   └── x3_sim.launch.py                       # Multi-drone Gazebo + HUD + RC/PX4 bridges launcher
        ├── models/
        │   ├── X3_1/ .. X3_4/                         # Pluto-scaled (16 cm, 59 g) quadrotors + DICT_4X4_50 ArUco IDs 0..3
        │   ├── X3/                                    # Base quadrotor model assets
        │   └── aruco_markers/                         # ArUco marker material resources
        ├── scripts/
        │   ├── x3_swarm_gazebo_controller.py          # 50 Hz 3D PID + FF + active-only APF + true Gazebo kill (/enable=False & rapid floor drop)
        │   ├── swarm_world_generator.py               # Dynamic 1..50 drone world, model & bridge generator
        │   └── start_gazebo.sh                        # Orphan-free staggered Gazebo Server -> GUI launcher
        ├── worlds/
        │   ├── swarm_four.sdf                         # 4-drone arena with single centered 10 ft (3.048 m, 80 deg HFOV) overhead camera
        │   └── multicopter_velocity_control.sdf       # Single-drone velocity demo world
        ├── CMakeLists.txt
        └── package.xml
```

---

## 2. Key Engineering Capabilities

1. **Sequential `3s + 3s` Fault-Tolerant Self-Healing (`4 -> 3 -> 2 -> 1`, Generalizable to $N \ge 2$):**
   - **Dynamic Collision-Safe Radius Scaling:** `N=4 -> 0.80 m` (`90°`, chord `1.131 m`), `N=3 -> 0.65 m` (`120°`, chord `1.126 m`), `N=2 -> 0.50 m` (`180°`, chord `1.000 m`), `N=1 -> 0.00 m` (`DEGRADED_HOVER` at permanent centroid `(center_x, center_y, z_base)`), all strictly inside a single `10 ft` (`3.048 m`, `80°` HFOV) ceiling camera frustum (`R <= 0.815 m` at wave crest `1.60 m`).
   - **Four 50 Hz Fault Triggers & Anti-Flapping Hysteresis:** Detects `odom_timeout > 0.25 s`, `tracking_error > 0.40 m`, ArUco-spike-protected `grounded_floor` (`z < 0.25 m` and `|vz| < 0.20 m/s` for `0.30 s`), and explicit operator `KILL_DRONE` / disarm; requires `0.50 s` continuous `< 0.25 m` error to recover.
   - **Two-Stage Grace & Rear-End Guard:** `3.0 s` `FAULT_FLY_GRACE` (cut short immediately if any trailing drone closes within `< 0.45 m`) followed by `3.0 s` constant-$\alpha$ braked `FAULT_HOVER_WAIT`, then `KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY -> CIRCULAR_WAVE` (or `GLOBAL_FAILSAFE` if $\ge 2$ drones drop within `1.50 s`).
   - **Zero-Crossing Polar Reconfiguration & C1 Hermite Continuity:** Circular-mean minimum-displacement CCW slot solver (`wrap_angle_pi`) and velocity-continuous cubic Hermite re-seeding if a second drone faults mid-spline.

2. **True Gazebo Eviction Physics (Eliminating `MulticopterVelocityControl` Hover Lock):**
   - Sending `Twist(0, 0, 0)` to Gazebo's `MulticopterVelocityControl` commands mid-air hover. Upon eviction or `KILL_DRONE`, `x3_swarm_gazebo_controller.py` clears cached setpoints, cuts rotors via `/X3_i/enable = False` (or executes `-1.5 m/s` rapid descent if `/enable` is unbridged), and excludes fallen vehicles from pairwise APF repulsion.

3. **Preserved Competition Baseline:**
   - The original 4-drone trajectory node is preserved byte-for-byte at `src/drone_sim/circular_motion/circular_structure_generator_baseline.py` (`ros2 run drone_sim circular_wave_generator_baseline`).

---

## 3. Prerequisites & Installation (`apt` + `requirements.txt`)

### 3.1 System & ROS 2 / Gazebo Packages (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git curl \
  python3-pip python3-venv python3-colcon-common-extensions python3-rosdep \
  ros-${ROS_DISTRO:-jazzy}-desktop \
  ros-${ROS_DISTRO:-jazzy}-ros-gz \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge \
  ros-${ROS_DISTRO:-jazzy}-cv-bridge
```

### 3.2 Python Dependencies via `requirements.txt`

Create a virtual environment inheriting system ROS 2 packages (`rclpy`, `cv_bridge`) and install `requirements.txt` (`numpy<2.0`, `opencv-contrib-python` for `cv2.aruco`, `matplotlib`, `websockets`, `PyYAML`, `pytest`):

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

*(Alternative without a virtualenv on Ubuntu 24.04 PEP 668: `python3 -m pip install --user --break-system-packages -r requirements.txt`.)*

---

## 4. Build, Automated Verification & Execution

### Step 1: Build the Package & Run Offline Unit + Kinematic Validators

```bash
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate

colcon build --symlink-install --packages-select drone_sim
source install/setup.bash

# 1. Pure-Python unit test suite (8/8 geometry, spline, hysteresis & safety tests):
pytest src/drone_sim/circular_motion/test_self_healing_circular_swarm.py -v

# 2. Multi-ring (N=4, 3, 2) & polar shrink (4->3, 3->2) pre-flight validator:
ros2 run drone_sim preflight_circular_wave_validator
```

### Step 2: Launch Live 4-Drone Gazebo Harmonic Simulation + Self-Healing Planner

**Terminal 1 — Gazebo Harmonic + Bridges + True-Kill Swarm Controller (`sim` ground-truth or `vision` ArUco):**

```bash
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
source install/setup.bash

# Ground-truth odometry mode:
ros2 launch drone_sim x3_sim.launch.py localization:=sim

# Or single-camera 10 ft overhead ArUco PnP vision mode:
# ros2 launch drone_sim x3_sim.launch.py localization:=vision
```

**Terminal 2 — Fault-Tolerant Self-Healing Circular Wave Trajectory Generator:**

```bash
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
source install/setup.bash

ros2 run drone_sim circular_wave_generator --ros-args -p localization_source:=sim
```

### Step 3: Trigger Live Fault / Kill & Self-Healing Reconfiguration (`4 -> 3 -> 2 -> 1`)

**Terminal 3 — Operator Commands & Telemetry Inspection:**

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Immediate operator kill & physical Gazebo rotor-cut drop on X3_2 (4 -> 3 shrink to R=0.65 m, 120 deg):
ros2 topic pub --once /swarm/command std_msgs/msg/String \
  '{data: "{\"cmd_id\":\"1\",\"action\":\"KILL_DRONE\",\"drone_id\":\"X3_2\",\"reason\":\"manual_disarm\"}"}'

# Monitor 10 Hz structured self-healing state JSON:
ros2 topic echo /swarm/state

# Smooth landing or global E-Stop:
ros2 topic pub --once /swarm/command std_msgs/msg/String '{data: "{\"cmd_id\":\"2\",\"action\":\"LAND_ALL\"}"}'
ros2 topic pub --once /swarm/emergency_stop std_msgs/msg/Empty "{}"
```

### Step 4: Standalone Headless Mock Mode (No Gazebo Required)

```bash
# Terminal 1: Closed-loop mock responder + /swarm/mock_fault harness
ros2 run drone_sim aruco_odometry_bridge --ros-args -p use_mock:=true -p simulate_motion:=true

# Terminal 2: Self-healing trajectory generator
ros2 run drone_sim circular_wave_generator

# Terminal 3: Inject 3s+3s freeze fault (or recover within 6.0 s!)
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"freeze_pose\"}"}'
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"recover\"}"}'
```
