# Autonomous Multi-UAV Swarm Platform — Foundational MagisV2 Stack, Vision, Self-Healing Waves, Pre-Flight Validator & Offline GCS

An end-to-end **ROS 2 Humble (Ubuntu 22.04, Python 3.10 Airlink) & ROS 2 Jazzy (Ubuntu 24.04)** autonomous multi-quadrotor platform giving equal engineering depth to **foundational physical hardware & Gazebo simulation infrastructure** and **fault-tolerant self-healing swarm execution, hardware/pipeline Pre-Flight Validation, and a 100% offline Ground Control Station (GCS)**.

---

## Table of Contents

1. [End-to-End Architecture Overview](#1-end-to-end-architecture-overview)
2. [Foundational Stack: Pluto 1.2 Hardware, Wi-Fi STA, MagisV2 MSP, Vision & Baselines](#2-foundational-stack-pluto-12-hardware-wi-fi-sta-magisv2-msp-vision--baselines)
3. [Unified Self-Healing Swarm Engine (Task 1 Line Wave & Task 2 Circular Wave)](#3-unified-self-healing-swarm-engine-task-1-line-wave--task-2-circular-wave)
4. [Pre-Flight Validator, ROS 2 Pipeline Health Strip & Primus V5 Motor Workbench](#4-pre-flight-validator-ros-2-pipeline-health-strip--primus-v5-motor-workbench)
5. [Two-Lane Localhost GCS Backend & 100% Offline 3D/2D Web Portal](#5-two-lane-localhost-gcs-backend--100-offline-3d2d-web-portal)
6. [Repository Structure & Preserved Baselines](#6-repository-structure--preserved-baselines)
7. [Prerequisites & Environment Setup](#7-prerequisites--environment-setup)
8. [Verified Build & Automated Test Suite](#8-verified-build--automated-test-suite)
9. [Verified Execution Guide (Sim, Headless Mock, Pre-Flight Scenarios & Hardware)](#9-verified-execution-guide-sim-headless-mock-pre-flight-scenarios--hardware)
10. [Documentation Index & Troubleshooting](#10-documentation-index--troubleshooting)

---

## 1. End-to-End Architecture Overview

All subsystems operate in a single right-handed **ENU (`world`)** coordinate frame anchored to floor fiducial **ArUco Tag `ID 100` (`(0, 0, 0)`)**:

```text
  +---------------------------------------------------------------------------------------+
  | 1. OVERHEAD VISION & LOCALIZATION (pluto_localization / aruco_odometry_bridge)        |
  |    - 3.05 m (10 ft) nadir camera(s), SOLVEPNP_IPPE_SQUARE + LM + upright Z-gating     |
  |    - Publishes /<ns>/odometry, /<ns>/vision/odom, /d<k>_odom, /aruco/diagnostics      |
  +-------------------------------------------+-------------------------------------------+
                                              |
                                              v
  +---------------------------------------------------------------------------------------+
  | 2. UNIFIED SELF-HEALING PLANNER (circular_wave_sim: unified_healing_swarm @ 50 Hz)    |
  |    - Task 1 Line Wave: L(N) = (N-1)d contraction (3d -> 2d -> 1d -> 0)                |
  |    - Task 2 Circular Wave: R(N) polar contraction (0.80 -> 0.65 -> 0.50 -> 0.00 m)    |
  |    - 3.0s Fly-Grace (+ <0.45m proximity hold) + 3.0s Hover-Wait -> Evict & Resync     |
  |    - Zero-Bounce Safe Land (<= 0.32 m/s) & Instant Latched Remote E-Stop              |
  +--------------------+-------------------------------------------+----------------------+
                       | /<ns>/target_pose & /d<k>_trajectory_setpoint    | /swarm/state
                       v                                                  v
  +-------------------------------------------+   +---------------------------------------+
  | 3. FLIGHT CONTROLLERS & MAGISV2 DRIVERS   |   | 4. GCS BACKEND & PRE-FLIGHT VALIDATOR |
  | - Sim: x3_swarm_gazebo_controller (PID +  |   | - Lane 1 (:8765): websocket_server    |
  |   FF + APF + /enable cut + LAND latch)    |   | - Lane 2 (:8080): video_server (MJPEG)|
  | - HW: pluto_trajectory_controller &       |   | - Node: preflight_validator (4-Layer  |
  |   pluto_cascaded_rc_controller -> TCP :23 |   |   ROS Graph/QoS Audit + IMU/Cam/FOV + |
  |   plutodrone (/dN_fc_status + M5-M8 Spin) |   |   Primus V5 Motor Test Orchestrator)  |
  +-------------------------------------------+   +-------------------+-------------------+
                                                                      |
                                                                      v
                                                  +---------------------------------------+
                                                  | 5. OFFLINE REACT/3D GCS WEB PORTAL    |
                                                  | - 60 FPS Three.js 3D + 2D Radar/Elev  |
                                                  | - Pre-Flight Workspace & M5-M8 Bench  |
                                                  | - Blurred-Red Advisory Override Modal |
                                                  +---------------------------------------+
```

---

## 2. Foundational Stack: Pluto 1.2 Hardware, Wi-Fi STA, MagisV2 MSP, Vision & Baselines

### 2.1 Pluto 1.2 / Primus V5 Hardware & Wi-Fi Station Setup (`src/pluto_ros2_package/`)
- **Official ROS 2 ABI (`custom_msgs`):** Preserves `PlutoMsg.msg` (`1000..2000 µs` RC channels `rc_roll`, `rc_pitch`, `rc_yaw`, `rc_throttle`, `rc_aux1..4`, trims, command type), `PlutoMsgAP.msg`, `SensorMsg.msg` (`roll`, `pitch`, `yaw`, `acc_x..z`, `gyro_x..z`, `mag_x..z`, `alt`, `battery`, `rssi`), and `PlutoPilot.srv` 100% unchanged.
- **Wi-Fi AP to Multi-Drone Station Mode (`pluto_config_wifi`):** Configures each Pluto 1.2 ESP-based Wi-Fi module from standalone Access Point (`192.168.4.1:23`) into shared router Station (`STA`) mode (`+++AT STA <SSID> <PASS>`, `AT MODE 3`) so $N$ drones receive dedicated static DHCP leases (e.g., `192.168.1.101..104`) over TCP port `23`.
- **Hardened Multi-Drone MSP v1 Driver (`plutodrone` & `plutoserver`):**
  - Per-instance TCP sockets (`TCP_NODELAY`) and independent `Communication` byte-stream state machines (`$M<` / `$M>`) with signed 16/32-bit little-endian decoding (`read_s16`, `read_u16`, `read_s32`) and MagisV2 extended millivolt battery decoding (`MSP_ANALOG = 110`: `read_u16() / 1000.0`).
  - Publishes un-truncated float attitude & raw sensor diagnostics on **`/d{id}_fc_status`** (`~15 Hz` JSON: `0.1°` `roll_deg/pitch_deg`, `acc_x..z` at `512 LSB = 1g`, `gyro_x..z`, `battery_v`, `battery_soc`, `MSP_MOTOR = 104`, `tcp_connected`, `last_rx_age_ms`, `armed`, `rc_channels`) while maintaining full `/d{id}_pluto_service` compatibility with `PlutoServer` (`/d{id}_sensor_data`).
  - Implements thread-safe **`MSP_SET_MOTOR = 214`** bench spin testing via `/d{id}_motor_test`, serialized exclusively inside `write_function()` with disarmed-only interlocks (`rc_aux4 = 1200`), hard PWM cap (`<= 1300 µs`), and `<= 2.0 s` auto-cutoff zeroing.

### 2.2 Overhead ArUco Vision Localization & Gazebo Harmonic Simulation
- **Physical USB Overhead Localizer (`src/pluto_localization/`):** Captures `1280×720` MJPG frames, runs `DICT_4X4_50` sub-pixel detection + `SOLVEPNP_IPPE_SQUARE` + Levenberg-Marquardt refinement + 6-point floor SVD calibration (`calibrate_camera`), and publishes `/d1_odom .. /dN_odom`.
- **Multi-Mode Vision & Mock Bridge (`aruco_odometry_bridge.py`):** Supports Gazebo `10 ft` (`3.048 m`, `80°` HFOV) single/dual-camera vision (`use_gazebo_vision:=true`), physical USB cameras, and 50 Hz closed-loop mock responder (`use_mock:=true`), publishing `/{ns}/odometry`, `/{ns}/vision/odom`, `/d{id}_odom`, `/aruco/origin_locked`, and **`/aruco/diagnostics`** (configurable `marker_size_m`, FPS, latency, exposure/glare/sharpness, un-zeroed camera R/P/Y, inner-80% FOV bounds, duplicate-ID count).
- **Preserved Foundational Baselines (`circular_motion/*_baseline.py`):** Retains verbatim `circular_structure_generator_baseline.py`, `circular_self_healing_baseline.py`, `line_wave_generator_baseline.py`, and `virtual_structure_generator_baseline.py` for clean milestone regression benchmarking.

---

## 3. Unified Self-Healing Swarm Engine (Task 1 Line Wave & Task 2 Circular Wave)

Implemented in `unified_healing_swarm.py` backed by ROS-independent `ring_geometry.py` and `fault_monitor.py`:

| Feature | Task 1: Collinear Line Wave (`task:=line_wave`) | Task 2: Circular Rotating Wave (`task:=circular_wave`) |
|---|---|---|
| **Nominal Geometry ($N=4$)** | Centered slots `[-1.5d, -0.5d, +0.5d, +1.5d]`, `d = 0.70 m`, span `L = 2.10 m` | Equispaced CCW ring `R = 0.80 m` (chord `1.131 m`), `T_rot = 12.0 s` |
| **Self-Healing Contraction ($4 \to 3 \to 2 \to 1$)** | Span contracts $L(N) = (N-1)d$: `2.10 → 1.40 → 0.70 → 0.00 m` (`<= 0.5d` shift, zero crossings) | Radius contracts $R(N)$: `0.80 → 0.65 → 0.50 → 0.00 m` (circular-mean polar splines) |
| **3s + 3s Fault Isolation** | `250 ms` odom watchdog + `0.40 m` drift trigger $\to$ `3.0 s` `FAULT_FLY_GRACE` (`< 0.45 m` proximity early-hold) $\to$ `3.0 s` `FAULT_HOVER_WAIT` (quintic brake) $\to$ `KILL_AND_CLEAR` $\to$ `LEVEL_Z` $\to$ `RECONFIG_XY` | Identical 15-state FSM + `0.50 s` recovery hysteresis + `0.30 s` ArUco Z-spike filter + `1.50 s` correlated 2-drone drop `GLOBAL_FAILSAFE` |
| **Safe Land & Actuator Split** | Monotonic velocity-limited `/swarm/land` (`<= 0.32 m/s`, zero bounce) + touchdown latch | Gazebo cuts `/enable`; Pluto hardware disarms (`1500/1500/1000/1500`, `AUX4=1200`) with zero dive commands |

---

## 4. Pre-Flight Validator, ROS 2 Pipeline Health Strip & Primus V5 Motor Workbench

Recreated cleanly in `src/ground_control/` (`preflight_config.yaml`, `preflight_validator_core.py`, `preflight_validator_node.py`) and `web_portal/src/components/preflight/`:

- **Advisory Gate — Never a Hard Lock:** Highlighted top-bar button displays **Coral-Red (`PRE-FLIGHT WARNING`)** when checks are incomplete/failing and **Emerald-Green (`PRE-FLIGHT VALIDATED`)** when `FLIGHT_READY`. Clicking **`ARM SWARM`** or **`Takeoff`** under any warning opens a **Blurred-Red Advisory Override Modal** with a mandatory risk acknowledgment checkbox and logs `PREFLIGHT_OVERRIDE` to the Event Console and CSV flight log.
- **4-Layer ROS 2 Pipeline Health Strip (`2 Hz`):** Native `rclpy` graph introspection auditing `[Vision -> Traj]`, `[Traj -> Ctrl]`, `[Ctrl -> FC/Sim]`, and `[GCS & E-Stop]` across Graph Topology, Single-Owner Lock (`pub_count <= 1`), DDS QoS Compatibility, and Continuous Data-Plane Hz/Age (while exempting dormant command edges from false `0 Hz` alarms).
- **IMU-Primary Surface & Sensor Checks:** `UnitNormalizationAdapter` (`512 LSB = 1g` MagisV2 vs SI Gazebo), `2.0 s` rolling stats, `2.5 s` `INITIALIZING` warmup, arm/takeoff ground latch (`latched: true`), IMU tilt (`<= 3° / 7°`), frozen-bus (`std == 0`) & `NaN` guards, advisory camera-vs-IMU skew, wrapped `yaw_offset_deg`, 1S LiPo hysteresis (`>= 3.90 V / 3.75 V`), and pairwise takeoff floor spacing (`>= 0.50 m / 0.40 m`).
- **ArUco Tag Verification Card:** Non-hardcoded `marker_size_m` (live-editable in mm, synced against `/aruco/diagnostics`) + top-down checkerboard nose-orientation SVG + 4 physical operator sign-offs.
- **Primus V5 `M5–M8` Motor Test Workbench:** Interactive top-down quadcopter SVG (`M5` FL CW, `M6` RL CCW, `M7` RR CW, `M8` FR CCW), single-pod / selected-drone / sequential-or-simultaneous swarm spin, instant **`STOP ALL MOTORS`**, per-drone `PASS/FAIL/PENDING` clearance, and auto-invalidation on `> 25°` tilt or comms loss.
- **Upgraded 2D Rectangular Frustum Dry-Run:** Validates Line + Circular Wave (`N -> N-1 -> 2`), vertical bounds, arena geofence, centripetal bank angle $\arctan(\omega_{\text{rot}}^2 R / g)$, and **2D `HFOV + VFOV` crest frustum** (catching `16:9` vertical clipping missed by 1D `HFOV`).

---

## 5. Two-Lane Localhost GCS Backend & 100% Offline 3D/2D Web Portal

- **Lane 1 — `websocket_server` (`ws://127.0.0.1:8765`):** `512`-callback/tick ROS drain, drop-oldest `Queue(2048)`, raw image exclusion, `ping/pong` RTT, and allowlisted `publish` / `call_service` dispatch (including automatic `hardware_pluto` `/d1_arm .. /dN_arm` `SetBool` fan-out).
- **Lane 2 — `video_server` (`http://127.0.0.1:8080`):** Lazy-subscribed (`0%` idle CPU) multi-threaded `5..30 FPS` MJPEG server with zero-reencode `CompressedImage` passthrough.
- **100% Offline Web Portal (`web_portal/`):** Vite + React 18 + TypeScript + Three.js + Zustand in a Crisp White & Soft Sky-Blue light palette (`0` external CDN requests), featuring `Arena3D`, `Circle2DView`, `Line2DView`, `ArmedDroneGuardModal`, `TransitionOverlay`, 22-column `10 Hz` CSV Flight Recorder, and Pre-Flight JSON Certificate export.

---

## 6. Repository Structure & Preserved Baselines

```text
.
├── requirements.txt                          # Python deps (NumPy, OpenCV-ArUco, WebSockets, Matplotlib, PyYAML, Pytest)
├── README.md                                 # Project Manual (Foundational + Self-Healing + Pre-Flight + GCS)
├── docs/
│   ├── TECHNICAL_DOCUMENTATION.md            # Publication-grade end-to-end mathematical & systems reference
│   ├── swarm_gcs_documentation.md            # GCS wire protocols, PCA mode gate & UI state machines
│   ├── system_architecture.md                # MagisV2 MSP <-> ROS 2 hardware data flow
│   ├── drone_communication_and_control.md    # RC PWM scaling & MSP v1 packet specification
│   └── four_drone_configuration.md           # Multi-drone Wi-Fi STA IP & /d1..d4 hardware setup
└── src/
    ├── circular_wave_sim/                    # Unified Self-Healing Planner, Gazebo Sim, ArUco/Mock Bridge & CLI Validator
    ├── ground_control/                       # Two-Lane GCS (:8765 WS, :8080 MJPEG), Pre-Flight Validator & Web Portal
    │   ├── config/preflight_config.yaml      # SSOT profiles, Primus V5 M5-M8 map, MagisV2 scaling & thresholds
    │   ├── ground_control/
    │   │   ├── preflight_validator_core.py   # Pure-Python/NumPy validator engine (zero rclpy imports)
    │   │   ├── preflight_validator_node.py   # ROS 2 graph/QoS auditor, motor orchestrator & --mock runner
    │   │   ├── websocket_server.py           # Lane 1 JSON telemetry & allowlisted command/service bridge
    │   │   └── video_server.py               # Lane 2 lazy-subscribed MJPEG video streamer
    │   ├── test/test_preflight_validator.py  # Comprehensive unit suite for core, algo, motor & pipeline checks
    │   └── web_portal/                       # 100% offline React 18 + Three.js + TypeScript GCS UI
    ├── pluto_localization/                   # Physical USB Overhead Camera ArUco Localizer & SVD Calibrator
    ├── pluto_trajectory_controller/          # Per-drone 50 Hz Cascaded Offboard MagisV2 Trajectory Controller
    └── pluto_ros2_package/                   # custom_msgs, hardened plutodrone MSP driver & plutoserver
```

---

## 7. Prerequisites & Environment Setup

Compatible with **Ubuntu 22.04 + ROS 2 Humble (Python 3.10 Airlink)** and **Ubuntu 24.04 + ROS 2 Jazzy**, plus **Node.js `>= 18.19`**:

```bash
# 1. System & ROS 2 packages
sudo apt update
sudo apt install -y \
  build-essential cmake git curl \
  python3-pip python3-venv python3-yaml python3-pytest python3-colcon-common-extensions \
  ros-${ROS_DISTRO:-jazzy}-ros-gz \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge \
  ros-${ROS_DISTRO:-jazzy}-cv-bridge

# 2. Python dependencies
pip install -r requirements.txt

# 3. Offline Web Portal dependencies
cd src/ground_control/web_portal && npm install && cd ../../..
```

---

## 8. Verified Build & Automated Test Suite

Run from workspace root (`DronaAv/`):

```bash
# 1. Build all ROS 2 packages (use /opt/ros/humble/setup.bash on Airlink Humble)
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install
source install/setup.bash

# 2. Run Pre-Flight Validator unit test suite (normalization, IMU, 16:9 FOV, motor guards, pipeline audit)
PYTHONNOUSERSITE=1 python3 -m pytest src/ground_control/test/test_preflight_validator.py -v

# 3. Run Self-Healing Line & Circular Wave unit test suite (11 invariants)
PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v

# 4. Run CLI analytical trajectory & 2D rectangular frustum validator (Line + Circular N=4, 3, 2)
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim preflight_validator --task both

# 5. Type-check & build 100% offline Web Portal bundle into dist/
cd src/ground_control/web_portal && npx tsc --noEmit && npm run build && cd ../../..
```

---

## 9. Verified Execution Guide (Sim, Headless Mock, Pre-Flight Scenarios & Hardware)

### Mode 1 — Full Gazebo Simulation + Self-Healing Swarm + Pre-Flight Validator + Web Portal
```bash
# Terminal 1 — Launch Gazebo + Unified Swarm + WebSocket (:8765) + MJPEG (:8080) + Pre-Flight Validator
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
# For Task 2 Circular Wave:
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false
# Or for Task 1 Line Wave:
# PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim line_wave_live.launch.py headless:=false

# Terminal 2 — Launch Offline Web Portal (http://127.0.0.1:5173/)
cd src/ground_control/web_portal && npm run dev
```

### Mode 2 — Standalone Pre-Flight Validator `--mock` Scenarios (Zero Hardware / Gazebo Needed)
```bash
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash

# Run standalone Pre-Flight Validator with any built-in scenario:
# Choices: all_pass | imu_tilt | low_battery | too_close | algo_fov_breach | pipeline_broken | warmup
PYTHONNOUSERSITE=1 ros2 run ground_control preflight_validator --mock --scenario imu_tilt

# Or launch full GCS bridges + Pre-Flight Validator in mock mode:
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py \
  mock_preflight:=true mock_scenario:=all_pass
```

### Mode 3 — Headless ROS 2 Closed-Loop Pipeline + Fault Injection Smoke Test
```bash
# Terminal 1 — 50 Hz Mock Odometry & ArUco Diagnostics Bridge
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim aruco_odometry_bridge \
  --ros-args -p use_mock:=true -p simulate_motion:=true

# Terminal 2 — Unified Self-Healing Swarm Planner
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim unified_healing_swarm \
  --ros-args -p task:=circular_wave

# Terminal 3 — Two-Lane GCS + Live ROS Graph Pre-Flight Validator
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py profile:=sim_circular_x3
```

### Mode 4 — Physical Pluto 1.2 (Primus V5 / MagisV2) Hardware Stack
```bash
# Step 0 (One-time per drone): Configure Pluto Wi-Fi from AP (192.168.4.1) to Router Station Mode
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
ros2 run plutodrone pluto_config_wifi

# Terminal 1 — Overhead USB Camera ArUco Localization (calibrate first via `ros2 run pluto_localization calibrate_camera`)
PYTHONNOUSERSITE=1 ros2 launch pluto_localization aruco_localization.launch.py

# Terminal 2 — Per-Drone Pluto MSP Drivers (/d1..d4_fc_status + /d1..d4_motor_test) & Telemetry Servers
ros2 launch plutodrone plutodrone.launch.py \
  drone1_ip_address:=192.168.1.101 drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 drone4_ip_address:=192.168.1.104
ros2 launch plutoserver plutoserver.launch.py

# Terminal 3 — 50 Hz Offboard Cascaded Controller + Unified Self-Healing Planner
PYTHONNOUSERSITE=1 ros2 launch pluto_trajectory_controller controller.launch.py
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim unified_healing_swarm \
  --ros-args -p task:=circular_wave -p localization_source:=pluto -p radius:=0.55

# Terminal 4 — GCS Backend & Hardware Pre-Flight Validator (16:9 FOV + 512 LSB IMU + M5-M8 Bench Spin)
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py \
  profile:=hardware_pluto num_drones:=4
```

### Mode 5 — 100% Offline Static Web Portal (`MOCK` Simulator Mode)
```bash
cd src/ground_control/web_portal
python3 -m http.server 4173 --bind 127.0.0.1 --directory dist
```

---

## 10. Documentation Index & Troubleshooting

- **[Master Technical Documentation (`docs/TECHNICAL_DOCUMENTATION.md`)](docs/TECHNICAL_DOCUMENTATION.md)** — Complete 9-chapter engineering reference (architecture, MagisV2 MSP & `MSP_SET_MOTOR=214`, 16:9 optical frustum math, spline & self-healing derivations, 4-layer ROS graph audit, full topic/JSON SSOT, and Phase 5 verification matrix).
- **[Swarm GCS Wire & UI Specification (`docs/swarm_gcs_documentation.md`)](docs/swarm_gcs_documentation.md)**
- **[Ground Control Package Guide (`src/ground_control/README.md`)](src/ground_control/README.md)**
- **[Simulation & Unified Swarm Guide (`src/circular_wave_sim/README.md`)](src/circular_wave_sim/README.md)**
- **[Foundational MagisV2 Architecture (`docs/system_architecture.md`)](docs/system_architecture.md)**, **[MSP Control (`docs/drone_communication_and_control.md`)](docs/drone_communication_and_control.md)**, & **[Four-Drone Wi-Fi Setup (`docs/four_drone_configuration.md`)](docs/four_drone_configuration.md)**
