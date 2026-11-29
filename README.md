# Autonomous Multi-UAV Swarm Platform — Localization, Control, Self-Healing Trajectories & Offline GCS

An end-to-end **ROS 2 Jazzy / Humble** (Python `3.10`-compatible) autonomous multi-quadrotor platform integrating **Overhead ArUco Vision Localization**, **Unified Fault-Tolerant Self-Healing Trajectory Planning** across **Task 1 (Collinear Line Wave)** and **Task 2 (Circular Rotating Wave)**, **Simulation & Physical MagisV2 Cascaded Flight Control**, and a **100% Offline Two-Lane Ground Control Station (GCS) Web Portal**.

---

## Table of Contents

1. [Platform Architecture & Five Core Subsystems](#1-platform-architecture--five-core-subsystems)
2. [Overhead ArUco Vision Localization & Sensor Fusion](#2-overhead-aruco-vision-localization--sensor-fusion)
3. [Unified Self-Healing Trajectory Engine (Line Wave & Circular Wave)](#3-unified-self-healing-trajectory-engine-line-wave--circular-wave)
4. [Downstream Flight Controllers & Hardware Safety Split](#4-downstream-flight-controllers--hardware-safety-split)
5. [Two-Lane Localhost GCS Backend & Offline 3D/2D Web Portal](#5-two-lane-localhost-gcs-backend--offline-3d2d-web-portal)
6. [Repository Layout & Preserved Baselines](#6-repository-layout--preserved-baselines)
7. [Prerequisites & Environment Setup (`apt` + `requirements.txt` + `npm`)](#7-prerequisites--environment-setup-apt--requirementstxt--npm)
8. [Verified Build & Automated Verification Suite](#8-verified-build--automated-verification-suite)
9. [Verified Execution Guide (Gazebo, Standalone Mock, Hardware & Web Portal)](#9-verified-execution-guide-gazebo-standalone-mock-hardware--web-portal)
10. [Documentation Index & Field Troubleshooting](#10-documentation-index--field-troubleshooting)

---

## 1. Platform Architecture & Five Core Subsystems

The workspace is organized around five equally critical engineering subsystems sharing a single right-handed **ENU (`world`)** coordinate frame anchored to floor fiducial **ArUco Tag `ID 100` (`(0, 0, 0)`)**:

```text
  +-----------------------------------------------------------------------------------+
  | 1. PERCEPTION & LOCALIZATION (pluto_localization / aruco_odometry_bridge)         |
  |    - 10 ft (3.05 m, 80 deg HFOV) single/dual nadir camera PnP + LM refinement     |
  |    - Upright-normal anti-flip gating, calibrated intrinsics, 50 Hz mock responder |
  +-----------------------------------------+-----------------------------------------+
                                            |  /<ns>/odometry, /<ns>/vision/odom, /d<k>_odom
                                            v
  +-----------------------------------------------------------------------------------+
  | 2. UNIFIED SELF-HEALING PLANNER (circular_wave_sim: unified_healing_swarm @ 50Hz) |
  |    - Task 1 Line Wave: L(N) = (N-1)d contraction (3d -> 2d -> 1d -> 0)            |
  |    - Task 2 Circular Wave: R(N) polar contraction (0.80 -> 0.65 -> 0.50 -> 0.0m)  |
  |    - 3.0s Fly-Grace (+ <0.45m proximity hold) + 3.0s Hover-Wait -> Evict & Resync |
  |    - Instant Latched Remote E-Stop (/swarm/emergency_stop) & Zero-Bounce Land     |
  +--------------------+-----------------------------------------+--------------------+
                       | /<ns>/target_pose & /<ns>/cmd_vel       | /swarm/state & /swarm/command
                       v                                         v
  +-----------------------------------------+   +-------------------------------------+
  | 3. FLIGHT CONTROL & HARDWARE DRIVERS    |   | 4. TWO-LANE ROS 2 GCS BACKEND       |
  | - Sim: x3_swarm_gazebo_controller (PID  |   | - Lane 1 (:8765): websocket_server  |
  |   + FF + APF + /enable cut + LAND latch)|   |   (512-cb drain, allowlist ACKs)    |
  | - HW: pluto_cascaded_rc_controller &    |   | - Lane 2 (:8080): video_server      |
  |   pluto_trajectory_controller -> MSP    |   |   (single-slot lazy MJPEG, 0% idle) |
  |   plutodrone / plutoserver (1000 disarm)|   +------------------+------------------+
  +-----------------------------------------+                      |
                                                                   v
                                                +-------------------------------------+
                                                | 5. OFFLINE 3D/2D GCS WEB PORTAL     |
                                                | - React 18 + Three.js + Zustand     |
                                                | - Crisp White & Soft Sky-Blue UI    |
                                                | - Live/Mock parity, Pre-Flight, CSV |
                                                +-------------------------------------+
```

---

## 2. Overhead ArUco Vision Localization & Sensor Fusion

- **Hardware & Gazebo Overhead Vision (`pluto_localization` & `aruco_odometry_bridge`):**
  - Supports **Single-Camera 4-Drone Mode** (`3.05 m / 10 ft` ceiling mount, `80°` HFOV, `1280×720` or `960×540`) and **Scalable Dual-Camera Overlapping Mode** (`x = ±0.30 m`) for larger spans.
  - Solves 6-DoF marker poses using `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` followed by Levenberg-Marquardt (`solvePnPRefineLM`) iterative refinement and upright Z-normal anti-flip gating to reject monocular planar pose ambiguity.
  - Includes interactive intrinsic/extrinsic calibration (`ros2 run pluto_localization calibrate_camera`), world-frame lock on origin marker `ID 100`, IIR velocity estimation, and EKF-ready diagonal pose/twist covariance matrices.
  - Lazily publishes annotated `/overhead_camera/aruco_debug` frames only when downstream viewers subscribe.
- **Closed-Loop Standalone Mock Responder (`use_mock:=true`):**
  - Publishes 50 Hz synthetic odometry (`/<ns>/odometry`, `/<ns>/vision/odom`, `/d<k>_odom`, `/<ns>/pose`) tracking `/<ns>/target_pose` (`τ = 0.06 s`) and honors live fault injection on `/swarm/mock_fault` (`freeze_pose`, `drop_odom`, `recover`), per-drone eviction drops, and fleet-wide Remote E-Stop drops.

---

## 3. Unified Self-Healing Trajectory Engine (Line Wave & Circular Wave)

Implemented in `unified_healing_swarm.py` backed by pure-Python `ring_geometry.py` and `fault_monitor.py` (`0` `rclpy` imports in geometry/fault math):

| Capability | Task 1: Collinear Line Wave (`task:=line_wave`) | Task 2: Circular Rotating Wave (`task:=circular_wave`) |
|---|---|---|
| **Nominal Formation ($N=4$)** | Centered slots `[-1.5d, -0.5d, +0.5d, +1.5d]`, `d = 0.70 m`, span `L = 2.10 m`, `Δφ = 90°` | Equispaced ring `R = 0.80 m`, chord `1.131 m`, `T_rot = 12.0 s`, `Δθ = Δφ = 90°` |
| **Self-Healing Contraction ($4 \to 3 \to 2 \to 1$)** | **Total length reduces** $L(N) = (N - 1)d$: `2.10 m → 1.40 m → 0.70 m → 0.00 m` (`≤ 0.5d` shift/drone, spacing `≥ d` at all times) | **Orbit radius reduces** $R(N)$: `0.80 m → 0.65 m → 0.50 m → 0.00 m` (CCW circular-mean minimum-displacement polar splines) |
| **Initial Slot Assignment** | Exact 2D minimum-squared-distance non-crossing assignment (`2×2` square, circle, or arbitrary floor spawns) | Branch-cut-safe `wrap_angle_pi` cyclic CCW order preservation (`r_start < 0.05 m` radial guard) |
| **Vertical Wave Kinematics** | Exact product-rule $(z, v_z)$ with decoupled $(\alpha, \beta=0, \gamma)$ quintic ramp/brake envelopes (`z_base = 1.30 m`, `A = 0.25 m`, `T_wave = 6.0 s`) | Simultaneous orbital $(\beta)$ + vertical $(\alpha, \gamma)$ traveling wave with analytical polar $(v_x, v_y, v_z)$ feedforward |
| **3s + 3s Fault & Collision Guards** | `0.25 s` odom watchdog, `0.40 m` tracking trigger, `0.30 s` ArUco Z-spike filter, `0.50 s` recovery hysteresis, `< 0.45 m` lateral/rear-end early hold, `1.50 s` correlated 2-drone drop `GLOBAL_FAILSAFE` | Identical 50 Hz `SwarmFaultMonitor` state machine + mid-`LEVEL_Z` / mid-`RECONFIG_XY` $C^1$ Hermite velocity-continuous re-seeding |
| **Safe Land & Remote E-Stop** | First-class `/swarm/land` (`≤ 0.32 m/s` monotonic zero-bounce descent, upward $v_{z0}$ clamped to `0`) & latched `/swarm/emergency_stop` (`GLOBAL_FAILSAFE`, halts all `target_pose` setpoints) | Identical first-class `/swarm/land` & latched `/swarm/emergency_stop` across all states |

Backward-compatible entry points (`circular_wave_generator`, `line_wave_generator`, `x3_unified_swarm_controller`) all delegate to `UnifiedHealingSwarmNode`, automatically providing self-healing, Safe Land, and Remote E-Stop.

---

## 4. Downstream Flight Controllers & Hardware Safety Split

Simulation and physical nano-quadrotor controllers enforce a strict actuator safety boundary:

1. **Gazebo Multi-Rotor Velocity Controller (`scripts/x3_swarm_gazebo_controller.py`):**
   - Runs a 50 Hz 3D PID + analytical velocity feedforward + active-only Artificial Potential Field (APF) repulsion loop publishing body-FLU `geometry_msgs/msg/Twist` to Gazebo `MulticopterVelocityControl`.
   - Subscribes directly to `/swarm/emergency_stop`, `/swarm/command`, and `/swarm/state`: on fleet E-Stop or single-drone eviction, immediately latches motor disable (`/<ns>/enable = False`, with `-1.5 m/s` rapid drop fallback until `z < 0.15 m` if enable topics are unbridged) and rejects further setpoints.
   - Implements a **Zero-Bounce `LANDED` Touchdown Latch** (`z <= 0.12 m` and `|vz| < 0.08 m/s` for `0.25 s` while `target_z <= 0.12 m` $\to$ zero vertical APF repulsion, reset integrators, clamp `vz in [-0.45, 0.0] m/s`, publish zero twist & disarm).
2. **Physical Pluto 1.2 (MagisV2) Cascaded Controllers (`pluto_cascaded_rc_controller.py` & `pluto_trajectory_controller`):**
   - 50 Hz two-stage Position PI $\to$ Velocity PID $\to$ nonlinear 3D thrust-vectoring inversion $\to$ MagisV2 ANGLE-mode RC PWM (`1500 ± 100 µs` roll/pitch, `1000..2000 µs` throttle, `AUX4` arm/disarm) driving `plutodrone` MSP sockets (`custom_msgs/msg/PlutoMsg`).
   - **Strict Hardware Safety Rule:** Never applies negative dive velocities on E-Stop or eviction—instead immediately outputs neutral sticks + minimum throttle (`1500 / 1500 / 1000 / 1500`) and `AUX4 = disarm`, latched until explicit reset/re-arm.
   - Companion `px4_rpyt_bridge.py` provides ENU/FLU $\to$ NED/FRD quaternion & thrust bridging for PX4 SITL/offboard stacks.

---

## 5. Two-Lane Localhost GCS Backend & Offline 3D/2D Web Portal

- **Two-Lane ROS 2 Bridge (`src/ground_control`):**
  - **Lane 1 — `websocket_server` (`ws://127.0.0.1:8765`):** Drains up to `512` ROS callbacks/tick, applies drop-oldest `Queue(2048)` backpressure, strips raw `Image`/`CompressedImage` pixel arrays from JSON (tagging `"is_image": true`), validates localhost `Origin`, and executes allowlisted `publish` and `call_service` commands with request-ID ACKs.
  - **Lane 2 — `video_server` (`http://127.0.0.1:8080`):** Multi-threaded HTTP `multipart/x-mixed-replace` MJPEG streamer (`5..30 FPS`), single-slot $O(1)$ frame overwrite (zero queue lag), shared JPEG cache across browser tabs, **lazy ROS subscription** (`0%` CPU when `0` viewers connected), and zero-reencode `CompressedImage` passthrough.
- **100% Offline Daylight-Studio Web Portal (`src/ground_control/web_portal`):**
  - **Crisp White & Soft Sky-Blue Light Theme** (`#F0F7FF` wash, `#FFFFFF` cards, `#F6FBFF` canvases) with **zero external CDN links** in `dist/`.
  - **Single Active Swarm Mode Architecture** (`Task 1: Line Wave` vs `Task 2: Circular Wave`) guarded by rotation-invariant 2D PCA + `/swarm/state` `formation_type` verification; unreceived live fields strictly display **`N/A`**.
  - **3-Tier Real-Time Pipeline:** `30–50 Hz` `Float32Array` ring ingestion (`telemetryBuffer.ts`) $\to$ `60 FPS` direct WebGL (`Arena3D.tsx`) & HTML5 2D canvas (`Line2DView.tsx` side-elevation + contracted `3d -> 2d -> 1d` span + `Z(t)` strip chart, `Circle2DView.tsx` top-down radar + contracted `0.80 -> 0.65 -> 0.50 m` rings + `Z(t)` strip chart) $\to$ `10 Hz` Zustand telemetry/KPI store (`swarmStore.ts`).
  - **Multi-Tier Operator Safety:** Instant 1-click **`REMOTE E-STOP`** (`Alt+Shift+X`), 2-step confirmed Arm/Disarm & per-drone Kill/Disarm, `ArmedDroneGuardModal` before live mode/source switches, blurred `TransitionOverlay` (`Stop → Flush → Restart` with `3.9 s / 4.2 s` anti-deadlock watchdogs), Interactive **Pre-Flight Validator**, runtime **Topic Mapper** (`sim_circular_x3`, `sim_aruco_line`, `hardware_pluto`, `custom`), `10 Hz` **CSV / JSON Flight Recorder**, and full-parity browser **`MOCK`** simulator.

---

## 6. Repository Layout & Preserved Baselines

```text
.
├── requirements.txt                          # Python deps (NumPy <2.0, OpenCV-ArUco, WebSockets, Matplotlib, PyYAML, Pytest)
├── README.md                                 # Unified Platform Architecture, Verification & Execution Guide
├── docs/
│   ├── swarm_gcs_documentation.md            # Deep-dive GCS wire protocols, math, PCA gate & safety interlocks
│   ├── system_architecture.md                # MagisV2 MSP <-> ROS 2 hardware data flow
│   ├── drone_communication_and_control.md    # RC PWM scaling & MSP packet specification
│   └── four_drone_configuration.md           # Multi-drone Wi-Fi STA IP & /d1..d4 hardware mapping
└── src/
    ├── circular_wave_sim/                    # Unified Self-Healing Planner, Gazebo Sim, Vision/Mock Bridge & Validators
    │   ├── circular_motion/
    │   │   ├── ring_geometry.py              # Pure-Python Line & Circle contraction, slot solvers, Hermite & Safe Land math
    │   │   ├── fault_monitor.py              # Pure-Python 50 Hz SwarmFaultMonitor (3s+3s, hysteresis, proximity & infra guards)
    │   │   ├── unified_healing_swarm.py      # Canonical 50 Hz ROS 2 node (task:=line_wave | circular_wave, Land, E-Stop)
    │   │   ├── circular_structure_generator.py          # Thin wrapper (default task:=circular_wave)
    │   │   ├── line_wave_generator.py                   # Thin wrapper (default task:=line_wave)
    │   │   ├── aruco_odometry_bridge.py                 # 10 ft ArUco PnP localizer + 50 Hz closed-loop mock responder
    │   │   ├── pluto_cascaded_rc_controller.py          # Multi-drone 50 Hz cascaded thrust-vectoring MagisV2 RC controller
    │   │   ├── px4_rpyt_bridge.py                       # ENU/FLU -> PX4 NED/FRD attitude-thrust bridge
    │   │   ├── preflight_circular_wave_validator.py     # Offline validator for Line & Circular waves (N=4,3,2) + Safe Land
    │   │   ├── test_self_healing_circular_swarm.py      # 11-test pure-Python unit suite covering all invariants
    │   │   ├── circular_structure_generator_baseline.py # Preserved pre-self-healing circular baseline
    │   │   ├── circular_self_healing_baseline.py        # Preserved pre-unification circular self-healing baseline
    │   │   ├── line_wave_generator_baseline.py          # Preserved original X3 line-wave baseline
    │   │   └── virtual_structure_generator_baseline.py  # Preserved original ArUco virtual-structure line-wave baseline
    │   ├── scripts/
    │   │   ├── x3_swarm_gazebo_controller.py # Canonical 50 Hz Gazebo multi-drone PID + FF + APF + E-Stop/LAND controller
    │   │   └── x3_unified_swarm_controller.py# CLI-compatible wrapper delegating to UnifiedHealingSwarmNode
    │   ├── launch/
    │   │   ├── unified_swarm_live.launch.py  # Full Gazebo + Unified Swarm (task:=line_wave|circular_wave) + GCS launcher
    │   │   ├── line_wave_live.launch.py      # Convenience launcher defaulting to Task 1 (Line Wave)
    │   │   ├── circular_wave_live.launch.py  # Convenience launcher defaulting to Task 2 (Circular Wave)
    │   │   └── x3_sim.launch.py              # Standalone Gazebo Harmonic multi-drone world + ROS-GZ bridges
    │   └── worlds/                           # swarm_four.sdf (10 ft 80 deg camera) & multicopter_4drones.sdf
    ├── ground_control/                       # Two-Lane ROS 2 GCS Backend (:8765 WS + :8080 MJPEG) & Offline Web Portal
    ├── pluto_localization/                   # Physical USB Overhead Camera ArUco Localization & Camera Calibration
    ├── pluto_trajectory_controller/          # Single/Multi-Drone Hardware Cascaded Trajectory Controller & Planners
    └── pluto_ros2_package/                   # custom_msgs, plutodrone MSP driver, and plutoserver telemetry nodes
```

---

## 7. Prerequisites & Environment Setup (`apt` + `requirements.txt` + `npm`)

### 1. System, ROS 2 & Node.js Packages (`apt`)
Supports **Ubuntu 24.04 LTS + ROS 2 Jazzy** and **Ubuntu 22.04 LTS + ROS 2 Humble**, plus **Node.js `>= 18.19`**:

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git curl \
  python3-pip python3-venv python3-colcon-common-extensions python3-rosdep \
  ros-${ROS_DISTRO:-jazzy}-ros-gz \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge \
  ros-${ROS_DISTRO:-jazzy}-cv-bridge \
  nodejs npm
```

### 2. Python Dependencies (`requirements.txt`)
```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```
*(Tip: If global `~/.local` site-packages on a shared machine contain a conflicting `numpy>=2.0` build, prefix Python/ROS commands with `PYTHONNOUSERSITE=1` or activate `.venv`.)*

### 3. Web Portal Frontend Dependencies (`npm`)
```bash
cd src/ground_control/web_portal
npm install
cd ../../..
```

---

## 8. Verified Build & Automated Verification Suite

Run from the workspace root (`DronaAv/`):

```bash
# 1. Source ROS 2 and build all 7 workspace packages
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
PYTHONNOUSERSITE=1 colcon build --symlink-install
source install/setup.bash

# 2. Run pure-Python unit tests (Line & Circle 4->3->2->1, 2x2 square align, 3s+3s, Hermite, Safe Land)
python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v

# 3. Run offline mathematical pre-flight validator for BOTH Line Wave and Circular Wave (N=4, 3, 2)
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim preflight_validator --task both

# 4. Type-check & build the 100% offline Web Portal production bundle
cd src/ground_control/web_portal
npx tsc --noEmit && npm run build
cd ../../..
```

---

## 9. Verified Execution Guide (Gazebo, Standalone Mock, Hardware & Web Portal)

### Mode 1 — Full Gazebo Harmonic Simulation + Self-Healing Swarm + GCS Web Portal

#### A. Run Task 1 — Collinear Line Wave (`3d -> 2d -> 1d` Self-Healing + Safe Land + Remote E-Stop)
```bash
# Terminal 1 — Launch Gazebo + Unified Swarm (task:=line_wave) + WebSocket (:8765) + MJPEG (:8080)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim line_wave_live.launch.py \
  headless:=false \
  line_spacing:=0.70 \
  z_base:=1.30 \
  amplitude:=0.25

# Terminal 2 — Launch Offline GCS Web Portal (http://127.0.0.1:5173/) and select "Task 1: Line Wave"
cd src/ground_control/web_portal && npm run dev
```

#### B. Run Task 2 — Circular Rotating Wave (`0.80 -> 0.65 -> 0.50 m` Self-Healing + Safe Land + Remote E-Stop)
```bash
# Terminal 1 — Launch Gazebo + Unified Swarm (task:=circular_wave) + WebSocket (:8765) + MJPEG (:8080)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim circular_wave_live.launch.py \
  headless:=false \
  z_base:=1.30 \
  amplitude:=0.25

# Terminal 2 — Launch Offline GCS Web Portal (http://127.0.0.1:5173/) and select "Task 2: Circular Wave"
cd src/ground_control/web_portal && npm run dev
```
*(You can also pass `task:=line_wave` or `task:=circular_wave` directly to `unified_swarm_live.launch.py`, or switch live between tasks inside the Web Portal.)*

---

### Mode 2 — Standalone Headless ROS 2 Mock Mode (Zero Gazebo GPU Required)

Ideal for fast deterministic testing of `3s + 3s` fault eviction, contraction, `/swarm/land`, and `/swarm/emergency_stop`:

```bash
# Terminal 1 — 50 Hz Closed-Loop Mock Odometry Responder
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim aruco_odometry_bridge \
  --ros-args -p use_mock:=true -p simulate_motion:=true -p publish_rate_hz:=50.0

# Terminal 2 — Unified Self-Healing Node (choose task:=line_wave OR task:=circular_wave)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim unified_healing_swarm \
  --ros-args -p task:=line_wave -p line_spacing:=0.70

# Terminal 3 — Live Fault Injection, Manual Kill, Zero-Bounce Safe Land, or Latched Remote E-Stop:
# (a) Freeze X3_2 in-place -> 3s Fly-Grace + 3s Hover-Wait -> Auto-Evict & Contract:
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"freeze_pose\"}"}'

# (b) Immediate Manual Kill / Evict X3_3 -> Contract to 2 drones:
ros2 topic pub --once /swarm/command std_msgs/msg/String '{data: "{\"cmd_id\":\"cli_1\",\"action\":\"KILL_DRONE\",\"drone_id\":\"X3_3\",\"reason\":\"manual_test\"}"}'

# (c) Zero-Bounce Monotonic Safe Land across all surviving drones:
ros2 topic pub --once /swarm/land std_msgs/msg/Empty '{}'

# (d) Immediate Latched Remote E-Stop across all drones:
ros2 topic pub --once /swarm/emergency_stop std_msgs/msg/Empty '{}'
```

---

### Mode 3 — Standalone GCS Bridges & Explicit `publish_allowlist` Command

`ros2 launch ground_control ground_control.launch.py` pre-populates `publish_allowlist` automatically. If launching `websocket_server` directly via `ros2 run`, pass the explicit allowlist so `/swarm/emergency_stop`, `/swarm/land`, and `/swarm/command` are unlocked for live operator control:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# Option A (Recommended): Launch both WebSocket (:8765) and MJPEG Video (:8080) with full allowlist
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py port:=8765 video_port:=8080 default_fps:=24

# Option B: Direct CLI node invocation with explicit publish_allowlist
PYTHONNOUSERSITE=1 ros2 run ground_control websocket_server --ros-args \
  -p port:=8765 \
  -p publish_allowlist:="/swarm/emergency_stop:std_msgs/msg/Empty,/swarm/land:std_msgs/msg/Empty,/swarm/command:std_msgs/msg/String,/swarm/mock_fault:std_msgs/msg/String,/swarm/arm:std_msgs/msg/Bool,/swarm/takeoff:std_msgs/msg/Empty,/swarm/align:std_msgs/msg/Empty,/swarm/start_wave:std_msgs/msg/Empty,/swarm/hover_freeze:std_msgs/msg/Bool,/swarm/reset:std_msgs/msg/Empty,/swarm/set_task:std_msgs/msg/String"

PYTHONNOUSERSITE=1 ros2 run ground_control video_server --ros-args -p port:=8080 -p default_fps:=24
```

---

### Mode 4 — Physical Pluto 1.2 (MagisV2) Hardware + Overhead USB ArUco Camera

```bash
# Terminal 1 — Calibrate / Run Overhead USB ArUco Localization
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch pluto_localization aruco_localization.launch.py

# Terminal 2 — Pluto 1.2 Multi-Drone MSP Drivers & Telemetry Servers
ros2 launch plutodrone plutodrone.launch.py \
  drone1_ip_address:=192.168.1.101 drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 drone4_ip_address:=192.168.1.104
ros2 launch plutoserver plutoserver.launch.py

# Terminal 3 — 50 Hz Cascaded Hardware RC Controller (Immediate 1000-us Disarm on E-Stop/Eviction)
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim pluto_cascaded_rc_controller \
  --ros-args -p num_drones:=4 -p localization_source:=pluto

# Terminal 4 — Unified Self-Healing Planner + Two-Lane GCS Bridges
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim unified_healing_swarm \
  --ros-args -p task:=line_wave -p localization_source:=pluto
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py
```

---

### Mode 5 — Pure Browser Offline `MOCK` Simulator (Zero ROS Required)

```bash
cd src/ground_control/web_portal
npm run dev
# Or serve the built static dist/ bundle completely offline without Vite:
python3 -m http.server 4173 --bind 127.0.0.1 --directory dist
```
Open **`http://127.0.0.1:5173/`** (or `:4173`), click **`MOCK`** in the top-left bar, switch between **`Task 1: Line Wave`** and **`Task 2: Circular Wave`**, and test **`Freeze Drone (3s+3s Auto-Kill)`**, **`Drop Odom`**, **`Instant Kill Drone`**, **`Land`**, and **`REMOTE E-STOP`**.

---

## 10. Documentation Index & Field Troubleshooting

- **[Swarm GCS Technical Specification](docs/swarm_gcs_documentation.md)** — Wire schemas, coordinate transforms, PCA mode gate, safety state machines, and CSV export format.
- **[Ground Control Package Guide](src/ground_control/README.md)** — WebSocket & MJPEG server parameters, endpoints, and `web_portal` build commands.
- **[Simulation & Unified Swarm Guide](src/circular_wave_sim/README.md)** & **[Mathematical Derivations](src/circular_wave_sim/circular_motion/OVERVIEW_FOR_REVIEW.md)**
- **[MagisV2 MSP Hardware Architecture](docs/system_architecture.md)**, **[RC & MSP Protocol](docs/drone_communication_and_control.md)**, & **[Four-Drone Wi-Fi STA Setup](docs/four_drone_configuration.md)**

### Quick Troubleshooting
- **`E-Stop endpoint is not yet marked publishable` warning:** Start the WebSocket bridge via `ground_control.launch.py` or pass `-p publish_allowlist:=...` as shown in Mode 3 above.
- **NumPy `2.x` vs system `cv_bridge`/`matplotlib` warning:** Prefix ROS/Python commands with `PYTHONNOUSERSITE=1` or activate `.venv` (`numpy<2.0`).
- **Drones display `LOC LOST` in `LIVE WS` mode:** Open the **`Topics`** drawer to inspect live odometry topic names and `Hz` rates, then select the matching preset in **`Config`**.
