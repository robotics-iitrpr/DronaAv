# Autonomous Multi-UAV Swarm Platform — Foundational MagisV2 Stack, Vision, Self-Healing Waves, Pre-Flight Validator, Continuous Graphs & Interactive Offline GCS

An end-to-end **ROS 2 Humble (Ubuntu 22.04, Python 3.10 Airlink) & ROS 2 Jazzy (Ubuntu 24.04)** autonomous multi-quadrotor platform spanning **foundational Pluto 1.2 / Primus V5 hardware & Gazebo Harmonic simulation**, **fault-tolerant self-healing Line & Circular wave formations**, **hardware/pipeline Pre-Flight Validation**, **real-time 5-tab telemetry graphing & 44-column flight logging**, and a **100% offline Ground Control Station (GCS) with an interactive toggle-only walkthrough**.

---

## Table of Contents

1. [End-to-End Architecture Overview](#1-end-to-end-architecture-overview)
2. [Foundational Stack: Pluto 1.2 Hardware, Wi-Fi STA, MagisV2 MSP, Vision & Baselines](#2-foundational-stack-pluto-12-hardware-wi-fi-sta-magisv2-msp-vision--baselines)
3. [Unified Self-Healing Swarm Engine (Task 1 Line Wave & Task 2 Circular Wave)](#3-unified-self-healing-swarm-engine-task-1-line-wave--task-2-circular-wave)
4. [Pre-Flight Validator, 3-Color Readiness Gate, Pipeline Audit & Motor Workbench](#4-pre-flight-validator-3-color-readiness-gate-pipeline-audit--motor-workbench)
5. [Two-Lane Localhost GCS Backend, 100% Offline 3D/2D Web Portal & Interactive Walkthrough](#5-two-lane-localhost-gcs-backend-100-offline-3d2d-web-portal--interactive-walkthrough)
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
  |    - 18-State FSM + READY_TO_START Gate & SET_SPEED [0.25, 1.50] Runtime Scaling       |
  |    - Task 1 Line Wave: L(N) = (N-1)d contraction (3d -> 2d -> 1d -> 0, 3D Guard)      |
  |    - Task 2 Circular Wave: R(N) polar contraction (0.80 -> 0.65 -> 0.50 -> 0.00 m,    |
  |      2D XY Guard d_safe_xy=0.40 m, clamp 0.35 m, 3-tick/60 ms debounce)               |
  |    - 3.0s Fly-Grace (+ <0.45m proximity hold) + 3.0s Hover-Wait -> 3-Branch Evict,    |
  |      OBSTACLE_HOLD / SINGLE_LAND_HOLD Safety Gates & Eviction Resync                  |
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
                                                  | - 3-Color Readiness Gate + M5-M8 Bench|
                                                  | - 5-Tab 30s Live Graphs + 44-Col CSV  |
                                                  | - 7-Section localStorage Topic Mapper |
                                                  | - Opt-In Toggle-Only OnboardingTour   |
                                                  +---------------------------------------+
```

---

## 2. Foundational Stack: Pluto 1.2 Hardware, Wi-Fi STA, MagisV2 MSP, Vision & Baselines

### 2.1 Pluto 1.2 / Primus V5 Hardware & Wi-Fi Station Setup (`src/pluto_ros2_package/`)
- **Official ROS 2 ABI (`custom_msgs`):** Preserves `PlutoMsg.msg` (`1000..2000 µs` RC channels `rc_roll`, `rc_pitch`, `rc_yaw`, `rc_throttle`, `rc_aux1..4`, trims, command type), `PlutoMsgAP.msg`, `SensorMsg.msg` (`roll`, `pitch`, `yaw`, `acc_x..z`, `gyro_x..z`, `mag_x..z`, `alt`, `battery`, `rssi`), and `PlutoPilot.srv` unchanged.
- **Wi-Fi AP to Multi-Drone Station Mode (`pluto_config_wifi`):** Configures each Pluto 1.2 ESP-based Wi-Fi module from standalone Access Point (`192.168.4.1:23`) into shared router Station (`STA`) mode (`+++AT STA <SSID> <PASS>`, `AT MODE 3`) so $N$ drones receive dedicated static DHCP leases (e.g., `192.168.1.101..104`) over TCP port `23`.
- **Hardened Multi-Drone MSP v1 Driver (`plutodrone` & `plutoserver`):**
  - Per-instance TCP sockets (`TCP_NODELAY`) and independent `Communication` byte-stream state machines (`$M<` / `$M>`) with signed 16/32-bit little-endian decoding (`read_s16`, `read_u16`, `read_s32`) and MagisV2 extended millivolt battery decoding (`MSP_ANALOG = 110`: `read_u16() / 1000.0`).
  - Publishes un-truncated float attitude & raw sensor diagnostics on **`/d{id}_fc_status`** (`~15 Hz` JSON: `0.1°` `roll_deg/pitch_deg`, `acc_x..z` at `512 LSB = 1g`, `gyro_x..z`, `battery_v`, `battery_soc`, `MSP_MOTOR = 104`, `tcp_connected`, `last_rx_age_ms`, `armed`, `rc_channels`) while maintaining full `/d{id}_pluto_service` compatibility with `PlutoServer` (`/d{id}_sensor_data`).
  - Implements thread-safe **`MSP_SET_MOTOR = 214`** bench spin testing via `/d{id}_motor_test`, serialized exclusively inside `write_function()` with disarmed-only interlocks (`rc_aux4 = 1200`), hard PWM cap (`<= 1300 µs`), and `<= 2.0 s` auto-cutoff zeroing.

### 2.2 Overhead ArUco Vision Localization & Gazebo Harmonic Simulation
- **Physical USB Overhead Localizer (`src/pluto_localization/`):** Captures `1280×720` MJPG frames, runs `DICT_4X4_50` sub-pixel detection + `SOLVEPNP_IPPE_SQUARE` + Levenberg-Marquardt refinement + 6-point floor SVD calibration (`calibrate_camera`), and publishes `/d1_odom .. /dN_odom`.
- **Multi-Mode Vision & Mock Bridge (`aruco_odometry_bridge.py`):** Supports Gazebo `10 ft` (`3.048 m`, `80°` HFOV) single/dual-camera vision (`use_gazebo_vision:=true`), physical USB cameras, and 50 Hz closed-loop mock responder (`use_mock:=true`), publishing `/{ns}/odometry`, `/{ns}/vision/odom`, `/d{id}_odom`, `/aruco/origin_locked`, and **`/aruco/diagnostics`** (configurable `marker_size_m`, FPS, latency, exposure/glare/sharpness, un-zeroed camera R/P/Y, inner-80% FOV bounds, duplicate-ID count).
- **Offboard Trajectory Control (`src/pluto_trajectory_controller/`):** 50 Hz cascaded position/velocity/attitude offboard controller translating `/d{id}_trajectory_setpoint` into safe MagisV2 RC commands, alongside Gazebo Harmonic PID + feedforward + APF control (`x3_swarm_gazebo_controller`) with `/enable` cut and landing latch.
- **Preserved Foundational Baselines (`circular_motion/*_baseline.py`):** Retains verbatim `circular_structure_generator_baseline.py`, `circular_self_healing_baseline.py`, `line_wave_generator_baseline.py`, and `virtual_structure_generator_baseline.py` for milestone regression benchmarking.

---

## 3. Unified Self-Healing Swarm Engine (Task 1 Line Wave & Task 2 Circular Wave)

Implemented in `unified_healing_swarm.py` backed by ROS-independent `ring_geometry.py` and `fault_monitor.py`:

| Feature | Task 1: Collinear Line Wave (`task:=line_wave`) | Task 2: Circular Rotating Wave (`task:=circular_wave`) |
|---|---|---|
| **Nominal Geometry ($N=4$)** | Centered slots `[-1.5d, -0.5d, +0.5d, +1.5d]`, `d = 0.70 m`, span `L = 2.10 m` | Equispaced CCW ring `R = 0.80 m` (chord `1.131 m`), `T_rot = 12.0 s` |
| **Self-Healing Contraction ($4 \to 3 \to 2 \to 1$)** | Span contracts $L(N) = (N-1)d$: `2.10 → 1.40 → 0.70 → 0.00 m` (`<= 0.5d` shift, zero crossings) | Radius contracts $R(N)$: `0.80 → 0.65 → 0.50 → 0.00 m` (circular-mean polar splines) |
| **3s + 3s Fault Isolation** | `250 ms` odom watchdog + `0.40 m` drift trigger $\to$ `3.0 s` `FAULT_FLY_GRACE` (`< 0.45 m` proximity early-hold) $\to$ `3.0 s` `FAULT_HOVER_WAIT` (quintic brake) $\to$ 3-branch `KILL_AND_CLEAR` (`OBSTACLE_HOLD` / auto-continue `LEVEL_Z` / `GLOBAL_FAILSAFE`) $\to$ `RECONFIG_XY` | Identical 18-state FSM (`READY_TO_START`, `SINGLE_LAND_HOLD`, `OBSTACLE_HOLD`) + `0.50 s` recovery hysteresis + `0.12 m / 0.08 m/s / 0.25 s` (sim) \| `0.15 m / 0.10 m/s / 0.30 s` (hw) ArUco Z-spike filter + `1.50 s` correlated 2-drone drop `GLOBAL_FAILSAFE` |
| **Safe Land & Actuator Split** | Monotonic velocity-limited `/swarm/land` (`<= 0.32 m/s`, zero bounce) + touchdown latch | Gazebo cuts `/enable`; Pluto hardware disarms (`1500/1500/1000/1500`, `AUX4=1200`) with zero dive commands |

---

## 4. Pre-Flight Validator, 3-Color Readiness Gate, Pipeline Audit & Motor Workbench

Implemented in `src/ground_control/` (`preflight_config.yaml`, `preflight_validator_core.py`, `preflight_validator_node.py`) and `web_portal/src/components/preflight/`:

- **3-Color Advisory Readiness Gate (`REQUIRED` vs. `OPTIONAL`):**
  - **Green (`PRE-FLIGHT READY`):** All required and optional checks pass (`FLIGHT_READY`).
  - **Yellow (`PRE-FLIGHT CAUTION (k)`):** All `REQUIRED` safety gates pass; `k` `OPTIONAL` advisory checks need attention (e.g., optional motor bench clearance or advisory skew).
  - **Red (`PRE-FLIGHT WARNING (k)` / `VALIDATION REQUIRED` / `WARMUP %`):** One or more `REQUIRED` gates, hardware/motor checks, or physical sign-offs are pending/failing.
  - Clicking **`ARM SWARM`** or **`Takeoff`** under any active warning opens the **Blurred-Red Advisory Override Modal** (`PreFlightOverrideModal`) with smart routing to the first failing validator tab, a mandatory risk acknowledgment checkbox, and `PREFLIGHT_OVERRIDE` logging to the Event Console and CSV flight log.
- **4-Layer ROS 2 Pipeline Health Strip (`2 Hz`):** Native `rclpy` graph introspection auditing `[Vision -> Traj]`, `[Traj -> Ctrl]`, `[Ctrl -> FC/Sim]`, and `[GCS & E-Stop]` across Graph Topology, Single-Owner Lock (`pub_count <= 1`), DDS QoS Compatibility, and Continuous Data-Plane Hz/Age (exempting dormant command edges from false `0 Hz` alarms).
- **"Possible Cause" Diagnostics & Untruncated Sensor Cards:** Every warning/failure card surfaces domain-grounded root-cause hints from `POSSIBLE_CAUSE_CATALOG` alongside live unit-normalized sensor thresholds (`512 LSB = 1g` MagisV2 vs. SI Gazebo), `2.0 s` rolling stats, `2.5 s` `INITIALIZING` warmup, ground latch (`latched: true`), IMU tilt (`<= 3° / 7°`), frozen-bus & `NaN` guards, 1S LiPo hysteresis (`>= 3.90 V / 3.75 V`), and pairwise floor spacing (`>= 0.50 m / 0.40 m`).
- **Embedded Validator Camera Preview & ArUco Tag Verification:** Live native-aspect camera preview directly inside the validator paired with live-editable `marker_size_m` (synced against `/aruco/diagnostics`), top-down checkerboard nose-orientation SVG, and 4 physical operator sign-offs.
- **Primus V5 `M5–M8` Motor Test Workbench:** Interactive top-down quadcopter SVG (`M5` FL CW, `M6` RL CCW, `M7` RR CW, `M8` FR CCW), single-pod / selected-drone / sequential-or-simultaneous swarm spin, instant **`STOP ALL MOTORS`**, per-drone `PASS/FAIL/PENDING` clearance, and auto-invalidation on `> 25°` tilt or comms loss.
- **Isotropic 1:1 Meter-to-Pixel `X-Y` + `X-Z` Algo Dry-Run Preview:** Coordinated Top-Down (`X-Y`) and Side-Elevation (`X-Z`) rectangular frustum validator checking Line + Circular Wave (`N -> N-1 -> 2`), vertical bounds, arena geofence, centripetal bank angle $\arctan(\omega_{\text{rot}}^2 R / g)$, and **2D `HFOV + VFOV` crest frustum** with uniform `1:1` meter-to-pixel scaling (zero aspect distortion), live parameter tuning, and one-click **Apply to Mock Sim**.

---

## 5. Two-Lane Localhost GCS Backend, 100% Offline 3D/2D Web Portal & Interactive Walkthrough

### 5.1 Two-Lane Localhost Backend
- **Lane 1 — `websocket_server` (`ws://127.0.0.1:8765`):** `512`-callback/tick ROS drain, drop-oldest `Queue(2048)`, raw image pixel exclusion, `ping/pong` RTT, and allowlisted `publish` / `call_service` dispatch (including automatic `hardware_pluto` `/d1_arm .. /dN_arm` `SetBool` fan-out).
- **Lane 2 — `video_server` (`http://127.0.0.1:8080`):** Lazy-subscribed (`0%` idle CPU) multi-threaded `15 / 24 / 30 FPS` MJPEG server with zero-reencode `CompressedImage` passthrough.

### 5.2 Offline React 18 + Three.js + Zustand Cockpit (`src/ground_control/web_portal/`)
- **Daylight Studio Theme & Zero-CDN Bundle:** Crisp white cards on soft sky-blue canvas (`#F0F7FF` / `#F4F9FF`) with Electric/Royal Blue (`#0284C7` / `#2563EB`), Emerald (`#059669`), Amber (`#D97706`), and Coral (`#E11D48`) accents, `font-mono tabular-nums` readouts, zero `dark:` classes, and zero external CDN requests in `dist/`.
- **Single Active Swarm Mode & Guarded Lifecycle:** Atomic `Stop -> Flush -> Restart` transition overlay (`TransitionOverlay`) + `ArmedDroneGuardModal` preventing cross-mode metric bleed across **Task 1: Line Wave** and **Task 2: Circular Wave**.
- **3D Arena & Adaptive 2D Projection:** Three.js `Arena3D` (Isometric / Side / Top-Down) + `Line2DView` / `Circle2DView` displaying expected paths, actual trails, drift tethers, proximity breach beams, geofence bounds, and the 10 ft overhead camera FOV cone.
- **Native-Aspect Overhead Camera (`CameraPanel`):** Zero-distortion MJPEG / synthetic ArUco viewer with `Fit / 1:1 Native` scaling toggle, ROS image topic & `15 / 24 / 30 FPS` selectors, and toggleable **`80% FOV`** safe floor placement guide.
- **Scalable Drone Fleet (`N = 1..10`):** Auto-switches from detailed cards (`N <= 4`) to a compact telemetry table (`N = 5..10`) with per-axis `dX/dY/dZ` drift bars, 1S battery status, progressive fault countdown pills, and 2-step Kill / Cancel Fault controls.
- **5-Tab Continuous Telemetry Live Graphs (`ContinuousTelemetryGraphModal`):** `10 Hz` rolling `30 s` (`300`-sample) canvas plotter across 5 tabs (**1. IMU Attitude (R/P/Y)**, **2. Position & Alt (Z/X/Y)**, **3. Drift & Separation d_min**, **4. 1S LiPo & Vision Hz**, **5. Speed & RC Throttle**) with Pause/Resume freeze inspection, crosshair hover readout, dynamic validator threshold guide lines, and **Export Window CSV**.
- **44-Column Synchronized CSV Flight Recorder & Post-Flight Report:** Captures 44 telemetry, setpoint, drift, RC PWM, battery, vision Hz, separation, and pre-flight verdict/override fields per sample tick and summarizes flight accuracy on stop.
- **7-Section Zero-Hardcoding `localStorage` Runtime Config & Topic Mapper (`ConfigMapperDrawer`):** Persists Hardware/Sim Presets, Two-Lane URLs, Dynamic Drone Namespaces & ArUco IDs (`1–10`), `{ns}` Telemetry Templates, Command/Service Bindings, Dot-Notation JSON Extractors, and Pre-Flight Validator Endpoints without hardcoding topics inside UI components.

### 5.3 Strictly Opt-In, Toggle-Only Interactive GCS Walkthrough (`OnboardingTour`)
Implemented cleanly across `types/tour.ts`, `config/tourConfig.ts`, `components/tour/OnboardingTour.tsx`, `store/swarmStore.ts`, `TopCommandBar.tsx`, `ConfigMapperDrawer.tsx`, and `AppShell.tsx`:

- **Strictly Opt-In & Mock-Only Safety Isolation:** Starts `active: false` on every load (never auto-launches) and renders the **`? Tour` / `Stop Tour`** toggle (`data-tour="tour-toggle"`) in `TopCommandBar` **only in `MOCK` mode** — completely hidden in `LIVE WS` mode. Always starts from Step 1.
- **Multi-Track Storyboard (`TOUR_TRACKS`):** Active 13-step `cockpit` track covering every subsystem (`source-mode`, `formation-mode`, `fsm-stepper`, `preflight-gate`, `mission-controls`, `fault-sim`, `viz-stage`, `camera-panel`, `health-events`, `fleet-section`, `graphs-csv`, `config-mapper`, `topics-estop`), plus pre-typed `validator` (referencing `pipeline-strip`, `preflight-tabs`, `preflight-camera-preview`, `tag-verification`, `preflight-gate-footer`) and `config` track scaffolds.
- **3-Cutout `evenodd` SVG `clip-path` Frosted Blur Engine (`z-[45]`):** Cuts crisp rounded holes for the active target(s), `REMOTE E-STOP`, and `Stop Tour` (with strict anchor-ID deduplication on Step 13 and pairwise overlap trimming so adjacent cutouts never invert under `evenodd`), and places passive click-shields strictly over non-interactive target cutouts while keeping `REMOTE E-STOP` and `Stop Tour` 100% clickable.
- **`z-40` Panel Coexistence & Live E-Stop Continuity:** Step 4 auto-opens `PreFlightValidatorModal` (`z-40`) with a compact collapsible bottom bar (`Details ▾`, `Re-open Validator` recovery, live coral `E-STOP`, and `Stop Tour`); Step 12 auto-opens `ConfigMapperDrawer` (`z-40`, `data-tour="config-drawer"`) with a single left-docked summary card (`Re-open Config` recovery, live coral `E-STOP`, and `Stop Tour`). Leaving Step 4 or Step 12 auto-closes the tour-opened panel cleanly.
- **Deterministic `500 ms` Click-Scroll & Background Screen-Hold:** Uses `requestAnimationFrame` cubic ease-in-out scrolling (`TOUR_SCROLL_DURATION_MS = 500`) only on step navigation when the target sits outside the dynamically measured sticky header + viewport bounds, locks background `wheel`/`touchmove`/scroll-keys while allowing internal scrolling inside `[data-tour="preflight-modal"]`, `[data-tour="config-drawer"]`, and `[data-tour="tour-quickjump-menu"]`, cancels previous animations on rapid clicks, and restores 100% of listeners on exit.
- **Quick-Jump Gate, Responsive Skip & Safety Auto-Exit:** Groups all 13 steps by `TourPhase` (`Setup`, `Flight`, `Viz`, `Telemetry`, `Config & Safety`), auto-skips `fsm-stepper` cleanly below `xl` (`< 1280px`), ignores `ArrowLeft`/`ArrowRight`/`Escape` inside `<input>`/`<select>`/`<textarea>` while never blocking `Alt+Shift+X`, and terminates immediately on `LIVE WS` switch, `REMOTE E-STOP`, or any `z-50` safety modal (`TransitionOverlay`, `ArmedDroneGuardModal`, `PreFlightOverrideModal`).

---

## 6. Repository Structure & Preserved Baselines

```text
.
├── requirements.txt                          # Python deps (NumPy, OpenCV-ArUco, WebSockets, Matplotlib, PyYAML, Pytest)
├── README.md                                 # Full Project Manual (Foundational + Self-Healing + Validator + GCS + Tour)
├── docs/
│   ├── README.md                             # Cross-package documentation index & reading order
│   ├── swarm_gcs_documentation.md            # GCS wire protocols, PCA mode gate & UI state machines
│   ├── system_architecture.md                # All ROS 2 packages + MagisV2 responsibility split & data flow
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
    │       └── src/
    │           ├── config/                   # constants.ts, profiles.ts, topicConfig.ts, validatorConfig.ts, tourConfig.ts
    │           ├── types/                    # swarm.ts, validator.ts, tour.ts
    │           ├── store/                    # swarmStore.ts, telemetryBuffer.ts, analytics.ts, validatorEngine.ts
    │           ├── services/                 # mockSimulator.ts, wsClient.ts, topicAdapter.ts, flightRecorder.ts
    │           └── components/
    │               ├── tour/                 # OnboardingTour.tsx (3-cutout blur, 500ms scroll, Quick-Jump)
    │               ├── preflight/            # PreFlightValidatorModal, ContinuousTelemetryGraphModal, MotorTestWorkbench, PipelineHealthStrip, TagVerificationCard, PreFlightOverrideModal
    │               ├── drawers/              # ConfigMapperDrawer (z-40 + config-drawer), AllTopicsInspectorDrawer, PostFlightSummaryModal
    │               ├── layout/               # TopCommandBar (? Tour), MissionControlStrip, AppShell, TransitionOverlay
    │               ├── visualization/        # Arena3D, Circle2DView, Line2DView, VizStage
    │               ├── camera/               # CameraPanel (Fit / 1:1 Native + 80% FOV guide)
    │               ├── fleet/                # DroneFleetSection (N=1..10 adaptive layout)
    │               └── safety/               # SwarmHealthPanel, EventConsole, ArmedDroneGuardModal
    ├── camera_calibration/                   # ChArUco calibration, V4L2 controls & trajectory error logger
    ├── pluto_localization/                   # Physical USB Overhead Camera ArUco Localizer & SVD Calibrator
    ├── pluto_trajectory_controller/          # Per-drone 50 Hz Cascaded Offboard MagisV2 Trajectory Controller
    └── pluto_ros2_package/                   # Pluto ROS 2 interface group: custom_msgs, plutodrone & plutoserver
        ├── custom_msgs/                      # ROS 2 messages & services (PlutoMsg, PlutoMsgAP, SensorMsg, PlutoPilot.srv)
        ├── plutodrone/                       # Hardened multi-drone MSP v1 TCP bridge & Wi-Fi STA utility
        └── plutoserver/                      # Telemetry service server, /dN_sensor_data publisher & keyboard nodes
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

# 3. Run Self-Healing Line & Circular Wave unit test suite (19 test functions) & Headless ROS 2 E2E (2 suites)
PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_headless_ros2_e2e.py -v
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

### Mode 5 — 100% Offline Static Web Portal (`MOCK` Simulator Mode & Interactive `? Tour`)
```bash
cd src/ground_control/web_portal
python3 -m http.server 4173 --bind 127.0.0.1 --directory dist
```
Switch the top-bar source pill to **`MOCK`** to run synthetic 30 Hz swarm simulations, test **Live Graphs** (5-tab 30 s canvas plots), record **44-column CSV** flight logs, inspect the **3-Color Pre-Flight Validator**, or click **`? Tour`** in the top bar for the opt-in 13-step interactive walkthrough (`← / →` to navigate, `Esc` or `Stop Tour` to exit, `Alt+Shift+X` anytime for `REMOTE E-STOP`).

---

## 10. Documentation Index & Troubleshooting

- **[Documentation Index (`docs/README.md`)](docs/README.md)** — Cross-package documentation reading order and package reference map.
- **[Swarm GCS Wire & UI Specification (`docs/swarm_gcs_documentation.md`)](docs/swarm_gcs_documentation.md)**
- **[Ground Control Package Guide (`src/ground_control/README.md`)](src/ground_control/README.md)**
- **[Simulation & Unified Swarm Guide (`src/circular_wave_sim/README.md`)](src/circular_wave_sim/README.md)**
- **[Foundational MagisV2 Architecture (`docs/system_architecture.md`)](docs/system_architecture.md)**, **[MSP Control (`docs/drone_communication_and_control.md`)](docs/drone_communication_and_control.md)**, & **[Four-Drone Wi-Fi Setup (`docs/four_drone_configuration.md`)](docs/four_drone_configuration.md)**

**Per-package guides:** [`pluto_ros2_package`](src/pluto_ros2_package/README.md), [`custom_msgs`](src/pluto_ros2_package/custom_msgs/README.md), [`plutodrone`](src/pluto_ros2_package/plutodrone/README.md), [`plutoserver`](src/pluto_ros2_package/plutoserver/README.md), [`camera_calibration`](src/camera_calibration/README.md), [`pluto_localization`](src/pluto_localization/README.md), [`pluto_trajectory_controller`](src/pluto_trajectory_controller/README.md).

---

## 11. Full-Stack Edge-Case Hardening, Walkthrough & Extended Reference Index

The sections below summarize the latest full-stack synchronization and edge-case hardening updates on `HEAD` without altering the upstream architecture overview:

- **GCS Interactive Control & Telemetry Upgrades (Section 5.2 & 9):**
  - **Closed-Loop `Start Swarm` Gate & `3.5 s` Watchdog:** Both launch files default `wait_for_start_cmd:=true` (`READY_TO_START`), keeping drones idle on pads until an explicit `START_SWARM` command. The UI enforces a `3500 ms` closed-loop ACK watchdog surfacing 6 distinct Coral Red error banners (`WS_DISCONNECTED`, `ALLOWLIST_LOCKED`, `PLANNER_OFFLINE`, `WAITING_ODOM`, `REJECTED_ACK`, `TIMEOUT_3_5S`).
  - **Mid-Wave Speed Control:** Live speed pills (`0.5x | 0.75x | 1.0x | 1.25x`) dispatch `SET_SPEED` (clamped `[0.25, 1.50]`), smoothly ramping effective periods ($T_{\text{wave}}$ and $T_{\text{rot}}$) over `0.60 s` while keeping finite-difference velocity/acceleration scaling consistent.
  - **Three-Branch `KILL_AND_CLEAR` (`OBSTACLE_HOLD`) & `SINGLE_LAND_HOLD`:** Eviction splits into auto-continue (Branch A), `GLOBAL_FAILSAFE` (Branch B), and `OBSTACLE_HOLD` (Branch C, mode-auto `floor_z_threshold / floor_vz_threshold / floor_confirm_sec`: `0.12 m / 0.08 m/s / 0.25 s` in sim, `0.15 m / 0.10 m/s / 0.30 s` in hardware), surfacing `Land Surviving Drones` and 2-step `Confirm Floor Clear (Visual)`. Individual soft-land triggers `SINGLE_LAND_HOLD` (progress strip + automatic `LEVEL_Z` $\to$ `RECONFIG_XY` resync on touchdown).
  - **Mode-Aligned Proximity & Pure-Hardware `NA` Strictness:** Circular Wave enforces `2D XY` separation (`d_safe_xy = 0.40 m`, floor clamp `0.35 m`, 3-tick / `60 ms` debounce) excluding `confirmed_grounded_drones`, while Line Wave evaluates `3D` Euclidean separation. Prior to live packets, `fmtNum` renders strict `NA` values across KPI tiles, fleet cards, `Min Separation`, and `19`-col Live Graphs CSV (alongside the `44`-column full-flight CSV logger).
  - **Synchronized 13-Step Interactive Walkthrough:** `OnboardingTour` (opt-in Mock-only toggle) orchestrates `13` guided steps across `28` unique `data-tour` anchor IDs (`29` JSX attribute sites) with frosted-blur `evenodd` cutouts, `500 ms` `easeInOutCubic` scrolling, Pattern 1 (`bottom-bar` on Step 4) / Pattern 2 (`left-dock` on Step 12), and permanently unshielded, unblurred `REMOTE E-STOP` access.
- **Verification Coverage Summary (Section 8):** `19 / 19` pure-Python planner/geometry tests (`test_self_healing_circular_swarm.py`), `2 / 2` live multi-node DDS E2E integrations (`test_headless_ros2_e2e.py`), `7 / 7` Pre-Flight Validator tests (`test_preflight_validator.py`), and zero-error offline Vite TypeScript production builds (`npx tsc --noEmit && npm run build`).
- **Additional Documentation Reference (Section 10):** See [`docs/swarm_gcs_documentation.md`](docs/swarm_gcs_documentation.md), [`src/ground_control/README.md`](src/ground_control/README.md), and [`src/circular_wave_sim/circular_motion/OVERVIEW_FOR_REVIEW.md`](src/circular_wave_sim/circular_motion/OVERVIEW_FOR_REVIEW.md).
