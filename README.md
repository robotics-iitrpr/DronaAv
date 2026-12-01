# Multi-Drone Swarm Ground Control Station (GCS) & Real-Time Web Portal

An offline-first, daylight-studio **Swarm Ground Control Station (GCS)** built on **Vite + React 18 + TypeScript + Three.js (React Three Fiber) + Zustand** and backed by a **Two-Lane Localhost ROS 2 Bridge** (`websocket_server` + `video_server`). Designed for real-time 3D/2D spatial situational awareness, mathematical pre-flight validation, overhead ArUco MJPEG video monitoring, runtime ROS 2 topic/service remapping, multi-tier safety interlocks, and `10 Hz` CSV/JSON post-flight accuracy reporting across $N = 1\text{--}10$ autonomous quadrotors.

---

## Table of Contents

1. [Web Portal & Ground Control Highlights](#1-web-portal--ground-control-highlights)
2. [Web Portal UI Architecture & Component Map](#2-web-portal-ui-architecture--component-map)
3. [Two-Lane Localhost Backend Architecture](#3-two-lane-localhost-backend-architecture)
4. [Three-Tier Real-Time Rendering Pipeline (`30–50 Hz` / `60 FPS` / `10 Hz`)](#4-three-tier-real-time-rendering-pipeline-3050-hz--60-fps--10-hz)
5. [Runtime Topic Mapper, Built-In Profiles & Live Topic Inspector](#5-runtime-topic-mapper-built-in-profiles--live-topic-inspector)
6. [Interactive Pre-Flight Validator & Formation Analytics](#6-interactive-pre-flight-validator--formation-analytics)
7. [Multi-Tier Flight Safety, Atomic Transitions & Fault Injection](#7-multi-tier-flight-safety-atomic-transitions--fault-injection)
8. [10 Hz Flight Telemetry Recorder & Post-Flight Reporting](#8-10-hz-flight-telemetry-recorder--post-flight-reporting)
9. [Workspace Structure & Supporting ROS 2 Packages](#9-workspace-structure--supporting-ros-2-packages)
10. [Prerequisites & Installation (`apt` + `requirements.txt` + `npm`)](#10-prerequisites--installation-apt--requirementstxt--npm)
11. [Build, Verification & Execution Guide](#11-build-verification--execution-guide)
12. [Documentation Index & Troubleshooting](#12-documentation-index--troubleshooting)

Also see [Camera calibration and real xyz error check](docs/camera_calibration.md) for overhead camera setup.

---

## 1. Web Portal & Ground Control Highlights

### Core Web Application Specialties
- **100% Offline-First Zero-CDN Bundle:** Compiles all JavaScript, CSS, icons (`lucide-react`), and WebGL/Three.js assets into local relative chunks inside `src/ground_control/web_portal/dist/`. Zero runtime requests are made to external CDNs, font servers, or cloud APIs—enabling operation over isolated field Wi-Fi routers or air-gapped containers.
- **High-Contrast Daylight Studio Ergonomics:** Engineered strictly in a bright studio palette (`#F0F7FF` wash, `#FFFFFF` cards, `#F6FBFF` 3D viewport, zero dark-mode panels) with a 10-drone high-contrast color identity palette, `font-mono tabular-nums` jitter-free numeric readouts, and automatic z-index isolation (unmounting Three.js `<Html>` labels whenever modals or slide-over drawers open).
- **Live-First Boot & Strict Zero-Fake-Data (`N/A`) Policy:** Boots directly into **`LIVE WS`** mode with zero synthetic fallback values. Every unreceived telemetry field (odometry, target pose, battery voltage, RC PWM, FSM state, origin lock, cycle count, KPIs) renders **`N/A`**, and target reticles plot strictly from received ROS setpoints.
- **Rotation-Invariant 2D PCA Mode-Availability Gate:** Evaluates horizontal target covariance eigenvalues ($d_{\perp,\text{RMS}} = \sqrt{\lambda_{\min}}$) alongside `/swarm/state` tags so collinear streams are never misplotted in Circular mode (or vice versa). Inactive or mismatched formations cleanly render an explicit **`Not Available (N/A)`** studio overlay.
- **Interactive 3D Metric Arena (`Arena3D`):** Right-handed ENU-to-Three.js 3D viewport featuring `1.0 m` & `0.5 m` metric floor grids, ArUco `ID 100` origin fiducial, 3D quadrotor models with live attitude & `LOC LOST` dimming (`28%` opacity), `+` crosshair target reticles, 140-point `Float32Array` trajectory ribbons, 3D drift tethers, pulsing Coral-Red proximity breach beams ($d_{ij} < d_{\text{safe}}$), wireframe geofence box, and **formation-mean-altitude ($\bar{z}$) overhead camera frustum pyramid & cross-section slice**.
- **Mode-Specialized 2D Tactical Canvases (`Line2DView` & `Circle2DView`):**
  - *Task 1 — Line Wave (`Line2DView`):* Switchable **`Y–Z`** and **`X–Z`** side-elevation projections, harmonic wave curve reconstruction, ground-effect floor (`0.30 m`) & ceiling (`3.05 m`) markers, collinearity & spacing error strips, and per-drone signed $\Delta z_i$ error bars.
  - *Task 2 — Circular Wave (`Circle2DView`):* Split dual-canvas stage combining a **Top-Down `X–Y` Orbital Radar** (dynamic target radius ring, equispaced slot spokes, overhead FOV rectangle, radial/angular error KPIs, wave phase sync `%`) with a synchronized **360-Point Multi-Drone $Z(t)$ Altitude Strip Chart**.
- **Overhead Camera Viewer (`CameraPanel` — Live MJPEG + Synthetic ArUco Canvas):**
  - *In `LIVE WS` mode:* Streams `24–30 FPS` MJPEG from `http://127.0.0.1:8080/stream` off the JS main thread, auto-discovers ROS camera topics (`raw` & `aruco_debug`), and provides live FPS selection (`10 / 15 / 24 / 30 FPS`), stream refresh, fullscreen expansion, and `/health` diagnostics.
  - *In `MOCK` mode:* Renders a perspective-projected `10 ft` nadir overhead camera simulation with `ID:100 ORIGIN` fiducial, rotating per-drone `4x4` ArUco tags, green detection boxes, live altitude callouts, and `DROPOUT` markers on simulated localization loss.
- **Zero Hardcoded ROS Topics in UI (`ConfigMapperDrawer` + `AllTopicsInspectorDrawer`):** Every topic template (`{ns}`, `{index}`, `{id1}`), service binding, transport type (`topic` vs `service`), and `eval`-free dot-notation JSON field path (`pose.pose.position.x`, `data.0`, `rc_throttle`, `battery`) is editable live in the browser and persisted in `localStorage`, paired with a live searchable **All ROS 2 Topics Inspector** (`Hz` meter, `PUBLISHABLE` / `MJPEG LANE` badges, `Pause/Resume JSON` payload viewer).
- **Adaptive $N = 1\text{--}10$ Fleet Telemetry UI (`DroneFleetSection`):** Renders rich **4-column drone telemetry cards** for $N \le 4$ and automatically transitions to a **compact high-density fleet table** for $N = 5\text{--}10$.
- **Built-In `30 Hz` Browser `MOCK` Simulator:** Full closed-loop offline swarm simulator supporting both Line Wave and Circular Wave, interactive parameter hot-reload from Pre-Flight, and one-click fault/disturbance injectors—requiring zero ROS processes for UI demos or operator training.

---

## 2. Web Portal UI Architecture & Component Map

```text
+---------------------------------------------------------------------------------------------------+
| TOP COMMAND BAR (Sticky)                                                                          |
| [LIVE WS | MOCK]  [WS Hz | Video Status]  [Task 1: Line | Task 2: Circle]  [FSM Stepper & Timer]  |
| [Pre-Flight (PASS/WARN/FAIL)]  [CSV Rec / Stop]  [Topics (N)]  [Config]  [REMOTE E-STOP Alt+Sh+X] |
+---------------------------------------------------------------------------------------------------+
| MISSION CONTROL STRIP                                                                             |
| [2-Step ARM / DISARM] | [Takeoff] [Align] [Start Wave] [Land] | [Hover/Freeze] [Reset] [Mock Inj] |
+--------------------------------------------------------------+------------------------------------+
| LEFT (~62%): VIZ STAGE                                       | RIGHT (~38%): OPERATIONS COLUMN    |
| - Mode Tabs: [3D Arena] | [2D Projection (YZ/XZ or XY+Z(t))] | 1. Overhead Camera Panel           |
| - Layer Toggles: [Expected Path] [Actual Trails]             |    - Topic dropdown & FPS selector |
|   [Drift Tethers] [Camera FOV Cone] [Geofence Box]           |    - Live MJPEG / Mock ArUco view  |
| - 60 FPS WebGL / HTML5 2D Canvas + Mode Accuracy Strip       |    - Fullscreen modal expand       |
|                                                              | 2. Swarm Health & Safety KPI Panel |
|                                                              |    - RMS Drift, Min d_ij, Loc, Bat |
|                                                              |    - Fault countdown & overrides   |
|                                                              | 3. Categorized Event Console       |
|                                                              |    - [ALL | ALERTS | COMMANDS |FSM]|
+--------------------------------------------------------------+------------------------------------+
| BOTTOM: ADAPTIVE DRONE FLEET SECTION                                                              |
| - N <= 4: 4-Column Detailed Telemetry Cards (Pose, Target, Drift, Yaw, RC/Vel, Battery, Disarm)   |
| - N = 5..10: High-Density Tabular Fleet View with Tabular-Nums & Per-Drone Guarded Controls       |
+---------------------------------------------------------------------------------------------------+
| SLIDE-OVER DRAWERS, MODALS & INTERLOCKS                                                           |
| * PreFlightValidatorModal   * ConfigMapperDrawer          * AllTopicsInspectorDrawer              |
| * PostFlightSummaryModal    * ArmedDroneGuardModal        * TransitionOverlay (Stop->Flush->Start)|
+---------------------------------------------------------------------------------------------------+
```

### Frontend 4-Layer Source Layout (`src/ground_control/web_portal/src/`)

| Layer | Directory / Files | Responsibility |
|---|---|---|
| **Types** | `types/swarm.ts` | Strict TypeScript wire, domain, profile, KPI, validation, and recorder interfaces (`0` `any`). |
| **Layer 1 — Config** | `config/constants.ts`, `profiles.ts`, `topicConfig.ts` | Studio theme constants, 10-drone palette, safety thresholds, 4 runtime presets, `{ns}`/`{index}`/`{id1}` template resolver, dot-path JSON extractor, and `localStorage` persistence. |
| **Layer 2 — Services** | `services/wsClient.ts`, `topicAdapter.ts`, `mockSimulator.ts`, `flightRecorder.ts` | Socket-epoch guarded WebSocket client with ACK tracking, ROS JSON $\to$ buffer adapter, `30 Hz` synthetic simulator + fault injectors, and `10 Hz` CSV / Event JSON exporter. |
| **Layer 3 — Store & Math** | `store/telemetryBuffer.ts`, `analytics.ts`, `swarmStore.ts` | `NaN`-guarded mutable `Float32Array` ring buffers, drift/separation/PCA/pre-flight math engine, `10 Hz` Zustand store, `ArmedDroneGuard`, and atomic `Stop → Flush → Restart` controller. |
| **Layer 4 — Presentation** | `components/{layout,visualization,camera,safety,fleet,preflight,drawers}/*` | Pure declarative UI components containing **zero hardcoded ROS topic names**. |

---

## 3. Two-Lane Localhost Backend Architecture

Multiplexing `960×540` camera frames (`>1.5 MB` raw) over a JSON WebSocket stalls `JSON.parse` and delays emergency commands. `ground_control` isolates telemetry/commands and video onto two dedicated localhost servers:

```text
 [ROS 2 Graph: Pose, Odom, FSM, RC, Battery]        [ROS 2 Graph: Image / CompressedImage]
                      |                                                |
                      v                                                v
 +------------------------------------------+      +-----------------------------------------+
 | LANE 1: websocket_server.py              |      | LANE 2: video_server.py                 |
 | ws://127.0.0.1:8765                      |      | http://127.0.0.1:8080                   |
 | - Drains up to 512 ROS callbacks/tick    |      | - ThreadingHTTPServer (5..30 FPS MJPEG) |
 | - Drop-oldest Queue(2048) backpressure   |      | - Single-slot O(1) overwrite (0 lag)    |
 | - Excludes Image pixels; tags is_image   |      | - Lazy subscribe (0% CPU at 0 viewers)  |
 | - Allowlisted publish & call_service     |      | - Zero-reencode CompressedImage fastpath|
 +--------------------+---------------------+      +-------------------+---------------------+
                      | (<5 ms JSON envelopes)                         | (Browser C++ JPEG decode)
                      +-----------------------+------------------------+
                                              v
                            [GCS Web Portal (http://127.0.0.1:5173)]
```

### Video Server HTTP Endpoints (`127.0.0.1:8080`)
- `GET /topics` — JSON list of discovered `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage` topics.
- `GET /health` — JSON server diagnostics (`ok`, `active_topics`, `measured_fps`, `viewer_count`, `discovered_topic_count`).
- `GET /stream?topic=<ros_topic>&fps=24&width=960&quality=75` — Low-latency `multipart/x-mixed-replace; boundary=frame` stream.

---

## 4. Three-Tier Real-Time Rendering Pipeline (`30–50 Hz` / `60 FPS` / `10 Hz`)

To sustain `N = 4–10` drones streaming telemetry at `30–50 Hz` (`150–1,500+ msg/s`) with zero React DOM jank:
1. **High-Rate Ingestion (`30–50 Hz`):** `topicAdapter.ts` writes incoming coordinates directly into pre-allocated `Float32Array` ring buffers (`140`-point 3D trails + `360`-point $Z(t)$ histories) inside `telemetryBuffer.ts` with zero React state allocations.
2. **Direct Canvas Mutation (`60 FPS`):** `Arena3D.tsx` (`useFrame`), `Line2DView.tsx` (`requestAnimationFrame`), and `Circle2DView.tsx` (`requestAnimationFrame`) read `telemetryBuffer` directly and update WebGL `BufferAttribute` arrays and 2D canvas paths in place.
3. **Throttled UI Store (`10 Hz`):** Every `100 ms`, `swarmStore.ts` computes fleet snapshots, formation KPIs, `250 ms` localization watchdogs, and edge-triggered console alerts for React cards, badges, and tables.

---

## 5. Runtime Topic Mapper, Built-In Profiles & Live Topic Inspector

Click **`Config`** in the top bar to switch presets or remap any topic, service, or JSON field path live (saved to `localStorage` under `swarm_gcs_topic_config_v1`):

| Profile ID | Label | Namespaces | Odometry / Setpoint | Per-Drone Arming | Camera Default |
|---|---|---|---|---|---|
| **`sim_circular_x3`** *(Default)* | Simulation — Gazebo X3 | `X3_1 .. X3_N` | `/{ns}/odometry` & `/{ns}/target_pose` (`PoseStamped`) | Topic `/{ns}/arm` (`Bool`) + `/swarm/command` | `/overhead_camera/image` |
| **`sim_aruco_line`** | Simulation — Overhead ArUco | `drone_0 .. drone_{N-1}` | `/aruco/{ns}/odometry` & `/{ns}/desired_state` (`Odometry`) | Topic `/{ns}/enable` (`Bool`) | `/overhead_camera/aruco_debug` |
| **`hardware_pluto`** | Hardware — Pluto 1.2 Offboard | `d1 .. dN` | `/{ns}_odom` & `/{ns}_trajectory_setpoint` (`Odometry`) | Service `/{ns}_arm` (`SetBool`) | `/overhead_camera/aruco_debug` |
| **`custom`** | Custom Operator Mapping | Editable $1\text{--}10$ | Custom `{ns}`, `{index}`, `{id1}` templates + dot-paths | Configurable `topic` or `service` | Any discovered image topic |

- **Automatic Unit Normalization:** `topicAdapter.ts` supports both quaternion orientation and scalar magnetometer yaw (`0..359°`), and automatically normalizes decivolt hardware telemetry (`> 15`, e.g., `41 -> 4.1 V`) onto the 1S LiPo curve (`3.35 V .. 4.20 V`).
- **All ROS 2 Topics Live Inspector (`Topics` Drawer):** Displays every discovered ROS topic, live `Hz` rate, `PUBLISHABLE` / `MJPEG LANE` tags, instant search filter, `Pause JSON / Resume JSON` toggle, and expandable raw JSON payload viewer.

---

## 6. Interactive Pre-Flight Validator & Formation Analytics

Click **`Pre-Flight`** in the top command bar to open the interactive parameter sandbox and dry-run **5 automated `PASS / WARN / FAIL` readiness assertions** before arming:

1. **Full-Cycle 3D Separation Check:** Evaluates 120 phase steps across $T_{\text{cycle}} = \max(T_{\text{wave}}, T_{\text{rot}})$ against $d_{\text{safe}}$ (`0.40 m` default) and computes minimum collision-safe circular radius $R_{\min}(N)$.
2. **`10 ft` Overhead Camera Frustum Coverage:** Verifies formation span at wave crest $z_{\text{crest}} = z_{\text{base}} + A$ fits inside the nadir camera footprint $W_{\text{vis}} = 2(H_{\text{ceiling}} - z_{\text{crest}})\tan(\text{HFOV}/2)$ with `0.82` sensor aspect-ratio margin.
3. **3D Geofence & Ground-Effect Floor (`0.30 m`):** Checks wave trough $z_{\text{base}} - A \ge 0.30\text{ m}$, wave crest $\le Z_{\max}$, and horizontal span within $[-X_{\max}, +X_{\max}] \times [-Y_{\max}, +Y_{\max}]$.
4. **Nano-Quadrotor Dynamic Feasibility:** Verifies peak orbital speed $v_{xy} \le 1.5\text{ m/s}$, vertical wave speed $v_z \le 1.0\text{ m/s}$, and peak total acceleration $a_{\text{peak}} \le 3.0\text{ m/s}^2$.
5. **Live System & Safety Readiness Gate:** Checks WebSocket connection, allowlisted `/swarm/emergency_stop`, fresh `< 250 ms` odometry across all $N$ drones, battery $\ge 15\%$, and MJPEG video `/health`.
- Includes **One-Click Copy ROS 2 Launch Command** and instant **Apply to Mock Simulator**.

---

## 7. Multi-Tier Flight Safety, Atomic Transitions & Fault Injection

- **Instant Single-Click `REMOTE E-STOP` (`Alt+Shift+X`):** Never gated behind any modal or transition lock. Immediately dispatches emergency motor cut (`< 5 ms`), surfaces a top-level ACK/diagnostic banner, and provides a one-click **`Restart Sim / Reset Session`** recovery action.
- **2-Step Confirmed Arming & Per-Drone Kill/Disarm:** Global `ARM SWARM / DISARM` requires confirmation within `3.0 s`; per-drone `Kill / Disarm` buttons require confirmation within `4.0 s`.
- **Soft-Safety `Hover / Freeze` Hold:** Freezes orbital and vertical wave phase progression in-place so vehicles hold separated 3D stations without descending into mutual prop-wash.
- **`ArmedDroneGuardModal` & Atomic `Stop → Flush → Restart` (`TransitionOverlay`):** Switching formations (`Line Wave` $\leftrightarrow$ `Circular Wave`), switching `LIVE WS` $\leftrightarrow$ `MOCK`, or resetting while any live drone is `ARMED` opens a safety modal listing every armed vehicle (`Cancel (Keep Flying)` on `Esc` vs `Confirm E-Stop & Switch`). Confirmed transitions run a locked `STOPPING → FLUSHING → RESTARTING` sequence that flushes all `Float32Array` rings and resets socket epochs, guarded by dual `3.9 s / 4.2 s` anti-deadlock watchdogs.
- **`250 ms` Localization Watchdog & Live Fault Observability (`SwarmHealthPanel`):** Flags stale drones as `LOC LOST`, dims 3D actors, logs edge-triggered alerts in `EventConsole`, and renders live fault-grace countdowns, `Cancel Fault` / `Kill Now` overrides, dynamic target ring shrinking, and `EVICTED` card isolation whenever connected to fault-tolerant swarm nodes.

---

## 8. 10 Hz Flight Telemetry Recorder & Post-Flight Reporting

Click **`CSV`** in the top bar to record synchronized `10 Hz` fleet snapshots; click **`Stop`** to open the **Post-Flight Telemetry & Accuracy Report** modal displaying:
- **Summary KPIs:** Flight Duration (`s`), Total Sample Rows, Overall Fleet RMS Drift (`cm`), Peak 3D Drift (`cm`), Minimum Pairwise Separation $d_{\min}$ (`m`), Localization Uptime (`%`), and Total Fault Alerts.
- **One-Click Exports:**
  1. **20-Column Flight Telemetry CSV** (`t_sec,mode,fsm_stage,drone_id,drone_status,target_radius_m,x,y,z,tx,ty,tz,dx,dy,dz,err_3d,yaw_deg,battery_v,min_sep_m,loc_ok`).
  2. **Structured Session Event Log JSON** (`{ summary, events }`) capturing every alert, operator command, and FSM transition.

---

## 9. Workspace Structure & Supporting ROS 2 Packages

```text
.
├── requirements.txt                          # Python dependencies (NumPy <2.0, OpenCV-ArUco, WebSockets, Matplotlib, PyYAML, Pytest)
├── README.md                                 # Swarm GCS Web Portal & Workspace Guide
├── docs/
│   ├── swarm_gcs_documentation.md            # Deep-dive GCS architecture, wire protocols, math & safety specs
│   ├── system_architecture.md                # MagisV2 MSP <-> ROS 2 hardware data flow
│   ├── drone_communication_and_control.md    # RC PWM scaling & MSP command frames
│   └── four_drone_configuration.md           # Multi-drone Wi-Fi STA IP & /d1..d4 setup
└── src/
    ├── ground_control/                       # PRIMARY GCS PACKAGE: Two-lane ROS 2 bridges + Offline Web Portal
    │   ├── ground_control/
    │   │   ├── websocket_server.py           # Lane 1: ws://127.0.0.1:8765 JSON telemetry & command/service bridge
    │   │   └── video_server.py               # Lane 2: http://127.0.0.1:8080 lazy single-slot MJPEG server
    │   ├── launch/
    │   │   ├── ground_control.launch.py      # Standalone WebSocket + MJPEG bridge launcher
    │   │   └── circular_wave_live.launch.py  # Convenience wrapper launching Gazebo sim + GCS bridges
    │   └── web_portal/                       # Offline Vite + React 18 + TypeScript + Three.js Web Portal
    ├── circular_wave_sim/                    # Supporting Gazebo Harmonic multi-drone simulation & wave planner
    ├── pluto_trajectory_controller/          # Supporting 50 Hz cascaded PID -> MagisV2 RC hardware controller
    └── pluto_ros2_package/                   # Supporting custom_msgs, plutodrone MSP driver & plutoserver
```

---

## 10. Prerequisites & Installation (`apt` + `requirements.txt` + `npm`)

### 1. System, ROS 2 & Node.js Packages (`apt`)
Supports **Ubuntu 24.04 LTS + ROS 2 Jazzy** (Python `3.12`) and **Ubuntu 22.04 LTS + ROS 2 Humble** (Python `3.10`), plus **Node.js `>= 18.19`** and **`npm >= 9`**:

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

### 2. Python Dependencies (`requirements.txt` Method)
Install the pinned root `requirements.txt` (`numpy<2.0` for `cv_bridge` ABI compatibility, `opencv-contrib-python`, `websockets`, `matplotlib`, `PyYAML`, `pytest`) inside a virtual environment that inherits system ROS 2 packages:

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```
*(Alternative without a virtualenv on Ubuntu 24.04 PEP 668: `pip install --break-system-packages -r requirements.txt`.)*

### 3. Web Portal Frontend Packages (`npm`)

```bash
cd src/ground_control/web_portal
npm install
cd ../../..
```

---

## 11. Build, Verification & Execution Guide

### Build & Pre-Flight Checks

```bash
# 1. Build ROS 2 packages from workspace root
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
colcon build --symlink-install --packages-select custom_msgs circular_wave_sim ground_control
source install/setup.bash

# 2. Type-check & build the 100% offline Web Portal bundle
cd src/ground_control/web_portal
npx tsc --noEmit
npm run build
cd ../../..
```

### Option A — Pure Browser `MOCK` Mode (Zero ROS Required)
Ideal for UI inspection, parameter dry-runs, fault-injection demos, and CSV export testing:

```bash
cd src/ground_control/web_portal
npm run dev
```
Open **`http://127.0.0.1:5173/`** and click **`MOCK`** in the top-left switcher.

### Option B — Full `LIVE WS` Mode with Gazebo Harmonic Simulation + Overhead Camera

```bash
# Terminal 1 — Launch Gazebo + Trajectory Planner + WebSocket (:8765) + MJPEG Video (:8080)
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
source install/setup.bash
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false

# Terminal 2 — Launch GCS Web Portal (opens http://127.0.0.1:5173/ in LIVE WS mode)
cd src/ground_control/web_portal
npm run dev
```
*(For offline static serving without Vite dev server, run `npm run preview` on `http://127.0.0.1:4173/` or `python3 -m http.server 4173 --bind 127.0.0.1 --directory src/ground_control/web_portal/dist`.)*

### Option C — Standalone GCS Bridges + Physical Pluto 1.2 Hardware Stack

```bash
# Terminal 1 — Standalone Two-Lane GCS Bridges (:8765 & :8080)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch ground_control ground_control.launch.py

# Terminal 2 — GCS Web Portal -> open Config -> select "Hardware — Pluto 1.2 Offboard"
cd src/ground_control/web_portal && npm run dev

# Terminals 3..5 — Physical Pluto MSP drivers, telemetry servers & cascaded controllers
ros2 launch plutodrone plutodrone.launch.py drone1_ip_address:=192.168.1.101 drone2_ip_address:=192.168.1.102 drone3_ip_address:=192.168.1.103 drone4_ip_address:=192.168.1.104
ros2 launch plutoserver plutoserver.launch.py
ros2 launch pluto_trajectory_controller controller.launch.py
```

---

## 12. Documentation Index & Troubleshooting

- **[Swarm GCS Comprehensive Technical Specification](docs/swarm_gcs_documentation.md)** — Full requirements matrix, coordinate frame derivations, WebSocket/MJPEG wire schemas, 4-layer frontend specs, PCA mode-gate math, safety state machines, and CSV schemas.
- **[Ground Control Package Reference](src/ground_control/README.md)** — Detailed CLI flags, launch arguments, REST/WebSocket endpoints, and `web_portal` scripts.
- **[Simulation & Trajectory Reference](src/circular_wave_sim/README.md)** & **[Mathematical Deep-Dive](src/circular_wave_sim/circular_motion/OVERVIEW_FOR_REVIEW.md)**
- **[MagisV2 MSP Architecture](docs/system_architecture.md)**, **[Communication & Control](docs/drone_communication_and_control.md)**, & **[Four-Drone Hardware Setup](docs/four_drone_configuration.md)**

### Quick Troubleshooting
- **Port `5173` already in use:** Run `fuser -k 5173/tcp` before `npm run dev`.
- **`E-Stop endpoint is not yet marked publishable` banner:** Start the backend via `ros2 launch ground_control ground_control.launch.py` so `publish_allowlist` pre-registers `/swarm/emergency_stop` and `/swarm/command`.
- **Camera panel shows `MJPEG Stream Offline`:** Verify `video_server` is running via `curl http://127.0.0.1:8080/health`.
- **Drones show `LOC LOST` in `LIVE WS` mode:** Open the **`Topics`** drawer to check active odometry topic names and `Hz` rates, then select the matching profile in **`Config`**.
