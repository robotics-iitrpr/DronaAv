# Multi-Drone Swarm Ground Control Station (GCS) — Comprehensive Technical Documentation

## Table of Contents

1. [Purpose, Scope & Core Requirements](#1-purpose-scope--core-requirements)
2. [Explicit Engineering Assumptions & Design Rationale](#2-explicit-engineering-assumptions--design-rationale)
3. [Two-Lane Localhost System Architecture](#3-two-lane-localhost-system-architecture)
4. [ROS 2 Backend & Circular Wave Simulation Specifications (`src/ground_control` & `src/circular_wave_sim`)](#4-ros-2-backend--circular-wave-simulation-specifications-srcground_control--srccircular_wave_sim)
   - 4.1 [JSON Telemetry & Command WebSocket Bridge (`websocket_server.py`)](#41-json-telemetry--command-websocket-bridge-websocket_serverpy)
   - 4.2 [Single-Slot Lazy MJPEG Video Server (`video_server.py`)](#42-single-slot-lazy-mjpeg-video-server-video_serverpy)
   - 4.3 [Launch Configurations (`ground_control.launch.py` & `circular_wave_live.launch.py`)](#43-launch-configurations-ground_controllaunchpy--circular_wave_livelaunchpy)
   - 4.4 [Standalone Circular Wave Simulation Package (`src/circular_wave_sim`)](#44-standalone-circular-wave-simulation-package-srccircular_wave_sim)
5. [Frontend 4-Layer Architecture (`web_portal/`)](#5-frontend-4-layer-architecture-web_portal)
6. [Mathematical Specifications — Kinematics, KPIs & Formation Accuracy](#6-mathematical-specifications--kinematics-kpis--formation-accuracy)
7. [Pre-Flight Validation Equations & Dry-Run Assertions](#7-pre-flight-validation-equations--dry-run-assertions)
8. [Runtime Profiles, Topic Templates & JSON Field-Path Mapping](#8-runtime-profiles-topic-templates--json-field-path-mapping)
9. [Safety Engineering, Atomic Mode-Switch Controller & Concurrency Hardening](#9-safety-engineering-atomic-mode-switch-controller--concurrency-hardening)
   - 9.1 [Safety Controls & Watchdogs](#91-safety-controls--watchdogs)
   - 9.2 [Atomic Transition Controller (`Stop -> Flush -> Restart`)](#92-atomic-transition-controller-stop---flush---restart)
   - 9.3 [Armed-Drone Safety Interlock Matrix & `TransitionOverlay` Failsafe](#93-armed-drone-safety-interlock-matrix--transitionoverlay-failsafe)
   - 9.4 [Root-Cause Concurrency, Memory-Safety & Rendering Guards](#94-root-cause-concurrency-memory-safety--rendering-guards)
10. [Flight Telemetry Recorder & Post-Flight Reporting](#10-flight-telemetry-recorder--post-flight-reporting)
11. [Visual Design System & Ergonomics Specification](#11-visual-design-system--ergonomics-specification)
12. [Deployment, Verification & Troubleshooting Runbook](#12-deployment-verification--troubleshooting-runbook)
13. [Edge-Case Hardening, 6-Domain Pre-Flight Validator, Continuous Graphs & 13-Step Walkthrough](#13-edge-case-hardening-6-domain-pre-flight-validator-continuous-graphs--13-step-walkthrough)

---

## 1. Purpose, Scope & Core Requirements

### 1.1 System Objective
The Swarm Ground Control Station (GCS) provides real-time situational awareness, mathematical pre-flight validation, closed-loop telemetry diagnostics, overhead vision monitoring, emergency override authority, and post-flight accuracy reporting for an autonomous swarm of nano-quadrotors executing two distinct competition tasks:

- **Task 1 — Line Formation with Wave Effect (`line_wave`):** $N$ drones align collinearly at uniform spacing $\Delta s$ along a horizontal axis ($X$ or $Y$) and execute a phase-shifted vertical ($Z$-axis) traveling sine wave while maintaining zero horizontal drift.
- **Task 2 — Circular Formation with Wave Effect (`circle_wave`):** $N$ drones arrange equidistantly around a circle of radius $R$, orbit continuously at angular rate $\omega_{\text{rot}}$, and simultaneously execute a decoupled, phase-shifted vertical traveling sine wave at angular rate $\omega_{\text{wave}}$.

### 1.2 Mandatory Functional & Non-Functional Requirements

| Requirement ID | Category | Specification |
|---|---|---|
| **REQ-MODE-01** | Single Active Formation | Strictly **one** formation mode (`line_wave` OR `circle_wave`) executes or renders at any moment. Switching modes updates the 3D expected path, 2D projection view, formation-specific accuracy strip, and pre-flight parameter controls simultaneously. |
| **REQ-NET-01** | 100% Offline-First | Zero runtime requests to external CDNs, font servers, or cloud APIs. All JavaScript, CSS, icons, and 3D assets compile into local relative chunks inside `web_portal/dist/` so the GCS operates on an isolated drone Wi-Fi router or air-gapped Docker container. |
| **REQ-PERF-01** | Two-Lane Isolation | Raw/compressed camera frames must never traverse the JSON WebSocket telemetry queue. Telemetry/commands use `ws://127.0.0.1:8765` while overhead video uses `http://127.0.0.1:8080` at `24–30 FPS`. |
| **REQ-PERF-02** | High-Throughput Telemetry | The WebSocket bridge and frontend data plane must sustain $N = 4\text{--}10$ drones publishing odometry, setpoints, actuation, and battery telemetry at `30–50 Hz` (`150–1500+ msg/s`) without queue starvation or React DOM jank. |
| **REQ-SCALE-01** | $N = 1\text{--}10$ Scalability | Default physical fleet is $N = 4$ drones; all buffers, 3D/2D visualizers, pre-flight equations, and fleet views scale dynamically up to $N = 10$ drones (automatically switching from 4-column telemetry cards at $N \le 4$ to a compact telemetry table at $N = 5\text{--}10$). |
| **REQ-CFG-01** | Zero Hardcoded UI Topics | Zero ROS topic names or JSON message schemas may be hardcoded inside React UI components (`src/components/`). Every topic template, service name, and dot-notation JSON field path must be runtime-editable and persisted in `localStorage`. |
| **REQ-ROS-01** | Cross-Distro Python | Backend ROS 2 Python code must run unmodified on both **ROS 2 Jazzy (Ubuntu 24.04, Python 3.12)** and **ROS 2 Humble (Ubuntu 22.04, Python 3.10)**. |
| **REQ-SAFE-01** | Multi-Tier Flight Safety | Provide a single-click + keyboard-triggered **Remote E-Stop**, 2-step guarded **Global Arm/Disarm**, 2-step guarded **Per-Drone Disarm**, soft-safety **Hover / Freeze** phase hold, and `250 ms` localization loss watchdogs. |
| **REQ-SAFE-02** | Strict Zero Fake Data in Live Mode | Portal boots in `LIVE WS` mode by default; every unreceived field (odometry, target pose, battery, arm status, control out, FSM, origin lock, KPIs) renders `N/A`, target markers use dashed-circle `+` crosshair reticles plotted strictly from received ROS target poses, and switching `MOCK` ↔ `LIVE WS` performs a full buffer reset. |
| **REQ-UI-01** | Daylight Studio Theme | Strictly bright, high-contrast studio palette (`#F0F7FF` canvas, `#FFFFFF` cards, `#F6FBFF` 3D arena, zero dark-mode panels) with `tabular-nums` monospaced numeric readouts tuned for `1920x1080` screens without horizontal overflow. |

---

## 2. Explicit Engineering Assumptions & Design Rationale

To eliminate implicit behavior across simulation and physical arena setups, the system codifies the following explicit assumptions (all configurable at runtime where hardware setups vary):

### 2.1 Coordinate Frames & Attitude Conventions
1. **World Frame (ROS ENU):** Right-handed East-North-Up metric frame $(X, Y, Z_{\text{up}})$ in meters, anchored at the arena floor fiducial marker (**ArUco Tag `ID 100`** at $(0, 0, 0)$).
   - $+X$: Arena East / Forward reference axis ($\text{m}$).
   - $+Y$: Arena North / Left reference axis ($\text{m}$).
   - $+Z$: Vertical altitude above the arena floor ($\text{m}$, $Z = 0$ on floor).
2. **Heading ($\psi$):** Counter-clockwise Euler Yaw angle around $+Z$ measured from $+X$ in degrees ($[-180^\circ, +180^\circ]$ or $[0^\circ, 360^\circ)$), extracted from ROS quaternion $(q_x, q_y, q_z, q_w)$ via $\psi = \operatorname{atan2}(2(q_w q_z + q_x q_y),\, 1 - 2(q_y^2 + q_z^2))$. Where `custom_msgs/msg/SensorMsg` supplies magnetometer yaw in degrees (`0..359`), `topicAdapter.ts` also supports direct numeric yaw extraction.
3. **Three.js Frame Mapping:** Because Three.js uses $Y$-up right-handed coordinates by default, `Arena3D.tsx` applies the isometric orthogonal mapping:
   $$(X_{\text{three}},\, Y_{\text{three}},\, Z_{\text{three}}) = (X_{\text{ENU}},\, Z_{\text{ENU}},\, -Y_{\text{ENU}})$$
   preserving right-handed chirality, true metric distances, and counter-clockwise yaw rotation about $+Y_{\text{three}}$.

### 2.2 Overhead Camera & Linux V4L2 Device Ownership
1. **Single-Owner `/dev/video0` Lock:** On Linux, V4L2 allows only one process to capture raw frames from a USB camera (`/dev/video0`). We assume the ROS 2 vision localization node (`aruco_vision_localizer` / `aruco_odometry_bridge`) owns `/dev/video0` exclusively and publishes raw (`sensor_msgs/msg/Image`) and/or annotated debug (`sensor_msgs/msg/Image` or `CompressedImage`) topics into the ROS 2 graph. The GCS **never** opens `/dev/video0` directly; instead, `video_server.py` subscribes lazily to the selected ROS image topic.
2. **Ceiling Geometry:** The overhead camera is assumed mounted facing vertically downward (nadir) near $(0, 0, H_{\text{ceiling}})$ with default ceiling height $H_{\text{ceiling}} = 3.05\text{ m}$ ($10\text{ ft}$) and default horizontal field-of-view $\text{HFOV} = 80^\circ$ (editable across $40^\circ\text{--}110^\circ$; earlier prototypes used $74^\circ$).
3. **Sensor Aspect Footprint:** Earlier planar checks approximated vertical span with $0.82 \times W_{\text{vis}}/2$; the current Pre-Flight & Camera Engine computes the exact native sensor aspect ratio $\alpha = W/H$ per profile (`4:3 = 1.3333` in Gazebo `1280×960`, `16:9 = 1.7778` on physical `1280×720` USB cameras) so $Y_{\text{half}} = \frac{h_{\text{clear}}\tan(\text{HFOV}/2)}{\alpha}$.

### 2.3 Nano-Drone Physical & Power Envelope (Pluto 1.2 / MagisV2)
1. **Mass & Attitude Limits:** Vehicle mass $m \approx 0.058\text{ kg}$, operating in MagisV2 `ANGLE` stabilization mode (`1000..2000 us` PWM, max inclination $\pm 20^\circ$).
2. **Dynamic Feasibility Caps:** Analytical trajectory checks enforce conservative physical ceilings:
   - Peak horizontal speed: $v_{xy,\max} \le 1.50\text{ m/s}$
   - Peak vertical wave speed: $v_{z,\max} \le 1.00\text{ m/s}$
   - Peak total acceleration: $a_{\max} \le 3.00\text{ m/s}^2$
   - Minimum ground-effect altitude floor: $z_{\min} \ge 0.30\text{ m}$
   - Minimum 3D inter-drone separation: $d_{\text{safe}} = 0.40\text{ m}$ (editable)
3. **1S LiPo Battery Model:** Full charge $V_{\text{full}} = 4.20\text{ V}$, critical load cutoff $V_{\text{min}} = 3.35\text{ V}$, linear state-of-charge mapping $\text{SoC}\% = \operatorname{clamp}_{0..100}\!\left(\frac{V - 3.35}{4.20 - 3.35}\times 100\right)$, and nominal safe flight window $T_{\text{window}} = 450\text{ s}$ ($7.5\text{ min}$). Note: If a hardware sensor publishes decivolts (values $> 15$, e.g., `41` for `4.1 V`), `topicAdapter.ts` automatically normalizes by $0.1\times$.

### 2.4 Multi-Stack Command & Topic Heterogeneity
Inspection of the workspace branches revealed three distinct ROS 2 naming conventions across simulation and hardware stacks:
- Gazebo circular/X3 nodes use `/X3_1..N` namespaces and `geometry_msgs/msg/PoseStamped` targets.
- ArUco virtual-structure nodes use `/drone_0..N-1` namespaces, `/aruco/drone_i/odometry`, `nav_msgs/msg/Odometry` desired states, and `/swarm/set_task` (`std_msgs/msg/String`).
- Physical Pluto offboard controller nodes (`pluto_trajectory_controller`) use `/d1..d4` prefixes (`/{ns}_odom`, `/{ns}_trajectory_setpoint`, `/{ns}_drone_command`) and expose per-drone arming on **both** a `std_msgs/msg/Bool` topic and a `std_srvs/srv/SetBool` service (`/{ns}_arm`).

**Design Consequence:** Rather than assuming one fixed topic tree, the GCS implements **both** `op: "publish"` and `op: "call_service"` in `websocket_server.py` and ships three pre-configured runtime profiles (`sim_circular_x3`, `sim_aruco_line`, `hardware_pluto`) plus full custom field-path editing. Where global lifecycle topics (`/swarm/arm`, `/swarm/takeoff`, `/swarm/align`, `/swarm/start_wave`, `/swarm/hover_freeze`, `/swarm/land`, `/swarm/emergency_stop`) are not yet subscribed to by a downstream node, `ground_control.launch.py` pre-declares their `topic:type` pairs in `publish_allowlist` so the WebSocket bridge binds publishers cleanly regardless of node startup order.

---

## 3. Two-Lane Localhost System Architecture

```text
   [Overhead USB Camera /dev/video0  OR  Gazebo Virtual Overhead Camera]
                                     |
                                     v
                  [Vision Localization / Odometry Node]
                     |                             |
       (30-50 Hz Pose, Odometry,         (Raw & ArUco Annotated
        FSM, Battery, RC Topics)          Image / CompressedImage)
                     |                             |
                     v                             v
   +-----------------------------------+  +----------------------------------+
   | LANE 1: websocket_server.py       |  | LANE 2: video_server.py          |
   | ws://127.0.0.1:8765               |  | http://127.0.0.1:8080            |
   | - Bounded 512-cb/tick ROS drain   |  | - ThreadingHTTPServer            |
   | - Skips Image/CompressedImage     |  | - Single-slot overwrite buffer   |
   | - Tags is_image: true in directory|  | - Lazy subscribe (0% idle CPU)   |
   | - Allowlisted publish & services  |  | - Zero-reencode JPEG passthrough |
   +-----------------+-----------------+  +----------------+-----------------+
                     |                                     |
                     | JSON Envelopes                      | 24-30 FPS MJPEG
                     +------------------+------------------+
                                        |
                                        v
            +-------------------------------------------------------+
            | GCS Web Portal (Vite + React 18 + TS + Three.js)      |
            |                                                       |
            |  [wsClient / mockSimulator] ---> [topicAdapter]       |
            |                                        |              |
            |                                        v              |
            |                         [telemetryBuffer (30-50 Hz)]  |
            |                            /                   \      |
            |         60 FPS Direct Ref /                     \ 10 Hz Throttled
            |         Reads (Zero GC)  v                       v    |
            |      [Arena3D / Line2D / Circle2D]       [Zustand swarmStore]
            |                                                  |    |
            |                                                  v    |
            |                                     [React Cards, KPIs, Modals]
            +-------------------------------------------------------+
```

### Why Two Localhost Lanes?
A single `960x540` RGB camera frame is $\sim 1.55\text{ MB}$ raw (`>2 MB` if serialized as a JSON integer array). Multiplexing 24–30 FPS video inside a single-threaded JSON WebSocket server stalls JSON serialization, saturates browser `JSON.parse`, and delays time-critical `REMOTE E-STOP` commands. Isolating video onto a dedicated HTTP `multipart/x-mixed-replace` MJPEG server (`video_server.py`) lets the browser decode JPEG frames natively in its C++ image pipeline off the JavaScript main thread while keeping WebSocket command latency below `5 ms`.

---

## 4. ROS 2 Backend & Circular Wave Simulation Specifications (`src/ground_control` & `src/circular_wave_sim`)

### 4.1 JSON Telemetry & Command WebSocket Bridge (`websocket_server.py`)
- **Node Name:** `ground_control_websocket_server`
- **Bind Host & Cross-Version Origin Security:** Binds strictly to `127.0.0.1:<port>` (default `8765`). Passes `origins=None` to `websockets.serve(...)` and validates the HTTP `Origin` header explicitly inside `_handle_client` against `^https?://(localhost|127\.0\.0\.1)(:\d+)?$` (supporting `Origin: None` for CLI clients), ensuring seamless compatibility across `websockets 10.4` (Ubuntu/ROS apt packages) through `websockets 13+`.
- **Non-Shadowing `rclpy` State & Executor:** Stores graph caches in `self._discovered_topics` and `self._discovered_services` (avoiding collision with internal `rclpy.node.Node._services` lists) and drives callbacks via a persistent `SingleThreadedExecutor`.
- **ROS Parameters:**
  - `port` (`int`, default `8765`): Localhost TCP port (`1..65535`).
  - `publish_allowlist` (`string`, default `""`): Comma-separated topic names or `topic_name:pkg/msg/Type` pairs (e.g., `/swarm/emergency_stop:std_msgs/msg/Empty`). Supports `*` only if explicitly enabled.
  - `service_allowlist` (`string`, default `""`): Comma-separated service names or `service_name:pkg/srv/Type` pairs (e.g., `/d1_arm:std_srvs/srv/SetBool`).
- **High-Throughput Spin Architecture:**
  - Replaces legacy `spin_once + sleep(0.01)` (`100 msg/s` cap) with a bounded callback-drain loop (`MAX_DRAIN_PER_TICK = 512` — expanded from initial `256`, `IDLE_SPIN_SLEEP_SEC = 0.002`), yielding when idle and immediately continuing via `asyncio.sleep(0)` under burst load (theoretical ceiling $>100{,}000\text{ callbacks/s}$).
  - Outbound `asyncio.Queue(maxsize=2048)` drops the **oldest** queued telemetry frame if a slow client ever falls behind, guaranteeing fresh real-time state.
  - Skips ROS subscriptions when `self._ws_clients` is empty in `_on_ros_message` (zero JSON serialization cost when no browser tab is open).
- **Topic Filtering Rules:**
  - Never subscribes to `/rosout`, `/parameter_events`, `sensor_msgs/msg/Image`, or `sensor_msgs/msg/CompressedImage`.
  - Still includes discovered image topics inside `op: "topics"` with `"is_image": true` so the web UI automatically populates its camera topic selector.

#### WebSocket JSON Wire Protocol

**Server $\to$ Client:**
```json
// 1. Topic & Service Directory (sent on connect and whenever ROS graph changes)
{
  "op": "topics",
  "topics": [
    { "name": "/X3_1/odometry", "type": "nav_msgs/msg/Odometry", "publishable": false, "is_image": false },
    { "name": "/overhead_camera/aruco_debug", "type": "sensor_msgs/msg/Image", "publishable": false, "is_image": true },
    { "name": "/swarm/emergency_stop", "type": "std_msgs/msg/Empty", "publishable": true, "is_image": false }
  ],
  "services": [
    { "name": "/d1_arm", "type": "std_srvs/srv/SetBool", "callable": true }
  ]
}

// 2. Live ROS Telemetry Message
{
  "op": "message",
  "topic": "/X3_1/odometry",
  "type": "nav_msgs/msg/Odometry",
  "msg": { "pose": { "pose": { "position": { "x": 0.0, "y": -0.97, "z": 1.05 } } } }
}

// 3. Command / Service Acknowledgments & Errors
{ "op": "publish_result", "ok": true, "topic": "/swarm/emergency_stop", "id": "cmd_1" }
{ "op": "service_result", "ok": true, "service": "/d1_arm", "result": { "success": true, "message": "Armed" }, "id": "cmd_2" }
{ "op": "error", "topic": "/unlisted", "error": "Topic is not in the publish allowlist...", "id": "cmd_3" }
```

**Client $\to$ Server:**
```json
// Publish ROS 2 Topic Message
{ "op": "publish", "id": "cmd_1", "topic": "/swarm/emergency_stop", "type": "std_msgs/msg/Empty", "msg": {} }

// Invoke ROS 2 Service
{ "op": "call_service", "id": "cmd_2", "service": "/d1_arm", "type": "std_srvs/srv/SetBool", "request": { "data": true } }

// Force Immediate Graph Refresh
{ "op": "refresh_topics" }
```

### 4.2 Single-Slot Lazy MJPEG Video Server (`video_server.py`)
- **Node Name:** `ground_control_video_server`
- **ROS Parameters:**
  - `port` (`int`, default `8080`)
  - `default_fps` (`int`, default `24`, clamped strictly to `[5, 30]`)
  - `default_width` (`int`, default `960`; `0` = native unresized)
  - `default_quality` (`int`, default `75`, clamped `[1, 100]`)
- **Key Engineering Mechanisms:**
  1. **Single-Slot Overwrite Buffer (`_TopicStreamSlot`):** Stores only `latest_msg` and monotonic `frame_seq` guarded by `threading.Condition`. ROS callbacks overwrite `latest_msg` in $O(1)$ without encoding and wake waiting HTTP stream threads. Zero stale frames ever accumulate.
  2. **Shared Per-Frame Encode Cache:** Caches `(frame_seq, width, quality) -> jpeg_bytes` on the slot so multiple simultaneous viewers on the same topic never duplicate JPEG encoding.
  3. **Lazy ROS Subscription:** Calls `create_subscription(..., qos_profile_sensor_data)` when `viewer_count` transitions `0 -> 1` and `destroy_subscription(...)` in the HTTP handler's `finally` block when `viewer_count` returns to `0`.
  4. **Zero-Reencode Fast Path:** For `sensor_msgs/msg/CompressedImage` with JPEG data (`format` containing `jpeg`/`jpg` or `\xff\xd8` SOI magic bytes), parses JPEG SOF header dimensions in pure Python without pixel decoding and forwards raw `msg.data` bytes directly whenever no resize is needed.
  5. **Broad Raw `Image` Encoding Support:** Converts `bgr8`, `rgb8`, `mono8`, `8UC1`, `8UC3`, `8UC4`, `bgra8`, `rgba8`, and `mono16`/`16UC1` via `cv_bridge` with a pure NumPy/OpenCV fallback (accounting for row padding `msg.step`).

### 4.3 Launch Configurations (`ground_control.launch.py` & `circular_wave_live.launch.py`)
- **`ground_control.launch.py`:** Starts `websocket_server` and `video_server` standalone with pre-configured `publish_allowlist` entries for `/swarm/*` lifecycle commands, `/d1_arm..d10_arm`, `/drone_0..9/enable`, `/X3_1..10/arm`, and `service_allowlist` entries for `/d1_arm..d10_arm:std_srvs/srv/SetBool`.
- **`circular_wave_live.launch.py`:** Unified single-command launcher (provided in `src/circular_wave_sim/launch/circular_wave_live.launch.py` and mirrored in `src/ground_control/launch/circular_wave_live.launch.py`) that spawns Gazebo Harmonic (`x3_sim.launch.py`), `circular_wave_generator`, `pluto_cascaded_rc_controller`, `px4_rpyt_bridge`, `websocket_server`, and `video_server` inside a single ROS 2 DDS discovery session.

### 4.4 Standalone Resilient Circular Wave Simulation Package (`src/circular_wave_sim`)
To integrate the fault-tolerant Circular Wave simulation stack cleanly onto `feat/swarm-gcs` without git path or `colcon` package-name collisions against other branches, the complete Gazebo X3 simulation, pure-Python geometry/fault modules, and trajectory control suite is packaged inside `src/circular_wave_sim/` (`ament_cmake` package `circular_wave_sim`):
- **Modular Pure-Python Architecture (`ring_geometry.py` & `fault_monitor.py`, zero `rclpy` imports):**
  - `ring_geometry.py` implements dynamic collision-safe ring scaling (`N=4 -> 0.80 m`, `N=3 -> 0.65 m`, `N=2 -> 0.50 m`, `N=1 -> 0.00 m` centroid hover, `N>=5 -> max(0.80, ...)`), `10 ft` (`3.05 m`) camera frustum bounds (`compute_max_camera_fov_radius`), branch-cut safe `wrap_angle_pi`, circular-mean minimum-displacement CCW cyclic slot assignment (`solve_minimum_displacement_slots` — zero path crossings; `270°` anchored at `0°` shift when `90°` is evicted), minimum-jerk quintic splines, C1 velocity-continuous cubic Hermite splines (`LevelZSpline`, `PolarReconfigSpline`), and exact analytical polar + product-rule wave feedforward derivatives.
  - `fault_monitor.py` implements the deterministic `50 Hz` `SwarmFaultMonitor` tracking `ACTIVE`, `SUSPECT`, and `EVICTED` drones across four triggers (`odom_timeout > 0.25 s`, `tracking_error > 0.40 m`, ArUco Z-spike-protected `0.30 s` `grounded_floor` persistence, and manual `KILL_DRONE` / disarm), `0.50 s` recovery hysteresis (`< 0.25 m` error), `< 0.45 m` rear-end collision guard, and `1.50 s` rolling correlated multi-drone drop guard (`GLOBAL_FAILSAFE`).
- **Self-Healing `circular_wave_generator` (`circular_motion/circular_structure_generator.py`, alongside verbatim backup `circular_structure_generator_baseline.py`):**
  - Executes the sequential **`3.0 s` `FAULT_FLY_GRACE` + `3.0 s` `FAULT_HOVER_WAIT` (with `0.70 s` constant-$\alpha$ braking) $\to$ `KILL_AND_CLEAR` (immediate setpoint halt for evicted drone + `1.20..5.00 s` floor-clearance hold) $\to$ `LEVEL_Z` (`1.80 s` flat $z_{\text{base}}$ alignment) $\to$ `RECONFIG_XY` (`2.80 s` non-crossing polar shrink) $\to$ `CIRCULAR_WAVE` (`N-1` wave resync) / `DEGRADED_HOVER` (`N=1` permanent centroid hover)** FSM, while retaining live `/swarm/set_task` switching into Task 1 `LINE_WAVE`.
  - Exposes the lean JSON contract on `/swarm/command` (`KILL_DRONE`, `CANCEL_FAULT`, `LAND_ALL`, `ESTOP`) and `/swarm/state` (`10 Hz` JSON snapshot + immediate transition/ACK push embedding `active_drones`, `evicted_drones`, `formation`, `fault`, `drones`, `last_cmd_ack`, and the last 20 `recent_events`).
- **True Gazebo Eviction & Rotor Cutoff (`x3_swarm_gazebo_controller.py`):** Subscribes to `/swarm/state` and `/swarm/command`; upon eviction or `KILL_DRONE`, immediately clears cached setpoints and cuts `/X3_i/enable = False` without publishing `Twist` (or commands `-1.5 m/s` rapid descent until $z < 0.15\text{ m}$ if `/enable` is unbridged), physically dropping the killed quadrotor out of the shrinking flight plane while excluding it from active APF repulsion.
- **`aruco_odometry_bridge` & `preflight_circular_wave_validator`:** Centered `10 ft` (`80°` HFOV) ArUco `solvePnPGeneric` + LM localizer plus `/swarm/mock_fault` (`drop_odom`, `freeze_pose`, `recover`) offline harness, and multi-ring (`N = 4, 3, 2` + polar shrink `4 -> 3 -> 2`) pre-flight verifier.

---

## 5. Frontend 4-Layer Architecture (`web_portal/`)

```text
web_portal/src/
├── types/
│   ├── swarm.ts                # Strict TypeScript wire & domain interfaces (zero `any`)
│   ├── validator.ts            # 6-domain Pre-Flight Validator & Motor Bench schemas
│   └── tour.ts                 # Multi-track OnboardingTour configuration & spotlight rects
├── config/                     # LAYER 1: Single Source of Truth
│   ├── constants.ts            # Studio palette, 10-drone colors, safety & Pluto limits
│   ├── profiles.ts             # Built-in presets (Gazebo X3, ArUco, Pluto HW, Custom)
│   ├── topicConfig.ts          # Template resolver, dot-path extractor, localStorage I/O
│   ├── validatorConfig.ts      # Check importance, POSSIBLE_CAUSE_CATALOG, Primus V5 M5-M8
│   └── tourConfig.ts           # 13-step cockpit tour storyboard + validator/config tracks
├── utils/
│   └── format.ts               # fmtNum(): strict 'NA' for null/NaN vs genuine '0.00'
├── services/                   # LAYER 2: I/O, Simulation & Persistence
│   ├── wsClient.ts             # Socket-identity guarded WS client, initial-sync barrier & ACK map
│   ├── topicAdapter.ts         # Maps raw ROS JSON -> telemetryBuffer via fieldPaths
│   ├── mockSimulator.ts        # 30 Hz Line/Circular sim + Branch B/C, Solo Land, Speed scaling
│   └── flightRecorder.ts       # 10 Hz flight logger (44-col CSV, 19-col window CSV, JSON events)
├── store/                      # LAYER 3: Decoupled High/Low-Rate State, Transition FSM & Math
│   ├── telemetryBuffer.ts      # Nullable-guarded 30-50 Hz poses, 140-pt trails, 360-pt Z(t) & 300-pt 30s rings
│   ├── analytics.ts            # Drift, mode-aware 2D XY / 3D pairwise d_ij, PCA gate & dry-run
│   ├── validatorEngine.ts      # TopBar 3-color gate, client 2D/FOV algo validation & enrichment
│   └── swarmStore.ts           # 10 Hz Zustand store, Start Swarm 3.5s watchdog & Atomic Transition
└── components/                 # LAYER 4: Pure Presentation (ZERO hardcoded ROS topics)
    ├── layout/                 # AppShell, TopCommandBar, MissionControlStrip, TransitionOverlay
    ├── visualization/          # VizStage, Arena3D (R3F), Line2DView, Circle2DView
    ├── camera/                 # CameraPanel (Fit / 1:1 Native + 80% FOV + Mock ArUco Canvas)
    ├── safety/                 # SwarmHealthPanel (2D XY / 3D badge), EventConsole, ArmedDroneGuardModal
    ├── fleet/                  # DroneFleetSection (Adaptive Cards <=4 / Table 5..10 + Land/Kill)
    ├── preflight/              # PreFlightValidatorModal, ContinuousTelemetryGraphModal, PipelineHealthStrip, MotorTestWorkbench, TagVerificationCard, PreFlightOverrideModal
    ├── drawers/                # ConfigMapperDrawer (7 sections), AllTopicsInspectorDrawer, PostFlightSummaryModal
    └── tour/                   # OnboardingTour (evenodd frosted cutouts, 500ms scroll, Quick-Jump)
```

### Three-Tier Real-Time Rendering Pipeline
1. **Ingestion (`30–50 Hz` per drone):** `wsClient.ts` (or `mockSimulator.ts`) feeds packets through `topicAdapter.ts` directly into `telemetryBuffer.ts` (`Float32Array` ring buffers and plain mutable objects — zero React state allocations).
2. **Canvas Visualization (`60 FPS`):** `Arena3D.tsx` (`useFrame`), `Line2DView.tsx` (`requestAnimationFrame`), and `Circle2DView.tsx` (`requestAnimationFrame`) read `telemetryBuffer` directly and mutate `THREE.BufferAttribute` / 2D canvas contexts in place.
3. **DOM Telemetry & Safety (`10 Hz`):** A `100 ms` interval in `swarmStore.ts` computes fleet snapshots, KPIs, edge-triggered fault alerts, and pre-flight status for React cards, badges, and tables.

---

## 6. Mathematical Specifications — Kinematics, KPIs & Formation Accuracy

### 6.1 Expected Formation Trajectories

For drone index $i \in \{0, 1, \dots, N-1\}$ with angular wave rate $\omega_{\text{wave}} = \frac{2\pi}{T_{\text{wave}}}$:

- **Task 1 — Line Formation with Wave Effect (`line_wave`):**
  $$s_i = \left(i - \frac{N - 1}{2}\right)\Delta s, \qquad z_i^*(t) = z_{\text{base}} + A \sin\!\left(\omega_{\text{wave}} t - \frac{2\pi i}{N}\right)$$
  $$(x_i^*, y_i^*) = \begin{cases} (0,\, s_i) & \text{if Line Axis} = Y \\ (s_i,\, 0) & \text{if Line Axis} = X \end{cases}, \qquad \psi_i^* = 0^\circ$$

- **Task 2 — Circular Formation with Wave Effect (`circle_wave`):**
  With orbital rate $\omega_{\text{rot}} = \frac{2\pi}{T_{\text{rot}}}$ and orbital angle $\theta_i(t) = \frac{2\pi i}{N} + \omega_{\text{rot}} t$:
  $$x_i^*(t) = R \cos\theta_i(t), \qquad y_i^*(t) = R \sin\theta_i(t), \qquad z_i^*(t) = z_{\text{base}} + A \sin\!\left(\omega_{\text{wave}} t + \frac{2\pi i}{N}\right)$$
  $$\psi_i^*(t) = \left(\theta_i(t) + \frac{\pi}{2}\right) \bmod 2\pi \quad \text{(CCW tangential heading)}$$

### 6.2 Fleet Tracking & Safety KPIs

- **Per-Drone Drift Vector & 3D Scalar Error:**
  $$\Delta \mathbf{p}_i = (x_i - x_i^*,\, y_i - y_i^*,\, z_i - z_i^*), \qquad \|\mathbf{e}_i\|_2 = \sqrt{\Delta x_i^2 + \Delta y_i^2 + \Delta z_i^2}$$
  Severity color thresholds: **Emerald** ($< 5.0\text{ cm}$), **Amber** ($5.0\text{--}15.0\text{ cm}$), **Coral Red** ($> 15.0\text{ cm}$).
- **Fleet RMS Formation Error:**
  $$E_{\text{RMS}} = \sqrt{\frac{1}{N}\sum_{i=0}^{N-1} \|\mathbf{e}_i\|_2^2}$$
- **Minimum Pairwise Separation ($d_{\min}$, Mode-Aware `2D XY` vs. `3D`):**
  $$d_{\min}^{\text{line}} = \min_{0 \le i < j < N} \|\mathbf{p}_i - \mathbf{p}_j\|_2 \quad (\text{Line Wave: 3D}), \qquad d_{\min}^{\text{circle}} = \min_{0 \le i < j < N} \sqrt{(x_i - x_j)^2 + (y_i - y_j)^2} \quad (\text{Circular Wave: 2D XY})$$
  `SwarmHealthPanel` renders a live **`2D XY`** (Circular) or **`3D`** (Line) pill beside `Min Separation`, excluding drones in `confirmed_grounded_drones`. Any pair with $d_{ij} < d_{\text{safe}}$ (`0.40 m` default) triggers a pulsing Coral-Red 3D/2D warning beam (`OBSTACLE_HOLD` adds vertical hazard cylinders in Circular mode) and logs a `Proximity Violation` alert.

### 6.3 Mode-Specific Formation Accuracy Metrics

- **When `Task 1: Line Wave` is Active:**
  - **Collinearity Error:** $\max_i |\text{lateral\_coord}_i - \text{lateral\_coord}_i^*|$ perpendicular to the active line axis.
  - **Inter-Drone Spacing Error:** Sorting drones along the line axis $u_{(0)} \le u_{(1)} \le \dots \le u_{(N-1)}$, $\max_{1 \le k < N} |(u_{(k)} - u_{(k-1)}) - \Delta s|$.
  - **Per-Drone Vertical Wave Error:** Signed $\Delta z_i = z_i - z_i^*$ rendered as individual mini-bars.
- **When `Task 2: Circular Wave` is Active:**
  - **Mean & Max Radial Error:** $\frac{1}{N}\sum_i |\sqrt{x_i^2 + y_i^2} - R|$ and $\max_i |\sqrt{x_i^2 + y_i^2} - R|$.
  - **Angular Spacing Error:** Sorting polar angles $\alpha_{(0)} \le \dots \le \alpha_{(N-1)} \in [0, 2\pi)$, $\max_k \left|\Delta \alpha_{(k)}^\circ - \frac{360^\circ}{N}\right|$.
  - **Wave Phase Sync Percentage:** $\operatorname{clamp}_{0..100}\!\left(1 - \frac{\frac{1}{N}\sum_i |z_i - z_i^*|}{\max(0.06,\, A)}\right) \times 100\%$.

### 6.4 Overhead Frustum Mean-Altitude Cross-Section & PCA Mode-Availability Gating

1. **Formation Mean-Altitude Frustum Slice (`Arena3D.tsx` & `Circle2DView.tsx`):**
   While pre-flight validation conservatively checks worst-case FOV clearance at the wave crest $z_{\text{crest}} = z_{\text{base}} + A$, rendering the 3D/2D camera FOV cross-section rectangle at $z_{\text{crest}}$ visually floats the square above the swarm. Instead, `telemetryBuffer.computeMeanFormationZ` computes the live formation mean altitude $\bar{z} = \frac{1}{K}\sum_{k=1}^K z_k^*$ (which equals $z_{\text{base}}$ identically across balanced traveling waves $\sum_{k=0}^{N-1}\sin(\omega t - 2\pi k/N) = 0$) and slices the overhead pyramid at $z = \bar{z}$:
   $$\text{halfX}(\bar{z}) = (H_{\text{ceiling}} - \bar{z})\tan\!\left(\frac{\text{HFOV}}{2}\right), \qquad \text{halfY}(\bar{z}) = 0.82\,\text{halfX}(\bar{z})$$
   anchoring all four rectangle vertices directly onto the pyramid edges right through the swarm's vertical center.

2. **Rotation-Invariant 2D PCA Mode-Availability Detector (`analytics.ts`):**
   In `LIVE WS` mode, `evaluateSwarmTelemetry` prevents rendering circular telemetry as a "broken circle" in Line Wave (or collinear telemetry in Circular Wave) by combining `/swarm/state` mode tags (`LINE_*` / `ALIGN_LINE` vs. `CIRCULAR_*` / `ALIGN_CIRCLE`) with the 2D horizontal covariance eigenvalues $\lambda_{\max} \ge \lambda_{\min} \ge 0$ of received $(x_i^*, y_i^*)$ setpoints:
   $$d_{\perp,\text{RMS}} = \sqrt{\lambda_{\min}}$$
   Any collinear line along any azimuth has $d_{\perp,\text{RMS}} = 0$, whereas a circular orbit of radius $R$ has $d_{\perp,\text{RMS}} = R/\sqrt{2} \gg 0.11\text{ m}$. Whenever `sourceMode === 'live'` and the selected UI mode is disconnected, unstreamed, or incompatible with the active ROS stream, `kpis.modeAvailable` becomes `false`, suppressing 3D/2D drone/curve primitives, displaying an explicit **`Not Available (N/A)`** studio card, and setting mode KPIs to `N/A`.

---

## 7. Pre-Flight Validation Equations & Dry-Run Assertions

Before arming, `runPreFlightValidation` (`src/store/analytics.ts`) evaluates **five automated assertions** (`PASS` / `WARN` / `FAIL`) live as the operator edits parameters:

1. **Pairwise 3D Separation Across Full Cycle:**
   Evaluates analytical setpoints across $120$ uniform phase steps over $T_{\text{cycle}} = \max(T_{\text{wave}}, T_{\text{rot}})$:
   - `FAIL` if $\min_{t, i<j} d_{ij}(t) < d_{\text{safe}}$
   - `WARN` if $d_{\text{safe}} \le \min d_{ij}(t) < 1.15\,d_{\text{safe}}$
   - `PASS` otherwise.
   Includes auto-computed minimum safe circular radius helper:
   $$R_{\min}(N) = \max\!\left(0.80,\; \frac{N \cdot \max(0.45,\, 1.12\,d_{\text{safe}})}{2\pi},\; \frac{1.15\,d_{\text{safe}}}{2\sin(\pi / N)}\right)$$

2. **10 ft Overhead Camera FOV Coverage at Wave Crest:**
   At wave crest $z_{\text{crest}} = z_{\text{base}} + A$, vertical clearance to the overhead lens is $h = H_{\text{ceiling}} - z_{\text{crest}}$ and visible horizontal span is:
   $$W_{\text{vis}} = 2\,h\,\tan\!\left(\frac{\text{HFOV}}{2}\right), \qquad W_{\text{eff}} = \begin{cases} W_{\text{vis}} & \text{(Line Wave)} \\ 0.82\,W_{\text{vis}} & \text{(Circular Wave)} \end{cases}$$
   Compares formation span ($L = (N-1)\Delta s$ for Line; $2R$ for Circle) against $W_{\text{eff}}$ (`FAIL` if $z_{\text{crest}} \ge H_{\text{ceiling}} - 0.20\text{ m}$ or $\text{span} > W_{\text{eff}}$; `WARN` if $> 0.88\,W_{\text{eff}}$).

3. **Geofence & Ground-Effect Floor Clearance:**
   Verifies wave trough $z_{\text{base}} - A \ge z_{\min}$ (`0.30 m`), wave crest $z_{\text{base}} + A \le Z_{\max}$, and horizontal extent within $[-X_{\max}, +X_{\max}] \times [-Y_{\max}, +Y_{\max}]$.

4. **Nano-Drone Velocity & Acceleration Feasibility:**
   $$v_{xy,\text{peak}} = \begin{cases} 0 & \text{Line} \\ \omega_{\text{rot}} R & \text{Circle} \end{cases}, \qquad v_{z,\text{peak}} = \omega_{\text{wave}} A, \qquad a_{\text{peak}} = \sqrt{(\omega_{\text{rot}}^2 R)^2 + (\omega_{\text{wave}}^2 A)^2}$$
   Flags `FAIL` if $v_{xy,\text{peak}} > 1.5\text{ m/s}$, $v_{z,\text{peak}} > 1.0\text{ m/s}$, or $a_{\text{peak}} > 3.0\text{ m/s}^2$ (`WARN` above $80\%$ of any cap).

5. **Live System & Safety Readiness Gate:**
   In `LIVE WS` mode, verifies: (a) WebSocket connected, (b) E-Stop topic allowlisted, (c) fresh odometry ($< 250\text{ ms}$) on all $N$ configured drones, (d) battery $\ge 15\%$ on all drones, and (e) `video_server` `/health` responding (`WARN` if video is offline while telemetry/E-Stop are healthy; `FAIL` if WS, E-Stop, odometry, or battery fails).

---

## 8. Runtime Profiles, Topic Templates & JSON Field-Path Mapping

### 8.1 Built-In Preset Profiles (`src/config/profiles.ts`)

| Setting | `sim_circular_x3` (Default) | `sim_aruco_line` | `hardware_pluto` |
|---|---|---|---|
| **Namespaces ($N=4$)** | `X3_1`, `X3_2`, `X3_3`, `X3_4` | `drone_0`, `drone_1`, `drone_2`, `drone_3` | `d1`, `d2`, `d3`, `d4` |
| **Odometry Template** | `/{ns}/odometry` | `/aruco/{ns}/odometry` | `/{ns}_odom` |
| **Target Setpoint** | `/{ns}/target_pose` (`PoseStamped`) | `/{ns}/desired_state` (`Odometry`) | `/{ns}_trajectory_setpoint` (`Odometry`) |
| **Velocity Feedback** | `/{ns}/cmd_vel` | `/{ns}/pluto_cmd` | `/{ns}/cmd_vel` |
| **RC PWM Feedback** | `/{ns}/magis_rc` | `/{ns}/magis_rc` | `/{ns}_drone_command` (`PlutoMsg`) |
| **Battery / Sensor** | `/{ns}/battery_v` | `/{ns}/battery_v` | `/{ns}_sensor_data` (`battery` field) |
| **Per-Drone Arm/Disarm** | Topic `/{ns}/arm` (`Bool`) | Topic `/{ns}/enable` (`Bool`) | Service `/{ns}_arm` (`SetBool`) |
| **Start / Land Commands** | `/swarm/reset` & `/swarm/land` (`Empty`) | `/swarm/start_wave` & `/swarm/land` (`Empty`) | `/swarm/start_wave` & `/swarm/land` (`Empty`) |
| **FSM Status Topic** | `/swarm/state` | `/swarm/status_text` | `/swarm/state` |
| **Default Camera** | `/overhead_camera/image` | `/overhead_camera/aruco_debug` | `/overhead_camera/aruco_debug` |

### 8.2 Template Placeholders & Dot-Notation Extractors
- **Topic Template Variables:** `{ns}` expands to the drone's configured namespace (`X3_1`, `drone_0`, `d1`), `{index}` expands to `0..N-1`, and `{id1}` expands to `1..N`.
- **Dot-Notation JSON Field Extractors:** `extractByFieldPath(msg, path)` traverses nested objects and arrays without `eval` (e.g., `pose.pose.position.x`, `pose.position.x`, `data.0`, `rc_throttle`, `battery`), allowing instant adaptation to custom ROS 2 messages from the **Config** drawer.

---

## 9. Safety Engineering, Atomic Mode-Switch Controller & Concurrency Hardening

### 9.1 Safety Controls & Watchdogs

1. **Remote E-Stop (`REMOTE E-STOP` button + `Alt+Shift+X`):**
   - Single-click immediate dispatch to the configured `estop` endpoint (default `/swarm/emergency_stop`, `std_msgs/msg/Empty`) — **never** blocked behind any confirmation modal or transition lock.
   - Displays a top-level confirmation banner upon receiving `publish_result` ACK (including a one-click **`Restart Sim / Reset Session`** recovery button) or a high-contrast error banner if disconnected or un-allowlisted.
   - Keyboard shortcut uses `Alt+Shift+X` so typing inside parameter inputs or search boxes can never accidentally trigger motor kill.
2. **2-Step Guarded Arming & Per-Drone Disarm:**
   - Global `ARM SWARM` / `DISARM` requires a second confirmation click within `3.0 s`.
   - Every drone card/table row includes an individual `Disarm` override requiring a second confirmation click (`Confirm Kill?`) within `2.8 s`.
3. **Hover / Freeze Soft-Safety Hold:**
   - Freezes orbital and wave phase progression smoothly in-place so drones hold their current 3D stations separated horizontally and vertically without descending into mutual prop-wash.
4. **`250 ms` Localization Staleness Watchdog:**
   - Any drone without an odometry update for $> 250\text{ ms}$ transitions immediately to `LOC LOST`: its 3D quadrotor marker dims to `28%` opacity with a pulsing `LOC LOST` label, its fleet card badge turns Coral Red, and an edge-triggered `Localization Timeout` alert is logged once (followed by `Localization Restored` upon recovery).
5. **Mock Mode Fault Injectors (Offline Demo & QA):**
   - **Inject Drift Spike:** Applies a `~25 cm` 3D disturbance gust on Drone 2 for `5.5 s`.
   - **Trigger Proximity Breach:** Brings Drone 1 and Drone 2 within `~0.24 m` ($< 0.40\text{ m}$ $d_{\text{safe}}$) for `5.5 s`, activating the 3D/2D flashing coral separation beam.
   - **Simulate Loc Loss:** Suppresses odometry on the last drone (`Drone N`) for `5.0 s`, demonstrating the `250 ms` watchdog and overhead camera `DROPOUT` indicator.

### 9.2 Atomic Transition Controller (`Stop -> Flush -> Restart`)

All mode switches (`Task 1: Line Wave` $\leftrightarrow$ `Task 2: Circular Wave`), transport switches (`LIVE WS` $\leftrightarrow$ `MOCK`), and manual session resets (`Restart Sim / Reset Session`) route through `interceptOrRunTransition` and `runAtomicTransition` inside `swarmStore.ts`. While `transitionState.active === true`, duplicate/rapid clicks are rejected at both the store entry guard and UI `disabled` / `pointer-events-auto` backdrop layers.

```text
  [Operator Clicks Mode Switch / Source Switch / Restart Session]
                                 |
                                 v
        +-------------------------------------------------+
        | Is transitionState.active OR safetyGuard.open?  |--- YES ---> [Ignore Duplicate Click]
        +------------------------+------------------------+
                                 | NO
                                 v
        +-------------------------------------------------+
        | sourceMode == 'live' AND any drone ARMED?       |
        +-----------+-------------------------+-----------+
                    | YES                     | NO (Mock or Disarmed)
                    v                         |
   +----------------------------------+       |
   | ArmedDroneGuardModal Opens       |       |
   | "Warning: Drones Are ARMED"      |       |
   +-----+----------------------+-----+       |
  Cancel |                      | Confirm E-Stop & Switch
  (Esc)  v                      v             |
  [Abort: Zero Disruption]   (confirmed=true) |
                                \             /
                                 v           v
   =====================================================================
   TransitionOverlay Active (Full-Screen Blur + Red "Please wait..." Card)
   =====================================================================
   STEP 1: STOPPING (~340 ms)
     - Mock outgoing : mockSimulator.executeMockCommand('estop') + stop()
     - Live outgoing : dispatch allowlisted /swarm/emergency_stop (750 ms cap);
                       close & detach wsClient if leaving Live or restarting
                                 |
                                 v
   STEP 2: FLUSHING (~340 ms, ingestSuspended = true)
     - Clear alertLatch sets, flight timer anchor & transient banners
     - telemetryBuffer.resetAllForCleanSession(drones): wipes actual/target
       poses, 140-pt Float32Array trail rings, 360-pt Z(t) history & rates
                                 |
                                 v
   STEP 3: RESTARTING (settle to >=1.70 s, hard failsafe <=3.9 s)
     - Mock incoming : mockSimulator.resetForCleanRestart(nextMode) + start()
     - Live incoming : wsClient.start() + waitForInitialSync(950 ms);
                       publish /swarm/set_task ({data: nextMode}) + /swarm/reset
                                 |
                                 v
             [Fade Out TransitionOverlay -> IDLE (Controls Unlocked)]
```

### 9.3 Armed-Drone Safety Interlock Matrix & `TransitionOverlay` Failsafe

| Current Source | Fleet Armed State | User Action | Safety Modal Triggered? | E-Stop Dispatched? | Blurred Wait Loader? |
|---|---|---|---|---|---|
| `LIVE WS` | $\ge 1$ Drone `ARMED` | Switch `Line Wave` $\leftrightarrow$ `Circular Wave` | **YES** (`ArmedDroneGuardModal`) | Only after `Confirm E-Stop & Switch` | **YES** (`1.7 s` settle) |
| `LIVE WS` | $\ge 1$ Drone `ARMED` | Switch `LIVE WS` $\to$ `MOCK` | **YES** (`ArmedDroneGuardModal`) | Only after `Confirm E-Stop & Switch` | **YES** (`1.7 s` settle) |
| `LIVE WS` | $\ge 1$ Drone `ARMED` | Click `Restart Sim / Reset Session` | **YES** (`ArmedDroneGuardModal`) | Only after `Confirm E-Stop & Switch` | **YES** (`1.7 s` settle) |
| `LIVE WS` | All Disarmed / `N/A` | Formation / Source / Session Switch | No | On live formation switch if publishable | **YES** (`1.7 s` settle) |
| `MOCK` | Any | Formation / Source / Session Switch | No | Internal mock E-Stop + full reset | **YES** (`1.7 s` settle) |
| Either | Any | Click **`REMOTE E-STOP`** (`Alt+Shift+X`) | **NEVER** (Instant 1-Click) | **IMMEDIATE** (`<5 ms` dispatch) | No (Immediate Banner) |

- **Dual-Layer Deadlock Prevention:** `runAtomicTransition` wraps all async steps in `try ... finally` backed by a `3.9 s` store timer (`failsafeTimer`), while `TransitionOverlay.tsx` runs an independent `4.2 s` React `useEffect` watchdog calling `forceClearTransitionOverlay()`. Even if a WebSocket or network promise stalls, the UI is guaranteed to unlock cleanly.

### 9.4 Root-Cause Concurrency, Memory-Safety & Rendering Guards

1. **WebSocket Socket-Identity &Epoch Isolation (`wsClient.ts`, `swarmStore.ts`):** `closeSocketOnly()` nulls `this.ws` and detaches `onopen`/`onmessage`/`onerror`/`onclose` prior to `.close()`, while every socket handler checks `this.ws === socket && this.enabled` and async `/health` fetches verify `reqEpoch === sessionEpoch` before mutating state.
2. **Mock Simulator Initial-Mode & Fault Reset (`mockSimulator.ts`):** `MockSwarmSimulator` initializes directly with `state.activeMode` and exposes `resetForCleanRestart(mode, config, params)` to zero all fault timers (`driftSpikeUntilMs`, `proximityBreachUntilMs`, `locLossUntilMs`), phase accumulators, and velocities prior to restart.
3. **Ingestion Barrier & Ring-Buffer Sanitization (`telemetryBuffer.ts`):** Setting `ingestSuspended = true` during `STEP 2: FLUSHING` prevents in-flight packets from repopulating buffers mid-wipe, preventing false post-switch drift or proximity alerts. `updateOdometry` and `updateTargetPose` reject any non-finite (`NaN`/`Infinity`) coordinates before touching `Float32Array` buffers.
4. **Canvas & WebGL Lifecycle Guards (`Arena3D.tsx`, `Line2DView.tsx`, `Circle2DView.tsx`):** Both 2D `<canvas>` loops guard rescheduling behind a `disposed` closure flag cleared on unmount; `LiveDroneActor3D` resets `BufferGeometry.setDrawRange(0, 0)` whenever trails empty; and Drei `<Html>` labels unmount whenever any modal, drawer, `ArmedDroneGuardModal`, or `TransitionOverlay` is open.

---

## 10. Flight Telemetry Recorder & Post-Flight Reporting

Clicking **CSV** in the top bar starts recording synchronized fleet telemetry snapshots at `10 Hz` (`100 ms` intervals). Clicking **Stop** halts recording and opens the **Post-Flight Telemetry & Accuracy Report** modal displaying:
- Total Flight Duration ($\text{s}$), Total Sample Rows, Overall Fleet RMS Drift ($\text{cm}$), Peak 3D Drift ($\text{cm}$), Minimum Pairwise Separation $d_{\min}$ ($\text{m}$), Localization Uptime ($\%$), and Fault Alerts Logged.

### Exported CSV Schemas (`44` Columns Synchronized Flight CSV + `19` Columns Live Graph Window CSV)
Evicted and landed drones are recorded cleanly (`drone_status = EVICTED | LANDED | OBSTACLE_HOLD`) while post-flight RMS drift, peak error, minimum separation, and localization uptime exclude inactive/ground-confirmed vehicles so active fleet accuracy is never corrupted (note: an earlier milestone used 20 columns; the current synchronized recorder emits **44 columns** with strict `'NA'` for unreceived `null` fields and `'0'` preserved for genuine `0` readings):

```csv
t_sec,mode,fsm_stage,fsm_sh_state,drone_id,drone_status,target_radius_m,target_line_length_m,slot_angle_deg,slot_line_offset_m,wave_phase_deg,x,y,z,tx,ty,tz,dx,dy,dz,err_3d,swarm_rms_drift_cm,vx,vy,vz,speed_mps,roll_deg,pitch_deg,yaw_deg,cmd_vx,cmd_vy,cmd_vz,rc_roll,rc_pitch,rc_throttle,rc_yaw,battery_v,battery_pct,loc_hz,odom_age_ms,min_sep_m,loc_ok,preflight_verdict,preflight_override
```

Example rows (historical 20-col excerpt format illustrated alongside `t_sec..loc_ok`):
```csv
t_sec,mode,fsm_stage,drone_id,drone_status,target_radius_m,x,y,z,tx,ty,tz,dx,dy,dz,err_3d,yaw_deg,battery_v,min_sep_m,loc_ok
4.200,circle_wave,RECONFIG_XY,X3_1,ACTIVE,0.650,0.6312,0.3644,1.2988,0.6350,0.3666,1.3000,-0.0038,-0.0022,-0.0012,0.0045,120.00,4.110,1.1260,1
4.200,circle_wave,RECONFIG_XY,X3_2,EVICTED,0.650,0.0014,0.7992,0.0500,NA,NA,NA,NA,NA,NA,NA,90.00,4.080,1.1260,0
```

Additionally, clicking **`Export Window CSV`** inside `ContinuousTelemetryGraphModal.tsx` exports the `30 s` rolling `10 Hz` ring buffer (`swarm_live_graphs_30s_*.csv`) across `19` columns:
`t_sec,drone_id,active,x,y,z,tx,ty,tz,drift_cm,roll_deg,pitch_deg,yaw_deg,speed_mps,battery_v,loc_hz,rc_throttle,min_sep_m,swarm_rms_drift_cm`.
Operators can also download the structured session **Event Log JSON** (`{ summary, events }`) capturing every `FAULT_DETECTED`, `EARLY_PROXIMITY_HOLD`, `DRONE_KILLED`, `STATE_CHANGE` (`LEVEL_Z`, `RECONFIG_XY`), and `WAVE_RESYNC` event with one click.

---

## 11. Visual Design System & Ergonomics Specification

- **Strict Daylight Studio Palette (Zero Dark Mode):**
  - App Background Wash: `#F5FAFF` $\to$ `#F0F7FF` $\to$ `#E8F3FF`
  - Elevated Cards & Modals: `#FFFFFF` with `#D6E6F7` borders
  - 3D Arena Background: `#F6FBFF` with `#94B8D7` ($1.0\text{ m}$) and `#D5E5F5` ($0.5\text{ m}$) metric gridlines
  - Semantic Status Colors: Electric Blue `#0284C7` / `#2563EB` (active mode & planned path), Vivid Emerald `#059669` (nominal/connected/safe), Vivid Amber `#D97706` (mock mode/freeze/warning), Coral Red `#E11D48` (E-Stop/breach/loc-lost)
- **10-Drone High-Contrast Identity Palette:**
  1. `#2563EB` (Electric Blue), 2. `#059669` (Emerald), 3. `#EA580C` (Orange), 4. `#9333EA` (Purple), 5. `#0D9488` (Teal), 6. `#DB2777` (Magenta), 7. `#4F46E5` (Indigo), 8. `#CA8A04` (Amber Gold), 9. `#DC2626` (Crimson), 10. `#0891B2` (Cyan).
- **Jitter-Free Numeric Typography:** Every live coordinate, drift readout, rate counter, timer, and voltage uses `font-mono tabular-nums`.
- **Z-Index Isolation:** 3D `<Html>` labels are isolated inside `Arena3D` (`zIndexRange={[10, 0]}`) and automatically unmounted whenever any modal or slide-over drawer opens, guaranteeing crisp overlay legibility.

---

## 12. Deployment, Verification & Troubleshooting Runbook

### 12.1 Environment Installation (`apt` + `requirements.txt` + `npm`) & Verification

```bash
# 0. Install Python dependencies via root requirements.txt (preserving ROS 2 rclpy site-packages)
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt

# 1. Verify Python 3.10 / 3.12 syntax, unit tests, pre-flight validator & colcon build
source /opt/ros/jazzy/setup.bash
pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
python3 -m py_compile \
  src/circular_wave_sim/circular_motion/ring_geometry.py \
  src/circular_wave_sim/circular_motion/fault_monitor.py \
  src/circular_wave_sim/circular_motion/circular_structure_generator.py \
  src/circular_wave_sim/scripts/x3_swarm_gazebo_controller.py \
  src/ground_control/ground_control/video_server.py \
  src/ground_control/ground_control/websocket_server.py \
  src/ground_control/launch/ground_control.launch.py \
  src/circular_wave_sim/launch/circular_wave_live.launch.py
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash
ros2 run circular_wave_sim preflight_circular_wave_validator

# 2. Verify strict TypeScript & offline production bundle
cd src/ground_control/web_portal
npm install
npx tsc --noEmit
npm run build

# 3. Audit zero hardcoded ROS topics in UI components & zero external CDNs in dist/
! grep -rnE "['\"](/swarm/|/drone_|/X3_|/overhead_camera|/aruco/|/d[0-9]_)" src/components/
! grep -rnE "(googleapis|gstatic|unpkg\.com|jsdelivr|cdnjs|cdn\.tailwindcss)" dist/
```

### 12.2 Offline Field Router / Docker Hosting
Once `npm run build` completes on a build machine, `src/ground_control/web_portal/dist/` is a pure static directory requiring zero internet access and zero Node.js runtime if served via Python's built-in HTTP server:

```bash
python3 -m http.server 4173 --bind 127.0.0.1 --directory src/ground_control/web_portal/dist
```

### 12.3 Common Field Diagnostics

| Symptom | Root Cause | Resolution |
|---|---|---|
| Banner warns `E-Stop endpoint is not yet marked publishable` | `websocket_server` was started directly without `publish_allowlist` | Launch via `ros2 launch ground_control ground_control.launch.py` or pass `-p publish_allowlist:="/swarm/emergency_stop:std_msgs/msg/Empty,..."`. |
| Camera panel shows `MJPEG Stream Offline` in `LIVE WS` mode | `video_server` is not running on port `8080` | Run `ros2 run ground_control video_server` (or `ground_control.launch.py`) and check `http://127.0.0.1:8080/health`. |
| Camera panel shows `Awaiting ROS Frames` banner | `video_server` is running, but no node is publishing to the selected image topic | Select an active camera topic in the Camera Panel dropdown (auto-populated from `/topics`). |
| Drones show `LOC LOST` in `LIVE WS` mode | Odometry topic template does not match active ROS graph or rate dropped below `4 Hz` (`>250 ms` gap) | Open **Topics** drawer to inspect active odometry topic names, then select the matching preset in **Config**. |

---

## 13. Edge-Case Hardening, 6-Domain Pre-Flight Validator, Continuous Graphs & 13-Step Walkthrough

### 13.1 Edge-Case Hardening Controls & Pure-Hardware `NA` Mode
1. **Webpage-First `Start Swarm` Gate & `3.5 s` Watchdog (`MissionControlStrip.tsx`, `swarmStore.ts`):**
   - With `wait_for_start_cmd:=true`, planner and controllers remain grounded/idle in `READY_TO_START` (`d_armed = false`) until the operator clicks **`Start Swarm`** (`START_SWARM`).
   - `requestStartSwarm()` verifies live transport readiness AND the `GREEN` Pre-Flight gate (opening `PreFlightOverrideModal` if `YELLOW`/`RED`), then enforces a **`3500 ms` closed-loop confirmation watchdog** requiring `/swarm/state` `TAKEOFF` transition or affirmative ACK — surfacing exact Coral-Red banners for **`WS_DISCONNECTED`**, **`ALLOWLIST_LOCKED`**, **`PLANNER_OFFLINE`**, **`WAITING_ODOM`**, **`REJECTED_ACK`**, or **`TIMEOUT_3_5S`**.
2. **Mid-Wave Live Speed Scaling (`0.25x`–`1.50x`):**
   - Segmented speed pills (`0.5x | 0.75x | 1.0x | 1.25x`) dispatch `SET_SPEED` (`0.60 s` quintic ramp into trapezoidal phase integrators with live `effective_t_wave` & `effective_t_rot` readouts; note planner callback reads `speed_scale`/`t_wave`/`t_rot` while `mockSimulator.ts` accepts both `scale` and `speed_scale`).
3. **3-Branch `KILL_AND_CLEAR` (`OBSTACLE_HOLD`) & Solo Soft-Land (`SINGLE_LAND_HOLD`):**
   - `OBSTACLE_HOLD` surfaces a pulsing Coral banner with **`Land Surviving Drones`** and a 2-step **`Confirm Floor Clear (Visual)`** (`CONFIRM_FLOOR_CLEAR`) button, plus vertical Coral Red hazard cylinders in `Arena3D.tsx` and `Circle2DView.tsx`.
   - Each drone card/row exposes a 2-step **`Land`** button dispatching `LAND_DRONE` into `SINGLE_LAND_HOLD`, freezing survivors while the descending drone shows live `z -> floor_z_threshold` progress (`0.12 m` sim / `0.15 m` hw).
4. **Pure-Hardware Strict `NA` Formatting (`utils/format.ts` & `Arena3D.tsx`):**
   - Live mode initializes unreceived metrics to `null` (`fmtNum` prints `'NA'` while genuine `0` prints `'0.00'`), suppresses `!hasOdom` phantom drone markers in `Arena3D` / `Circle2DView` / `Line2DView`, shows `Awaiting Drone Telemetry (NA)` overlays, and breaks lines cleanly on `null` samples in `ContinuousTelemetryGraphModal`.

### 13.2 Pre-Flight Validator, Continuous Live Graphs & Native-Aspect Camera
- **Top-Bar 3-Color Readiness Pill (`evaluateTopBarGateSummary`):** Synthesizes backend `preflight_validator` (`4 Hz`) + 4-layer ROS graph/QoS/Hz hops (`2 Hz`) + Primus V5 `M5–M8` (`MSP_SET_MOTOR=214`, `<= 1250/1300 us` disarmed-only) + `4` physical sign-offs into **GREEN** (`PRE-FLIGHT READY`), **YELLOW** (`PRE-FLIGHT CAUTION (k)`), or **RED** (`PRE-FLIGHT WARNING (k)` / `WARMUP %` / `VALIDATION REQUIRED` + `LATCHED`).
- **5-Tab `30 s` Continuous Telemetry Live Graphs (`ContinuousTelemetryGraphModal.tsx`):** `300`-sample (`10 Hz`) DPR-aware canvas plots with pen-up `null` breaks across **1. IMU Attitude (R/P/Y)**, **2. Position & Alt (Z/X/Y)**, **3. Drift & Separation d_min**, **4. 1S LiPo & Vision Hz**, and **5. Speed & RC Throttle**.
- **Native-Aspect Overhead Camera (`CameraPanel.tsx`):** Zero-distortion **`Fit / 1:1 Native`** toggle matching profile aspect (`4:3` vs `16:9`) or MJPEG natural dimensions, paired with toggleable **`80% Safe FOV`** floor placement guide.

### 13.3 Strictly Opt-In 13-Step Walkthrough (`OnboardingTour.tsx`, `28` Unique `data-tour` Anchors / `29` JSX Sites)
- Triggered strictly by operator click on **`? Tour`** in **`MOCK` mode** (`tour-toggle` hidden in `LIVE WS`; auto-exits on `LIVE WS`, `REMOTE E-STOP`, or `z-50` safety modals).
- Cuts up to 3 `clip-path: path(evenodd, ...)` frosted-blur holes (`resolveNonOverlappingRects()` 2 px trimming), keeping **`REMOTE E-STOP`** and **`Stop Tour`** permanently unblurred and clickable even on Step 13 (`topics-btn` + `remote-estop`), uses `500 ms` `easeInOutCubic` click-scroll + background scroll lock (allowing internal modal/drawer scrolling), Pattern 1 (`bottom-bar` on Step 4) & Pattern 2 (`left-dock` on Step 12), Quick-Jump Gate, and `< 1280px` skip of `fsm-stepper` across all 13 synchronized steps (`source-mode`, `formation-mode`, `fsm-stepper`, `preflight-gate`, `mission-controls`, `fault-sim`, `viz-stage`, `camera-panel`, `health-events`, `fleet-section`, `graphs-csv`, `config-mapper`, `topics-estop`).
