# Multi-Drone Self-Healing Swarm Architecture & Ground Control Station — Technical Documentation Aid

> **Purpose:** Single authoritative, code-verified engineering reference supporting the **25-page Technical Documentation** and **10-page Performance & Testing Report**. Every constant, ROS 2 interface, mathematical formulation, finite state machine transition, hardware protocol field, and Web Portal capability in this document was extracted directly from source code on disk.

---

## Table of Contents

- [0. Document Purpose, Branch Snapshot & Quick Editing Guide](#0-document-purpose-branch-snapshot--quick-editing-guide)
- [1. Executive Technical Summary & Complete Capability Matrix](#1-executive-technical-summary--complete-capability-matrix)
- [2. Engineering Decisions, Design Evolution & Trade-Off Matrix](#2-engineering-decisions-design-evolution--trade-off-matrix)
- [3. Single Source of Truth (SSOT) — Master System Parameters & Thresholds](#3-single-source-of-truth-ssot--master-system-parameters--thresholds)
- [4. End-to-End System Architecture & ROS 2 Communication Contracts](#4-end-to-end-system-architecture--ros-2-communication-contracts)
- [5. Exact Mathematical Formulations & Swarm Planning Mechanisms](#5-exact-mathematical-formulations--swarm-planning-mechanisms)
- [6. Unified Finite State Machine (FSM), Fault Handling & Safety Mechanisms](#6-unified-finite-state-machine-fsm-fault-handling--safety-mechanisms)
- [7. Vision, Localization, Simulation & Hardware Control Stack](#7-vision-localization-simulation--hardware-control-stack)
- [8. Web Portal (GCS Cockpit) — Exhaustive Inventory of All Abilities & Mechanisms](#8-web-portal-gcs-cockpit--exhaustive-inventory-of-all-abilities--mechanisms)
- [9. Verification Suite, Test Coverage & Operational Runbook](#9-verification-suite-test-coverage--operational-runbook)
- [10. Master Roll-Up Index of Pending Team Inputs & Figures](#10-master-roll-up-index-of-pending-team-inputs--figures)

---

## 0. Document Purpose, Branch Snapshot & Quick Editing Guide

### 0.1 Verified Repository Snapshot

| Attribute | Verified Value |
|---|---|
| **Checked-out Branch (`HEAD`)** | `feat/swarm-edge-case-hardening` |
| **Analyzed Commit Hash & Date** | `d6c3067c` (`2026-12-02 19:38:39 +0530`) |
| **Commit Subject** | `feat(gcs-ui): add Start Swarm gate, speed scaling, single-drone land, NA live mode, 2D XY guard, and synced walkthrough` |
| **Baseline UI Integration Branch** | `feat/interactive-gcs-walkthrough` (`7e8c4199`, `2026-12-01 16:42:39 +0530`) |

**Top 5 Repository Branches Ranked by Committer Timestamp:**

| Rank | Committer Timestamp | Branch Ref | Commit | Summary |
|---|---|---|---|---|
| 1 | `2026-12-02 19:38:39 +0530` | `feat/swarm-edge-case-hardening` *(active)* | `d6c3067c` | Full-stack edge-case hardening: `READY_TO_START` gate, `SET_SPEED`, `SINGLE_LAND_HOLD`, 3-branch `KILL_AND_CLEAR`, Circular 2D XY guard, pure-hardware `NA` UI, synced 13-step walkthrough |
| 2 | `2026-12-02 19:20:32 +0530` | `origin/controller_node` | `11ae8df8` | Hardware trajectory controller packaging update (`setup.py` sync) |
| 3 | `2026-12-02 18:51:39 +0530` | `origin/PX4` | `7d5b3744` | Visual replacement of X3 mesh with Pluto 1.2 appearance model |
| 4 | `2026-12-02 16:50:30 +0530` | `origin/feat/swarm-gcs` | `7168ff5c` | Separation of controller ARM (`1150`–`1200 us` idle) from Takeoff trajectory launch |
| 5 | `2026-12-01 20:34:14 +0530` | `origin/feature/four-drone-swarm` | `4d2fcc51` | Single-camera view tuning and parameter scaling for 4-drone arena visibility |

### 0.2 Quick Editing Guide for Teammates

- **Single Source of Truth (SSOT):** Section 3 holds every verified default constant, clamp, threshold, gain, topic, port, and rate. Always cite numbers identically to Section 3 when drafting prose.
- **Greppable Missing Data Placeholders:** All empirical arena measurements, physical hardware telemetry logs, calibration artifacts, and screenshots not yet committed to the repository are marked with standardized blockquotes:
  - `> **[TEAM DATA PENDING | ID: DP-XX | Owner: <Hardware|Vision|Controls|GCS>]** ...`
  - `> **[FIGURE PENDING | ID: FIG-XX | Type: <Gazebo|GCS|Hardware|Plot>]** ...`
  Every `DP-XX` and `FIG-XX` tag is indexed in Section 10 alongside exact CSV columns and capture procedures.
- **Code Traceability Comments:** Invisible HTML comments (`<!-- code-ref: relative/path :: Symbol -->`) follow major tables, formulas, and excerpts so authors can locate exact implementations without cluttering rendered Markdown.
- **Team Division Cheat Sheet:** Section 10 Table C maps Sections 1–9 of this aid directly onto the chapters of both the **25-page Technical Documentation** and the **10-page Performance & Testing Report**.

---

## 1. Executive Technical Summary & Complete Capability Matrix

### 1.1 System Overview

The swarm platform implements a modular, fault-tolerant multi-quadrotor aerial choreography architecture spanning overhead monocular/multi-camera ArUco localization, a deterministic 50 Hz unified trajectory planner supporting both **Task 1 (Collinear Traveling Line Wave)** and **Task 2 (Rotating Circular Wave)**, dual simulation (Gazebo Harmonic) and physical nano-quadrotor (Pluto 1.2 / MagisV2 & PX4 bridge) offboard controllers, a two-lane localhost ROS 2 Ground Control Station (GCS) bridge, a 6-domain Pre-Flight Validator with Primus V5 motor bench control, and a 100% offline-bundled React 18 / Three.js / Zustand Light Studio web cockpit.

Architectural separation isolates pure-Python kinematics and fault detection (`ring_geometry.py`, `fault_monitor.py`) from ROS 2 transport (`unified_healing_swarm.py`), allowing deterministic unit validation of every mathematical invariant, spline continuity property, and self-healing branch prior to Gazebo physics or physical flight. During live operations, safety is enforced at multiple independent layers: a webpage-first `READY_TO_START` gate holding vehicles idle until explicit operator launch, continuous health supervision (`3.0 s` Fly-Grace + `3.0 s` Hover-Wait with `0.50 s` recovery hysteresis), mode-aware inter-drone proximity guards (**2D XY cylindrical** for Circular Wave; **3D Euclidean** for Line Wave), a 3-branch post-kill clearance classifier preventing premature airspace reuse, non-disruptive single-drone soft landing (`SINGLE_LAND_HOLD`), and an unshielded single-click `REMOTE E-STOP` (`Alt+Shift+X`) honored simultaneously by planner and low-level controllers.

### 1.2 Master System Capability Summary Table

| Subsystem | Implemented Capabilities | Verified In | Primary Source Files |
|---|---|---|---|
| **Swarm Kinematics & Splines** | Decoupled orbital + vertical wave generation; $N=1\dots10$ dynamic radius ($0.80\to0.65\to0.50\to0.00\text{ m}$) and line contraction $L=(N-1)d$; minimum-displacement cyclic CCW slot matching; Hungarian 2D non-crossing initial line assignment; $C^1$ Hermite re-seeded quintic splines; monotonic velocity-limited Safe Land ($\le 0.32\text{ m/s}$); overhead rectangular FOV crest bounds | Unit tests (`19` cases), Headless ROS 2 E2E (`2` multi-scenario suites), CLI validator | `src/circular_wave_sim/circular_motion/ring_geometry.py`, `src/circular_wave_sim/circular_motion/preflight_circular_wave_validator.py` |
| **Fault Monitoring Engine** | 50 Hz per-drone watchdog (`0.25 s` odom timeout); `0.40 m` drift fault / `0.25 m` recovery hysteresis (`0.50 s`); `0.30 s` ArUco Z-noise persistence filter; rear-end proximity early-hold (`< 0.45 m`, 2D XY in Circular, 3D in Line); rolling `1.50 s` correlated multi-drop guard ($\ge 2$ faults $\to$ `GLOBAL_FAILSAFE`) | Unit tests, Headless E2E, Gazebo & Mock | `src/circular_wave_sim/circular_motion/fault_monitor.py` |
| **Unified 50 Hz Trajectory FSM** | 18-state deterministic lifecycle for Line & Circular modes; `enable_self_healing` flag; webpage-first `READY_TO_START` gate; mid-wave `SET_SPEED` (`0.25x`–`1.50x` via `0.60 s` quintic ramp + trapezoidal phase integration); 3-branch `KILL_AND_CLEAR` (`Branch A/B/C` + `OBSTACLE_HOLD`); solo `LAND_DRONE` (`SINGLE_LAND_HOLD`); downstream alarm masking | Unit tests, Headless E2E, Gazebo, Web Mock parity | `src/circular_wave_sim/circular_motion/unified_healing_swarm.py` |
| **Overhead Vision & Mock Fault Bridge** | `DICT_4X4_50` sub-pixel ArUco detection; single (`N=4`) and dual-camera (`N!=4`) fusion; OpenCV 4.6/4.7+ compatibility; Origin tag `ID 100` lock & optical diagnostics (`/aruco/diagnostics` @ 5 Hz); SVD floor-plane calibration (`pluto_localization`); `/swarm/mock_fault` modes (`freeze_pose`, `drop_odom`, `tumble_kill`, `ignore_kill`, `recover`) | Headless E2E, Gazebo vision, USB cam pipeline | `src/circular_wave_sim/circular_motion/aruco_odometry_bridge.py`, `src/pluto_localization/pluto_localization/aruco_localization_node.py` |
| **Simulation & Hardware Controllers** | 50 Hz Gazebo velocity + APF controller with touchdown latch, `/enable` cut + velocity-drop fallback, `READY_TO_START` idle gate; 50 Hz Cascaded PI-PID 3D thrust-vectoring controller for MagisV2 ANGLE RC (`1000`–`2000 us`); MSP v1 TCP/STA driver (`PlutoNode`), 4-stage pre-arm bridge, & PX4 NED/FRD attitude bridge | Headless E2E, Gazebo sim, Hardware bench MSP unit checks | `src/circular_wave_sim/scripts/x3_swarm_gazebo_controller.py`, `src/circular_wave_sim/circular_motion/pluto_cascaded_rc_controller.py`, `src/pluto_trajectory_controller/pluto_trajectory_controller/trajectory_controller_node.py`, `src/pluto_ros2_package/plutodrone/plutodrone/{Protocol,Communication,PlutoNode}.py`, `src/circular_wave_sim/scripts/pluto_hardware_bridge.py` |
| **Two-Lane Localhost GCS Bridge** | Asyncio WebSocket ROS bridge (`:8765`, `512`-cb drain patch, drop-oldest `Queue(2048)`, `IMAGE_MESSAGE_TYPES` exclusion, allowlisted publish/service, RTT `ping/pong`); multi-threaded lazy-subscribed MJPEG HTTP streamer (`:8080`, `5`–`30 FPS`, zero-reencode `CompressedImage` passthrough) | Live ROS 2 stack + browser GCS | `src/ground_control/ground_control/websocket_server.py`, `src/ground_control/ground_control/video_server.py`, `src/ground_control/launch/ground_control.launch.py` |
| **Pre-Flight Validator & Motor Bench** | Pure-Python + ROS 2 `4 Hz` validator across 6 domains (Comms, IMU/Gyro, Battery 1S LiPo, Optical/Tag Size, Floor Spacing, Algo 2D FOV/Sep); `2.0 s` ring stats + `2.5 s` warmup; 4-hop ROS Graph/QoS/Hz pipeline auditor (`2 Hz`); disarmed-only Primus V5 `M5–M8` (`MSP_SET_MOTOR=214`) motor test orchestrator; `--mock --scenario` fault generator | Unit tests (`7` cases), Live ROS + Mock Web UI | `src/ground_control/ground_control/preflight_validator_core.py`, `src/ground_control/ground_control/preflight_validator_node.py`, `src/ground_control/config/preflight_config.yaml` |
| **Offline Web Portal (GCS Cockpit)** | 100% offline Vite/React 18/Three.js Light Studio UI; 60 FPS ref telemetry + 10 Hz store snapshot; strict pure-hardware `NA` gating; 3.5 s `Start Swarm` watchdog + 6 failure banners; 5-tab 30 s Live Graphs (pen-up null breaks); 44-col CSV + Post-Flight Report; 7-section `localStorage` Topic Mapper; Green/Yellow/Red Pre-Flight & Override modals; 13-step opt-in `OnboardingTour` | TypeScript `tsc -b`, Vite offline bundle build, Browser verification | `src/ground_control/web_portal/src/` |

<!-- code-ref: src/circular_wave_sim/circular_motion/unified_healing_swarm.py :: SwarmState -->

### 1.3 Key Engineering Differentiators

1. **Zero-Jump Incremental Kinematics:** Orbital and vertical wave phases advance via trapezoidal average frequency integration ($\phi(t+\Delta t) = \text{wrap}_{[-\pi,\pi]}(\phi(t) + \tfrac{1}{2}(\omega_{\text{prev}} + \omega_{\text{curr}})\Delta t)$) rather than `omega * t`, permitting bump-free `0.25x`–`1.50x` live speed changes and `HOVER_FREEZE` without discontinuity spikes.
2. **Closed-Loop Airspace Clearance Verification (`KILL_AND_CLEAR`):** Eviction does not blindly release surviving drones after a fixed delay; a 3-branch classifier separates confirmed floor touchdowns (**Branch A**), corroborated mid-air tumbles (**Branch B**, `1.50 s` ballistic settle), and hovering/ignored kills (**Branch C** $\to$ latching `OBSTACLE_HOLD` with an active vertical exclusion pillar until `CONFIRM_FLOOR_CLEAR`).
3. **Formation-Aware Proximity Geometry:** Task 2 (`circle_wave`) enforces a **2D XY planar cylindrical guard** ($d_{xy} < 0.40\text{ m}$ with 3-tick debounce and $+0.05\text{ m}$ hysteresis) ignoring $\Delta Z$ so vertically staggered or descending faulty drones never induce horizontal-pass mid-air or downwash shear collisions, while Task 1 (`line_wave`) preserves exact **3D Euclidean** spacing.
4. **Pure-Hardware Zero-False-Alarm Discipline (`NA` Strictness):** Every telemetry-dependent readout, 3D/2D marker, KPI tile, live plot, and CSV cell distinguishes `null` (awaiting first packet) from genuine `0.00`, suppressing phantom origin markers and false localization-loss warnings during pre-arm hardware staging.
5. **Two-Lane Localhost Telemetry Isolation:** High-rate image arrays are strictly blocked at the JSON WebSocket serializer and offloaded to a lazy-subscribed MJPEG server, while a `512`-callback-per-tick drain loop eliminates ROS 2 executor latency starvation under 50 Hz multi-drone traffic.
6. **Hardware-Safe 6-Domain Pre-Flight & Disarmed Motor Bench:** Automated unit normalization aligns raw MagisV2 integer LSB units (`512 LSB = 1g`, `16.4 LSB/dps`) and SI Gazebo telemetry against one threshold table, paired with a four-layer ROS graph/QoS auditor and a hard `1300 us` / `2000 ms` disarmed-only Primus V5 `M5–M8` motor bench.
7. **Deterministic Zero-Bounce Touchdown Architecture:** Safe Land blends live instantaneous downward velocity via monotonic $C^1$ Hermite/quintic ramps ($\le 0.32\text{ m/s}$ peak), suppresses upward vertical APF terms and positive Z-integrals during descent, and latches `LANDED` upon sustained low-altitude quiescence.

---

## 2. Engineering Decisions, Design Evolution & Trade-Off Matrix

### 2.1 Chronological Architecture Evolution (From Git History)

1. **Stage 1 — Hardware Bringup & Offboard Control (`96735883` $\to$ `dbf23b4e`):** Separated Pluto Wi-Fi STA MSP communication (`plutodrone`/`plutoserver`) and single/multi-drone ArUco plane localization (`pluto_localization`) from Gazebo simulation, introducing a 50 Hz cascaded PI-PID thrust-vectoring controller (`pluto_trajectory_controller`) calibrated for 58 g nano-quadrotors running MagisV2 ANGLE mode.
2. **Stage 2 — Two-Lane GCS & Offline Web Portal (`f8eaf793`):** Replaced ad-hoc OpenCV windows and `rosbridge_suite` bottlenecks with a native Python `asyncio` JSON WebSocket server (`:8765`), an independent MJPEG HTTP streamer (`:8080`), and an offline Vite/React/Three.js Light Studio portal configured via runtime `localStorage` topic mapping.
3. **Stage 3 — Pure-Data Integrity, Atomic Mode Switch & Zero-Bounce Landing (`5d21f10f`, `4fc52992`, `67887f38`):** Stripped hardcoded synthetic defaults in Live mode, introduced atomic `Stop -> Flush -> Restart` transitions guarded by `ArmedDroneGuardModal`, integrated Task 1 Line Wave live views, and eliminated landing bounce via monotonic Hermite/quintic trajectories plus controller-level touchdown latches and vertical APF zeroing.
4. **Stage 4 — Unified 3s+3s Self-Healing Swarm Engine (`cd021b8d` $\to$ `b2d17c75`):** Consolidated circular and line choreography into `unified_healing_swarm.py` backed by zero-`rclpy` math (`ring_geometry.py`) and fault monitoring (`fault_monitor.py`), adding sequential Stop $\to$ Level Z $\to$ Shift XY $\to$ Ramp-In contraction ($N=4\to3\to2\to1$).
5. **Stage 5 — 6-Domain Pre-Flight Validator, Motor Bench, Live Graphs & Polish (`16b83f07` $\to$ `557e31a8`):** Added backend + frontend Pre-Flight Validator, 4-layer ROS graph/QoS/Hz pipeline auditor, Primus V5 `M5–M8` MSP motor bench (`MSP_SET_MOTOR=214`), 5-tab Live Graphs, native-aspect `CameraPanel` (`80%` FOV guide), and isotropic `1:1` Algo Dry-Run Preview.
6. **Stage 6 — Opt-In Interactive Walkthrough & Edge-Case Hardening (`2ca40b81` $\to$ `37d6e5a8` $\to$ `d6c3067c`):** Added a 13-step Mock-only `OnboardingTour` with `evenodd` frosted-blur cutouts and unshielded `REMOTE E-STOP`, followed by full-stack edge-case hardening: webpage-first `READY_TO_START` gate + 3.5 s start watchdog, `0.25x`–`1.50x` live speed scaling, 3-branch `KILL_AND_CLEAR` (`OBSTACLE_HOLD`), solo `SINGLE_LAND_HOLD`, Circular 2D XY planar guard, and strict Live-mode `NA` gating.

### 2.2 Master Engineering Decisions & Trade-Off Matrix

| ID | Subsystem | Problem / Failure Mode Encountered | Rejected Alternative(s) | Selected Architecture & Exact Mechanism | Quantitative / Engineering Rationale | Git / Code Evidence |
|---|---|---|---|---|---|---|
| **ED-01** | Swarm Architecture | Monolithic Gazebo script coupled kinematics, fault heuristics, and actuator output, preventing unit tests without ROS/Gazebo and mixing Pluto vs. Gazebo logic. | Keeping a single monolithic script or coupling controller gains inside the planner. | Decoupled 3-tier pipeline: Pure Python math/fault (`ring_geometry.py`, `fault_monitor.py`) $\to$ ROS 2 Planner (`unified_healing_swarm.py`) $\to$ Gazebo/Pluto/PX4 controllers via `/target_pose` + `/cmd_vel`. | Enables 50 Hz deterministic pure-Python unit test execution in milliseconds and seamless backend swapping between `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, and `px4_rpyt_bridge`. | `b2d17c75`, `unified_healing_swarm.py` |
| **ED-02** | Wave Kinematics | Multiplying phase by wall-clock time ($\omega t$) caused discontinuous setpoint jumps whenever speed was tuned mid-flight or `HOVER_FREEZE` resumed. | Resetting wall clock offsets manually on every speed or pause transition. | Independent orbital/vertical periods ($T_{\text{rot}}=12\text{ s}$, $T_{\text{wave}}=6\text{ s}$) combined with trapezoidal incremental phase integration ($\phi_{k+1}=\text{wrap}_{[-\pi,\pi]}(\phi_k + \frac{\omega_k+\omega_{k-1}}{2}\Delta t)$) and quintic gain ramps (`0.60 s`). | Guarantees $C^0$ position and smooth $C^1$ velocity profiles across `0.25x`–`1.50x` `SET_SPEED` updates and pause/resume transitions. | `c86be4c3`, `unified_healing_swarm.py` (`_compute_wave_envelopes_and_step`) |
| **ED-03** | Circular Reconfiguration | Straight-line Cartesian chord transitions cut inside the ring toward center, risked central mid-air crossings, and wrapped across $\pm180^\circ$ (`340°` spins). | Naive XYZ linear interpolation or unsorted fixed namespace indices. | `solve_minimum_displacement_slots` using circular-mean `atan2(sin, cos)`, `wrap_angle_pi` normalization, cyclic order preservation, and `PolarReconfigSpline` interpolating $(r(t), \theta(t))$ smoothly. | Strictly eliminates chord-cutting, guarantees zero trajectory crossings, and eliminates $\pm\pi$ branch-cut rotation reversals. | `ring_geometry.py` (`solve_minimum_displacement_slots`, `PolarReconfigSpline`) |
| **ED-04** | Self-Healing Choreography | Simultaneous 3D re-spacing while vertical waves were still oscillating risked colliding tilted descending/ascending paths during ring shrinkage. | Continuous 3D on-the-fly morphing without halting orbital/wave motion. | Four-stage sequence: Brake/Stop (`0.70 s`) $\to$ `LEVEL_Z` (`1.80 s` at `z_base`) $\to$ `RECONFIG_XY` (`2.80 s` polar/line contraction with separation pause guard) $\to$ Fresh quintic wave Ramp-In (`2.0 s`). | Decouples horizontal contraction from vertical oscillation; any `RECONFIG_XY` separation pause $>5.0\text{ s}$ cleanly triggers `GLOBAL_FAILSAFE`. | `b2d17c75`, `unified_healing_swarm.py` |
| **ED-05** | Fault Filtering & Grace | Momentary ArUco tag flicker, wind gusts, or single-frame Z noise triggered premature evictions on healthy drones. | Instant eviction on first `tracking_error > 0.40 m` or single odom drop. | Dual-stage `3.0 s` `FAULT_FLY_GRACE` (wave continues unless rear-end `< 0.45 m`) + `3.0 s` `FAULT_HOVER_WAIT` (smooth `0.70 s` brake), gated by `0.50 s` `recovery_hysteresis_sec`, `0.30 s` ArUco Z-noise persistence filter, and `< 0.25 m` recovery threshold. | Rejects transient tracking spikes up to `0.50 s` and single-frame Z-drops to floor while bounding worst-case isolation latency before hover hold to `<= 3.0 s`. | `fault_monitor.py`, `unified_healing_swarm.py` |
| **ED-06** | Post-Kill Clearance | Waiting a fixed blind timer after sending `KILL_DRONE` either delayed clean floor evictions or resumed contraction while an un-disarmed drone was still hovering. | Fixed timer (e.g., `2.5 s`) or unconditional wait for `z <= floor_z_threshold` (which deadlocks if a drone flips and loses its ceiling ArUco tag mid-air). | 3-branch `KILL_AND_CLEAR` classifier: **Branch A** (fresh odom `age <= 0.30 s` confirms $z \le z_{\text{floor}}$, $|v_z| \le v_{z,\text{floor}}$ for `floor_confirm_sec`), **Branch B** (post-kill odom loss corroborated by `armed==False`, `vz < -0.50 m/s`, or monotone drop $\ge 0.12\text{ m}$ + `1.50 s` ballistic settle), **Branch C** (`> 2.00 s` timeout $\to$ `OBSTACLE_HOLD` requiring `CONFIRM_FLOOR_CLEAR`). | Eliminates deadlocks on tumbled upside-down tags while preventing survivors from contracting over an unverified hovering obstacle. | `c86be4c3`, `unified_healing_swarm.py` (`_step_kill_and_clear`) |
| **ED-07** | Exclusion: Moving Rogue Evasion | Automated TTC closing-velocity evasion or fleet-wide forced landing during dynamic intrusion risks false-positive triggers from GPS/ArUco jitter, turbulent prop wash, and mid-run mark loss on mandatory baseline runs. | Implementing velocity-based closing-time (TTC) auto-kill or autonomous swarm scatter trajectories. | **Deliberately excluded**; stationary hovering obstacles are protected by `OBSTACLE_HOLD` + 2D XY proximity pillar + operator `LAND_ALL` / `CONFIRM_FLOOR_CLEAR` / `REMOTE E-STOP`. | Protects mandatory 4-drone graded flight scoring against spurious evasive aborts while maintaining operator control authority. | `c86be4c3`, `Swarm_Edge_Case_Hardening` spec |
| **ED-08** | Proximity Metric by Task | A 3D Euclidean sphere (`d_3d < 0.40 m`) can read safe ($d_{3\text{D}} = 0.80\text{ m}$) when an airborne or failing drone hovers directly above/below another on the same horizontal $(x, y)$, risking vertical stacking and violent downwash crashes. Meanwhile, Circular chord spacing is tight (`0.40 m` `d_safe_xy` vs `1.00 m` minimum nominal chord for $N=2$). | Applying a uniform 3D sphere to Circular Wave, or blindly forcing 2D XY onto Line Wave (where vertical wave peaks can justify stationary-XY spacing rules). | Circular Wave uses **2D XY planar cylindrical guard** ($d_{xy} < 0.40\text{ m}$, `3`-tick debounce at 50 Hz = `60 ms`, `+0.05 m` hysteresis = `0.45 m`, exempting `confirmed_grounded_drones`). Line Wave retains **3D Euclidean** separation (`d_safe = 0.40 m`). | 3-tick debounce rejects single-frame PnP XY jitter while stopping horizontal pass-bys; `confirmed_grounded_drones` floor pillar off-switch lets Circular Wave safely shrink directly over grounded wrecks. | `c86be4c3`, `unified_healing_swarm.py` (`_min_airborne_separation_xy`) |
| **ED-09** | Solo Soft-Land (`LAND_DRONE`) | Landing one faulty or weak-battery drone while survivors continue moving shifts ring geometry asymmetrically during descent and causes downwash shear. | Immediate ring contraction while the landing drone is still descending through rotor wash altitude. | Dedicated `SINGLE_LAND_HOLD`: swarm decelerates (`0.70 s`), holds surviving $N-1$ drones frozen at captured `(X, Y, Z)` coordinates, descends `landing_drone` monotonically (`<= 0.32 m/s`) until controller touchdown latch/floor confirm, marks `confirmed_grounded_drones`, then contracts $N-1$. | Guarantees survivors remain strictly stationary (`< 2.5 cm` drift verified in E2E) until landing vehicle is disarmed on the pad. | `c86be4c3`, `unified_healing_swarm.py` (`_step_single_land_hold`) |
| **ED-10** | Zero-Bounce Safe Land | Commanding a sudden step or standard `z_touchdown` setpoint while controller `ki_z` integrator and 3D APF z-repulsion remained active caused ground bounce and lingering motor spin on the pad. | Simple quintic Z setpoint down to `0.0 m` without controller Awareness. | Smooth `eval_safe_land_z_vz` (Hermite preserving downward `vz0`, capped `|vz| <= 0.32 m/s`, `T >= max(2.5, z0/0.30, 1.875*dz/0.32)`), plus controller clamping `int_pos[2] <= 0`, zeroing `rep[2]=0`, clipping `vz_body <= 0`, and latching `LANDED` after `0.25 s` at `z <= 0.12 m` / `|vz| < 0.08 m/s`. | Eliminated Gazebo and hardware bounce completely and cuts motors deterministically at touchdown. | `67887f38`, `ring_geometry.py`, `x3_swarm_gazebo_controller.py`, `pluto_cascaded_rc_controller.py` |
| **ED-11** | Webpage-First Start Gate & Exclusion of Auto-Spawn | Auto-taking off immediately on the first ArUco/Gazebo odometry packet violated manual arena go/no-go discipline; auto-spawning Gazebo from the browser risks orphan processes and non-deterministic simulator restarts. | Auto-takeoff upon `WAITING_ODOM` clear, or adding a browser-invoked `gz sim` daemon spawner. | `wait_for_start_cmd:=true` transitions `WAITING_ODOM` $\to$ `READY_TO_START` where planner stays idle and controllers force motors disabled (`d_armed=False`); UI `Start Swarm` dispatches `START_SWARM` under a `3.5 s` closed-loop watchdog surfacing 6 diagnostic Coral-Red error codes (`WS_DISCONNECTED`, `ALLOWLIST_LOCKED`, `PLANNER_OFFLINE`, `WAITING_ODOM`, `REJECTED_ACK`, `TIMEOUT_3_5S`). Gazebo startup remains explicit CLI launch. | Gives operators deterministic browser go-button launch with immediate root-cause diagnostics when ROS links or odom are missing, with zero rogue subprocess spawns. | `a465d80e`, `d6c3067c`, `swarmStore.ts` |
| **ED-12** | Two-Lane GCS Bridge & Spin-Drain | `rosbridge_suite` introduced single-socket congestion and stalled WebSocket JSON delivery whenever `/overhead_camera/image` raw frames saturated serialization, and `rclpy.spin_once()` drained only 1 callback per coroutine tick. | Tunneling raw/compressed images over WebSocket alongside telemetry JSON. | Dedicated `websocket_server.py` (`:8765`) filtering `IMAGE_MESSAGE_TYPES`, draining up to `MAX_DRAIN_PER_TICK=512` callbacks before yielding (`2 ms` idle sleep), drop-oldest `Queue(2048)`, paired with separate lazy-subscribed HTTP MJPEG `video_server.py` (`:8080`, zero-reencode `CompressedImage` passthrough). | Keeps control/telemetry latency deterministic under 50 Hz $\times N$ traffic and maintains `0%` camera encoding CPU when no MJPEG viewer is open. | `f8eaf793`, `websocket_server.py`, `video_server.py` |
| **ED-13** | Pure Hardware `NA` Telemetry Gating | Initializing unreceived Live ROS drone positions to `(0, 0, 0)` rendered phantom stacked quadrotors at origin, triggered fake collisions, and plotted false `0.00` lines in graphs and CSVs. | Zero-initialized fallback numbers (`0`, `false`) before telemetry arrival. | Nullable representation (`null` rendered as `NA` via `fmtNum`) across telemetry store, KPIs, fleet cards, `hasOdom` 3D/2D visibility suppression, pen-up null canvas line breaks, and CSV cells. | Prevents false collision alarms and phantom plots before physical Plutos connect and calibrate. | `5d21f10f`, `d6c3067c`, `telemetryBuffer.ts`, `format.ts` |
| **ED-14** | 100% Offline Cockpit Architecture | Competition arenas often lack reliable internet access; CDN-loaded fonts, CSS frameworks, or map tiles break the GCS UI at critical times. | Cloud CDN assets (`cdn.jsdelivr.net`, Google Fonts) or heavy RViz-only desktop windows. | Self-contained Vite + React 18 + TypeScript + Tailwind + Three.js (`@react-three/fiber`) production bundle (`web_portal/dist/`), Light Studio high-contrast theme for bright indoor arena viewing, and persisted `localStorage` Topic Mapper. | Zero external runtime network dependency; runs natively against `127.0.0.1` ports in air-gapped arena LANs. | `f8eaf793`, `package.json`, `vite.config.ts` |
| **ED-15** | Baseline Protection Feature Flag | Aggressive fault eviction must not compromise baseline Task 1 / Task 2 4-drone continuous wave demonstrations if tracking noisily spikes during benign gusts. | Permanently enabled self-healing eviction with no disable switch. | `enable_self_healing` boolean ROS parameter (`default: True`, overrideable via `enable_self_healing:=false` on CLI/launch). | Preserves clean 4-drone trajectory execution when fault eviction is explicitly disabled for baseline evaluation. | `b2d17c75`, `unified_healing_swarm.py` |
| **ED-16** | Validator, Tour & Optical Fixes | Git history uncovered 4 critical UI/protocol edge bugs: (a) unsigned MSP reads corrupted negative IMU/Attitude signs; (b) hardcoded `0.82` CameraPanel aspect distorted `4:3` and `16:9` feeds; (c) overlapping blur cutouts & click-shields in `OnboardingTour` blocked `REMOTE E-STOP` and Step-13 dual anchors; (d) single-sample Z noise triggered false floor drops. | Leaving fixed UI ratios, tour overlay shields, or naive threshold checks unpatched. | (a) Exact `read_s16` / `read_s32` decoders (`Protocol.py`); (b) Dynamic `PROFILE_CAMERA_DEFAULTS` + native MJPEG aspect detection (`CameraPanel.tsx`); (c) `resolveNonOverlappingRects()` 2 px trimming + unshielded `remote-estop` + `tour-toggle` (`OnboardingTour.tsx`); (d) `floor_confirm_sec = 0.25 s` / `0.30 s` persistence filter (`fault_monitor.py`). | Restores sign-accurate flight-controller telemetry, geometrically true `80% FOV` floor guides, uninterrupted E-Stop reachability during walkthroughs, and immunity to transient ArUco Z-glitches. | `16b83f07`, `eec8989e`, `557e31a8`, `37d6e5a8`, `Protocol.py` |

<!-- code-ref: src/ground_control/web_portal/src/store/swarmStore.ts :: requestStartSwarm -->

---

## 3. Single Source of Truth (SSOT) — Master System Parameters & Thresholds

All parameters below are verified directly against source files and represent the authoritative system baseline. Cross-references in Sections 1–9 use these exact figures.

### 3.1 Formation Geometry & Wave Kinematics (`N = 1..10`)

| Parameter / Constant | Default Value | Clamp / Valid Range | Units | Mode / Scope | Source File |
|---|---|---|---|---|---|
| `num_drones` | `4` | `1..10` | count | Both / Global | `unified_healing_swarm.py`, `profiles.ts` |
| `z_base` | `1.30` | `>= minFloorZ` | $\text{m}$ | Both (`line_wave` & `circle_wave`) | `unified_healing_swarm.py`, `constants.ts` |
| `amplitude` ($A$) | `0.25` | `>= 0.0` | $\text{m}$ | Both | `unified_healing_swarm.py`, `constants.ts` |
| `t_rot` ($T_{\text{rot}}$) | `12.0` | `>= min_t_rot_sec` (`6.0`) | $\text{s}$ | `circle_wave` ($\omega_{\text{rot}} = 2\pi/T_{\text{rot}} = 0.5236\text{ rad/s}$) | `unified_healing_swarm.py`, `ring_geometry.py` |
| `t_wave` ($T_{\text{wave}}$) | `6.0` | `>= min_t_wave_sec` (`3.0`) | $\text{s}$ | Both ($\omega_{\text{wave}} = 2\pi/T_{\text{wave}} = 1.0472\text{ rad/s}$) | `unified_healing_swarm.py`, `ring_geometry.py` |
| `speed_scale` | `1.0` | `[0.25, 1.50]` (`0.5x, 0.75x, 1.0x, 1.25x` UI pills) | ratio | Both (dynamic runtime) | `unified_healing_swarm.py`, `MissionControlStrip.tsx` |
| `speed_ramp_sec` | `0.60` | `> 0.0` | $\text{s}$ | Both (`SET_SPEED` quintic blend) | `unified_healing_swarm.py` |
| `radius` ($R(N)$ schedule) | Auto (`0.80` for $N=4$, `0.65` for $N=3$, `0.50` for $N=2$, `0.00` for $N=1$) | $N\ge 5$: $\max\big(0.80, \frac{N(d_{\text{safe}}+0.05)}{2\pi}, \frac{1.15\, d_{\text{safe}}}{2\sin(\pi/N)}\big)$ | $\text{m}$ | `circle_wave` | `ring_geometry.py` (`compute_target_radius`) |
| `line_spacing` ($d$) | `0.70` | `>= max(0.46, 1.15 * d_safe)` | $\text{m}$ | `line_wave` ($L(N) = (N-1)d$: `2.10, 1.40, 0.70, 0.00 m`) | `ring_geometry.py`, `unified_healing_swarm.py` |
| `line_axis_deg` | `0.0` (`+X` Axis) | Any real deg (`0.0 = +X`, `90.0 = +Y`) | $\text{deg}$ | `line_wave` | `unified_healing_swarm.py` |
| Inter-drone wave phase step ($\Delta\phi_k$) | $2\pi / N_{\text{active}}$ | `90° (N=4), 120° (N=3), 180° (N=2), 0° (N=1)` | $\text{rad}$ ($\text{deg}$) | Both ($\phi_k = -k \cdot \frac{2\pi}{N}$) | `ring_geometry.py`, `unified_healing_swarm.py` |
| `rate_hz` | `50.0` (`dt = 0.02 s`) | Fixed control cadence | $\text{Hz}$ | Planner & Controllers | `unified_healing_swarm.py` |
| `takeoff_duration` / `align_duration` / `wave_ramp_duration` | `4.0` / `4.8` / `2.0` | `> 0.0` | $\text{s}$ | Nominal mission entry | `unified_healing_swarm.py` |
| `level_z_duration` / `reconfig_xy_duration` | `1.80` / `2.80` | `> 0.0` | $\text{s}$ | Self-healing contraction | `unified_healing_swarm.py` |
| `brake_ramp_sec` | `0.70` | `> 0.0` | $\text{s}$ | Hover brake / Evict / Single-Land brake | `unified_healing_swarm.py` |
| `wave_cycles` | `0` (`continuous`, UI default `5`) | `>= 0` (`0` = endless until command) | cycles | Both | `unified_healing_swarm.py`, `constants.ts` |

<!-- code-ref: src/circular_wave_sim/circular_motion/unified_healing_swarm.py :: UnifiedHealingSwarm.__init__ -->

### 3.2 Safety, Collision, Floor-Clearance & Fault-Monitoring Thresholds

| Parameter / Constant | Default Value | Clamp / Scope | Units | Purpose | Source File |
|---|---|---|---|---|---|
| `d_safe` (3D Euclidean) | `0.40` | `>= 0.05` (`Line Wave` active guard) | $\text{m}$ | Minimum 3D separation for `line_wave` & planner chord floor | `unified_healing_swarm.py`, `constants.ts` |
| `d_safe_xy` (2D Planar Cylindrical) | `0.40` | `>= 0.35` (`Circular Wave` only) | $\text{m}$ | Planar XY proximity guard (`+0.05 m` hysteresis $\to$ `0.45 m`, `3`-tick debounce = `60 ms`) | `unified_healing_swarm.py`, `fault_monitor.py` |
| `proximity_early_hold_dist` | `0.45` | `>= d_safe` (`2D XY` in Circular, `3D` in Line) | $\text{m}$ | Promotes `FAULT_FLY_GRACE` early into `FAULT_HOVER_WAIT` | `unified_healing_swarm.py`, `fault_monitor.py` |
| `watchdog_timeout` | `0.25` (`250 ms`) | `> 0.0` | $\text{s}$ ($\text{ms}$) | Max odom staleness before `odom_timeout` fault & UI `LOC LOST` | `unified_healing_swarm.py`, `constants.ts` |
| `fly_grace_sec` / `hover_wait_sec` | `3.0` / `3.0` | `>= 0.0` (`6.0 s` total timeout) | $\text{s}$ | Dual-stage self-healing grace (`FLY_GRACE` $\to$ `HOVER_WAIT` $\to$ Evict) | `unified_healing_swarm.py`, `fault_monitor.py` |
| `tracking_error_threshold` / `recovery_error_threshold` | `0.40` / `0.25` | `> 0.0` | $\text{m}$ | `tracking_error` trigger vs. recovery hysteresis threshold | `unified_healing_swarm.py`, `fault_monitor.py` |
| `recovery_hysteresis_sec` | `0.50` | `>= 0.0` | $\text{s}$ | Continuous healthy window required to clear `SUSPECT` | `unified_healing_swarm.py`, `fault_monitor.py` |
| `floor_z_threshold` | `0.12` (Sim) / `0.15` (Hardware) | Mode-auto when `-1.0` | $\text{m}$ | Confirmed grounded altitude ceiling (`grounded_floor` & Branch A) | `unified_healing_swarm.py`, `fault_monitor.py` |
| `floor_vz_threshold` | `0.08` (Sim) / `0.10` (Hardware) | Mode-auto when `-1.0` | $\text{m/s}$ | Vertical quiescence bound (`\|vz\| <= floor_vz_threshold`) for floor confirm | `unified_healing_swarm.py`, `fault_monitor.py` |
| `floor_confirm_sec` (`floor_persist_sec`) | `0.25` (Sim) / `0.30` (Hardware) | Mode-auto when `-1.0` | $\text{s}$ | ArUco Z-noise persistence filter & Branch A floor confirm streak | `unified_healing_swarm.py`, `fault_monitor.py` |
| `kill_ballistic_wait_sec` | `1.50` | `>= 0.0` | $\text{s}$ | Post-kill ballistic fall clearance wait for Branch B (`tumble_kill`) | `unified_healing_swarm.py` |
| `kill_airborne_timeout_sec` | `2.00` | `>= kill_ballistic_wait_sec` | $\text{s}$ | Escalates unverified post-kill drone into `OBSTACLE_HOLD` (Branch C) | `unified_healing_swarm.py` |
| Branch B tumble corroboration | `age > 0.35 s`, `armed==False` OR `vz < -0.50 m/s` OR monotonic drop `>= 0.12 m` | Checked across last 3 samples (`t >= t_kill - 0.10 s`) | — | Separates true mid-air kill tumbles from hovered/ignored kills | `unified_healing_swarm.py` (`_is_branch_b_tumble_corroborated`) |
| `correlated_fault_window_sec` | `1.50` | $\ge 2$ non-manual faults in window | $\text{s}$ | Triggers immediate `GLOBAL_FAILSAFE` (correlated infra failure) | `unified_healing_swarm.py`, `fault_monitor.py` |
| `RECONFIG_XY` separation pause deadlock | `5.0` | Continuous pause limit | $\text{s}$ | Escalates stalled contraction into `GLOBAL_FAILSAFE` | `unified_healing_swarm.py` |
| `settle_tolerance` | `0.08` | `> 0.0` | $\text{m}$ | Position settling criterion for `TAKEOFF`, `ALIGN_*`, `LEVEL_Z`, `RECONFIG_XY` | `unified_healing_swarm.py` |
| Geofence & Clearance (`UI` / Validator) | Half-X/Y `2.00 m`, Max-Z `2.50 m`, Min Floor `0.30 m` (Validator `0.35 m`) | Arena envelope bounds | $\text{m}$ | Live KPI geofence check and Algo Dry-Run verification | `constants.ts`, `preflight_config.yaml`, `validatorConfig.ts` |

<!-- code-ref: src/circular_wave_sim/circular_motion/fault_monitor.py :: SwarmFaultMonitor -->

### 3.3 Controller Gains, Velocity Caps, Landing Latches & Pluto RC / Motor Limits

| Parameter / Constant | Default Value | Clamp / Scope | Units | Source File |
|---|---|---|---|---|
| **Gazebo Controller Gains** (`kp_xy`, `ki_xy`, `kd_xy`, `kp_z`, `ki_z`, `kd_z`, `kp_yaw`) | `1.8`, `0.06`, `0.28`, `2.0`, `0.10`, `0.28`, `1.5` | `rate_hz = 50.0`; integral `[-0.25, +0.25]`; `wz` `[-0.8, 0.8]` | $\text{m/s per m}$, etc. | `x3_swarm_gazebo_controller.py` |
| **Gazebo Velocity Caps & APF** (`max_vel_xy`, `max_vel_z`, `repulsion_radius`, `repulsion_gain`) | `1.5`, `1.2`, `0.55`, `0.45` | `rep[2]=0` when landing | $\text{m/s}$, $\text{m}$ | `x3_swarm_gazebo_controller.py` |
| **Safe Land Kinematics & Touchdown Latch** (`z_touchdown`, `land_descent_speed`, `land_max_peak_speed`, `land_max_down_vel`, `touchdown_z_thresh`, `touchdown_vz_thresh`, `touchdown_persist_sec`) | `0.05`, `0.30`, `0.32` (planner) / `0.45` (ctrl clip), `0.12`, `0.08`, `0.25` | `min_duration = 2.5 s`, $T \ge \max(2.5, z_0/0.30, 1.875\Delta z/0.32)$ | $\text{m}$, $\text{m/s}$, $\text{s}$ | `ring_geometry.py`, `unified_healing_swarm.py`, `x3_swarm_gazebo_controller.py` |
| **Pluto 1.2 Vehicle Mass & Velocity Filter** (`drone_mass_kg`, `vel_filter_alpha`, `GRAVITY`) | `0.058`, `0.20`, `9.81` | `50.0 Hz` (`trajectory_controller` also uses `0.058`, `9.81`) | $\text{kg}$, —, $\text{m/s}^2$ | `pluto_cascaded_rc_controller.py`, `trajectory_controller_node.py` |
| **Pluto Cascaded Gains** (`kp_pos`, `ki_pos`, `kp_vel`, `ki_vel`, `kd_vel`) | `[2.0,2.0,3.2]`, `[0.08,0.08,0.15]`, `[3.2,3.2,4.5]`, `[0.30,0.30,0.60]`, `[0.02,0.02,0.04]` | `int_pos` `±0.6`, `int_vel` `±1.2`, `v_cmd` `±1.5`, `a_xy` `±4.5` | SI cascaded gains | `pluto_cascaded_rc_controller.py`, `trajectory_controller_node.py` |
| **MagisV2 ANGLE Mode RC Scaling** (`rc_per_deg`, `max_angle_deg`, `rc_hover`, `k_thrust_rc`, `kp_yaw_rc`) | `5.0`, `20.0`, `1500`, `550.0`, `4.0` | RC PWM `[1000..2000]`; `AUX4` arm=`1500`, disarm=`1200`; `ARMED >= 1400` | $\text{us/deg}$, $\text{deg}$, $\text{us}$, $\text{us/N}$ | `pluto_cascaded_rc_controller.py`, `Protocol.py` |
| **Pluto TCP Socket & Writer Loop** (`PORT`, `write_period`, `service_period`) | `23` (`TCP_NODELAY=1`), `0.022` (~`45.5 Hz`), `0.02` (`50 Hz`) | STA static IPs or AP `192.168.4.1:23` | —, $\text{s}$, $\text{Hz}$ | `Common.py`, `PlutoNode.py`, `pluto_config_wifi.py` |
| **Primus V5 M5–M8 Motor Bench** (`msp_slot_map`, `idle_pwm`, `min_pwm`, `default_pwm`, `max_safe_ui_pwm`, `hard_ceiling_pwm`, `default_duration_ms`, `max_duration_ms`, `sequential_gap_ms`, `invalidate_tilt_deg`) | `[4, 5, 6, 7]`, `1000`, `1080`, `1150`, `1250`, `1300`, `1400`, `2000`, `250` (`200` fallback), `25.0` | Disarmed-only interlock; `MSP_SET_MOTOR = 214` | $\text{us}$, $\text{ms}$, $\text{deg}$ | `preflight_config.yaml`, `Protocol.py`, `validatorConfig.ts`, `preflight_validator_node.py` |

<!-- code-ref: src/circular_wave_sim/circular_motion/pluto_cascaded_rc_controller.py :: PlutoCascadedRCController -->

### 3.4 Vision, ArUco Tags, Optics & Ceiling Frustum Bounds

| Parameter / Constant | Sim (`sim_circular_x3` / Gazebo) | Hardware (`hardware_pluto`) | Units | Source File |
|---|---|---|---|---|
| `aruco_dict` / `origin_tag_id` | `DICT_4X4_50` / `100` | `DICT_4X4_50` / `100` (optional/env) | ID | `aruco_odometry_bridge.py`, `constants.ts` |
| Drone ArUco IDs (`N = 1..10`) | `0..N-1` (`idx` zero-based) | `0..N-1` (configurable `1..10`) | ID | `aruco_odometry_bridge.py`, `profiles.ts` |
| `marker_size_m` (Drone outer black square) | `0.095319` | `0.070` (`5.0`–`7.0 cm` configurable `0.015..0.500 m`) | $\text{m}$ | `preflight_config.yaml`, `aruco_odometry_bridge.py`, `validatorConfig.ts` |
| `origin_marker_size_m` | `0.100` | `0.100` | $\text{m}$ | `preflight_config.yaml`, `validatorConfig.ts` |
| `ceiling_height` / `camera_hfov_deg` / `aspect_ratio` | `3.05 m` (`10 ft`) / `80.0°` / `4/3` (`1280x960`) | `3.05 m` (`10 ft`) / `80.0°` / `16/9` (`1280x720`) | $\text{m}$, $\text{deg}$, ratio | `preflight_config.yaml`, `aruco_odometry_bridge.py`, `validatorConfig.ts` |
| `dualCamMinDrones` & `dualCamHalfOffsetM` | `>= 5` drones $\to$ dual cams at `x = ±0.30 m` | Configurable per arena cam | count, $\text{m}$ | `aruco_odometry_bridge.py`, `validatorConfig.ts` |
| `marker_to_base_z_m` / `FUSION_WINDOW_SEC` / `MAX_REPROJ_ERR_PX` | `0.022478 m` / `0.15 s` / `3.5 px` | Floor SVD plane fit + `MAX_REPROJ_PX = 3.0 px` (`JUMP = 45.0 cm`) | $\text{m}$, $\text{s}$, $\text{px}$ | `aruco_odometry_bridge.py`, `aruco_localization_node.py` |
| **Safe Camera FOV Floor Margin** | `floor_fov_inner_ratio = 0.80` (`80%` inner box) | `floor_fov_inner_ratio = 0.80`, `fov_margin_m = 0.10` (validator) / `0.20` (planner) | ratio, $\text{m}$ | `preflight_config.yaml`, `ring_geometry.py`, `CameraPanel.tsx` |

### 3.5 Pre-Flight Validator Thresholds (`REQUIRED` vs. `OPTIONAL`)

| Check ID (`Domain`) | Default Importance | NOMINAL Limit | ADVISORY Limit | CRITICAL Limit | Source File |
|---|---|---|---|---|---|
| `comms_heartbeat` (Drone) | `REQUIRED` | `age <= 150 ms` | `150 < age <= 300 ms` | `age > 300 ms` or offline | `preflight_config.yaml`, `validatorConfig.ts` |
| `imu_level` (Drone) | `REQUIRED` | `tilt <= 3.0°` | `3.0° < tilt <= 7.0°` | `tilt > 7.0°` | `preflight_config.yaml`, `validatorConfig.ts` |
| `imu_gravity_gyro` (Drone) | `REQUIRED` | `\| \|\|a\|\| - g \| <= 0.30 m/s²`, `\|bias\| <= 1.5 dps`, `std <= 2.0 dps` (after `2.5 s` warmup) | `0.30..0.60 m/s²`, `1.5..5.0 dps`, `2.0..6.0 dps` | Exceeds advisory, frozen bus (`2.0 s` ring), or NaN | `preflight_config.yaml`, `validatorConfig.ts` |
| `battery_1s` (Drone) | `REQUIRED` (Hw) / `OPTIONAL` (Sim) | `>= 3.90 V` (`1S` LiPo `3.35`–`4.20 V`) | `3.75 .. 3.90 V` | `< 3.75 V` (crit threshold) | `preflight_config.yaml`, `validatorConfig.ts` |
| `rc_neutral` (Drone) | `REQUIRED` (Hw) / `OPTIONAL` (Sim) | R/P/Y within `1500 ± 10 us`, `Thr <= 1050 us` | R/P/Y within `1500 ± 25 us` | Beyond `±25 us` or `Thr > 1050 us` | `preflight_config.yaml`, `validatorConfig.ts` |
| `cam_imu_skew` (Drone) | `OPTIONAL` | `<= 10.0°` | `10.0° .. 20.0°` | `> 20.0°` | `preflight_config.yaml`, `validatorConfig.ts` |
| `yaw_stability` (Drone) | `OPTIONAL` | `yaw_sigma <= 2.0°` | `2.0° .. 5.0°` | `> 5.0°` | `preflight_config.yaml`, `validatorConfig.ts` |
| `floor_fov_margin` (Drone) | `OPTIONAL` | Inside `80%` inner camera rectangle | Outer `20%` periphery | Outside FOV or missing | `preflight_config.yaml`, `validatorConfig.ts` |
| `motor_clearance` (Drone) | `REQUIRED` | `PASS` sign-off (`<= 1300 us` bench) | — | `FAIL` / `PENDING` / `tilt > 25.0°` | `preflight_config.yaml`, `validatorConfig.ts` |
| `floor_spacing` (Swarm) | `REQUIRED` | `min pair >= 0.50 m` | `0.40 <= d < 0.50 m` | `< 0.40 m` | `preflight_config.yaml`, `validatorConfig.ts` |
| `battery_spread` (Swarm) | `OPTIONAL` | `<= 0.15 V` across active fleet | `0.15 .. 0.25 V` | `> 0.25 V` | `preflight_config.yaml`, `validatorConfig.ts` |
| `stream_fps_age` (Camera) | `REQUIRED` | `>= 25.0 FPS` & `age <= 100 ms` | `15.0..25.0 FPS` or `100..250 ms` | `< 15.0 FPS` or `> 250 ms` | `preflight_config.yaml`, `validatorConfig.ts` |
| `origin_lock` (Camera) | `REQUIRED` | Tag `ID 100` locked `>= 90.0%` (`< 500 ms` age) | `< 90%` lock stability | Lost / unlocked | `preflight_config.yaml`, `aruco_odometry_bridge.py` |
| `frozen_frame` (Camera) | `REQUIRED` (Hw) / `OPTIONAL` (Sim) | Live changing pixels | — | Bit-identical frozen frames | `preflight_config.yaml`, `validatorConfig.ts` |
| `tag_size_sync` (Camera) | `OPTIONAL` | `\|reported - configured\| <= 0.004 m` (`4 mm`) | `> 4 mm` mismatch | — | `preflight_config.yaml`, `validatorConfig.ts` |
| `separation` / `vertical_envelope` / `camera_frustum` / `arena_geofence` (Algo) | `REQUIRED` | All $N\to N-1\to 2$ satisfy $d_{\text{sep}} \ge 1.15 d_{\text{safe}}$, $z\in[0.35, 2.55]\text{ m}$, crest FOV margin $\ge 0.10\text{ m}$ (`16:9`/`4:3`) | Margin `< 0.10 m` or sep `< 1.15*d_safe` | Breach at any nominal or degraded step | `preflight_validator_core.py`, `validatorConfig.ts` |
| `kinematics_bank` (Algo) | `OPTIONAL` | Peak bank `<= 12.0°`, $v_h \le 1.50$, $v_z \le 1.00$, $a \le 2.00$ | Bank `12.0° .. 18.0°` | Exceeds vel/acc or bank `> 18.0°` | `preflight_validator_core.py`, `validatorConfig.ts` |
| Pipeline Hops (`4` hops) | `REQUIRED` | Vision `>= 20 Hz` (`<=150ms`), SwarmState `>= 8 Hz`, FC `>= 10 Hz` | Vision `10..20 Hz`, State `4..8 Hz`, FC `5..10 Hz` | Missing owner, >1 owner, QoS mismatch, or stale | `preflight_validator_node.py`, `preflight_config.yaml` |
| Physical Checks (`4` manual) | `REQUIRED` | `tags_mounted`, `tag_size_verified`, `tag_nose_orientation`, `arena_clear` checked | — | Any unchecked (`PENDING`) | `validatorConfig.ts` |

### 3.6 GCS Bridge Ports, Buffers, Watchdogs & Schema Metadata

| Constant | Verified Value | Unit / Detail | Source File |
|---|---|---|---|
| WebSocket Bridge Port & Limits | `127.0.0.1:8765`; `MAX_DRAIN_PER_TICK=512`; `IDLE_SPIN_SLEEP_SEC=0.002`; `Queue(maxsize=2048)` | JSON telemetry & allowlisted commands | `websocket_server.py`, `ground_control.launch.py` |
| MJPEG Video Bridge Port & Limits | `127.0.0.1:8080`; `DEFAULT_FPS=24` (`5..30 FPS`); `DEFAULT_WIDTH=960`; `DEFAULT_QUALITY=75` | Lazy-subscribed `multipart/x-mixed-replace` | `video_server.py`, `ground_control.launch.py` |
| Vite Dev / Preview Ports | Dev `127.0.0.1:5173`; Preview `127.0.0.1:4173` | 100% offline production bundle | `package.json` |
| `Start Swarm` Closed-Loop Watchdog | `3500 ms` (`3.5 s`) | Fires `TIMEOUT_3_5S` if no `TAKEOFF` / ACK within window | `swarmStore.ts` (`requestStartSwarm`) |
| `TransitionOverlay` Safety Watchdog | `4200 ms` (`4.2 s`) | Guarantees atomic transition lock cannot hang | `TransitionOverlay.tsx` |
| Telemetry Rings & History Limits | `TRAIL_HISTORY_POINTS=140`; `Z_WAVEFORM_HISTORY_POINTS=360`; `MAX_EVENT_LOGS=250`; Live Graphs `300` samples (`30 s @ 10 Hz`); Flight CSV **44 columns** | Pre-allocated float rings + strict `NA` nulls | `constants.ts`, `ContinuousTelemetryGraphModal.tsx`, `flightRecorder.ts` |
| `OnboardingTour` Timing & Layout | `13` steps (`cockpit` track); `500 ms` `easeInOutCubic` click-scroll; `6 px` anchor pad; `4 px` panel pad | Mock-only opt-in `? Tour` toggle | `tourConfig.ts`, `OnboardingTour.tsx` |

<!-- code-ref: src/ground_control/config/preflight_config.yaml :: profiles -->

---

## 4. End-to-End System Architecture & ROS 2 Communication Contracts

### 4.1 System Block Diagram

```mermaid
flowchart TD
    subgraph ENV["Physical Arena / Gazebo Harmonic Simulation"]
        CAM["Overhead Camera (1280x960 Gazebo 4:3 / 1280x720 USB 16:9)"]
        PLUTO["Physical Pluto 1.2 Fleet (MagisV2 ESP8266 TCP:23)"]
        GZ["Gazebo Sim X3 / Pluto Visual Models (MulticopterVelocityControl)"]
    end

    subgraph PERCEP["Localization & Odometry Layer"]
        ARUCO_BRIDGE["aruco_odometry_bridge (DICT_4X4_50 / Origin ID 100 / Mock Faults)"]
        PLUTO_LOC["pluto_localization (SVD Floor Plane -> /dN_odom)"]
        GZ_BRIDGE["ros_gz_bridge (gz_bridge_swarm.yaml)"]
    end

    subgraph PLAN["50 Hz Trajectory Planning & Safety Core"]
        UNIFIED["unified_healing_swarm (Line Wave & Circular Wave FSM + Self-Healing)"]
        MATH["ring_geometry.py & fault_monitor.py (Zero-rclpy Math & Watchdog)"]
    end

    subgraph CTRL["50 Hz Flight Controllers & MSP Drivers"]
        GZ_CTRL["x3_swarm_gazebo_controller (PID + APF + Touchdown Latch)"]
        RC_CTRL["pluto_cascaded_rc_controller (Cascaded PI-PID -> MagisV2 RC PWM)"]
        PLUTO_HW["PlutoNode / pluto_hardware_bridge (MSP v1 Socket I/O)"]
        PX4_BR["px4_rpyt_bridge (ENU/FLU -> PX4 NED/FRD Attitude)"]
    end

    subgraph GCS["Two-Lane Localhost GCS & Pre-Flight Backend"]
        VAL["preflight_validator_node (6-Domain Validator, 4-Hop Graph Audit, M5-M8 Spin)"]
        WS["websocket_server (ws://127.0.0.1:8765 JSON Bridge, No Image Payloads)"]
        VID["video_server (http://127.0.0.1:8080 Lazy MJPEG HTTP Streamer)"]
        UI["Offline Web Portal (React 18 + Three.js + Zustand @ 127.0.0.1:5173)"]
    end

    CAM --> ARUCO_BRIDGE
    CAM --> PLUTO_LOC
    GZ <--> GZ_BRIDGE
    ARUCO_BRIDGE --> UNIFIED
    PLUTO_LOC --> RC_CTRL
    GZ_BRIDGE --> UNIFIED
    MATH -.-> UNIFIED
    UNIFIED -->|"/X3_i/target_pose & /cmd_vel"| GZ_CTRL
    UNIFIED -->|"/dN_trajectory_setpoint"| RC_CTRL
    GZ_CTRL -->|"/{ns}/gazebo/command/twist & /enable"| GZ_BRIDGE
    RC_CTRL -->|"/dN_drone_command"| PLUTO_HW
    RC_CTRL -->|"/<ns>/attitude_thrust_sp"| PX4_BR
    PLUTO_HW <-->|"MSP v1 TCP:23"| PLUTO

    UNIFIED --> VAL
    ARUCO_BRIDGE --> VAL
    PLUTO_HW --> VAL
    WS <-->|"Allowlisted ROS Pub/Sub & Services"| UI
    VID -->|"MJPEG /stream"| UI
    CAM --> VID
```

### 4.2 Two-Lane Data & Control Flow Separation

```mermaid
flowchart LR
    subgraph FAST_TELEM["Lane 1: High-Rate JSON Telemetry (ws://127.0.0.1:8765)"]
        T1["Odometry & Pose (25-50 Hz)"] -->|"512 cb/tick Drain"| WS1["websocket_server (IMAGE_MESSAGE_TYPES excluded)"]
        T2["/swarm/state (10 Hz + event immediate)"] -->|"Drop-Oldest Queue(2048)"| WS1
        T3["/swarm/preflight_status (4 Hz) & /aruco/diagnostics (5 Hz)"] --> WS1
        T4["/dN_fc_status (15 Hz) & /dN_armed (50 Hz)"] --> WS1
        WS1 -->|"JSON op:message"| STORE["telemetryBuffer Mutable Ref -> 10 Hz Store + 60 FPS Canvas"]
    end

    subgraph VIDEO_LANE["Lane 2: Lazy MJPEG Stream (http://127.0.0.1:8080)"]
        V1["sensor_msgs/Image or CompressedImage"] -->|"0% Idle CPU (Subscribes only on HTTP GET /stream)"| VID1["video_server (5-30 FPS, Compressed Passthrough)"]
        VID1 -->|"multipart/x-mixed-replace"| CAM_UI["CameraPanel Native Aspect / Pre-Flight Preview"]
    end

    subgraph CMD_LANE["Allowlisted Safety & Command Lane"]
        UI_BTN["UI Controls / REMOTE E-STOP (Alt+Shift+X)"] -->|"op:publish (id-tracked ACKs)"| WS1
        WS1 -->|" /swarm/command (JSON) "| UNIFIED_IN["unified_healing_swarm"]
        WS1 -->|" /swarm/emergency_stop (Empty) "| ESTOP_ALL["Planner + Direct Controller E-Stop Listeners"]
        WS1 -->|" /swarm/motor_test (Disarmed-only) "| VAL_MOT["preflight_validator -> /dN_motor_test -> PlutoNode"]
    end
```

### 4.3 Complete ROS 2 Package & Executable Inventory

| Package (`src/...`) | Build Type | Key Executables / Entrypoints | Launch Files |
|---|---|---|---|
| `circular_wave_sim` | `ament_cmake` + Python scripts | `unified_healing_swarm`, `line_wave_generator`, `circular_wave_generator`, `aruco_odometry_bridge`, `x3_swarm_gazebo_controller.py`, `pluto_cascaded_rc_controller`, `px4_rpyt_bridge`, `preflight_circular_wave_validator.py`, `pluto_hardware_bridge.py`, `swarm_world_generator.py` | `unified_swarm_live.launch.py`, `circular_wave_live.launch.py`, `line_wave_live.launch.py`, `x3_sim.launch.py` |
| `ground_control` | `ament_python` | `websocket_server`, `video_server`, `preflight_validator` | `ground_control.launch.py`, `circular_wave_live.launch.py` |
| `plutodrone` | `ament_python` | `plutonode`, `pluto_config_wifi` | `plutodrone.launch.py` |
| `plutoserver` | `ament_python` | `plutoserver` (`drone_comb` multi-node bridge) | `plutoserver.launch.py`, `drone_comb.launch.py` |
| `pluto_localization` | `ament_python` | `aruco_localization`, `calibrate_camera` | `aruco_localization.launch.py` |
| `pluto_trajectory_controller` | `ament_python` | `trajectory_controller` | `controller.launch.py` |
| `custom_msgs` | `ament_cmake` (`rosidl`) | Messages: `PlutoMsg`, `PlutoMsgAP`, `SensorMsg`; Service: `PlutoPilot` | — |

### 4.4 Complete ROS 2 Topics & Services Interface Table

| Topic / Service Name | ROS Interface Type | Rate (Hz) | QoS Policy | Publisher(s) | Subscriber(s) | Allowlisted in WS? | Purpose |
|---|---|---|---|---|---|---|---|
| `/swarm/state` | `std_msgs/msg/String` | `10` (+ immediate on transitions/ACKs) | Reliable, Depth `10` | `unified_healing_swarm` | `ground_control_ws`, `preflight_validator`, Controllers, `aruco_odometry_bridge` | Yes | Canonical JSON FSM, formation geometry, speed, fault & per-drone snapshot |
| `/swarm/command` | `std_msgs/msg/String` | Event | Reliable, Depth `10` | GCS (`websocket_server`), CLI | `unified_healing_swarm`, Controllers, `aruco_odometry_bridge` | Yes | Unified JSON command bus (`START_SWARM`, `SET_SPEED`, `LAND_DRONE`, `KILL_DRONE`, etc.) |
| `/swarm/emergency_stop` | `std_msgs/msg/Empty` | Event | Reliable, Depth `10` | GCS, `pluto_hardware_bridge` | Planner, Gazebo & RC controllers, `preflight_validator` | Yes | Dual-layer latched global disarm (`<= 1` tick latency) |
| `/swarm/takeoff`, `/swarm/align`, `/swarm/start_wave`, `/swarm/land`, `/swarm/reset` | `std_msgs/msg/Empty` | Event | Reliable, Depth `10` | GCS / Operator | `unified_healing_swarm`, Controllers | Yes | Discrete mission lifecycle triggers |
| `/swarm/arm`, `/swarm/hover_freeze` | `std_msgs/msg/Bool` | Event | Reliable, Depth `10` | GCS / Operator | `unified_healing_swarm`, Controllers | Yes | Global arm toggle and live phase-freeze toggle |
| `/swarm/set_task` | `std_msgs/msg/String` | Event | Reliable, Depth `10` | GCS | `unified_healing_swarm` | Yes | Runtime mode switch (`line_wave` vs `circle_wave`) |
| `/swarm/mock_fault` | `std_msgs/msg/String` | Event | Reliable, Depth `10` | GCS / Tests | `aruco_odometry_bridge` | Yes | Inject/clear offline mock faults |
| `/swarm/preflight_status` | `std_msgs/msg/String` | `4` | Reliable, Depth `10` | `preflight_validator` | `websocket_server` | Read via sub | Full 6-domain JSON readiness snapshot + 4-hop pipeline health |
| `/swarm/preflight_ack`, `/swarm/preflight_dryrun` | `std_msgs/msg/String` | Event | Reliable, Depth `10` | GCS | `preflight_validator`, `aruco_odometry_bridge` | Yes | Physical checklist sign-offs, motor PASS/FAIL, scenario, algo dryrun |
| `/swarm/motor_test` $\to$ `/d{id}_motor_test` | `std_msgs/msg/String` | Event | Reliable, Depth `10` | GCS $\to$ `preflight_validator` | `PlutoNode` | Yes | Disarmed-only Primus V5 `M5–M8` motor spin commands |
| `/{ns}/odometry`, `/{ns}/vision/odom`, `/d{id}_odom` | `nav_msgs/msg/Odometry` | `25`–`50` | SensorData / Depth `10` | `ros_gz_bridge`, `aruco_odometry_bridge`, `aruco_localization` | Planner, Controllers, `preflight_validator` | Subscribed | Drone world pose $(x,y,z,q)$ & linear twist $(v_x, v_y, v_z)$ |
| `/{ns}/target_pose`, `/{ns}/cmd_vel`, `/d{id}_trajectory_setpoint` | `PoseStamped` / `Twist` / `Odometry` | `50` | Reliable, Depth `10` | `unified_healing_swarm` | `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller` | Subscribed | World position target & analytical feedforward velocity |
| `/{ns}/gazebo/command/twist`, `/{ns}/enable` | `Twist` / `Bool` | `50` | Reliable, Depth `10` | `x3_swarm_gazebo_controller` | `ros_gz_bridge` $\to$ Gazebo X3 | Subscribed | Body-frame velocity commands & rotor plugin enable/kill switch |
| `/d{id}_drone_command` | `custom_msgs/msg/PlutoMsg` | `50` | Reliable, Depth `10` | `pluto_cascaded_rc_controller` / `trajectory_controller` | `PlutoNode` | Yes | 8-ch MagisV2 RC PWM (`1000..2000 us`), `pluto_index`, `is_auto_pilot_on=False` |
| `/d{id}_fc_status` | `std_msgs/msg/String` | `15` | Reliable, Depth `10` | `PlutoNode` | `preflight_validator`, GCS | Subscribed | Full-precision MSP IMU/Attitude/Battery/Motor/RC JSON |
| `/d{id}_armed`, `/{ns}/arm`, `/d{id}_arm` | `std_msgs/msg/Bool` (`srv: SetBool`) | `50` / Event | Reliable, Depth `10` | Controllers / GCS | Planner, Localization, Validator | Yes | Real controller armed state echo & per-drone arm/disarm |
| `/aruco/diagnostics`, `/aruco/origin_locked` | `String` / `Bool` | `5` | Reliable, Depth `10` | `aruco_odometry_bridge` | `preflight_validator`, GCS | Subscribed | Frame FPS, exposure/glare/sharpness, ID 100 lock %, tag pixel bboxes |
| `/overhead_camera/image`, `/overhead_camera/aruco_debug` | `sensor_msgs/msg/Image` | `20`–`30` | SensorData | `ros_gz_bridge`, `aruco_odometry_bridge` | `video_server` (lazy only; skipped by WS) | Excluded from WS | Raw overhead video & ArUco overlay image streams |

*(Allowlist note: `ground_control.launch.py` explicitly allowlists per-drone `/X3_{1..6}/arm`, `/d{1..6}_arm`, `/drone_{0..5}/arm`, plus `/d{1..6}_arm` `SetBool` services alongside all global `/swarm/*` topics.)*

### 4.5 Exact JSON Wire Protocols (Extracted Verbatim from Source)

1. **`/swarm/state` Top-Level JSON Contract (`unified_healing_swarm.py` :: `build_swarm_state_dict`):**
   ```json
   {
     "timestamp": 12.34,
     "fsm_state": "CIRCULAR_WAVE",
     "estop_active": false,
     "task_mode": "circle_wave",
     "hover_frozen": false,
     "enable_self_healing": true,
     "wait_for_start_cmd": true,
     "missing_odom_drones": [],
     "landing_drone": null,
     "landed_drones": [],
     "confirmed_grounded_drones": [],
     "obstacle_hold_drones": [],
     "proximity_mode": "2d_xy",
     "d_safe_active_m": 0.4,
     "floor_z_threshold_m": 0.12,
     "active_drones": ["X3_1", "X3_2", "X3_3", "X3_4"],
     "evicted_drones": [],
     "formation": {
       "formation_type": "circle",
       "center_xy": [0.0, 0.0],
       "z_base": 1.3,
       "amplitude": 0.25,
       "current_radius": 0.8,
       "target_radius": 0.8,
       "line_spacing_m": 0.7,
       "current_line_length_m": 0.0,
       "target_line_length_m": 0.0,
       "line_axis_deg": 0.0,
       "angular_spacing_deg": 90.0,
       "wave_envelope": 1.0,
       "orbit_envelope": 1.0,
       "reconfig_progress": 1.0,
       "speed_scale_current": 1.0,
       "speed_scale_target": 1.0,
       "effective_t_wave": 6.0,
       "effective_t_rot": 12.0
     },
     "fault": {
       "suspect_drone": null,
       "stage": "NONE",
       "reason": null,
       "elapsed_sec": 0.0,
       "remaining_to_hover_sec": 0.0,
       "remaining_to_kill_sec": 0.0,
       "early_proximity_triggered": false
     },
     "drones": {
       "X3_1": {
         "status": "ACTIVE",
         "slot_angle_deg": 45.0,
         "slot_line_offset_m": null,
         "wave_phase_deg": 0.0,
         "tracking_error_m": 0.0124,
         "odom_age_ms": 18.2
       }
     },
     "last_cmd_ack": { "cmd_id": "gcs_start_1", "action": "START_SWARM", "ok": true, "message": "Entering TAKEOFF", "timestamp": 2.1 },
     "recent_events": []
   }
   ```

2. **`/swarm/command` JSON Actions (`unified_healing_swarm.py` :: `_swarm_command_callback`):**
   - `{"cmd_id": "...", "action": "START_SWARM"}` — releases `READY_TO_START` $\to$ `TAKEOFF` (rejects with missing list if odom lost).
   - `{"cmd_id": "...", "action": "SET_SPEED", "speed_scale": 0.75}` (planner `_swarm_command_callback` accepts `speed_scale`, `t_wave`, or `t_rot`, clamping `[0.25, 1.50]`; *integration note: `swarmStore.ts` currently dispatches field `scale` in `setWaveSpeed` — align to `speed_scale` on any future wire sync*).
   - `{"cmd_id": "...", "action": "LAND_DRONE", "drone_id": "X3_2", "reason": "operator_land"}`
   - `{"cmd_id": "...", "action": "CONFIRM_FLOOR_CLEAR", "drone_id": "X3_3", "reason": "..."}`
   - `{"cmd_id": "...", "action": "KILL_DRONE", "drone_id": "X3_3", "reason": "..."}`
   - `{"cmd_id": "...", "action": "CANCEL_FAULT", "drone_id": "X3_2"}`
   - `{"cmd_id": "...", "action": "LAND_ALL"}`, `{"cmd_id": "...", "action": "ESTOP"}`, `{"cmd_id": "...", "action": "RESET_SESSION"}`

3. **`/swarm/motor_test` & `/aruco/diagnostics` & `/swarm/mock_fault`:**
   - `/swarm/motor_test`: `{"scope": "motor"|"drone"|"swarm"|"stop_all", "action": "SPIN"|"STOP"|"STOP_ALL", "drone_id": "d1", "motor_id": "M5", "motors": ["M5","M6","M7","M8"], "mode": "sequential"|"all", "pwm": 1150, "duration_ms": 1400}`
   - `/aruco/diagnostics`: publishes `timestamp`, `source_mode`, `fps`, `frame_age_ms`, `frame_width`, `frame_height`, `marker_size_m`, `origin_marker_size_m`, `camera_hfov_deg`, `aspect_ratio`, `origin_tag_id`, `origin_locked`, `origin_lock_pct`, `duplicate_id_count`, `exposure_mean`, `glare_clipped_pct`, `laplacian_sharpness`, `frozen_frame`, and per-tag `detections[]` (`tag_id`, `drone_id`, `namespace`, `detected`, `cam_roll_deg`, `cam_pitch_deg`, `cam_yaw_deg`, `pixel_bbox`, `in_inner_80_fov`, `corner_jitter_px`).
   - `/swarm/mock_fault`: `{"drone_id": "X3_2", "mode": "freeze_pose"|"drop_odom"|"tumble_kill"|"ignore_kill"|"recover", "offset_xyz": [0.0, 0.52, 0.0]}`

4. **WebSocket (`:8765`) & Video Server (`:8080`) Endpoints:**
   - **WS Server `op` types:** Outbound `topics`, `message`, `publish_result`, `service_result`, `pong`, `error`; Inbound `publish`, `call_service`, `refresh_topics`, `ping` (`Origin` matched strictly against `LOCALHOST_ORIGIN_RE`).
   - **MJPEG HTTP GET routes:** `/topics` (discovered image topics array), `/health` (server health & per-slot measured FPS JSON), `/stream?topic=<name>&fps=24&width=960&quality=75` (`multipart/x-mixed-replace; boundary=frame`).

<!-- code-ref: src/ground_control/ground_control/websocket_server.py :: RosWebSocketBridge -->

---

## 5. Exact Mathematical Formulations & Swarm Planning Mechanisms

### 5.1 Task 1 — Line Formation with Traveling Wave Effect

For $N \ge 1$ active drones distributed along horizontal unit vector $\mathbf{u}_{\text{line}} = (\cos\theta_{\text{line}}, \sin\theta_{\text{line}})$ (normal $\mathbf{n}_{\text{line}} = (-\sin\theta_{\text{line}}, \cos\theta_{\text{line}})$) centered at permanent formation centroid $(x_c, y_c)$:

$$
d_{\text{eff}} = \max\big(0.46,\; 1.15\, d_{\text{safe}},\; d_{\text{req}}\big), \qquad L(N) = \begin{cases} (N - 1)\, d_{\text{eff}}, & N \ge 2 \\ 0, & N = 1 \end{cases}
$$

Each ordered slot $k \in \{0, \dots, N-1\}$ receives centered longitudinal offset $s_k = \left(k - \frac{N-1}{2}\right) d_{\text{eff}}$ (yielding `[-1.5d, -0.5d, +0.5d, +1.5d]` for $N=4$, `[-1.0d, 0, +1.0d]` for $N=3$, `[-0.5d, +0.5d]` for $N=2$) and vertical traveling wave phase lag $\phi_k = -\frac{2\pi k}{N}$. With wave amplitude gain $\alpha(t) \in [0, 1]$ and velocity gain $\gamma(t) \in [0, 1]$, the setpoint and analytical feedforward twist are:

$$
\begin{aligned}
x_k(t) &= x_c + s_k \cos\theta_{\text{line}}, & y_k(t) &= y_c + s_k \sin\theta_{\text{line}}, \\
z_k(t) &= z_{\text{base}} + \alpha(t)\, A \sin\big(\theta_{\text{wave}}(t) + \phi_k\big), & \dot{z}_k(t) &= \dot{\alpha}(t)\, A \sin\big(\theta_{\text{wave}}(t) + \phi_k\big) + \alpha(t)\, A\, \omega_{\text{wave,eff}}(t) \cos\big(\theta_{\text{wave}}(t) + \phi_k\big)
\end{aligned}
$$

and horizontal feedforward velocities in steady Line Wave are identically $(v_{x,k}, v_{y,k}) = (0, 0)$. During initial floor-to-line entry, `solve_initial_line_assignment` uses exact Hungarian minimum-cost matching followed by 2-opt crossing elimination (`_segments_cross_2d` / `_min_segment_pair_dist_2d`). On self-healing shrinkage (`solve_line_contraction_slots`), surviving drones are sorted strictly by longitudinal projection $(\mathbf{p}_i - \mathbf{c})\cdot\mathbf{u}_{\text{line}}$, preserving ordering with zero crossings and at most $0.5\, d_{\text{eff}}$ displacement after a settled drone loss.

### 5.2 Task 2 — Circular Formation with Decoupled Orbital & Vertical Wave

For $N_{\text{active}}$ drones on ring radius $R(N_{\text{active}})$ around permanent center $(x_c, y_c)$:

$$
R(N_{\text{active}}) =
\begin{cases}
0.00\text{ m}, & N_{\text{active}} = 1 \quad (\text{centroid hover}) \\
\max\big(0.50,\; R_{\min}(2)\big) = 0.50\text{ m}, & N_{\text{active}} = 2 \quad (\Delta\theta = 180^\circ, \; d_{\text{chord}} = 1.000\text{ m}) \\
\max\big(0.65,\; R_{\min}(3)\big) = 0.65\text{ m}, & N_{\text{active}} = 3 \quad (\Delta\theta = 120^\circ, \; d_{\text{chord}} = 1.126\text{ m}) \\
\max\big(0.80,\; R_{\min}(4)\big) = 0.80\text{ m}, & N_{\text{active}} = 4 \quad (\Delta\theta = 90^\circ, \; d_{\text{chord}} = 1.131\text{ m}) \\
\max\big(0.80,\; R_{\text{arc}}(N),\; R_{\min}(N)\big), & N_{\text{active}} \ge 5
\end{cases}
$$

where the geometric minimum-chord and arc radii satisfy:

$$
R_{\min}(N) = \frac{1.15\, d_{\text{safe}}}{2 \sin(\pi / N)}, \qquad R_{\text{arc}}(N) = \frac{N(d_{\text{safe}} + 0.05)}{2\pi}, \qquad d_{\text{chord}} = 2 R \sin\left(\frac{\pi}{N}\right).
$$

Orbital angular frequency $\omega_{\text{rot}} = \frac{2\pi}{T_{\text{rot}}}$ ($0.5236\text{ rad/s}$ nominal) and wave frequency $\omega_{\text{wave}} = \frac{2\pi}{T_{\text{wave}}}$ ($1.0472\text{ rad/s}$ nominal) are decoupled ($\omega_{\text{rot}} \neq \omega_{\text{wave}}$). Steady orbital centripetal acceleration $a_c = \omega_{\text{rot}}^2 R$ induces a nominal bank angle of $\phi_{\text{bank}} = \arctan\!\left(\frac{\omega_{\text{rot}}^2 R}{g}\right) \approx 1.28^\circ$ at $R = 0.80\text{ m},\, T_{\text{rot}} = 12\text{ s}$ — well below the $12^\circ$ ArUco tag advisory tilt limit. Using orbit gain $\beta(t) \in [0, 1]$ and exact product-rule differentiation (`eval_polar_pose_vel` + `eval_wave_z_vz`):

$$
\begin{aligned}
x_k(t) &= x_c + r(t)\cos\psi_k(t), & v_{x,k}(t) &= \dot{r}(t)\cos\psi_k(t) - r(t)\,\omega_{\text{rot,eff}}(t)\sin\psi_k(t), \\
y_k(t) &= y_c + r(t)\sin\psi_k(t), & v_{y,k}(t) &= \dot{r}(t)\sin\psi_k(t) + r(t)\,\omega_{\text{rot,eff}}(t)\cos\psi_k(t).
\end{aligned}
$$

```python
# Extracted core from src/circular_wave_sim/circular_motion/ring_geometry.py :: eval_polar_pose_vel & eval_wave_z_vz
def eval_polar_pose_vel(cx, cy, z_val, vz_val, r, dr_dt, theta, dtheta_dt):
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    px = cx + r * cos_t
    py = cy + r * sin_t
    vx = dr_dt * cos_t - r * dtheta_dt * sin_t
    vy = dr_dt * sin_t + r * dtheta_dt * cos_t
    return (px, py, z_val), (vx, vy, vz_val)
```

<!-- code-ref: src/circular_wave_sim/circular_motion/ring_geometry.py :: eval_polar_pose_vel -->

### 5.3 Mid-Wave Live Speed Scaling & Incremental Phase Integration

When a live operator or parameter call updates `speed_scale` $\in [0.25, 1.50]$ (or overrides $T_{\text{wave}} \ge 3.0\text{ s}$, $T_{\text{rot}} \ge 6.0\text{ s}$), speed multipliers $\sigma_w(t), \sigma_r(t)$ transition from current to target over `speed_ramp_sec = 0.60 s` using a zero-jerk quintic profile $\sigma(\tau) = s_0 + (s_{\text{tgt}} - s_0)(10\tau^3 - 15\tau^4 + 6\tau^5)$. Effective angular rates become $\omega_{\text{wave,eff}}(t) = \gamma(t)\sigma_w(t)\omega_{\text{wave},0}$ and $\omega_{\text{rot,eff}}(t) = \beta(t)\sigma_r(t)\omega_{\text{rot},0}$, and phases advance strictly by midpoint trapezoidal integration:

$$
\theta_{\text{wave}}[k] = \text{wrap}_{[-\pi,\pi]}\!\left(\theta_{\text{wave}}[k-1] + \frac{\omega_{\text{wave,eff}}[k-1] + \omega_{\text{wave,eff}}[k]}{2}\,\Delta t\right), \qquad \psi_i[k] = \psi_i[k-1] + \frac{\omega_{\text{rot,eff}}[k-1] + \omega_{\text{rot,eff}}[k]}{2}\,\Delta t.
$$

Because no wall-clock product $\omega \cdot t$ appears anywhere in the evaluator, live speed changes produce zero instantaneous position jumps and preserve exact numerical agreement with finite differences.

### 5.4 Smooth Entry, Polar Alignment & Branch-Cut-Safe Slot Reconfiguration

All smooth transitions use either the zero-end-velocity **quintic minimum-jerk polynomial** $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, $\dot{s}(\tau) = \frac{30\tau^2 - 60\tau^3 + 30\tau^4}{T}$ ($\tau \in [0, 1]$), or **cubic/quintic Hermite interpolation** (`hermite_eval`) whenever a transition is re-seeded mid-flight with non-zero velocity $|\mathbf{v}_0| > 10^{-4}$:

$$
\begin{aligned}
p(\tau) &= h_{00}(\tau) p_0 + h_{10}(\tau) T v_0 + h_{01}(\tau) p_1 + h_{11}(\tau) T v_1, \\
h_{00}(\tau) &= 2\tau^3 - 3\tau^2 + 1, \quad h_{10}(\tau) = \tau^3 - 2\tau^2 + \tau, \quad h_{01}(\tau) = -2\tau^3 + 3\tau^2, \quad h_{11}(\tau) = \tau^3 - \tau^2.
\end{aligned}
$$

For Circular Wave slot matching (`solve_minimum_displacement_slots`), current polar angles $\alpha_i = \text{atan2}(y_i - y_c, x_i - x_c)$ are sorted counter-clockwise, anchor phase $\psi_{\text{anchor}}$ is solved via circular-mean alignment so $\sum_i |\Delta\psi_i|^2$ is minimized without $\pm\pi$ wrap jumps:

$$
\bar{c} = \frac{1}{N}\sum_{k=0}^{N-1} \cos\!\left(\alpha_k - \frac{2\pi k}{N}\right), \quad \bar{s} = \frac{1}{N}\sum_{k=0}^{N-1} \sin\!\left(\alpha_k - \frac{2\pi k}{N}\right), \quad \psi_{\text{anchor}} = \text{atan2}(\bar{s}, \bar{c}), \quad \Delta\psi_k = \text{wrap}_{[-\pi,\pi]}(\psi_k^{\text{tgt}} - \alpha_k).
$$

```python
# Extracted core from src/circular_wave_sim/circular_motion/ring_geometry.py :: hermite_eval
def hermite_eval(p0, v0, p1, v1, tau, duration):
    tau_c = max(0.0, min(1.0, float(tau)))
    t2 = tau_c * tau_c
    t3 = t2 * tau_c
    h00 = 2.0 * t3 - 3.0 * t2 + 1.0
    h10 = t3 - 2.0 * t2 + tau_c
    h01 = -2.0 * t3 + 3.0 * t2
    h11 = t3 - t2
    pos = h00 * p0 + h10 * (duration * v0) + h01 * p1 + h11 * (duration * v1)
    dh00 = 6.0 * t2 - 6.0 * tau_c
    dh10 = 3.0 * t2 - 4.0 * tau_c + 1.0
    dh01 = -6.0 * t2 + 6.0 * tau_c
    dh11 = 3.0 * t2 - 2.0 * tau_c
    vel = (dh00 * p0 + dh10 * (duration * v0) + dh01 * p1 + dh11 * (duration * v1)) / duration
    return pos, vel
```

<!-- code-ref: src/circular_wave_sim/circular_motion/ring_geometry.py :: solve_minimum_displacement_slots -->

### 5.5 Zero-Bounce Monotonic Safe Landing & Controller Touchdown Latch

Safe Land (`LAND` or `SINGLE_LAND_HOLD`) captures live pose $(x_0, y_0, z_0)$ and instantaneous vertical velocity $v_{z,0}$, computes descent duration guaranteed to respect the `0.32 m/s` peak quintic slope ($\dot{s}_{\max} = 15/8 = 1.875$), and clamps all vertical velocities non-positive:

$$
T_{\text{land}} = \max\!\left(2.5\text{ s},\; \frac{z_0}{0.30\text{ m/s}},\; \frac{1.875\,(z_0 - z_{\text{touchdown}})}{0.32\text{ m/s}}\right), \qquad z_{\text{touchdown}} = 0.05\text{ m}, \qquad \dot{z}(t) \le 0.
$$

Simultaneously, controllers clamp downward velocity ($v_{z,\text{body}} \in [-0.45, 0.0]\text{ m/s}$), cap positive vertical integrator windup ($I_z \le 0$), zero vertical APF repulsion ($F_{\text{rep},z} = 0$), and latch `LANDED` (`enable=False` / disarm) once $z_{\text{targ}} \le z_{\text{floor}}$, $z_{\text{meas}} \le z_{\text{floor}}$, and $|v_z| < 0.08\text{ m/s}$ hold continuously for $0.25\text{ s}$.

<!-- code-ref: src/circular_wave_sim/circular_motion/ring_geometry.py :: compute_safe_land_duration -->

---

## 6. Unified Finite State Machine (FSM), Fault Handling & Safety Mechanisms

### 6.1 Complete 18-State Unified FSM Diagram

```mermaid
stateDiagram-v2
    [*] --> WAITING_ODOM
    WAITING_ODOM --> READY_TO_START : All N odoms fresh & wait_for_start_cmd=true
    WAITING_ODOM --> TAKEOFF : All N odoms fresh & wait_for_start_cmd=false
    READY_TO_START --> WAITING_ODOM : Odom lost before launch
    READY_TO_START --> TAKEOFF : START_SWARM / /swarm/takeoff

    TAKEOFF --> ALIGN_CIRCLE : Z >= z_base +- 0.08m (circle_wave)
    TAKEOFF --> ALIGN_LINE : Z >= z_base +- 0.08m (line_wave)

    ALIGN_CIRCLE --> CIRCULAR_WAVE : Settled on R(N) ring
    ALIGN_LINE --> LINE_WAVE : Settled on L(N) line

    CIRCULAR_WAVE --> ALIGN_LINE : /swarm/set_task(line_wave)
    LINE_WAVE --> ALIGN_CIRCLE : /swarm/set_task(circle_wave)

    CIRCULAR_WAVE --> FAULT_FLY_GRACE : Suspect fault & self_healing=true
    LINE_WAVE --> FAULT_FLY_GRACE : Suspect fault & self_healing=true

    FAULT_FLY_GRACE --> CIRCULAR_WAVE : Sustained healthy >= 0.50s
    FAULT_FLY_GRACE --> LINE_WAVE : Sustained healthy >= 0.50s
    FAULT_FLY_GRACE --> FAULT_HOVER_WAIT : >= 3.0s OR proximity < 0.45m

    FAULT_HOVER_WAIT --> CIRCULAR_WAVE : Sustained healthy >= 0.50s
    FAULT_HOVER_WAIT --> LINE_WAVE : Sustained healthy >= 0.50s
    FAULT_HOVER_WAIT --> KILL_AND_CLEAR : >= 3.0s hover timeout (6.0s total)

    KILL_AND_CLEAR --> LEVEL_Z : Branch A Floor Confirm OR Branch B 1.5s Ballistic
    KILL_AND_CLEAR --> OBSTACLE_HOLD : Branch C Timeout >= 2.0s (Unverified airborne)
    KILL_AND_CLEAR --> COMPLETED : 0 survivors remain

    OBSTACLE_HOLD --> LEVEL_Z : CONFIRM_FLOOR_CLEAR OR late Branch A drop

    CIRCULAR_WAVE --> SINGLE_LAND_HOLD : LAND_DRONE(id)
    LINE_WAVE --> SINGLE_LAND_HOLD : LAND_DRONE(id)
    SINGLE_LAND_HOLD --> LEVEL_Z : Touchdown latch/floor confirm (N >= 1 survivors)

    LEVEL_Z --> RECONFIG_XY : All survivors at z_base +- 0.08m
    LEVEL_Z --> DEGRADED_HOVER : N == 1 settled at centroid & auto_land=false
    LEVEL_Z --> LAND : N == 1 & auto_land_on_single_drone=true

    RECONFIG_XY --> CIRCULAR_WAVE : N >= 2 settled (circle_wave)
    RECONFIG_XY --> LINE_WAVE : N >= 2 settled (line_wave)
    RECONFIG_XY --> DEGRADED_HOVER : N == 1 & auto_land=false
    RECONFIG_XY --> GLOBAL_FAILSAFE : Separation pause > 5.0s

    DEGRADED_HOVER --> LAND : LAND_ALL
    TAKEOFF --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    CIRCULAR_WAVE --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    LINE_WAVE --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    FAULT_FLY_GRACE --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    FAULT_HOVER_WAIT --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    KILL_AND_CLEAR --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP
    OBSTACLE_HOLD --> GLOBAL_FAILSAFE : ESTOP
    SINGLE_LAND_HOLD --> GLOBAL_FAILSAFE : Correlated >= 2 drops OR ESTOP

    GLOBAL_FAILSAFE --> LAND : LAND_ALL (when not ESTOP)
    CIRCULAR_WAVE --> LAND : LAND_ALL or wave_cycles elapsed
    LINE_WAVE --> LAND : LAND_ALL or wave_cycles elapsed
    LAND --> COMPLETED : T >= T_land
    COMPLETED --> WAITING_ODOM : RESET_SESSION / /swarm/reset
```

<!-- code-ref: src/circular_wave_sim/circular_motion/unified_healing_swarm.py :: UnifiedHealingSwarm._control_loop -->

### 6.2 Complete 18-State Mechanics Table

| State | Entry Trigger(s) | Setpoint & Feedforward Behavior | Active Safety Guards | Exit Condition(s) & Next State |
|---|---|---|---|---|
| `WAITING_ODOM` | Startup / `RESET_SESSION` | Publishes no flight commands; controllers hold disarmed idle | Missing-odom tracker populates `missing_odom_drones` | All $N$ odoms fresh (`<= 0.25 s`) $\to$ `READY_TO_START` (`wait_for_start_cmd=True`) or `TAKEOFF` |
| `READY_TO_START` | All $N$ odoms fresh | Planner holds idle without issuing pose commands; controllers force motors disabled (`d_armed=False`) | Continuous odom presence supervision; accepts `SET_SPEED` preset | Operator `START_SWARM` / `/swarm/takeoff` $\to$ `TAKEOFF`; missing odom $\to$ `WAITING_ODOM` |
| `TAKEOFF` | Launch release | Vertical quintic lift $(x_{\text{init}}, y_{\text{init}}, z_0 \to z_{\text{base}})$ over `4.0 s` | `6.0 s` setup fault eviction (if enabled); correlated drop | Settled at $z_{\text{base}} \pm 0.08\text{ m}$ $\to$ `ALIGN_CIRCLE` or `ALIGN_LINE` |
| `ALIGN_CIRCLE` | From `TAKEOFF` or `/swarm/set_task(circle_wave)` | `PolarReconfigSpline` (`4.8 s`) to $R(N)$ initial slots (`90°` spacing at $N=4$) | Pairwise 2D separation / `6.0 s` fault monitor; supports `LAND_DRONE` | Settled within `0.08 m` $\to$ `CIRCULAR_WAVE` (fresh wave ramp) |
| `ALIGN_LINE` | From `TAKEOFF` or `/swarm/set_task(line_wave)` | `LineReconfigSpline` (`4.8 s`) to Hungarian non-crossing centered line offsets | `6.0 s` fault monitor; supports `LAND_DRONE` | Settled within `0.08 m` $\to$ `LINE_WAVE` (fresh wave ramp) |
| `CIRCULAR_WAVE` | `ALIGN_CIRCLE` or `RECONFIG_XY` | Smooth $\alpha,\beta,\gamma$ ramp (`2.0 s`), decoupled trapezoidal $\theta_{\text{wave}}$ & $\psi_k$ integration on $R(N)$ | **2D XY guard** ($d_{xy} < 0.40\text{ m}$, 3-tick debounce, `0.45 m` hyst.); fault monitor; `SET_SPEED` | Suspect fault $\to$ `FAULT_FLY_GRACE`; `LAND_DRONE` $\to$ `SINGLE_LAND_HOLD`; `LAND_ALL` $\to$ `LAND` |
| `LINE_WAVE` | `ALIGN_LINE` or `RECONFIG_XY` | Smooth $\alpha,\gamma$ ramp (`2.0 s`), stationary XY + trapezoidal traveling Z wave on $L(N)$ | **3D Euclidean guard** ($d_{3\text{D}} < 0.40\text{ m}$); fault monitor; `SET_SPEED` | Suspect fault $\to$ `FAULT_FLY_GRACE`; `LAND_DRONE` $\to$ `SINGLE_LAND_HOLD`; `LAND_ALL` $\to$ `LAND` |
| `FAULT_FLY_GRACE` | Suspect drone detected (`> 0.40 m`, odom lost, disarmed, `grounded_floor`) | Normal wave progression continues seamlessly for up to `3.0 s` while monitoring recovery | `0.50 s` healthy hysteresis (`< 0.25 m`); rear-end proximity `< 0.45 m` (`2D XY` Circle / `3D` Line) | Recovers $\to$ active wave; `>= 3.0 s` or proximity breach $\to$ `FAULT_HOVER_WAIT` |
| `FAULT_HOVER_WAIT` | Grace elapsed or rear-end proximity triggered | Constant-$\alpha$ smooth deceleration (`0.70 s`) to stationary hover wait (`3.0 s` window) | `0.50 s` recovery hysteresis (`< 0.25 m`); correlated drop check | Recovers $\to$ active wave; `>= 3.0 s` $\to$ evict & `KILL_AND_CLEAR` |
| `KILL_AND_CLEAR` | Hover timeout (`6.0 s`) or manual `KILL_DRONE` | Survivors brake & hold while evicted drone receives disarm (`/{ns}/arm=False`); 3-branch verifier runs | Branch A (`age<=0.3s`, $z\le z_{\text{floor}}$), Branch B (tumble + `1.50 s` wait), Branch C (`2.00 s` timeout) | Branch A/B $\to$ `LEVEL_Z`; Branch C $\to$ `OBSTACLE_HOLD`; 0 survivors $\to$ `COMPLETED` |
| `OBSTACLE_HOLD` | Branch C unverified airborne timeout (`>= 2.00 s`) | Survivors hold $(x,y,z)$ indefinitely; unverified drone kept out of `confirmed_grounded_drones` | Active proximity pillar (`2D XY` in Circle) remains enforced around hovering drone | `CONFIRM_FLOOR_CLEAR` OR natural Branch A drop $\to$ `LEVEL_Z`; `LAND_ALL` $\to$ `LAND` |
| `SINGLE_LAND_HOLD` | `LAND_DRONE(id)` operator command | Step 1 (`0.70 s`): swarm brakes; Step 2: surviving $N-1$ freeze at captured pose, target executes monotonic `eval_safe_land_z_vz` | Vertical APF zeroed on landing drone; controller touchdown latch or planner floor confirm | Target confirmed grounded $\to$ moved to `landed_drones` & `confirmed_grounded_drones` $\to$ `LEVEL_Z` |
| `LEVEL_Z` | Clearance after eviction or solo land | All surviving drones interpolate purely vertically to flat $z_{\text{base}}$ (`1.80 s` Hermite spline) | Fault & correlated-drop supervision remains active | Settled at $z_{\text{base}}$ $\to$ `RECONFIG_XY` ($N \ge 2$) or `DEGRADED_HOVER` ($N=1$) |
| `RECONFIG_XY` | From `LEVEL_Z` | Contract XY formation via `PolarReconfigSpline` or `LineReconfigSpline` (`2.80 s`) to $R(N-1)$ or $L(N-1)$ | Mode-aware separation pause (`< 0.40 m`, resume `>= 0.45 m`, deadlock `> 5.0 s` $\to$ `GLOBAL_FAILSAFE`) | Settled $\to$ active wave (`N >= 2`) or `DEGRADED_HOVER` (`N=1`) |
| `DEGRADED_HOVER` | $N = 1$ survivor with `auto_land_on_single_drone=false` | Single surviving drone hovers steadily at permanent centroid $(x_c, y_c, z_{\text{base}})$ | Waits safely for operator landing command | `LAND_ALL` $\to$ `LAND` |
| `GLOBAL_FAILSAFE` | `>= 2` non-manual faults within `1.50 s`, `RECONFIG_XY > 5.0 s` pause, or `ESTOP` | On correlated drop: `0.70 s` brake to safe hover. On `ESTOP`: immediate motor cut (`swarm_disarmed=True`) | Commands halted on `ESTOP` until `RESET_SESSION` | `LAND_ALL` (if non-ESTOP) $\to$ `LAND`; `RESET_SESSION` $\to$ `WAITING_ODOM` |
| `LAND` | `LAND_ALL`, `/swarm/land`, or `wave_cycles` limit | All active drones descend vertically at $(x_0, y_0)$ via monotonic `eval_safe_land_z_vz` (`<= 0.32 m/s`) | Controllers latch `LANDED` and disarm individually on touchdown | $t \ge T_{\text{land}}$ $\to$ `COMPLETED` |
| `COMPLETED` | Touchdown complete or 0 active drones | All cmd velocities zeroed; motors disabled | Ready for session restart or review | `RESET_SESSION` $\to$ `WAITING_ODOM` |

### 6.3 Detailed Breakdown of Every Safety Mechanism

1. **Dual-Stage 3s+3s Fault Window + Hysteresis + Z-Noise Filter:** Transient spikes are absorbed by `0.50 s` `recovery_hysteresis_sec` (requiring `tracking_error < 0.25 m`, fresh odom, `armed=True`, and airborne status). Single-frame ArUco PnP Z-outliers are rejected by requiring `z <= floor_z_threshold` AND `|vz| <= floor_vz_threshold` continuously for `floor_confirm_sec` (`0.25 s` sim / `0.30 s` hw). Persistent faults escalate from `FAULT_FLY_GRACE` (`3.0 s`) to `FAULT_HOVER_WAIT` (`3.0 s` smooth brake) and immediately promote to `FAULT_HOVER_WAIT` if any airborne peer approaches within `proximity_early_hold_dist` (`0.45 m`).
2. **3-Branch `KILL_AND_CLEAR` Airspace Verification Classifier:** After evicting `clearing_drone_id` and issuing disarm (`/{ns}/arm = False`):
   - **Branch A (Floor Confirmed):** Fresh odom (`age <= 0.30 s`) stays at `z <= floor_z_threshold` with `|vz| <= floor_vz_threshold` for `floor_confirm_sec` AND survivors finished braking $\to$ appends to `confirmed_grounded_drones` and enters `LEVEL_Z`.
   - **Branch B (Killed & Tumbled Mid-Air):** If odom vanishes (`age > 0.35 s`) AND is corroborated by explicit controller `armed == False`, rapid downward fall `vz < -0.50 m/s`, OR monotonically decreasing altitude dropping `>= 0.12 m` across the last 3 post-kill samples $\to$ waits `kill_ballistic_wait_sec = 1.50 s` so tumbling hardware hits the floor out of FOV before clearing airspace into `LEVEL_Z`.
   - **Branch C (`OBSTACLE_HOLD`):** If timeout `kill_airborne_timeout_sec = 2.00 s` expires without floor confirmation or tumble corroboration (e.g., an unresponsive drone hovering stationary at flight altitude), the planner refuses contraction, keeps the drone OUT of `confirmed_grounded_drones` (keeping its separation pillar armed), and latches `OBSTACLE_HOLD` until `CONFIRM_FLOOR_CLEAR` or a delayed Branch A drop.
3. **Solo Soft-Land (`LAND_DRONE` $\to$ `SINGLE_LAND_HOLD`):** Smoothly brakes the formation (`0.70 s`), locks surviving $N-1$ drones at fixed 3D hover poses, descends only `landing_drone` monotonically (`<= 0.32 m/s`) until either controller `/d{id}_armed == False` after `0.75 s` race guard, planner floor persistence, or `t >= T_land + 1.5 s` touchdown, then appends `landing_drone` to both `landed_drones` and `confirmed_grounded_drones` before shrinking to $N-1$.
4. **Circular-Only 2D XY Cylindrical Guard vs. Line 3D Euclidean Guard:** In `circle_wave`, `_min_airborne_separation_xy()` evaluates horizontal $d_{xy} = \sqrt{(x_i - x_j)^2 + (y_i - y_j)^2}$ across ungrounded drones (ignoring $\Delta Z$ so hovering obstacles behave as full vertical floor-to-ceiling exclusion cylinders). Breaches require `3` consecutive ticks (`60 ms` debounce) below `d_safe_xy = 0.40 m` and unfreeze only once $d_{xy} \ge d_{\text{safe,xy}} + 0.05 = 0.45\text{ m}$. Confirmed grounded wrecks in `confirmed_grounded_drones` are exempted (pillar off-switch) so surviving drones can contract overhead safely. `line_wave` preserves exact 3D Euclidean distance $d_{3\text{D}} = \sqrt{\Delta x^2 + \Delta y^2 + \Delta z^2}$.
5. **Rolling `1.50 s` Correlated-Drop Guard:** `SwarmFaultMonitor` tracks timestamps of non-manual fault onsets (`odom_timeout`, `tracking_error`, `grounded_floor`). Whenever $\ge 2$ distinct drones fault within `1.50 s`, the swarm bypasses individual eviction and immediately transitions to `GLOBAL_FAILSAFE` (protecting against camera disconnect or Wi-Fi router brownout).
6. **Dual-Layer Remote E-Stop:** Pressing `REMOTE E-STOP` (`Alt+Shift+X`) publishes `/swarm/emergency_stop` (`Empty`) AND `/swarm/command` (`ESTOP`). Both `unified_healing_swarm` and the low-level controllers (`x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, `pluto_hardware_bridge`) subscribe directly to `/swarm/emergency_stop`, cutting rotor enable topics / sending `T=1000, AUX4=1200` within one `50 Hz` tick even if the planner node crashes.
7. **Webpage-First Start Gate (`READY_TO_START`):** Holding `wait_for_start_cmd:=true` prevents autonomous takeoff on boot; both planner and controllers hold `d_armed=False` until explicit `START_SWARM` ACK under the UI's `3.5 s` watchdog.
8. **Downstream Alarm Masking:** Evicted, landed, and unreceived (`!hasOdom`) drones are cleanly skipped by ROS FaultMonitor, GCS RMS drift KPIs, separation checks, `LOC LOST` timers, Live Graphs (`null` pen-up breaks), and Pre-Flight checks (`evicted_drone_ids`).

---

## 7. Vision, Localization, Simulation & Hardware Control Stack

### 7.1 Overhead ArUco Localization & Odometry Bridge

- **Single/Dual-Camera Simulation & Diagnostics Bridge (`aruco_odometry_bridge.py`):** Detects `DICT_4X4_50` tags using sub-pixel corner refinement (`CORNER_REFINE_SUBPIX`, `adaptiveThreshWinSize 3..31`) compatible across OpenCV 4.6 and 4.7+ (`ArucoDetector`). For $N=4$, uses `/overhead_camera/image` at `[0, 0, 3.048 m]`; for $N \neq 4$, automatically configures dual overhead cameras (`x = ±0.30 m`). Fuses multi-camera detections within `FUSION_WINDOW_SEC = 0.15 s` with `MAX_REPROJ_ERR_PX = 3.5` and subtracts `marker_to_base_z_m = 0.022478 m` offset. Publishes `/{ns}/vision/odom`, `/d{id}_odom`, `/{ns}/pose`, annotated `/overhead_camera/aruco_debug`, and 5 Hz JSON optical telemetry (`/aruco/diagnostics` including glare %, Laplacian sharpness, frozen-frame equality detector, duplicate ID count, Origin tag `ID 100` lock %, and `in_inner_80_fov`). Supports offline `/swarm/mock_fault` testing (`freeze_pose`, `drop_odom`, `tumble_kill`, `ignore_kill`, `recover`) preserving downward fall physics during `tumble_kill`.
- **Hardware Floor-Plane SVD Calibration (`aruco_localization_node.py`):** Solves IPPE-Square PnP (`SOLVEPNP_IPPE_SQUARE`) refined via Levenberg–Marquardt (`solvePnPRefineLM`) with continuous rotation disambiguation (`prev_R`), filters outliers (`MAX_REPROJ_PX = 3.0`, `MAX_JUMP_CM = 45.0`), fits an SVD floor normal plane from `>= 6` resting floor samples (snapping `+Z` upward toward the ceiling lens), rotates XY to Magnetic North (`north_angle_deg`), and applies EMA velocity filtering (`EMA_ALPHA = 0.75`) onto `/d{drone_id}_odom`.
- **Ceiling 16:9 / 4:3 Rectangular Frustum Crest Bounds:** Given ceiling mount $H_{\text{ceil}} = 3.05\text{ m}$ (`10 ft`), peak crest $z_{\text{crest}} = z_{\text{base}} + A$, $\text{HFOV} = 80^\circ$, and aspect $r = W/H$:

$$
X_{\text{half}} = (H_{\text{ceil}} - z_{\text{crest}}) \tan\!\left(\frac{\text{HFOV}}{2}\right), \qquad Y_{\text{half}} = \frac{X_{\text{half}}}{r}, \qquad \tan\!\left(\frac{\text{VFOV}}{2}\right) = \frac{1}{r}\tan\!\left(\frac{\text{HFOV}}{2}\right).
$$

For a circular orbit of radius $R$ or Y-aligned line wave, vertical $Y_{\text{half}}$ on a `16:9` USB webcam (`r = 1.778`) is `1.778x` tighter than horizontal `X_half` — which both the planner and `preflight_validator_core.py` validate explicitly.

> **[TEAM DATA PENDING | ID: DP-01 | Owner: Vision]** Exact arena ceiling mount height, physical USB camera `camera_calibration.npz` intrinsics matrix ($f_x, f_y, c_x, c_y$) and distortion coefficients ($k_1, k_2, p_1, p_2, k_3$), and verified floor plane SVD RMS fit error (`cm`) & camera tilt angle (`deg`) recorded via `pluto_localization/calibrate_camera.py` / `aruco_localization_node.py`.

### 7.2 Gazebo Multi-Drone Controller (`x3_swarm_gazebo_controller.py`)

Runs deterministically at `50.0 Hz`, converting world target pose $\mathbf{p}_d$ and analytical feedforward $\mathbf{v}_{\text{ff}}$ into body-frame Gazebo `Twist` velocity commands on `/{ns}/gazebo/command/twist`:

$$
\mathbf{v}_{\text{world}} = \mathbf{v}_{\text{ff}} + \mathbf{K}_p \odot (\mathbf{p}_d - \mathbf{p}) + \mathbf{K}_i \odot \mathbf{I}_{\text{pos}} + \mathbf{K}_d \odot \frac{\Delta \mathbf{e}_p}{\Delta t} + \mathbf{v}_{\text{rep}},
$$

with gains $\mathbf{K}_p = [1.8, 1.8, 2.0]$, $\mathbf{K}_i = [0.06, 0.06, 0.10]$ (clamped $\pm 0.25$), $\mathbf{K}_d = [0.28, 0.28, 0.28]$, yaw proportional gain $1.5$ ($\omega_z \in [-0.8, 0.8]\text{ rad/s}$), and smooth 3D APF inter-drone repulsion (`repulsion_radius = 0.55 m`, `repulsion_gain = 0.45`) computed strictly across healthy airborne peers (`not evicted`, `not landed`, `enabled`). Enforces `READY_TO_START` / `WAITING_ODOM` idle-on-pad shutdown (`drone_enabled=False`, `d_armed=False`), dual-mode eviction (`/enable=False` rotor cut OR `-1.5 m/s` velocity drop fallback), vertical APF + climb suppression during landing, and `0.25 s` `LANDED` touchdown latch (`z <= 0.12 m`, `|vz| < 0.08 m/s`).

### 7.3 Physical Pluto 1.2 Hardware Stack, MagisV2 MSP Protocol & PX4 Bridge

- **Cascaded Thrust-Vectoring & MagisV2 RC Scaling (`pluto_cascaded_rc_controller.py` & `trajectory_controller_node.py`):** Runs at `50.0 Hz` for `m = 0.058 kg` Pluto 1.2 airframes:
  1. IIR velocity estimation ($\alpha = 0.20$) + Stage 1 outer Position PI ($\mathbf{K}_{p,\text{pos}}=[2.0, 2.0, 3.2]$, $\mathbf{K}_{i,\text{pos}}=[0.08, 0.08, 0.15]$) + Stage 2 inner Velocity PID ($\mathbf{K}_{p,\text{vel}}=[3.2, 3.2, 4.5]$, $\mathbf{K}_{i,\text{vel}}=[0.30, 0.30, 0.60]$, $\mathbf{K}_{d,\text{vel}}=[0.02, 0.02, 0.04]$) producing bounded world acceleration $\mathbf{a}_{\text{world}}$ ($a_{xy} \in [-4.5, 4.5]$, $a_z \in [-0.8 g, 6.0]$).
  2. Yaw-level frame rotation (`ENU -> Level Frame C`) and exact 3D thrust-vectoring inversion yielding body desired angles $(\phi_d, \theta_d)$ clamped to `max_bank_angle_deg = 20.0°` and thrust $T_d = m \sqrt{a_{\text{fwd}}^2 + a_{\text{left}}^2 + (a_z + g)^2}$ (`max 0.96 N`).
  3. Linear MagisV2 ANGLE-mode RC mapping (`rc_per_deg = 5.0 us/deg`, `rc_hover = 1500`, `k_thrust_rc = 550.0 us/N`, `kp_yaw_rc = 4.0 us/deg`, `AUX4 arm = 1500`, `AUX4 disarm = 1200`, `is_auto_pilot_on = False`). Includes `0.5 s` odom-loss hover hold followed by gentle open-loop descent (`rc_hover - 60`).
- **MSP v1 Socket Layer & Hardware Bridge (`Protocol.py`, `Communication.py`, `PlutoNode.py`, `pluto_hardware_bridge.py`):** Connects to each ESP8266 flight controller over TCP `PORT = 23` (`TCP_NODELAY = 1`) via Wi-Fi STA IPs (`pluto_config_wifi.py`), draining RX bytes to prevent lwIP ZeroWindow stalls and servicing `PlutoNode` at `0.022 s` (`~45.5 Hz`). `pluto_hardware_bridge.py` adds a non-blocking `connect_ex` + `select` socket pool supporting `host[:port]` (Docker Airlink proxies) and multi-dongle source binding (`ip[:port]@iface`), plus a 4-stage `DISARMED -> PRE_ARM (T=1000, AUX4=1000, 0.10s) -> ARMING_LATCH (T=1000, AUX2=1500, AUX4=1500, 0.32s) -> ARMED` state machine (required because MagisV2 rejects arming if throttle $> 1100\text{ us}$).

| MSP Command (Decimal ID) | Direction | Payload & Signed Decoding / Scaling (`Protocol.py` & `preflight_config.yaml`) |
|---|---|---|
| `MSP_RAW_IMU` | FC $\to$ GCS | `acc_x, acc_y, acc_z` (`s16 / 512.0` $\times g$); `gyro_x, gyro_y, gyro_z` (`s16 / 16.4` $\to$ dps); `mag_x, mag_y, mag_z` (`s16`) |
| `MSP_ATTITUDE` | FC $\to$ GCS | `roll`, `pitch` (`s16 / 10.0` deg), `yaw` (`s16` deg `0..359` / wrapped) |
| `MSP_ALTITUDE` | FC $\to$ GCS | `alt` (`s32 / 100.0` m), `vario` (`s16` cm/s) |
| `MSP_ANALOG` | FC $\to$ GCS | Extended 1S LiPo voltage (`mV / 1000.0` V; SoC clamped `(V - 3.35)/(4.20 - 3.35) * 100`), `current_ma`, `mah_drawn`, `rssi` |
| `MSP_RC` / `MSP_MOTOR` / `MSP_ACC_TRIM` | FC $\to$ GCS | 8x `u16` live RC channels, 8x `u16` motor outputs `[1000..2000]`, 2x `s16` accelerometer trim offsets |
| `MSP_SET_RAW_RC` (`200`) | GCS $\to$ FC | 8x `uint16 LE` clamped `[1000..2000]` (`[R, P, T, Y, AUX1..AUX4]`) via `$M<` XOR checksum framing |
| `MSP_SET_MOTOR` (`214`) | GCS $\to$ FC | 8x `uint16 LE` Primus V5 M5–M8 bench spin slots `[4, 5, 6, 7]` (`HARD_MAX_MOTOR_TEST_PWM = 1300 us`, `2000 ms` max) |

- **PX4 Offboard Bridge (`px4_rpyt_bridge.py`):** Converts ENU/FLU attitude & normalized thrust (`hover_throttle = 0.60`) into PX4 NED/FRD `VehicleAttitudeSetpoint` (`phi_FRD = +phi_FLU`, `theta_FRD = -theta_FLU`, `psi_NED = wrap_pi(pi/2 - psi_ENU)`, `thrust_body = [0, 0, -clip(hover * T_d / mg, 0, 1)]`) with `1.5 s` pre-arm setpoint streaming prior to OFFBOARD + ARM.

> **[TEAM DATA PENDING | ID: DP-02 | Owner: Hardware]** Physical Pluto 1.2 bench hover throttle PWM (`us`), steady-state current draw (`mA`), 1S LiPo load-sag curve (`4.20 V -> 3.60 V`) across a 7.5 min flight window, and multi-drone STA IP mapping table (`d1..d4` router DHCP reservations + RSSI dBm vs range).

### 7.4 Backend Pre-Flight Validator (`preflight_validator_core.py` & `preflight_validator_node.py`)

- **6 Validation Domains:** (1) Comms Heartbeat (`age`, alive status), (2) IMU & Gyro Integrity (`UnitNormalizationAdapter` converting MagisV2 integer LSBs to SI $\text{m/s}^2$ / $\text{dps}$ vs SI Gazebo, `2.0 s` sliding ring buffer detecting frozen SPI/I2C registers, NaN values, `> 3° / 7°` floor tilt, and `||a||` gravity check after `2.5 s` warmup hysteresis + arm latching), (3) Power (`1S LiPo` voltage & fleet spread `<= 0.15 V`), (4) Vision/Optics (`25 Hz` FPS, ID 100 Origin lock `>= 90%`, `80%` FOV placement, `cam_imu_skew <= 10°`, `yaw_sigma <= 2°`, tag size mismatch `<= 4 mm`, frozen-frame bit equality), (5) Swarm Geometry (`floor_spacing >= 0.50 m` nominal / `0.40 m` crit, and `evaluate_formation_algorithm` projecting $N \to N-1 \to 2$ across `16:9`/`4:3` crest FOV + bank angle + geofence), and (6) Operator/Motor Sign-offs (`4` physical checkboxes + M5–M8 clearance).
- **4-Layer ROS 2 Graph Pipeline Audit (`2 Hz`):** Inspects 4 edges (`Vision -> Traj`, `Traj -> Ctrl`, `Ctrl -> FC / Sim`, `GCS & E-Stop`), verifying: (1) Topology (at least 1 non-observer publisher & subscriber), (2) Single-Owner Enforcement (rejects duplicate publishers on control edges while allowing multi-pub on `/swarm/emergency_stop`), (3) DDS QoS Compatibility (`_check_qos_pair_compatible` catching `BEST_EFFORT` pub $\to$ `RELIABLE` sub mismatch), and (4) Live Data-Plane `Hz` & Age (while exempting dormant/command edges from false `0 Hz` alarms).
- **Disarmed-Only Primus V5 `M5–M8` Motor Test Orchestrator:** Listens on `/swarm/motor_test`, aborts immediately if ANY active non-evicted drone reports `armed == True` or `tilt > 25.0°`, clamps PWM strictly $\le 1300\text{ us}$ and duration $\le 2000\text{ ms}$, dispatches atomic `SPIN` / `STOP` JSON payloads to `/d{id}_motor_test` (`sequential_gap_ms = 250` on swarm sequential runs), and clears all motors cleanly on `/swarm/emergency_stop`.

<!-- code-ref: src/ground_control/ground_control/preflight_validator_node.py :: PreFlightValidatorNode -->

---

## 8. Web Portal (GCS Cockpit) — Exhaustive Inventory of All Abilities & Mechanisms

### 8.1 Frontend Architecture & Performance Engineering

- **4-Layer Separation (`config -> services -> store -> components`):** All topic templates, thresholds, validator limits, profile presets, and tour definitions live strictly in `src/config/`, isolated from `wsClient.ts` / `topicAdapter.ts` / `mockSimulator.ts` / `flightRecorder.ts`, centralized Zustand state (`swarmStore.ts` + `analytics.ts` + `validatorEngine.ts`), and React 18 UI components.
- **High-Rate Rendering Pipeline:** High-frequency ROS packets (`25`–`50 Hz`) mutate pre-allocated float rings inside the singleton `telemetryBuffer` (`TRAIL_HISTORY_POINTS = 140`, `Z_WAVEFORM_HISTORY_POINTS = 360`, 30 s continuous graph ring `300` samples @ `10 Hz`) with zero React re-renders per packet; Three.js `useFrame` reads buffers directly at 60 FPS, while UI cards and KPI tiles sample store snapshots at `10 Hz`.
- **100% Offline Bundle & Light Studio Theme:** Built locally via Vite 5.4 (`tsc -b && vite build`) with zero external fonts or CDNs (`react 18.3.1`, `three 0.169.0`, `@react-three/fiber 8.17`, `@react-three/drei 9.117`, `zustand 4.5.5`, `lucide-react 0.460`). High-contrast `#F0F7FF` daylight palette (`#FFFFFF` cards, `#0284C7` Electric Blue, `#059669` Emerald, `#D97706` Amber, `#E11D48` Coral Red) ensures indoor arena readability. Topic mappings persist cleanly under `localStorage['swarm_gcs_topic_config_v1']`.

### 8.2 Complete Feature-by-Feature Abilities Catalog

| Module / Component | Capability / Control | Exact User Workflow & Visual Feedback | Underlying Mechanism / Store & Wire Binding |
|---|---|---|---|
| **1. `TopCommandBar.tsx`** | Source Switcher (`LIVE WS` / `MOCK`), Mode Switcher (`Task 1: Line Wave` / `Task 2: Circular Wave`), Clock/Cycle/Hz badges, FSM Stepper, Pre-Flight Pill, `Live Graphs`, `CSV`, `Topics`, `Config`, `? Tour`, `REMOTE E-STOP` | Displays `WS OK / RETRY / WS OFF` + `NA Hz` before packets arrive (`NA` clock & cycles in idle Live mode). FSM bar dynamically swaps 5-stage stepper (`WAIT > TAKEOFF > ALIGN > WAVE > LAND`) for pulsing `OBSTACLE HOLD`, `LANDING X3_k`, `READY TO START`, or `AWAITING ODOM (N)`. Pre-Flight Pill shows **GREEN** (`PRE-FLIGHT READY`: 0 req + 0 opt issues), **YELLOW** (`PRE-FLIGHT CAUTION (K)`: 0 req issues, $K$ optional), or **RED** (`VALIDATION REQUIRED` / `WARMUP %` / `PRE-FLIGHT WARNING (K)`), plus `LATCHED` badge once armed. `? Tour` appears exclusively in `MOCK` mode. Single-click Coral Red `REMOTE E-STOP` (`Alt+Shift+X`) works anywhere immediately. | `requestSourceSwitch` & `requestModeSwitch` invoke `ArmedDroneGuardModal` if any drone is armed, then `TransitionOverlay` (`Stop -> Flush -> Restart`). Pre-Flight tone computed via `evaluateTopBarGateSummary` combining backend hops, camera, swarm, algo, `4` physical checks, and `N` motor `PASS` states. E-Stop publishes `/swarm/emergency_stop` + `/swarm/command ESTOP`. |
| **2. `MissionControlStrip.tsx`** | `Start Swarm` button, `3.5 s` Watchdog Banners, Mid-Wave Speed Pills, Guarded `ARM/DISARM`, Mission Stage buttons, `Hover / Freeze`, `Restart Sim`, `OBSTACLE_HOLD` / `SINGLE_LAND_HOLD` Bars, Mock Fault Injectors | `Start Swarm` highlights Emerald when `READY_TO_START` (`Running` badge once airborne). Clicking dispatches `START_SWARM` with a `3500 ms` closed-loop timer surfacing **6 exact Coral Red banners**: `WS_DISCONNECTED`, `ALLOWLIST_LOCKED`, `PLANNER_OFFLINE`, `WAITING_ODOM`, `REJECTED_ACK`, or `TIMEOUT_3_5S`. **Speed Pills (`0.5x | 0.75x | 1.0x | 1.25x`)** pulse while ramping (`0.60 s`) and show live effective `Tw` & `Tr` (`NA` before live telemetry). `ARM SWARM` requires 2-step confirmation within `3.0 s`. `OBSTACLE_HOLD` surfaces a pulsing Coral banner with `Land Surviving Drones` (`LAND_ALL`) and 2-step `Confirm Floor Clear` (`4.0 s` window). `SINGLE_LAND_HOLD` renders a live altitude/phase progress strip. Mock mode reveals 6 Fault Sim buttons (`Freeze (3s+3s)`, `Drop Odom`, `Instant Kill`, `Tumble Kill (Branch B)`, `Ignore Kill (Branch C)`, `Drift Spike`). | `requestStartSwarm()` validates connection/allowlist/heartbeat/odom + Pre-Flight Green gate (invoking `PreFlightOverrideModal` if not Green) before publishing `START_SWARM`. `setWaveSpeed` clamps `[0.25, 1.50]` and dispatches `SET_SPEED`. |
| **3. `VizStage.tsx`, `Arena3D.tsx`, `Circle2DView.tsx`, `Line2DView.tsx`** | Interactive 3D Three.js Arena + Mode-Locked 2D Projections | `Arena3D` provides Isometric, Side Elevation, and Top-Down camera presets, 4m arena floor grid, geofence wireframe box, 10 ft camera FOV frustum pyramid, dashed planned paths, translucent setpoints, solid quadrotors with yaw arrows, fading `140`-pt trails, color-coded drift tethers (`<5cm` green, `5-15cm` amber, `>15cm` coral), Live **`Awaiting Drone Telemetry (NA)`** overlay before packets, suppressed `!hasOdom` phantoms, dimmed `[LANDED]` ground markers, and pulsing Coral vertical **2D XY hazard pillars** (`d_safe_xy`) during `OBSTACLE_HOLD`. `Circle2DView` shows live morphing orbit rings (`0.80 -> 0.65 -> 0.50 m`), $90^\circ/120^\circ/180^\circ$ spokes, `OBSTACLE HOLD` pillars, and a live `Z(t)` phase-sync waveform. `Line2DView` shows $(s_k, z_k)$ vertical wave envelope + `3D` separation beams. | Reads `telemetryBuffer` directly inside `requestAnimationFrame` / Three.js `useFrame` (zero 60 FPS React overhead). Geofence/FOV breach flags evaluate active mode constraints continuously. |
| **4. `CameraPanel.tsx`** | Native-Aspect Overhead MJPEG Viewport | Connects to MJPEG `video_server` (`:8080/stream`), lets operators select discovered image topics (e.g., `/overhead_camera/aruco_debug`, `/overhead_camera/image`), tune `5..30 FPS`, width, quality, toggle `Fit` vs `1:1 Native` pixels with zero distortion (`aspectRatio` locked to true natural dimensions or profile `4:3`/`16:9`), toggle the **`80% Safe FOV`** floor placement guide, or view a perspective-projected synthetic ArUco canvas in Mock mode. | Reconnects `<img>` cleanly on stream errors; computes floor perspective scale dynamically using `computeVisibleFootprintAtHeight`. |
| **5. `SwarmHealthPanel.tsx` & `EventConsole.tsx`** | Live Safety KPIs & Filterable Audit Log | Displays RMS drift, Peak drift, **`Min Separation`** with live **`2D XY` (Circular) vs `3D` (Line)** badge, geofence/FOV status chips, and ArUco Lock % — displaying strict `NA` with zero false red alerts until real packets arrive. `EventConsole` (`250`-entry ring) filters by `ALL / ALERTS / COMMANDS / FSM` and stamps `START_SWARM`, `START_FAILED`, `SET_SPEED`, `LAND_DRONE`, `KILL_BRANCH_*`, `OBSTACLE_HOLD`, `CONFIRM_FLOOR_CLEAR`, `ESTOP`, and pre-flight overrides. | `evaluateSwarmTelemetry()` ignores evicted/landed/unreceived drones and matches planner `2d_xy` vs `3d_euclidean` separation rules identically. |
| **6. `DroneFleetSection.tsx`** | Auto-Scaling Per-Drone Telemetry & Individual Controls | Automatically switches between rich Detailed Cards ($N \le 4$) and Compact Expandable Table rows ($N = 5\dots10$). Enforces strict `fmtNum` `NA` vs genuine `0.00`, per-axis `ΔX / ΔY / ΔZ` drift bars, 1S LiPo voltage + remaining percentage (`4.20–3.35 V`) + `450 s` flight timer, localization Hz/age heartbeats, closed-loop RC/cmd feedback, lifecycle badges (`AWAITING TELEMETRY`, `READY`, `ACTIVE`, `MONITORING`, `KILLING Xs`, `LANDING`, `LANDED`, `OBSTACLE HOLD`, `EVICTED`), plus per-drone 2-step **Land**, 2-step **Kill / Disarm**, **Cancel Fault**, and **Confirm Floor Clear** buttons. | Binds `landSingleDrone`, `killOrEvictDrone`, `cancelActiveFault`, and `confirmFloorClear` directly to `/swarm/command` JSON actions. |
| **7. `PreFlightValidatorModal.tsx` & Subcomponents** | 6-Domain Workspace, Pipeline Strip, Motor Bench, Tag Card & Algo Dry-Run | Header controls profile switcher (`sim_circular_x3`, `hardware_pluto`, `sim_aruco_line`), Mock scenario dropdown (`7` built-in scenarios including `2.5 s` warmup), clickable Warnings feed jumping straight to failing tabs/hops, untrimmed `Possible Cause` diagnostics, JSON Certificate export, and Launch Readiness footer. **Tab 1 (`Sensors`):** 4-layer clickable ROS **Pipeline Health Strip** (`PipelineHealthStrip.tsx` inspecting Topology, Single-Owner, QoS, Live Hz/Age), per-drone IMU/Gyro/Battery/RC/Skew cards, Embedded native-aspect camera placement preview (`80%` FOV), **Tag Verification Card** (`TagVerificationCard.tsx` with physical size `mm`, nose-stripe `+X` check, and 4 physical sign-offs). **Tab 2 (`Motors`):** Interactive SVG Primus V5 `M5–M8` layout (`MotorTestWorkbench.tsx`), disarmed-only interlock banner, safe `1080–1250 us` (`1300 us` backend cap) PWM & `300–2000 ms` duration sliders, Single Motor / Single Drone / Full Swarm (`Sequential` or `Simultaneous`) spin triggers, emergency `STOP ALL MOTORS`, and per-drone `PASS/FAIL` sign-off. **Tab 3 (`Algo`):** Live $N \to N-1 \to 2$ table, `1:1` isotropic XY/VFOV frustum + $Z$-crest canvas, and 1-click **`Auto-Fit Params to 10ft FOV`** solver button (`handleFitCrestToFov`). | Dispatches `/swarm/preflight_ack`, `/swarm/preflight_dryrun`, and `/swarm/motor_test`; synchronizes `tag_size_m` dynamically via WebSocket & Mock engine. |
| **8. `PreFlightOverrideModal.tsx`** | Advisory / Critical Takeoff Bypass Gate | Intercepts `ARM`, `TAKEOFF`, or `START_SWARM` whenever Pre-Flight Pill $\neq$ `GREEN`; displays categorized warnings + `Possible Cause` + `Fix`, highlights primary `Return to Pre-Flight` (routing straight to first failing tab), requires explicit risk checkbox before enabling `Proceed Anyway — Acknowledge Risk`, and records `preflight_override = 1` to Event Console & CSV. | Triggered by `requestGuardedFlightAction` and `requestStartSwarm`; skips re-prompting only after operator signs confirmation checkbox. |
| **9. `ArmedDroneGuardModal.tsx` & `TransitionOverlay.tsx`** | Active-Flight Switch Lock & Buffer Flush Veil | `ArmedDroneGuardModal` halts Mode/Source switches whenever any vehicle reports `armed == true` in Live mode, listing armed IDs and executing an immediate global E-Stop upon confirmation. `TransitionOverlay` locks the viewport (`4.2 s` watchdog) through `STEP 1/3 STOPPING -> STEP 2/3 FLUSHING -> STEP 3/3 RESTARTING` so trailing packets cannot corrupt the new mode. | Coordinated via `sessionEpoch` & `ingestSuspended` semaphore inside `swarmStore.ts` to drop stale in-flight WS packets. |
| **10. `ContinuousTelemetryGraphModal.tsx`** | 5-Tab 30 s Live Oscilloscope & Window CSV Export | Streams `300` rolling samples (`10 Hz`) with crosshair hover tooltips, drone filter pills, `Pause/Resume Live`, dynamic threshold reference guides, pen-up canvas line breaks on `null` (`NA`) telemetry, and `19`-column `Export Window CSV`. **Exact 5 Tabs:** (1) `1. IMU Attitude (R/P/Y)` ($\pm 3^\circ/\pm 7^\circ$ guides, yaw toggle); (2) `2. Position & Alt (Z/X/Y)` (`Floor 0.30 m`, `Crest`, `Geofence` guides + target dashed overlays); (3) `3. Drift & Separation d_min` (`5 cm / 15 cm` drift + `d_safe 0.40 m` separation plots); (4) `4. 1S LiPo & Vision Hz` (`3.90 V / 3.75 V` battery + `20 Hz / 10 Hz` odom rate); (5) `5. Speed & RC Throttle` (`1.50 m/s` cap + `<= 1050 us` idle & `1500 us` hover throttle guides). | `StudioTimeSeriesCanvas` plots DPR-scaled HTML5 canvas strokes breaking paths cleanly across `null` entries; exports `swarm_live_graphs_30s_*.csv`. |
| **11. `flightRecorder.ts` & `PostFlightSummaryModal.tsx`** | 44-Column CSV Logger & Post-Flight Scorecard | Clicking `CSV` records every simulation/live sample tick (`swarm_flight_*.csv`), then opens `PostFlightSummaryModal` summarizing flight duration, RMS/Peak drift, $d_{\min}$, Localization Uptime %, and fault count, with CSV & JSON event downloads (`swarm_events_*.json`). **Exact 44 CSV Columns:** `t_sec, mode, fsm_stage, fsm_sh_state, drone_id, drone_status, target_radius_m, target_line_length_m, slot_angle_deg, slot_line_offset_m, wave_phase_deg, x, y, z, tx, ty, tz, dx, dy, dz, err_3d, swarm_rms_drift_cm, vx, vy, vz, speed_mps, roll_deg, pitch_deg, yaw_deg, cmd_vx, cmd_vy, cmd_vz, rc_roll, rc_pitch, rc_throttle, rc_yaw, battery_v, battery_pct, loc_hz, odom_age_ms, min_sep_m, loc_ok, preflight_verdict, preflight_override`. | `csvCell()` preserves missing `null` fields cleanly as `NA` while numeric `0` formats strictly as `0`. |
| **12. `ConfigMapperDrawer.tsx` & `AllTopicsInspectorDrawer.tsx`** | 7-Section Topic Mapper & Live ROS Topic Inspector | `ConfigMapperDrawer` persists 7 editable runtime config blocks: (1) Hardware/Sim Presets (`sim_circular_x3`, `sim_aruco_line`, `hardware_pluto`, `custom`), (2) Two-Lane WS/MJPEG URLs, (3) Drone Namespaces & ArUco IDs (`1..10`), (4) `{ns}` Telemetry Templates, (5) Flight Command & Safety Bindings, (6) Dot-Notation JSON Extractors, and (7) Pre-Flight Validator Endpoints. `AllTopicsInspectorDrawer` shows every discovered ROS 2 topic/type, live Hz rate, filter search, `Pause JSON`, and collapsible raw JSON payload inspection. | Backed by `localStorage` persistence (`swarm_gcs_topic_config_v1`) and `ConfigurableTopicAdapter` so zero React component hardcodes ROS paths. |
| **13. `OnboardingTour.tsx`, `tourConfig.ts` & `mockSimulator.ts`** | 13-Step Interactive Walkthrough & Full-Parity Offline Physics Engine | **OnboardingTour:** Opt-in Mock-only toggle rendering up to 3 `clip-path: path(evenodd, ...)` frosted-blur cutouts (`resolveNonOverlappingRects()` 2 px trimming), permanently unblurred & unshielded `REMOTE E-STOP` + `Stop Tour`, `500 ms` `easeInOutCubic` click-scroll + background scroll lock (preserving internal scroll on validator/config/quick-jump menus), Pattern 1 (`bottom-bar` on Step 4) & Pattern 2 (`left-dock` on Step 12), auto-opening panels, narrow-viewport skip rules, and multi-track support (`cockpit` enabled; `validator`, `config` scaffolded). **`mockSimulator.ts`:** Replicates 50 Hz physics, `READY_TO_START`, smooth `0.25x..1.50x` speed ramps, 3s+3s recovery/eviction, Branches A/B/C (`OBSTACLE_HOLD` + `CONFIRM_FLOOR_CLEAR`), `SINGLE_LAND_HOLD`, Circular 2D XY proximity freezes, and Pre-Flight fault scenarios natively in TypeScript. | State stored in `swarmStore.tour`; Step-13 uses `anchors: ['topics-btn', 'remote-estop']` ensuring E-Stop stays physically clickable throughout the walkthrough. |

**Exact 13 Steps of the `cockpit` Walkthrough (`tourConfig.ts`):**
1. `source-mode` (Setup) — Telemetry Source (`LIVE WS` vs. `MOCK`, `source-switcher`)
2. `formation-mode` (Setup) — Single Active Swarm Mode & 2D XY / 3D Separation (`mode-switcher`)
3. `fsm-stepper` (Setup) — Live Unified FSM & State Badges (`fsm-stepper`)
4. `preflight-gate` (Setup, `bottom-bar`, auto-opens Pre-Flight modal) — 3-Color Readiness Gate (`preflight-pill`, `preflight-modal`)
5. `mission-controls` (Flight) — `Start Swarm` Gate, Speed Scaling & Conditional Recovery Bars (`mission-controls`)
6. `fault-sim` (Flight) — 3-Branch Self-Healing & Fault Simulator (`mock-fault-injectors`)
7. `viz-stage` (Viz) — 3D Arena & 2D Projection Stage (`viz-stage`)
8. `camera-panel` (Viz) — Native-Aspect Overhead Camera (`camera-panel`)
9. `health-events` (Telemetry) — Swarm Health KPIs (`2D XY` / `3D`) & Event Audit (`swarm-health`, `event-console`)
10. `fleet-section` (Telemetry) — Drone Fleet Telemetry, Per-Drone Land & Kill (`fleet-section`)
11. `graphs-csv` (Telemetry) — Live Continuous Graphs & 44-Col CSV (`live-graphs-btn`, `csv-btn`)
12. `config-mapper` (Config & Safety, `left-dock`, auto-opens Config drawer) — 7-Section Runtime Config & Topic Mapper (`config-btn`, `config-drawer`)
13. `topics-estop` (Config & Safety) — All Topics Inspector & Unshielded `REMOTE E-STOP` (`topics-btn`, `remote-estop`)

<!-- code-ref: src/ground_control/web_portal/src/config/tourConfig.ts :: TOUR_TRACKS -->

---

## 9. Verification Suite, Test Coverage & Operational Runbook

### 9.1 Automated Test Suite & Static Check Inventory

| Suite / Tool | Location | Verified Test Cases / Checks | Pass Criteria Verified in Code |
|---|---|---|---|
| **Self-Healing & Geometry Unit Suite** (`pytest`, `19` test functions) | `src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py` | Radius scaling & chord clearance; branch-cut slots; polar/wave finite-diff feedforward; `3s+3s` + early-hold proximity; `0.50 s` hysteresis recovery; ArUco Z-noise persistence; `1.50 s` correlated two-drop `GLOBAL_FAILSAFE`; Hermite $C^1$ continuity; monotonic landing `<= 0.32 m/s`; Line Wave contraction & Hungarian 2-opt assignment; mid-wave `SET_SPEED` `[0.25, 1.50]` ramp + FD accuracy; Branch A / Branch B / Branch C (`OBSTACLE_HOLD`); `SINGLE_LAND_HOLD` (Circle & Line); `READY_TO_START` gate & missing-odom block; Circular 2D XY 3-tick debounce vs Line 3D Euclidean; `confirmed_grounded_drones` pillar off-switch | Pure-Python sub-second execution asserting $\text{error} < 10^{-4}$ against analytical FD, exact FSM states, zero trajectory crossings, and zero floor/separation violations |
| **Headless ROS 2 Multi-Node E2E Suite** (`pytest` / `unittest`, `2` multi-scenario integrations) | `src/circular_wave_sim/circular_motion/test_headless_ros2_e2e.py` | **Circular Wave (`Scenarios 1–5`):** `READY_TO_START` idle pad hold ($z < 0.15\text{ m}$), `START_SWARM -> CIRCULAR_WAVE`, `SET_SPEED 0.75x` ($T_{\text{wave}}=8.0\text{ s}$), `LAND_DRONE(X3_2)` keeping survivors within `< 2.5 cm` drift before $120^\circ$ shrink, `ignore_kill(X3_3) -> OBSTACLE_HOLD -> CONFIRM_FLOOR_CLEAR` -> $180^\circ$ shrink, `tumble_kill(X3_4)` Branch B -> `DEGRADED_HOVER`. **Line Wave (`Scenario 6`):** `3d_euclidean` verify, `LAND_DRONE`, `LAND_ALL`, instant `ESTOP -> GLOBAL_FAILSAFE` | Spawns real `aruco_odometry_bridge`, `unified_healing_swarm`, and `x3_swarm_gazebo_controller.py` sub-processes over DDS cleanly with full assertion pass criteria |
| **Pre-Flight Validator Unit Suite** (`pytest`, `7` test functions) | `src/ground_control/test/test_preflight_validator.py` | MagisV2 (`512 LSB/g`, `16.4 LSB/dps`) vs Gazebo SI unit normalization; IMU tilt/frozen bus/NaN/warmup/hysteresis & arm latch; cam-IMU skew & wrapped yaw offset; floor pairwise spacing offender identification; `16:9` VFOV crest clip detection; Primus V5 `MSP_SET_MOTOR` packet build, `> 1300 us` reject, armed reject & `> 25°` tilt invalidation; 4-layer ROS pipeline Topology/Owner/QoS/Hz audit | Pure-Python unit checks + mock pipeline edge matrix |
| **Offline CLI Trajectory Validator** | `src/circular_wave_sim/circular_motion/preflight_circular_wave_validator.py` | Numerically rolls out $N=4 \to 3 \to 2 \to 1$ Line & Circular kinematics, polar/line contraction, landing slope, and crest FOV bounds; generates `circular_wave_validation.png` | Verifies zero safety breaches before Gazebo or hardware flight |
| **Web Portal TypeScript & Offline Bundle** | `src/ground_control/web_portal/` | `npx tsc --noEmit` & `npm run build` (`tsc -b && vite build`) | Strict TS 5.6 zero errors; zero external runtime URLs |

> **[TEAM DATA PENDING | ID: DP-03 | Owner: Controls]** Empirical Gazebo 4-drone steady-state execution logs (`swarm_flight_circle_wave_*.csv` and `swarm_flight_line_wave_*.csv`) evaluated via `evaluate_rubric_metrics.py`: measured RMS formation tracking error (`cm`), peak 3D drift (`cm`), Z-wave Pearson phase correlation ($r$), minimum separation margin (`m`), and post-landing disarm latency.

> **[TEAM DATA PENDING | ID: DP-04 | Owner: Controls]** Full-stack Gazebo Vision (`localization:=vision`) self-healing transition timings measured on 3s+3s Freeze, Drop-Odom, Tumble-Kill (Branch B), and Solo Soft-Land runs (comparing simulated physical drop vs. headless E2E).

> **[TEAM DATA PENDING | ID: DP-05 | Owner: Hardware]** Physical Pluto 1.2 flight logs (44-col CSV exports from GCS) documenting real arena localization uptime (%), ArUco reprojection error (`px`), hover hold RMS drift (`cm`), Wave RMS drift (`cm`), self-healing recovery under physical prop-wash/kill switch, and 1S LiPo voltage vs flight duration.

### 9.2 Verified Operational Runbook (CLI Commands)

```bash
# ==============================================================================
# MODE A: Full Gazebo Harmonic Simulation + Unified Swarm + Two-Lane GCS + Portal
# ==============================================================================
# Terminal 1 (ROS 2 + Gazebo + Unified Planner + Two-Lane GCS Bridges)
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim unified_swarm_live.launch.py \
  headless:=false task:=circular_wave wait_for_start_cmd:=true d_safe_xy:=0.40

# Terminal 2 (100% Offline React/Three.js Web Portal @ http://127.0.0.1:5173)
cd src/ground_control/web_portal
npm run dev

# ==============================================================================
# MODE B: Standalone Offline Mock / Pre-Flight Bench (Zero Gazebo / Zero Hardware)
# ==============================================================================
# Terminal 1: Two-lane GCS + Synthetic Pre-Flight Scenario Generator
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py \
  port:=8765 video_port:=8080 mock_preflight:=true mock_scenario:=all_pass

# Or open the Web Portal directly in Browser and switch Top Bar toggle to [MOCK]
# with full physics, Pre-Flight Scenarios, and opt-in [? Tour] walkthrough.

# ==============================================================================
# MODE C: Physical Pluto 1.2 Hardware Stack (Airlink / Wi-Fi STA Arena)
# ==============================================================================
# 1. Start MSP socket drivers & telemetry servers for d1..d4
ros2 launch plutodrone plutodrone.launch.py drone1_ip_address:=<IP1> drone2_ip_address:=<IP2> drone3_ip_address:=<IP3> drone4_ip_address:=<IP4>
ros2 launch plutoserver drone_comb.launch.py

# 2. Calibrate overhead ArUco SVD floor plane (press 'P' at >=6 spread points)
ros2 launch pluto_localization aruco_localization.launch.py drone_id:=1 marker_id:=0 camera_index:=2

# 3. Launch 50 Hz MagisV2 cascaded controller + Unified Planner + Hardware Pre-Flight GCS
ros2 run circular_wave_sim pluto_cascaded_rc_controller --ros-args -p localization_source:=pluto -p num_drones:=4
ros2 run circular_wave_sim unified_healing_swarm --ros-args -p localization_source:=pluto -p wait_for_start_cmd:=true -p floor_z_threshold:=0.15
ros2 launch ground_control ground_control.launch.py profile:=hardware_pluto num_drones:=4

# ==============================================================================
# MODE D: Baseline Graded 4-Drone Run vs. Self-Healing Resilience Demo
# ==============================================================================
# Baseline protection (strict 4-drone trajectory tracking, zero automatic eviction):
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim unified_swarm_live.launch.py enable_self_healing:=false task:=line_wave

# Self-healing resilience demonstration:
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim unified_swarm_live.launch.py enable_self_healing:=true task:=circular_wave
```

### 9.3 Arena Deployment & Rapid Troubleshooting Matrix

| Symptom / Failure Alert | Verified Root Cause | Immediate Remediation |
|---|---|---|
| **Coral Banner: `WS_DISCONNECTED`** | `websocket_server` not running or non-localhost origin header rejected (`1008`) | Launch `ground_control.launch.py` and access UI strictly via `http://127.0.0.1:5173` / `http://localhost:5173` |
| **Coral Banner: `ALLOWLIST_LOCKED`** | `/swarm/command` omitted from `publish_allowlist` param | Ensure `ground_control.launch.py` default allowlist includes `/swarm/command` or restart with default launch |
| **Coral Banner: `TIMEOUT_3_5S`** | Planner stuck in `WAITING_ODOM` or ROS clock paused in Gazebo | Verify Gazebo simulation play button / `/clock` running and `missing_odom_drones == []` |
| **`OBSTACLE_HOLD` Latched Mid-Flight** | Killed drone ignored disarm and remained hovering past `2.00 s` (`Branch C`) | Visually confirm airspace clear or land remaining fleet via `Land Surviving Drones`, then double-click `Confirm Floor Clear` |
| **ArUco Z-Noise / `origin_lock` Loss** | Overhead arena LED glare, wrong `marker_size_m`, or occluded Tag `100` | Check `glare_clipped_pct` / `tag_size_sync` in Pre-Flight Tab 1; align printed tag `mm` in `TagVerificationCard` |
| **`imu_level` CRITICAL (`> 7 deg`)** | Slanted floor tile, uneven battery strap, or uncalibrated accelerometer trim | Re-seat battery cleanly flat or send `MSP_ACC_CALIBRATION` on level surface |
| **Pipeline Hop QoS Mismatch** | Publisher `BEST_EFFORT` feeding `RELIABLE` subscriber (`evaluate_pipeline_edge`) | Inspect exact failing edge in `PipelineHealthStrip` and align ROS 2 QoS profiles |
| **Pluto Refuses `ARM` (`AUX4=1500`)** | `rc_throttle > 1100 us` when `AUX4` transitions high, or 1S LiPo brownout | Route through `pluto_hardware_bridge` 4-stage `PRE_ARM` (`T=1000, AUX4=1000`), verify resting battery `>= 3.90 V` |

---

## 10. Master Roll-Up Index of Pending Team Inputs & Figures

### Table A — `[TEAM DATA PENDING]` Roll-Up

| ID | Target Report & Section | Owner | Exact Data Needed | How to Collect / Source Columns |
|---|---|---|---|---|
| **DP-01** | 25p §4 (Vision) & 10p §2 | Vision | Arena ceiling height (`m`), physical webcam intrinsics (`camera_matrix`, `dist_coeffs`), SVD floor plane fit RMS (`cm`), camera tilt (`deg`) | Save `.npz` from `calibrate_camera.py` + stdout from `aruco_localization_node.py` (`Floor plane from N points \| fit RMS ...`) |
| **DP-02** | 25p §5 (Hardware) & 10p §3 | Hardware | Pluto 1.2 bench hover throttle PWM (`us`), steady current (`mA`), 1S LiPo voltage-sag curve, multi-drone STA IP + RSSI log | Log `/d{id}_fc_status` (`battery_v`, `current_ma`, `rc_channels`, `rssi`) over 7.5 min hover |
| **DP-03** | 10p §4 (Baseline Results) | Controls | Steady-state Gazebo Line Wave & Circular Wave 44-col CSV metrics (mean/p95 `err_3d`, Z-wave correlation $r$, min sep `min_sep_m`) | Record GCS `CSV` in Gazebo Live mode, run `evaluate_rubric_metrics.py` |
| **DP-04** | 10p §5 (Self-Healing Tests) | Controls | Gazebo `localization:=vision` self-healing transition latencies (3s+3s, Branch A/B/C, `SINGLE_LAND_HOLD` drift `cm`, 2D XY hold) | Record GCS `CSV` + `swarm_events_*.json` across fault injection runs |
| **DP-05** | 10p §6 (Physical Flight Proof) | Hardware | Physical 1–4 Pluto flight 44-col CSV telemetry (RMS drift, ArUco lock %, reproj px, self-healing hardware cutover, landing smoothness) | Record GCS `CSV` during `hardware_pluto` flights (`t_sec, err_3d, loc_hz, odom_age_ms, min_sep_m, battery_v`) |

### Table B — `[FIGURE PENDING]` & Ready Assets Roll-Up

| ID | Target Report | Type | Caption & Required Visual Content | Status |
|---|---|---|---|---|
| **FIG-01** | 25p §3 | Mermaid Diagram | End-to-End 4-Tier System Architecture Block Diagram | Ready — Embedded in Section 4.1 |
| **FIG-02** | 25p §3 | Mermaid Diagram | Two-Lane Data vs. Safety Command Flow (`:8765` / `:8080`) | Ready — Embedded in Section 4.2 |
| **FIG-03** | 25p §4 | Mermaid Diagram | Complete 18-State Unified FSM Transition Graph | Ready — Embedded in Section 6.1 |
| **FIG-04** | 10p §1 | Plot (PNG) | Offline Kinematics Validation Plot (`N=4->3->2->1` polar contraction, speed ramp, zero-bounce landing slopes) | Auto-Script (`ros2 run circular_wave_sim preflight_validator --task both` $\to$ `circular_wave_validation.png`) |
| **FIG-05** | 10p §4 | Plot (PNG) | 4-Panel Rubric Performance Plots (Line vs Circle Tracking CDF, Z-Wave Sync, ArUco Error, Separation) | Auto-Script (`evaluate_rubric_metrics.py` $\to$ `rubric_evaluation_plots.png`) |
| **FIG-06** | 25p §6 / 10p §3 | GCS Screenshot | Light Studio GCS Cockpit during Active `CIRCULAR_WAVE` with 3D Frustum, Orbit Radar, `2D XY` KPI & Live 5-Tab Graphs | > **[FIGURE PENDING \| ID: FIG-06 \| Type: GCS]** Capture high-res screenshot of `127.0.0.1:5173` showing active 4-drone wave + open Live Graphs modal |
| **FIG-07** | 25p §6 | GCS Screenshot | Pre-Flight Validator Suite (`PipelineHealthStrip`, Primus V5 `M5–M8` Motor Bench, and `16:9` Algo Dry-Run Preview) | > **[FIGURE PENDING \| ID: FIG-07 \| Type: GCS]** Capture screenshots of Validator Tabs 1, 2, and 3 |
| **FIG-08** | 10p §5 | Gazebo + GCS Shot | Self-Healing `OBSTACLE_HOLD` Banner & Vertical Hazard Pillar vs. `SINGLE_LAND_HOLD` Survivor Freeze | > **[FIGURE PENDING \| ID: FIG-08 \| Type: Gazebo]** Capture side-by-side Gazebo viewport + GCS `Arena3D` during `Branch C` / `SINGLE_LAND_HOLD` |
| **FIG-09** | 10p §6 | Hardware Photo | Physical Arena Test Rig: Overhead Camera Rig, Origin Tag `ID 100`, & 4 Pluto 1.2 Quadrotors in Formation | > **[FIGURE PENDING \| ID: FIG-09 \| Type: Hardware]** Capture clean arena setup photograph with no identifiable faces, team logos, or facility signage |

### Table C — Teammate Section-Mapping Cheat Sheet

| Target Deliverable | Target Chapter | Primary Source Sections in `TECH_DOC_NOTES.md` | Pending Action Items |
|---|---|---|---|
| **25-Page Technical Documentation** | Ch. 1: Executive Summary & Requirements | §1.1–§1.3, §0.1 | Condense key differentiators |
| **25-Page Technical Documentation** | Ch. 2: System Architecture & Communication Contracts | §4.1–§4.5 (`FIG-01`, `FIG-02`) | Direct copy of Mermaid + topic/JSON tables |
| **25-Page Technical Documentation** | Ch. 3: Mathematical Formulation (Waves, Splines, Landing) | §5.1–§5.5, §3.1 | Copy verbatim LaTeX derivations & excerpts |
| **25-Page Technical Documentation** | Ch. 4: Unified 18-State FSM & Multi-Layer Safety | §6.1–§6.3, §3.2 (`FIG-03`, `ED-04`..`ED-11`) | Direct copy of FSM + 8 safety analyses |
| **25-Page Technical Documentation** | Ch. 5: Localization, Controllers & Hardware MSP Stack | §7.1–§7.4, §3.3–§3.5 | Fill `DP-01`, `DP-02` once arena calibration & hover logs run |
| **25-Page Technical Documentation** | Ch. 6: Ground Control Station & Pre-Flight Engineering | §8.1–§8.2, §3.6 (`FIG-06`, `FIG-07`) | Capture `FIG-06`, `FIG-07` screenshots |
| **25-Page Technical Documentation** | Ch. 7: Design Evolution & Engineering Trade-Offs | §2.1–§2.2 (`ED-01`..`ED-16`) | Direct selection from Trade-Off Matrix |
| **10-Page Performance & Testing Report** | §1–§2: Methodology, Benchmarks & Offline Verification | §9.1–§9.2, §3 (`FIG-04`) | Run `preflight_circular_wave_validator.py` for `FIG-04` |
| **10-Page Performance & Testing Report** | §3–§4: Simulation Quantitative Analysis (Tasks 1 & 2) | §5, §9.1 (`DP-03`, `FIG-05`) | Fill `DP-03` CSV numbers + generate `FIG-05` plots |
| **10-Page Performance & Testing Report** | §5: Fault-Tolerance & Edge-Case Validation | §6.3, §9.1 (`DP-04`, `FIG-08`) | Fill `DP-04` latencies + capture `FIG-08` |
| **10-Page Performance & Testing Report** | §6: Physical Pluto 1.2 Hardware Flight Results & Runbook | §7.3, §9.2–§9.3 (`DP-02`, `DP-05`, `FIG-09`) | Fill `DP-02`, `DP-05` + capture `FIG-09` |
