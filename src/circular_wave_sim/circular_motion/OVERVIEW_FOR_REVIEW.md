# Technical Overview & Architecture Guide: Multi-Drone Circular Rotating Wave Stack

This document provides an end-to-end engineering breakdown of the 4-drone (scalable `N`-drone) **Circular Rotating Wave** simulation, localization, trajectory generation, and closed-loop control stack in `circular_wave_sim`. It is structured so every design decision, mathematical equation, safety mechanism, and cross-branch adaptation can be explained clearly during technical reviews.

---

## 1. End-to-End System Architecture

The runtime pipeline separates **sensing/localization**, **high-level trajectory planning**, **low-level closed-loop drift/collision control**, and **Gazebo physics actuation** into modular ROS 2 nodes:

```text
+-------------------------------------------------------------------------+
|                    Gazebo Harmonic Physics & Sensors                    |
|  - 4x Pluto-scaled X3 Quadrotors (X3_1 .. X3_4, 59 g, 16 cm width)      |
|  - Top-mounted DICT_4X4_50 ArUco Markers (IDs 0 .. 3)                   |
|  - Single Centered 10 ft (3.048 m) Overhead Cam (/overhead_camera/image)|
|    for N = 4 (R = 0.60 m); Dual Cameras for N != 4 (R >= 0.80 m)        |
|  - Native OdometryPublisher (/model/X3_i/odometry @ 50 Hz)              |
+-------------------+---------------------------------+-------------------+
                    | (ros_gz_bridge)                 | (ros_gz_bridge)
                    v                                 v
      /overhead_camera[_2]/image              /<ns>/odometry (Sim GT)
                    |                                 |
                    v                                 |
+---------------------------------------+             |
|       aruco_odometry_bridge.py        |             |
|  - Dual-cam SOLVEPNP_IPPE_SQUARE PnP  |             |
|  - Radial-distance confidence fusion  |             |
|  - Interactive OpenCV HUD (R / N / L) |             |
+-------------------+-------------------+             |
                    |                                 |
                    v                                 |
            /<ns>/vision/odom                         |
                    \                                 /
                     +---------------+---------------+
                                     | (selectable via localization_source:=sim|vision)
                                     v
            +-------------------------------------------------+
            |       circular_structure_generator.py           |
            |  - 5-Stage FSM (WAITING_ODOM -> TAKEOFF ->      |
            |    ALIGN_CIRCLE -> CIRCULAR_WAVE -> LAND)       |
            |  - Non-crossing minimum-chord slot assignment   |
            |  - Quintic splines & symmetric wave envelope    |
            |  - 250 ms watchdog & 0.40 m 3D collision freeze |
            +-----------------+---------------+---------------+
                              |               |
        /<ns>/target_pose (50 Hz)       /<ns>/cmd_vel (50 Hz feedforward)
                              \               /
                               v             v
            +-------------------------------------------------+
            |        x3_swarm_gazebo_controller.py            |
            |  - 3D PID position loop + feedforward velocity  |
            |  - Pairwise APF repulsion (d < 0.55 m)          |
            |  - World-to-body yaw rotation + saturation      |
            +-------------------------+-----------------------+
                                      |
                        /<ns>/gazebo/command/twist
                                      | (ros_gz_bridge)
                                      v
                  Gazebo MulticopterVelocityControl Plugin
```

---

## 2. What Fixed the Original 1-Drone vs. 4-Drone Gazebo Mismatch

### Root Cause
1. On `feat/swarm-circular-wave`, `src/drone_sim/launch/x3_sim.launch.py` and `src/drone_sim/worlds/multicopter_velocity_control.sdf` were still identical to `main`, spawning only a single unnumbered `X3` model (`1.5 kg`, `47 cm`) and bridging only `/X3/gazebo/command/twist` (with zero odometry bridge!).
2. Meanwhile, the 4-drone models (`X3_1`..`X3_4`) on `origin/feature/four-drone-swarm` had two subtle Gazebo Harmonic incompatibilities:
   - They referenced `libignition-gazebo-odometry-publisher-system.so` (`ignition::gazebo::systems::OdometryPublisher`), which was deprecated in Gazebo Harmonic (`gz-sim8`, ROS 2 Jazzy) in favor of `gz-sim-odometry-publisher-system` (`gz::sim::systems::OdometryPublisher`).
   - `X3_3/model.sdf` still had unscaled `1.5 kg` inertial/motor parameters while `X3_1`, `X3_2`, and `X3_4` had Pluto-scaled `0.059 kg` parameters.
   - `ros_gz_bridge` mapped odometry to `/X3_i/odom`, whereas `circular_structure_generator.py` subscribed to `/X3_i/odometry`.

### Resolution Applied
1. **Uniform Pluto-Scaled Quadrotor Models (`models/X3_1` .. `X3_4`):** Standardized all 4 drones to identical `59 g`, `16 cm` physical parameters with unique `DICT_4X4_50` ArUco markers (`ID 0..3`), local COLLADA meshes, Gazebo Harmonic's `gz-sim-odometry-publisher-system` at `50 Hz`, and `/X3_i/gazebo/command/twist` velocity inputs.
2. **4-Drone World & Single Centered Overhead Camera (`worlds/swarm_four.sdf`):** Spawns all 4 drones (`X3_1`..`X3_4`) in a non-crossing `0.84 m x 0.84 m` square (`(+-0.42, +-0.42, 0.08)`) around `(0, 0)` beneath a **single centered `10 ft` (`3.048 m`) ceiling camera** (`(0.0, 0.0, 3.048)`) paired with a reduced `R = 0.60 m` 4-drone orbit so all 4 quadrotors stay comfortably inside a single lens frustum (`R_max = 0.76 m`) even at the `z = 1.60 m` wave crest while keeping pairwise separation `>= 0.849 m` (`> 2x d_safe`). For `num_drones != 4`, `swarm_world_generator.py` preserves dual overlapping cameras and `R >= 0.80 m`.
3. **Bidirectional Bridge (`config/gz_bridge_swarm.yaml`):** Bridges `/clock`, `/overhead_camera/image`, `/X3_i/gazebo/command/twist`, `/X3_i/enable` (for immediate Gazebo `MulticopterVelocityControl` rotor cutoff on Remote E-Stop / Disarm), `/X3_i/odometry`, `/X3_i/odom`, and `/X3_i/imu`.
4. **Orphan-Free Launcher (`scripts/start_gazebo.sh` & `launch/x3_sim.launch.py`):** Cleans up lingering `gz sim server` / `gz sim gui` processes on start and exit, staggers Server -> GUI startup so Ogre2 cameras initialize cleanly, and supports `num_drones:=N`, `localization:=sim|vision`, `show_hud:=true|false`, and `headless:=true|false`.

---

## 3. Key Features Analyzed & Adapted from Teammate Branches

### A. Adapted from `origin/feature/four-drone-swarm`
1. **Pluto 1.2 Physical Scaling (`16 cm` width, `59 g` mass):** Matched airframe scale (`0.16 / 0.47`), rotor force/moment constants, and top-mounted ArUco marker geometry (`0.095319 m` black border width, `0.022478 m` above `base_link`).
2. **Dual 10 ft Overhead Camera Setup & Weighted Multi-Camera PnP Fusion:** `aruco_odometry_bridge.py` runs `cv2.solvePnP(..., SOLVEPNP_IPPE_SQUARE)` across both overhead cameras, transforms optical poses to world `base_link` poses (`p_base = p_marker - R_wb * [0, 0, z_offset]^T`), and fuses multi-camera detections within a `150 ms` window weighted by `1 / (0.20 + d^2)` (prioritizing whichever camera sees the marker closer to its optical axis).
3. **Selectable Localization Feedback (`localization:=sim|vision`):** Both `circular_structure_generator.py` and `x3_swarm_gazebo_controller.py` switch cleanly between Gazebo ground truth (`/<ns>/odometry`) and overhead ArUco vision (`/<ns>/vision/odom`).
4. **Non-Crossing Optimal Slot Assignment:** In `WAITING_ODOM`, drones are sorted counterclockwise by their ground polar angle `atan2(y_0 - y_c, x_0 - x_c)` around the locked centroid `(x_c, y_c)`, and the cyclic shift minimizing total squared chord distance to perimeter slots `theta_k = k * (2*pi/N)` is selected—guaranteeing zero trajectory crossings from any spawn layout.
5. **Pairwise Artificial Potential Field (APF) Repulsion:** `x3_swarm_gazebo_controller.py` applies a smooth repulsive velocity correction whenever `d_ij < 0.55 m`, actively steering vehicles apart before the hard `d_safe = 0.40 m` safety freeze is ever reached.
6. **Dynamic `N`-Drone World Generator (`scripts/swarm_world_generator.py`):** Automatically generates `X3_1 .. X3_N` models, world SDF, and bridge YAML whenever `num_drones != 4` (`1..50`).
7. **Symmetric Quintic Wave Envelope & Multi-Burst Motor Stop:** Ramps the vertical wave smoothly both **in** (at `CIRCULAR_WAVE` entry) and **out** (before `LAND`), and sends 5 bursts of zero `Twist` on shutdown so rotors never keep spinning.

### B. Adapted from `origin/feat/swarm-aruco-line-wave`
1. **Interactive OpenCV Overhead Vision & Wave HUD (`aruco_odometry_bridge.py`):**
   - **Left Pane:** Live dual-camera 10 ft overhead feeds with detected ArUco bounding boxes, projected 3D target bullseyes, and drift error vectors.
   - **Right Pane:** Active FSM stage indicator, real-time scrolling Z-wave altitude graph `Z_i(t)`, per-drone telemetry cards (`AR-LOCK` / `SIM-GT` status, XYZ position, 3D tracking error), and clickable **`[RESTART (R)]`**, **`[RANDOMIZE (N)]`**, and **`[LAND (L)]`** buttons (also bound to keyboard keys `R`, `N`, `L`).
2. **One-Click Simulation Reset & Randomized Scattered Spawns:** Clicking **`[RANDOMIZE (N)]`** calls Gazebo's `/world/swarm_four/control` and `/world/swarm_four/set_pose` services in a background worker thread, scatters all 4 drones to collision-free random floor positions/yaws inside the camera FOV, and broadcasts `/swarm/reset` so the swarm automatically re-locks its centroid, computes a new non-crossing circular assignment, takes off, and forms the rotating wave without restarting any terminal.
3. **Automatic Gazebo `|<<` Clock-Rollback Detection:** All stateful nodes track per-drone message simulation timestamps (`header.stamp`). If the user clicks Gazebo's built-in `|<<` reset button (`t_sim < prev_t_sim - 0.5 s`), the nodes automatically clear PID integrals, idle motors for `0.55 s` while drones settle on the floor, and restart from `WAITING_ODOM`.
4. **Staggered Server-First Gazebo Launcher (`scripts/start_gazebo.sh`):** Prevents zombie `gz sim server` processes from publishing duplicate odometry across runs and forces `QT_QPA_PLATFORM=xcb` for reliable Ogre2 + Qt rendering.

---

## 4. Deep-Dive Module Reference (For Technical Q&A)

### 4.1 `circular_structure_generator.py` — Finite State Machine & Kinematics
- **State 0 — `WAITING_ODOM`:** Waits until all `N` drones publish finite odometry, locks formation center `(x_c, y_c) = mean(x_0, y_0)`, and runs `_assign_non_crossing_slots()`.
- **State 1 — `TAKEOFF` (`4.0 s`):** Climbs vertically from `(x_0, y_0, z_0)` to `(x_0, y_0, z_base)` using a 5th-order minimum-jerk polynomial:
  - `s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5`, `tau in [0, 1]`
  - `ds/dt = (30*tau^2 - 60*tau^3 + 30*tau^4) / T`
  This guarantees zero velocity and zero acceleration at both `tau = 0` and `tau = 1`.
- **State 2 — `ALIGN_CIRCLE` (`5.0 s`):** Interpolates each drone along a 3D quintic spline from `(x_0, y_0, z_base)` to its assigned perimeter slot `(x_c + R*cos(theta_k), y_c + R*sin(theta_k), z_base)` and waits until tracking error settles (`<= 0.08 m`, bounded by a `1.5 s` timeout buffer for offline mock testing).
- **State 3 — `CIRCULAR_WAVE`:** Integrates orbital phase `phi_orb` and wave phase `phi_wave` incrementally by `dt` (so a safety freeze pauses phase cleanly without teleporting drones when resumed!):
  - `theta_k(t) = phi_orb(t) + k * (2*pi/N)`
  - `x_k(t) = x_c + R * cos(theta_k(t))`
  - `y_k(t) = y_c + R * sin(theta_k(t))`
  - `z_k(t) = z_base + alpha(t) * A * sin(phi_wave(t) - k * (2*pi/N))`
  Because `phi_orb` advances `+omega_rot * dt` while the vertical wave phase subtracts `k * (2*pi/N)`, the vertical crest travels seamlessly around the rotating ring, creating a 3D rotating saddle wave.
  Analytical feedforward velocities are exact time derivatives (including the product-rule `dalpha/dt` term during smooth wave ramp-in and ramp-out!).
- **State 4 — `LAND` (`4.0 s`):** Triggered after smooth wave ramp-out (`max_wave_duration` or `/swarm/land`), descending smoothly via a quintic spline to `z = 0.05 m` before zeroing velocities in `COMPLETED`.
- **50 Hz Safety Guards:**
  1. **Telemetry Watchdog (`250 ms`):** Holds last commanded position with zero velocity if any drone's odometry age exceeds `0.25 s`.
  2. **3D Pairwise Separation Guard (`0.40 m`):** Evaluates all `N*(N-1)/2` Euclidean 3D distances every `20 ms`; if any `d_ij < 0.40 m`, freezes `phi_orb` and `phi_wave` integration and commands hover hold.
  3. **10 ft Ceiling Camera Frustum Check:** Verifies at startup that `R <= min(single_cam_y, dual_cam_x)` at peak crest `z_base + amplitude = 1.60 m`.

### 4.2 `x3_swarm_gazebo_controller.py` — Closed-Loop Control Law
Computes world-frame velocity command for each drone at `50 Hz`:
```text
v_world = v_feedforward + Kp * e_pos + Ki * clip(int(e_pos dt)) + Kd * (de_pos / dt) + v_APF
```
Then rotates planar velocity `(vx_w, vy_w)` into the quadrotor's body frame using actual yaw `psi` from odometry:
```text
vx_body =  cos(psi) * vx_w + sin(psi) * vy_w
vy_body = -sin(psi) * vx_w + cos(psi) * vy_w
```
clamps horizontal/vertical speeds to actuator bounds (`1.5 m/s` XY, `1.2 m/s` Z), adds proportional yaw hold `wz = Kp_yaw * wrap_pi(psi_target - psi)`, and publishes `/<ns>/gazebo/command/twist`.

### 4.3 `pluto_cascaded_rc_controller.py` — 2-Stage Cascaded Thrust-Vectoring & MagisV2 RC
For physical 56–59 g nano-quadrotors running MagisV2 `ANGLE`-mode firmware (and PX4 attitude bridges), runs at `50 Hz`:
1. **Position-Only IIR Velocity Estimator (`alpha = 0.20`):** Filters backward finite-difference camera velocities to suppress pixel differentiation jitter.
2. **Stage 1 Outer Position PI + Velocity FF + APF Repulsion:**
   `v_cmd = clip(v_d + Kp_pos * e_p + Ki_pos * clip(I_p) + v_APF, -1.5, 1.5)`
3. **Stage 2 Inner Velocity PID + Acceleration FF:**
   `a_cmd = acc_ff + Kp_vel * e_v + Ki_vel * clip(I_v) + Kd_vel * de_v/dt`
   (Velocity integral `I_v` rejects steady 1S LiPo battery voltage sag and aerodynamic drag.)
4. **Exact Nonlinear 3D Thrust-Vectoring Inversion (`W -> C -> B`):**
   - Rotates `(ax, ay)` into yaw-aligned level Frame C (`a_fwd`, `a_left`) and clamps `az_eff = max(az, -0.8*g)`.
   - Computes `D = sqrt(a_fwd^2 + a_left^2 + (az_eff + g)^2)`, `T_d = m * D`, `theta_d = arcsin(a_fwd / D)`, `phi_d = atan2(-a_left, az_eff + g)` (clamped to `+-25 deg`).
5. **Outputs:** Publishes `(roll_rad, pitch_rad, thrust_N)` on `/<ns>/attitude_thrust_sp`, 8-channel `[1000..2000]` MSP RC on `/<ns>/magis_rc`, and native `/drone_command` (`PlutoMsg`) whenever `custom_msgs` is present.

### 4.4 `px4_rpyt_bridge.py` — ENU/FLU to PX4 NED/FRD Offboard Attitude Bridge
Converts `/<ns>/attitude_thrust_sp` and ENU yaw into PX4's **World NED / Body FRD** convention:
- `phi_FRD = +phi_FLU`, `theta_FRD = -theta_FLU`, `psi_NED = wrap_pi(pi/2 - psi_ENU)`
- `thrust_body_FRD = [0.0, 0.0, -clip(hover_throttle * T_d / (m * g), 0.0, 1.0)]`
- Streams `OffboardControlMode(attitude=True)` and `VehicleAttitudeSetpoint` with `BEST_EFFORT` + `TRANSIENT_LOCAL` QoS and executes `1.5 s` pre-arm streaming before sending `DO_SET_MODE(OFFBOARD)` and `ARM` when `px4_msgs` is sourced, while always mirroring standard ROS 2 topics `/<ns>/px4_ned/attitude_setpoint` and `/<ns>/px4_ned/thrust_z`.

### 4.5 `preflight_circular_wave_validator.py` — Offline Mathematical Verification
Simulates `24.0 s` (`2` full orbital revolutions, `4` wave periods) analytically for `N = 4` (`R = 0.60 m`, single-camera mode) and verifies:
- Minimum 3D pairwise separation: **`0.849 m`** (`>= 0.40 m` threshold — `> 2.1x` safety margin)
- Peak linear speed: **`0.444 m/s`** (`<= 1.50 m/s` limit)
- Peak linear acceleration: **`0.367 m/s^2`** (`<= 2.00 m/s^2` limit)
- Vertical envelope: **`[1.00 m, 1.60 m]`** inside the single centered `3.05 m` ceiling frustum (`R = 0.60 m <= 0.76 m`)
- Saves `circular_wave_validation.png`.
