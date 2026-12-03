# In-Depth Technical & Mathematical Reference: Fault-Tolerant, Self-Healing Multi-UAV Circular Rotating Wave Stack

This document provides a complete engineering, mathematical, control-theoretic, and systems integration breakdown of the **Resilient Self-Healing Circular Rotating Wave** stack (`4 -> 3 -> 2 -> 1`, generalizable to any initial $N \ge 2$). Every equation, kinematic derivative, state-machine transition condition, safety interlock, Gazebo physics mechanism, and Ground Control wire contract is documented to match the exact production implementation on disk.

---

## Table of Contents

1. [End-to-End Modular System Architecture](#1-end-to-end-modular-system-architecture)
2. [Environment Prerequisites & `requirements.txt` Setup](#2-environment-prerequisites--requirementstxt-setup)
3. [Pure-Python Ring Geometry & Analytical Kinematics (`ring_geometry.py`)](#3-pure-python-ring-geometry--analytical-kinematics-ring_geometrypy)
   - 3.1 [Dynamic Collision-Safe Radius Schedule & Camera Frustum Bounds](#31-dynamic-collision-safe-radius-schedule--camera-frustum-bounds)
   - 3.2 [Branch-Cut Safe Wrapping & Minimum-Displacement CCW Cyclic Slot Solver](#32-branch-cut-safe-wrapping--minimum-displacement-ccw-cyclic-slot-solver)
   - 3.3 [Quintic Minimum-Jerk & C1 Velocity-Continuous Cubic Hermite Splines](#33-quintic-minimum-jerk--c1-velocity-continuous-cubic-hermite-splines)
   - 3.4 [Exact Analytical Polar & Decoupled Product-Rule Wave Kinematics](#34-exact-analytical-polar--decoupled-product-rule-wave-kinematics)
4. [Deterministic 50 Hz Swarm Fault Monitor (`fault_monitor.py`)](#4-deterministic-50-hz-swarm-fault-monitor-fault_monitorpy)
   - 4.1 [Four Orthogonal 50 Hz Fault Triggers & ArUco Z-Noise Persistence Filter](#41-four-orthogonal-50-hz-fault-triggers--aruco-z-noise-persistence-filter)
   - 4.2 [Recovery Hysteresis (`0.50 s` Anti-Flapping Gate)](#42-recovery-hysteresis-050-s-anti-flapping-gate)
   - 4.3 [Rear-End Proximity Collision Guard (`< 0.45 m`) — Timing Derivation](#43-rear-end-proximity-collision-guard--045-m--timing-derivation)
   - 4.4 [Correlated Multi-Drone Infrastructure Guard (`1.50 s` Rolling Window)](#44-correlated-multi-drone-infrastructure-guard-150-s-rolling-window)
5. [Sequential `3s + 3s` Self-Healing Finite State Machine (`circular_structure_generator.py`)](#5-sequential-3s--3s-self-healing-finite-state-machine-circular_structure_generatorpy)
   - 5.1 [Complete FSM Transition Graph](#51-complete-fsm-transition-graph)
   - 5.2 [State-by-State Invariants & Mid-Spline Interruption Handling](#52-state-by-state-invariants--mid-spline-interruption-handling)
   - 5.3 [Complete ROS 2 Parameter Reference](#53-complete-ros-2-parameter-reference)
6. [Lean JSON Control & State Wire Contract (`/swarm/command` & `/swarm/state`)](#6-lean-json-control--state-wire-contract-swarmcommand--swarmstate)
7. [Downstream Actuation, Gazebo True-Kill Physics & Vision Bridges](#7-downstream-actuation-gazebo-true-kill-physics--vision-bridges)
   - 7.1 [Velocity-Command Ownership & Zero Publisher Collision](#71-velocity-command-ownership--zero-publisher-collision)
   - 7.2 [Gazebo `MulticopterVelocityControl` Hover-Lock Root Cause & True-Kill Fix](#72-gazebo-multicoptervelocitycontrol-hover-lock-root-cause--true-kill-fix)
   - 7.3 [Overhead ArUco Vision Localizer & `/swarm/mock_fault` Harness](#73-overhead-aruco-vision-localizer--swarmmock_fault-harness)
   - 7.4 [2-Stage Cascaded Thrust-Vectoring MagisV2 RC & PX4 NED/FRD Bridges](#74-2-stage-cascaded-thrust-vectoring-magisv2-rc--px4-nedfrd-bridges)
8. [Offline Multi-Ring Pre-Flight Verification & Automated Test Results](#8-offline-multi-ring-pre-flight-verification--automated-test-results)

---

## 1. End-to-End Modular System Architecture

To guarantee deterministic testability and strict separation of concerns, pure mathematical kinematics and fault state machines are decoupled from ROS 2 middleware (`zero rclpy imports` in `ring_geometry.py` and `fault_monitor.py`):

```text
+-----------------------------------------------------------------------------+
|                      Gazebo Harmonic Physics & Sensors                      |
|  - 4x Pluto-scaled X3 Quadrotors (X3_1 .. X3_4, 59 g, 16 cm width)          |
|  - Top-mounted DICT_4X4_50 ArUco Markers (IDs 0 .. 3)                       |
|  - Single Centered 10 ft (3.048 m, 80 deg HFOV) Overhead Ceiling Camera     |
|  - MulticopterVelocityControl (/gazebo/command/twist + /enable rotor cut)   |
+---------------------+-----------------------------------+-------------------+
                      | (ros_gz_bridge)                   | (ros_gz_bridge)
                      v                                   v
        /overhead_camera[_2]/image                /<ns>/odometry (Sim GT)
                      |                                   |
                      v                                   |
+-----------------------------------------+               |
|         aruco_odometry_bridge.py        |               |
|  - solvePnPGeneric + LM refinement      |               |
|  - Upright-normal R_cam[2,2]<=0 gate    |               |
|  - /swarm/mock_fault offline harness    |               |
+---------------------+-------------------+               |
                      |                                   |
              /<ns>/vision/odom                           |
                      \                                   /
                       +----------------+----------------+
                                        | (localization_source := sim | vision | pluto)
                                        v
        +---------------------------------------------------------------+
        |     circular_structure_generator.py / unified_healing_swarm.py  |
        |  Imports:                                                     |
        |    * ring_geometry.py  (polar splines, CCW slots, wave FF)    |
        |    * fault_monitor.py  (50 Hz triggers, hysteresis, guards)   |
        |  Outputs (ACTIVE drones only — halted instantly on eviction): |
        |    * /<ns>/target_pose (PoseStamped @ 50 Hz, frame='world')   |
        |    * /<ns>/cmd_vel     (Twist @ 50 Hz analytical feedforward) |
        |    * /d<k>_trajectory_setpoint (Odometry @ 50 Hz)             |
        |    * /swarm/state      (String JSON @ 10 Hz + event/ACK push) |
        |  Inputs:                                                      |
        |    * /swarm/command    (String JSON: KILL_DRONE, CANCEL_FAULT)|
        +-----------------------+-----------------------+---------------+
                                |                       |
                                v                       v
        +-----------------------------------------------+---------------+
        |                 x3_swarm_gazebo_controller.py                 |
        |  - 3D PID position loop + world v_ff + active-only APF        |
        |  - True Eviction / Kill Isolation:                            |
        |      * Clears cached target_pose & ff_twist immediately       |
        |      * Cuts /<ns>/enable = False when bridged (gravity drop)  |
        |      * Or commands vz = -1.5 m/s until z < 0.15 m if unbridged|
        +-------------------------------+-------------------------------+
                                        |
                          /<ns>/gazebo/command/twist & /<ns>/enable
```

---

## 2. Environment Prerequisites & `requirements.txt` Setup

### 2.1 System & ROS 2 Dependencies (`apt`)
- **ROS 2 Distro:** ROS 2 Jazzy (Ubuntu 24.04, Python 3.12) or ROS 2 Humble (Ubuntu 22.04, Python 3.10; all Python modules strictly avoid Python 3.11+ `|` union type syntax).
- **Required System Packages:**
  ```bash
  sudo apt update
  sudo apt install -y \
    python3-pip python3-venv python3-colcon-common-extensions python3-rosdep \
    ros-${ROS_DISTRO:-jazzy}-ros-gz ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
    ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge ros-${ROS_DISTRO:-jazzy}-cv-bridge \
    nodejs npm
  ```

### 2.2 Python Dependencies (`requirements.txt`)
Install via a virtual environment configured with `--system-site-packages` (so compiled ROS 2 `rclpy` C-extensions under `/opt/ros/$ROS_DISTRO` remain visible):
```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```
`requirements.txt` pins `numpy>=1.23.0,<2.0.0` (preserving binary ABI compatibility with ROS 2 `cv_bridge`), `matplotlib>=3.5.0`, `opencv-contrib-python>=4.6.0,<4.11.0`, `websockets>=10.4`, `PyYAML>=6.0`, and `pytest>=7.0.0`.

---

## 3. Pure-Python Ring Geometry & Analytical Kinematics (`ring_geometry.py`)

### 3.1 Dynamic Collision-Safe Radius Schedule & Camera Frustum Bounds

Given active drone count $N_{\text{active}}$, safety separation $d_{\text{safe}} = 0.40\text{ m}$, initial count $N_{\text{init}}$, and optional `requested_radius`:

$$R_{\text{target}}(N_{\text{active}}) = \begin{cases}
0.80\text{ m} & N_{\text{active}} = 4 \quad (\Delta\theta = 90.0^\circ,\; d_{\text{chord}} = 2R\sin 45^\circ = 1.131\text{ m}) \\
0.65\text{ m} & N_{\text{active}} = 3 \quad (\Delta\theta = 120.0^\circ,\; d_{\text{chord}} = 2R\sin 60^\circ = 1.126\text{ m}) \\
0.50\text{ m} & N_{\text{active}} = 2 \quad (\Delta\theta = 180.0^\circ,\; d_{\text{chord}} = 2R\sin 90^\circ = 1.000\text{ m}) \\
0.00\text{ m} & N_{\text{active}} = 1 \quad \text{(permanent centroid hover at }(x_c, y_c, z_{\text{base}})\text{)} \\
\max\!\left(0.80,\; \dfrac{N_{\text{active}}(d_{\text{safe}}+0.05)}{2\pi},\; \dfrac{1.15\,d_{\text{safe}}}{2\sin(\pi / N_{\text{active}})}\right) & N_{\text{active}} \ge 5
\end{cases}$$

When $N_{\text{active}} = N_{\text{init}}$ and `requested_radius > 0`, the requested radius is respected while clamping strictly above $\frac{1.15\,d_{\text{safe}}}{2\sin(\pi / N_{\text{active}})}$. On every shrink ($N_{\text{active}} < N_{\text{init}}$), the formation scales down smoothly along the schedule above while keeping the formation center $(x_c, y_c)$ permanently locked to its initial `WAITING_ODOM` centroid so the ring never drifts toward camera frustum edges.

**Overhead `10 ft` (`3.05 m`) Ceiling Camera Frustum Bound at Wave Crest:**
At peak wave crest $z_{\text{crest}} = z_{\text{base}} + |A|$, the maximum unclipped orbit radius with safety margin $m = 0.20\text{ m}$ is:
$$R_{\max,\text{FOV}} = \max\!\left(0,\; (H_{\text{ceiling}} - z_{\text{crest}})\tan\!\left(\frac{\text{HFOV}}{2}\right) - m\right)$$
For $H_{\text{ceiling}} = 3.05\text{ m}$, $z_{\text{base}} = 1.30\text{ m}$, $A = 0.30\text{ m}$, $\text{HFOV} = 70^\circ$: $R_{\max,\text{FOV}} = 1.45\tan(35^\circ) - 0.20 = 0.815\text{ m} \ge 0.80\text{ m}$ (and $1.017\text{ m}$ for the $80^\circ$ Gazebo wide-angle camera).

---

### 3.2 Branch-Cut Safe Wrapping & Minimum-Displacement CCW Cyclic Slot Solver

1. **Branch-Cut Safe Angle Wrapping:**
   $$\operatorname{wrap\_angle\_pi}(\delta) = \operatorname{atan2}(\sin\delta,\, \cos\delta) \in (-\pi, \pi]$$
   Every angular error and spline displacement passes through $\operatorname{wrap\_angle\_pi}$ so crossing the $0 \leftrightarrow 2\pi$ seam (e.g., $350^\circ \to 10^\circ$) travels $+20^\circ$ CCW rather than whipping $-340^\circ$ CW through surviving teammates.

2. **Decoupled Explicit Per-Drone State & Optimal Anchor:**
   Drone identity is completely decoupled from array index. Each active drone `ns` carries explicit unwrapped orbital angle $\psi[\text{ns}]$ and wave phase offset $\phi[\text{ns}]$.
   For $N_{\text{new}} \ge 2$ surviving drones:
   - Sort surviving IDs in strict CCW cyclic order by $\psi_k \bmod 2\pi$ ($k = 0, \dots, N_{\text{new}}-1$), with step $\Delta\phi = \frac{2\pi}{N_{\text{new}}}$.
   - Define slot residuals $r_k = \psi_k - k\,\Delta\phi$ and compute the circular-mean global anchor:
     $$\theta_{\text{anchor}} = \operatorname{atan2}\!\left(\sum_{k=0}^{N_{\text{new}}-1}\sin r_k,\; \sum_{k=0}^{N_{\text{new}}-1}\cos r_k\right)$$
   - Assign continuous unwrapped target angles and sequential CCW wave lags:
     $$\psi_{\text{target}}[\text{ns}_k] = \psi_k + \operatorname{wrap\_angle\_pi}(\theta_{\text{anchor}} + k\,\Delta\phi - \psi_k), \qquad \phi[\text{ns}_k] = -k\,\Delta\phi$$
   - **Worked Exact Invariant (`90°` Eviction):** Suppose 4 drones are at $(0^\circ, 90^\circ, 180^\circ, 270^\circ)$ and the $90^\circ$ drone (`X3_2`) is evicted. Sorting survivors gives $(\psi_0, \psi_1, \psi_2) = (0^\circ, 180^\circ, 270^\circ)$ with $\Delta\phi = 120^\circ$:
     $$r_0 = 0^\circ,\quad r_1 = 180^\circ - 120^\circ = +60^\circ,\quad r_2 = 270^\circ - 240^\circ = +30^\circ \implies \theta_{\text{anchor}} = +30.0^\circ$$
     Yielding target slots $(30^\circ, 150^\circ, 270^\circ)$: **`270°` stays anchored (`0°` shift)**, `0° -> +30°` (`+30°` CCW), and `180° -> 150°` (`-30°` CW) — minimum total displacement with **zero path crossings**.

3. **Near-Origin Non-Degenerate Polar Seeding:**
   When computing starting polar coordinates $(r_0, \psi_0)$ from $(x - x_c, y - y_c)$, if $r_0 < 0.05\text{ m}$, `compute_polar_start` sets $\psi_0 = \psi_{\text{target}}$ so a drone near the centroid glides radially straight outward without spinning around an ill-conditioned `atan2(0, 0)` singularity.

---

### 3.3 Quintic Minimum-Jerk & C1 Velocity-Continuous Cubic Hermite Splines

- **Minimum-Jerk Quintic Profile (`quintic_profile`, rest-to-rest segments):**
  For normalized $\tau = \operatorname{clamp}_{[0,1]}(t / T)$:
  $$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \qquad \dot{s}(t) = \frac{30\tau^2 - 60\tau^3 + 30\tau^4}{T}$$
  Satisfies $s(0)=0,\, s(1)=1,\, \dot{s}(0)=\dot{s}(1)=0,\, \ddot{s}(0)=\ddot{s}(1)=0$.

- **Velocity-Continuous Cubic Hermite Spline (`hermite_eval`, mid-motion re-seeding):**
  Whenever an active `ALIGN_CIRCLE`, `LEVEL_Z`, or `RECONFIG_XY` spline is re-seeded while a drone already has non-zero commanded velocity $v_0 \ne 0$ (e.g., if a second drone is killed mid-reconfiguration), cubic Hermite interpolation over $u \in [0, 1]$ guarantees exact $C^1$ velocity continuity with zero step discontinuities:
  $$p(u) = (2u^3 - 3u^2 + 1)p_0 + (u^3 - 2u^2 + u)T v_0 + (-2u^3 + 3u^2)p_1 + (u^3 - u^2)T v_1$$
  $$v(u) = \frac{(6u^2 - 6u)p_0 + (3u^2 - 4u + 1)T v_0 + (-6u^2 + 6u)p_1 + (3u^2 - 2u)T v_1}{T}$$
  For polar `RECONFIG_XY`, initial Cartesian velocity $(v_{x0}, v_{y0})$ at $(r_0, \psi_0)$ is inverted via the orthogonal polar Jacobian:
  $$\dot{r}_0 = v_{x0}\cos\psi_0 + v_{y0}\sin\psi_0, \qquad \dot{\psi}_0 = \frac{-v_{x0}\sin\psi_0 + v_{y0}\cos\psi_0}{r_0} \quad (r_0 \ge 0.05\text{ m})$$
  reproducing $(v_{x0}, v_{y0})$ at $u = 0^+$ to machine precision ($< 10^{-15}\text{ m/s}$).

---

### 3.4 Exact Analytical Polar & Decoupled Product-Rule Wave Kinematics

1. **Planar Polar Kinematics (`eval_polar_pose_vel`):**
   $$x = x_c + r\cos\theta, \qquad y = y_c + r\sin\theta$$
   $$v_x = \dot{r}\cos\theta - r\dot{\theta}\sin\theta, \qquad v_y = \dot{r}\sin\theta + r\dot{\theta}\cos\theta$$
   Used during `RECONFIG_XY` at flat $z = z_{\text{base}},\, v_z = 0$ (preventing inward-cutting Cartesian chords) and during steady/braking orbit ($\dot{r} = 0,\, \dot{\theta} = \beta\,\omega_{\text{rot}}$).

2. **Three Decoupled Envelopes & Exact Product-Rule Vertical Wave (`eval_wave_z_vz`):**
   - $\beta \in [0, 1]$ (`orbit_gain`): $\omega_{\text{rot,eff}} = \beta\,\omega_{\text{rot}}$
   - $\alpha \in [0, 1]$ (`wave_amp_gain`): scales vertical wave amplitude $A$
   - $\gamma \in [0, 1]$ (`wave_vel_gain`): $\omega_{\text{wave,eff}} = \gamma\,\omega_{\text{wave}}$

   $$z_k(t) = z_{\text{base}} + \alpha(t)\,A\sin(\Phi_{\text{wave}}(t) + \phi_k)$$
   $$v_{z,k}(t) = \dot{\alpha}(t)\,A\sin(\Phi_{\text{wave}}(t) + \phi_k) + \alpha(t)\,A\,\omega_{\text{wave,eff}}(t)\cos(\Phi_{\text{wave}}(t) + \phi_k)$$

   **Why Three Gains Are Essential:** During `FAULT_HOVER_WAIT`, $\alpha$ is held **constant** ($\dot{\alpha} = 0$) while $\beta \to 0$ and $\gamma \to 0$ decelerate smoothly over `brake_ramp_sec = 0.70 s`. If a single shared envelope scaled amplitude $A \to 0$ during braking, drones would violently snap toward $z_{\text{base}}$; keeping $\alpha$ constant brakes every drone smoothly to a zero-velocity stationary hover right at its current wave elevation!

---

## 4. Deterministic 50 Hz Swarm Fault Monitor (`fault_monitor.py`)

### 4.1 Four Orthogonal 50 Hz Fault Triggers & ArUco Z-Noise Persistence Filter
Evaluated every $\Delta t = 0.02\text{ s}$ (`50 Hz`):
1. **Out of Reach (`odom_timeout`):** $(t_{\text{now}} - t_{\text{last\_odom}}) > 0.25\text{ s}$.
2. **Stuck / High Tracking Drift (`tracking_error`):** $\|\mathbf{p}_{\text{actual}} - \mathbf{p}_{\text{target}}\|_2 > 0.40\text{ m}$.
3. **Confirmed Floor Drop (`grounded_floor`):** While formation is airborne ($z_{\text{base}} > 0.60\text{ m}$), requires $z < 0.12\text{ m}$ (`floor_z_threshold` sim default) or $z < 0.15\text{ m}$ (hardware default) **AND** $|v_z| \le \text{floor\_vz\_threshold}$ (`0.08 m/s` sim / `0.10 m/s` hw; standalone `fault_monitor.py` default `0.20 m/s`) continuously for `floor_confirm_sec` (`0.25 s` sim / `0.30 s` hw), completely rejecting 1–2 frame monocular `solvePnP` Z-noise spikes.
4. **Explicit Operator Kill / Disarm (`manual_disarm` / `disarmed`):** `KILL_DRONE` on `/swarm/command` or `armed == False`.

### 4.2 Recovery Hysteresis (`0.50 s` Anti-Flapping Gate)
A `SUSPECT` drone returns to `ACTIVE` **only** if it maintains fresh odometry ($\le 0.25\text{ s}$), tightened tracking error $\|\mathbf{p}_{\text{actual}} - \mathbf{p}_{\text{target}}\|_2 < 0.25\text{ m}$ (`recovery_error_threshold`), `armed == True`, and `not confirmed_grounded` **continuously for `recovery_hysteresis_sec = 0.50 s`**. Any unhealthy tick resets `healthy_streak_sec = 0.0` **without** resetting `fault_start_t`, preventing a flickering marker from infinitely extending the `6.0 s` countdown.

### 4.3 Rear-End Proximity Collision Guard (`< 0.45 m`) — Timing Derivation
At $T_{\text{rot}} = 12.0\text{ s}$ ($\omega_{\text{rot}} = 30^\circ/\text{s}$) on $R = 0.80\text{ m}$ ($90^\circ$ spacing), if a drone freezes on the ring during the `3.0 s` `FAULT_FLY_GRACE`, the trailing drone sweeps $90^\circ$ in $3.0\text{ s}$ and would collide!
A chord of $0.45\text{ m}$ on $R = 0.80\text{ m}$ corresponds to angular separation $2\arcsin(0.45 / 1.60) = 32.67^\circ$, reached after sweeping $90^\circ - 32.67^\circ = 57.33^\circ$ ($t \approx 1.91\text{ s} < 3.0\text{ s}$). `check_rear_end_proximity` evaluates $\min(d_{xy}, d_{3\text{D}}) < 0.45\text{ m}$ against the suspect's live or `last_valid_pose` on every 50 Hz tick and cuts `FAULT_FLY_GRACE` short into `FAULT_HOVER_WAIT` (`early_proximity_triggered = True`) before $d_{\text{safe}} = 0.40\text{ m}$ is ever breached.

### 4.4 Correlated Multi-Drone Infrastructure Guard (`1.50 s` Rolling Window)
Non-manual fault onsets are pushed into a sliding `1.50 s` deque. If $\ge 2$ distinct active drones fault within `1.50 s` (indicating a shared overhead camera occlusion or Wi-Fi router drop rather than a single vehicle failure), `correlated_infra_fault = True` transitions the swarm immediately into `GLOBAL_FAILSAFE` hover rather than cascading evictions.

---

## 5. Sequential `3s + 3s` Self-Healing Finite State Machine (`circular_structure_generator.py`)

### 5.1 Complete FSM Transition Graph

```text
WAITING_ODOM ──► TAKEOFF ──► ALIGN_CIRCLE ──► CIRCULAR_WAVE (N=4, R=0.80m, 90°)
                                                  │  ▲
                            Suspect Fault Onset   │  │ 0.50s Continuous Recovery
                                                  ▼  │
                                           FAULT_FLY_GRACE (0..3.0s keep flying)
                                                  │
                       3.0s elapsed OR <0.45m     │  (Manual KILL_DRONE skips
                       rear-end proximity guard   │   directly to KILL_AND_CLEAR)
                                                  ▼
                                          FAULT_HOVER_WAIT (0.70s constant-alpha
                                                  │         brake + stationary wait)
                                     3.0s elapsed │
                                                  ▼
                                           KILL_AND_CLEAR (Evict drone, halt its
                                                  │        setpoints, floor clear)
                                                  ▼
                                              LEVEL_Z (1.80s 1D spline -> z_base)
                                                  │
                                                  ▼
                                            RECONFIG_XY (2.80s non-crossing polar
                                                  │      shrink: 0.80 -> 0.65 -> 0.50m)
                                     ┌────────────┴────────────┐
                               N_active >= 2             N_active == 1
                                     ▼                         ▼
                             CIRCULAR_WAVE              DEGRADED_HOVER
                          (Resync N-1 wave)         (Hold permanent centroid)
```

### 5.2 State-by-State Invariants & Mid-Spline Interruption Handling
1. **`WAITING_ODOM`:** Waits for valid odometry on all active drones and permanently locks `(center_x, center_y)`.
2. **`TAKEOFF`:** 1D minimum-jerk vertical climb to $z_{\text{base}} = 1.30\text{ m}$. Mid-takeoff kills/faults evict cleanly without deadlocking.
3. **`ALIGN_CIRCLE`:** Polar minimum-jerk interpolation to initial $R(N)$ ring slots on $z_{\text{base}}$. Mid-align evictions re-seed C1 Hermite polar splines in-place.
4. **`CIRCULAR_WAVE`:** Smooth quintic ramp-in ($\alpha, \beta, \gamma: 0 \to 1$) and decoupled rotating wave. Mission timer `wave_elapsed_active` pauses during all fault/recovery states.
5. **`FAULT_FLY_GRACE` (`3.0 s`):** Formation keeps flying while publishing the suspect's target so a briefly occluded drone can re-converge; guarded by `< 0.45 m` rear-end check.
6. **`FAULT_HOVER_WAIT` (`3.0 s`):** Constant-$\alpha$ braking ($\beta, \gamma \to 0$ over `0.70 s`) followed by stationary hover wait; recovers via `brake_ramp_sec` velocity ramp-up if `0.50 s` hysteresis passes, or evicts at `3.0 s`.
7. **`KILL_AND_CLEAR`:** Moves suspect to `evicted_drones`, **immediately stops publishing `target_pose`, `cmd_vel`, and `trajectory_setpoint` to the evicted drone**, immediately publishes `/swarm/state`, and holds survivors until `elapsed >= 1.20 s` AND (`evicted_z < 0.25 m` for `0.30 s` OR odom stopped), capped at `5.00 s`.
8. **`LEVEL_Z` (`1.80 s`):** Freezes survivor $(x, y)$ and runs 1D quintic/Hermite vertical splines to flat $z_{\text{base}}$.
9. **`RECONFIG_XY` (`2.80 s`):** Runs non-crossing polar splines to $R_{\text{target}}(N_{\text{active}})$ (`0.65 m` / `0.50 m` / `0.00 m`) with $d_{\text{safe}}$ pause/resume hysteresis (`+0.05 m`) and `5.0 s` deadlock cap. Re-enters `CIRCULAR_WAVE` for $N_{\text{active}} \ge 2$, or `DEGRADED_HOVER` at $(x_c, y_c, z_{\text{base}})$ for $N_{\text{active}} = 1$.

### 5.3 Complete ROS 2 Parameter Reference

| Parameter | Default | Description |
|---|---|---|
| `num_drones` / `drone_prefix` | `4` / `'X3_'` | Initial fleet size and namespace prefix (`X3_1 .. X3_N`) |
| `localization_source` | `'sim'` | `'sim'` (`/<ns>/odometry`), `'vision'` (`/<ns>/vision/odom`), or `'pluto'` (`/d<k>_odom`) |
| `task_mode` / `enable_line_wave` | `'circle_wave'` / `True` | Active formation mode (`'circle_wave'` or `'line_wave'`) |
| `radius` | `0.0` (auto) | `0.80 m` (`N=4`), `0.65 m` (`N=3`), `0.50 m` (`N=2`), `0.00 m` (`N=1`) |
| `z_base` / `amplitude` | `1.30` / `0.30` | Base altitude (m) and vertical wave amplitude (m) |
| `t_rot` / `t_wave` / `rate_hz` | `12.0` / `6.0` / `50.0` | Orbit period (s), wave period (s), and control loop rate (Hz) |
| `d_safe` / `watchdog_timeout` | `0.40` / `0.25` | Minimum 3D separation (m) and odometry timeout (s) |
| `enable_self_healing` | `True` | Enables `3s+3s` self-healing FSM (`False` = legacy 250 ms freeze) |
| `publish_cmd_vel` | `True` | Publishes analytical feedforward `/<ns>/cmd_vel` |
| `fly_grace_sec` / `hover_wait_sec` | `3.0` / `3.0` | Stage 1 fly-grace (s) and Stage 2 stationary hover wait (s) |
| `brake_ramp_sec` | `0.70` | Constant-$\alpha$ smooth deceleration/resumption ramp (s) |
| `tracking_error_threshold` | `0.40` | 3D error threshold triggering `SUSPECT` (m) |
| `recovery_error_threshold` / `hysteresis_sec` | `0.25` / `0.50` | Recovery error bound (m) and continuous duration (s) |
| `proximity_early_hold_dist` | `0.45` | Rear-end proximity cut threshold during `FAULT_FLY_GRACE` (m) |
| `clearance_min_sec` / `max_sec` | `1.20` / `5.00` | Min/max hold duration in `KILL_AND_CLEAR` (s) |
| `floor_z_threshold` / `vz` / `confirm_sec` | `0.12 / 0.08 / 0.25` (sim), `0.15 / 0.10 / 0.30` (hw); legacy standalone `0.25 / 0.20 / 0.30` | Floor-drop height (m), speed bound (m/s), and persistence (s) |
| `level_z_duration` / `reconfig_xy_duration` | `1.80` / `2.80` | `LEVEL_Z` and `RECONFIG_XY` spline durations (s) |
| `correlated_fault_window_sec` | `1.50` | Rolling multi-drone drop window for `GLOBAL_FAILSAFE` (s) |
| `auto_land_on_single_drone` | `False` | Hold centroid in `DEGRADED_HOVER` when 1 drone survives |
| `tangent_yaw` | `False` | Keep constant `0.0 rad` heading by default (matching baseline, preserving 100% rotor lift headroom on `59 g` quadrotors and avoiding ArUco rotational blur); `last_commanded_yaw` is preserved continuously across brake/hold states |

---

## 6. Lean JSON Control & State Wire Contract (`/swarm/command` & `/swarm/state`)

### 6.1 Inbound `/swarm/command` (`std_msgs/msg/String` JSON)
```json
{"cmd_id": "12", "action": "KILL_DRONE", "drone_id": "X3_2", "reason": "manual_disarm"}
{"cmd_id": "13", "action": "CANCEL_FAULT", "drone_id": "X3_2"}
{"cmd_id": "14", "action": "LAND_ALL"}
{"cmd_id": "15", "action": "ESTOP"}
```

### 6.2 Outbound `/swarm/state` (`std_msgs/msg/String` JSON @ 10 Hz + Transition/ACK Push)
```json
{
  "timestamp": 1795810240.12,
  "fsm_state": "RECONFIG_XY",
  "task_mode": "circle_wave",
  "hover_frozen": false,
  "enable_self_healing": true,
  "active_drones": ["X3_1", "X3_3", "X3_4"],
  "evicted_drones": [
    {"drone_id": "X3_2", "reason": "tracking_error_6s", "evicted_at": 1795810236.40}
  ],
  "formation": {
    "center_xy": [0.0, 0.0],
    "z_base": 1.30,
    "amplitude": 0.30,
    "current_radius": 0.72,
    "target_radius": 0.65,
    "angular_spacing_deg": 120.0,
    "wave_envelope": 0.0,
    "orbit_envelope": 0.0,
    "reconfig_progress": 0.54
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
    "X3_1": {"status": "ACTIVE", "slot_angle_deg": 30.0, "wave_phase_deg": 0.0, "tracking_error_m": 0.03, "odom_age_ms": 22.0},
    "X3_2": {"status": "EVICTED", "slot_angle_deg": null, "wave_phase_deg": null, "tracking_error_m": null, "odom_age_ms": 6420.0}
  },
  "last_cmd_ack": {"cmd_id": "12", "action": "KILL_DRONE", "ok": true, "message": "Evicting X3_2 (manual_disarm)"},
  "recent_events": [
    {"ts": 1795810236.40, "type": "DRONE_KILLED", "drone_id": "X3_2", "detail": "Evicted X3_2 (tracking_error_6s); 3 active remaining"},
    {"ts": 1795810237.65, "type": "STATE_CHANGE", "drone_id": null, "detail": "KILL_AND_CLEAR -> LEVEL_Z (3 active drones)"}
  ]
}
```

---

## 7. Downstream Actuation, Gazebo True-Kill Physics & Vision Bridges

### 7.1 Velocity-Command Ownership & Zero Publisher Collision
- `circular_structure_generator` publishes world-frame `/<ns>/target_pose` and world-frame analytical feedforward `/<ns>/cmd_vel`.
- `x3_swarm_gazebo_controller` consumes `/<ns>/target_pose` and `/<ns>/cmd_vel` (`v_ff`), adds 3D PID feedback + active-only APF repulsion, rotates into body frame, and is the **sole publisher** of `/<ns>/gazebo/command/twist` and `/<ns>/enable`.

### 7.2 Gazebo `MulticopterVelocityControl` Hover-Lock Root Cause & True-Kill Fix
In Gazebo Harmonic (`gz-sim-multicopter-control-system`), publishing `Twist(0, 0, 0)` commands zero velocity (**mid-air hover**) and sets `controllerActive = true`! `x3_swarm_gazebo_controller.py` subscribes to `/swarm/state` and `/swarm/command` and eliminates mid-air hover lock via a dual-path kill mechanism:
1. **Bridged `/<ns>/enable` Path (Default in `gz_bridge_swarm.yaml`):** Clears cached `target_pose`/`ff_twist`, publishes `Bool(False)` on `/<ns>/enable`, and suppresses all `Twist` messages to `ns`, cutting all 4 rotors immediately so gravity drops the vehicle to the floor in $< 0.6\text{ s}$.
2. **Velocity-Only Fallback Path (Unbridged `/enable`):** Commands rapid vertical descent `Twist(0, 0, -1.5)` until measured $z < 0.15\text{ m}$, then zeros twist and disables the slot.
3. **Active-Only APF:** Evicted/disarmed drones are excluded from `_compute_apf_repulsion` so fallen vehicles on the floor never repel active drones overhead.

### 7.3 Overhead ArUco Vision Localizer & `/swarm/mock_fault` Harness
- **Vision Mode (`use_gazebo_vision:=True`):** Single centered `10 ft` (`3.048 m`, `80°` HFOV) overhead camera (`swarm_four.sdf`) running `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` + `solvePnPRefineLM` + upright-normal (`R_cam[2,2] <= 0`) anti-flip gating.
- **Mock Fault Harness (`use_mock:=True`):** Subscribes to `/swarm/mock_fault` (`{"drone_id": "<ns>", "mode": "drop_odom" | "freeze_pose" | "recover"}`) and `/swarm/state` (smoothly dropping evicted mock drones to $z = 0.05\text{ m}$ at $-1.5\text{ m/s}$).

### 7.4 2-Stage Cascaded Thrust-Vectoring MagisV2 RC & PX4 NED/FRD Bridges
- **`pluto_cascaded_rc_controller.py`:** `50 Hz` outer Position PI + inner Velocity PID + exact nonlinear 3D thrust-vectoring inversion outputting `1000..2000 us` MSP RC PWM (`/<ns>/magis_rc`, `/d1..dN_drone_command`).
- **`px4_rpyt_bridge.py`:** Converts ENU/FLU `(roll, pitch, thrust, yaw)` into PX4 World NED attitude quaternions and Body FRD upward thrust (`/<ns>/px4_ned/...` and `/fmu/in/*_v1`).

---

## 8. Offline Multi-Ring Pre-Flight Verification & Automated Test Results

Running `ros2 run circular_wave_sim preflight_circular_wave_validator` analytically verifies all steady-state self-healing rings and polar shrink transitions:

| Check Target | Radius $R$ | Spacing $\Delta\theta$ | Min 3D Separation $d_{\min}$ ($\ge 0.40\text{ m}$) | Peak Speed ($\le 1.50\text{ m/s}$) | Peak Accel ($\le 2.00\text{ m/s}^2$) | 10 ft FOV ($R \le 0.815\text{ m}$) | Result |
|---|---|---|---|---|---|---|---|
| **Ring $N=4$** | `0.80 m` | `90.0°` | **`1.131 m`** | `0.524 m/s` | `0.395 m/s²` | `OK` | **PASS** |
| **Ring $N=3$** | `0.65 m` | `120.0°` | **`1.126 m`** | `0.463 m/s` | `0.374 m/s²` | `OK` | **PASS** |
| **Ring $N=2$** | `0.50 m` | `180.0°` | **`1.000 m`** | `0.409 m/s` | `0.356 m/s²` | `OK` | **PASS** |
| **Polar Shrink $4 \to 3$** | `0.80 -> 0.65 m` | `90° -> 120°` | **`1.126 m`** | `0.274 m/s` | — | `OK` | **PASS** |
| **Polar Shrink $3 \to 2$** | `0.65 -> 0.50 m` | `120° -> 180°` | **`1.000 m`** | `0.226 m/s` | — | `OK` | **PASS** |

---

## 9. Unified Planner Extension & Edge-Case Hardening Addendum (`HEAD`)

While Sections 1–8 document the core self-healing geometric derivations and legacy `15`-state baseline in `circular_structure_generator.py`, the production `HEAD` planner (`unified_healing_swarm.py`, `50 Hz`) expands both **Task 1 (Collinear Line Wave)** and **Task 2 (Rotating Circular Wave)** into an **18-state FSM** with full-stack GCS edge-case hardening:

### 9.1 Unified `18`-State FSM & Edge-Case Hardening Specifications
- **Controlled Launch Gate (`READY_TO_START` & `START_SWARM`):** `circular_wave_live.launch.py` and `line_wave_live.launch.py` default `wait_for_start_cmd:=true`. Vehicles hold on launch pads (`z < 0.15 m`) in `READY_TO_START` until `/swarm/command` receives `START_SWARM`, ensuring deterministic GCS countdown/preflight coordination rather than immediate auto-takeoff.
- **Mid-Wave Speed Scaling (`SET_SPEED`):** `/swarm/command` supports `{ "action": "SET_SPEED", "speed_multiplier": v }` clamped to $[0.25, 1.50]$. A smooth `0.60 s` temporal ramp scales phase progression while finite-difference velocity/acceleration feedforward tracks exact instantaneous angular/wave derivatives.
- **Floor Threshold Calibration (`floor_z_threshold`):** Tightened from the legacy `0.25 m / 0.20 m/s / 0.30 s` baseline to **`0.12 m / 0.08 m/s / 0.25 s` (Gazebo simulation default)** and **`0.15 m / 0.10 m/s / 0.30 s` (hardware launch default)** against monocular `solvePnP` Z-noise spikes.
- **3-Branch `KILL_AND_CLEAR` & `OBSTACLE_HOLD` Gate (Superseding Fixed `1.20–5.00 s` Blind Wait):** Evicted-drone recovery now branches deterministically:
  - **Branch A (`Auto-Continue`):** Evicted drone cleanly descends/disarms out of active airspace; formation proceeds to `LEVEL_Z` $\to$ `RECONFIG_XY`.
  - **Branch B (`GLOBAL_FAILSAFE`):** Correlated second-drone drop within `1.50 s` or post-kill instability triggers immediate `GLOBAL_FAILSAFE`.
  - **Branch C (`OBSTACLE_HOLD`):** Floor persistence without verified clear holds surviving drones in `OBSTACLE_HOLD` until the GCS operator explicitly chooses `LAND_ALL` or completes the 2-step `CONFIRM_FLOOR_CLEAR` acknowledgment.
- **Single-Drone Soft Land (`SINGLE_LAND_HOLD`):** Receiving `LAND_DRONE` pauses the active wave in `SINGLE_LAND_HOLD`, executes a monotonic velocity-limited descent (`<= 0.32 m/s`) for that individual drone, adds it to `confirmed_grounded_drones`, and triggers `LEVEL_Z` $\to$ `RECONFIG_XY` resync for remaining vehicles (`N -> N-1`).
- **Mode-Matched Proximity Guard (`2D XY` vs. `3D`):** Circular Wave switches proximity monitoring to **`2D XY` planar distance** (`d_safe_xy = 0.40 m`, floor clamp `0.35 m`, 3-tick / `60 ms` debounce) excluding `confirmed_grounded_drones`, eliminating vertical Z-wave crossover false positives while Line Wave retains **`3D` Euclidean** monitoring.
- **Expanded Verification Suite:** Verified via `19 / 19` unit tests in `test_self_healing_circular_swarm.py` and `2 / 2` multi-process DDS integration suites in `test_headless_ros2_e2e.py` (spawning `aruco_odometry_bridge`, `unified_healing_swarm`, and `x3_swarm_gazebo_controller.py` across Circular Scenarios 1–5 and Line Scenario 6).
