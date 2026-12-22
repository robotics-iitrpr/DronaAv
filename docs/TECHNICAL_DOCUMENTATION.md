# Autonomous Multi-UAV Swarm Platform — Master Technical Documentation

> **Runtime Compatibility:** ROS 2 Humble (Ubuntu 22.04, Python 3.10 Airlink) & ROS 2 Jazzy (Ubuntu 24.04, Python 3.12)  
> **Hardware Target:** Pluto 1.2 Nano-Quadrotor (`Primus V5` Flight Controller running `Magis V2 v2.5.1`) + Overhead USB V4L2/MJPG ArUco Camera(s)  
> **Simulation Target:** Gazebo Harmonic (`swarm_four.sdf` & dynamic $N$-drone world generator)  
> **UI Target:** 100% Offline Vite + React 18 + TypeScript + Three.js + Zustand Ground Control Station (zero external CDN requests)

---

## 1. End-to-End System Architecture & Component Topology

The platform is engineered around a strict **Sim-to-Real Equivalence Boundary**: the 50 Hz Trajectory Planner (`unified_healing_swarm`), 50 Hz Fault Monitor (`fault_monitor.py`), Pre-Flight Validation Engine (`preflight_validator_core.py` + `preflight_validator_node.py`), Two-Lane GCS Bridge (`websocket_server` + `video_server`), and 4-Layer Offline Web Portal operate identically across Gazebo simulation, standalone headless mock testing, and physical Pluto 1.2 hardware.

### 1.1 Three-Layer Robotics Pipeline + Two-Lane GCS + Four-Layer Web Portal

```mermaid
flowchart TD
    subgraph L1["Layer 1: Perception & Localization (30-50 Hz)"]
        CAM["Overhead Camera(s)<br/>3.05 m Ceiling · 80° HFOV<br/>4:3 Sim (1280x960) / 16:9 HW (1280x720)"]
        ARUCO["aruco_odometry_bridge / pluto_localization<br/>SOLVEPNP_IPPE_SQUARE + LM + Upright Gate"]
        CAM --> ARUCO
    end

    subgraph L2["Layer 2: Unified Self-Healing Swarm Planner (50 Hz)"]
        FSM["UnifiedHealingSwarmNode (15-State FSM)<br/>Task 1 Line Wave (3d->2d->1d)<br/>Task 2 Circular Wave (0.80->0.65->0.50 m)"]
        MON["SwarmFaultMonitor<br/>3.0s Fly-Grace + 3.0s Hover-Wait<br/><0.45m Proximity Guard + 1.5s Infra Guard"]
        ARUCO -->|"/<ns>/odometry, /dN_odom"| FSM
        FSM <--> MON
    end

    subgraph L3["Layer 3: Control & Sim-to-Real Actuation Boundary (50 Hz)"]
        SIM_CTRL["x3_swarm_gazebo_controller<br/>3D PID + FF + Active APF + /enable Cut"]
        HW_CTRL["pluto_trajectory_controller / pluto_cascaded_rc_controller<br/>Pos PI -> Vel PID -> Thrust Vectoring -> ANGLE PWM"]
        PLUTO_DRV["PlutoNode (TCP :23 MSP v1)<br/>/dN_fc_status (15 Hz) + Locked MSP_SET_MOTOR (214)"]
        FSM -->|"/<ns>/target_pose, /cmd_vel"| SIM_CTRL
        FSM -->|"/dN_trajectory_setpoint"| HW_CTRL
        HW_CTRL -->|"/dN_drone_command (PlutoMsg)"| PLUTO_DRV
    end

    subgraph GCS["Two-Lane ROS 2 GCS Backend & Pre-Flight Validator"]
        PFV["preflight_validator_node (4 Hz)<br/>4-Layer ROS Graph/QoS Audit + Motor Orchestrator"]
        WS["Lane 1: websocket_server (:8765)<br/>512-cb Drain · Allowlist ACL · Service Proxy"]
        VID["Lane 2: video_server (:8080)<br/>Lazy Single-Slot MJPEG Streamer"]
        ARUCO -->|"/aruco/diagnostics, /aruco/origin_locked"| PFV
        PLUTO_DRV -->|"/dN_fc_status"| PFV
        PFV -->|"/dN_motor_test"| PLUTO_DRV
        PFV -->|"/swarm/preflight_status"| WS
        CAM --> VID
    end

    subgraph WEB["4-Layer Offline Web Portal (config -> services -> store -> components)"]
        UI["React 18 + Three.js + Zustand<br/>Arena3D · Line2D/Circle2D · PreFlightValidatorModal<br/>MotorTestWorkbench · PreFlightOverrideModal"]
        WS <-->|"RFC-6455 JSON"| UI
        VID -->|"HTTP MJPEG"| UI
    end
```

---

## 2. Hardware, Primus V5 & MagisV2 MSP Protocol Layer

### 2.1 Wi-Fi Access Point (AP) vs. Multi-Drone Station (STA) Architecture
Out of the box, each Pluto 1.2 ESP-based Wi-Fi bridge boots as an isolated `192.168.4.1:23` Access Point (`AP`). Because a single GCS host cannot bind simultaneously to $N$ identical `192.168.4.1` subnets over one NIC, `ros2 run plutodrone pluto_config_wifi` transitions each drone into **Station (`STA`) Mode**:
1. Connects to `192.168.4.1:23` and enters AT command mode (`+++AT`).
2. Configures target router credentials (`AT STA <SSID> <PASSWORD>`) and `AT MODE 3` (Station Bridge).
3. Assigns deterministic DHCP reservations (`192.168.1.101` .. `192.168.1.104`) mapped to `drone_id = 1..4` in `plutodrone.launch.py`.

### 2.2 MultiWii Serial Protocol (MSP v1) Framing & Signed Decoding
All commands and telemetry traverse TCP port `23` (`TCP_NODELAY = 1`, per-instance `socket.socket` in `Common.py` + per-instance `Communication` parser) using standard 6-byte MSP v1 framing:

$$\text{Packet} = \underbrace{\texttt{0x24 0x4D}}_{\text{"\$M"}} \;\Vert\; \underbrace{\texttt{dir}}_{\texttt{'<'} \text{ or } \texttt{'>'}} \;\Vert\; \underbrace{L}_{\text{uint8 size}} \;\Vert\; \underbrace{C}_{\text{uint8 cmd}} \;\Vert\; \underbrace{P_0 \dots P_{L-1}}_{\text{LE payload}} \;\Vert\; \underbrace{\left(L \oplus C \oplus \bigoplus_{k=0}^{L-1} P_k\right)}_{\text{XOR checksum}}$$

`Protocol.py` implements explicit two's-complement signed decoders (`read_s16`, `read_s32`) alongside unsigned (`read_u16`, `read_u32`) to eliminate unsigned wraparound bugs when attitude or accelerometer axes go negative:

| MSP ID | Mnemonic | Direction | Payload Layout & Physical Units (`Primus V5 / Magis V2`) |
|---|---|---|---|
| `3` | `MSP_FC_VERSION` | FC $\to$ Host | `3 × uint8`: `(major, minor, patch)` |
| `101` | `MSP_STATUS` | FC $\to$ Host | `uint16 cycle_us`, `uint16 i2c_errors`, `uint16 sensor_mask`, `uint32 box_flags` |
| `102` | `MSP_RAW_IMU` | FC $\to$ Host | `9 × int16`: `acc_x..z` (**`512 LSB = 1g = 9.80665 m/s²`**), `gyro_x..z` (`16.4 LSB/(°/s)`), `mag_x..z` |
| `104` | `MSP_MOTOR` | FC $\to$ Host | `4..8 × uint16`: live motor output PWMs (`1000..2000 µs`) |
| `105` | `MSP_RC` | FC $\to$ Host | `8 × uint16`: `[Roll, Pitch, Yaw, Throttle, AUX1, AUX2, AUX3, AUX4]` |
| `108` | `MSP_ATTITUDE` | FC $\to$ Host | `int16 roll / 10.0` (`0.1°`), `int16 pitch / 10.0` (`0.1°`), `int16 yaw` (`1.0°`) |
| `109` | `MSP_ALTITUDE` | FC $\to$ Host | `int32 est_alt_cm / 100.0` (`m`), `int16 vario_cms` (`cm/s`) |
| `110` | `MSP_ANALOG` | FC $\to$ Host | Extended 9+ byte MagisV2 frame: `uint16 vbat_mv / 1000.0` (`V`), `uint16 current_ma`, `uint16 mah_drawn`, `uint16 mah_rem`, `uint8 soc_pct`, `uint8 warn` |
| `200` | `MSP_SET_RAW_RC` | Host $\to$ FC | `8 × uint16` LE (`16` bytes): `[Roll, Pitch, Throttle, Yaw, AUX1, AUX2, AUX3, AUX4]` |
| `214` | `MSP_SET_MOTOR` | Host $\to$ FC | `8 × uint16` LE (`16` bytes): direct disarmed bench motor PWM overrides (`1000..1300 µs`) |

### 2.3 Preserving `PlutoPilot.srv` ABI While Publishing Un-Truncated `/d{id}_fc_status`
Because `custom_msgs/srv/PlutoPilot.srv` and `SensorMsg.msg` declare `int32 roll, pitch, yaw` (truncating `2.8°` floor tilt to `2°`), `PlutoNode.py` preserves `PlutoPilot.srv` 100% untouched while publishing **`/d{id}_fc_status`** (`std_msgs/msg/String` JSON at `15 Hz`) containing full `0.001°`-precision floats, raw `acc/gyro/mag`, millivolt-resolved `battery_v`, `msp_motor`, `tcp_connected`, `last_rx_age_ms`, `armed`, and `rc_channels`.

### 2.4 Primus V5 `M5–M8` Motor Mapping & Thread-Safe `MSP_SET_MOTOR (214)` Interlocks
On the Pluto 1.2 (`Primus V5` board), Reversible/Brushed coreless motors use outputs **`M5`–`M8`**:

| Motor Label | Quadrant | Spin Direction | Propeller Type | Default `MSP_SET_MOTOR` 0-Based Slot |
|---|---|---|---|---|
| **`M5`** | Front-Left (`FL`) | Clockwise (`CW`) | `Prop A` | Slot `4` (configurable via `motor_msp_slots`) |
| **`M6`** | Rear-Left (`RL`) | Counter-Clockwise (`CCW`) | `Prop B` | Slot `5` |
| **`M7`** | Rear-Right (`RR`) | Clockwise (`CW`) | `Prop A` | Slot `6` |
| **`M8`** | Front-Right (`FR`) | Counter-Clockwise (`CCW`) | `Prop B` | Slot `7` |

**Concurrency & Safety Guarantees (`PlutoNode.py` + `build_safe_motor_pulse`):**
1. **Single-Writer TCP Serialization:** ROS callbacks on `/d{id}_motor_test` never touch the TCP socket directly; they validate and stage `_motor_pulse_pwms_8` under `self._motor_test_lock`, which is drained exclusively inside `write_function()` (and guarded by `Protocol._write_lock`) so `MSP_SET_RAW_RC` and `MSP_SET_MOTOR` frames can never interleave mid-packet.
2. **Disarmed-Only Interlock:** Rejected immediately if `rc_aux4 >= 1400` or `alt_m > 0.25 m`; while pulsing, `write_function()` forces `rc_throttle = 1000` and `rc_aux4 = 1200`. If an `ARM` command arrives mid-pulse, the pulse aborts immediately.
3. **Hard PWM Ceiling & Mandatory Auto-Cutoff:** Clamps `pwm <= 1300 µs` (overcomes brushed motor stiction while remaining strictly below liftoff thrust ~`1480 µs`) and `duration_ms <= 2000 ms`. Upon expiry, `STOP`, or `/swarm/emergency_stop`, `PlutoNode` flushes `[1000]*8` across multiple consecutive writer ticks so Wi-Fi jitter or browser disconnect can never leave a motor spinning.

---

## 3. Overhead Vision, ArUco Localization & 16:9 Optical Frustum Geometry

### 3.1 Extrinsics, Anti-Flip PnP & Dynamic `marker_size_m`
Overhead nadir camera optical axes $(X_{\text{opt}}\text{ right}, Y_{\text{opt}}\text{ down}, Z_{\text{opt}}\text{ downward})$ map to the arena ENU world frame anchored at floor **Origin Tag `ID 100`** via:

$$\mathbf{R}_{\text{world,opt}} = \begin{bmatrix} 0 & -1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix}, \qquad \mathbf{p}_{\text{base}}^W = \mathbf{p}_{\text{cam}}^W + \mathbf{R}_{\text{world,opt}}\,\mathbf{t}_{\text{cam,tag}} - \mathbf{R}_{\text{world,drone}}\begin{bmatrix}0 \\ 0 \\ h_{\text{tag}}\end{bmatrix}$$

Planar fiducials viewed near nadir exhibit a 2-fold monocular tilt flip ambiguity; `aruco_odometry_bridge.py` resolves both candidate solutions via `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)`, penalizes inverted normals ($R_{\text{cam,tag}}[2,2] > 0$), refines the upright minimum-jump solution with Levenberg-Marquardt (`solvePnPRefineLM`), and gates RMS reprojection error $\le 3.5\text{ px}$.

Because monocular `solvePnP` depth $Z_{\text{opt}} \propto \ell_{\text{tag}}$, a mismatch between physical tag edge $\ell_{\text{phys}}$ and configured `marker_size_m` scales estimated altitude linearly:

$$\hat{z}_{\text{drone}} = Z_{\text{cam}} - (Z_{\text{cam}} - z_{\text{true}})\frac{\ell_{\text{configured}}}{\ell_{\text{phys}}}$$

Therefore `marker_size_m` is never hardcoded—it is parameterized across YAML, ROS parameters, and live `/swarm/preflight_ack` (`SET_TAG_SIZE`) updates, and cross-checked against `/aruco/diagnostics`.

### 3.2 Why IMU Governs Flat-Surface Levelness While Vision Provides Skew & Yaw Offset
At $3.05\text{ m}$ distance, a $0.5\text{ px}$ sub-pixel corner perturbation on a $70\text{ mm}$ tag induces $\sim 3^\circ\text{--}5^\circ$ apparent `solvePnP` tilt jitter even on a dead-flat floor, whereas the onboard MEMS accelerometer (`512 LSB = 1g`) resolves static gravity tilt to $< 0.2^\circ$. Accordingly:
- **Primary Flat-Surface Gate:** Governed strictly by 2.0 s mean **Drone IMU** tilt $\theta_{\text{imu}} = \sqrt{\bar{\phi}_{\text{imu}}^2 + \bar{\theta}_{\text{imu}}^2}$ ($\le 3.0^\circ$ `NOMINAL`, $3.0^\circ\text{--}7.0^\circ$ `ADVISORY`, $> 7.0^\circ$ `CRITICAL`).
- **Secondary Camera-vs-IMU Skew (`ADVISORY` only):** Flags crooked/peeling tag mounting when $|\theta_{\text{cam}} - \theta_{\text{imu}}| > 10^\circ$ without false-blocking flight.
- **Heading Stability & Wrapped Offset:** Indoor steel/rebar distorts magnetometers, and drones start at arbitrary gyro yaw zero. The validator checks circular standard deviation $\sigma_\psi \le 2.0^\circ$ on both streams and reports wrapped offset:

$$\psi_{\text{offset}} = \operatorname{atan2}\!\big(\sin(\bar{\psi}_{\text{cam}} - \bar{\psi}_{\text{imu}}),\; \cos(\bar{\psi}_{\text{cam}} - \bar{\psi}_{\text{imu}})\big) \cdot \frac{180^\circ}{\pi} \in (-180^\circ, +180^\circ]$$

### 3.3 Exact 2D Rectangular Overhead Frustum (`HFOV` + `VFOV`) at Wave Crest
For a camera at ceiling height $Z_{\text{cam}}$ with horizontal field of view $\text{HFOV}$ and image aspect ratio $\alpha = W / H$ (`4:3 = 1.3333` in Gazebo `1280×960`; `16:9 = 1.7778` on physical `1280×720` USB cameras), the vertical field of view satisfies:

$$\tan\!\left(\frac{\text{VFOV}}{2}\right) = \frac{\tan(\text{HFOV}/2)}{\alpha}$$

Evaluated at the **highest wave crest** $z_{\text{peak}} = z_{\text{base}} + |A|$ (minimum optical clearance $h_{\text{clear}} = Z_{\text{cam}} - z_{\text{peak}}$) with safety border $m_{\text{fov}}$ and optional dual-camera baseline $\pm d_{\text{cam}}$ ($N \ge 5$):

$$X_{\text{fov}}(z_{\text{peak}}) = h_{\text{clear}}\tan\!\left(\frac{\text{HFOV}}{2}\right) + \mathbb{I}_{N\ge 5}\,d_{\text{cam}} - m_{\text{fov}}, \qquad Y_{\text{fov}}(z_{\text{peak}}) = h_{\text{clear}}\frac{\tan(\text{HFOV}/2)}{\alpha} - m_{\text{fov}}$$

Under `Z_cam = 3.05 m`, `z_peak = 1.55 m` (`h_clear = 1.50 m`), `HFOV = 80°`, and `16:9` (`α = 1.7778`), $\text{VFOV} = 50.54^\circ$, giving $X_{\text{fov}} \approx 1.16\text{ m}$ but $Y_{\text{fov}} \approx 0.61\text{ m}$. A naive 1D `HFOV` check passes $R = 0.80\text{ m}$, whereas the 2D rectangular frustum check catches vertical `Y (VFOV)` clipping before takeoff.

---

## 4. Trajectory Planning & Formation Mathematics (Line Wave & Circular Wave)

### 4.1 Minimum-Jerk Quintic & $C^1$ Cubic Hermite Re-Seeding Splines
Stationary-endpoint transitions use the 5th-order minimum-jerk profile $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$, $\dot{s}(t) = \frac{1}{T}(30\tau^2 - 60\tau^3 + 30\tau^4)$ for $\tau = \operatorname{clamp}(t/T, 0, 1)$. Whenever a second fault occurs mid-transition with nonzero velocity $v_0 \ne 0$, `ring_geometry.py` switches automatically to a **cubic Hermite spline** guaranteeing exact $C^1$ position and velocity continuity:

$$p(\tau) = (2\tau^3 - 3\tau^2 + 1)p_0 + (\tau^3 - 2\tau^2 + \tau)Tv_0 + (-2\tau^3 + 3\tau^2)p_1 + (\tau^3 - \tau^2)Tv_1$$

$$\dot{p}(\tau) = \frac{1}{T}\Big[(6\tau^2 - 6\tau)p_0 + (3\tau^2 - 4\tau + 1)Tv_0 + (-6\tau^2 + 6\tau)p_1 + (3\tau^2 - 2\tau)Tv_1\Big]$$

### 4.2 Task 2 Circular Wave: CCW Cyclic Slot Assignment & Polar Contraction
For $N$ active drones, collision-safe radius $R(N)$ follows `0.80 m (N=4) -> 0.65 m (N=3) -> 0.50 m (N=2) -> 0.00 m (N=1)` bounded below by $\frac{1.15\,d_{\text{safe}}}{2\sin(\pi/N)}$. Surviving drones sorted by $\psi_k \bmod 2\pi$ receive optimal minimum-displacement target angles via the circular mean anchor:

$$\theta_{\text{anchor}} = \operatorname{atan2}\!\left(\sum_{k=0}^{N'-1}\sin\!\left(\psi_k - \frac{2\pi k}{N'}\right),\; \sum_{k=0}^{N'-1}\cos\!\left(\psi_k - \frac{2\pi k}{N'}\right)\right), \qquad \psi_k^{\star} = \psi_k + \operatorname{wrap}_{\pi}\!\left(\theta_{\text{anchor}} + \frac{2\pi k}{N'} - \psi_k\right)$$

Polar interpolation $(r(\tau), \psi(\tau))$ yields analytical Cartesian feedforward velocities:

$$v_x = \dot{r}\cos\psi - r\dot{\psi}\sin\psi, \qquad v_y = \dot{r}\sin\psi + r\dot{\psi}\cos\psi$$

### 4.3 Task 1 Collinear Line Wave: Non-Crossing Assignment & Span Contraction
Centered offsets along unit axis $\mathbf{u} = (\cos\theta_L, \sin\theta_L)$ are $s_k = \left(k - \frac{N-1}{2}\right)d$ with total span $L(N) = (N-1)d$ (`2.10 m -> 1.40 m -> 0.70 m -> 0.00 m`). Initial floor spawns use exact minimum-squared-distance non-crossing permutation search ($N \le 8$) / Kuhn-Munkres Hungarian assignment ($N > 8$). Upon single-drone eviction, projecting surviving drones along $\mathbf{u}$ shifts each survivor inward by at most $\frac{1}{2}d$ while maintaining pairwise separation $\ge d$ for all $\tau \in [0, 1]$.

### 4.4 Decoupled Envelope Traveling Wave & Product-Rule Feedforward
With amplitude envelope $\alpha(t) \in [0, 1]$, orbital rate gain $\beta(t) \in [0, 1]$, and vertical wave rate gain $\gamma(t) \in [0, 1]$, phase integrals $\dot{\Phi}_{\text{orb}} = \beta(t)\omega_{\text{rot}}$ and $\dot{\Phi}_w = \gamma(t)\omega_{\text{wave}}$ produce exact $C^1$ vertical position and feedforward velocity:

$$z_k(t) = z_{\text{base}} + \alpha(t) A \sin\big(\Phi_w(t) + \phi_k\big), \qquad v_{z,k}(t) = \dot{\alpha}(t) A \sin\big(\Phi_w(t) + \phi_k\big) + \alpha(t) A \gamma(t)\omega_{\text{wave}}\cos\big(\Phi_w(t) + \phi_k\big)$$

### 4.5 Zero-Bounce Monotonic Safe Landing
On `/swarm/land`, upward initial velocity is clamped ($v_{z0}^{-} = \min(0, v_{z0})$) and duration is chosen as:

$$T_{\text{land}} = \max\!\left(2.5,\; \frac{z_0}{0.30},\; \frac{1.875\,(z_0 - z_{\text{td}})}{0.32}\right)$$

guaranteeing $\dot{z}(t) \in [-0.32, 0.0]\text{ m/s}$ and strict monotonicity ($z(t_2) \le z(t_1)$ for all $t_2 > t_1$) with zero upward bounce even when triggered at maximum wave climb.

---

## 5. Self-Healing Fault-Tolerant FSM & Safety Monitors

```mermaid
stateDiagram-v2
    [*] --> WAITING_ODOM
    WAITING_ODOM --> TAKEOFF
    TAKEOFF --> ALIGN_CIRCLE
    TAKEOFF --> ALIGN_LINE
    ALIGN_CIRCLE --> CIRCULAR_WAVE
    ALIGN_LINE --> LINE_WAVE
    CIRCULAR_WAVE --> FAULT_FLY_GRACE : Odom >250ms or Err >0.40m
    LINE_WAVE --> FAULT_FLY_GRACE : Odom >250ms or Err >0.40m
    FAULT_FLY_GRACE --> CIRCULAR_WAVE : Recovered >=0.50s
    FAULT_FLY_GRACE --> LINE_WAVE : Recovered >=0.50s
    FAULT_FLY_GRACE --> FAULT_HOVER_WAIT : 3.0s elapsed OR Pairwise <0.45m
    FAULT_HOVER_WAIT --> KILL_AND_CLEAR : 3.0s elapsed
    KILL_AND_CLEAR --> LEVEL_Z : Clear corridor [1.2s..5.0s]
    LEVEL_Z --> RECONFIG_XY : 1.8s quintic Z-level
    RECONFIG_XY --> CIRCULAR_WAVE : N>=2 Polar Shrink (2.8s)
    RECONFIG_XY --> LINE_WAVE : N>=2 Line Shrink (2.8s)
    RECONFIG_XY --> DEGRADED_HOVER : N==1 Solo Centroid
    CIRCULAR_WAVE --> LAND : /swarm/land
    LINE_WAVE --> LAND : /swarm/land
    LAND --> COMPLETED : Touchdown Latch
    CIRCULAR_WAVE --> GLOBAL_FAILSAFE : Correlated >=2 Drops (1.5s) or E-Stop
    LINE_WAVE --> GLOBAL_FAILSAFE : Correlated >=2 Drops (1.5s) or E-Stop
```

- **Key Safety Guards (`fault_monitor.py`):**
  - **`0.25 s` Odom Watchdog & `0.40 m` Drift Trigger** with **`0.50 s` Recovery Hysteresis** (`err < 0.25 m` continuously for `0.50 s` required to cancel a transient fault).
  - **`< 0.45 m` Rear-End Proximity Guard:** Immediately short-circuits `FAULT_FLY_GRACE` into `FAULT_HOVER_WAIT` (quintic brake over `0.70 s`) if an orbiting neighbor approaches a stalled drone.
  - **`0.30 s` ArUco Z-Spike Persistence Filter:** Prevents single-frame monocular Z glitches from prematurely ending `KILL_AND_CLEAR`.
  - **`1.50 s` Correlated Multi-Drone Drop Guard:** Simultaneous loss of $\ge 2$ drones indicates camera/Wi-Fi infrastructure failure and triggers fleet-wide `GLOBAL_FAILSAFE` instead of sequential single-drone evictions.
  - **Sim vs. Hardware Eviction Split:** Gazebo cuts `/<ns>/enable = False`; physical Pluto controllers immediately output neutral sticks + `1000 µs` throttle + `AUX4 = 1200` disarm (never commanding a powered `-1.5 m/s` dive).

---

## 6. Pre-Flight Validation Engine

### 6.1 Unit Normalization & Quantitative Threshold Matrix (`preflight_config.yaml`)

| Check ID | Primary Source | `NOMINAL` | `ADVISORY` | `CRITICAL` |
|---|---|---|---|---|
| `comms_heartbeat` | `/dN_fc_status` / Odom | $< 150\text{ ms}$ | $150\text{--}300\text{ ms}$ | $> 300\text{ ms}$ or offline |
| `imu_level` | Drone IMU (`2.0 s` mean) | $\le 3.0^\circ$ | $3.0^\circ\text{--}7.0^\circ$ | $> 7.0^\circ$ or `NaN` |
| `imu_gravity_gyro` | MagisV2 `512 LSB=1g` / SI | $\lvert\lVert\bar{\mathbf{a}}\rVert - 9.81\rvert \le 0.30\text{ m/s}^2$, bias $\le 1.5^\circ/\text{s}$ | $\le 0.60\text{ m/s}^2$, bias $\le 5.0^\circ/\text{s}$ | Exceeds limit or frozen ($\sigma = 0$ over $\ge 50$ samples) |
| `cam_imu_skew` | $\lvert\theta_{\text{cam}} - \theta_{\text{imu}}\rvert$ | $\le 10.0^\circ$ | $> 10.0^\circ$ *(never blocks)* | Tag lost when camera active |
| `yaw_stability` | Circular $\sigma_\psi$ + $\psi_{\text{offset}}$ | $\sigma_\psi \le 2.0^\circ$ | $2.0^\circ\text{--}5.0^\circ$ | $> 5.0^\circ$ |
| `battery_1s` | Resting LiPo (`0.03 V` hyst.) | $\ge 3.90\text{ V}$ (`N/A` in Sim) | $3.75\text{--}3.89\text{ V}$ | $< 3.75\text{ V}$ |
| `floor_spacing` | Pairwise floor $d_{ij}$ | $\ge 0.50\text{ m}$ | $0.40\text{--}0.50\text{ m}$ | $< 0.40\text{ m}$ (names pair) |
| `rc_neutral` | Outbound RC PWM | `1500 ± 10 µs`, `T <= 1050` | `1500 ± 25 µs` | `T > 1050` or stick offset |
| `camera_frustum` | 2D `HFOV + VFOV` @ crest | Margin $\ge 0.10\text{ m}$ on X & Y | $0.00\text{--}0.10\text{ m}$ | $< 0.0\text{ m}$ (clips X or Y) |
| `kinematics_bank` | $|v|, |a|, \arctan(\omega_{\text{rot}}^2 R/g)$ | $|a|\le 1.6$, bank $\le 12^\circ$ | bank $12^\circ\text{--}18^\circ$ | $|v_{xy}|>1.5$, $|a|>2.0$, bank $>18^\circ$ |

### 6.2 Four-Layer ROS 2 Pipeline Health Auditor (`2 Hz`)
`preflight_validator_node.py` introspects the live ROS 2 DDS graph (`get_publishers_info_by_topic`, `get_subscriptions_info_by_topic`, `get_node_names_and_namespaces`) while excluding passive observer nodes (`ground_control_websocket_server`, `preflight_validator`) from functional subscriber counts:
1. **Layer 1 — Graph Topology:** Verifies functional publisher and subscriber endpoints exist on identical resolved topic names (`NO_PUBLISHER` / `BROKEN_PIPE`).
2. **Layer 2 — Single-Owner Lock:** Flags `PUB_CONFLICT` if `pub_count > 1` on any odometry or actuator topic.
3. **Layer 3 — DDS QoS Compatibility:** Flags `QOS_MISMATCH` if a `BEST_EFFORT` publisher feeds a `RELIABLE` subscriber or a `VOLATILE` publisher feeds a `TRANSIENT_LOCAL` subscriber.
4. **Layer 4 — Continuous vs. Dormant Edge Split:** Enforces live rolling `Hz` and `age_ms` strictly on **Continuous Streaming Edges** (`Vision -> Traj`, `/swarm/state`, `/dN_fc_status`), while **Command / Pre-Launch Dormant Edges** (`/swarm/emergency_stop`, `/swarm/motor_test`, idle Gazebo twist) audit Layers 1–3 + allowlist `publishable: true` with zero false `0 Hz` alarms.

### 6.3 Advisory Override Governance & Audit Trail
Validation never permanently locks out flight. If `ARM` or `TAKEOFF` is clicked while `swarm_verdict != FLIGHT_READY`, `PreFlightOverrideModal.tsx` presents all active warnings with measured values vs. limits and requires checking a mandatory risk acknowledgment box before enabling `Proceed Anyway`. Confirming dispatches the command, records `RECORD_OVERRIDE` on `/swarm/preflight_ack`, logs a timestamped `PREFLIGHT_OVERRIDE` entry to the Event Console, and tags recorded CSV flight rows with `preflight_override = 1`.

---

## 7. Ground Control Station Backend & Offline Web Portal

- **Lane 1 (`websocket_server.py`, `:8765`):** `SingleThreadedExecutor` draining up to `512` callbacks/tick, `asyncio.Queue(2048)` drop-oldest backpressure, `sensor_msgs/msg/{Image,CompressedImage}` exclusion, localhost `Origin` guard, `ping/pong` RTT responder, and explicit `publish_allowlist` + `service_allowlist` enforcement.
- **Lane 2 (`video_server.py`, `:8080`):** Lazy ROS image subscription (`0%` CPU at `0` clients), single-slot $O(1)$ frame buffer, shared JPEG encoding cache across concurrent tabs, and zero-reencode `CompressedImage` passthrough.
- **4-Layer Frontend (`web_portal/src/`):**
  1. `config/` (`constants.ts`, `profiles.ts`, `topicConfig.ts`, `validatorConfig.ts`)
  2. `services/` (`wsClient.ts`, `topicAdapter.ts`, `mockSimulator.ts`, `flightRecorder.ts`)
  3. `store/` (`telemetryBuffer.ts` 50 Hz `Float32Array` rings, `analytics.ts`, `validatorEngine.ts`, `swarmStore.ts` 10 Hz Zustand store with **Live-ROS `< 2000 ms` precedence** + seamless client dry-run & offline fallback)
  4. `components/` (`Arena3D.tsx`, `Circle2DView.tsx`, `Line2DView.tsx`, `TopCommandBar.tsx`, `MissionControlStrip.tsx`, `ArmedDroneGuardModal.tsx`, `TransitionOverlay.tsx`, and `preflight/{PreFlightValidatorModal, PipelineHealthStrip, MotorTestWorkbench, TagVerificationCard, PreFlightOverrideModal}.tsx`).

---

## 8. Complete ROS 2 Interface Reference & Parameter Single Source of Truth (SSOT)

### 8.1 ROS 2 Topics & Services

| Topic / Service | Interface Type | Rate | Publisher / Client | Subscriber / Server |
|---|---|---|---|---|
| `/{ns}/odometry` | `nav_msgs/msg/Odometry` | 30–50 Hz | `ros_gz_bridge` / `aruco_odometry_bridge` | `unified_healing_swarm`, controllers, `preflight_validator`, `websocket_server` |
| `/{ns}/vision/odom` | `nav_msgs/msg/Odometry` | 30–50 Hz | `aruco_odometry_bridge` | `unified_healing_swarm`, controllers (`localization:=vision`) |
| `/d{k}_odom` | `nav_msgs/msg/Odometry` | 30–50 Hz | `aruco_localization` / `aruco_odometry_bridge` | `pluto_trajectory_controller`, `unified_healing_swarm`, `preflight_validator` |
| `/{ns}/target_pose` | `geometry_msgs/msg/PoseStamped` | 50 Hz | `unified_healing_swarm` | `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, `websocket_server` |
| `/d{k}_trajectory_setpoint` | `nav_msgs/msg/Odometry` | 50 Hz | `unified_healing_swarm` | `pluto_trajectory_controller`, `pluto_cascaded_rc_controller` |
| `/{ns}/cmd_vel` | `geometry_msgs/msg/Twist` | 50 Hz | `unified_healing_swarm` | `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller` |
| `/{ns}/gazebo/command/twist` | `geometry_msgs/msg/Twist` | 50 Hz | `x3_swarm_gazebo_controller` | `ros_gz_bridge` $\to$ Gazebo `MulticopterVelocityControl` |
| `/{ns}/enable` | `std_msgs/msg/Bool` | Event / 50 Hz | `x3_swarm_gazebo_controller` / GCS | `ros_gz_bridge` $\to$ Gazebo rotor enable/cut |
| `/d{k}_drone_command` | `custom_msgs/msg/PlutoMsg` | 50 Hz | `pluto_trajectory_controller` / RC ctrl | `plutonode` (TCP `:23` `MSP_SET_RAW_RC`) |
| `/d{k}_pluto_service` | `custom_msgs/srv/PlutoPilot` | ~50 Hz | `plutonode` | `plutoserver` $\to$ `/d{k}_sensor_data` (`SensorMsg`) |
| `/d{k}_arm` *(Service & Topic)* | `std_srvs/srv/SetBool` / `Bool` | Event | Web GCS (`hardware_pluto` fan-out) | `pluto_trajectory_controller` |
| `/d{k}_fc_status` | `std_msgs/msg/String` (JSON) | 15 Hz | `plutonode` | `preflight_validator`, `websocket_server` |
| `/d{k}_motor_test` | `std_msgs/msg/String` (JSON) | Event | `preflight_validator` / GCS | `plutonode` (`MSP_SET_MOTOR = 214`, disarmed-only) |
| `/aruco/diagnostics` | `std_msgs/msg/String` (JSON) | 5 Hz | `aruco_odometry_bridge` | `preflight_validator`, `websocket_server` |
| `/aruco/origin_locked` | `std_msgs/msg/Bool` | 5 Hz | `aruco_odometry_bridge` | `preflight_validator`, `websocket_server` |
| `/swarm/state` | `std_msgs/msg/String` (JSON) | 10 Hz + events | `unified_healing_swarm` | Controllers, `preflight_validator`, `websocket_server` |
| `/swarm/preflight_status` | `std_msgs/msg/String` (JSON) | 4 Hz | `preflight_validator` | `websocket_server` $\to$ Web Portal |
| `/swarm/preflight_ack` | `std_msgs/msg/String` (JSON) | Event | Web Portal / CLI | `preflight_validator`, `aruco_odometry_bridge` |
| `/swarm/motor_test` | `std_msgs/msg/String` (JSON) | Event | Web Portal / CLI | `preflight_validator` |
| `/swarm/preflight_dryrun` | `std_msgs/msg/String` (JSON) | Event | Web Portal / CLI | `preflight_validator` $\to$ `/swarm/preflight_dryrun_result` |
| `/swarm/command` | `std_msgs/msg/String` (JSON) | Event | Web Portal / CLI | `unified_healing_swarm`, controllers, `aruco_odometry_bridge` |
| `/swarm/emergency_stop` | `std_msgs/msg/Empty` | Event (`<5 ms`) | Web Portal (`Alt+Shift+X`) / CLI | `unified_healing_swarm`, all controllers, `plutonode`, `preflight_validator` |
| `/swarm/land`, `/swarm/reset`, `/swarm/set_task` | `Empty` / `Empty` / `String` | Event | Web Portal / CLI | `unified_healing_swarm`, controllers |

### 8.2 Uniform 7-Key Check Schema (`schema_version: "2.0"`)
Every check object inside `camera_checks`, `swarm_checks`, `algo_validation.checks`, `operator_checks`, `pipeline_health.hops[*].check`, and `drones[*].checks` conforms strictly to:

```json
{
  "status": "NOMINAL | ADVISORY | CRITICAL | PENDING | N/A",
  "value": 1.24,
  "unit": "deg",
  "limit": "<= 3.0 deg",
  "source": "imu",
  "reason": "Level on floor (R=+0.9 deg, P=-0.8 deg).",
  "action": "None"
}
```

---

## 9. Airlink Deployment (ROS 2 Humble / Python 3.10) & Verification Summary

### 9.1 Airlink Humble / Python 3.10 Portability Checklist
- Zero Python 3.11/3.12-only syntax (`type` statements, PEP 604 `X | Y` runtime union evaluations, `tomllib`, or `asyncio.TaskGroup`); all Python modules use `from typing import Any, Dict, List, Optional, Sequence, Set, Tuple` and are verified via Python 3.10 AST target checks and `py_compile`.
- Zero Jazzy-only `rclpy` APIs: graph introspection uses standard ROS 2 Humble `Node.get_publishers_info_by_topic()`, `Node.get_subscriptions_info_by_topic()`, and `Node.get_node_names_and_namespaces()`.
- Zero external CDN dependencies in `src/ground_control/web_portal/dist/` (verified via static bundle scan).

### 9.2 End-to-End Verification Matrix

| Verification Suite | Command / Target | Result |
|---|---|---|
| **Python Compilation & 3.10 AST Audit** | `python3 -m py_compile` + `ast.parse(..., feature_version=(3, 10))` across all 14 created/modified `.py` files | **PASS (14 / 14 files, 0 issues)** |
| **Pre-Flight Validator Unit Tests** | `pytest src/ground_control/test/test_preflight_validator.py -v` (`512 LSB=1g` vs SI, IMU tilt/frozen/NaN, warmup/hysteresis/latch, wrapped yaw `-175°/+175°`, floor spacing, `16:9` VFOV clipping, Line/Circle `N->N-1->2`, motor interlocks, 4-layer pipeline audit) | **7 / 7 PASS** |
| **Self-Healing Swarm Unit Tests** | `pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v` (11 invariants) | **11 / 11 PASS** |
| **CLI Analytical & 2D Frustum Validator** | `ros2 run circular_wave_sim preflight_validator --task both` (`N=4, 3, 2` Line + Circle + Safe Land, `4:3` & `16:9`) | **PASS** |
| **ROS 2 Workspace Build** | `colcon build --symlink-install` across all 7 workspace packages (`1.95 s`) | **7 / 7 PASS (0 build errors)** |
| **Headless E2E Test A (`--mock` + ACKs + Motor Test)** | `preflight_validator --mock` $\to$ `/swarm/preflight_status` (`3.99 Hz`, schema `2.0`) + `/swarm/preflight_ack` + `/swarm/motor_test` (`M5` spin + `STOP_ALL`) $\to$ `INITIALIZING` $\to$ `NO_GO` $\to$ `FLIGHT_READY` | **PASS** |
| **Headless E2E Test B (Live Pipeline + Fault Kill)** | `aruco_odometry_bridge` + `unified_healing_swarm` + `x3_swarm_gazebo_controller` + `preflight_validator` + `websocket_server`; all 4 hops `NOMINAL`, `KILL_DRONE` eviction synced, localizer kill detected `CRITICAL (NO_PUBLISHER)` in **`0.281 s`** (`< 1.5 s`) | **PASS** |
| **Frontend Type-Check & Offline Vite Build** | `npx tsc --noEmit && npm run build` (`2,198` modules, `4.50 s`) + `dist/` external CDN URL scan | **PASS (0 TS errors, 0 CDN URLs)** |
| **README Execution Smoke Suite** | Verified `ros2 pkg executables`, `--show-args` across 4 launch files, live `ground_control.launch.py` HTTP `/health` (`200 OK`) + WS `ping/pong` + `/swarm/preflight_status`, and offline `dist/` static HTTP server | **PASS** |
| **Anonymity & Hygiene Audit** | Case-insensitive grep across 50 modified/created/manifest files + frozen-boundary check | **PASS (0 identifying strings, 0 stubs)** |
