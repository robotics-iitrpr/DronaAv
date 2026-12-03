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
        FSM["UnifiedHealingSwarmNode (18-State FSM)<br/>Task 1 Line Wave (3d->2d->1d)<br/>Task 2 Circular Wave (0.80->0.65->0.50 m)<br/>READY_TO_START + OBSTACLE_HOLD + SINGLE_LAND_HOLD"]
        MON["SwarmFaultMonitor<br/>3.0s Fly-Grace + 3.0s Hover-Wait<br/>2D XY (Circle) / 3D (Line) Guard + 1.5s Infra Guard"]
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
    WAITING_ODOM --> READY_TO_START : All N odoms fresh (wait_for_start_cmd=true)
    WAITING_ODOM --> TAKEOFF : wait_for_start_cmd=false
    READY_TO_START --> WAITING_ODOM : Odom lost
    READY_TO_START --> TAKEOFF : START_SWARM / /swarm/takeoff
    TAKEOFF --> ALIGN_CIRCLE
    TAKEOFF --> ALIGN_LINE
    ALIGN_CIRCLE --> CIRCULAR_WAVE
    ALIGN_LINE --> LINE_WAVE
    CIRCULAR_WAVE --> SINGLE_LAND_HOLD : LAND_DRONE(id)
    LINE_WAVE --> SINGLE_LAND_HOLD : LAND_DRONE(id)
    SINGLE_LAND_HOLD --> LEVEL_Z : Touchdown latch/floor confirm
    CIRCULAR_WAVE --> FAULT_FLY_GRACE : Odom >250ms or Err >0.40m
    LINE_WAVE --> FAULT_FLY_GRACE : Odom >250ms or Err >0.40m
    FAULT_FLY_GRACE --> CIRCULAR_WAVE : Recovered >=0.50s
    FAULT_FLY_GRACE --> LINE_WAVE : Recovered >=0.50s
    FAULT_FLY_GRACE --> FAULT_HOVER_WAIT : 3.0s elapsed OR Proximity <0.45m
    FAULT_HOVER_WAIT --> KILL_AND_CLEAR : 3.0s elapsed
    KILL_AND_CLEAR --> LEVEL_Z : Branch A Floor / Branch B Tumble (1.50s)
    KILL_AND_CLEAR --> OBSTACLE_HOLD : Branch C Timeout (>=2.00s)
    OBSTACLE_HOLD --> LEVEL_Z : CONFIRM_FLOOR_CLEAR or late Branch A drop
    LEVEL_Z --> RECONFIG_XY : 1.80s quintic/Hermite Z-level
    RECONFIG_XY --> CIRCULAR_WAVE : N>=2 Polar Shrink (2.80s)
    RECONFIG_XY --> LINE_WAVE : N>=2 Line Shrink (2.80s)
    RECONFIG_XY --> DEGRADED_HOVER : N==1 Solo Centroid
    CIRCULAR_WAVE --> LAND : /swarm/land
    LINE_WAVE --> LAND : /swarm/land
    LAND --> COMPLETED : Touchdown Latch
    CIRCULAR_WAVE --> GLOBAL_FAILSAFE : Correlated >=2 Drops (1.5s) or E-Stop
    LINE_WAVE --> GLOBAL_FAILSAFE : Correlated >=2 Drops (1.5s) or E-Stop
```

- **Key Safety Guards (`fault_monitor.py` & `unified_healing_swarm.py`):**
  - **`0.25 s` Odom Watchdog & `0.40 m` Drift Trigger** with **`0.50 s` Recovery Hysteresis** (`err < 0.25 m` continuously for `0.50 s` required to cancel a transient fault).
  - **`< 0.45 m` Rear-End Proximity Guard & Mode-Specific Active Separation:** Immediately short-circuits `FAULT_FLY_GRACE` into `FAULT_HOVER_WAIT` (quintic brake over `0.70 s`). During active wave & reconfiguration, **Circular Wave** enforces a **2D XY planar cylindrical guard** ($d_{xy} < 0.40\text{ m}$ `d_safe_xy`, hard clamp `>= 0.35 m`, `3`-tick / `60 ms` debounce, `+0.05 m` hysteresis, exempting `confirmed_grounded_drones`), while **Line Wave** preserves **3D Euclidean** separation (`d_safe = 0.40 m`).
  - **Mode-Aware Floor Persistence Filter (`0.25 s` Sim / `0.30 s` HW):** Requires `z <= floor_z_threshold` (`0.12 m` Gazebo / `0.15 m` Pluto hardware — tightened from legacy `0.25 m`) and `|vz| <= floor_vz_threshold` (`0.08` sim / `0.10` hw) continuously to reject transient monocular `solvePnP` Z-glitches.
  - **`1.50 s` Correlated Multi-Drone Drop Guard:** Simultaneous loss of $\ge 2$ drones indicates camera/Wi-Fi infrastructure failure and triggers fleet-wide `GLOBAL_FAILSAFE` instead of sequential single-drone evictions.
  - **Sim vs. Hardware Eviction Split:** Gazebo cuts `/<ns>/enable = False` (or `-1.5 m/s` fallback drop when unbridged); physical Pluto controllers immediately output neutral sticks + `1000 µs` throttle + `AUX4 = 1200` disarm (never commanding a powered `-1.5 m/s` dive).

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
Validation never permanently locks out flight. If `ARM`, `Takeoff`, or `Start Swarm` is clicked while `swarm_verdict != FLIGHT_READY` (Pre-Flight Pill $\neq$ `GREEN`), `PreFlightOverrideModal.tsx` presents all active warnings with measured values vs. limits (`Possible Cause` + smart routing back to tab 1/2/3 via `Return to Pre-Flight`) and requires checking a mandatory risk acknowledgment box before enabling `Proceed Anyway`. Confirming dispatches the command, records `RECORD_OVERRIDE` on `/swarm/preflight_ack`, logs a timestamped `PREFLIGHT_OVERRIDE` entry to the Event Console, and tags recorded CSV flight rows with `preflight_override = 1`.

---

## 7. Ground Control Station Backend & Offline Web Portal

- **Lane 1 (`websocket_server.py`, `:8765`):** `SingleThreadedExecutor` draining up to `512` callbacks/tick (`IDLE_SPIN_SLEEP_SEC = 0.002`), `asyncio.Queue(2048)` drop-oldest backpressure, `sensor_msgs/msg/{Image,CompressedImage}` exclusion, localhost `Origin` guard, `ping/pong` RTT responder, and explicit `publish_allowlist` + `service_allowlist` enforcement.
- **Lane 2 (`video_server.py`, `:8080`):** Lazy ROS image subscription (`0%` CPU at `0` clients), single-slot $O(1)$ frame buffer, shared JPEG encoding cache across concurrent tabs, and zero-reencode `CompressedImage` passthrough.
- **4-Layer Frontend (`web_portal/src/`):**
  1. `config/` (`constants.ts`, `profiles.ts`, `topicConfig.ts`, `validatorConfig.ts`, `tourConfig.ts`)
  2. `services/` (`wsClient.ts`, `topicAdapter.ts`, `mockSimulator.ts`, `flightRecorder.ts`) + `utils/format.ts` (`fmtNum`)
  3. `store/` (`telemetryBuffer.ts` 50 Hz `Float32Array` rings, `analytics.ts`, `validatorEngine.ts`, `swarmStore.ts` 10 Hz Zustand store with **Live-ROS `< 2000 ms` precedence**, `3.5 s` `Start Swarm` watchdog, strict `NA` pure-hardware handling & seamless client dry-run fallback)
  4. `components/` (`Arena3D.tsx`, `Circle2DView.tsx`, `Line2DView.tsx`, `TopCommandBar.tsx`, `MissionControlStrip.tsx`, `CameraPanel.tsx`, `DroneFleetSection.tsx`, `SwarmHealthPanel.tsx`, `EventConsole.tsx`, `ArmedDroneGuardModal.tsx`, `TransitionOverlay.tsx`, `drawers/{ConfigMapperDrawer,AllTopicsInspectorDrawer,PostFlightSummaryModal}.tsx`, `tour/OnboardingTour.tsx`, and `preflight/{PreFlightValidatorModal, ContinuousTelemetryGraphModal, PipelineHealthStrip, MotorTestWorkbench, TagVerificationCard, PreFlightOverrideModal}.tsx`).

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
| **Self-Healing Swarm Unit Tests** | `pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v` (expanded from initial `11` invariants to **`19` tests** covering `SET_SPEED` `[0.25, 1.50]`, Branch A/B/C `KILL_AND_CLEAR`, `OBSTACLE_HOLD`, `SINGLE_LAND_HOLD`, `READY_TO_START`, Circular 2D XY 3-tick debounce vs Line 3D Euclidean, & grounded pillar off-switch) | **19 / 19 PASS** |
| **Headless ROS 2 Multi-Node E2E Suite** | `pytest src/circular_wave_sim/circular_motion/test_headless_ros2_e2e.py -v` (`Scenarios 1–5` Circular + `Scenario 6` Line Wave across real `aruco_odometry_bridge`, `unified_healing_swarm`, & `x3_swarm_gazebo_controller` processes) | **2 / 2 Suites (6 Scenarios) PASS** |
| **CLI Analytical & 2D Frustum Validator** | `ros2 run circular_wave_sim preflight_validator --task both` (`N=4, 3, 2` Line + Circle + Safe Land, `4:3` & `16:9`) | **PASS** |
| **ROS 2 Workspace Build** | `colcon build --symlink-install` across all 7 workspace packages (`1.95 s`) | **7 / 7 PASS (0 build errors)** |
| **Headless E2E Test A (`--mock` + ACKs + Motor Test)** | `preflight_validator --mock` $\to$ `/swarm/preflight_status` (`3.99 Hz`, schema `2.0`) + `/swarm/preflight_ack` + `/swarm/motor_test` (`M5` spin + `STOP_ALL`) $\to$ `INITIALIZING` $\to$ `NO_GO` $\to$ `FLIGHT_READY` | **PASS** |
| **Headless E2E Test B (Live Pipeline + Fault Kill)** | `aruco_odometry_bridge` + `unified_healing_swarm` + `x3_swarm_gazebo_controller` + `preflight_validator` + `websocket_server`; all 4 hops `NOMINAL`, `KILL_DRONE` eviction synced, localizer kill detected `CRITICAL (NO_PUBLISHER)` in **`0.281 s`** (`< 1.5 s`) | **PASS** |
| **Frontend Type-Check & Offline Vite Build** | `npx tsc --noEmit && npm run build` (`2,198` modules, `4.50 s`) + `dist/` external CDN URL scan | **PASS (0 TS errors, 0 CDN URLs)** |
| **README Execution Smoke Suite** | Verified `ros2 pkg executables`, `--show-args` across 4 launch files, live `ground_control.launch.py` HTTP `/health` (`200 OK`) + WS `ping/pong` + `/swarm/preflight_status`, and offline `dist/` static HTTP server | **PASS** |
| **Anonymity & Hygiene Audit** | Case-insensitive grep across 50 modified/created/manifest files + frozen-boundary check | **PASS (0 identifying strings, 0 stubs)** |

---

## 10. Branch Evolution, Engineering Decisions & Trade-Off Matrix

### 10.1 Cross-Branch Development Evolution (Sanitized Lineage)

Research across the complete development history establishes the exact architectural progression of the stack:
1. **`feat/swarm-circular-wave` (6 commits ahead of `main`):** Created the standalone Gazebo Harmonic `swarm_four.sdf` world, centered `10 ft` (`3.048 m`) overhead camera model, scalable circular wave trajectory math, `pluto_cascaded_rc_controller.py`, `px4_rpyt_bridge.py`, and initial `/swarm/emergency_stop` support.
2. **`feat/self-healing-circular-wave` (8 commits ahead of `main`):** Added ROS-independent `ring_geometry.py` & `fault_monitor.py`, the sequential `3s + 3s` self-healing circular swarm (`4 -> 3 -> 2 -> 1`), Gazebo `/enable` true-kill rotor cutoff, monotonic velocity-limited Zero-Bounce Safe Land (`<= 0.32 m/s`), and controller `LANDED` touchdown latching.
3. **`feat/swarm-gcs` (19 commits ahead of `main`):** Introduced the foundational Pluto 1.2 Wi-Fi STA MSP stack (`plutodrone`, `plutoserver`, `pluto_trajectory_controller`), Two-Lane Localhost GCS (`websocket_server` `:8765`, `video_server` `:8080`), 100% offline Light Studio Web Portal, PCA mode-availability gating, strict `NA` telemetry gating, `ArmedDroneGuardModal`, and atomic `Stop -> Flush -> Restart` `TransitionOverlay`.
4. **`feat/unified-healing-swarm` (30 commits ahead of `main`):** Unified Task 1 (Collinear Line Wave, Hungarian + 2-opt assignment, $L=(N-1)d$ contraction) and Task 2 (Circular Wave) inside `unified_healing_swarm.py`; added the 6-domain Pre-Flight Validator, 4-layer ROS graph/QoS auditor, Primus V5 `M5–M8` MSP motor bench, `/d{id}_fc_status` (`15 Hz`), 5-tab Continuous Live Graphs, 44-column CSV exporter, native-aspect `CameraPanel`, isotropic `1:1` Algo Dry-Run, and the opt-in 13-step `OnboardingTour`.
5. **`feat/interactive-gcs-walkthrough` (32 commits ahead of `main`):** Completed QA bug-hunt hardening for the 13-step walkthrough (`evenodd` `resolveNonOverlappingRects()` overlap trimming, Step-13 unshielded `REMOTE E-STOP`, sticky-header upward glide on Steps 10–11, upward Step-4 Quick-Jump menu, README & `tsconfig` cleanup).
6. **`feat/swarm-edge-case-hardening` $\to$ `swarm-gcs-and-algo-final` (35 commits ahead of `main`):** Implemented full-stack edge-case hardening across ROS 2 planner, controllers, vision bridge, and Web Portal: `READY_TO_START` gate + `3.5 s` `Start Swarm` watchdog (`6` Coral-Red error banners), mid-wave `SET_SPEED` (`0.25x..1.50x`, `0.60 s` ramp, trapezoidal phase integration), 3-branch `KILL_AND_CLEAR` + `OBSTACLE_HOLD` + `CONFIRM_FLOOR_CLEAR`, solo `SINGLE_LAND_HOLD` (`LAND_DRONE`) freezing survivors, Circular-only `2D XY` cylindrical proximity guard (`d_safe_xy >= 0.35 m`, 3-tick debounce, confirmed-grounded pillar off-switch), mode-aware `floor_z_threshold` (`0.12 m` sim / `0.15 m` hw), pure-hardware strict `NA` formatting (`fmtNum`), synchronized 13-step walkthrough, `19` unit tests, and `test_headless_ros2_e2e.py`.

### 10.2 Comprehensive Engineering Decisions & Trade-Offs Matrix

| ID | Subsystem | Problem / Failure Mode Encountered | Rejected Alternative(s) | Selected Architecture & Exact Mechanism | Quantitative / Engineering Rationale | Source Code Evidence |
|---|---|---|---|---|---|---|
| **ED-01** | Swarm Architecture | Monolithic planner script coupled kinematics, fault heuristics, and actuator outputs, blocking fast pure-Python testing and hardware reuse. | Keeping one monolithic node or embedding vehicle PID gains in the trajectory generator. | Decoupled 3-tier ROS 2 pipeline: Pure-Python math/fault (`ring_geometry.py`, `fault_monitor.py`) $\to$ Unified Planner (`unified_healing_swarm.py`) $\to$ Sim/Pluto/PX4 controllers via `/target_pose` + `/cmd_vel`. | Enables sub-second pure-Python verification of all math & FSM transitions and seamless Gazebo-to-Pluto backend swaps. | `unified_healing_swarm.py`, `ring_geometry.py`, `fault_monitor.py` |
| **ED-02** | Wave Kinematics | Multiplying orbital/wave frequency by wall-clock time ($\omega t$) caused discontinuous setpoint jumps whenever speed was scaled mid-wave or resumed from `HOVER_FREEZE`. | Resetting wall-clock phase offsets manually on every speed or pause event. | Independent frequencies ($\omega_{\text{rot}} \neq \omega_{\text{wave}}$) + **incremental trapezoidal phase integration** ($\phi_{k+1} = \text{wrap}_{[-\pi,\pi]}(\phi_k + \frac{\omega_{k-1}+\omega_k}{2}\Delta t)$) driven by `0.60 s` quintic speed ramps. | Guarantees zero positional discontinuity and exact finite-difference velocity continuity across `[0.25, 1.50]x` `SET_SPEED` updates and pauses. | `unified_healing_swarm.py :: _compute_wave_envelopes_and_step` |
| **ED-03** | Circular Morphing | Cartesian straight-line reconfiguration cut inward across the circle chord, risked central crossings, and wrapped across $\pm180^\circ$ (`340°` spins). | Direct linear XYZ splines or hardcoded namespace indices. | `solve_minimum_displacement_slots` with circular-mean `atan2(sin, cos)` anchor, `wrap_angle_pi`, cyclic order preservation, and `PolarReconfigSpline`. | Eliminates chord-cutting, guarantees zero trajectory crossings, and eliminates branch-cut spin reversals. | `ring_geometry.py :: solve_minimum_displacement_slots` |
| **ED-04** | Self-Healing Sequence | Morphing XY and Z simultaneously during active wave oscillation risked mid-air downwash coupling and tilted crossings. | Continuous 3D on-the-fly morphing. | Sequential 4-stage recovery: Brake (`0.70 s`) $\to$ `LEVEL_Z` (`1.80 s`) $\to$ `RECONFIG_XY` (`2.80 s`) $\to$ Fresh quintic Wave Ramp-In (`2.0 s`). | Decouples vertical leveling from horizontal contraction; `RECONFIG_XY > 5.0 s` separation deadlock cleanly triggers `GLOBAL_FAILSAFE`. | `unified_healing_swarm.py` |
| **ED-05** | Fault Filtering | Single-frame ArUco tag dropouts or gust spikes triggered nuisance evictions on healthy drones. | Immediate eviction on first `err > 0.40 m` or single missed frame. | `3.0 s` `FAULT_FLY_GRACE` (`< 0.45 m` rear-end early-hold) + `3.0 s` `FAULT_HOVER_WAIT` + `0.50 s` `recovery_hysteresis_sec` (`< 0.25 m`) + `0.25–0.30 s` floor-Z persistence filter + `1.50 s` correlated-drop `GLOBAL_FAILSAFE`. | Absorbs transient flicker up to `0.50 s` and single-frame Z noise while isolating dead hardware deterministically inside `6.0 s`. | `fault_monitor.py :: SwarmFaultMonitor` |
| **ED-06** | 3-Branch `KILL_AND_CLEAR` | Legacy blind timers (`1.2–5.0 s`) risked contracting over a drone that ignored disarm, while unconditional floor-Z waiting deadlocked forever if a tumbled drone lost its overhead ArUco tag mid-air. | Fixed timer or unconditional `z <= floor_z` wait. | 3-branch classifier: **Branch A** (fresh odom `age <= 0.30 s` confirms $z \le z_{\text{floor}}$, $|v_z| \le v_{z,\text{floor}}$ for `floor_confirm_sec`), **Branch B** (post-kill odom loss corroborated by `armed==False`, `vz < -0.50 m/s`, or monotone drop `>= 0.12 m` + `1.50 s` ballistic wait), **Branch C** (`>= 2.00 s` $\to$ `OBSTACLE_HOLD` requiring `CONFIRM_FLOOR_CLEAR`). | Eliminates tumbled-tag deadlocks while preventing blind contraction into hovering obstacles. | `unified_healing_swarm.py :: _step_kill_and_clear` |
| **ED-07** | Deliberate Exclusion: Moving Rogue Evasion | Automated TTC closing-velocity evasion or full-fleet auto-landing during dynamic intrusions causes severe false-positive triggers and prop-wash collapses in light `58 g` fleets during graded runs. | Automated velocity-based rogue evasion or swarm-wide forced landing. | **Explicitly omitted.** Stationary hovering hazards trigger `OBSTACLE_HOLD` + active proximity pillar + operator `Land Surviving Drones` / `Confirm Floor Clear` / single-click `REMOTE E-STOP`. | Preserves baseline graded scoring integrity while retaining immediate human E-Stop authority. | `unified_healing_swarm.py`, `Swarm_Edge_Case_Hardening` |
| **ED-08** | Circular `2D XY` vs Line `3D` Proximity | With $A = 0.25\text{--}0.30\text{ m}$, opposite wave phases give $\Delta z \approx 0.50\text{--}0.60\text{ m} > 0.40\text{ m}$, allowing two Circular drones to stack vertically ($\Delta_{xy} = 0$) and suffer downwash collapse or dropped-drone impact. | Keeping 3D Euclidean proximity on Circular Wave, or forcing `2D XY` onto stationary-XY Line Wave. | Circular Wave enforces **2D XY planar cylindrical guard** ($d_{xy} < 0.40\text{ m}$, `>= 0.35 m` floor clamp from `0.18 m` rotor span + `0.05 m` latency + `0.09 m` braking = `0.32 m`, `3`-tick / `60 ms` debounce, `+0.05 m` hysteresis, exempting `confirmed_grounded_drones`). Line Wave keeps **3D Euclidean** separation. | Stops vertical stacking and mid-air drop overlaps in Circular Wave while exempting confirmed floor wrecks so $N-1$ rings shrink safely above dead hardware. | `unified_healing_swarm.py :: _min_airborne_separation_xy` |
| **ED-09** | Solo Soft-Land (`LAND_DRONE`) | Shrinking the swarm while one target drone is descending creates asymmetric spacing and downwash interference. | Continuing wave orbit or shrinking before touchdown. | `SINGLE_LAND_HOLD`: smooth `0.70 s` brake $\to$ freeze surviving $N-1$ in `(X, Y, Z)` while `landing_drone` descends monotonically (`<= 0.32 m/s`, vertical APF zeroed, `0.75 s` arm race guard) $\to$ touchdown latch / floor confirm $\to$ `LEVEL_Z -> RECONFIG_XY`. | Verified `< 2.5 cm` survivor hold drift in headless E2E before ring shrinkage begins. | `unified_healing_swarm.py :: _step_single_land_hold` |
| **ED-10** | Zero-Bounce Safe Land | Standard position step landing suffered upward `ki_z` windup and vertical APF repulsion bounce near the floor. | Raw `z = 0` step setpoint. | Monotonic Hermite/quintic `eval_safe_land_z_vz` (`<= 0.32 m/s`, `T >= max(2.5, z0/0.30, 1.875*dz/0.32)`) + controller clamping `int_pos[2] <= 0`, zeroing `rep[2]=0`, clipping `vz <= 0`, and latching `LANDED` after `0.25 s` at `z <= 0.12 m`. | Eliminates ground bounce completely and disarms motors deterministically on contact. | `ring_geometry.py`, `x3_swarm_gazebo_controller.py`, `pluto_cascaded_rc_controller.py` |
| **ED-11** | Webpage Start Gate & Exclusion of Auto-Spawn | Auto-launching on first odometry packet skipped manual arena go/no-go verification; auto-spawning Gazebo from the browser risks orphan daemon conflicts. | Immediate takeoff after `WAITING_ODOM` or browser-managed Gazebo subprocesses. | `wait_for_start_cmd:=true` latches `READY_TO_START` (`d_armed=False`); UI `Start Swarm` dispatches `START_SWARM` under a **`3.5 s` closed-loop watchdog** surfacing 6 diagnostic Coral-Red error codes. | Clean manual launch gate with root-cause feedback; simulation launch stays explicit in CLI. | `swarmStore.ts :: requestStartSwarm`, `unified_healing_swarm.py` |
| **ED-12** | Two-Lane GCS + `512` Drain | Image pixel payloads over WebSocket congested JSON serialization and delayed E-Stop; `100 msg/s` `spin_once` starved 50 Hz multi-drone feeds. | Single `rosbridge_suite` WebSocket carrying base64 video. | `websocket_server.py` (`:8765`, `MAX_DRAIN_PER_TICK=512`, `Queue(2048)` drop-oldest, skipping `IMAGE_MESSAGE_TYPES`) + `video_server.py` (`:8080` lazy MJPEG). | Sub-`5 ms` command delivery alongside `0%` idle CPU video transport. | `websocket_server.py`, `video_server.py` |
| **ED-13** | Pure-Hardware `NA` Strictness | Zero-initialized coordinates rendered phantom origin drones and triggered false collision/battery alarms before hardware packets arrived. | Defaulting numeric fields to `0.0`. | Nullable types throughout `telemetryBuffer` / `swarmStore` / `format.ts` (`fmtNum` renders `NA` for `null`/`NaN` vs genuine `0.00`), skipping `!hasOdom` actors in 3D/2D, pen-up `null` graph breaks, and `NA` CSV cells. | Zero false alarms prior to first Pluto/ArUco telemetry arrival. | `format.ts`, `analytics.ts`, `telemetryBuffer.ts` |
| **ED-14** | Offline UI & `enable_self_healing` Gate | Arena LANs lack internet access, and baseline 4-drone graded flights must not trigger accidental evictions during benign turbulence. | External CDNs or non-toggleable eviction. | 100% offline Vite/React 18/Three.js Light Studio bundle + `enable_self_healing:=false` runtime parameter (retaining start gate, speed scaling, soft land, E-Stop, and proximity safety). | Full arena autonomy offline plus safe toggling between graded baseline and self-healing runs. | `unified_healing_swarm.py`, `package.json` |
| **ED-15** | Validator & Walkthrough Hardening | Unsigned MSP reads flipped negative tilt; `0.82` camera ratio distorted `4:3`/`16:9`; overlapping tour blur cutouts & shields blocked E-Stop on Step 13. | Fixed constants and naive overlay geometry. | Signed `read_s16`/`read_s32` MSP decoding (`Protocol.py`), `PROFILE_CAMERA_DEFAULTS` (`CameraPanel.tsx`), `resolveNonOverlappingRects()` 2 px trimming + unshielded `remote-estop` & `tour-toggle` (`OnboardingTour.tsx`). | Exact attitude polarity, distortion-free `80% FOV` overlays, and uninterrupted E-Stop reachability during tours. | `Protocol.py`, `CameraPanel.tsx`, `OnboardingTour.tsx` |

---

## 11. Consolidated SSOT Threshold & Parameter Additions (`feat/swarm-edge-case-hardening`)

| Parameter / Constant | Verified Default | Clamp / Rule | Scope & File |
|---|---|---|---|
| `wait_for_start_cmd` | `true` | Holds `READY_TO_START` until `START_SWARM` / `/swarm/takeoff` | `unified_healing_swarm.py`, `unified_swarm_live.launch.py` |
| `d_safe_xy` | `0.40 m` | Clamped `>= 0.35 m`; `3`-tick (`60 ms`) debounce; `+0.05 m` (`0.45 m`) hysteresis | `unified_healing_swarm.py` (`circle_wave` ONLY; `line_wave` uses 3D `d_safe = 0.40 m`) |
| `floor_z_threshold` / `floor_vz_threshold` / `floor_confirm_sec` | `0.12 m / 0.08 m/s / 0.25 s` (Sim) \| `0.15 m / 0.10 m/s / 0.30 s` (HW) | Mode-auto when `-1.0`; tightened from legacy `0.25 m` | `unified_healing_swarm.py`, `fault_monitor.py`, `pluto_cascaded_rc_controller.py` |
| `speed_scale` & `speed_ramp_sec` | `1.0` & `0.60 s` | Clamped `[0.25, 1.50]`; `t_wave >= 3.0 s`, `t_rot >= 6.0 s`; UI presets `0.5x, 0.75x, 1.0x, 1.25x` | `unified_healing_swarm.py`, `MissionControlStrip.tsx`, `mockSimulator.ts` |
| `kill_ballistic_wait_sec` / `kill_airborne_timeout_sec` | `1.50 s` / `2.00 s` | Branch B tumble corroboration (`age > 0.35 s` + disarm or `vz < -0.50 m/s` or `drop >= 0.12 m`) vs Branch C `OBSTACLE_HOLD` | `unified_healing_swarm.py` (`_is_branch_b_tumble_corroborated`) |
| `SINGLE_LAND_HOLD` braking & arm race guard | `0.70 s` brake / `0.75 s` elapsed before reading `armed==False` | Survivors frozen in `(X, Y, Z)` while `landing_drone` descends `<= 0.32 m/s` | `unified_healing_swarm.py`, `x3_swarm_gazebo_controller.py`, `pluto_cascaded_rc_controller.py` |
| `Start Swarm` Closed-Loop Watchdog | `3500 ms` (`3.5 s`) | Emits 6 Coral-Red error codes (`WS_DISCONNECTED`, `ALLOWLIST_LOCKED`, `PLANNER_OFFLINE`, `WAITING_ODOM`, `REJECTED_ACK`, `TIMEOUT_3_5S`) | `swarmStore.ts` (`requestStartSwarm`), `MissionControlStrip.tsx` |
| Updated `/swarm/command` Wire Actions | `START_SWARM`, `SET_SPEED`, `LAND_DRONE`, `CONFIRM_FLOOR_CLEAR`, `KILL_DRONE`, `CANCEL_FAULT`, `LAND_ALL`, `ESTOP`, `RESET_SESSION` | Note: planner reads `speed_scale` / `t_wave` / `t_rot`; mock simulator accepts both `scale` & `speed_scale`; align WS payload key `speed_scale` on future live speed calls | `unified_healing_swarm.py`, `mockSimulator.ts`, `swarmStore.ts` |
| `/swarm/state` Edge-Case Hardening Fields | `wait_for_start_cmd`, `missing_odom_drones`, `landing_drone`, `landed_drones`, `confirmed_grounded_drones`, `obstacle_hold_drones`, `proximity_mode` (`2d_xy`\|`3d_euclidean`), `d_safe_active_m`, `floor_z_threshold_m`, `speed_scale_current`, `speed_scale_target`, `effective_t_wave`, `effective_t_rot`, `slot_line_offset_m` | Published at `10 Hz` + immediate transition/ACK push | `unified_healing_swarm.py :: build_swarm_state_dict` |
| `/swarm/mock_fault` Extended Modes | `freeze_pose`, `drop_odom`, `tumble_kill`, `ignore_kill`, `recover` | Simulates Branch B gravity tumble & Branch C hovering zombie in `aruco_odometry_bridge.py` | `aruco_odometry_bridge.py :: _mock_fault_callback` |

---

## 12. Exhaustive Web Portal (GCS Cockpit) Abilities, CSV Schema & Walkthrough Reference

### 12.1 Complete Web Portal UI Capability Inventory
1. **`TopCommandBar.tsx`:** `LIVE WS / MOCK` source toggle; single-active `Task 1: Line Wave` / `Task 2: Circular Wave` tab toggle; packet-rate/clock/cycle pills (`NA` before telemetry in Live mode); dynamic FSM stepper displaying pulsing `READY TO START`, `LANDING X3_k`, `OBSTACLE HOLD`, or `AWAITING ODOM (N)`; 3-color Pre-Flight Readiness Pill (**GREEN** `PRE-FLIGHT READY`, **YELLOW** `PRE-FLIGHT CAUTION (k)`, **RED** `PRE-FLIGHT WARNING (k)` / `WARMUP %` / `VALIDATION REQUIRED` + `LATCHED` badge); `Live Graphs`, `CSV`, `Topics`, `Config`, Mock-only `? Tour` / `Stop Tour`, and unblocked single-click `REMOTE E-STOP` (`Alt+Shift+X`).
2. **`MissionControlStrip.tsx`:** Emerald/Royal `Start Swarm` button (`Running` pill once airborne) + `3.5 s` closed-loop watchdog banners; Mid-Wave Speed Scaling pills (`0.5x | 0.75x | 1.0x | 1.25x`) with live `Tw` & `Tr` readout; 2-step `ARM SWARM` (`3.0 s` confirm window); sequential stage buttons (`Takeoff`, `Align`, `Start Wave`, `Land`, `Hover / Freeze`, `Restart Sim`); conditional `OBSTACLE_HOLD` banner (`Land Surviving Drones` + 2-step `Confirm Floor Clear (Visual)`); conditional `SINGLE_LAND_HOLD` descent strip (`z -> floor_z_threshold`); and Mock Fault Sim strip (`Freeze (3s+3s)`, `Drop Odom`, `Instant Kill`, `Tumble Kill (Branch B)`, `Ignore Kill (Branch C)`, `Drift Spike`).
3. **`VizStage.tsx`, `Arena3D.tsx`, `Circle2DView.tsx`, `Line2DView.tsx`:** Interactive Three.js 3D Arena (`Iso / Side / Top` presets, floor grid, geofence wireframe, 10 ft camera FOV frustum cone, dashed planned trajectories, translucent setpoints, solid quadrotors with yaw arrows, `140`-pt trails, drift tethers, Circular `2D XY` vs Line `3D` breach beams, `OBSTACLE_HOLD` pulsing Coral Red vertical hazard pillars, dimmed `[LANDED]` pads, `!hasOdom` phantom suppression, and `Awaiting Drone Telemetry (NA)` card); plus Circle Orbit Radar (`0.80 -> 0.65 -> 0.50 m`, `Z(t)` strip) and Line Side Elevation view.
4. **`CameraPanel.tsx`:** Dedicated MJPEG viewer (`video_server :8080`), dynamic topic dropdown, `5..30 FPS` selector, zero-distortion **`Fit / 1:1 Native`** toggle matched to natural/`PROFILE_CAMERA_DEFAULTS` aspect ratio, **`80% Safe FOV`** floor placement guide, and perspective-projected Mock ArUco canvas.
5. **`SwarmHealthPanel.tsx` & `EventConsole.tsx`:** Live RMS drift, Peak drift, **`Min Separation`** with mode badge (**`2D XY`** in Circular vs **`3D`** in Line), geofence/FOV compliance, ArUco lock %, strict `NA` display before live telemetry, and filterable `250`-entry event log (`ALL / ALERTS / COMMANDS / FSM`).
6. **`DroneFleetSection.tsx`:** Auto-adapts between Detailed Cards ($N \le 4$) and Compact Table ($N = 5..10$); strict `fmtNum` `NA` vs `0.00`; per-axis `ΔX/ΔY/ΔZ` drift bars; 1S LiPo voltage/timer (`450 s`); localization Hz/age; lifecycle badges (`AWAITING TELEMETRY`, `READY`, `ACTIVE`, `MONITORING`, `KILLING Xs`, `LANDING`, `LANDED`, `OBSTACLE HOLD`, `EVICTED`); and per-drone 2-step `Land`, 2-step `Kill / Disarm`, `Cancel Fault`, and `Confirm Floor Clear`.
7. **`PreFlightValidatorModal.tsx` & `PreFlightOverrideModal.tsx`:** Profile switcher, 7 Mock scenarios (`all_pass`, `imu_tilt`, `low_battery`, `too_close`, `algo_fov_breach`, `pipeline_broken`, `warmup`), clickable warnings routing straight to failing tabs/hops, `POSSIBLE_CAUSE_CATALOG` hints, JSON Certificate export, Tab 1 (`PipelineHealthStrip` + native-aspect Camera Preview + `TagVerificationCard` + `4` physical sign-offs), Tab 2 (`MotorTestWorkbench` SVG `M5–M8`, PWM `<= 1250/1300 us`, duration `<= 2000 ms`, `STOP ALL MOTORS`, `PASS/FAIL`), Tab 3 (isotropic `1:1` `X-Y` + `X-Z` Algo Dry-Run for $N \to N-1 \to 2$, `Use R_min`, `Use A_max`), plus Advisory Override modal (`Return to Pre-Flight` + `Proceed Anyway`).
8. **`ContinuousTelemetryGraphModal.tsx`:** `30 s` rolling `300`-sample (`10 Hz`) canvas plotter with pen-up `null` breaks, crosshair hover readout (`NA`), Pause/Resume, drone filter pills, `Export Window CSV` (`19` columns), and **5 exact metric tabs**: (1) `1. IMU Attitude (R/P/Y)`, (2) `2. Position & Alt (Z/X/Y)`, (3) `3. Drift & Separation d_min`, (4) `4. 1S LiPo & Vision Hz`, (5) `5. Speed & RC Throttle`.
9. **`flightRecorder.ts` & `PostFlightSummaryModal.tsx`:** Exports synchronized **44-column flight CSV** (`swarm_flight_*.csv`, emitting `NA` for `null` cells) + structured event JSON (`swarm_events_*.json`):
   `t_sec, mode, fsm_stage, fsm_sh_state, drone_id, drone_status, target_radius_m, target_line_length_m, slot_angle_deg, slot_line_offset_m, wave_phase_deg, x, y, z, tx, ty, tz, dx, dy, dz, err_3d, swarm_rms_drift_cm, vx, vy, vz, speed_mps, roll_deg, pitch_deg, yaw_deg, cmd_vx, cmd_vy, cmd_vz, rc_roll, rc_pitch, rc_throttle, rc_yaw, battery_v, battery_pct, loc_hz, odom_age_ms, min_sep_m, loc_ok, preflight_verdict, preflight_override`
10. **`ConfigMapperDrawer.tsx`, `AllTopicsInspectorDrawer.tsx`, `ArmedDroneGuardModal.tsx`, `TransitionOverlay.tsx`:** 7-section `localStorage` Runtime Config & Topic Mapper; live ROS Topics JSON inspector (`Pause JSON`, search, Hz); Armed-Drone Safety Guard; and `4.2 s`-guarded `TransitionOverlay`.
11. **`OnboardingTour.tsx` & `tourConfig.ts` (13 Steps, `28` Unique `data-tour` Anchors / `29` JSX Sites):** Mock-only opt-in `? Tour` / `Stop Tour`; 3-cutout `clip-path: path(evenodd, ...)` frosted blur with `resolveNonOverlappingRects()` 2 px gap trimming; unblurred & unshielded `REMOTE E-STOP` + `Stop Tour`; `500 ms` `easeInOutCubic` click-scroll + background scroll hold (with internal scroll passthrough on validator/config/quick-jump menus & sticky-header return-to-top glide); Pattern 1 `bottom-bar` (Step 4) & Pattern 2 `left-dock` (Step 12); `ResizeObserver`; narrow-screen `< 1280px` skip of `fsm-stepper`; and all 13 `cockpit` steps (`source-mode`, `formation-mode`, `fsm-stepper`, `preflight-gate`, `mission-controls`, `fault-sim`, `viz-stage`, `camera-panel`, `health-events`, `fleet-section`, `graphs-csv`, `config-mapper`, `topics-estop`).

---

## 13. Verified Operational Runbook & Team Data / Figure Handoff

### 13.1 Verified Launch Commands (`feat/swarm-edge-case-hardening`)

```bash
# Mode A — Gazebo + Unified Swarm + Two-Lane GCS + Offline Web Portal
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim unified_swarm_live.launch.py \
  headless:=false task:=circular_wave wait_for_start_cmd:=true d_safe_xy:=0.40 floor_z_threshold:=0.12
# In Terminal 2:
cd src/ground_control/web_portal && npm run dev

# Mode B — Baseline Graded 4-Drone Run Protection (disable automatic eviction while preserving Start Gate, Speed, Safe Land, E-Stop)
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim unified_swarm_live.launch.py enable_self_healing:=false task:=line_wave

# Mode C — Standalone Offline Mock / Pre-Flight Scenarios (all_pass | imu_tilt | low_battery | too_close | algo_fov_breach | pipeline_broken | warmup)
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py mock_preflight:=true mock_scenario:=all_pass

# Mode D — Headless ROS 2 Multi-Node End-to-End Integration Suite (Scenarios 1-6)
PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_headless_ros2_e2e.py -v
```

### 13.2 Pending Physical Arena Data & Figure Handoff Index

- **`[TEAM DATA PENDING | ID: DP-01 | Owner: Vision]`:** Physical arena ceiling mount height (`m`), overhead USB camera calibration `.npz` (`camera_matrix`, `dist_coeffs`), and SVD floor-plane RMS fit error (`cm`) / camera tilt (`deg`) from `calibrate_camera.py` & `aruco_localization_node.py`.
- **`[TEAM DATA PENDING | ID: DP-02 | Owner: Hardware]`:** Physical Pluto 1.2 bench hover throttle PWM (`us`), steady current (`mA`), 1S LiPo voltage-sag discharge curve (`4.20 V -> 3.60 V`), and static STA IP + RSSI logs (`/d{id}_fc_status`).
- **`[TEAM DATA PENDING | ID: DP-03 | Owner: Controls]`:** Steady-state Gazebo Line & Circular 44-col CSV accuracy scorecard (`err_3d` mean/p95, Z-wave correlation $r$, `min_sep_m`, post-land disarm latency via `evaluate_rubric_metrics.py`).
- **`[TEAM DATA PENDING | ID: DP-04 | Owner: Controls]`:** Full Gazebo Vision (`localization:=vision`) self-healing transition timings (3s+3s Freeze, Drop-Odom, Branch B Tumble-Kill, `SINGLE_LAND_HOLD`).
- **`[TEAM DATA PENDING | ID: DP-05 | Owner: Hardware]`:** Physical 1–4 Pluto flight 44-col CSV exports proving localization uptime (`%`), ArUco reprojection (`px`), wave RMS drift (`cm`), hardware self-healing cutover, and touchdown smoothness.
- **`[FIGURE PENDING | ID: FIG-01..FIG-09]`:** Embedded Mermaid diagrams (`FIG-01..03`), auto-generated PNG plots (`FIG-04` `circular_wave_validation.png`, `FIG-05` `rubric_evaluation_plots.png`), Light Studio GCS Cockpit + Live Graphs screenshot (`FIG-06`), Pre-Flight Validator Tabs 1–3 (`FIG-07`), Gazebo + GCS `OBSTACLE_HOLD` / `SINGLE_LAND_HOLD` side-by-side (`FIG-08`), and physical arena test rig photo (`FIG-09`, free of identifiable signage or personal markers).

*See also [`docs/TECH_DOC_NOTES.md`](TECH_DOC_NOTES.md) for the standalone publication outline mapping every section above into the final 25-page Technical Documentation and 10-page Performance & Testing Report.*
