# Hardware Swarm Control, MSP Telemetry & GCS Reference

> **Runtime Compatibility:** ROS 2 Jazzy (Ubuntu 24.04, Python 3.12) & ROS 2 Humble (Ubuntu 22.04, Python 3.10)  
> **Hardware Target:** Pluto 1.2 Nano-Quadrotor (`Primus V5` Flight Controller running `MagisV2`) + Overhead USB V4L2/MJPG ArUco Camera  
> **UI Target:** 100% Offline Vite + React 18 + TypeScript + Three.js + Zustand Web Portal (zero external CDN requests)

---

## 1. Hardware Pipeline Topology (50 Hz Control + Two-Lane Monitoring)

```text
[Overhead USB Camera (/dev/videoN)]
        |
        v
[pluto_localization: aruco_localization]
  - Parallel 220px AprilTag ROI + IPPE_SQUARE -> /dN_odom
  - Floor tilt/RMS calibration guard + /overhead_camera/aruco_debug
        |
        +----------------------------------------------+
        |                                              |
        v                                              v
[pluto_trajectory_controller]                  [ground_control]
  - unified_healing_swarm (50 Hz FSM)            - video_server (:8080 MJPEG)
    -> /dN_trajectory_setpoint                   - websocket_server (:8765 JSON)
  - trajectory_controller (50 Hz Cascaded PID)   - web_server (:5173 Static UI)
    -> /dN_drone_command (PlutoMsg)              - preflight_validator (/swarm/preflight_status)
        |
        v
[pluto_ros2_package: plutodrone / plutoserver]
  - TCP :23 MSP v1 -> MagisV2 Flight Controller
  - /dN_fc_status (15 Hz JSON), /dN_sensor_data, /dN_motor_test, /dN_calibrate_acc
```

---

## 2. Primus V5 MSP Telemetry, `/d{id}_fc_status` & `M5–M8` Motor Test Interlocks

### 2.1 MultiWii Serial Protocol (MSP v1) Framing & Telemetry
All commands and telemetry traverse TCP port `23` (`TCP_NODELAY = 1`, per-instance `socket.socket` in `Common.py`):

- **`MSP_RAW_IMU` (`102`):** `9 × int16` (`acc_x..z` at `512 LSB = 1g = 9.80665 m/s²`, `gyro_x..z` at `16.4 LSB/(°/s)`, `mag_x..z`).
- **`MSP_ATTITUDE` (`108`):** `int16 roll / 10.0` (`0.1°`), `int16 pitch / 10.0` (`0.1°`), `int16 yaw` (`1.0°`).
- **`MSP_ALTITUDE` (`109`):** `int32 est_alt_cm / 100.0` (`m`), `int16 vario_cms` (`cm/s`).
- **`MSP_ANALOG` (`110`):** Extended MagisV2 frame (`vbat_mv / 1000.0`, `current_ma`, `mah_drawn`, `mah_rem`, `soc_pct`, `warn`).
- **`MSP_SET_RAW_RC` (`200`):** `8 × uint16` LE `[Roll, Pitch, Throttle, Yaw, AUX1, AUX2, AUX3, AUX4]`.
- **`MSP_SET_MOTOR` (`214`):** `8 × uint16` LE direct disarmed bench motor PWM overrides (`1000..1300 µs`).

Because `custom_msgs/srv/PlutoPilot.srv` and `SensorMsg.msg` store `int32 roll, pitch, yaw`, `PlutoNode.py` preserves `PlutoPilot.srv` untouched while publishing **`/d{id}_fc_status`** (`std_msgs/msg/String` JSON at `15 Hz` via `telemetry_poll_divider`) containing full floating-point attitude, raw `acc/gyro/mag`, `battery_v`, `msp_motor`, `tcp_connected`, `last_rx_age_ms`, `armed`, and `rc_channels`.

### 2.2 Primus V5 `M5–M8` Motor Mapping & Interlocks
| Motor Label | Quadrant | Spin Direction | Propeller Type | Default `MSP_SET_MOTOR` Slot |
|---|---|---|---|---|
| **`M5`** | Front-Left (`FL`) | Clockwise (`CW`) | `Prop A` | Slot `4` (`motor_msp_slots`) |
| **`M6`** | Rear-Left (`RL`) | Counter-Clockwise (`CCW`) | `Prop B` | Slot `5` |
| **`M7`** | Rear-Right (`RR`) | Clockwise (`CW`) | `Prop A` | Slot `6` |
| **`M8`** | Front-Right (`FR`) | Counter-Clockwise (`CCW`) | `Prop B` | Slot `7` |

- **Single-Writer TCP Serialization:** `/d{id}_motor_test` callbacks stage `_motor_pulse_pwms_8` under `self._motor_test_lock`, drained exclusively inside `write_function()`.
- **Disarmed-Only Interlock:** Rejected if `rc_aux4 >= 1400` or `alt_m > 0.25 m`; forces `rc_throttle = 1000` and `rc_aux4 = 1200` while pulsing, and aborts immediately on `ARM` or `/swarm/emergency_stop`.
- **Hard Ceilings:** Clamps `pwm <= 1300 µs` and `duration_ms <= 2000 ms`, flushing `[1000]*8` across multiple ticks on completion or stop.

---

## 3. Overhead Vision & 2D Rectangular Frustum Geometry

- **Why IMU Governs Levelness:** At `~3 m` camera distance, sub-pixel corner noise on small ArUco markers induces `~3°–5°` apparent PnP tilt jitter, whereas onboard accelerometers (`512 LSB = 1g`) resolve static gravity tilt to `< 0.2°`.
- **2D Rectangular Overhead Frustum (`16:9` USB Camera):** For camera height $Z_{\text{cam}}$, horizontal field of view $\text{HFOV}$, and aspect ratio $\alpha = W / H$ (`16/9 = 1.7778` at `1280×720`), $\tan(\text{VFOV}/2) = \tan(\text{HFOV}/2)/\alpha$. At peak wave crest $z_{\text{peak}} = z_{\text{base}} + |A|$ with clearance $h_{\text{clear}} = Z_{\text{cam}} - z_{\text{peak}}$ and border margin $m_{\text{fov}}$:
  $$X_{\text{fov}}(z_{\text{peak}}) = h_{\text{clear}}\tan\!\left(\frac{\text{HFOV}}{2}\right) - m_{\text{fov}}, \qquad Y_{\text{fov}}(z_{\text{peak}}) = h_{\text{clear}}\frac{\tan(\text{HFOV}/2)}{\alpha} - m_{\text{fov}}$$

---

## 4. Self-Healing Swarm Planner (`unified_healing_swarm`)

Located in `src/pluto_trajectory_controller/pluto_trajectory_controller/`:
- **`ring_geometry.py`:** Collision-safe radius scaling (`N=4 -> 0.80 m`, `N=3 -> 0.65 m`, `N=2 -> 0.50 m`, `N=1 -> 0.00 m`), branch-cut safe `wrap_angle_pi`, circular-mean minimum-displacement CCW slot assignment, collinear line spacing & contraction (`L(N) = (N - 1)d`), quintic / $C^1$ Hermite splines, and monotonic zero-bounce safe landing (`<= 0.32 m/s`).
- **`fault_monitor.py`:** Deterministic `50 Hz` monitor with `0.25 s` odom watchdog, `0.40 m` tracking trigger, `0.30 s` floor-drop persistence filter, `0.50 s` recovery hysteresis (`< 0.25 m`), `< 0.45 m` rear-end proximity guard, and `1.50 s` correlated multi-drone drop `GLOBAL_FAILSAFE`.
- **`unified_healing_swarm.py`:** Executes `WAITING_ODOM -> TAKEOFF -> ALIGN_{CIRCLE,LINE} -> {CIRCULAR_WAVE,LINE_WAVE}` plus `FAULT_FLY_GRACE (3.0 s) -> FAULT_HOVER_WAIT (3.0 s) -> KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY` self-healing transitions and outputs `/d{k}_trajectory_setpoint` (`nav_msgs/msg/Odometry` @ `50 Hz`) plus `/swarm/state` (`std_msgs/msg/String` JSON).

---

## 5. Hardware ROS 2 Interface Summary

| Topic / Service | Type | Rate | Producer | Consumer |
|---|---|---|---|---|
| `/d{k}_odom` | `nav_msgs/msg/Odometry` | 30–50 Hz | `aruco_localization` | `pluto_trajectory_controller`, `unified_healing_swarm`, `preflight_validator` |
| `/d{k}_trajectory_setpoint` | `nav_msgs/msg/Odometry` | 50 Hz | `unified_healing_swarm` / planners | `trajectory_controller` |
| `/d{k}_drone_command` | `custom_msgs/msg/PlutoMsg` | 50 Hz | `trajectory_controller` / `keyHandling` | `plutonode` |
| `/d{k}_pluto_service` | `custom_msgs/srv/PlutoPilot` | ~50 Hz | `plutonode` | `plutoserver` $\to$ `/d{k}_sensor_data` |
| `/d{k}_fc_status` | `std_msgs/msg/String` (JSON) | 15 Hz | `plutonode` | `preflight_validator`, `websocket_server` |
| `/d{k}_arm` | `std_srvs/srv/SetBool` / `Bool` | Event | `websocket_server` / `aruco_localization` | `trajectory_controller` |
| `/d{k}_calibrate_acc` | `std_srvs/srv/Trigger` | Event | `websocket_server` | `plutonode` |
| `/d{k}_motor_test` | `std_msgs/msg/String` (JSON) | Event | `preflight_validator` | `plutonode` |
| `/overhead_camera/aruco_debug` | `sensor_msgs/msg/CompressedImage` | 15–30 Hz | `aruco_localization` | `video_server` |
| `/aruco/diagnostics`, `/aruco/origin_locked` | `String` / `Bool` | 5 Hz | `aruco_localization` | `preflight_validator`, `websocket_server` |
| `/swarm/state`, `/swarm/preflight_status` | `std_msgs/msg/String` (JSON) | 10 Hz / 4 Hz | `unified_healing_swarm`, `preflight_validator` | `websocket_server` $\to$ Web Portal |
| `/swarm/command`, `/swarm/set_task`, `/swarm/set_center`, `/swarm/land`, `/swarm/emergency_stop` | `String` / `Point` / `Empty` | Event | `websocket_server` / `aruco_localization` | `unified_healing_swarm`, `trajectory_controller`, `plutonode` |
