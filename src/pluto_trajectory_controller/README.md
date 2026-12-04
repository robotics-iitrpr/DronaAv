# `pluto_trajectory_controller`

> **Status:** active development. Treat this package as evolving; verify parameter defaults against `trajectory_controller_node.py` before flight.

Offboard cascaded position–velocity trajectory controller ROS 2 package for **Pluto 1.2** quadcopters running **MagisV2** firmware (`ANGLE` mode with `BARO_MODE` **OFF** and `HEADFREE_MODE` **OFF**).

This node takes external localization (`Odometry`), raw onboard IMU yaw (`SensorMsg`), and trajectory setpoints (`Odometry`), computes 3D thrust-vectoring attitude and thrust commands, compensates MagisV2's `lookupPitchRollRC` RC expo curve into `1000–2000 µs` PWM, and publishes `custom_msgs/msg/PlutoMsg` to `plutodrone`.

---

## 1. Package Structure

```text
src/pluto_trajectory_controller/
├── launch/
│   ├── controller.launch.py              # Launches trajectory_controller for a given drone_id
│   ├── hover.launch.py                   # Launches trajectory_controller + hover_planner
│   ├── move_x.launch.py                  # Launches trajectory_controller + move_x_planner
│   ├── circular_wave.launch.py           # Launches trajectory_controller + circular_wave_planner
│   ├── swarm_hover.launch.py             # Multi-drone hover / line-wave launch + test_logger + PID GUI
│   └── test_logger.launch.py             # CSV logger + PID tuner GUI (included by test launches)
├── pluto_trajectory_controller/
│   ├── __init__.py
│   ├── trajectory_controller_node.py     # Main 50 Hz offboard cascaded controller node
│   ├── hover_planner.py                  # Vertical climb & hover setpoint publisher
│   ├── move_x_planner.py                 # Climb, hold, step +delta_x, and hold planner
│   ├── circular_wave_planner.py          # 3D circular sine-wave setpoint publisher
│   ├── swarm_hover_planner.py            # Multi-drone hover / line-wave setpoint publisher
│   ├── unified_healing_swarm.py          # 50 Hz self-healing multi-drone Line & Circular Wave planner
│   ├── ring_geometry.py                  # Pure-Python line/circle slots, splines & FOV geometry
│   ├── fault_monitor.py                  # Pure-Python 50 Hz fault monitor & hysteresis guards
│   ├── pid_config.py                     # Persistent PID YAML helper (~/.ros/pluto_trajectory_controller/)
│   ├── test_logger.py                    # 50 Hz flight CSV logger
│   └── pid_tuner_gui.py                  # Live PID tuner window
├── resource/
│   └── pluto_trajectory_controller
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

---

## 2. ROS 2 Interfaces (`drone_id = N`, default `1`)

### Subscribed Topics
| Topic | Type | Description |
|---|---|---|
| `/dN_odom` | `nav_msgs/msg/Odometry` | Drone position `[x, y, z]` (`m`) and world linear velocity `[vx, vy, vz]` (`m/s`). Velocity is used directly from this topic. |
| `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Onboard telemetry from `PlutoServer`. Reads raw `yaw` (`0..359°`, clockwise from Magnetic North) and converts using `yaw_sign`. |
| `/dN_trajectory_setpoint` | `nav_msgs/msg/Odometry` | Desired setpoint: position `pose.pose.position` (`m`), feedforward velocity `twist.twist.linear` (`m/s`), optional yaw (when `hold_yaw_at_arm:=false`). |
| `/dN_arm` | `std_msgs/msg/Bool` | Topic interface to arm (`true`) or disarm (`false`) the controller. |

### Published Topics
| Topic | Type | Description |
|---|---|---|
| `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | `50 Hz` RC PWM (`rc_roll`, `rc_pitch`, `rc_throttle`, `rc_yaw`, `rc_aux1..rc_aux4`, `command_type`, `pluto_index`) sent to `PlutoNode`. |
| `/dN_armed` | `std_msgs/msg/Bool` | Current controller armed state (`True`/`False`). |
| `/dN_trajectory_path` | `nav_msgs/msg/Path` | Full planned trajectory preview published by planners for visualization. |

### Services
| Service | Type | Description |
|---|---|---|
| `/dN_arm` | `std_srvs/srv/SetBool` | Service interface to arm (`data: true`) or disarm (`data: false`) the controller (`response.success` reflects actual armed state). |

---

## 3. Parameters (`trajectory_controller`)

| Parameter | Default | Notes |
|---|---|---|
| `drone_id` | `1` | Integer ID (`1..4`) namespacing `/dN_*` topics and services. |
| `control_rate_hz` | `50.0` | Control loop frequency (`dt = 0.02 s`). |
| `mass_kg` | `0.058` | Pluto 1.2 + ArUco marker mass (`kg`). |
| `kp_pos` | `[1.4, 1.4, 2.2]` | Outer position P gains `[x, y, z]`. |
| `ki_pos` | `[0.06, 0.06, 0.12]` | Outer position I gains `[x, y, z]` (`int_pos` clamped to `±0.6`). |
| `kp_vel` | `[2.2, 2.2, 4.0]` | Inner velocity P gains `[x, y, z]`. |
| `ki_vel` | `[0.26, 0.26, 0.50]` | Inner velocity I gains `[x, y, z]` (`int_vel` clamped to `±1.2`). |
| `kd_vel` | `[0.0, 0.0, 0.0]` | Inner velocity D gains `[x, y, z]` (`0` avoids amplifying vision velocity noise). |
| `magis_rc_rate`, `magis_rc_expo` | `90`, `65` | MagisV2 `lookupPitchRollRC` parameters (`rc_curves.cpp`) inverted by `_angle_deg_to_rc_delta()`. Set `magis_rc_rate <= 0` to fall back to linear `rc_per_deg`. |
| `rc_per_deg` | `5.0` | Linear fallback scaling when `magis_rc_rate <= 0`. |
| `max_angle_deg` | `12.0` | Commanded roll/pitch tilt clamp (`deg`). |
| `roll_trim_deg`, `pitch_trim_deg` | `0.0`, `-0.50` | Static physical trim (`deg`) added before RC expo inversion. |
| `rc_hover` | `1696` | Baseline direct-thrust hover PWM (`µs`) at `v_bat_ref` (`4.00 V`). |
| `v_bat_ref`, `k_bat_hover` | `4.00`, `220.0` | Normal battery slope (`µs/V` above `v_bat_knee`): `rc_hover - k_bat_hover * (bat_filt - v_bat_ref)`. |
| `v_bat_knee`, `k_bat_low_hover` | `3.82`, `850.0` | Extra LiPo low-voltage sag boost (`µs/V`) below `3.82 V`. |
| `rc_hover_min`, `rc_hover_max`, `bat_lpf_alpha` | `1560`, `1850`, `0.05` | Safe clamp (`µs`) and LPF smoothing factor on `SensorMsg.battery`. |
| `k_thrust` | `800.0` | Thrust-to-PWM slope (`µs/N`) around `m * g`. |
| `max_throttle_delta` | `150` | Clamps `rc_throttle` to `rc_hover_eff ± 150 µs`. |
| `kp_yaw` | `4.0` | Yaw P gain (`µs/deg`). |
| `hold_yaw_at_arm` | `true` | Holds heading measured at arming (ignores setpoint orientation). |
| `yaw_deadband_deg`, `max_yaw_rc_delta` | `2.0`, `250` | Yaw deadband (`deg`) and RC clamp (`1500 ± 250 µs`). |
| `roll_sign`, `yaw_rc_sign`, `yaw_sign` | `1.0`, `1.0`, `-1.0` | Matches MagisV2 conventions (`SensorMsg.yaw` increases clockwise, standard RC roll right `> 1500`). |
| `max_vel_xy`, `max_vel_z` | `0.5`, `0.50` | Outer velocity setpoint limits (`m/s`). |
| `rc_aux1`, `rc_aux2`, `rc_aux3` | `2000`, `1500`, `1000` | `AUX1=2000` disables `HEADFREE` & `MAG` (body-frame RPY), `AUX2=1500` keeps `DevMode`, `AUX3=1000` disables `BARO_MODE` (direct thrust). |
| `rc_aux4_arm`, `rc_aux4_disarm` | `1500`, `1200` | Arm/disarm switch channel (`RxConfig.cpp`: `Mode_ARM = 1300..2100`, `Mode_ANGLE = 900..2100`). |
| `require_sensors_to_arm` | `true` | Refuses arming unless both `/dN_odom` and `/dN_sensor_data` are fresh. |
| `arm_warmup_sec` | `0.50` | Holds `rc_throttle = 1000` with `rc_aux4 = 1500` so MagisV2 satisfies `mincheck` and arms cleanly. |
| `odom_timeout_sec`, `imu_timeout_sec` | `0.30`, `0.50` | Sensor staleness thresholds while armed. |
| `setpoint_timeout_sec` | `1.00` | Zeroes `vel_d` while holding last `pos_d` if planner stops. |
| `lost_throttle_offset` | `-60` | Blind hold throttle `rc_hover_eff + lost_throttle_offset` on sensor loss (strictly below hover so it eases down gently). |
| `enable_failsafe` | `true` | When `true`, sensor loss longer than `failsafe_land_delay_sec` (`1.00 s`) triggers firmware `LAND` (`command_type=2`, `rc_aux3=1500`) and disarms after `failsafe_land_timeout_sec` (`6.0 s`). When `false`, holds level at `rc_hover_eff + lost_throttle_offset` and resumes automatically when data returns. |

---

## 4. Control Logic & Firmware Mapping

1. **Idle & Safe Arming (`_set_armed`, `_control_loop`):**
   - Starts disarmed (`1500, 1500, 1000, 1500, aux4=1200`).
   - Refuses to arm if `require_sensors_to_arm` is `true` and either `/dN_odom` or `/dN_sensor_data` is stale/missing.
   - On arming, captures current position as initial `pos_d` and current heading as `yaw_d` (if `hold_yaw_at_arm=True`), then outputs `rc_throttle = 1000` for `arm_warmup_sec` (`0.50 s`) so MagisV2 enters `ARMED`.
2. **Sensor-Loss Guard:**
   - Resets PID integrators immediately if odom (`> 0.30 s`) or IMU (`> 0.50 s`) drops out.
   - Holds level `R=1500, P=1500, Y=1500` at `rc_hover_eff + lost_throttle_offset` (`rc_hover_eff - 60 µs`), or engages MagisV2 firmware `LAND` (`command_type=2`, `rc_aux3=1500`) if `enable_failsafe=True`.
3. **Cascaded Control + Thrust-Vectoring (`_compute_attitude_thrust`):**
   - World Position PI (`kp_pos`, `ki_pos`, capped by `max_vel_xy`/`max_vel_z`) + feedforward `vel_d` $\rightarrow$ World Velocity PI (`kp_vel`, `ki_vel`) $\rightarrow$ rotated by `yaw_world = yaw_sign * yaw_meas` into body yaw frame `(a_fwd, a_left)` $\rightarrow$ desired tilt `(\phi_d, \theta_d)` and thrust `T_d`.
4. **MagisV2 RC Expo Inversion (`_angle_deg_to_rc_delta` & `_to_magis_rc`):**
   - Adds static trim (`roll_trim_deg`, `pitch_trim_deg`), clamps to `±max_angle_deg` (`±12°`), and piecewise-linearly inverts MagisV2's `lookupPitchRollRC` curve (`rcRate8=90`, `rcExpo8=65` by default) so commanded degrees match MagisV2's `desiredAngle = 2 * rcCommand`.

---

## 5. Planners & Launch Files

- **Hover test (`hover.launch.py`):** climbs smoothly to `z_hover` (default `0.80 m`) and holds current XY.
  ```bash
  ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
  ```
- **`+X` step test (`move_x.launch.py`):** climbs to `z_hover`, hovers, steps `delta_x` (`0.40 m` default) along `+X`, and holds.
  ```bash
  ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.40
  ```
- **3D Circular wave (`circular_wave.launch.py`):** climbs to `z_center`, transits to orbit radius, and flies a 3D circular sine wave (`wave_amp:=0.0` for flat circle).
  ```bash
  ros2 launch pluto_trajectory_controller circular_wave.launch.py \
    drone_id:=1 radius:=0.45 z_center:=0.80 wave_amp:=0.15 omega:=0.65
  ```
- **Controller only (`controller.launch.py`):** runs just `trajectory_controller` if using an external planner on `/dN_trajectory_setpoint`.

*(All planners lock the starting `/dN_odom` position and wait until `/dN_arm` / `/dN_armed` becomes `True`.)*

---

## 6. Full Procedure to Run Tests on Other PCs

### 1. First-time workspace setup on the new PC
```bash
git clone <your-repo-url> ~/DronaAv
cd ~/DronaAv
git checkout controller_node

# Python dependencies (OpenCV >= 4.7 with aruco is needed by pluto_localization)
pip install "opencv-contrib-python>=4.7" numpy pyyaml

# Build all required packages
source /opt/ros/<ros_distro>/setup.bash
colcon build --packages-up-to plutodrone plutoserver pluto_localization pluto_trajectory_controller
source install/setup.bash
```

*(If already cloned, pull updates and rebuild:)*
```bash
cd ~/DronaAv
git pull
colcon build --packages-up-to plutodrone plutoserver pluto_localization pluto_trajectory_controller
source install/setup.bash
```

### 2. Multi-PC networking & camera check
- **Recommended:** run all nodes on a **single PC** connected to the overhead camera and the drone's Wi-Fi (`192.168.4.1` in AP mode or its LAN IP).
- **If splitting localization and control across 2 PCs:**
  - Connect both PCs to the same network, export the exact same `ROS_DOMAIN_ID` (e.g. `export ROS_DOMAIN_ID=42`) in every terminal, and sync system clocks (`chrony`/NTP).
- Ensure [`config/camera_calibration.npz`](../../config/camera_calibration.npz) and [`config/camera_settings.yaml`](../../config/camera_settings.yaml) are calibrated for the attached camera (keep your local NPZ untouched by Git with `git update-index --skip-worktree config/camera_calibration.npz`).
- Do **not** run `keyHandling` concurrently with `pluto_trajectory_controller` (only one node may publish to `/dN_drone_command`).

### 3. Pre-flight check
1. Use a freshly charged 1S battery (`~4.15–4.20 V`; avoid flying below `3.75 V`, which causes Z sag).
2. Connect the laptop to Pluto Wi-Fi and verify ping to the drone IP.
3. Verify Magnetic North alignment (`north_angle_deg` in `aruco_localization.launch.py`) so world `+X` matches `SensorMsg.yaw = 0°`.

### 4. Launch sequence (4 terminals, each inside `cd ~/DronaAv && source install/setup.bash`)
1. **Terminal 1 — Bridge:**
   ```bash
   ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.4.1
   ```
2. **Terminal 2 — Telemetry:**
   ```bash
   ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
   ```
3. **Terminal 3 — Localization:**
   ```bash
   ros2 launch pluto_localization aruco_localization.launch.py \
     drone_id:=1 marker_id:=0 camera_index:=2 camera_device:=/dev/video2 north_angle_deg:=0.0
   ```
   - Place the drone flat at home `(0, 0, 0)`, press `P`, then move to 4–6 spots across the floor pressing `P` at each until `Floor OK` appears and `/d1_odom` publishes steadily (`~20–30 Hz`).
4. **Terminal 4 — Controller + Planner:**
   ```bash
   ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
   ```
   - This launch also starts `test_logger` and the PID tuner GUI.
   - Each run is saved automatically as `logger/test_logger_<N>.csv`, with `N` incrementing on every launch.

### 5. Arm, fly, disarm & analyze
- **Arm:** press `A` in the `ArUco localization` window (or run `ros2 service call /d1_arm std_srvs/srv/SetBool "{data: true}"`).
- **Disarm / Emergency Stop:** press `K` or `Space` in the camera window (or `ros2 service call /d1_arm std_srvs/srv/SetBool "{data: false}"`).
- **Stop logging:** press `Ctrl+C` in Terminal 4 after landing. The CSV is already written; no export step is needed.
- **Analyze:** open the newest `logger/test_logger_<N>.csv` in your preferred tool (pandas, Excel, etc.). The CSV has one row every 50 ms with setpoint, odometry, RC command, IMU and battery columns.

---

## 7. Modularity & Full GCS Integration

- **Per-drone isolation (`drone_id`):** Parameterizing `drone_id` (`1..4`) namespaces all topics and services cleanly for multi-drone swarms (`plutodrone.launch.py`, `plutoserver.launch.py`, plus one localizer/controller pair per drone).
- **Web / UI GCS via `TopicWebSocketBridge`:** Pass `publish_allowlist:="/d1_arm,/d2_arm,/d3_arm,/d4_arm"` so the GCS UI can monitor telemetry/odom and arm/disarm safely.

---

## 8. Unified Self-Healing Swarm Planner (`unified_healing_swarm`)

`unified_healing_swarm` (backed by pure-Python `ring_geometry.py` and `fault_monitor.py`) provides a 50 Hz multi-drone trajectory planner across **Hover**, **Move +X**, **Task 1 Line Wave**, and **Task 2 Circular Wave** with `3.0 s` fly-grace + `3.0 s` hover-wait fault isolation, non-crossing formation contraction (`4 -> 3 -> 2 -> 1`), monotonic zero-bounce safe landing (`/swarm/land`), and latched Remote E-Stop (`/swarm/emergency_stop`).

```bash
ros2 run pluto_trajectory_controller unified_healing_swarm --ros-args \
  -p task:=circular_wave \
  -p num_drones:=4 \
  -p drone_prefix:=d \
  -p localization_source:=pluto \
  -p require_arm_for_takeoff:=true \
  -p z_base:=0.80
```

- **Subscribed Topics:** `/d{k}_odom`, `/d{k}_armed`, `/swarm/command`, `/swarm/set_task`, `/swarm/set_center`, `/swarm/arm`, `/swarm/takeoff`, `/swarm/start_wave`, `/swarm/hover_freeze`, `/swarm/land`, `/swarm/reset`, `/swarm/emergency_stop`.
- **Published Topics:** `/d{k}_trajectory_setpoint` (`nav_msgs/msg/Odometry` @ `50 Hz`) and `/swarm/state` (`std_msgs/msg/String` JSON @ `10 Hz` + immediate transitions).
