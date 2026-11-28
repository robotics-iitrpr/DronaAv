# `pluto_trajectory_controller`

Offboard cascaded position–velocity trajectory controller ROS 2 package for **Pluto 1.2** quadcopters running **MagisV2** firmware (`ANGLE` mode with `BARO_MODE` **OFF**).

This node takes external localization (`Odometry`), raw onboard IMU yaw (`SensorMsg`), and trajectory setpoints (`Odometry`), computes 3D thrust-vectoring attitude and thrust commands, converts them to `1000–2000 µs` RC PWM values using MagisV2's firmware scaling, and publishes `custom_msgs/msg/PlutoMsg` to the official Pluto ROS 2 interface (`plutodrone`).

---

## 1. Package Structure

```text
src/pluto_trajectory_controller/
├── launch/
│   ├── controller.launch.py              # Launches trajectory_controller for a given drone_id
│   └── circular_wave.launch.py           # Launches trajectory_controller + circular_wave_planner
├── pluto_trajectory_controller/
│   ├── __init__.py
│   ├── circular_wave_planner.py          # 3D circular sine-wave setpoint publisher
│   └── trajectory_controller_node.py     # Main 50 Hz offboard controller node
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
| `/dN_odom` | `nav_msgs/msg/Odometry` | Drone position `[x, y, z]` (`m`) and linear velocity `[vx, vy, vz]` (`m/s`) from external localization. Velocity is used directly from this topic. |
| `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Onboard telemetry from `PlutoServer`. Reads raw `yaw` (`0..359°`, relative to Magnetic North) and converts it to radians wrapped to $[-\pi, \pi]$. |
| `/dN_trajectory_setpoint` | `nav_msgs/msg/Odometry` | Desired trajectory setpoint: target position `pose.pose.position` (`m`), feedforward velocity `twist.twist.linear` (`m/s`), and target yaw from `pose.pose.orientation`. |
| `/dN_arm` | `std_msgs/msg/Bool` | Topic interface to arm (`true`) or disarm (`false`) the controller. |

### Published Topics
| Topic | Type | Description |
|---|---|---|
| `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | `50 Hz` RC PWM commands (`rc_roll`, `rc_pitch`, `rc_throttle`, `rc_yaw`, `rc_aux1..rc_aux4`, `pluto_index`) sent to `PlutoNode`. |

### Services
| Service | Type | Description |
|---|---|---|
| `/dN_arm` | `std_srvs/srv/SetBool` | Service interface to arm (`data: true`) or disarm (`data: false`) the controller. |

---

## 3. Parameters

| Parameter | Default | Units / Notes |
|---|---|---|
| `drone_id` | `1` | Integer ID (`1..4`) used to namespace all `/dN_*` topics and services. |
| `control_rate_hz` | `50.0` | Outer control loop frequency (`dt = 0.02 s`). |
| `mass_kg` | `0.058` | Pluto 1.2 + marker mass (`kg`). |
| `kp_pos` | `[2.0, 2.0, 3.2]` | Outer position P gains `[x, y, z]`. |
| `ki_pos` | `[0.08, 0.08, 0.15]` | Outer position I gains `[x, y, z]` (integrator clamped to `±0.6`). |
| `kp_vel` | `[3.2, 3.2, 4.5]` | Inner velocity P gains `[x, y, z]`. |
| `ki_vel` | `[0.30, 0.30, 0.60]` | Inner velocity I gains `[x, y, z]` (integrator clamped to `±1.2`). |
| `kd_vel` | `[0.02, 0.02, 0.04]` | Inner velocity D gains `[x, y, z]`. |
| `rc_per_deg` | `5.0` | MagisV2 `ANGLE` mode scaling (`desiredAngle = 2 * rcCommand` deci-deg $\Rightarrow$ `0.2°/µs` $\Rightarrow$ `5.0 µs/deg`). |
| `max_angle_deg` | `20.0` | Max tilt clamp matching MagisV2 `max_angle_inclination = 200` (`1400..1600 µs`). |
| `rc_hover` | `1500` | Baseline hover throttle PWM (`µs`) when `BARO_MODE` is OFF. |
| `k_thrust` | `550.0` | Thrust-to-PWM slope (`µs/N`) around hover `m * g`. |
| `kp_yaw` | `4.0` | Proportional yaw gain (`µs/deg`) on heading error. |
| `rc_aux1`, `rc_aux2`, `rc_aux3` | `1500` | Auxiliary channel values passed in `PlutoMsg`. |
| `rc_aux4_arm`, `rc_aux4_disarm` | `1500`, `1200` | `rc_aux4` values used for armed vs. disarmed states. |
| `odom_timeout_sec` | `0.30` | Max age of `/dN_odom` before sensor-loss failsafe triggers. |
| `imu_timeout_sec` | `0.50` | Max age of `/dN_sensor_data` before sensor-loss failsafe triggers. |
| `setpoint_timeout_sec` | `1.00` | Max age of `/dN_trajectory_setpoint` before zeroing `vel_d` to hold position. |

---

## 4. How the Control Logic Works

### A. State Machine (`_control_loop` at 50 Hz)
1. **Disarmed Idle (`is_armed == False`)**:
   * The node starts disarmed and publishes safe idle `PlutoMsg` commands every `20 ms`:
     `rc_roll = 1500`, `rc_pitch = 1500`, `rc_throttle = 1000`, `rc_yaw = 1500`, `rc_aux4 = 1200`.
2. **Arming (`/dN_arm` $\rightarrow$ `True`)**:
   * Resets all PID integrators (`int_pos`, `int_vel`, `prev_err_vel`).
   * If `/dN_odom` has already been received, captures the current position as the initial `pos_d` (with `vel_d = [0, 0, 0]`) so the drone holds position until setpoints arrive.
   * Sets `is_armed = True` (`rc_aux4 = 1500`).
3. **Sensor Loss Guard (while armed)**:
   * If `/dN_odom` (`> 0.30 s`) or `/dN_sensor_data` (`> 0.50 s`) is missing or stale:
     * Resets PID integrators to prevent windup.
     * Commands level hover (`1500, 1500, rc_hover, 1500`) for the first `0.5 s` of loss, then steps throttle down to `rc_hover - 60` for a gentle descent.
4. **Setpoint Timeout Guard (while armed)**:
   * If `/dN_trajectory_setpoint` is older than `1.00 s`, `vel_d` is zeroed while keeping the last `pos_d`.
5. **Clean Shutdown / Disarm**:
   * On disarm or `Ctrl+C` (while `rclpy.ok()`), publishes `rc_throttle = 1000, rc_aux4 = 1200` to disarm the drone.

### B. Cascaded Math & 3D Thrust-Vectoring Inversion (`_compute_attitude_thrust`)
1. **Outer Position PI + Feedforward Velocity (World Frame)**:
   $$\mathbf{e}_p = \mathbf{p}_d - \mathbf{p}_{\text{meas}}, \qquad \mathbf{I}_p = \mathrm{clip}(\mathbf{I}_p + \mathbf{e}_p \Delta t,\, -0.6,\, 0.6)$$
   $$\mathbf{v}_{\text{cmd}} = \mathbf{v}_d + \mathbf{K}_{p,\text{pos}} \odot \mathbf{e}_p + \mathbf{K}_{i,\text{pos}} \odot \mathbf{I}_p$$
2. **Inner Velocity PID $\rightarrow$ Global Acceleration**:
   $$\mathbf{e}_v = \mathbf{v}_{\text{cmd}} - \mathbf{v}_{\text{meas}}, \qquad \mathbf{I}_v = \mathrm{clip}(\mathbf{I}_v + \mathbf{e}_v \Delta t,\, -1.2,\, 1.2)$$
   $$\mathbf{a} = \mathbf{K}_{p,\text{vel}} \odot \mathbf{e}_v + \mathbf{K}_{i,\text{vel}} \odot \mathbf{I}_v + \mathbf{K}_{d,\text{vel}} \odot \frac{\mathbf{e}_v - \mathbf{e}_{v,\text{prev}}}{\Delta t}$$
3. **Yaw Rotation (World $\rightarrow$ Yaw-Aligned Frame)**:
   Using raw Magnetic-North yaw $\psi$ from `/dN_sensor_data` and singularity guard $a_{z,\text{eff}} = \max(a_z, -0.8g)$:
   $$a_{\text{fwd}} = a_x \cos\psi + a_y \sin\psi, \qquad a_{\text{left}} = -a_x \sin\psi + a_y \cos\psi$$
4. **Nonlinear 3D Thrust-Vectoring Inversion**:
   $$D = \sqrt{a_{\text{fwd}}^2 + a_{\text{left}}^2 + (a_{z,\text{eff}} + g)^2}$$
   $$\theta_d = \arcsin\!\left(\mathrm{clip}\!\left(\frac{a_{\text{fwd}}}{D}, -1, 1\right)\right), \qquad \phi_d = \arctan2(-a_{\text{left}},\, a_{z,\text{eff}} + g), \qquad T_d = m D$$

### C. MagisV2 RC PWM Conversion (`_to_magis_rc`)
* Clamps $\phi_d, \theta_d$ to `±max_angle_deg` (`±20.0°`) and converts to `1000–2000 µs`:
  * `rc_roll = 1500 - phi_deg * 5.0`
  * `rc_pitch = 1500 + theta_deg * 5.0`
  * `rc_throttle = rc_hover + k_thrust * (thrust_d - m * g)`
  * `rc_yaw = 1500 - kp_yaw * wrap_deg(yaw_d - yaw_meas)`

---

## 5. How to Build and Use

### 1. Build the Workspace
```bash
cd <path-to-DronaAv>
source /opt/ros/<ros_distro>/setup.bash
colcon build --packages-up-to plutodrone plutoserver pluto_trajectory_controller
source install/setup.bash
```

### 2. Start the Pluto Hardware Bridge & Telemetry Server
Make sure your drone is connected on Wi-Fi (with `BARO_MODE` OFF and `ANGLE` mode enabled in MagisV2), and do **not** run `keyHandling` at the same time (to avoid conflicting publishers on `/dN_drone_command`):
```bash
# Terminal 1: Drone bridge
cd <path-to-DronaAv> && source install/setup.bash
ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.1.143

# Terminal 2: Telemetry server (publishes /d1_sensor_data)
cd <path-to-DronaAv> && source install/setup.bash
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

### 3. Launch the Trajectory Controller
```bash
# Terminal 3: Trajectory controller for drone 1
cd <path-to-DronaAv> && source install/setup.bash
ros2 launch pluto_trajectory_controller controller.launch.py drone_id:=1
```
*(You can override parameters such as hover throttle at launch, e.g., `ros2 run pluto_trajectory_controller trajectory_controller --ros-args -p drone_id:=1 -p rc_hover:=1520`.)*

### 4. Circular Wave Trajectory Planner (`circular_wave_planner`)
`circular_wave_planner` publishes `nav_msgs/msg/Odometry` setpoints to `/dN_trajectory_setpoint` at `50 Hz`:
* **Stage 1 (`0..t_lift`)**: Smooth cosine vertical climb from spawn height to `z_center`.
* **Stage 2 (`t_lift..t_lift+t_transit`)**: Smooth cosine horizontal transit to orbit entry `(center_x + radius, center_y, z_center)`.
* **Stage 3 (`> t_lift+t_transit`)**: Cosine-ramped 3D circular sine-wave orbit (`radius`, `omega`, `wave_amp`, `waves_per_lap`). Set `wave_amp:=0.0` for a flat circle.
* By default (`wait_for_arm:=True`, `start_at_current_pos:=True`), it locks the drone's initial `/dN_odom` position and waits until `/dN_arm` (or `/dN_armed`) becomes `True` before starting `t = 0`.

Launch both controller + planner together:
```bash
ros2 launch pluto_trajectory_controller circular_wave.launch.py \
  drone_id:=1 radius:=0.45 z_center:=1.0 wave_amp:=0.15 omega:=0.65
```

---

## 7. Localization Node Setup Requirements (for `/dN_odom`)

For `pluto_trajectory_controller` and `circular_wave_planner` to track cleanly, configure your localization node (e.g., overhead ArUco tracker) as follows:

1. **Topic, ID Mapping & Rate**:
   * Publish `nav_msgs/msg/Odometry` on `/d{drone_id}_odom` (e.g. `/d1_odom`) at **`30–50 Hz`**.
   * Map your ArUco marker IDs (often `0..3`) explicitly to `drone_id` (`1..4`).
   * Populate `header.stamp = self.get_clock().now().to_msg()` and `header.frame_id = 'world'`.
2. **Fields & Velocity Low-Pass Filter (LPF)**:
   * `pose.pose.position.{x, y, z}` in **meters** (world ENU frame, `+Z` up, `z = 0` at floor).
   * `twist.twist.linear.{x, y, z}` in **m/s** in the **world frame**. Because `trajectory_controller` uses this velocity directly (no internal differentiation/filter), differentiate using actual frame `dt`, clip spikes (e.g. `±3.0 m/s`), and apply an exponential LPF (`alpha ≈ 0.15–0.25`):
     `vel_filt = alpha * vel_raw + (1.0 - alpha) * vel_filt`
     to prevent camera pixel jitter from shaking the motors via `kp_vel`/`kd_vel`.
3. **Coordinate Frame Alignment (Critical)**:
   * `trajectory_controller` rotates world acceleration `[ax, ay]` using raw Magnetic-North `yaw` from `/dN_sensor_data`.
   * Align your camera/world **`+X` axis with Magnetic North** (`+Y` pointing West, `+Z` up, right-handed ENU).
   * **Bench check**: Hold the drone facing Magnetic North (`SensorMsg.yaw ≈ 0°`) and move it forward (`+X`), left (`+Y`), and up (`+Z`); verify with `ros2 topic echo /d1_odom` that both `position` and `linear` velocity are positive in those directions.
4. **PnP Flip Rejection & Tag-Loss Failsafe**:
   * With `SOLVEPNP_IPPE_SQUARE`, use `cv2.solvePnPGeneric` and pick the upright solution (`R_cam[2, 2] < 0`, marker normal facing the overhead camera), rejecting wild single-frame jumps (`> 0.4 m`/frame).
   * If a marker is lost for `> 0.15–0.20 s`, **stop publishing `/dN_odom`** instead of republishing a frozen pose, so `trajectory_controller`'s `0.30 s` watchdog triggers safe hover/descent.
5. **Networking**:
   * Running localization and the controller on the **same laptop** is recommended (zero Wi-Fi DDS overhead). If run on separate laptops, keep both on the same LAN/Wi-Fi with the same `ROS_DOMAIN_ID`.

---

## 8. Fresh Device Setup & Testing from GitHub

If you are on a brand-new Ubuntu + ROS 2 machine with only GitHub access:

```bash
# 1. Clone repo and checkout controller_node
git clone https://github.com/robotics-iitrpr/DronaAv.git ~/DronaAv
cd ~/DronaAv
git checkout controller_node

# 2. Install Python dependencies (if not already present)
pip install numpy  # or sudo apt install python3-numpy

# 3. Build custom_msgs, plutodrone, plutoserver, and pluto_trajectory_controller
source /opt/ros/<ros_distro>/setup.bash
colcon build --packages-up-to plutodrone plutoserver pluto_trajectory_controller
source install/setup.bash
```

Then connect to the drone's Wi-Fi (`192.168.4.1` for AP mode, or its router IP) and run in 4 terminals (all sourced with `cd ~/DronaAv && source install/setup.bash`):
1. **Localization**: Start your localization node publishing `/d1_odom`.
2. **Pluto Server & Bridge**:
   ```bash
   ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
   # In another terminal:
   ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.4.1
   ```
3. **Controller + Circular Wave Planner**:
   ```bash
   ros2 launch pluto_trajectory_controller circular_wave.launch.py drone_id:=1
   ```
4. **Verify & Arm**:
   ```bash
   ros2 topic info /d1_drone_command -v   # Confirm 1 pub, 1 sub
   ros2 service call /d1_arm std_srvs/srv/SetBool "{data: true}"
   # Disarm / emergency stop:
   ros2 service call /d1_arm std_srvs/srv/SetBool "{data: false}"
   ```


---

## 6. Modularity & Full GCS Integration

### Modularity
* **Per-drone isolation (`drone_id`)**: Every instance is parameterized by `drone_id` (`1..4`), which namespaces all topics and services (`/dN_odom`, `/dN_sensor_data`, `/dN_trajectory_setpoint`, `/dN_arm`, `/dN_drone_command`). Scaling from 1 to $N$ drones requires launching $N$ instances with different `drone_id` values—no code changes are needed.
* **Swappable localization & planners**: The node only depends on `nav_msgs/msg/Odometry` for `/dN_odom` and `/dN_trajectory_setpoint`, so any localization source (ArUco, WhyCon, Vicon, Gazebo) or trajectory planner (single-drone or swarm) can be plugged in independently.
* **Hardware abstraction**: Outputs `custom_msgs/msg/PlutoMsg` to `/dN_drone_command`, leaving Wi-Fi/TCP/MSP transport to `PlutoNode`.

### Integrating into the Whole GCS
This package plugs directly into the existing `plutodrone`, `plutoserver`, and `ground_control` (`TopicWebSocketBridge`) stack:

```text
  [Overhead Camera / Localizer] ────────> /d{1..4}_odom
                                                │
  [Swarm Trajectory Planner] ───────────> /d{1..4}_trajectory_setpoint
                                                │
  [PlutoServer] ────────────────────────> /d{1..4}_sensor_data (yaw, battery, alt)
                                                │
                                                ▼
                                  [pluto_trajectory_controller] (x4)
                                                │
                                                ▼
                                         /d{1..4}_drone_command
                                                │
                                                ▼
                                           [PlutoNode] (x4) ──> Wi-Fi TCP:23 ──> Drones 1..4

  [Web / GUI GCS] <══ WebSocket (:8765) ══> [ground_control / TopicWebSocketBridge]
     (Monitors /dN_odom, /dN_sensor_data, /dN_drone_command; publishes /dN_arm)
```

1. **Multi-drone launch**: Launch one `trajectory_controller` per drone alongside `plutodrone.launch.py` (with each drone's IP) and `plutoserver.launch.py`.
2. **Web / UI GCS via `TopicWebSocketBridge`** (`src/ground_control/ground_control/websocket_server.py`):
   * `TopicWebSocketBridge` automatically discovers `/dN_odom`, `/dN_sensor_data`, `/dN_trajectory_setpoint`, and `/dN_drone_command` and streams them over WebSocket (`port:=8765`).
   * Because `/dN_arm` is exposed as a `std_msgs/msg/Bool` topic in addition to a service, pass `publish_allowlist:="/d1_arm,/d2_arm,/d3_arm,/d4_arm"` to `TopicWebSocketBridge` so the GCS UI can arm/disarm individual drones or trigger an emergency kill-all over WebSocket.
3. **Avoid publisher conflicts**: Do not run `keyHandling` concurrently with `pluto_trajectory_controller`, as both publish to `/dN_drone_command`.
4. **GCS health & safety supervision**: Monitor `battery` and `rssi` from `/dN_sensor_data` and positions from `/dN_odom` in the GCS to command landing setpoints or publish `False` to `/dN_arm` on low battery or safety violations.

