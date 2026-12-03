# DronaAv — Physical Pluto 1..4 Drone Swarm & Web GCS

ROS 2 Jazzy hardware flight stack, overhead ArUco localization, self-healing multi-drone trajectory planner, and browser Ground Control Station (GCS) for **Drona Aviation Pluto** quadrotors running **MagisV2** firmware.

> **Physical Test-Rig Stack (No Gazebo):** Gazebo worlds, models, and bridges have been removed from this branch. Everything launches in **one command** via [`bringup/launch/swarm_hardware_gcs.launch.py`](src/bringup/launch/swarm_hardware_gcs.launch.py), with an optional pure-TypeScript browser **`MOCK`** mode for UI dry-runs.

---

## 1. System Architecture & Responsibilities

Flight computation is strictly decoupled from telemetry visualization:

```text
[MagisV2 Firmware (Onboard Pluto MCU)]
  - IMU sensor fusion, attitude/rate stabilization, motor mixing, firmware failsafe
         ^  TCP/MSP (External Wi-Fi Router, Port 23)  v
[ROS 2 Control Stack on Ground Laptop (50 Hz, runs with or without Browser/WS)]
  ├─ plutodrone / plutoserver          : /d{N}_sensor_data, /d{N}_fc_status, /d{N}_drone_command
  ├─ pluto_localization                : Overhead ArUco + KF -> /d{N}_odom, /aruco/diagnostics
  ├─ circular_wave_sim (planner only)  : unified_healing_swarm -> /d{N}_trajectory_setpoint
  └─ pluto_trajectory_controller       : 50 Hz Cascaded Position-PI + Velocity-PID + RC LUT
         ^  Localhost WebSocket (:8765) & MJPEG (:8080)  v
[ground_control + Web Portal (:5173)]
  - websocket_server / video_server / web_server : UI telemetry forwarding & command dispatch ONLY
```

* **What runs on each Pluto drone:** Inner attitude/rate loops, sensor fusion, motor mixing, and firmware arming/failsafes.
* **What runs on the ground laptop inside ROS 2:** Overhead ArUco localization (`aruco_localization`), swarm trajectory generation (`unified_healing_swarm`), and outer 50 Hz cascaded position/velocity control (`pluto_trajectory_controller`).
* **What the WebSocket (`websocket_server`) does:** Only forwards ROS 2 JSON telemetry to the browser and relays operator actions (Arm, Takeoff, Switch Task, Floor Calibration, Live PID `SetParameters`/`GetParameters`, Safe Land, Remote E-Stop) back into ROS 2. **Closing the browser or WebSocket does not interrupt autonomous flight or safety control loops.**

---

## 2. Repository Structure

| Package | Path | Purpose |
|---|---|---|
| `pluto_ros2_package` | `src/pluto_ros2_package/` | `custom_msgs` (`PlutoMsg`, `SensorMsg`), `plutodrone` (`plutonode`, `pluto_config_wifi`), `plutoserver` (`plutoserver`). |
| `pluto_localization` | `src/pluto_localization/` | Single-node multi-marker ArUco localization (`/d1..d4_odom`), headless/lazy `/overhead_camera/aruco_debug`, floor calibration over ROS (`/aruco/floor_cal_cmd`, `/aruco/diagnostics`). |
| `pluto_trajectory_controller` | `src/pluto_trajectory_controller/` | `controller_node` 50 Hz cascaded PID + MagisV2 RC LUT, `/dN_arm`, `/dN_land`, `/swarm/emergency_stop`, live `SetParameters`, persistent `~/.ros/pluto_trajectory_controller/pid_gains.yaml`, optional high-rate `test_logger.py`. |
| `circular_wave_sim` | `src/circular_wave_sim/` | Shared `1..4` drone trajectory planner (`unified_healing_swarm`), C1 splines & non-crossing slot math (`ring_geometry.py`), 3s+3s fault monitor (`fault_monitor.py`). |
| `ground_control` | `src/ground_control/` | `websocket_server` (`:8765`), `video_server` (`:8080`), `preflight_validator`, static `web_server` (`:5173`), and React/Three.js `web_portal/`. |
| `bringup` | `src/bringup/` | Single-command hardware + GCS launch [`swarm_hardware_gcs.launch.py`](src/bringup/launch/swarm_hardware_gcs.launch.py). |
| `camera_calibration` & `camera_bridge` | `src/camera_*` | Intrinsics calibration (`camera_calibration.npz`) and browser camera bridge (`:8082`). |

---

## 3. Prerequisites & Build

Targeting **Ubuntu 24.04 + ROS 2 Jazzy** (with Node.js >= 18 for building `web_portal`):

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash

# Build Web Portal production bundle (served automatically at http://127.0.0.1:5173/)
cd src/ground_control/web_portal
npm install
npm run build
cd ~/DronaAv

# Build all ROS 2 packages
colcon build --allow-overriding custom_msgs
source install/setup.bash
```

*(Note: If you use `use_camera_bridge:=true` / ROS `sensor_msgs/Image` in `aruco_localization`, run in a Python environment with `numpy<2` for `cv_bridge` compatibility.)*

---

## 4. Network Setup: Connecting Drone(s) & Laptop via External Wi-Fi Router

When flying on an external Wi-Fi router (instead of connecting directly to one drone's `192.168.4.1` hotspot), both your laptop and every Pluto drone join the same external Wi-Fi network:

1. **Provision each Pluto drone onto the external Wi-Fi router (one-time per drone):**
   * Temporarily connect your laptop to that Pluto's default AP (`192.168.4.1`).
   * Run the Wi-Fi setup utility and enter your external router's **SSID** and **password**:
     ```bash
     source /opt/ros/jazzy/setup.zsh
     source ~/DronaAv/install/setup.zsh
     ros2 run plutodrone pluto_config_wifi
     ```
   * Power-cycle / reboot the drone so it joins the external router.

2. **Connect your laptop & find assigned drone IP(s):**
   * Connect your laptop to the **same external Wi-Fi router** (2.4 GHz or same LAN subnet as the drones; ensure router AP/client isolation is disabled).
   * Check your router's DHCP client table (or assign static DHCP reservations per drone MAC address, e.g., `192.168.1.101` .. `192.168.1.104`).
   * Verify reachability from the laptop before launching:
     ```bash
     ping -c 3 <DRONE_IP>
     nc -zv <DRONE_IP> 23
     ```
   * You do **not** need to hardcode IPs in `Common.py`—pass them directly via `drone1_ip_address:=...` .. `drone4_ip_address:=...` at launch time.

---

## 5. Single-Command Testing Procedure (Single Real Drone)

Stop any existing processes on ports `8765`, `8080`, `5173`, then start everything with **one terminal**:

```bash
source /opt/ros/jazzy/setup.zsh
source ~/DronaAv/install/setup.zsh
ros2 launch bringup swarm_hardware_gcs.launch.py \
  num_drones:=1 \
  drone1_ip_address:=<YOUR_PLUTO_IP> \
  marker_ids:=0 \
  camera_index:=2 \
  task:=hover \
  z_base:=0.80
```
*Testing on a desk with your laptop webcam?* Add `camera_index:=0 restore_camera_settings:=false`.

Open **`http://127.0.0.1:5173/`** in your browser (mode **`LIVE WS`**, profile **`hardware_pluto`**):

1. **Floor Calibration (no OpenCV GUI needed):**
   * With `headless:=true` (default), view `/overhead_camera/aruco_debug` inside the **Overhead Camera** card.
   * Place the drone's `DICT_4X4_50` ArUco marker (ID `0`) at 6+ spread points on the floor, clicking **`+ Floor Pt`** at each (`Sampling X/30` -> `Floor OK · N pts · RMS X cm` persisted to `floor_calibration.json`).
   * Use **`Cancel Sample`**, **`Undo`**, **`Clear`**, or **`Reset Tracks`** anytime from the camera bar.

2. **Live PID Tuner (`PID` button in top bar):**
   * Click **`PID`** -> verify `Online ROS Controllers: d1` (`/pluto_trajectory_controller_d1`).
   * Edit `kp_pos`, `ki_pos`, `kp_vel`, `ki_vel`, `kd_vel` `[X, Y, Z]`.
   * Click **`Apply Live Only`** to test gains in RAM immediately (reopening **`PID`** queries `GetParameters` and retains your live edits).
   * Click **`Apply & Save YAML`** to write `~/.ros/pluto_trajectory_controller/pid_gains.yaml` so future launches boot with those gains.

3. **Bench Arming vs. Live Flight Arming:**
   * Keep **props off** for initial bench tests. Click **`Cal ACC`** while level if needed.
   * **No-cam bench arm test:** Toggle **`Bypass Localization`** ON to bypass missing `/d1_odom` and test **`ARM SWARM`** / per-drone **`Arm`** + **`REMOTE E-STOP`**.
   * **With camera localization active (`/d1_odom` streaming):** Click **`ARM SWARM`** (2-step confirm syncs `/swarm/set_task` and calls `/d1_arm` `SetBool` + `/swarm/arm`), which immediately launches `WAITING_ODOM -> TAKEOFF` (`z_base=0.80 m`) into the active task. The tuned C270 exposure/gain/brightness settings in [`config/camera_settings.yaml`](config/camera_settings.yaml) are applied automatically on `/dev/video<camera_index>`.

4. **Zero-Terminal Trajectory Switcher (`Hover` <-> `Move +X` <-> `Line Wave` <-> `Circular Wave`):**
   * Use the top-bar mode tabs (**`Hover`**, **`Move +X`**, **`Line Wave`**, **`Circular Wave`**) and the **Live Trajectory Config** bar (`z_base`, `ΔX`, `ΔY`, `Radius`, `Spacing`, `Amp` + **`Apply / Sync Task Live`**) to switch trajectories cleanly mid-flight via JSON `/swarm/set_task` without E-Stopping or opening extra terminals.

5. **Safe Land & Remote E-Stop:**
   * Click **`Land`** for controlled monotonic descent (`<= 0.32 m/s`).
   * Click **`REMOTE E-STOP`** (or press `Alt+Shift+X`) to immediately cut RC throttle/disarm (`rc_aux4=1200`) on `pluto_trajectory_controller` and latch `GLOBAL_FAILSAFE`. Click **`Restart Sim / Reset Session`** before re-arming.

6. **Flight Data CSV:**
   * Click **`CSV`** in the top bar (10 Hz browser recording of all 45 columns including `rc_roll`, `rc_pitch`, `rc_throttle`, `rc_yaw`, `rc_aux4`, `vx/y/z`, `roll/pitch/yaw_deg`, `err_3d`, `battery_v`, `loc_hz`, `odom_age_ms`).
   * For single-drone **20+ Hz** raw magnetometer/latency logs (`odom_age`, `cmd_age`, `imu_age`, `mag_x/y/z`), optionally run `ros2 run pluto_trajectory_controller test_logger --ros-args -p drone_id:=1`.

---

## 6. Running `N` Drones (`1..4` Drones) & Testing Formations

`swarm_hardware_gcs.launch.py` scales from `num_drones:=1` up to `num_drones:=4`. All drones and the ground laptop must be connected to the **same external 2.4 GHz Wi-Fi router/hotspot** (see Section 4).

### A. One-Time Network Provisioning for `N` Drones

1. Connect your laptop one by one to each Pluto drone's `192.168.4.1` AP and run `ros2 run plutodrone pluto_config_wifi` with the **same** router/hotspot SSID (no spaces) and password, then power-cycle each drone.
2. Connect your laptop back to that shared router/hotspot and note each drone's DHCP IP (`<IP_1>`, `<IP_2>`, ..., `<IP_N>`). Verify reachability for every drone before launching:
   ```bash
   for ip in <IP_1> <IP_2>; do ping -c 2 "$ip" && nc -zv "$ip" 23; done
   ```

### B. Drone ID <-> ArUco Marker Mapping (`N` Drones)

Pass matching counts in `num_drones:=N` and comma-separated `marker_ids`:
* `num_drones:=2` with `marker_ids:=0,1` maps **Marker `0` -> `d1` (`drone1_ip_address`, `/d1_odom`)** and **Marker `1` -> `d2` (`drone2_ip_address`, `/d2_odom`)**.
* `num_drones:=3` with `marker_ids:=0,1,2` adds **Marker `2` -> `d3`**, and `num_drones:=4` with `marker_ids:=0,1,2,3` adds **Marker `3` -> `d4`**.
* Place drones on the floor inside the calibrated area separated by at least **0.5 m**. Minimum collision-safe formation geometry enforced by `ring_geometry.py` (`d_safe = 0.40 m`):
  * **`circular_wave`** (requires `N >= 2`; `N = 1` falls back to centroid hover): `R = 0.50 m` (`N=2`), `R = 0.65 m` (`N=3`), `R = 0.80 m` (`N=4`).
  * **`line_wave`** (requires `N >= 2`): equidistant slots spaced by `line_spacing >= 0.70 m`.

### C. Launch Commands for `N` Drones (Example: `N=2` and `N=4`)

First source ROS 2 and the workspace:
```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.zsh   # or setup.bash
source install/setup.zsh
```

* **2 Drones (`N=2`, set `task:=hover | move_x | line_wave | circular_wave`):**
  ```bash
  ros2 launch bringup swarm_hardware_gcs.launch.py \
    num_drones:=2 \
    drone1_ip_address:=<IP_1> \
    drone2_ip_address:=<IP_2> \
    marker_ids:=0,1 \
    camera_index:=2 \
    calibration_file:=/home/yash/DronaAv/config/camera_calibration.npz \
    north_angle_deg:=171.0 \
    z_base:=0.80 \
    task:=hover
  ```

* **4 Drones (`N=4`):**
  ```bash
  ros2 launch bringup swarm_hardware_gcs.launch.py \
    num_drones:=4 \
    drone1_ip_address:=192.168.1.101 \
    drone2_ip_address:=192.168.1.102 \
    drone3_ip_address:=192.168.1.103 \
    drone4_ip_address:=192.168.1.104 \
    marker_ids:=0,1,2,3 \
    camera_index:=2 \
    calibration_file:=/home/yash/DronaAv/config/camera_calibration.npz \
    north_angle_deg:=171.0 \
    z_base:=0.80 \
    task:=circular_wave
  ```

### D. Pre-Flight Check, Arming & Formation Switching

1. Open **`http://127.0.0.1:5173/`** (`LIVE WS` -> `hardware_pluto`) and verify all `N` drones show live `/d1_odom .. /dN_odom` updates and `CONNECTED`.
2. Click **`ARM SWARM`** — all `N` drones arm together and immediately climb (`TAKEOFF`) into the selected formation (`Hover`, `Move +X`, `Line Wave`, or `Circular Wave`).
3. Switch formations live in the top bar without relaunching, or from a second terminal:
   ```bash
   ros2 topic echo /swarm/state --once
   ros2 topic pub --once /swarm/set_task std_msgs/msg/String '{data: "{\"task\": \"line_wave\", \"z_base\": 0.80, \"line_spacing\": 0.70, \"amplitude\": 0.20, \"t_wave\": 6.0}"}'
   ros2 topic pub --once /swarm/set_task std_msgs/msg/String '{data: "{\"task\": \"circular_wave\", \"z_base\": 0.80, \"radius\": 0.50, \"amplitude\": 0.20, \"t_rot\": 12.0, \"t_wave\": 6.0}"}'
   ```

* Per-drone comms (`plutonode`, `plutoserver`) and controllers (`pluto_trajectory_controller_d1..dN`) run independently per `drone_id`.
* Single overhead `aruco_localization` tracks `marker_ids` into `/d1_odom .. /dN_odom`.
* `unified_healing_swarm` locks formation centroid `(center_x, center_y)`, enforces `d_safe >= 0.40 m` (`compute_target_radius` / `compute_line_spacing` + Hungarian non-crossing slot assignment in `ring_geometry.py`), runs phase-shifted wave coordination, and performs `3.0s FAULT_FLY_GRACE -> 3.0s FAULT_HOVER_WAIT -> KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY` self-healing if any single drone drops out.

For offline UI/trajectory dry-runs without hardware, open `http://127.0.0.1:5173/` (or run `npm run dev` in `src/ground_control/web_portal`) and select **`MOCK`**.

---

## 7. How to Add a New Trajectory Mode

1. **Math (`src/circular_wave_sim/circular_motion/ring_geometry.py`):** Implement deterministic per-drone `(pos, vel)` generation using `quintic_profile` / `hermite_eval` while honoring `d_safe` and FOV bounds.
2. **ROS Planner (`src/circular_wave_sim/circular_motion/unified_healing_swarm.py`):**
   * Add a `SwarmState` enum value, map aliases in `normalize_task_name` & `_set_task_callback`, parse parameters in `_apply_task_param_overrides`, seed entry splines in `_dispatch_active_task_transition`, step it in `_control_loop`, and include it in `formation_type`, `_is_formation_airborne`, and `build_swarm_state_dict`.
3. **Web Portal (`src/ground_control/web_portal/src/`):**
   * Add the mode & parameters to `types/swarm.ts`, `config/constants.ts`, `store/analytics.ts`, `store/validatorEngine.ts`, and `services/mockSimulator.ts`.
   * Expose the tab/inputs in `TopCommandBar.tsx`, `MissionControlStrip.tsx`, `PreFlightValidatorModal.tsx`, `VizStage.tsx`, and `PostFlightSummaryModal.tsx`.
4. **Rebuild:** Run `npm run build` in `src/ground_control/web_portal` and `colcon build --packages-select circular_wave_sim ground_control bringup --allow-overriding custom_msgs`.

---

## 8. Safety

* Remove propellers during initial router Wi-Fi tests, bench arming, `Cal ACC`, and motor-direction checks.
* Verify `ping` and router DHCP IPs before launch; keep `REMOTE E-STOP` (`Alt+Shift+X`) within immediate reach during flight tests.
* MagisV2 applies onboard protections (tilt limits, failsafes); ROS 2 commands do not bypass firmware safety locks.
