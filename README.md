# DronaAv — Physical Pluto 1..4 Drone Swarm & Web GCS (`feat/swarm-gcs`)

ROS 2 Jazzy hardware flight stack, overhead ArUco localization, self-healing multi-drone trajectory planner, and browser Ground Control Station (GCS) for **Drona Aviation Pluto** quadrotors running **MagisV2** firmware.

> **Physical Test-Rig Stack (No Gazebo):** Everything runs either in **one command** via [`bringup/launch/swarm_hardware_gcs.launch.py`](src/bringup/launch/swarm_hardware_gcs.launch.py) or split across **individual debugging terminals** (`plutonode`, `plutoserver`, OpenCV `aruco_localization`, `trajectory_controller`, planners, and optional Web GCS). A pure-TypeScript browser **`MOCK`** mode is also built into the Web Portal for UI dry-runs without hardware.

---

## 1. System Architecture & Responsibilities

Flight computation is strictly decoupled from telemetry visualization:

```text
[MagisV2 Firmware (Onboard Pluto MCU)]
  - IMU sensor fusion, attitude/rate stabilization, motor mixing, firmware failsafe
         ^  TCP/MSP (External 2.4 GHz Wi-Fi Router, Port 23)  v
[ROS 2 Control Stack on Ground Laptop (50 Hz, runs with or without Browser/WS)]
  ├─ plutodrone / plutoserver          : ~45.5 Hz RC commands, decimated MSP polling -> /d{N}_sensor_data, /d{N}_fc_status
  ├─ pluto_localization                : Parallel 220px AprilTag ROI + IPPE_SQUARE -> /d{N}_odom, /aruco/diagnostics
  ├─ circular_wave_sim / planners      : unified_healing_swarm or test planners -> /d{N}_trajectory_setpoint
  └─ pluto_trajectory_controller       : 50 Hz Cascaded Position-PI + Velocity-PID + optical ArUco yaw (use_odom_yaw)
         ^  Localhost WebSocket (:8765) & MJPEG (:8080)  v
[ground_control + Web Portal (:5173)]
  - websocket_server / video_server / web_server : UI telemetry forwarding & command dispatch ONLY
```

* **Onboard each Pluto drone:** Inner attitude/rate loops, sensor fusion, motor mixing, and firmware arming/failsafes.
* **Ground laptop (ROS 2):** Overhead ArUco localization (`aruco_localization`), trajectory generation (`unified_healing_swarm` or standalone planners), and 50 Hz cascaded position/velocity control (`pluto_trajectory_controller`).
* **WebSocket / Browser (`ground_control`):** UI telemetry and command forwarding only—closing the browser never interrupts autonomous flight or safety loops.

---

## 2. Repository Structure

| Package | Path | Purpose |
|---|---|---|
| `pluto_ros2_package` | [`src/pluto_ros2_package/`](src/pluto_ros2_package/) | `custom_msgs` (`PlutoMsg`, `SensorMsg`), `plutodrone` (`plutonode`, `pluto_config_wifi`, `telemetry_poll_divider`), `plutoserver` (`plutoserver`, keyboard nodes). |
| `pluto_localization` | [`src/pluto_localization/`](src/pluto_localization/) | Multi-marker ArUco localization (`/d1..d4_odom`), parallel AprilTag ROI tracking (`roi_size_px=220`), `IPPE_SQUARE` pose, floor tilt (`<= 25°`) & RMS (`<= 2.0 cm`) sanity guards, local OpenCV GUI + headless `/overhead_camera/aruco_debug`. |
| `pluto_trajectory_controller` | [`src/pluto_trajectory_controller/`](src/pluto_trajectory_controller/) | 50 Hz cascaded PID + MagisV2 RC LUT, optical ArUco yaw (`use_odom_yaw:=true`), live `SetParameters`, `~/.ros/pluto_trajectory_controller/pid_gains.yaml`, `pid_tuner_gui`, `test_logger.py`, standalone planners. |
| `circular_wave_sim` | [`src/circular_wave_sim/`](src/circular_wave_sim/) | Shared `1..4` drone self-healing planner (`unified_healing_swarm`), non-crossing slot geometry (`ring_geometry.py`), `3s+3s` fault monitor (`fault_monitor.py`). |
| `ground_control` | [`src/ground_control/`](src/ground_control/) | `websocket_server` (`:8765`), `video_server` (`:8080`), `preflight_validator`, static `web_server` (`:5173`), live `PROC FPS` badge, and React/Three.js `web_portal/`. |
| `bringup` | [`src/bringup/`](src/bringup/) | Single-command full stack [`swarm_hardware_gcs.launch.py`](src/bringup/launch/swarm_hardware_gcs.launch.py). |
| `camera_calibration` & `camera_bridge` | `src/camera_*` | Intrinsics calibration (`config/camera_calibration.npz`) and optional browser camera bridge (`:8082`). |

---

## 3. Prerequisites, Clone & Build

Targeting **Ubuntu 24.04 + ROS 2 Jazzy** with **Node.js >= 18** and **Python OpenCV (`opencv-contrib-python >= 4.7`)**:

```bash
# 1. Clone this branch
git clone -b feat/swarm-gcs https://github.com/robotics-iitrpr/DronaAv.git ~/DronaAv
cd ~/DronaAv

# 2. Source ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash   # or setup.zsh if using zsh

# 3. Build Web Portal production bundle (served at http://127.0.0.1:5173/)
cd src/ground_control/web_portal
npm install
npm run build
cd ~/DronaAv

# 4. Build all ROS 2 packages
colcon build --allow-overriding custom_msgs
source install/setup.bash          # or install/setup.zsh
```

*Notes:*
* Camera intrinsics live at [`config/camera_calibration.npz`](config/camera_calibration.npz) and V4L2 camera controls (for Logitech C270) at [`config/camera_settings.yaml`](config/camera_settings.yaml). If using a new camera/lens, recalibrate via `src/camera_calibration` first.
* If `use_camera_bridge:=true` (`sensor_msgs/Image` over ROS), ensure `numpy<2` for ROS `cv_bridge` compatibility.

---

## 4. Hardware Setup: Connecting Drones & Pre-Flight Prep

### A. Connect Pluto Drones to Your External 2.4 GHz Wi-Fi Router (One-Time Per Drone)

Both the ground laptop and every Pluto drone must be on the **same 2.4 GHz Wi-Fi network** (router AP/client isolation disabled; place router close to the flight arena on an uncongested channel):

1. Power on **one** Pluto drone and connect your laptop to that Pluto's default hotspot (`192.168.4.1`).
2. Run the Wi-Fi provisioning tool and enter your external router's **SSID (no spaces)** and **password**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/DronaAv/install/setup.bash
   ros2 run plutodrone pluto_config_wifi
   ```
3. Power-cycle the drone so it joins your external router. Repeat steps 1–3 for each additional drone.
4. Reconnect your laptop to the external router and check your router's DHCP lease table (or configure static DHCP reservations such as `192.168.1.101` .. `192.168.1.104`).
5. **Verify TCP port 23 reachability before every launch:**
   ```bash
   for ip in 192.168.1.101 192.168.1.102 192.168.1.103 192.168.1.104; do
     ping -c 2 "$ip" && nc -zv "$ip" 23
   done
   ```
   *(Never hardcode IPs in code—pass them via `drone1_ip_address:=...` .. `drone4_ip_address:=...` at launch time.)*

### B. ArUco Tag Mounting & Pre-Arm Alignment

1. Print `DICT_4X4_50` markers with outer black square size matching `marker_size_cm` (default `8.5` cm; measure yours with a ruler and pass the real value if it differs).
2. Mount markers at the **same height above the drone base** across all drones, with each tag's **top edge (`+Y`) facing that drone's physical nose** (`marker_nose_deg:=90.0`).
3. **Orientation before arming (`use_odom_yaw:=true`):**
   * You do **not** need to align drones to Magnetic North—XY rotation and heading hold use live ArUco orientation from `/dN_odom` rather than the indoor magnetometer.
   * For a clean visual sanity check, point all noses roughly the same direction inside the orange `60 px` frame border with **`>= 0.50 m`** spacing between drones. Right after arming, check that every controller logs **`holding odom yaw ... deg`** within `~±10°` of each other (ignoring the `IMU compass ... deg` value shown in parentheses). If one drone's `odom yaw` is off by `90°`/`180°` while physically facing the same way, its ArUco sticker is rotated relative to its nose.
4. **`north_angle_deg`:**
   * No longer affects flight stability under `use_odom_yaw:=true`. Keep `north_angle_deg:=0.0` (World `+X` = `CAM +X` right in camera image) or pass a custom angle (e.g., `171.0`) to orient `Move +X` / `Line Wave` / `3D Arena` axes in your room.

---

## 5. Method A: Single-Command Full GCS Launch (`swarm_hardware_gcs.launch.py`)

Run everything (`plutonode`, `plutoserver`, `aruco_localization`, `pluto_trajectory_controller`, `unified_healing_swarm`, `websocket_server`, `video_server`, `preflight_validator`, and `web_server`) from **one terminal**. Make sure no stale servers are holding ports `8082`, `8765`, `8080`, or `5173`.

> **Calibration paths are automatic.** `calibration_file`, `camera_settings_file` and `floor_calibration_file` default to absolute workspace paths (`config/...` and `floor_calibration.json`), so the launch works from any directory. Pass `calibration_file:=...` only when the NPZ lives outside the repo (e.g. `/workspace/calibration-output/...` in Docker). Set `DRONAAV_ROOT=/path/to/DronaAv` if auto-detection cannot find the workspace. The overhead camera defaults to index `2` (`/dev/video2`); override `camera_index` for a different device.

### Single Drone (`N = 1`)
```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bringup swarm_hardware_gcs.launch.py \
  num_drones:=1 \
  drone1_ip_address:=192.168.1.101 \
  marker_ids:=0 \
  marker_size_cm:=8.5 \
  camera_index:=2 \
  north_angle_deg:=0.0 \
  z_base:=0.40 \
  task:=hover
```
*(Testing on a desk with your laptop webcam? Add `camera_index:=0 restore_camera_settings:=false`.)*

### Multiple Drones (`N = 2..4`, example `N = 4`)
```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bringup swarm_hardware_gcs.launch.py \
  num_drones:=4 \
  drone1_ip_address:=192.168.1.101 \
  drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 \
  drone4_ip_address:=192.168.1.104 \
  marker_ids:=0,1,2,3 \
  marker_size_cm:=8.5 \
  camera_index:=2 \
  north_angle_deg:=0.0 \
  z_base:=0.40 \
  task:=circular_wave
```
* **OpenCV window alongside Web GCS:** add **`headless:=false`** to open the local OpenCV tracking/telemetry window at the same time.
* **Optional extra CSV Logger + live PID GUI terminal** while `swarm_hardware_gcs.launch.py` is running:
  ```bash
  ros2 launch pluto_trajectory_controller test_logger.launch.py drone_id:=1 pid_gui:=true
  ```

### Web Portal Flight Workflow (`http://127.0.0.1:5173/`)
Select **`LIVE WS`** (profile **`hardware_pluto`**):

1. **Floor Calibration:**
   * Rest drone(s) on the floor and press **`+ Floor Pt`** across **6+ spread-out positions** (`Sampling X/30` -> `Floor OK · N pts · RMS X cm`, saved to `floor_calibration.json`).
   * Built-in sanity guards automatically reject noisy samples (`> 2.0 cm` jitter), steep fits (`tilt > 25.0°`), or high residuals (`RMS > 2.0 cm`)—use **`Undo`** or **`Clear`** if rejected.
   * Confirm the **Overhead Camera** card shows healthy **`PROC >= 25 FPS`**.
2. **Pre-Flight Check & Bench Arm (Props Off):**
   * Click **`Cal ACC`** while level if needed.
   * Toggle **`Bypass Localization`** ON to bench-test **`ARM SWARM`** / per-drone **`Arm`** + **`REMOTE E-STOP`** without camera `/dN_odom`.
3. **Live PID Tuning (`PID` button):**
   * Verify all controllers appear (`d1..dN`), adjust `kp_pos`, `ki_pos`, `kp_vel`, `ki_vel`, `kd_vel`, then **`Apply Live Only`** or **`Apply & Save YAML`** (`~/.ros/pluto_trajectory_controller/pid_gains.yaml`).
4. **Fly & Switch Formations Live:**
   * Click **`ARM SWARM`** (`WAITING_ODOM -> TAKEOFF` into `task`).
   * Switch between **`Hover`**, **`Move +X`**, **`Line Wave`** (`line_spacing >= 0.70 m`), and **`Circular Wave`** (`R = 0.50 / 0.65 / 0.80 m` for `N=2/3/4`) mid-flight using the top tabs & **Live Trajectory Config** bar (or `/swarm/set_task`).
   * Click **`Land`** for soft descent (`<= 0.28 m/s`), or **`REMOTE E-STOP`** (`Alt+Shift+X`) for immediate disarm. Click **`CSV`** to download 10 Hz flight telemetry.

*(For offline UI/trajectory dry-runs without drones, open `http://127.0.0.1:5173/` or run `npm run dev` in `src/ground_control/web_portal` and switch to **`MOCK`**.)*

---

## 6. Method B: Running Each Node in Individual Terminals (Full Debug Workflow)

Every component from [`plutodrone`](src/pluto_ros2_package/plutodrone/), [`plutoserver`](src/pluto_ros2_package/plutoserver/), [`pluto_localization`](src/pluto_localization/), [`pluto_trajectory_controller`](src/pluto_trajectory_controller/), and [`ground_control`](src/ground_control/) can still be launched separately in its own terminal for direct stdout telemetry, OpenCV debugging, and independent node restarts.

In **each new terminal**, start with:
```bash
cd ~/DronaAv && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

### Terminal 1 — Pluto Wi-Fi Driver (`plutonode`)
* **Multi-drone (`num_drones:=1..4`):**
  ```bash
  ros2 launch plutodrone plutodrone.launch.py \
    num_drones:=3 \
    drone1_ip_address:=192.168.1.101 \
    drone2_ip_address:=192.168.1.102 \
    drone3_ip_address:=192.168.1.103
  ```
* **Or single drone directly:**
  ```bash
  ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.1.101 -p telemetry_poll_divider:=3
  ```

### Terminal 2 — Pluto Telemetry Server (`plutoserver` + Optional Keyboard Check)
* **All drones `d1..d4` (`pluto_server_d1..d4`, prints raw Roll/Pitch/Yaw/Altitude/Battery/Current):**
  ```bash
  ros2 launch plutoserver plutoserver.launch.py
  ```
* **Or single drone (`d1`):**
  ```bash
  ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
  ```
* Quick CLI telemetry verify: `ros2 topic echo /d1_sensor_data --once` or `ros2 topic echo /d1_fc_status --once`.
* *(Manual keyboard flight test only, without trajectory controller: `ros2 launch plutoserver drone_comb.launch.py drone_id:=1`.)*

### Terminal 3 — Overhead ArUco Localization + OpenCV Debug Window
Opens the full OpenCV GUI (`headless:=false` is default here) with live sidebar metrics, trails, and keyboard controls:
```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  marker_ids:=0,1,2,3 \
  marker_size_cm:=8.5 \
  camera_index:=2 \
  north_angle_deg:=0.0 \
  roi_size_px:=220 \
  corner_refine:=apriltag
```
**OpenCV Window Key Bindings:**
* `P`: sample floor point (all visible tags, `30` frames) | `U`: undo last `P` | `X`: clear floor calibration | `R`: reset Kalman tracks
* `C`: click circle center in camera view | `F`: toggle fullscreen | `Q`: quit
* `1`–`4`: select drone | `A` / `K`: arm / disarm selected | `G`: arm all | `SPACE` / `H`: soft-land all

### Terminal 4 — Trajectory Controller, Planner, CSV Logger & PID GUI
Pick whichever mode fits your test:

* **Controller + live PID Tuner GUI only** (e.g. control & arm from Terminal 3's OpenCV window `A`/`K`/`G`):
  ```bash
  ros2 launch pluto_trajectory_controller controller.launch.py drone_id:=1
  # or multi-drone:
  ros2 launch pluto_trajectory_controller controller.launch.py num_drones:=4 launch_pid_gui:=false
  ```
* **Single-drone standalone tests (controller + planner + CSV logger + PID GUI):**
  ```bash
  ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.80
  # or:
  ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.80
  ros2 launch pluto_trajectory_controller circular_wave.launch.py drone_id:=1 radius:=0.45 z_center:=1.0
  ```
* **Multi-drone hover/line-wave + per-drone CSV logger (`test_logger_<N>.csv`) + PID GUI:**
  ```bash
  ros2 launch pluto_trajectory_controller swarm_hover.launch.py drone_ids:=1,2,3 z_hover:=0.40 logging:=true
  ```
* **Or launch the full self-healing swarm planner standalone** (alongside `controller.launch.py num_drones:=3`):
  ```bash
  ros2 run circular_wave_sim unified_healing_swarm --ros-args \
    -p task:=circular_wave -p num_drones:=3 -p drone_prefix:=d \
    -p localization_source:=pluto -p require_arm_for_takeoff:=true -p z_base:=0.40
  ```

### Terminal 5 (Optional) — Web GCS Bridge (`websocket_server` + `video_server` + `web_server`)
If you also want the Web Portal at `http://127.0.0.1:5173/` while running Terminals 1–4 individually:
```bash
ros2 launch ground_control ground_control.launch.py \
  profile:=hardware_pluto \
  num_drones:=3 \
  serve_static_ui:=true \
  ui_port:=5173
```

---

## 7. Quick Pre-Flight & Troubleshooting Reference

* **Drone vibrates on floor without lifting off:** Check battery resting voltage (`>= 4.0 V` / `>= 75% SOC`; below `3.85 V` a 1S LiPo sags short of `~5.2–5.8 A` liftoff current), and check props/motor shafts for hair, bending, or swapped CW/CCW props.
* **Floor calibration rejected (`tilt > 25 deg` or `RMS > 2.0 cm`):** Press `U` (undo) or `X` (clear), keep drones still during sampling (`hold-still noise < 1.0 cm`), and collect 6+ well-spread points across the floor.
* **3–4 drone Wi-Fi lag / delayed E-Stop:** Keep the 2.4 GHz router close with line-of-sight on a clean channel; `PlutoNode` defaults to `telemetry_poll_divider:=3` (`~15 Hz` telemetry polling while keeping RC at `~45.5 Hz`). If your Wi-Fi environment is very noisy, try `telemetry_poll_divider:=4` (`~11.4 Hz`).
* **Low `PROC FPS`:** Verify `roi_size_px:=220` and `corner_refine:=apriltag` (enabled by default); avoid lighting glare over tags so tracks don't repeatedly drop back into full-frame recovery scans.

---

## 8. How to Add a New Trajectory Mode

1. **Math ([`ring_geometry.py`](src/circular_wave_sim/circular_motion/ring_geometry.py)):** Implement deterministic per-drone `(pos, vel)` generation using `quintic_profile` / `hermite_eval` while honoring `d_safe` and FOV bounds.
2. **ROS Planner ([`unified_healing_swarm.py`](src/circular_wave_sim/circular_motion/unified_healing_swarm.py)):** Add a `SwarmState` enum value, map aliases in `normalize_task_name` & `_set_task_callback`, parse parameters in `_apply_task_param_overrides`, seed entry splines in `_dispatch_active_task_transition`, step it in `_control_loop`, and include it in `formation_type`, `_is_formation_airborne`, and `build_swarm_state_dict`.
3. **Web Portal ([`src/ground_control/web_portal/src/`](src/ground_control/web_portal/src/)):** Add the mode & parameters to `types/swarm.ts`, `config/constants.ts`, `store/analytics.ts`, `store/validatorEngine.ts`, and `services/mockSimulator.ts`, then wire UI controls in `TopCommandBar.tsx`, `MissionControlStrip.tsx`, `PreFlightValidatorModal.tsx`, `VizStage.tsx`, and `PostFlightSummaryModal.tsx`.
4. **Rebuild:** Run `npm run build` in `src/ground_control/web_portal` and `colcon build --packages-select circular_wave_sim ground_control bringup --allow-overriding custom_msgs`.

---

## 9. Safety

* Remove propellers during initial router Wi-Fi tests, bench arming, `Cal ACC`, and motor-direction checks.
* Verify `ping` and TCP port `23` for every drone before launch; keep `REMOTE E-STOP` (`Alt+Shift+X`) within immediate reach during flight tests.
* MagisV2 applies onboard protections (tilt limits, failsafes); ROS 2 commands do not bypass firmware safety locks.
