# DronaAv — Physical Pluto 1..4 Drone Swarm & Real-Time GCS

ROS 2 Jazzy hardware flight stack, overhead ArUco localization, camera calibration, offboard trajectory controllers/planners, and WebSocket/MJPEG Ground Control Station (GCS) for **Drona Aviation Pluto** quadrotors running **MagisV2** firmware.

> **Physical Hardware Stack:** Run everything from **one terminal** via [`ground_control/launch/swarm_hardware_gcs.launch.py`](src/ground_control/launch/swarm_hardware_gcs.launch.py), or split across **individual terminals** (`plutonode`, `plutoserver`, OpenCV `aruco_localization`, `trajectory_controller`, planners, and optional Web GCS).

---

## 1. System Architecture & Repository Layout

Flight computation is strictly decoupled from telemetry visualization. The onboard MagisV2 flight controller always owns attitude/rate stabilization, motor mixing, arming, and firmware failsafes; ROS 2 supplies setpoints and RC commands and consumes telemetry.

```text
Overhead camera ──> pluto_localization ──> /dN_odom ──┐
                                                      ▼
Trajectory planner ─────────────────────> pluto_trajectory_controller
(hover / move_x / circular_wave /                     │
 swarm_hover / unified_healing_swarm)                 ▼
                                         /dN_drone_command (PlutoMsg)
                                                      │
Keyboard (plutoserver) ───────────────────────────────┤
                                                      ▼
                                      plutodrone (MSP over TCP :23)
                                                      │
                                                      ▼
                                         MagisV2 flight controller
                                                      │
                                      /dN_pluto_service ──> plutoserver (/dN_sensor_data)

Monitoring lane (optional, independent of flight loop):
  websocket_server (:8765) + video_server (:8080) + web_server (:5173) + preflight_validator
```

### Repository Structure

```text
DronaAv/
├── README.md                          # Quick start & complete terminal reference (this file)
├── config/
│   ├── camera_calibration.npz         # Local overhead camera intrinsics (generated)
│   └── camera_settings.yaml           # Local V4L2 camera controls (generated)
├── docs/
│   ├── README.md                      # Cross-package documentation index
│   ├── camera_calibration.md          # ChArUco calibration & error measurement
│   ├── drone_communication_and_control.md
│   ├── multi_drone_setup.md
│   ├── system_architecture.md
│   └── gcs/                           # GCS & hardware swarm reference docs
└── src/
    ├── pluto_ros2_package/
    │   ├── custom_msgs/               # ROS messages (PlutoMsg, SensorMsg) & PlutoPilot.srv
    │   ├── plutodrone/                # Pluto TCP/MSP bridge, Wi-Fi config & bench test
    │   └── plutoserver/               # Telemetry service + keyboard control nodes
    ├── camera_calibration/            # ChArUco calibration + V4L2 + trajectory error logger
    ├── pluto_localization/            # Overhead ArUco -> /dN_odom & floor calibration
    ├── pluto_trajectory_controller/   # Cascaded offboard controller, planners & unified_healing_swarm
    └── ground_control/                # WebSocket/MJPEG/Web GCS + swarm_hardware_gcs.launch.py
```

---

## 2. Prerequisites & Workspace Build

Targeting **Ubuntu 24.04 + ROS 2 Jazzy** (also Python 3.10-compatible for ROS 2 Humble) with **Node.js >= 18**:

```bash
# 1. Clone and enter workspace
git clone -b feat/swarm-gcs <repository-url> ~/DronaAv
cd ~/DronaAv

# 2. Source ROS 2 Jazzy and install system/ROS dependencies
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# 3. Install Python runtime dependencies (keep numpy < 2 for ROS cv_bridge ABI compatibility)
pip install "numpy>=1.23.0,<2.0.0" "opencv-contrib-python>=4.6.0,<4.11.0" \
  "websockets>=10.4" "PyYAML>=6.0" "pytest>=7.0.0" "matplotlib>=3.5.0"

# 4. Build Web Portal static bundle (served at http://127.0.0.1:5173/)
cd src/ground_control/web_portal
npm install
npm run build
cd ~/DronaAv

# 5. Build all 7 ROS 2 packages and source overlay
PYTHONNOUSERSITE=1 colcon build --symlink-install
source install/setup.bash
```

Source both ROS 2 and this workspace in **every new terminal**:

```bash
cd ~/DronaAv && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

---

## 3. Camera Calibration & V4L2 Settings (`camera_calibration`)

Camera intrinsics live at [`config/camera_calibration.npz`](config/camera_calibration.npz) and saved V4L2 controls at [`config/camera_settings.yaml`](config/camera_settings.yaml). Recalibrate whenever you change the overhead camera, lens, or capture resolution.

1. **Identify the camera device (`v4l2-ctl`):**
   ```bash
   sudo apt update && sudo apt install -y v4l-utils qv4l2
   v4l2-ctl --list-devices
   ```
2. **Run ChArUco camera calibration (launch or direct node):**
   ```bash
   ros2 launch camera_calibration camera_calibration.launch.py \
     camera_device:=/dev/video2 camera_index:=2 width:=1280 height:=720 fps:=30

   # Or run the calibration node directly (with optional headless qv4l2 off):
   ros2 run camera_calibration calibrate_charuco --ros-args \
     -p camera_device:=/dev/video2 -p camera_index:=2 -p output:=config/camera_calibration.npz
   ```
3. **Save, restore, or inspect V4L2 camera controls (`exposure`, `brightness`, `gain`):**
   ```bash
   ros2 run camera_calibration v4l2_camera_settings --save --device /dev/video2 --file config/camera_settings.yaml
   ros2 run camera_calibration v4l2_camera_settings --restore --device /dev/video2 --file config/camera_settings.yaml
   ros2 run camera_calibration v4l2_camera_settings --show --device /dev/video2
   ```
4. **Measure 3D localization error (`trajectory_error_logger`):**
   ```bash
   ros2 run camera_calibration trajectory_error_logger --ros-args -p drone_id:=1
   ```

See [Camera calibration deep dive](docs/camera_calibration.md) and [`src/camera_calibration/README.md`](src/camera_calibration/README.md) for board dimensions and error tolerances.

---

## 4. Drone Wi-Fi Setup, Connectivity & Bench Checks

Both the ground laptop and every Pluto drone must be on the **same 2.4 GHz Wi-Fi router** (AP/client isolation disabled; place the router close to the arena on a clean channel).

1. Power on **one** Pluto drone and connect the laptop to that drone's default hotspot (`192.168.4.1`).
2. Switch the drone to router Station (`STA`) mode:
   ```bash
   ros2 run plutodrone pluto_config_wifi
   ```
   Enter the router **SSID (no spaces)** and **password** when prompted, then power-cycle the drone. Repeat for each drone.
3. Reconnect the laptop to the router and verify ping + **TCP port `23`** reachability before every launch:
   ```bash
   for ip in 192.168.1.101 192.168.1.102 192.168.1.103 192.168.1.104; do
     ping -c 2 "$ip" && nc -zv "$ip" 23
   done
   ```
4. **Bench command-path & read-only MSP checks (PROPELLERS REMOVED):**
   ```bash
   # Exercise arm/takeoff/hover/yaw/land command pipeline safely with props off:
   ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1

   # Optional read-only MSP capability & stationary IMU baseline probe:
   ros2 run ground_control msp_probe --ip 192.168.1.101 --label drone1 --duration 15
   ```
5. **ArUco marker mounting:** Mount `DICT_4X4_50` tags (`marker_size_cm`, e.g. `7.8` or `8.5` cm) at a uniform height with each tag's top edge (`+Y`) facing the drone's physical nose (`marker_nose_deg:=90.0`). Under `use_odom_yaw:=true`, XY rotation and heading hold use live ArUco yaw from `/dN_odom`.

---

## 5. Method A: Single-Command Hardware + WebSocket GCS Launch

Launches `plutodrone`, `plutoserver`, `aruco_localization`, `trajectory_controller`, `unified_healing_swarm`, and `ground_control` (`websocket_server` `:8765`, `video_server` `:8080`, `preflight_validator`, `web_server` `:5173`) from **one terminal**:

```bash
# Single drone (N = 1)
ros2 launch ground_control swarm_hardware_gcs.launch.py \
  num_drones:=1 \
  drone1_ip_address:=192.168.1.101 \
  marker_ids:=0 \
  marker_size_cm:=7.8 \
  camera_index:=2 \
  camera_device:=/dev/video2 \
  calibration_file:=$(pwd)/config/camera_calibration.npz \
  north_angle_deg:=0.0 \
  z_base:=0.40 \
  task:=hover

# Multi-drone (N = 2..4, example N = 4)
ros2 launch ground_control swarm_hardware_gcs.launch.py \
  num_drones:=4 \
  drone1_ip_address:=192.168.1.101 \
  drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 \
  drone4_ip_address:=192.168.1.104 \
  marker_ids:=0,1,2,3 \
  marker_size_cm:=7.8 \
  camera_index:=2 \
  camera_device:=/dev/video2 \
  calibration_file:=$(pwd)/config/camera_calibration.npz \
  north_angle_deg:=0.0 \
  z_base:=0.40 \
  task:=circular_wave
```

- Add `headless:=false` to open the local OpenCV tracking window alongside the Web UI (`http://127.0.0.1:5173/` — `web_server` also auto-builds `web_portal/dist/` via `npm` on startup if missing or stale).
- Switch to `LIVE WS` (`hardware_pluto`) in the Web UI, collect **6+ spread-out `+ Floor Pt`** samples (`Floor OK`), inspect `PROC FPS >= 25`, click `ARM SWARM` to fly, and keep **`REMOTE E-STOP`** (`Alt+Shift+X`) ready.

---

## 6. Method B: Per-Terminal Manual Hardware Flight & Debug Workflow

For direct stdout inspection, OpenCV floor calibration, and independent node restarts, run each stage in its own sourced terminal (`cd ~/DronaAv && source /opt/ros/jazzy/setup.bash && source install/setup.bash`).

### Terminal 1 — Pluto Wi-Fi Driver (`plutodrone`) & Telemetry (`plutoserver`)

```bash
# Multi-drone TCP/MSP driver (num_drones:=1..4):
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=4 \
  drone1_ip_address:=192.168.1.101 \
  drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 \
  drone4_ip_address:=192.168.1.104

# Or single drone driver directly:
ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.1.101 -p telemetry_poll_divider:=3
```

In a second tab/terminal for raw telemetry (or manual keyboard testing without trajectory controller):

```bash
# Telemetry publishers for d1..d4 (/dN_sensor_data):
ros2 launch plutoserver plutoserver.launch.py
# Or single drone:
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1

# Manual keyboard control ONLY (never run alongside pluto_trajectory_controller):
ros2 launch plutoserver drone_comb.launch.py drone_id:=1
```

### Terminal 2 — Overhead ArUco Localization (`pluto_localization`)

Opens the OpenCV GUI (`headless:=false` by default) for floor calibration and live pose tracking:

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  marker_ids:=0,1,2,3 \
  marker_size_cm:=7.8 \
  camera_index:=2 \
  camera_device:=/dev/video2 \
  calibration_file:=$(pwd)/config/camera_calibration.npz \
  floor_calibration_file:=floor_calibration.json \
  north_angle_deg:=0.0 \
  marker_nose_deg:=90.0 \
  roi_size_px:=220 \
  corner_refine:=apriltag \
  headless:=false
```

**OpenCV Window Key Bindings:**
- `P`: sample floor point (`30` frames) | `U`: undo last `P` | `X`: clear floor calibration | `R`: reset Kalman tracks
- `C`: click circle center (`/swarm/set_center`) | `F`: toggle fullscreen | `Q`: quit
- `1`–`4`: select drone | `A` / `K`: arm / disarm selected | `G`: arm all | `SPACE` / `H`: soft-land all

### Terminal 3 — Trajectory Controller (`pluto_trajectory_controller`)

```bash
# Single drone + live PID tuner GUI:
ros2 launch pluto_trajectory_controller controller.launch.py drone_id:=1 launch_pid_gui:=auto

# Multi-drone controllers (d1..d4):
ros2 launch pluto_trajectory_controller controller.launch.py num_drones:=4 launch_pid_gui:=false
```

### Terminal 4 — Planners, Live PID Tuner & CSV Logger

Choose one planner matching your flight test (do not run two planners publishing `/dN_trajectory_setpoint` at once):

```bash
# Option 1: Standalone single-drone tests (each launches controller + planner + logger + PID GUI)
ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.40
ros2 launch pluto_trajectory_controller circular_wave.launch.py drone_id:=1 radius:=0.45 z_center:=0.40

# Option 2: Multi-drone hover/line-wave + per-drone CSV logger + PID GUI
ros2 launch pluto_trajectory_controller swarm_hover.launch.py drone_ids:=1,2,3,4 z_hover:=0.40 logging:=true

# Option 3: Full self-healing swarm planner (alongside Terminal 3 controller.launch.py)
ros2 run pluto_trajectory_controller unified_healing_swarm --ros-args \
  -p task:=circular_wave -p num_drones:=4 -p drone_prefix:=d \
  -p localization_source:=pluto -p require_arm_for_takeoff:=true -p z_base:=0.40

# Standalone PID tuner GUI or CSV logger (attach anytime):
ros2 run pluto_trajectory_controller pid_tuner_gui --ros-args -p drone_id:=1
ros2 launch pluto_trajectory_controller test_logger.launch.py drone_id:=1 pid_gui:=true
```

### Terminal 5 (Optional) — Real-Time Monitoring GCS (`ground_control`)

Attach monitoring while Terminals 1–4 run independently:

```bash
ros2 launch ground_control ground_control.launch.py \
  profile:=hardware_pluto \
  num_drones:=4 \
  port:=8765 \
  video_port:=8080 \
  serve_static_ui:=true \
  ui_port:=5173

# Or run individual ground_control nodes standalone:
ros2 run ground_control websocket_server
ros2 run ground_control video_server
ros2 run ground_control web_server --port 5173
```

### Quick ROS 2 CLI Health Checks

```bash
ros2 node list
ros2 topic hz /d1_odom
ros2 topic echo /d1_sensor_data --once
ros2 topic echo /d1_fc_status --once
ros2 service list | grep d1
```

---

## 7. Documentation Map

| Area | Document |
|---|---|
| Documentation index | [docs/README.md](docs/README.md) |
| System architecture | [docs/system_architecture.md](docs/system_architecture.md) |
| MSP protocol & command path | [docs/drone_communication_and_control.md](docs/drone_communication_and_control.md) |
| Camera calibration & error logging | [docs/camera_calibration.md](docs/camera_calibration.md) |
| Multi-drone hardware setup | [docs/multi_drone_setup.md](docs/multi_drone_setup.md) |
| Hardware swarm, MSP & Pre-Flight reference | [docs/gcs/hardware_swarm_reference.md](docs/gcs/hardware_swarm_reference.md) |
| Swarm GCS wire & Web Portal spec | [docs/gcs/swarm_gcs_documentation.md](docs/gcs/swarm_gcs_documentation.md) |
| `pluto_ros2_package` | [src/pluto_ros2_package/README.md](src/pluto_ros2_package/README.md) |
| `camera_calibration` | [src/camera_calibration/README.md](src/camera_calibration/README.md) |
| `pluto_localization` | [src/pluto_localization/README.md](src/pluto_localization/README.md) |
| `pluto_trajectory_controller` | [src/pluto_trajectory_controller/README.md](src/pluto_trajectory_controller/README.md) |
| `ground_control` | [src/ground_control/README.md](src/ground_control/README.md) |

---

## 8. Safety

- Remove propellers during Wi-Fi setup, `test_flight_sequence`, `msp_probe`, `Cal ACC`, and motor-direction checks.
- Verify `ping` and TCP port `23` for every drone ID before launch; keep **`REMOTE E-STOP`** (`Alt+Shift+X`) within reach.
- Only one node may publish `/dN_drone_command` at a time (never run `plutoserver` keyboard control alongside `pluto_trajectory_controller`).
- MagisV2 enforces onboard stabilization and failsafes; ROS 2 commands never bypass firmware safety locks.
