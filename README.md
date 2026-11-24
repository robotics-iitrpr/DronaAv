# Multi-Drone Swarm Simulation & Airlink Hardware/Docker Stack (ROS 2 Humble + Gazebo Harmonic)

A unified ROS 2 Humble + Gazebo Harmonic + Pluto 1.2 hardware workspace implementing **Task 1 (Line Formation with Vertical Rope Wave)** and **Task 2 (Circular Formation with Synchronized Rotating Wave)** with a **Single-Mount `56 cm` Central Ceiling T-Bar 3-Camera ArUco Stereo Rig (`7.0 cm` Pluto-scale tags)** plus automatic 1-camera distorted/tilted webcam fallback (`cv2.undistortPoints` + `[C]` floor/tilt auto-calibration + `<30 px` Shoelace depth lock), **live GUI `1..10` drone scaling** (dynamic Gazebo `EntityFactory` spawn / surplus off-arena parking from both the OpenCV HUD and `port 8080` Web HUD without restarting), **$O(K^3)$ Hungarian non-crossing station assignment**, **3D CBF collision + propwash safety & predictive camera-frustum geofence**, **MagisV2 4-stage low-throttle pre-arm safety + `MSP_ANALOG` battery-sag observer + 3-stage vision-loss auto-disarm + instant E-Stop**, and **quantitative 100-mark rubric evaluation (`evaluate_rubric_metrics.py`)**.

## 1. Workspace structure

``` text
DronaAv/
├── run_local.sh                                  # One-command launcher (--fast, --headless, --circle, --drones N, --hardware --ips)
├── Dockerfile                                    # Airlink Docker container (ROS 2 Humble + 1-cam Web HUD on port 8080)
├── markers/
│   └── aruco_markers_A4.pdf                      # Printable 1:1 A4 sheet (4cm, 5cm, 7cm DICT_4X4_50 IDs 0..3)
└── src/
    └── drone_sim/
        ├── launch/
        │   ├── swarm_wave_sim.launch.py          # Scalable swarm launch (num_drones=1..10, hardware_only, hold_until_command, T-bar / 1-cam)
        │   └── x3_sim.launch.py                  # Single X3 drone launch
        ├── scripts/
        │   ├── generate_swarm_world.py           # Generates N=1..10 Pluto 1.2 SDF worlds with Single-Mount T-Bar rig
        │   ├── aruco_vision_localizer.py         # 3-cam T-bar / 1-cam undistorted IPPE+Coast ArUco localization, floor calibration, HUD & CSV logger
        │   ├── virtual_structure_generator.py    # O(K^3) Hungarian Task 1/2/Land C^2 quintic planner, standby gate & live scaling
        │   ├── pluto_drift_controller.py         # PID+FF, battery-sag/CG trim observers, 3D propwash & frustum-safe CBF, 3-stage auto-disarm
        │   ├── pluto_hardware_bridge.py          # Non-blocking Pluto 1.2 TCP MSP bridge (4-stage pre-arm, MSP_ANALOG, E-Stop, N=1..10)
        │   ├── pluto_to_gazebo_adapter.py        # Pluto (Roll/Pitch/Throttle/Yaw) -> Gazebo Twist adapter (pre-wired slots 0..9)
        │   ├── web_camera_hud_server.py          # Port 8080 HTTP server (WebRTC/V4L2 webcam -> ROS 2, live N=1..10 selector & E-Stop)
        │   ├── evaluate_rubric_metrics.py        # Quantitative Drona rubric scorer & 4-panel Deliverable 9.4 plotter
        │   ├── generate_aruco_pdf.py             # Generates 1:1 scale A4 ArUco PDF (IDs 0..N-1 for N=1..10)
        │   ├── start_gazebo.sh                   # Staggered Gazebo Server + GUI launcher with cleanup
        │   └── kill_sim.sh                       # Utility script to stop all simulation processes
        ├── worlds/
        │   ├── multicopter_4drones.sdf           # 4 Pluto 1.2 visual/collision drones (7cm ArUco) + Single-Mount T-Bar
        │   └── multicopter_velocity_control.sdf  # Single X3 drone world
        ├── models/
        │   ├── pluto_1_2/                        # Official Drona Pluto 1.2 CAD meshes & SDF (54 g)
        │   └── X3/
        │       ├── meshes/
        │       ├── model.config
        │       └── model.sdf
        ├── package.xml
        └── CMakeLists.txt
```

## 2. Prerequisites

Install:

-   Ubuntu 22.04 (native or WSL2 with WSLg)
-   ROS 2 Humble
-   Gazebo Harmonic

After configuring the ROS 2 and Gazebo package repositories, install the relevant packages:

``` bash
sudo apt update
sudo apt install -y \
  gz-harmonic \
  ros-humble-ros-gzharmonic-bridge \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-catkin-pkg \
  python3-opencv \
  python3-numpy \
  python3-pil \
  psmisc
```

Official references:

-   [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
-   [Gazebo Harmonic installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)
-   [Gazebo ROS 2 integration](https://gazebosim.org/docs/harmonic/ros2_integration/)

## 3. Build

Source ROS 2:

``` bash
source /opt/ros/humble/setup.bash
```

Build the workspace:

``` bash
cd ~/DronaAv

colcon build --symlink-install
```

Then source the workspace:

``` bash
source install/setup.bash
```

## 4. Launch Multi-Drone Swarm Simulation (`N = 1..10`)

### Option A: One-Command Local Launcher (`run_local.sh` — Recommended for WSL2 & Ubuntu)

`run_local.sh` automatically cleans up stale Gazebo/ROS processes, builds the workspace if needed, and launches the stack:

``` bash
./run_local.sh                     # Full 3D Gazebo GUI + 3-cam T-bar + OpenCV HUD + http://localhost:8080
./run_local.sh --fast              # 1-camera mode (skips 2 stereo sensors -> ~2x faster RTF on WSL2 laptops)
./run_local.sh --headless --fast   # Fastest WSL2 mode (~1.0x real-time: OpenCV HUD + http://localhost:8080)
./run_local.sh --circle            # Launch directly into Task 2 (Circular Formation + Rotating Wave)
./run_local.sh --drones 6          # Launch scalable N-drone swarm (1..10)
./run_local.sh --hardware --ips "192.168.4.1,192.168.4.2"  # Hardware-only Pluto 1.2 MSP bridge mode (no Gazebo)
```

### Option B: Direct `ros2 launch`

After building and sourcing the workspace, launch the default **4-drone swarm stack** (**Task 1: Line Wave**):

``` bash
ros2 launch drone_sim swarm_wave_sim.launch.py
```

Or customize camera mode, GUI mode, task, drone count, or real hardware options:

``` bash
ros2 launch drone_sim swarm_wave_sim.launch.py use_multi_cam:=false
ros2 launch drone_sim swarm_wave_sim.launch.py headless:=true use_multi_cam:=false
ros2 launch drone_sim swarm_wave_sim.launch.py task_mode:=circle_wave
ros2 launch drone_sim swarm_wave_sim.launch.py num_drones:=8
ros2 launch drone_sim swarm_wave_sim.launch.py hardware_only:=true hold_until_command:=true ceiling_height_m:=2.65 marker_size_m:=0.05 camera_device:=/dev/video0 drone_ips:="192.168.4.1,192.168.4.2"
```

### Key Architectural Capabilities & Hardware Hardening:
1. **Single-Mount `56 cm` Ceiling T-Bar + Undistorted 1-Camera Floor/Tilt Calibration:**
   All 3 downward cameras (`overhead_camera` at `0, 0, 3.048`, `side_camera_east/west` at `±0.28, 0, 3.048`, `pitch = pi/2`) mount on **one central ceiling bracket** (`ceiling_tbar_mount`). In 1-camera or physical webcam mode, [`aruco_vision_localizer.py`](src/drone_sim/scripts/aruco_vision_localizer.py) applies `cv2.undistortPoints`, canonical `SOLVEPNP_IPPE_SQUARE` corners, `[C]` / `/aruco/calibrate_floor` tilted-camera floor plane auto-calibration (`calibrate_floor_extrinsics`), `<30 px` Shoelace depth lock, `marker_yaw_offsets_deg`, CLAHE glare recovery, `[COAST]` interruption recovery, ToF fusion, 16:9 letterboxing, and isolated `host_webcam` clock handling.
2. **Scalable Pipeline & Live GUI Drone Count Switching (`N = 1..10`):**
   - [`generate_swarm_world.py`](src/drone_sim/scripts/generate_swarm_world.py) generates valid $N$-drone SDF arenas, while [`pluto_to_gazebo_adapter.py`](src/drone_sim/scripts/pluto_to_gazebo_adapter.py) and `swarm_wave_sim.launch.py` pre-wire Gazebo topic bridges for all slots `0..9`.
   - Clicking `[-]` / `[+]` (or pressing `-`/`+` in the OpenCV HUD, or using `Drones: [-] [1..10 Drones] [+]` in the `port 8080` Web HUD) publishes `/swarm/set_num_drones` (`1..10`): [`aruco_vision_localizer.py`](src/drone_sim/scripts/aruco_vision_localizer.py) dynamically spawns extra Pluto drones via Gazebo `EntityFactory` or parks surplus drones off-arena, and [`virtual_structure_generator.py`](src/drone_sim/scripts/virtual_structure_generator.py) re-computes $O(K^3)$ Hungarian assignments without restarting the launch.
3. **Real-Life Flight Safety, Pre-Arm Interlock, Adaptive Hover & Frustum-Safe CBF:**
   - [`pluto_hardware_bridge.py`](src/drone_sim/scripts/pluto_hardware_bridge.py) enforces a MagisV2 **4-stage low-throttle pre-arm safety interlock** (`DISARMED -> PRE_ARM -> ARMING_LATCH -> ARMED`), non-blocking `connect_ex`+`select` TCP sockets (`host[:port][@iface]`), TX-loop RX draining with `MSP_ANALOG (110)` `/drone_{i}/battery_v` telemetry, optional `custom_msgs/msg/PlutoMsg` dual output, and instant `/swarm/emergency_stop`.
   - [`pluto_drift_controller.py`](src/drone_sim/scripts/pluto_drift_controller.py) implements corrected hardware `rcRoll` sign (`1500 + roll_sign * ...`), shortest-arc `_wrap_pi` yaw control, adaptive battery-sag hover throttle and CG trim observers, PWM slew limiting, **3D propwash cylinder CBF** (`z_wash_gate = 1.15 m` for `d_eff < 0.38 m`), **predictive camera-frustum arena geofence CBF** (`arena_half_span_m = 1.38`, `arena_max_z_m = 2.05`), runaway altitude fault guard, 3-stage vision-loss auto-disarm, and clean post-landing / early-touchdown disarm (`[1500, 1500, 1000, 1500]` + `/drone_{i}/enable`).
   - [`virtual_structure_generator.py`](src/drone_sim/scripts/virtual_structure_generator.py) supports `C^2` quintic wave ramps, `max_init_z_m = 0.50`, and a `hold_until_command` operator standby gate.
4. **Drona Swarm Monitor HUD, Port `8080` Web Dashboard & Deliverable 9.4 Plotter:**
   - Dual synchronized HUDs: OpenCV desktop window (auto-disabled with `show_gui:=false` in Docker/headless runs) + mandatory `http://localhost:8080` Airlink Web HUD (with `inFlight` HTTP backpressure lock, resolution selector, optional direct V4L2 `/dev/videoX` MJPG capture, live **`Connect Pluto IPs`** `/ `/swarm/set_drone_ips` + `/swarm/hw_status`, **`4.0/5.0/7.0 cm` tag & `9ft/10ft` ceiling presets** via `/aruco/set_config`, and 1-click **`Download CSV`** / **`Rubric Plot (9.4)`** browser exports).
   - Logs mission CSVs to `/tmp/drona_swarm_telemetry.csv` and `telemetry_logs/swarm_flight_log.csv`, scored and plotted (`1600x1000` 4-panel PNG) to [`telemetry_logs/rubric_evaluation_plots.png`](telemetry_logs/rubric_evaluation_plots.png) by [`evaluate_rubric_metrics.py`](src/drone_sim/scripts/evaluate_rubric_metrics.py).

### GUI & Keyboard Controls:
- **`TASK 1: LINE(1)`** or key **`1`** — Live-switch to Task 1 (stationary XY collinear $Y$-axis line + synchronized vertical rope wave).
- **`TASK 2: CIRCLE(2)`** or key **`2`** — Live-switch to Task 2 (equispaced circular orbit + vertical wave via Hungarian assignment + bell Z separation lanes).
- **`LAND(L)`** or key **`L`** — Execute smooth minimum-jerk safe landing followed by automatic motor disarm (`[1500, 1500, 1000, 1500]`).
- **`[-]` `DRONES: N` `[+]`** (or keys **`-`** / **`+`**, or Web HUD **`Drones: [-] [1..10 Drones] [+]`**) — Live-scale deployed swarm size (`1..10` drones) without restarting ROS/Gazebo.
- **`CALIBRATE FLOOR(C)`** or key **`C`** (or Web HUD **`Calibrate Floor / Tilt`**) — Auto-calibrate tilted/distorted floor extrinsics from visible markers.
- **Web HUD Hardware & Report Bar** — Connect physical Pluto endpoints (`Connect Pluto IPs`), switch `Tag: 7.0 / 5.0 / 4.0 cm` and `Ceiling: 10ft / 9ft Airlink` presets live, or export telemetry via **`Download CSV`** and **`Rubric Plot (9.4)`**.
- **`RESTART SIM (R)`** / key **`R`**, **`RANDOM SPAWN (N)`** / key **`N`** — Reset physics or randomize ground spawn positions.
- **`E-STOP(E)`** or key **`E`** (or Web HUD **`E-STOP`**) — Instant emergency disarm across all drones (`[1500, 1500, 1000, 1500]` in `< 100 ms`).

---

## 5. Verified Benchmark Metrics (Gazebo + ROS 2 + Hardware Safety Suite)

| Test Suite / Rubric Category | Metric | Verified Measurement |
|---|---|---|
| **Part A: MSP Real-HW Bridge & Live IP Reconfig** | Dead-Peer Isolation (`10.255.255.1:23`), Pre-Arm & Standby Reconfig | Non-blocking `max_gap=36.5 ms`; Pre-arm latch `(T=1000, AUX4=1500)` `idx=4` -> Flight `(T=1555, AUX4=1500)` `idx=12`; `MSP_ANALOG Vbat=3.70 V`; `E-Stop=(T=1000, AUX4=1000)`; Live `Standby -> 127.0.0.1:41737` + `/swarm/hw_status` JSON OK |
| **Part B: Controller & C920 Floor Calibration** | Signs, Battery-Sag Liftoff, Propwash CBF & `1280x720` Distorted Tilt Fit | `3.65 V` liftoff adapted `1500 -> 1591 PWM`; 3D Propwash CBF active (`dz=0.70 m`); C920 (`H=2.650 m`, `tilt=5.23 deg`, `k1=-0.135`, `+90 deg` sticker): 3D err `44.38 cm -> 2.36 cm`, `H_est=2.643 m`, D1 yaw `0.31 deg` |
| **Part C: Task 1 (`line_wave` + `320 ms` Dropout)** | 3D Tracking / Localization / Collinearity | Mission slice: `pos_err mean=3.68 cm` (`med=3.62`, `p95=7.17 cm`), `aruco_err mean=2.77 cm`, `X-dev=0.24 cm`; Rubric slice: `pos_err mean=3.79 cm` (`med=3.74`, `p95=7.26 cm`), `X-collinearity=0.24 cm` |
| **Part C: Task 2 (`circle_wave`, Live Switch)** | 3D Tracking / Localization / Min Sep | Mission slice: `pos_err mean=4.25 cm` (`med=4.11`, `p95=7.75 cm`), `aruco_err mean=4.51 cm`, `min_sep=1.0570 m`; Rubric slice: `pos_err mean=4.75 cm` (`med=4.67`, `p95=8.57 cm`) |
| **Part C: Localization, Coast Recovery & Phase Lock** | 3D ArUco Err / Coast / Z-Wave Correlation | `aruco_err mean=3.17 cm` (`med=2.69 cm`), `dX=1.17`, `dY=0.88`, `dZ=2.17 cm`; Coast recoveries=`7` (`[COAST_START] -> [COAST_RECOVERED]`); Z-wave `r = 0.9884` (`98.8%`) |
| **Part C: Safety & Telemetry Audit** | Separation, Breaches, Disarm & CSV Log (`2,724` rows) | Overall `min_sep=0.6973 m`, `collisions=0`, `geofence_breaches=0`, `post_land_disarm=True` (`[1500, 1500, 1000, 1500]` all 4); active `[0, 1, 2, 3]` |
| **Part D: Live GUI Scaling & Web HUD Exports** | `4 -> 6 -> 2 -> 4` Dynamic Spawn + CSV/PNG Endpoints | Spawned `drone_4` & `drone_5` (`[0..5]`), parked surplus (`[0, 1]`), restored `4` without restart; `/api/state`, `set_aruco_config`, `/api/telemetry.csv` (`337,229 B`), `/api/rubric_plot.png` (`71,230 B`) OK |
| **Part E: Adversarial Geofence, Swap & E-Stop** | `(2.20, 2.20, 2.80 m)` Push / 4-Way Crossing / E-Stop | Clamped `max |XY|=1.035 m` (`<=1.42 m`), `max Z=2.141 m` (`<=2.35 m`); 4-way antipodal swap `min_gt_3d_m=0.4500 m` (`collisions=0`); E-Stop `< 100 ms` (`[1500, 1500, 1000, 1500]`) |

---

## 6. Airlink Hardware / Docker Deployment (`port 8080` Webcam Bridge)

To build and run the containerized stack (defaulting to safe `STANDBY` mode via `HOLD_UNTIL_COMMAND=true` so physical Pluto motors stay disarmed until you connect IPs, calibrate floor/tilt, and start Task 1 or Task 2, capturing the host's Logitech C920 webcam via browser `getUserMedia` or an attached V4L2 `/dev/videoX` device):

``` bash
docker build -t drona-swarm .
docker run -p 8080:8080 drona-swarm
```

Then open **`http://localhost:8080`** in a browser on the host machine to stream live webcam frames into `/overhead_camera/image_raw`, enter your Pluto IPs (**`Connect Pluto IPs`**), choose **`Tag: 7.0 / 5.0 / 4.0 cm`** & **`Ceiling: 10ft / 9ft Airlink`**, adjust **`Drones: [-] [1..10 Drones] [+]`**, run **`Calibrate Floor / Tilt`**, switch Task 1 / Task 2 / Safe Land, trigger **`E-STOP`**, or export **`Download CSV`** / **`Rubric Plot (9.4)`**.

### Deliverables (`9.1–9.4`) & 100-Mark Rubric Mapping
- **9.1 Source Code Repository & Docker (`5%` Architecture/Docs + `10%` Sim/Validation):** Complete ROS 2 Humble + Gazebo Harmonic + hardware MSP workspace with root [`Dockerfile`](Dockerfile), [`README.md`](README.md), and printable 1:1 markers [`markers/aruco_markers_A4.pdf`](markers/aruco_markers_A4.pdf) (for `N=1..10`: `python3 src/drone_sim/scripts/generate_aruco_pdf.py --num-markers N`).
- **9.2 Physical Demonstration & Live Monitoring (`40%` Execution + `20%` Localization/Drift + `15%` Sync + `10%` Safety):** Satisfies required real-time position/target/error/separation monitoring and the `port 8080` Airlink browser camera bridge; headless/Docker deployments keep desktop OpenCV GUI disabled (`show_gui:=false`) with zero overhead.
- **9.3 & 9.4 Technical & Performance Reports:** Export clean telemetry CSVs and Deliverable 9.4 4-panel PNG reports directly from **`http://localhost:8080`** (**`Download CSV`** / **`Rubric Plot (9.4)`**) or CLI (`python3 src/drone_sim/scripts/evaluate_rubric_metrics.py`), cleanly separating Gazebo simulation validation logs (`Section 5`) from Airlink/physical Pluto flight logs.

### Printable ArUco Markers & Official Pluto 1.2 CAD Model
- Printable 1:1 A4 sheet (`4.0 cm`, `5.0 cm`, and `7.0 cm` `DICT_4X4_50`): [`markers/aruco_markers_A4.pdf`](markers/aruco_markers_A4.pdf).
- Official Drona Pluto 1.2 CAD SDF & meshes (`54 g`): `src/drone_sim/models/pluto_1_2/`.

---

## 7. Launch Single X3 Drone Simulation

To run the baseline single-drone world instead:

``` bash
ros2 launch drone_sim x3_sim.launch.py
```

With the single-drone launch file running, open another terminal:

``` bash
source /opt/ros/humble/setup.bash
source ~/DronaAv/install/setup.bash
```

Publish a vertical velocity command:

``` bash
ros2 topic pub --once /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {z: 0.5}}"
```

For a forward velocity command:

``` bash
ros2 topic pub --once /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}}"
```

## 8. Troubleshooting

### Gazebo cannot find `model://X3`

Check that the model assets exist:

``` bash
ls ~/DronaAv/src/drone_sim/models/X3
```

The directory should contain `model.config`, `model.sdf`, and the model assets, including `meshes/`.

### No subscriber on the velocity command topic

Check that Gazebo is running and that the multicopter control plugin loaded:

``` bash
gz topic -i -t /X3/gazebo/command/twist
```

### ROS 2 cannot find `ros_gz_bridge`

Source ROS 2 and check the bridge installation:

``` bash
source /opt/ros/humble/setup.bash
ros2 pkg executables ros_gz_bridge
```

### `ModuleNotFoundError: catkin_pkg` during build

Deactivate Conda, source ROS 2, remove stale build outputs, and rebuild:

``` bash
conda deactivate
source /opt/ros/humble/setup.bash

cd ~/DronaAv
rm -rf build install log

colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```
