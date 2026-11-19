# Multi-Drone Swarm Simulation & Airlink Docker Stack (ROS 2 Humble + Gazebo Harmonic)

A unified ROS 2 Humble + Gazebo Harmonic + Docker workspace implementing **Task 1 (Line Formation with Vertical Rope Wave)** and **Task 2 (Circular Formation with Synchronized Rotating Wave)** with a **Single-Mount `56 cm` Central Ceiling T-Bar 3-Camera ArUco Stereo Rig (`7.0 cm` Pluto-scale tags)** (plus automatic 1-camera upright IPPE/PnP fallback for single-webcam Airlink sandboxes), **scalable architecture from `N = 1` to `N = 10` drones** ($O(K^3)$ Hungarian non-crossing station assignment + auto-discovery + pre-flight trajectory/collision validation), **3-layer collision safety** (Pluto-scale `0.165 m` hull, altitude convergence lanes, and 2-stage predictive CBF + right-hand vortex swirl), vision-loss watchdog, **clean post-landing motor disarm** (`[1500, 1500, 1000, 1500]` + `/drone_{i}/enable`), nonlinear 3D thrust-vectoring MagisV2 `[1000..2000]` RC output, a `port 8080` browser `getUserMedia` webcam bridge, and printable 1:1 A4 ArUco markers.

## 1. Workspace structure

``` text
DronaAv/
├── Dockerfile                                    # Airlink Docker container (ROS 2 Humble + 1-cam Web HUD on port 8080)
├── markers/
│   └── aruco_markers_A4.pdf                      # Printable 1:1 A4 sheet (4cm, 5cm, 7cm DICT_4X4_50 IDs 0..3)
└── src/
    └── drone_sim/
        ├── launch/
        │   ├── swarm_wave_sim.launch.py          # Scalable swarm launch (num_drones=1..10, single-mount T-bar / 1-cam)
        │   └── x3_sim.launch.py                  # Single X3 drone launch
        ├── scripts/
        │   ├── generate_swarm_world.py           # Generates N=1..10 Pluto 1.2 SDF worlds with Single-Mount T-Bar rig
        │   ├── aruco_vision_localizer.py         # 3-cam T-bar stereo / 1-cam IPPE ArUco localization, HUD & CSV logger
        │   ├── virtual_structure_generator.py    # O(K^3) Hungarian Task 1/2/Land planner, auto-discovery & pre-flight check
        │   ├── pluto_drift_controller.py         # PID+FF, stationary-XY anti-jiggle, predictive CBF, auto-disarm, MagisV2 RC
        │   ├── pluto_to_gazebo_adapter.py        # Pluto (Roll/Pitch/Throttle/Yaw) -> Gazebo Twist adapter
        │   ├── web_camera_hud_server.py          # Port 8080 HTTP server (browser getUserMedia webcam -> ROS 2 + Web HUD)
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

After building and sourcing the workspace, launch the default **4-drone swarm stack** (**Task 1: Line Wave**):

``` bash
ros2 launch drone_sim swarm_wave_sim.launch.py
```

Or launch directly into **Task 2 (Circular Formation + Rotating Wave)**, scale up to **10 drones**, or switch to **pure 1-camera overhead mode**:

``` bash
ros2 launch drone_sim swarm_wave_sim.launch.py task_mode:=circle_wave
ros2 launch drone_sim swarm_wave_sim.launch.py num_drones:=8
ros2 launch drone_sim swarm_wave_sim.launch.py use_multi_cam:=false
```

### Key Architectural Capabilities:
1. **Single-Mount `56 cm` Ceiling T-Bar + 1-Camera Airlink Compatibility:**
   All 3 downward cameras (`overhead_camera` at `0, 0, 3.048`, `side_camera_east/west` at `±0.28, 0, 3.048`, `pitch = pi/2`) mount on **one central ceiling bracket** (`ceiling_tbar_mount`), requiring only 1 overhead mounting point while providing zero-foreshortening multi-view corner triangulation (`~3.0 cm` mean 3D accuracy). Setting `use_multi_cam:=false` uses solely the center webcam with upright-regularized `SOLVEPNP_IPPE_SQUARE`.
2. **Scalable Software Pipeline (`N = 1..10` Drones):**
   - [`generate_swarm_world.py`](src/drone_sim/scripts/generate_swarm_world.py) automatically generates valid $N$-drone SDF arenas when `num_drones != 4`.
   - [`virtual_structure_generator.py`](src/drone_sim/scripts/virtual_structure_generator.py) uses an exact $O(K^3)$ Hungarian solver (`solve_hungarian`), auto-discovers active drones ($K \in [1..N]$ within `1.5 s` sim time), scales line spacing / circle radii / CBF separation shells within the `3 m × 3 m` arena, runs pre-flight bounds/separation/speed checks (`[PRE-FLIGHT VALIDATION PASSED]`), holds stationary XY targets (`line_travel_amp = 0.0`) with continuous RTF-interpolated sim-time setpoints, and auto-scales HUD telemetry cards (`N = 1..10`).
3. **Clean Post-Landing Motor Disarm:**
   Upon completing a safe vertical landing (`z = 0.03 m`), [`pluto_drift_controller.py`](src/drone_sim/scripts/pluto_drift_controller.py) cuts MagisV2 throttle to **`[1500, 1500, 1000, 1500]`**, disables `/drone_{i}/enable`, and suppresses residual `Twist` trim output so `2–3 cm` resting errors never cause post-landing throttle/attitude hunting.
4. **Drona Swarm Monitor HUD, Port `8080` Web Dashboard & 5 Hz CSV Logger:**
   Displays live ArUco tracking vs desired targets, `CAM-W`/`CAM-E` stereo PiP previews, `Min Sep: X.XX m`, side-elevation wave plot, MagisV2 RC telemetry (`[DISARMED]` badge when cut), and logs mission CSVs to `/tmp/drona_swarm_telemetry.csv` and `telemetry_logs/swarm_flight_log.csv`.

### GUI & Keyboard Controls (in Drona Swarm Monitor Window):
- **`TASK 1: LINE(1)`** or key **`1`** — Live-switch to Task 1 (stationary XY collinear $Y$-axis line + synchronized vertical rope wave).
- **`TASK 2: CIRCLE(2)`** or key **`2`** — Live-switch to Task 2 (equispaced circular orbit + vertical wave via Hungarian assignment + bell Z separation lanes).
- **`LAND(L)`** or key **`L`** — Execute smooth minimum-jerk safe landing to $z = 0.03\,\text{m}$ followed by automatic motor disarm.
- **`RESTART SIM (R)`** or key **`R`** (or Gazebo's `|<<` reset button) — Reset physics and replay from scattered ground positions.
- **`RANDOM SPAWN (N)`** or key **`N`** — Teleport all drones to new random scattered positions and replay.

---

## 5. Verified Benchmark Metrics (Headless Gazebo + ROS 2)

| Rubric / Scenario | Metric | Verified Measurement |
|---|---|---|
| **Task 1 (`line_wave`, 3-Cam Single-Mount T-Bar)** | Trajectory Target XY Drift (`max \|x\|`, `span(y)`) | `0.000 cm` (`X`), `0.000 cm` (`Y`) |
| **Task 1 (`line_wave`, Steady Wave `8,290` ticks)** | Horizontal GT Jitter (`std_X` / `std_Y` max) | `0.25 cm` (`X`), `1.20 cm` (`Y`) |
| **Task 1 (`line_wave`, Steady Wave)** | 3D Tracking Error (`pos_err_cm`) | `5.34 cm` mean (`5.57 cm` median, `9.07 cm` p95) |
| **Task 1 (`line_wave`, 3-Cam T-Bar)** | 3D ArUco Localization Error (`aruco_err_cm`) | `2.97 cm` mean (`2.89 cm` median, `5.07 cm` p95) |
| **Task 1 (`line_wave`)** | Min Inter-Drone 3D Separation | `0.7273 m` (`0` collisions) |
| **Task 2 (`circle_wave`, Live Switch)** | 3D Tracking / Localization / Min Sep | `6.60 cm` / `4.82 cm` / `1.0396 m` |
| **Adversarial 4-Drone Antipodal Diagonal Swap** | Min 3D Separation Across Center Crossing | `0.3469 m` (`0` collisions) |
| **Safe Landing & Auto-Disarm** | Final MagisV2 RC & Post-Land GT Velocity | `[1500, 1500, 1000, 1500]` (all 4), `0.00003 m/s`, `0.00000 rad/s` |
| **Pure 1-Camera Mode (`use_multi_cam:=false`)** | 3D Localization / Tracking Error (`14,988` samples) | `6.24 cm` mean (`4.82 cm` median) / `4.36 cm` mean tracking |
| **Scalability (`N = 1..10`):** | Hungarian (`N=10` solve) / `8`-Drone SDF / HUD | `0.120 ms` (`50/50` exact vs brute force at `N=6`), `N=1,4,8,10` OK |

---

## 6. Airlink Hardware / Docker Deployment (`port 8080` Webcam Bridge)

To build and run the containerized stack (capturing the host's Logitech C920 webcam via browser `getUserMedia` without needing `--device /dev/video0`, running in 1-camera mode `use_multi_cam:=false` with automatic active-drone discovery):

``` bash
docker build -t drona-swarm .
docker run -p 8080:8080 drona-swarm
```

Then open **`http://localhost:8080`** in a browser on the host machine and click **`Start Host Webcam (getUserMedia -> Container)`** to stream live frames into `/overhead_camera/image_raw` and control Task 1 / Task 2 / Safe Land from the web dashboard.

### Printable ArUco Markers & Official Pluto 1.2 CAD Model
- Printable 1:1 A4 sheet (`4.0 cm`, `5.0 cm`, and `7.0 cm` `DICT_4X4_50`): [`markers/aruco_markers_A4.pdf`](markers/aruco_markers_A4.pdf) (regeneratable for up to 10 markers via `python3 src/drone_sim/scripts/generate_aruco_pdf.py --num-markers N`).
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
