# `pluto_localization`

Overhead-camera ArUco localization for Pluto drones. It tracks the marker on the drone (`DICT_4X4_50`), runs a 6-state Constant-Velocity Kalman Filter (`[x, y, z, vx, vy, vz]`) with Kalman-predicted ROI cropping (`360×360` fallback to full frame), converts the pose into a floor-aligned world frame (`+Z` up, `+X` aligned to Magnetic North via `north_angle_deg`), and publishes `/dN_odom` for [`pluto_trajectory_controller`](../pluto_trajectory_controller/README.md).

```text
 overhead camera ──> [pluto_localization] ──> /dN_odom ─────────┐
                          ▲   │                                  ▼
 /dN_trajectory_setpoint ─┤   └──> /dN_arm            [pluto_trajectory_controller]
 /dN_trajectory_path ─────┤                                      │
 /dN_armed ───────────────┘                                      ▼
 (HUD / trajectory overlay)                           /dN_drone_command ──> plutonode ──> drone
```

---

## Package Structure

```text
src/pluto_localization/
├── launch/
│   └── aruco_localization.launch.py
├── pluto_localization/
│   ├── __init__.py
│   ├── aruco_localization_node.py   # Main ArUco + KF + ROI tracker & OpenCV HUD
│   └── calibrate_camera.py          # Legacy checkerboard helper (prefer camera_calibration pkg)
├── package.xml
├── setup.py
└── README.md
```

---

## Interfaces (`drone_id = N`, default `1`)

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/dN_odom` | `nav_msgs/msg/Odometry` | publishes | World position in **m**, KF linear velocity in **m/s** (`frame_id: world`). Published only on real detections once the floor is calibrated and a single matching marker is seen. Orientation is identity. |
| `/dN_arm` | `std_msgs/msg/Bool` | publishes | Key commands from camera window: `A` = arm, `K` / `Space` = disarm. |
| `/dN_trajectory_setpoint` | `nav_msgs/msg/Odometry` | subscribes | Drawn as green target trail on the camera view. |
| `/dN_trajectory_path` | `nav_msgs/msg/Path` | subscribes | Drawn as amber planned-path preview on the camera view. |
| `/dN_armed` | `std_msgs/msg/Bool` | subscribes | Clears trails on fresh arm and updates the HUD armed indicator. |

---

## Parameters

| Parameter | Default | Notes |
|---|---|---|
| `drone_id` | `1` | Namespaces `/d<ID>_*` topics. |
| `marker_id` | `-1` | ArUco ID on the drone (`-1` = accept only if a single marker is in view). |
| `marker_size_cm` | `8.5` | Outer black square side length in **cm**. |
| `camera_index` | `2` | OpenCV camera index (`/dev/video<N>`). |
| `frame_width`, `frame_height` | `1280`, `720` | Fallback resolution if the calibration `.npz` has no `image_size`. |
| `fps`, `image_format` | `30`, `MJPG` | `MJPG` is configured before `width`/`height` so Linux V4L2 keeps 30 FPS. |
| `use_calibration_resolution` | `true` | Override `frame_width`/`frame_height` with `image_size` stored in the NPZ. |
| `calibration_file` | `camera_calibration.npz` | Calibration NPZ (`camera_matrix`, `dist_coeffs`, optional `image_size`). Relative paths resolve from the working directory (`cd ~/DronaAv`). |
| `camera_device` | `/dev/video1` | V4L2 device node whose saved hardware controls are restored. |
| `camera_settings_file` | `camera_settings.yaml` | Tuned V4L2 controls (exposure, gain, focus, etc.) from `camera_calibration`. |
| `restore_camera_settings` | `true` | Applies `camera_settings_file` once at startup (`false` leaves V4L2 as-is). |
| `north_angle_deg` | `0.0` | Angle of Magnetic North measured **CCW from floor `+X`** (deg, viewed from above). Align `+X` to Magnetic North or set this offset. |
| `roi_size_px` | `360` | Crops detection to a `360×360` px box around the Kalman-predicted marker (`<= 0` disables ROI; automatically falls back to full frame on a miss). |
| `detect_scale` | `1.0` | Optional downsample factor for detection (`0.75`/`0.5` only if needed). |
| `display_scale` | `0.5` | Preview window scale when not fullscreen (`F` toggles fullscreen). |
| `corner_refine` | `'apriltag'` | `'apriltag'` (line-fit, best Z stability; active when `detect_scale == 1.0`) or `'subpix'`. |

---

## Tracking, Filtering & HUD

- **Constant-Velocity Kalman Filter (`Track`):** 6 states `[px, py, pz, vx, vy, vz]` in camera frame (`KF_ACCEL_STD_CMS = 450.0`, `KF_MEAS_XY_CM = 0.5`, `KF_MEAS_Z_CM = 2.0`). Avoids trailing regression lag while smoothing Z depth jitter. Resets after `> LOST_TIMEOUT_S` (`0.5 s`) or step jumps `> JUMP_RESET_CM` (`30.0 cm`); single-frame outliers `> MAX_JUMP_CM` (`45.0 cm`) or `reproj > 3.0 px` are skipped.
- **No blind coasting:** `/dN_odom` publishes **only** when the tag is actually detected, keeping `odom_age` honest for the controller's sensor-loss failsafe.
- **Window hotkeys:**
  - `P`: add floor calibration point (`30` stationary samples). Origin `(0, 0, 0)` is the **first** point (`z = 0`).
  - `U` / `X`: undo last floor point / clear floor calibration.
  - `R`: reset marker Kalman filters.
  - `F`: toggle fullscreen.
  - `A`: arm (`/dN_arm = True`, refused unless floor is calibrated and `/dN_odom` is fresh within `0.15 s`).
  - `K` or `Space`: disarm (`/dN_arm = False`).
  - `Q`: quit camera window (does **not** disarm; stopping `/dN_odom` triggers controller sensor-loss guard).

---

## Full Procedure to Set Up & Run Tests on Another PC

### 1. Clone, checkout, and install dependencies
```bash
git clone https://github.com/robotics-iitrpr/DronaAv.git ~/DronaAv
cd ~/DronaAv
git checkout controller_node

# OpenCV >= 4.7 with aruco is required (Ubuntu 24.04 apt python3-opencv is too old)
pip install "opencv-contrib-python>=4.7" numpy pyyaml
```

*(If running your own local camera calibration and you don't want Git to overwrite or commit your `camera_calibration.npz`: `git update-index --skip-worktree camera_calibration.npz`.)*

### 2. Build the workspace
```bash
cd ~/DronaAv
source /opt/ros/<ros_distro>/setup.bash
colcon build --packages-up-to plutodrone plutoserver pluto_localization pluto_trajectory_controller
source install/setup.bash
```

### 3. Camera calibration & V4L2 device check (once per camera / rig)
1. Find the right camera index and device path (`ls /dev/video*` or `v4l2-ctl --list-devices`).
2. Verify `camera_calibration.npz` and `camera_settings.yaml` match this PC's camera resolution/mount (see [`docs/camera_calibration.md`](../../docs/camera_calibration.md) or run `ros2 launch camera_calibration camera_calibration.launch.py` if recalibrating).
3. Minimize exposure / verify good lighting so `Reproj` in the telemetry sidebar stays well under `3.0 px` and `Process` / `PUB` stay near `25–30 Hz`.

### 4. Multi-PC networking (only if localization & controller run on separate PCs)
Running localization, bridge, and controller on the **same PC** is recommended (zero Wi-Fi DDS latency). If split across two laptops:
- Put both laptops on the same LAN/Wi-Fi and set the **same** `ROS_DOMAIN_ID` in every terminal before launching:
  ```bash
  export ROS_DOMAIN_ID=42
  ```
- Sync clocks (`chrony` / NTP) so `odom_age` timestamps match across machines.

### 5. Pre-flight hardware & frame checklist
1. Connect the drone battery (`~4.15–4.20 V` full 1S charge; avoid flying below `3.75 V`) and connect the PC to the drone's Wi-Fi (`192.168.4.1` in AP mode, or its router IP).
2. Always run commands from `~/DronaAv` after `source install/setup.bash` so relative `camera_calibration.npz` and `camera_settings.yaml` paths resolve cleanly.
3. Make sure `keyHandling` is **not** running simultaneously with `pluto_trajectory_controller`.

### 6. Run a flight test (5 terminals, all in `cd ~/DronaAv && source install/setup.bash`)

- **Terminal 1 — Pluto hardware bridge:**
  ```bash
  ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.4.1
  ```
- **Terminal 2 — Pluto telemetry server (publishes `/d1_sensor_data`):**
  ```bash
  ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
  ```
- **Terminal 3 — Overhead ArUco localization:**
  ```bash
  ros2 launch pluto_localization aruco_localization.launch.py \
    drone_id:=1 marker_id:=0 camera_index:=2 camera_device:=/dev/video2 north_angle_deg:=0.0
  ```
  - Calibrate the floor: place the drone flat at your home origin and press `P`, then move it to 4–6 points spanning the flight area and press `P` at each spot. Verify `Floor OK (fit RMS < 0.5 cm)`, `/d1_odom: PUB ~20-30 Hz`, and `Reproj < 2.0 px`.
  - Confirm axes: point the drone nose toward Magnetic North (`yaw ≈ 0°` in `ros2 topic echo /d1_sensor_data --field yaw`) and verify on the tag overlay that **red (`+X`)** points North and moving forward/left/up makes `/d1_odom` `x`/`y`/`z` increase.
- **Terminal 4 — Controller + test planner** (pick one):
  ```bash
  # Hover test (climbs to z_hover and holds)
  ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40

  # Step test along +X
  # ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.40

  # Circular 3D wave trajectory
  # ros2 launch pluto_trajectory_controller circular_wave.launch.py drone_id:=1 radius:=0.45 z_center:=0.80 wave_amp:=0.10
  ```
- **Terminal 5 — Flight CSV logger (recommended on every test):**
  ```bash
  python3 hover_logger.py --drone 1 --out test_flight.csv
  ```

### 7. Arm, fly, disarm, and analyze
1. Press `A` in the `ArUco localization` window (or run `ros2 service call /d1_arm std_srvs/srv/SetBool "{data: true}"`) to arm and start the planner.
2. Press `K` or `Space` (or `ros2 service call /d1_arm std_srvs/srv/SetBool "{data: false}"`) to disarm / emergency cut.
3. Stop `hover_logger.py` with `Ctrl+C`, then inspect the flight log:
   ```bash
   python3 analyze_hover.py test_flight.csv --skip-after-arm 2.0
   ```
   *(Pass `--no-plot` on headless terminals, or `--start T0 --end T1` to isolate a single run.)*
