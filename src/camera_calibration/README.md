# `camera_calibration`

ChArUco calibration, real V4L2 camera-control save/restore, and real-world trajectory error logging for the ceiling-mounted localization camera.

The calibration algorithm is the tested standalone calibration flow (RMS ≈ 0.22 px on the real camera), packaged as a ROS 2 node. It is not a new calibration implementation.

## Package structure

```text
DronaAv/
├── config/
│   ├── camera_calibration.npz           # generated calibration (read by localization)
│   ├── camera_settings.yaml             # saved V4L2 controls
│   └── camera_calibration_log.csv       # generated per-view log
└── src/camera_calibration/
    ├── launch/camera_calibration.launch.py
    ├── calibrate_charuco.py             # standalone wrapper
    ├── camera_calibration/
    │   ├── calibrate_charuco.py         # ROS 2 calibration node + algorithm
    │   ├── paths.py                     # workspace-aware config/output paths
    │   ├── trajectory_error_logger.py   # commanded vs measured xyz logger
    │   ├── v4l2_settings.py             # save/restore real camera controls
    │   └── __init__.py
    ├── package.xml
    ├── setup.py
    └── README.md
```

All calibration files live in the workspace-level `config/` folder. The launch
file and nodes resolve these paths against the workspace root, so they work from
any current directory (including `ros2 launch` started outside `~/DronaAv`).
Set `DRONAAV_ROOT=/path/to/DronaAv` if the workspace lives somewhere unusual.
Explicit absolute paths (for example a Docker calibration volume) are always
used unchanged.

## Dependencies

- ROS 2 Jazzy (`rclpy`, `nav_msgs`, `std_msgs`)
- `numpy`, `pyyaml`
- OpenCV with ChArUco support (`opencv-contrib-python >= 4.7` recommended)
- Optional: `qv4l2` for live control tuning, `v4l2-ctl` (`v4l-utils`) for save/restore

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select camera_calibration
source install/setup.bash
```

## Quick start

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch camera_calibration camera_calibration.launch.py
```

This starts `calibrate_charuco` and, after a short delay, opens:

```bash
qv4l2 -d /dev/video2
```

**Do not press Start capture (`Ctrl+V`) in qv4l2.** The calibration node already owns the video stream; use qv4l2 only for the control panel. Closing qv4l2 does not stop calibration.

Without the GUI:

```bash
ros2 launch camera_calibration camera_calibration.launch.py enable_camera_gui:=false
```

Direct node launch:

```bash
ros2 run camera_calibration calibrate_charuco --ros-args -p camera_index:=2
```

## Launch arguments and parameters

| Argument / parameter | Default | Meaning |
|---|---|---|
| `camera_index` | `2` | OpenCV camera index (`/dev/video2` is usually index `2`) |
| `camera_device` | `/dev/video2` | V4L2 device used for settings restore and qv4l2 |
| `backend` | `v4l2` | OpenCV capture backend |
| `image_format` | `MJPG` | Requested pixel format (`MJPG` or `YUYV`) |
| `width`, `height` | `1280`, `720` | Capture resolution; must match localization |
| `fps` | `30` | Requested frame rate |
| `squares_x`, `squares_y` | `5`, `7` | ChArUco squares across/down |
| `square_len` | `0.040` | Printed checker square side, metres |
| `marker_len` | `0.030` | Printed ArUco marker side, metres |
| `min_views` | `25` | Recommended capture count |
| `output` | `<workspace>/config/camera_calibration.npz` | Calibration output (absolute workspace path) |
| `log_file` | `<workspace>/config/camera_calibration_log.csv` | Per-view log (absolute workspace path) |
| `camera_settings_file` | `<workspace>/config/camera_settings.yaml` | Saved V4L2 controls (absolute workspace path) |
| `restore_camera_settings` | `true` | Apply saved controls once at startup |
| `save_camera_settings_on_finish` | `false` | Save controls on `q`/Ctrl+C |
| `detect_scale` | `1.0` | Optional detection downsample factor |
| `gamma` | `1.0` | Fallback gamma when detection fails |
| `clahe` | `false` | Fallback CLAHE when detection fails |
| `enable_camera_gui` | `true` | Open qv4l2 alongside calibration |

If your printed board differs, measure it and override `squares_x`, `squares_y`, `square_len`, and `marker_len`:

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  camera_index:=2 camera_device:=/dev/video2 \
  width:=1280 height:=720 fps:=30 image_format:=MJPG \
  squares_x:=5 squares_y:=7 square_len:=0.040 marker_len:=0.030 \
  min_views:=25 output:=config/camera_calibration.npz \
  camera_settings_file:=config/camera_settings.yaml
```

## Calibration walkthrough

1. Keep the printed board rigid and flat.
2. Hold it with the printed side facing the ceiling camera.
3. Capture **25+** views covering all 12 coverage-grid cells.
4. Use gentle ±30–45° tilts; avoid extreme foreshortening.
5. Press `q` to prune outliers, recalibrate, and save.

| Key | Action |
|---|---|
| `c` | Capture the current view |
| `u` | Undo the last capture |
| `q` | Finish: prune, calibrate, and save |
| `Esc` | Abort without writing a file |

### If the window does not receive key presses

Sometimes clicking another window (for example qv4l2) takes focus away from the OpenCV window, so `c`/`q` stop working. Run one of these from the workspace root (`~/DronaAv`); the triggers no longer depend on where the node was launched:

| Goal | Command |
|---|---|
| Finish and save | `touch calib_save_now` |
| Discard all captures | `touch calib_abort_now` |
| Save the current camera controls | `touch calib_save_camera_settings_now` |

`touch` only creates an empty marker file. The node sees it, deletes it, and performs the action. There is no daemon or background service to manage.

## Save and restore camera controls

The code reads and writes the real camera controls through `v4l2-ctl`; it does not invent values. Use either method below.

**Method 1 — save from the command line (works at any time):**

1. Tune brightness, contrast, sharpness, exposure, gain, etc. in qv4l2.
2. Save the current values:

   ```bash
   ros2 run camera_calibration v4l2_camera_settings --save \
     --device /dev/video2 --output config/camera_settings.yaml
   ```

**Method 2 — save while calibration is running (from the workspace root):**

```bash
touch calib_save_camera_settings_now
```

Both methods write the same `config/camera_settings.yaml`. On later launches, `camera_calibration` and `pluto_localization` apply those values **once**, before streaming starts. They are not continuously rewritten.

```bash
# Restore once
ros2 run camera_calibration v4l2_camera_settings --restore \
  --device /dev/video2 --output config/camera_settings.yaml

# Inspect the current hardware values
ros2 run camera_calibration v4l2_camera_settings --show --device /dev/video2
```

Disable restoration with `restore_camera_settings:=false`.

## Outputs and expected result

```text
config/camera_calibration.npz
config/camera_calibration_log.csv
config/camera_calibration_log.csv.summary.txt
```

The NPZ contains `camera_matrix`, `dist_coeffs`, `image_size`, and `rms`. `pluto_localization` reads it directly and uses `image_size` when present.

Healthy targets:

| Metric | Target |
|---|---:|
| RMS | < 0.5 px |
| `fx/fy` | ≈ 1.00 |
| Principal point | near image centre |
| Coverage | ~100% |
| Tilt diversity | several views above 20° |

Warnings do not block saving. Inspect the summary; a large `k2` warning is not automatically fatal when RMS is low and `fx/fy` is near 1. Bad signs are RMS above a few pixels, `fx/fy` far from 1, or a principal point far from centre.

Preserve a known-good calibration before experimenting:

```bash
cp config/camera_calibration.npz config/camera_calibration_good_$(date +%s).npz
```

## Real xyz trajectory error logger

Start this alongside localization and the trajectory controller:

```bash
ros2 run camera_calibration trajectory_error_logger --ros-args \
  -p drone_id:=1 \
  -p output:=~/trajectory_error_log.csv
```

Fly waypoints and hold each for at least ~2.1 s. The logger waits 0.6 s for settling, averages 1.5 s of samples, then writes:

```text
~/trajectory_error_log.csv
~/trajectory_error_log.raw.csv
~/trajectory_error_log.csv.summary.txt
```

Reference = `/dN_trajectory_setpoint`; measured = `/dN_odom`. A systematic Z bias points to board scale/tilt diversity; X/Y bias to board origin/principal point; distance-growing error to focal length.

## Debugging

```bash
# Confirm the camera is visible and not busy
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video2 --list-ctrls

# Confirm the calibration node is running
ros2 node list | grep calibrate_charuco

# Direct run with a non-default camera
ros2 run camera_calibration calibrate_charuco --ros-args \
  -p camera_index:=1 -p camera_device:=/dev/video1
```

Troubleshooting:

- **Camera opens but no frames:** check the OpenCV index/device mapping. `camera_index` and `camera_device` must refer to the same physical camera.
- **Marker detection fails:** verify the printed board matches `squares_x`, `squares_y`, `square_len`, and `marker_len`; keep the board flat and well lit.
- **Calibration RMS high:** add sharp views, fill the corners, and include more tilted views.
- **Z error in localization:** board square size or weak tilt diversity is the first suspect.
- **qv4l2 steals the stream:** do not use Start capture; use the control panel only.
- **Application cannot open camera:** another process owns `/dev/videoN`; stop it before calibration.
- **`config/` missing or files written to the wrong place:** relative paths are anchored to the workspace root automatically; set `DRONAAV_ROOT=/path/to/DronaAv` if auto-detection fails, or pass absolute paths for `output`, `log_file`, and `camera_settings_file`.

## Related documentation

- [Camera calibration deep dive and xyz error check](../../docs/camera_calibration.md)
- [pluto_localization](../pluto_localization/README.md)
- [Root quick start](../../README.md)
