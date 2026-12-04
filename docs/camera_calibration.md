# Camera calibration and real xyz error check

This document covers the calibration model, expected results, and real-world
xyz error validation for the ceiling-mounted `/dev/video2` camera.

For the quick command reference, launch arguments, and troubleshooting table,
use the package README: [`src/camera_calibration/README.md`](../src/camera_calibration/README.md).

## Source of truth

The ROS2 calibration node uses the algorithm from the tested standalone
calibration flow, which achieved `RMS = 0.222 px` on the real camera.
The node does not invent a new calibration algorithm.

Key properties preserved:

- OpenCV 4.11 `CharucoBoard` + `CharucoDetector`, legacy ChArUco pattern.
- Constrained lens model: `k3` fixed to zero and tangential distortion disabled.
- Duplicate view rejection.
- Live 4×3 coverage grid and detected-corner visualization.
- Per-view reprojection error reporting.
- One outlier-pruning pass followed by recalibration.
- Board tilt-diversity analysis.
- Warn-only sanity checks; warnings do not block saving.
- `c` capture, `u` undo, `q` save+calibrate, `ESC` abort.

## Defaults

| Setting | Value |
|---|---|
| Camera | `/dev/video2`, OpenCV index `2`, V4L2 backend |
| Stream | MJPG, 1280×720, 30 fps |
| Board | 5×7 squares, `DICT_4X4_50`, legacy pattern |
| Printed sizes | 40 mm checker squares, 30 mm ArUco markers |
| Output | `<workspace>/config/camera_calibration.npz` |

Relative calibration/settings/output paths are anchored to the workspace root, so
the commands below work from any current directory. Set `DRONAAV_ROOT` if the
workspace is not auto-detected.

The NPZ contains:

```text
camera_matrix   # 3x3
dist_coeffs     # 1x5
image_size      # [width, height]
rms             # overall reprojection error
```

`pluto_localization` reads this file directly and uses `image_size` when
present, so the intrinsics always match the frames being processed.


## Detect Available Camera Ports

Before launching camera calibration, identify the connected camera and its available video device ports.

**1. Install V4L2 utilities (if not already installed):**

```bash
sudo apt update
sudo apt install v4l-utils
```

**2. List all connected video devices:**

```bash
v4l2-ctl --list-devices
```

Example output:

```text
USB Camera:
    /dev/video0
    /dev/video1

Logitech Webcam:
    /dev/video2
    /dev/video3
```

**3. Inspect the available camera controls and formats:**

```bash
v4l2-ctl -d /dev/video2 --all
```

To check supported resolutions and pixel formats:

```bash
v4l2-ctl -d /dev/video2 --list-formats-ext
```

**4. Select the appropriate camera device.**

Update `camera_index` and `camera_device` in the launch command according to the detected camera.

For example, if the overhead camera is available at `/dev/video2`:

```bash
camera_index:=2 camera_device:=/dev/video2
```

**Note:** A single physical USB camera may expose multiple `/dev/videoX` devices. Verify the correct capture device before proceeding with calibration.

## Launch calibration

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch camera_calibration camera_calibration.launch.py
```

This starts the calibration node and, after a short delay:

```bash
qv4l2 -d /dev/video2
```

**Important:** qv4l2 is opened only for its control panel. Do **not** press
Start capture (`Ctrl+V`) in qv4l2; the calibration node already owns the video
stream. Closing qv4l2 does not stop calibration.

Without the GUI:

```bash
ros2 launch camera_calibration camera_calibration.launch.py enable_camera_gui:=false
```

Direct node launch:

```bash
ros2 run camera_calibration calibrate_charuco --ros-args -p camera_index:=2
```

Useful overrides:

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  camera_index:=2 camera_device:=/dev/video2 backend:=v4l2 \
  width:=1280 height:=720 fps:=30 image_format:=MJPG \
  squares_x:=5 squares_y:=7 square_len:=0.040 marker_len:=0.030 \
  min_views:=25 output:=config/camera_calibration.npz \
  camera_settings_file:=config/camera_settings.yaml
```

Measure the printed board with a ruler. If printer scaling makes the squares
different from 40 mm, pass the real value with `square_len:=<metres>`.

## Save and restore real hardware settings

The calibration code never invents hardware values. It reads/writes the actual
V4L2 controls with `v4l2-ctl`.

While calibration is running, tune brightness, contrast, sharpness, exposure,
gain, etc. in qv4l2, then run this from the workspace root (`~/DronaAv`) so the
node sees the trigger file:

```bash
touch calib_save_camera_settings_now
```

The node reads the current camera controls and writes them to:

```text
config/camera_settings.yaml
```

On every later launch, those values are applied **once** before streaming. They
are not rewritten while you are tuning. Both `camera_calibration` and
`pluto_localization` do this by default.

Disable restoration with:

```bash
ros2 launch camera_calibration camera_calibration.launch.py restore_camera_settings:=false
ros2 launch pluto_localization aruco_localization.launch.py restore_camera_settings:=false
```

Standalone utility:

```bash
# Save current real camera controls
ros2 run camera_calibration v4l2_camera_settings --save \
  --device /dev/video2 --output config/camera_settings.yaml

# Restore them once
ros2 run camera_calibration v4l2_camera_settings --restore \
  --device /dev/video2 --output config/camera_settings.yaml

# Show current values
ros2 run camera_calibration v4l2_camera_settings --show --device /dev/video2
```

## Calibration procedure

1. Keep the board rigid and flat. Glue it to foam/cardboard if possible.
2. Hold it with the printed side facing the ceiling camera lens.
3. Capture **25+** views.
4. Fill all 12 coverage-grid cells: centre, edges and corners of the image.
5. Vary distance and use gentle tilts. Some 20–30° tilted views help constrain
   focal length and therefore Z scale.
6. Press `q` to calibrate.

If the OpenCV window does not have keyboard focus:

```bash
touch calib_save_now          # finish and calibrate
touch calib_abort_now         # discard captures
```

## Interpreting the result

A healthy result looks like the latest saved calibration:

```text
RMS reprojection error: 0.2795 px
Per-view error: mean 0.13, max 0.86 px
fx/fy = 1437.8 / 1441.8 = 0.9972
image size: 1280x720
views used: 47
board tilt: median 14.1 deg, 12 views > 20 deg
dist_coeffs: [0.2630, -0.8122, 0, 0, 0]
```

This result has no sanity warnings: low RMS, near-square pixels, reasonable
distortion and good tilt diversity.

Targets:

| Metric | Target |
|---|---:|
| RMS | < 0.5 px |
| `fx/fy` | ≈ 1.00 |
| Principal point | near image centre |
| Coverage | ~100% |
| Tilt diversity | several views above 20° |

A large `k2` warning is not automatically fatal when RMS is low and `fx/fy` is
near 1: with `k3 = 0` and zero tangential terms, `k2` absorbs radial distortion
over the limited normalized radius of this camera.

Bad signs: RMS above a few pixels, `fx/fy` far from 1, principal point far from
centre, extreme distortion together with high RMS, or nearly all views > 60°
tilt.

## Outputs

After `q` you get:

```text
config/camera_calibration.npz
config/camera_calibration_log.csv
config/camera_calibration_log.csv.summary.txt
```

`config/camera_calibration_log.csv` contains one row per view with reprojection error
and recovered board pose. The summary includes RMS, axis errors and tilt.

Preserve a known-good file before experimenting:

```bash
cp config/camera_calibration.npz config/camera_calibration_good_$(date +%s).npz
```

## Localization

```bash
ros2 launch pluto_localization aruco_localization.launch.py drone_id:=1
```

It uses `camera_matrix`, `dist_coeffs` and `image_size` from the NPZ. Re-run
floor calibration in the localization window (press `P` at 6+ spread-out spots)
before trusting published `/dN_odom`.

## Real xyz error check

Start the logger alongside localization and the trajectory controller:

```bash
ros2 run camera_calibration trajectory_error_logger --ros-args \
  -p drone_id:=1 \
  -p output:=~/trajectory_error_log.csv
```

Fly waypoints and hold each one for at least ~2.1 s. The logger waits 0.6 s for
settling and averages 1.5 s of samples, then writes:

```text
~/trajectory_error_log.csv
~/trajectory_error_log.raw.csv
~/trajectory_error_log.csv.summary.txt
```

Reference = `/d1_trajectory_setpoint` (commanded position).
Measured = `/d1_odom` (camera estimate).

Interpretation:

- systematic Z bias: board square size / scale or weak tilt diversity;
- X/Y bias: board origin or principal point;
- error growing with distance: focal length.

## Files in the package

```text
src/camera_calibration/
├── README.md
├── launch/camera_calibration.launch.py
├── calibrate_charuco.py                 # standalone wrapper
└── camera_calibration/
    ├── calibrate_charuco.py             # ROS2 node + algorithm
    ├── trajectory_error_logger.py       # real trajectory xyz error logger
    ├── v4l2_settings.py                 # save/restore real camera controls
    └── __init__.py
```
