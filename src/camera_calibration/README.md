# camera_calibration

ChArUco calibration for the ceiling-mounted localization camera.  The
calibration algorithm is taken from the working standalone script
`calibrate_charuco(1).py` (RMS 0.222 px) and is not a new implementation.

## Defaults

| Setting | Default |
|---|---|
| Image source | ROS 2 topic `/camera/image_raw` |
| Expected image size | 1280×720 (actual received size is used) |
| Board | 5×7 squares, `DICT_4X4_50`, legacy ChArUco pattern |
| Printed sizes | 40 mm checker squares, 30 mm ArUco markers |
| OpenCV API | 4.11 `CharucoBoard` + `CharucoDetector` (4.6 fallback kept) |
| Controls | `c` capture, `u` undo, `q` save+calibrate, `ESC` abort |

The NPZ contains `camera_matrix`, `dist_coeffs`, `image_size` and `rms`.  It is
read directly by `pluto_localization`.

## Launch calibration + camera settings GUI

```bash
cd ~/DronaAv
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch camera_calibration camera_calibration.launch.py
```

This starts `calibrate_charuco` and, after a short delay, runs:

```bash
qv4l2 -d /dev/video1
```

**Do not press Start capture (Ctrl+V) in qv4l2.** The camera publisher owns the
video stream and calibration subscribes to `/camera/image_raw`; qv4l2 is used
only for its control panel. Closing qv4l2 does not stop calibration.

Without the GUI:

```bash
ros2 launch camera_calibration camera_calibration.launch.py enable_camera_gui:=false
```

Direct node launch:

```bash
ros2 run camera_calibration calibrate_charuco --ros-args \
  -p camera_topic:=/camera/image_raw
```

## Save / restore the real camera settings

Values are read with `v4l2-ctl --list-ctrls`; no arbitrary hardware values are
assigned by the calibration code.

While the GUI is open, tune brightness, contrast, sharpness, exposure, gain,
etc., then run this in the launch directory:

```bash
touch calib_save_camera_settings_now
```

The node writes the current values to `camera_settings.yaml`.  On every later
launch those values are applied **once**, before streaming starts.  They are
never written again while you are using qv4l2.

Standalone utility:

```bash
# Save what the camera actually reports right now
ros2 run camera_calibration v4l2_camera_settings --save \
  --device /dev/video1 --output camera_settings.yaml

# Restore it once
ros2 run camera_calibration v4l2_camera_settings --restore \
  --device /dev/video1 --output camera_settings.yaml

# Inspect current values
ros2 run camera_calibration v4l2_camera_settings --show --device /dev/video1
```

Set `restore_camera_settings:=false` to leave the hardware untouched.  Set
`save_camera_settings_on_finish:=true` only if you intentionally want `q` or
Ctrl+C to overwrite the YAML file.

## Useful launch arguments

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  camera_topic:=/camera/image_raw camera_device:=/dev/video1 \
  width:=1280 height:=720 \
  squares_x:=5 squares_y:=7 square_len:=0.040 marker_len:=0.030 \
  min_views:=25 output:=camera_calibration.npz \
  camera_settings_file:=camera_settings.yaml
```

Useful overrides if your printed board differs: `squares_x`, `squares_y`,
`square_len`, `marker_len`.  Measure the printed squares with a ruler; printer
scaling changes Z accuracy.

## Calibration procedure

1. Lay/glue the board flat and keep it rigid.
2. Under the ceiling camera, face the printed side toward the lens.
3. Capture 25+ views covering all 12 red coverage cells.
4. Use gentle ±30–45° tilts so focal length is observable, but avoid extreme
   foreshortening.
5. Press `q`.  The node prunes outliers, recalibrates and prints warnings.

Outputs: `camera_calibration.npz`, `camera_calibration_log.csv`,
`camera_calibration_log.csv.summary.txt`.  Warnings do not block saving; check
the summary (target RMS < 0.5 px, `fx/fy ≈ 1.00`).

## Localization

```bash
ros2 launch pluto_localization aruco_localization.launch.py drone_id:=1
```

The localization node reads the NPZ.  If `image_size` is present it uses that
resolution automatically (`use_calibration_resolution:=true`), so the intrinsics
always match the frames being processed.

## Real trajectory error logger

Run this while flying the drone through held waypoints:

```bash
ros2 run camera_calibration trajectory_error_logger --ros-args \
  -p drone_id:=1 -p output:=~/trajectory_error_log.csv
```

It compares `/d1_trajectory_setpoint` (commanded truth) with `/d1_odom`
(camera estimate) after a settling window.  Press Ctrl+C for the summary.

## Fallback triggers

If the OpenCV window does not have keyboard focus:

```bash
touch calib_save_now          # finish and calibrate
touch calib_abort_now         # discard captures
touch calib_save_camera_settings_now  # save current V4L2 controls
```
