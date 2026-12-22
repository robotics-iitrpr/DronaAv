# `pluto_localization`

Overhead-camera ArUco localization for Pluto drones. It detects the marker on the drone (`DICT_4X4_50`), runs a 6-state constant-velocity Kalman filter (`[x, y, z, vx, vy, vz]`), converts the pose into a floor-aligned world frame (`+Z` up, `+X` aligned to Magnetic North), and publishes `/dN_odom` for the trajectory controller.

```text
overhead camera ──> pluto_localization ──> /dN_odom ─────────────┐
                         ▲   │                                   ▼
/dN_trajectory_setpoint ─┤   └──> /dN_arm            pluto_trajectory_controller
/dN_trajectory_path ─────┤                                       │
/dN_armed ───────────────┘                                       ▼
                                                      /dN_drone_command
                                                        └──> plutodrone ──> drone
```

## Package structure

```text
src/pluto_localization/
├── launch/
│   └── aruco_localization.launch.py
├── pluto_localization/
│   ├── __init__.py
│   └── aruco_localization_node.py   # ArUco + Kalman filter + ROI tracker + HUD
├── resource/pluto_localization
├── package.xml
├── setup.py
└── README.md
```

Camera calibration is handled by the separate [`camera_calibration`](../camera_calibration/README.md) package. Its `config/camera_calibration.npz` and `config/camera_settings.yaml` are consumed directly by this package.

## Dependencies

- ROS 2 Jazzy (`rclpy`, `nav_msgs`, `std_msgs`)
- `numpy`, `pyyaml`
- `camera_calibration` (V4L2 control restore helper)
- OpenCV with ArUco (`opencv-contrib-python >= 4.7` recommended; the Ubuntu 24.04 `python3-opencv` may be too old)

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to pluto_localization
source install/setup.bash
```

## Quick start

Calibration and floor files default to absolute paths inside the workspace, so
the launch works from any directory (`DRONAAV_ROOT` overrides auto-detection):

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  drone_id:=1 marker_id:=0 camera_index:=2 camera_device:=/dev/video2
```

Before trusting `/d1_odom`:

1. Calibrate the camera with [`camera_calibration`](../camera_calibration/README.md).
2. Place the drone flat at your chosen origin and press `P` in the localization window.
3. Move the drone to 4–6 spread-out floor positions and press `P` at each.
4. Wait for `Floor OK` and confirm `/d1_odom` publishes steadily.

### One camera, multiple drones

Run one localization process for the shared camera, with each drone ID paired with its ArUco marker ID. For drones 1 and 2 carrying marker IDs 0 and 1:

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  drone_id:=1 drone_ids:=1,2 marker_ids:=0,1 \
  camera_index:=2 camera_device:=/dev/video2 north_angle_deg:=170
```

This single process publishes `/d1_odom` and `/d2_odom` from one camera capture. Calibrate the floor using drone 1's marker: place it at the origin and at 5 or more spread-out floor points, pressing `P` at each. Keep both tags visible during flight and confirm both odometry topics are fresh before arming either controller. Press `1` or `2` in the camera window to select the drone for `A` (arm) and `K`/Space (disarm).

## Interfaces

For drone `N` (`drone_id = N`, default `1`):

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/dN_odom` | `nav_msgs/msg/Odometry` | publishes | World position **m**, KF velocity **m/s**, `frame_id: world`; orientation identity; published only on real detections |
| `/dN_arm` | `std_msgs/msg/Bool` | publishes | `A` = arm, `K`/`Space` = disarm |
| `/dN_trajectory_setpoint` | `nav_msgs/msg/Odometry` | subscribes | Green target trail on HUD |
| `/dN_trajectory_path` | `nav_msgs/msg/Path` | subscribes | Amber planned-path preview |
| `/dN_armed` | `std_msgs/msg/Bool` | subscribes | Clears trails and updates HUD armed state |

Arming is refused unless the floor is calibrated and `/dN_odom` is fresh within `0.15 s`.

## Launch arguments

These are exposed by `aruco_localization.launch.py`:

| Argument | Default | Meaning |
|---|---|---|
| `drone_id` | `1` | Namespaces `/dN_*` topics |
| `marker_id` | `-1` | ArUco ID on the drone; `-1` accepts a single marker in view |
| `drone_ids` | empty | Optional comma-separated drone IDs for one-camera multi-drone tracking |
| `marker_ids` | empty | Corresponding comma-separated ArUco IDs; must match `drone_ids` one-to-one |
| `marker_size_cm` | `8.5` | Outer black square side (cm) |
| `camera_index` | `2` | OpenCV camera index |
| `frame_width`, `frame_height` | `1280`, `720` | Fallback capture resolution |
| `fps` | `30` | Capture frame rate |
| `image_format` | `MJPG` | Pixel format; MJPG is set before resolution for Linux V4L2 |
| `use_calibration_resolution` | `true` | Use `image_size` stored in the NPZ |
| `calibration_file` | `<workspace>/config/camera_calibration.npz` | Camera intrinsics/distortion |
| `camera_device` | empty | V4L2 device whose saved controls are restored; empty derives `/dev/video<index>` |
| `camera_settings_file` | `<workspace>/config/camera_settings.yaml` | Saved V4L2 controls |
| `floor_calibration_file` | `<workspace>/floor_calibration.json` | Saved floor-plane calibration, anchored to the workspace root |
| `restore_camera_settings` | `true` | Apply saved controls once at startup |
| `north_angle_deg` | `0.0` | Magnetic North angle measured CCW from floor `+X`, viewed from above |
| `roi_size_px` | `220` | Kalman-predicted ROI crop; `<= 0` disables ROI |
| `corner_refine` | `apriltag` | `apriltag` (best Z stability when `detect_scale == 1.0`) or `subpix` |

Additional node parameters (not exposed by the launch file; pass with `--ros-args -p` if running the node directly):

| Parameter | Default | Meaning |
|---|---|---|
| `detect_scale` | `1.0` | Downsample factor for detection (`0.75`/`0.5` only if needed) |
| `display_scale` | `0.5` | Preview window scale (`F` toggles fullscreen) |

Always measure the actual printed marker. `marker_size_cm` directly scales the reported position.

## Tracking behavior

- 6-state constant-velocity Kalman filter with `KF_ACCEL_STD_CMS = 450.0`, `KF_MEAS_XY_CM = 0.5`, `KF_MEAS_Z_CM = 2.0`.
- Resets after `> 0.5 s` without a detection or a step jump `> 30 cm`.
- Single-frame outliers `> 45 cm` or `reproj > 3 px` are skipped.
- No blind coasting: `/dN_odom` is published only when the tag is actually detected, so `odom_age` remains honest for the controller failsafe.

## HUD hotkeys

| Key | Action |
|---|---|
| `P` | Add floor calibration point (30 stationary samples); first point sets `z = 0` |
| `U` / `X` | Undo last floor point / clear floor calibration |
| `R` | Reset marker Kalman filters |
| `F` | Toggle fullscreen |
| `1`–`4` | Select the drone ID for arm/disarm controls in multi-drone mode |
| `A` | Arm the selected drone when floor and its odometry are valid |
| `K` / `Space` | Disarm the selected drone |
| `Q` | Quit camera window; does not disarm, but stopping `/dN_odom` triggers the controller sensor-loss guard |

## Testing and debugging

```bash
# Confirm the localizer is running and publishing
ros2 node list | grep aruco
ros2 topic hz /d1_odom
ros2 topic echo /d1_odom --once
ros2 topic echo /d1_sensor_data --field yaw

# Service/topic checks
ros2 topic info /d1_odom -v
ros2 topic info /d1_arm -v
```

Frame checks:

- Point the drone nose toward Magnetic North; `SensorMsg.yaw` should be near `0°`.
- On the HUD, red (`+X`) should point North.
- Moving the drone forward/left/up should increase `/d1_odom` `x`/`y`/`z`.

Useful metrics on the HUD: `Floor OK (fit RMS < 0.5 cm)`, `Reproj < 2.0 px`, `PUB ~20–30 Hz`.

## Multi-PC notes

Running localization, the bridge, and the controller on one PC is recommended. If split across PCs:

- Put both machines on the same LAN and export the same `ROS_DOMAIN_ID` in every terminal.
- Sync clocks (`chrony`/NTP) so odometry timestamps are comparable.
- Ensure both machines can see the same DDS topics (`ros2 topic list`).

## Troubleshooting

- **No camera window:** check `camera_index` and permissions for `/dev/videoN`; close other processes using the camera.
- **Wrong scale in Z:** verify `marker_size_cm` and the calibration board square size; redo calibration and floor points.
- **No `/dN_odom`:** the node publishes only on real detections. Check marker visibility, `marker_id`, ROI losses, and that the floor is calibrated.
- **Arming refused:** `/dN_odom` must be fresh and the floor must be calibrated; check the HUD status line.
- **Yaw offset:** set `north_angle_deg` or re-align the floor `+X` axis to Magnetic North.
- **Low frame rate:** use `image_format:=MJPG`, keep resolution at the calibrated size, and only then try `detect_scale:=0.75`.
- **Localization and controller on separate PCs see nothing:** check `ROS_DOMAIN_ID`, network/firewall, and DDS discovery.

## Related documentation

- [Camera calibration package](../camera_calibration/README.md)
- [Camera calibration deep dive](../../docs/camera_calibration.md)
- [Trajectory controller](../pluto_trajectory_controller/README.md)
- [Root quick start](../../README.md)
