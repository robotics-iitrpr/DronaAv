# `pluto_localization`

Overhead-camera ArUco localization for Pluto drones. It tracks the marker on the drone (`DICT_4X4_50`), converts the pose into a floor-aligned world frame (`+Z` up), and publishes it on `/dN_odom` for [`pluto_trajectory_controller`](../pluto_trajectory_controller/README.md).

```text
 overhead camera ──> [pluto_localization] ──> /dN_odom ─────────┐
                          ▲   │                                  ▼
 /dN_trajectory_setpoint ─┘   └──> /dN_arm            [pluto_trajectory_controller]
 (from the planner, shown                                        │
  as an overlay)                                                 ▼
                                                      /dN_drone_command ──> plutonode ──> drone
```

The flight commands (`PlutoMsg` on `/dN_drone_command`) come from `pluto_trajectory_controller`. This node does not publish them, so there is only one publisher on that topic.

## Interfaces (`drone_id = N`)

| Topic | Type | Direction | Notes |
|---|---|---|---|
| `/dN_odom` | `nav_msgs/Odometry` | publishes | Position in **m**, world-frame velocity in **m/s**, at the camera frame rate (~30 Hz). Only published once the floor is calibrated and exactly one marker is selected. Orientation is not measured (identity quaternion). |
| `/dN_arm` | `std_msgs/Bool` | publishes | From the camera window: `A` = arm, `K` / `Space` = disarm. |
| `/dN_trajectory_setpoint` | `nav_msgs/Odometry` | subscribes | Drawn on the camera view as a green `TARGET` marker. |
| `/dN_armed` | `std_msgs/Bool` | subscribes | Armed state of the controller, shown in the status line. |

## Parameters

| Parameter | Default | Notes |
|---|---|---|
| `drone_id` | `1` | Namespaces the topics. |
| `marker_id` | `-1` | ArUco id on the drone. `-1` means "the only marker in view"; if several are visible nothing is published, so set it when more than one marker is in the scene. |
| `marker_size_cm` | `2.8` | Outer black square. |
| `camera_index` | `1` | OpenCV index of the overhead camera (`/dev/video1`). |
| `frame_width`, `frame_height` | `1280`, `720` | Fallback resolution used only if the NPZ has no `image_size`. The node exits if the camera delivers something else. |
| `fps`, `image_format` | `30`, `MJPG` | Must match the format used during calibration. |
| `use_calibration_resolution` | `true` | When the NPZ contains `image_size`, use it instead of `frame_width`/`frame_height`. |
| `calibration_file` | `camera_calibration.npz` | Needs `camera_matrix` and `dist_coeffs`. Relative paths are resolved from the directory you start the node in. |
| `camera_device`, `camera_settings_file` | `/dev/video1`, `camera_settings.yaml` | Real V4L2 controls saved by the calibration package. |
| `restore_camera_settings` | `true` | Applies the saved controls once before streaming. Set `false` to leave hardware as-is. |
| `north_angle_deg` | `0.0` | Direction of Magnetic North measured from the floor `+X` axis, counter-clockwise seen from above. `pluto_trajectory_controller` expects world `+X` = Magnetic North, so set this if your camera is not aligned. |
| `detect_scale`, `display_scale` | `1.0`, `0.5` | Lower `detect_scale` only if processing is too slow. |

## Run

Needs OpenCV >= 4.7 with the aruco module (`pip install opencv-contrib-python`). The apt `python3-opencv` on Ubuntu 24.04 is older and has no `cv2.aruco.ArucoDetector`.

```bash
colcon build --packages-select pluto_localization
source install/setup.bash

# run from the folder that holds camera_calibration.npz (or pass calibration_file:=...)
ros2 launch pluto_localization aruco_localization.launch.py drone_id:=1 marker_id:=7 camera_index:=1
```

The node needs a display (it opens an OpenCV window).

### Floor calibration (every time the node starts)

1. Rest the drone flat on the floor and press `P`. Keep it still while the 30 samples are collected.
2. Move it to another spot and press `P` again. Collect 6 or more points spread over the flight area. `U` undoes the last point, `X` clears all.
3. The origin `(0, 0, 0)` is the first point, so the drone's resting spot is height 0 and `/dN_odom` only starts after the plane is fitted.

### Bringing up the full stack

```bash
ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=<PLUTO_IP>
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
ros2 launch pluto_localization aruco_localization.launch.py drone_id:=1 marker_id:=7
ros2 launch pluto_trajectory_controller circular_wave.launch.py drone_id:=1
```

Calibrate the floor, check that the status line says `PUBLISHING`, then press `A` in the camera window (or `ros2 service call /d1_arm std_srvs/srv/SetBool "{data: true}"`). The planner starts when the arm message arrives.

## Safety notes

- `A` is refused unless the floor is calibrated and the marker was tracked within the last 0.15 s. Disarm (`K` / `Space`) is always sent.
- Closing this node does **not** disarm. If `/dN_odom` stops, the controller's sensor-loss failsafe takes over (about 0.5 s hover, then a gentle descent). Disarm explicitly if the drone is on the ground.
- A single-frame pose jump larger than 40 cm is skipped (up to 5 frames in a row, after which it is accepted as real motion).
- Test with propellers off first, and check the world axes (see `north_angle_deg`) before the first flight.
