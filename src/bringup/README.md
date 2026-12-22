# `bringup`

Launches the Pluto ROS 2 stack for one drone:

- `plutodrone` hardware bridge
- `plutoserver` telemetry service
- `pluto_localization` overhead-camera ArUco tracker
- `pluto_trajectory_controller` controller and hover planner

Build from the workspace root and source the result:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to bringup
source install/setup.bash
```

Launch the stack with the drone's network address, camera, marker, and calibration
configured for your setup:

```bash
ros2 launch bringup bringup.launch.py \
  drone_id:=1 ip_address:=192.168.1.143 marker_id:=7 \
  camera_topic:=/camera/image_raw \
  north_angle_deg:=0.0 z_hover:=0.40
```

The camera calibration (`config/camera_calibration.npz`), V4L2 settings
(`config/camera_settings.yaml`) and floor calibration (`floor_calibration.json`)
defaults resolve to absolute workspace paths, so `calibration_file:=...` is only
needed when the calibration lives outside the repository (for example
`/workspace/calibration-output/...` in Docker).

The hover planner waits for an arm signal; starting this launch does not arm the
drone. Calibrate the floor in the localization window, verify its tracking, and
only arm in a safe, controlled test area. Remove propellers for initial bench
checks.
