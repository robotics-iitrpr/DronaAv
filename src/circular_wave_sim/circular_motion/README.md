# Multi-Drone Circular Rotating Wave Module (`circular_motion`)

ROS 2 trajectory generator, anti-flip single/dual-camera overhead ArUco localization + live HUD bridge, cascaded 3D thrust-vectoring MagisV2 RC controller, PX4 NED/FRD attitude bridge, and offline pre-flight validator for a scalable multi-quadrotor **Circular Rotating Wave** formation (`X3_1` to `X3_N`, default `N = 4` using a single centered `10 ft` camera and `R = 0.60 m`).

---

## Module Files & Executables

- `circular_structure_generator.py` (`ros2 run circular_wave_sim circular_wave_generator`): 50 Hz 5-stage FSM, `R = 0.60 m` default in 4-drone single-camera mode (`R >= 0.80 m` for `N != 4`), `/d1..dN_trajectory_setpoint` mirror, `250 ms` watchdog, `0.40 m` 3D collision guard, and live `/swarm/emergency_stop`, `/swarm/arm`, and `/swarm/hover_freeze` handlers.
- `aruco_odometry_bridge.py` (`ros2 run circular_wave_sim aruco_odometry_bridge`): Offline mock odometry bridge + single centered `10 ft` Gazebo camera `solvePnPGeneric` + LM localizer for 4-drone mode (dual cameras for `N != 4`) with **upright-normal (`R_cam[2,2] <= 0`) anti-flip gating**, `/d1..dN_odom` + `/overhead_camera/aruco_debug` outputs, and interactive OpenCV HUD (`R`, `N`, `L`).
- `pluto_cascaded_rc_controller.py` (`ros2 run circular_wave_sim pluto_cascaded_rc_controller`): 50 Hz 2-stage Cascaded Position PI + Velocity PID controller aligned with `pluto_trajectory_controller` (`5.0 us/deg`, `+-20 deg`, `AUX4 = 1500/1200`, `is_auto_pilot_on = False`) outputting `/<ns>/magis_rc`, `/<ns>/attitude_thrust_sp`, `/d1..dN_armed`, and `/d1..dN_drone_command`.
- `px4_rpyt_bridge.py` (`ros2 run circular_wave_sim px4_rpyt_bridge`): Converts ENU/FLU `(roll, pitch, thrust, yaw)` setpoints into PX4 **World NED / Body FRD** quaternions and `-Z` upward thrust (`/<ns>/px4_ned/...`, plus native `/fmu/in/*_v1` `px4_msgs` topics with `1.5 s` pre-arm streaming when `px4_msgs` is sourced).
- `preflight_circular_wave_validator.py` (`ros2 run circular_wave_sim preflight_circular_wave_validator`): Offline NumPy/Matplotlib verifier outputting `circular_wave_validation.png`.
- `OVERVIEW_FOR_REVIEW.md`: Detailed architectural and mathematical guide.

---

## Process to Build & Run

```bash
# 1. Build & validate from workspace root:
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash
ros2 run circular_wave_sim preflight_circular_wave_validator

# 2. Launch unified Gazebo + Circular Wave + Ground Control live stack:
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true
```
