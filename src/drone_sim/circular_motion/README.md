# Multi-Drone Circular Rotating Wave Module (`circular_motion`)

ROS 2 Jazzy trajectory generator, anti-flip dual-camera overhead ArUco localization + live HUD bridge, cascaded 3D thrust-vectoring MagisV2 RC controller, PX4 NED/FRD attitude bridge, and offline pre-flight validator for a scalable multi-quadrotor **Circular Rotating Wave** formation (`X3_1` to `X3_N`, default `N = 4`).

---

## Module Files & Executables

- `circular_structure_generator.py` (`ros2 run drone_sim circular_wave_generator`): 50 Hz 5-stage FSM, non-crossing minimum-chord circular slot matcher, decoupled orbital + vertical wave generator, `250 ms` watchdog, and `0.40 m` 3D collision guard.
- `aruco_odometry_bridge.py` (`ros2 run drone_sim aruco_odometry_bridge`): Offline mock odometry bridge + dual `10 ft` Gazebo camera `solvePnPGeneric` localizer with **upright-normal (`R_cam[2,2] <= 0`) anti-flip gating**, outlier jump gate, and interactive OpenCV HUD (`R`, `N`, `L`).
- `pluto_cascaded_rc_controller.py` (`ros2 run drone_sim pluto_cascaded_rc_controller`): 50 Hz 2-stage Cascaded Position PI + Velocity PID controller with low-pass velocity estimation, acceleration feedforward, **exact nonlinear 3D Thrust-Vectoring Inversion (`W -> C -> B`)**, and 8-channel `1000–2000` MagisV2 RC output (`/<ns>/magis_rc`, `/<ns>/attitude_thrust_sp`, and `/drone_command` `PlutoMsg` when `custom_msgs` is built).
- `px4_rpyt_bridge.py` (`ros2 run drone_sim px4_rpyt_bridge`): Converts ENU/FLU `(roll, pitch, thrust, yaw)` setpoints into PX4 **World NED / Body FRD** quaternions and `-Z` upward thrust (`/<ns>/px4_ned/...`, plus native `/fmu/in/*_v1` `px4_msgs` topics with `1.5 s` pre-arm streaming when `px4_msgs` is sourced).
- `preflight_circular_wave_validator.py` (`ros2 run drone_sim preflight_circular_wave_validator`): Offline NumPy/Matplotlib verifier outputting `circular_wave_validation.png`.
- `OVERVIEW_FOR_REVIEW.md`: Detailed architectural and mathematical guide.

---

## Process to Build & Run

```bash
# 1. Build & validate:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drone_sim
source install/setup.bash
ros2 run drone_sim preflight_circular_wave_validator
```

```bash
# 2. Terminal 1 — Launch 4-Drone Gazebo + HUD + MagisV2 RC + PX4 Bridges:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py
```

```bash
# 3. Terminal 2 — Run Circular Wave Trajectory Generator:
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator
```
