# PX4 SITL trajectory controller

This package is rewritten for the PX4 Gazebo X500 simulation in
`px4_camera_world`. It uses camera localization and trajectory odometry to run
a cascaded position/velocity controller, then sends PX4 **attitude and thrust**
setpoints. It does not publish PX4 velocity or position setpoints.

The controller publishes `px4_msgs/msg/VehicleAttitudeSetpoint` containing a
desired body-to-NED quaternion (`q_d`, roll/pitch/yaw) and normalized body-Z
thrust (`thrust_body`). PX4's onboard attitude/rate controllers handle the
inner loop.

The default `hover_thrust` is `0.76`, estimated for the PX4 Gazebo X500 from
the motor speeds and vehicle mass observed in SITL. This value is airframe
specific; set `hover_thrust:=...` on a launch command to calibrate another
vehicle. `max_thrust` remains capped at `0.9` by default.

The vertical position/velocity gains use conservative defaults
(`kp_pos=1.0`, `ki_pos=0.03`, `kp_vel=2.5`, `ki_vel=0.15`) with
`max_accel_z=1.5 m/s^2`. Vertical acceleration is further limited by available
upward thrust, and its integrator pauses when the command saturates. These are
SITL starting values; verify altitude and thrust in a fresh trajectory log
before changing gains.

## Topics

Vehicle-local topics use the Gazebo name `x500_<id>`. PX4 topics are resolved
to the matching DDS namespace (`/drone_<id>/fmu/...`), and the corresponding PX4
system ID is `<id> + 1`. Set `px4_namespace` or `target_system` to override the
derived values.

| Direction | Topic | Type | Use |
|---|---|---|---|
| Subscribe | `/x500_0/vision/odom` | `nav_msgs/msg/Odometry` | Position/orientation from `px4_camera_world` ArUco localization. |
| Subscribe | `/x500_0/trajectory_setpoint` | `nav_msgs/msg/Odometry` | Desired world-frame position, feed-forward velocity, and optional yaw from a planner. |
| Subscribe | `/drone_<id>/fmu/out/vehicle_attitude` | `px4_msgs/msg/VehicleAttitude` | PX4's fused IMU attitude; used for current/held yaw. |
| Subscribe | `/drone_<id>/fmu/out/vehicle_status_v5` | `px4_msgs/msg/VehicleStatus` | Confirms that drone's PX4 Offboard and armed state. |
| Publish | `/drone_<id>/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | Enables attitude-level Offboard control. |
| Publish | `/drone_<id>/fmu/in/vehicle_attitude_setpoint_v1` | `px4_msgs/msg/VehicleAttitudeSetpoint` | Desired roll/pitch/yaw quaternion and thrust only. |
| Publish | `/drone_<id>/fmu/in/vehicle_command_v1` | `px4_msgs/msg/VehicleCommand` | Requests Offboard mode and arm/disarm for that drone. |
| Service/topic | `/x500_0/arm` | `std_srvs/srv/SetBool`, `std_msgs/msg/Bool` | Request arm (`true`) or disarm (`false`). |
| Publish | `/x500_0/armed` | `std_msgs/msg/Bool` | PX4-confirmed armed state for planners. |

PX4 topic suffixes follow the versioned message names in this workspace's
`px4_msgs`. PX4 topic names can be overridden on the controller node.
PX4 input publishers use reliable QoS as requested by the SITL bridge; PX4
telemetry and logger subscriptions use best-effort QoS for compatibility with
PX4's telemetry publishers.

## Frames and feedback

The localizer publishes positions in its `world` frame with Z up. The
controller converts the requested acceleration to PX4's NED frame when
building the attitude quaternion. The PX4 fused attitude is the only PX4
sensor measurement read by the controller; PX4 status is used for mode/arming
confirmation.

The current ArUco localizer publishes pose but leaves odometry twist at its
default zero. The controller therefore estimates and low-pass filters velocity
from consecutive localization positions instead of treating that zero twist
as measured velocity. Planner feed-forward velocity is still used as a
trajectory input.

## Run

Build and source the workspace, with PX4 SITL, the Micro XRCE-DDS agent, and
`px4_camera_world` running:

```bash
cd px4_ws
colcon build --packages-up-to pluto_trajectory_controller
source install/setup.bash
ros2 launch pluto_trajectory_controller hover.launch.py vehicle_name:=x500_0 z_hover:=0.8
```

### Control all four camera-world drones

With the four-drone camera-world simulation and Micro XRCE-DDS Agent running,
start one controller, hover planner, and logger per drone:

```bash
ros2 launch pluto_trajectory_controller swarm_hover.launch.py z_hover:=0.8
```

Each planner holds its own drone's current horizontal position while commanding
the requested altitude. The four logger processes write to separate
`trajectory_logs/drone_<id>/` directories. This launch defaults to automatic
Offboard arming for each vehicle after that vehicle's localization, attitude,
and status data are fresh; disable it with `auto_arm:=false` if you want to arm
the drones individually.

The hover planner's `HOLD_HOVER` phase means its timed climb trajectory ended;
it is not a measurement that the vehicle reached the requested altitude. The
controller continues correcting the altitude error during that phase.

By default, the controller automatically requests Offboard mode and arms once
fresh localization odometry, PX4 attitude, and PX4 status are all available.
It streams attitude setpoints for the configured warmup period before changing
mode, then waits for PX4 to confirm Offboard before sending the arm command.
Each planner starts its trajectory after receiving its vehicle's
PX4-confirmed `/x500_<id>/armed` state.

Automatic arming can be disabled when launching:

```bash
ros2 launch pluto_trajectory_controller hover.launch.py auto_arm:=false
```

With `auto_arm:=false`, manually arm with
`ros2 service call /x500_0/arm std_srvs/srv/SetBool "{data: true}"`.
Disarm at any time with the same service and `{data: false}`. The hover, `+X`
move, and circular-wave launch files each start the matching planner;
`controller.launch.py` starts only the controller. For example:

```bash
ros2 launch pluto_trajectory_controller move_x.launch.py vehicle_name:=x500_0 delta_x:=0.4 z_hover:=0.8
ros2 launch pluto_trajectory_controller circular_wave.launch.py vehicle_name:=x500_0 radius:=0.45 z_center:=1.0
```

For the four-drone PX4 simulation, launch the coordinated line formation planner
and one trajectory controller per drone:

```bash
ros2 launch pluto_trajectory_controller line_formation.launch.py \
  num_drones:=4 spacing:=1.0 z_hover:=0.8 move_distance:=0.0 \
  wave_amp:=0.15 wave_period:=6.0 wave_cycles:=3
```

Once fresh odometry is available, the planner requests Offboard arming for each
vehicle and waits for PX4 to confirm all are armed before starting the
trajectory. Each controller also keeps its automatic arming sequence enabled.
The planner then lifts each drone, assembles a line ordered by initial Y
position, and translates the line along +Y while a phase-shifted Z sine wave
travels across the formation. The wave ramps smoothly at its start and end,
then the drones hold the final line at `z_hover`. Set `move_distance` to the
desired translation in meters; `wave_amp`, `wave_period`, and `wave_cycles`
configure the vertical wave. The planner limits amplitude to keep targets above
`floor_z`. Translation lasts at least as long as the configured wave duration.
`start_id` selects the first `x500_<id>` vehicle, and `num_drones` controls how
many consecutive vehicles are launched.

For a rotating circular formation with a travelling vertical wave, use:

```bash
ros2 launch pluto_trajectory_controller circular_formation.launch.py \
  num_drones:=4 radius:=1.0 z_hover:=0.8 rotation_cycles:=1 \
  wave_amp:=0.15 wave_period:=6.0 wave_cycles:=3
```

The planner requests Offboard arming for each vehicle after fresh odometry is
available. It lifts and assembles the drones into a ring around their initial
swarm center, then rotates the ring while the vertical wave travels around it.
Rotation and wave motion ramp smoothly and finish with the ring held at
`z_hover`. `rotation_cycles` is signed, so a negative value reverses rotation.
The wave amplitude is limited to keep target altitude above `floor_z`.

Trajectory planners wait for the confirmed `/x500_<id>/armed` state for their
vehicle. The logger can be started independently with:

```bash
ros2 launch pluto_trajectory_controller trajectory_logger.launch.py vehicle_name:=x500_0
```

The live trajectory monitor compares each planner's desired position with
localization odometry and plots desired/measured XYZ position plus XYZ tracking
error for every drone. It reads the same `/x500_<id>/trajectory_setpoint` topic
used by the controller, so it works with hover, line-formation, and circular
planners without changing their messages:

```bash
ros2 run pluto_trajectory_controller trajectory_monitor --ros-args \
  -p num_drones:=4 -p start_id:=0
```

`num_drones` selects the number of consecutive `x500_<id>` vehicles and
`start_id` selects the first ID. `history_sec` (default 30), `plot_rate_hz`
(default 10), and `stale_timeout_sec` (default 1) control the graph window,
refresh rate, and when missing input is shown as a gap. Matplotlib and a
desktop graphical session are required.

For a top-down path view, run the trajectory path monitor. It opens one window
per drone and overlays the measured odometry path with the expected path from
the planner's trajectory setpoint:

```bash
ros2 run pluto_trajectory_controller trajectory_path_monitor --ros-args \
  -p num_drones:=4 -p start_id:=0
```

`max_path_points` (default 20000) bounds the number of measured and expected
points kept per drone. The view uses world-frame X and Y coordinates and works
with hover, line-formation, and circular planners.

To assess line formation, run the collinearity monitor. It opens one graph
showing each drone's horizontal distance from the best-fit line through the
swarm, along with the overall RMS distance. Using XY keeps intentional
altitude-wave motion from affecting the line-formation score:

```bash
ros2 run pluto_trajectory_controller collinearity_monitor --ros-args \
  -p num_drones:=4 -p start_id:=0
```

It subscribes to each drone's `/vision/odom` topic and uses the same
`num_drones`, `start_id`, `history_sec`, `plot_rate_hz`, and
`stale_timeout_sec` parameters as the trajectory monitor. Missing or stale
odometry creates a gap in the graph.

To assess circular formation, run the concyclicity monitor. It opens one graph
showing each drone's absolute radial residual from the best-fit circle through
the swarm and the overall RMS residual. At least four drones are required for
a meaningful concyclicity check:

```bash
ros2 run pluto_trajectory_controller concyclicity_monitor --ros-args \
  -p num_drones:=4 -p start_id:=0
```

It subscribes to each drone's `/vision/odom` topic and uses the same history,
refresh-rate, and stale-data parameters as the other monitors. The fit is
horizontal (XY), so altitude-wave motion does not affect the circularity score.

The package is for PX4 SITL and is not a Pluto hardware RC/PWM driver.
