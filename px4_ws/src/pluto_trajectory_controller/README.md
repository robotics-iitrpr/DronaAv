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

Defaults target the single simulated vehicle `x500_0`; topic parameters can
override them.

| Direction | Topic | Type | Use |
|---|---|---|---|
| Subscribe | `/x500_0/vision/odom` | `nav_msgs/msg/Odometry` | Position/orientation from `px4_camera_world` ArUco localization. |
| Subscribe | `/x500_0/trajectory_setpoint` | `nav_msgs/msg/Odometry` | Desired world-frame position, feed-forward velocity, and optional yaw from a planner. |
| Subscribe | `/fmu/out/vehicle_attitude` | `px4_msgs/msg/VehicleAttitude` | PX4's fused IMU attitude; used for current/held yaw. |
| Subscribe | `/fmu/out/vehicle_status_v5` | `px4_msgs/msg/VehicleStatus` | Confirms PX4 Offboard and armed state. |
| Publish | `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | Enables attitude-level Offboard control. |
| Publish | `/fmu/in/vehicle_attitude_setpoint_v1` | `px4_msgs/msg/VehicleAttitudeSetpoint` | Desired roll/pitch/yaw quaternion and thrust only. |
| Publish | `/fmu/in/vehicle_command_v1` | `px4_msgs/msg/VehicleCommand` | Requests Offboard mode and arm/disarm. |
| Service/topic | `/x500_0/arm` | `std_srvs/srv/SetBool`, `std_msgs/msg/Bool` | Request arm (`true`) or disarm (`false`). |
| Publish | `/x500_0/armed` | `std_msgs/msg/Bool` | PX4-confirmed armed state for planners. |

PX4 topic suffixes follow the versioned message names in this workspace's
`px4_msgs`. All PX4 topic names are parameters on the controller node.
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

The hover planner's `HOLD_HOVER` phase means its timed climb trajectory ended;
it is not a measurement that the vehicle reached the requested altitude. The
controller continues correcting the altitude error during that phase.

By default, the controller automatically requests Offboard mode and arms once
fresh localization odometry, PX4 attitude, and PX4 status are all available.
It streams attitude setpoints for the configured warmup period before changing
mode, then waits for PX4 to confirm Offboard before sending the arm command.
The planner starts its trajectory after it receives the PX4-confirmed
`/x500_0/armed` state.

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

Trajectory planners wait for the confirmed `/x500_0/armed` state. The logger
can be started independently with:

```bash
ros2 launch pluto_trajectory_controller trajectory_logger.launch.py vehicle_name:=x500_0
```

The package is for PX4 SITL and is not a Pluto hardware RC/PWM driver.
