# Pluto Trajectory Controller

A ROS 2 offboard cascaded position/velocity controller for the **Pluto 1.2 drone running MagisV2 firmware** in **ANGLE mode**, with BARO and HEADFREE disabled.

The controller consumes external motion-capture / ArUco-based odometry and trajectory setpoints, then generates RC commands through the `plutodrone` interface.

---

## 1. Control Architecture

The controller implements a cascaded position and velocity control architecture with feedforward trajectory tracking.

```text
        Position Setpoint + Velocity Feedforward
                         |
                         v
              Outer Position PI
                  (World Frame)
                         |
                         v
                Velocity Setpoint
                     (m/s)
                         |
                         v
               Inner Velocity PID
                  (World Frame)
                         |
                         v
                Acceleration Command
                    (m/s^2)
                         |
                         v
             3D Thrust-Vectoring Inversion
                         |
                         v
              Desired Roll / Pitch
                    + Thrust
                         |
                         v
              MagisV2 RC Expo Inversion
                         |
                         v
                 Pluto RC PWM
```

### Control Pipeline

1. **Outer Position PI:** Computes position error and generates a velocity command using position feedback and planner velocity feedforward.
2. **Velocity Limiting:** Applies limits to the commanded XY and Z velocities.
3. **Inner Velocity PID:** Converts velocity error into a world-frame acceleration demand.
4. **Thrust-Vectoring Inversion:** Converts the acceleration demand into desired roll, pitch, and thrust using measured yaw.
5. **RC Mapping:** Converts desired attitude into RC PWM commands using the inverse MagisV2 RC expo mapping.
6. **Battery Compensation:** Adjusts the hover-throttle baseline according to filtered battery voltage.

### Attitude Trim Policy

No per-drone roll or pitch trim is applied.

The controller maps the commanded attitude directly to the RC channels. Persistent drift is handled by the external position and velocity feedback loops rather than by storing drone-specific trim values.

The `trim_roll` and `trim_pitch` message fields are transmitted as zero because they are part of the existing message interface. They are not used as controller offsets.

---

## 2. Package Structure

```text
src/pluto_trajectory_controller/
│
├── launch/
│   ├── controller.launch.py
│   ├── hover.launch.py
│   ├── move_x.launch.py
│   ├── circular_wave.launch.py
│   └── test_logger.launch.py
│
├── pluto_trajectory_controller/
│   ├── trajectory_controller_node.py
│   ├── hover_planner.py
│   ├── move_x_planner.py
│   ├── circular_wave_planner.py
│   └── test_logger.py
│
├── package.xml
├── setup.py
└── README.md
```

| File | Description |
|---|---|
| `trajectory_controller_node.py` | Cascaded controller, thrust-vectoring inversion, and RC mapping |
| `hover_planner.py` | Hover and altitude-hold setpoint generation |
| `move_x_planner.py` | X-axis step trajectory generation |
| `circular_wave_planner.py` | Circular trajectory with vertical sinusoidal motion |
| `test_logger.py` | Flight data logging |
| `controller.launch.py` | Launches the controller independently |
| `hover.launch.py` | Launches controller with hover planner |
| `move_x.launch.py` | Launches controller with X-axis planner |
| `circular_wave.launch.py` | Launches controller with circular-wave planner |
| `test_logger.launch.py` | Launches the test logger |

---

## 3. ROS 2 Interfaces

All drone-specific interfaces are namespaced using `drone_id`.

The default drone ID is `1`.

### 3.1 Subscribed Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/dN_odom` | `nav_msgs/msg/Odometry` | External position (m) and world-frame linear velocity (m/s) |
| `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Onboard yaw and battery telemetry |
| `/dN_trajectory_setpoint` | `nav_msgs/msg/Odometry` | Desired position, feedforward velocity, and optional yaw |
| `/dN_arm` | `std_msgs/msg/Bool` | Arm/disarm topic interface |

### 3.2 Published Topics

| Topic | Message Type | Purpose |
|---|---|---|
| `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | RC PWM and AUX commands to the Pluto interface |
| `/dN_armed` | `std_msgs/msg/Bool` | Controller armed state |

### 3.3 Services

| Service | Service Type | Purpose |
|---|---|---|
| `/dN_arm` | `std_srvs/srv/SetBool` | Arm/disarm service interface |

> **Note:** `N` represents the configured drone ID. For example, with `drone_id:=1`, the corresponding odometry topic is `/d1_odom`.

---

## 4. Controller Parameters

The following table lists the **actual Python defaults declared in `trajectory_controller_node.py`**.

The launch files currently override drone ID and planner parameters only. They do not override the PID gains.

### 4.1 Control Loop Parameters

| Parameter | Default | Description |
|---|---:|---|
| `control_rate_hz` | `50.0` | Controller update frequency (Hz), nominal dt = 0.02 s |
| `mass_kg` | `0.058` | Drone mass used in thrust-vectoring calculations (kg) |

### 4.2 Outer Position PI Controller

| Parameter | Default | Description |
|---|---:|---|
| `kp_pos` | `[1.0, 1.0, 1.8]` | Position proportional gains [X, Y, Z] |
| `ki_pos` | `[0.04, 0.04, 0.10]` | Position integral gains [X, Y, Z] |

### 4.3 Inner Velocity PID Controller

| Parameter | Default | Description |
|---|---:|---|
| `kp_vel` | `[2.0, 2.0, 4.0]` | Velocity proportional gains [X, Y, Z] |
| `ki_vel` | `[0.15, 0.15, 0.35]` | Velocity integral gains [X, Y, Z] |
| `kd_vel` | `[0.0, 0.0, 0.0]` | Velocity derivative gains [X, Y, Z] |

**Note:** Derivative action is currently disabled. Differentiating vision-derived velocity can amplify measurement noise.

### 4.4 Velocity and Attitude Limits

| Parameter | Default | Description |
|---|---:|---|
| `max_vel_xy` | `0.5` | Maximum XY velocity-command magnitude (m/s) |
| `max_vel_z` | `0.35` | Maximum Z velocity-command magnitude (m/s) |
| `max_angle_deg` | `12.0` | Maximum commanded roll/pitch magnitude (degrees) |
| `roll_sign` | `1.0` | Roll command sign convention |

`roll_sign` is a coordinate/sign convention, not a drone-specific trim.

### 4.5 MagisV2 RC Expo Mapping

| Parameter | Default | Description |
|---|---:|---|
| `magis_rc_rate` | `90` | MagisV2 roll/pitch RC rate |
| `magis_rc_expo` | `65` | MagisV2 roll/pitch RC expo |
| `rc_per_deg` | `5.0` | Linear fallback scaling when `magis_rc_rate <= 0` |

### 4.6 Throttle and Battery Compensation

| Parameter | Default | Description |
|---|---:|---|
| `rc_hover` | `1705` | Hover-throttle baseline at reference battery voltage (µs) |
| `v_bat_ref` | `4.00` | Reference battery voltage (V) |
| `k_bat_hover` | `280.0` | Hover PWM compensation slope above the low-voltage knee (µs/V) |
| `v_bat_knee` | `3.72` | Low-voltage compensation knee (V) |
| `k_bat_low_hover` | `450.0` | Additional hover PWM compensation slope below the knee (µs/V) |
| `rc_hover_min` | `1560` | Minimum effective hover PWM |
| `rc_hover_max` | `1850` | Maximum effective hover PWM |
| `bat_lpf_alpha` | `0.05` | Battery-voltage low-pass filter coefficient |
| `k_thrust` | `800.0` | Local thrust-to-PWM conversion slope (µs/N) |
| `max_throttle_delta` | `150` | Throttle command clamp around effective hover PWM (µs) |

### 4.7 Yaw Controller

| Parameter | Default | Description |
|---|---:|---|
| `kp_yaw` | `4.0` | Yaw proportional gain (µs/degree) |
| `hold_yaw_at_arm` | `true` | Hold heading captured at arming |
| `yaw_deadband_deg` | `2.0` | Yaw error deadband (degrees) |
| `max_yaw_rc_delta` | `250` | Maximum yaw RC deviation from 1500 µs |
| `yaw_rc_sign` | `1.0` | Yaw RC sign convention |
| `yaw_sign` | `-1.0` | World-frame yaw sign convention |

### 4.8 AUX and Arming Parameters

| Parameter | Default | Description |
|---|---:|---|
| `rc_aux1` | `2000` | AUX1 mode-switch value |
| `rc_aux2` | `1500` | AUX2 mode-switch value |
| `rc_aux3` | `1000` | AUX3 mode-switch value |
| `rc_aux4_arm` | `1500` | AUX4 arming value |
| `rc_aux4_disarm` | `1200` | AUX4 disarming value |
| `require_sensors_to_arm` | `true` | Requires fresh odometry and IMU data before arming |
| `odom_timeout_sec` | `0.30` | Odometry freshness limit (s) |
| `imu_timeout_sec` | `0.50` | IMU freshness limit (s) |
| `setpoint_timeout_sec` | `1.00` | Setpoint freshness limit (s) |
| `arm_warmup_sec` | `0.50` | Arming warmup duration (s) |

> **Important:** Verify AUX mode-switch values against the MagisV2 firmware configuration before flight.

### 4.9 Failsafe Parameters

| Parameter | Default | Description |
|---|---:|---|
| `lost_throttle_offset` | `-20` | Throttle offset from effective hover during configured sensor-loss hold (µs) |
| `enable_failsafe` | `false` | Enables firmware LAND failsafe on prolonged sensor loss |
| `failsafe_land_delay_sec` | `1.00` | Sensor-loss delay before LAND (s) |
| `failsafe_land_timeout_sec` | `6.0` | LAND timeout before disarming (s) |

### Important Parameter Policy

There are intentionally **no `roll_trim_deg` or `pitch_trim_deg` parameters**.

Do not introduce per-drone trim values in launch files or YAML parameter files.

---

## 5. Control Implementation

### Step 1: Outer Position PI

The position error is calculated as:

```python
err_pos = pos_d - pos_meas
```

The position feedback controller generates a world-frame velocity command, combined with planner-provided velocity feedforward.

### Step 2: Velocity Limiting

The commanded velocity is constrained using:

- `max_vel_xy`: Limits the XY velocity-command magnitude.
- `max_vel_z`: Limits the vertical velocity command.

### Step 3: Inner Velocity PID

The velocity error is converted into a world-frame acceleration demand.

The derivative term is currently disabled because differentiating vision-derived velocity can amplify localization noise.

### Step 4: Thrust-Vectoring Inversion

The acceleration demand is transformed using measured yaw and converted into:

- Desired roll
- Desired pitch
- Desired thrust

### Step 5: RC Mapping

The desired roll and pitch are:

1. Limited by `max_angle_deg`.
2. Passed through the inverse MagisV2 RC expo mapping.
3. Converted into RC PWM commands.

No static attitude trim is added.

### Step 6: Battery Compensation

The effective hover PWM is adjusted using filtered battery voltage and the configured voltage compensation model.

This is a throttle-baseline compensation mechanism, not an attitude trim.

### Integrator and Anti-Windup Status

The current implementation clamps the position and velocity integrator states.

However, it does not yet implement full anti-windup compensation tied to velocity, attitude, and throttle saturations.

This should be addressed before aggressive gain increases or high-speed trajectory testing.

---

## 6. Planners and Launch Commands

Run the following commands from the ROS 2 workspace after sourcing the ROS distribution and workspace installation setup.

### 6.1 Hover and Altitude Hold

Launch the controller with the hover planner:

```bash
ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
```

This commands the drone to maintain a hover altitude of 0.40 m.

### 6.2 X-Axis Step

Launch an X-axis step trajectory:

```bash
ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.40
```

This commands a 0.40 m displacement along the X-axis while maintaining the specified hover altitude.

### 6.3 Circular / Vertical Sine-Wave Trajectory

Launch a circular trajectory with vertical sinusoidal motion:

```bash
ros2 launch pluto_trajectory_controller circular_wave.launch.py \
    drone_id:=1 \
    radius:=0.45 \
    z_center:=0.80 \
    wave_amp:=0.15 \
    omega:=0.65
```

Parameters:

| Parameter | Value | Description |
|---|---:|---|
| `drone_id` | `1` | Drone namespace ID |
| `radius` | `0.45` | Circular trajectory radius (m) |
| `z_center` | `0.80` | Mean altitude (m) |
| `wave_amp` | `0.15` | Vertical sinusoidal amplitude (m) |
| `omega` | `0.65` | Angular frequency (rad/s) |

For a flat circular trajectory, set:

```bash
wave_amp:=0.0
```

### 6.4 Controller Only

Launch the controller independently:

```bash
ros2 launch pluto_trajectory_controller controller.launch.py drone_id:=1
```

This mode expects another ROS 2 node to publish trajectory setpoints on:

```text
/d1_trajectory_setpoint
```

---

## 7. Recommended Controller Tuning Sequence

Tune one gain group at a time and retain the exact parameter configuration used for every flight.

### Recommended Order

1. **Baseline Flight:** Record hover and step-response performance using the current default gains.
2. **Inner Velocity Loop:** Tune velocity-loop gains first while keeping outer position gains fixed.
3. **Outer Position Loop:** Tune position proportional gains after obtaining an adequately damped velocity response.
4. **Integral Action:** Add or adjust integral gains only after identifying constant tracking bias and verifying saturation/anti-windup behavior.
5. **Vertical Axis:** Tune Z independently, keeping battery voltage and payload conditions comparable.
6. **Trajectory Validation:** Progressively validate more complex trajectories.

### Recommended Test Progression

| Test | Objective |
|---|---|
| Hover | Evaluate position stability and steady-state error |
| Positive X Step | Evaluate positive X-axis response |
| Negative X Step | Evaluate negative X-axis response |
| Positive Y Step | Evaluate positive Y-axis response |
| Negative Y Step | Evaluate negative Y-axis response |
| Z Step | Evaluate altitude response |
| Square Trajectory | Evaluate multi-axis tracking |
| Circular Trajectory | Evaluate continuous XY tracking |
| Sine-Wave Trajectory | Evaluate dynamic trajectory tracking |

### Performance Metrics

For every test run, compare the following metrics independently for each axis:

| Metric | Purpose |
|---|---|
| MAE | Mean Absolute Error |
| RMSE | Root Mean Square Error |
| Peak Absolute Error | Maximum absolute tracking error |
| Settling Time | Time required to settle within the specified tolerance |
| Overshoot | Maximum deviation beyond the target |
| IAE | Integral of Absolute Error |
| ISE | Integral of Squared Error |

Also inspect:

- Roll and pitch saturation
- Throttle saturation
- Velocity-command saturation
- Battery voltage
- Localization quality
- Position and velocity tracking performance

**Experimental consistency:** Do not compare flight runs with materially different payloads, battery conditions, camera calibration, or localization quality as if they were identical experiments.

---

## 8. Flight Safety

Perform all initial tuning under conservative flight conditions.

- Begin with low-speed trajectories and conservative altitude.
- Use a clear and controlled testing area.
- Keep an independent, tested disarm/emergency-stop mechanism available.
- Have a spotter present during hardware testing.
- Monitor localization and sensor freshness continuously.
- Stop testing immediately if sustained oscillations, continuous actuator saturation, or unreliable localization occurs.

**Do not proceed to aggressive trajectory testing until basic hover and step-response performance are stable.**

---

## 9. Summary

The `pluto_trajectory_controller` provides an external cascaded position/velocity control architecture for the Pluto 1.2 running MagisV2 firmware.

Its key characteristics are:

- External motion-capture / ArUco odometry feedback.
- Cascaded position PI and velocity PID control.
- World-frame position and velocity control.
- Velocity feedforward for trajectory tracking.
- 3D thrust-vectoring inversion.
- MagisV2 RC expo inversion.
- Battery-voltage-based hover-throttle compensation.
- No per-drone roll or pitch trim.
- ROS 2 integration with the existing `plutodrone` interface.

The architecture is intended to support repeatable trajectory tracking and systematic controller tuning across different Pluto 1.2 hardware units.
