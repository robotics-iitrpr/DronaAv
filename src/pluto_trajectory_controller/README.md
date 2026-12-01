pluto_trajectory_controller
ROS 2 offboard cascaded position/velocity controller for the Pluto 1.2 running MagisV2 in ANGLE mode, with BARO and HEADFREE disabled. The controller consumes external motion-capture/ArUco odometry and trajectory setpoints, then publishes RC commands through plutodrone.

The control chain is:
Position setpoint + velocity feedforward
                |
                v
       Outer position PI (world frame)
                |
        velocity setpoint (m/s)
                v
       Inner velocity PID (world frame)
                |
        acceleration command (m/s^2)
                v
       3D thrust-vectoring inversion
                |
        desired roll/pitch + thrust
                v
       MagisV2 RC expo inversion
                |
         Pluto RC PWM commands
No per-drone roll or pitch trim is applied. The controller maps the commanded attitude directly to the RC channels. Persistent drift is handled by the external position/velocity feedback loops, not by storing a drone-specific trim. trim_roll and trim_pitch message fields are transmitted as zero because they are part of the message interface; they are not used as controller offsets.
1. Package structure
src/pluto_trajectory_controller/
├── launch/
│   ├── controller.launch.py
│   ├── hover.launch.py
│   ├── move_x.launch.py
│   ├── circular_wave.launch.py
│   └── test_logger.launch.py
├── pluto_trajectory_controller/
│   ├── trajectory_controller_node.py  # Cascaded controller and RC mapping
│   ├── hover_planner.py
│   ├── move_x_planner.py
│   ├── circular_wave_planner.py
│   └── test_logger.py
├── package.xml
├── setup.py
└── README.md
2. ROS 2 interfaces
All interfaces are namespaced by drone_id (default 1).
Subscribed topics
Topic	Type	Purpose
/dN_odom	nav_msgs/msg/Odometry	External position (m) and world-frame linear velocity (m/s).
/dN_sensor_data	custom_msgs/msg/SensorMsg	Onboard yaw and battery telemetry.
/dN_trajectory_setpoint	nav_msgs/msg/Odometry	Desired position, feedforward velocity, and optional yaw.
/dN_arm	std_msgs/msg/Bool	Arm/disarm topic interface.


Published topics and service
Interface	Type	Purpose
/dN_drone_command	custom_msgs/msg/PlutoMsg	RC PWM and AUX commands to the Pluto interface.
/dN_armed	std_msgs/msg/Bool	Controller armed state.
/dN_arm	std_srvs/srv/SetBool	Arm/disarm service interface.


3. Controller parameters — actual Python defaults
These are the defaults declared in trajectory_controller_node.py. The launch files currently override drone_id and planner parameters only; they do not override the PID gains.
Parameter	Actual default	Meaning
control_rate_hz	50.0	Controller update rate (nominal dt = 0.02 s).
mass_kg	0.058	Mass used by thrust-vectoring calculation (kg).
kp_pos	[1.0, 1.0, 1.8]	Outer position proportional gains [x,y,z].
ki_pos	[0.04, 0.04, 0.10]	Outer position integral gains [x,y,z].
kp_vel	[2.0, 2.0, 4.0]	Inner velocity proportional gains [x,y,z].
ki_vel	[0.15, 0.15, 0.35]	Inner velocity integral gains [x,y,z].
kd_vel	[0.0, 0.0, 0.0]	Inner velocity derivative gains; currently disabled.
max_vel_xy	0.5	XY velocity-command magnitude limit (m/s).
max_vel_z	0.35	Z velocity-command limit (m/s).
max_angle_deg	12.0	Maximum commanded roll/pitch magnitude (deg).
magis_rc_rate	90	MagisV2 roll/pitch RC rate used for expo inversion.
magis_rc_expo	65	MagisV2 roll/pitch RC expo used for expo inversion.
rc_per_deg	5.0	Linear fallback scaling when magis_rc_rate <= 0.
roll_sign	1.0	Roll command sign convention. This is a coordinate/sign convention, not a trim.
rc_hover	1705	Hover-throttle baseline at v_bat_ref (µs).
v_bat_ref	4.00	Reference battery voltage (V).
k_bat_hover	280.0	Hover PWM compensation slope above the low-voltage knee (µs/V).
v_bat_knee	3.72	Low-voltage compensation knee (V).
k_bat_low_hover	450.0	Additional hover PWM compensation slope below the knee (µs/V).
rc_hover_min, rc_hover_max	1560, 1850	Effective hover PWM clamp.
bat_lpf_alpha	0.05	Battery-voltage low-pass filter coefficient.
k_thrust	800.0	Local thrust-to-PWM conversion slope (µs/N).
max_throttle_delta	150	Throttle command clamp around effective hover PWM (µs).
kp_yaw	4.0	Yaw proportional gain (µs/deg).
hold_yaw_at_arm	true	Hold heading captured at arming.
yaw_deadband_deg	2.0	Yaw error deadband (deg).
max_yaw_rc_delta	250	Maximum yaw RC deviation from 1500 µs.
yaw_rc_sign, yaw_sign	1.0, -1.0	Yaw RC and world-frame sign conventions.
rc_aux1, rc_aux2, rc_aux3	2000, 1500, 1000	MagisV2 mode switch values; verify against the firmware configuration before flight.
rc_aux4_arm, rc_aux4_disarm	1500, 1200	Arm/disarm AUX4 values.
require_sensors_to_arm	true	Require fresh odometry and IMU data before arming.
odom_timeout_sec, imu_timeout_sec	0.30, 0.50	Sensor freshness limits (s).
setpoint_timeout_sec	1.00	Setpoint freshness limit (s).
arm_warmup_sec	0.50	Arming warmup duration (s).
lost_throttle_offset	-20	Throttle offset from effective hover during configured sensor-loss hold (µs).
enable_failsafe	false	Enable firmware LAND failsafe on prolonged sensor loss.
failsafe_land_delay_sec	1.00	Sensor-loss delay before LAND (s).
failsafe_land_timeout_sec	6.0	LAND timeout before disarm (s).


Important: there are intentionally no roll_trim_deg or pitch_trim_deg parameters. Do not add per-drone trim values to launch files or YAML parameter files.
4. Control implementation
1. Outer position PI: err_pos = pos_d - pos_meas; position feedback plus planner velocity feedforward generates a world-frame velocity command.
2. Velocity limiting: XY command magnitude is limited by max_vel_xy; Z is limited by max_vel_z.
3. Inner velocity PID: velocity error generates world-frame acceleration demand. Derivative action is currently zero because differentiating vision-derived velocity can amplify noise.
4. Thrust-vectoring inversion: acceleration demand is rotated using measured yaw and converted into desired roll, pitch, and thrust.
5. RC mapping: desired attitude is clamped to max_angle_deg, passed through the inverse MagisV2 RC expo mapping, and published as PWM. No static attitude trim is added.
6. Battery compensation: effective hover PWM is adjusted using filtered battery voltage and the configured voltage model. This is a throttle baseline compensation, not an attitude trim.
The current implementation clamps the position and velocity integrator states, but does not yet implement full anti-windup tied to the velocity, attitude, and throttle saturations. This should be addressed before aggressive gain increases or high-speed trajectory testing.
5. Planners and launch commands
Run commands from the ROS 2 workspace after sourcing the ROS distribution and workspace install setup.
Hover and altitude hold
ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
X-axis step
ros2 launch pluto_trajectory_controller move_x.launch.py drone_id:=1 delta_x:=0.40 z_hover:=0.40
Circular / vertical sine-wave trajectory
ros2 launch pluto_trajectory_controller circular_wave.launch.py \
  drone_id:=1 radius:=0.45 z_center:=0.80 wave_amp:=0.15 omega:=0.65
Use wave_amp:=0.0 for a flat circular trajectory.
Controller only
ros2 launch pluto_trajectory_controller controller.launch.py drone_id:=1
This expects another node to publish /d1_trajectory_setpoint.
6. Recommended tuning and test sequence
Change one gain group at a time and retain the exact parameter file used for every flight.
1. Record a baseline hover and step-response flight with the current defaults.
2. Tune the inner velocity loop first while keeping the outer position gains fixed.
3. Tune the outer position proportional gains after the velocity loop is adequately damped.
4. Add or adjust integral action only after checking for constant bias and confirming saturation/anti-windup behavior.
5. Tune Z separately, using comparable battery voltage and payload conditions.
6. Validate with hover, positive/negative axis steps, square, circle, and sine trajectories.
For every run, compare per-axis MAE, RMSE, peak absolute error, settling time, overshoot, IAE, and ISE. Also inspect attitude/throttle saturation and battery voltage. Do not compare runs with materially different payloads, battery state, camera calibration, or localization quality as if they were identical experiments.

Flight safety: perform initial tuning at low speed and conservative altitude in a clear area, with a tested independent disarm/emergency-stop path and a spotter. Stop a test if the drone oscillates, saturates continuously, or localization becomes unreliable.
