#!/usr/bin/env python3
"""Offboard cascaded position-velocity trajectory controller for Pluto 1.2 (MagisV2).

Subscribes to per-drone localization odometry (position + velocity), raw IMU yaw
(relative to Magnetic North), and trajectory setpoints; runs the cascaded
Position-PI -> Velocity-PID -> 3D thrust-vectoring inversion; and publishes
1000-2000 us RC PWM commands via custom_msgs/msg/PlutoMsg to the official
Pluto ROS 2 interface.

v4 updates:
- Supports live mid-flight PID parameter updates via `ros2 param set`.
- Preserves learned velocity-integrator (int_vel) tilt/thrust compensation across
  brief odometry dropouts (< int_vel_hold_timeout_sec) so brief tag glitches do
  not reset trim to 1500/1500 and drift out of camera view.
- Sets default kp_vel[2] = 5.0 (winner from test_logger_45.csv).
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from custom_msgs.msg import PlutoMsg, SensorMsg


GRAVITY = 9.81


def wrap_angle_rad(angle: float) -> float:
    """Wrap an angle in radians to [-pi, pi]."""
    return float(math.atan2(math.sin(angle), math.cos(angle)))


def yaw_from_quaternion(q) -> float:
    """Extract yaw (radians) from a geometry_msgs/Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return float(math.atan2(siny_cosp, cosy_cosp))


class PlutoTrajectoryController(Node):
    """Per-drone cascaded trajectory controller publishing MagisV2 RC PWM."""

    def __init__(self):
        super().__init__('pluto_trajectory_controller')

        # --- Drone & loop parameters ---
        self.declare_parameter('drone_id', 1)
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('mass_kg', 0.058)

        # --- Cascaded PID gains (drone-agnostic: inner XY integral absorbs per-drone tilt bias) ---
        self.declare_parameter('kp_pos', [1.6, 1.6, 2.0])
        self.declare_parameter('ki_pos', [0.12, 0.12, 0.12])
        self.declare_parameter('kp_vel', [2.3, 2.3, 5.0])
        self.declare_parameter('ki_vel', [0.30, 0.30, 0.60])
        self.declare_parameter('kd_vel', [0.0, 0.0, 0.0])

        # --- MagisV2 ANGLE mode (BARO_MODE OFF) RC scaling ---
        # MagisV2 passes roll/pitch RC offsets through lookupPitchRollRC (rc_curves.cpp) before
        # computing desiredAngle = 2 * rcCommand (deci-deg), clamped by max_angle_inclination (200 = 20 deg).
        # With default rcRate8=90, rcExpo8=65, small sticks get ~3x attenuated (~0.066 deg/us instead of 0.2).
        # Setting magis_rc_rate > 0 inverts that curve accurately; <= 0 falls back to linear rc_per_deg.
        self.declare_parameter('rc_per_deg', 5.0)
        self.declare_parameter('magis_rc_rate', 90)
        self.declare_parameter('magis_rc_expo', 65)
        self.declare_parameter('max_angle_deg', 12.0)      # max commanded roll/pitch (was 20)
        # Attitude trim (deg) kept at 0.0 so the controller is drone-agnostic across units;
        # per-drone roll/pitch imbalance is learned automatically by the velocity integrator.
        self.declare_parameter('roll_trim_deg', 0.0)
        self.declare_parameter('pitch_trim_deg', 0.0)
        # Battery-compensated direct-thrust hover baseline (fitted across Logs 18 & 32-35, 3.78-4.24 V):
        # Normal range (>= v_bat_knee): rc_hover - k_bat_hover * (v - v_bat_ref) (~280 us/V)
        # Low-battery knee (< v_bat_knee): adds + k_bat_low_hover * (v_bat_knee - v)
        self.declare_parameter('rc_hover', 1730)
        self.declare_parameter('v_bat_ref', 4.00)
        self.declare_parameter('k_bat_hover', 280.0)
        self.declare_parameter('v_bat_knee', 3.72)
        self.declare_parameter('k_bat_low_hover', 450.0)
        self.declare_parameter('rc_hover_min', 1560)
        self.declare_parameter('rc_hover_max', 1850)
        self.declare_parameter('bat_lpf_alpha', 0.05)
        self.declare_parameter('k_thrust', 800.0)
        self.declare_parameter('kp_yaw', 4.0)

        # --- AUX channel values (MagisV2 Rx_ESP mode: RxConfig.cpp) ---
        # AUX1=2000 disables HEADFREE (1300-1700) & MAG (900-1300) so RPY stays in drone body frame
        # (critical when BARO_MODE is OFF because MagisV2 only latches headFreeModeHold when BOXBARO toggles!).
        # AUX2=1500 keeps DevMode active; AUX3=1000 keeps BARO_MODE OFF (direct thrust).
        self.declare_parameter('rc_aux1', 2000)
        self.declare_parameter('rc_aux2', 1500)
        self.declare_parameter('rc_aux3', 1000)
        self.declare_parameter('rc_aux4_arm', 1500)
        self.declare_parameter('rc_aux4_disarm', 1200)

        # --- Safety timeouts (seconds) ---
        self.declare_parameter('odom_timeout_sec', 0.30)
        self.declare_parameter('imu_timeout_sec', 0.50)
        self.declare_parameter('int_vel_hold_timeout_sec', 1.50)  # keep learned tilt compensation across brief tag dropouts
        self.declare_parameter('setpoint_timeout_sec', 1.00)
        self.declare_parameter('arm_warmup_sec', 0.50)
        self.declare_parameter('require_sensors_to_arm', True)   # refuse to arm without fresh odom AND IMU
        self.declare_parameter('lost_throttle_offset', -20)       # blind hold (tag/IMU lost): throttle = hover + this, so it eases down instead of climbing
        self.declare_parameter('enable_failsafe', False)          # False: never auto-LAND/disarm; hold level on sensor loss, resume when data returns
        self.declare_parameter('failsafe_land_delay_sec', 1.00)   # (only if enable_failsafe) hold hover this long before LAND
        self.declare_parameter('failsafe_land_timeout_sec', 6.0)
        self.declare_parameter('land_descent_speed', 0.25)        # m/s vertical descent speed using camera tracking
        self.declare_parameter('land_touchdown_z', 0.035)         # m above floor at which motors disarm on touchdown
        self.declare_parameter('land_timeout_sec', 8.0)           # max duration for precision landing before disarm
        # +1: rc_roll = 1500 + phi*rc_per_deg (standard RC: roll right = >1500). -1: original mapping.
        self.declare_parameter('roll_sign', 1.0)
        # Heading: keep the yaw the drone had when it was armed (ignores the yaw in the setpoint)
        # Yaw conventions (see README of the camera/world alignment):
        #   yaw_rc_sign: +1 -> rc_yaw = 1500 + kp_yaw*err (negative feedback if a higher rc_yaw raises the reported yaw,
        #                which is what a real flight log showed); -1 -> the original sign.
        #   yaw_sign:    +1 -> reported yaw increases counter-clockwise seen from above (assumed by the maths);
        #                -1 -> it increases clockwise (compass-like, matching MagisV2 SensorMsg.yaw).
        self.declare_parameter('yaw_rc_sign', 1.0)
        self.declare_parameter('yaw_sign', -1.0)
        self.declare_parameter('hold_yaw_at_arm', True)
        self.declare_parameter('yaw_deadband_deg', 2.0)      # no yaw command inside this error
        self.declare_parameter('max_yaw_rc_delta', 250)      # rc_yaw limited to 1500 +/- this (us)
        # Limits on the velocity the outer loop may ask for (m/s); <= 0 disables
        self.declare_parameter('max_vel_xy', 0.5)
        self.declare_parameter('max_vel_z', 0.50)
        self.declare_parameter('max_throttle_delta', 150)    # rc_throttle limited to rc_hover +/- this (us)

        self.drone_id = int(self.get_parameter('drone_id').value)
        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.m = float(self.get_parameter('mass_kg').value)

        self.kp_pos = np.array(self.get_parameter('kp_pos').value, dtype=np.float64)
        self.ki_pos = np.array(self.get_parameter('ki_pos').value, dtype=np.float64)
        self.kp_vel = np.array(self.get_parameter('kp_vel').value, dtype=np.float64)
        self.ki_vel = np.array(self.get_parameter('ki_vel').value, dtype=np.float64)
        self.kd_vel = np.array(self.get_parameter('kd_vel').value, dtype=np.float64)

        self.rc_per_deg = float(self.get_parameter('rc_per_deg').value)
        self.magis_rc_rate = int(self.get_parameter('magis_rc_rate').value)
        self.magis_rc_expo = int(self.get_parameter('magis_rc_expo').value)
        self.max_angle_deg = float(self.get_parameter('max_angle_deg').value)
        self.roll_trim_deg = float(self.get_parameter('roll_trim_deg').value)
        self.pitch_trim_deg = float(self.get_parameter('pitch_trim_deg').value)
        self.rc_hover = int(self.get_parameter('rc_hover').value)
        self.v_bat_ref = float(self.get_parameter('v_bat_ref').value)
        self.k_bat_hover = float(self.get_parameter('k_bat_hover').value)
        self.v_bat_knee = float(self.get_parameter('v_bat_knee').value)
        self.k_bat_low_hover = float(self.get_parameter('k_bat_low_hover').value)
        self.rc_hover_min = int(self.get_parameter('rc_hover_min').value)
        self.rc_hover_max = int(self.get_parameter('rc_hover_max').value)
        self.bat_lpf_alpha = float(self.get_parameter('bat_lpf_alpha').value)
        self.k_thrust = float(self.get_parameter('k_thrust').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)

        # Precompute MagisV2 lookupPitchRollRC table (rc_curves.cpp) for piecewise-linear inversion
        self.pitch_roll_lookup = [
            ((2500 + self.magis_rc_expo * (i * i - 25)) * i * self.magis_rc_rate) // 2500
            for i in range(7)
        ] if self.magis_rc_rate > 0 else None

        self.rc_aux1 = int(self.get_parameter('rc_aux1').value)
        self.rc_aux2 = int(self.get_parameter('rc_aux2').value)
        self.rc_aux3 = int(self.get_parameter('rc_aux3').value)
        self.rc_aux4_arm = int(self.get_parameter('rc_aux4_arm').value)
        self.rc_aux4_disarm = int(self.get_parameter('rc_aux4_disarm').value)

        self.odom_timeout = float(self.get_parameter('odom_timeout_sec').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_sec').value)
        self.int_vel_hold_timeout = float(self.get_parameter('int_vel_hold_timeout_sec').value)
        self.setpoint_timeout = float(self.get_parameter('setpoint_timeout_sec').value)
        self.arm_warmup_sec = float(self.get_parameter('arm_warmup_sec').value)
        self.require_sensors_to_arm = bool(self.get_parameter('require_sensors_to_arm').value)
        self.enable_failsafe = bool(self.get_parameter('enable_failsafe').value)
        self.lost_throttle_offset = int(self.get_parameter('lost_throttle_offset').value)
        self.failsafe_land_delay = float(self.get_parameter('failsafe_land_delay_sec').value)
        self.failsafe_land_timeout = float(self.get_parameter('failsafe_land_timeout_sec').value)
        self.land_descent_speed = max(0.05, float(self.get_parameter('land_descent_speed').value))
        self.land_touchdown_z = float(self.get_parameter('land_touchdown_z').value)
        self.land_timeout_sec = max(1.0, float(self.get_parameter('land_timeout_sec').value))
        self.roll_sign = 1.0 if float(self.get_parameter('roll_sign').value) >= 0.0 else -1.0
        self.yaw_rc_sign = 1.0 if float(self.get_parameter('yaw_rc_sign').value) >= 0.0 else -1.0
        self.yaw_sign = 1.0 if float(self.get_parameter('yaw_sign').value) >= 0.0 else -1.0
        self.hold_yaw_at_arm = bool(self.get_parameter('hold_yaw_at_arm').value)
        self.yaw_deadband_deg = float(self.get_parameter('yaw_deadband_deg').value)
        self.max_yaw_rc_delta = int(self.get_parameter('max_yaw_rc_delta').value)
        self.max_vel_xy = float(self.get_parameter('max_vel_xy').value)
        self.max_vel_z = float(self.get_parameter('max_vel_z').value)
        self.max_throttle_delta = int(self.get_parameter('max_throttle_delta').value)
        self.yaw_hold_pending = False

        # --- Controller internal state ---
        self.is_armed = False
        self.arm_start_time = None
        self.int_pos = np.zeros(3, dtype=np.float64)
        self.int_vel = np.zeros(3, dtype=np.float64)
        self.prev_err_vel = np.zeros(3, dtype=np.float64)

        self.pos_meas = np.zeros(3, dtype=np.float64)
        self.vel_meas = np.zeros(3, dtype=np.float64)
        self.yaw_meas = 0.0  # radians (raw Magnetic North from SensorMsg.yaw)
        self.bat_filt = None  # initialized on first valid IMU battery reading

        self.pos_d = np.zeros(3, dtype=np.float64)
        self.vel_d = np.zeros(3, dtype=np.float64)
        self.yaw_d = 0.0

        self.last_odom_time = None
        self.last_imu_time = None
        self.last_setpoint_time = None
        self.sensor_loss_start = None
        self.failsafe_landing = False
        self.failsafe_land_start = None
        self.last_land_cmd_sent = None
        self.precision_landing = False
        self.precision_land_start = None
        self.land_x = 0.0
        self.land_y = 0.0
        self.land_z_start = 0.0

        # Enable mid-flight PID tuning via `ros2 param set`
        self.add_on_set_parameters_callback(self._on_parameters_set)

        # --- Topic & service names ---
        prefix = f'/d{self.drone_id}'
        self.odom_topic = f'{prefix}_odom'
        self.imu_topic = f'{prefix}_sensor_data'
        self.setpoint_topic = f'{prefix}_trajectory_setpoint'
        self.cmd_topic = f'{prefix}_drone_command'
        self.arm_name = f'{prefix}_arm'
        self.armed_status_topic = f'{prefix}_armed'

        self.sub_odom = self.create_subscription(
            Odometry, self.odom_topic, self._odom_cb, 10
        )
        self.sub_imu = self.create_subscription(
            SensorMsg, self.imu_topic, self._imu_cb, 10
        )
        self.sub_setpoint = self.create_subscription(
            Odometry, self.setpoint_topic, self._setpoint_cb, 10
        )
        self.sub_arm = self.create_subscription(
            Bool, self.arm_name, self._arm_topic_cb, 10
        )
        self.sub_land = self.create_subscription(
            Bool, f'{prefix}_land', self._land_topic_cb, 10
        )
        self.srv_arm = self.create_service(
            SetBool, self.arm_name, self._arm_srv_cb
        )
        self.pub_cmd = self.create_publisher(PlutoMsg, self.cmd_topic, 10)
        self.pub_armed = self.create_publisher(Bool, self.armed_status_topic, 10)

        self.timer = self.create_timer(self.dt, self._control_loop)
        self.get_logger().info(
            f'PlutoTrajectoryController started for drone_id={self.drone_id} | '
            f'odom={self.odom_topic}, imu={self.imu_topic}, '
            f'setpoint={self.setpoint_topic} -> cmd={self.cmd_topic} '
            f'(DISARMED, call {self.arm_name} to arm)'
        )

    def _on_parameters_set(self, params):
        """Apply live parameter changes mid-flight."""
        array_attrs = {
            'kp_pos': 'kp_pos',
            'ki_pos': 'ki_pos',
            'kp_vel': 'kp_vel',
            'ki_vel': 'ki_vel',
            'kd_vel': 'kd_vel',
        }
        for p in params:
            if p.name in array_attrs:
                try:
                    arr = np.array(p.value, dtype=np.float64)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False, reason=f'{p.name} must be a 3-element numeric array'
                    )
                if arr.shape != (3,) or not np.all(np.isfinite(arr)):
                    return SetParametersResult(
                        successful=False, reason=f'{p.name} must have 3 finite elements'
                    )
                setattr(self, array_attrs[p.name], arr)
                if p.name == 'ki_pos':
                    self.int_pos = np.where(arr == 0.0, 0.0, self.int_pos)
                elif p.name == 'ki_vel':
                    self.int_vel = np.where(arr == 0.0, 0.0, self.int_vel)
                self.get_logger().info(f'Updated {p.name} -> {arr.tolist()}')
            elif p.name == 'kp_yaw':
                try:
                    val = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason='kp_yaw must be numeric')
                if not math.isfinite(val):
                    return SetParametersResult(successful=False, reason='kp_yaw must be finite')
                self.kp_yaw = val
                self.get_logger().info(f'Updated kp_yaw -> {val}')
            elif p.name == 'int_vel_hold_timeout_sec':
                self.int_vel_hold_timeout = float(p.value)
            elif p.name == 'lost_throttle_offset':
                self.lost_throttle_offset = int(p.value)
            elif p.name == 'max_vel_xy':
                self.max_vel_xy = float(p.value)
            elif p.name == 'max_vel_z':
                self.max_vel_z = float(p.value)
        return SetParametersResult(successful=True)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _reset_integrators(self, keep_vel_int: bool = False):
        self.int_pos.fill(0.0)
        self.prev_err_vel.fill(0.0)
        if not keep_vel_int:
            self.int_vel.fill(0.0)

    def _set_armed(self, arm: bool):
        if arm and not self.is_armed:
            if self.require_sensors_to_arm:
                t_now = self._now_sec()
                odom_ok = self.last_odom_time is not None and (t_now - self.last_odom_time) <= self.odom_timeout
                imu_ok = self.last_imu_time is not None and (t_now - self.last_imu_time) <= self.imu_timeout
                if not (odom_ok and imu_ok):
                    self.get_logger().error(
                        f'Drone {self.drone_id}: REFUSING TO ARM - '
                        f'odom {"ok" if odom_ok else "MISSING/STALE"} ({self.odom_topic}), '
                        f'IMU {"ok" if imu_ok else "MISSING/STALE"} ({self.imu_topic}). '
                        f'Check with: ros2 topic hz <topic>')
                    self.pub_armed.publish(Bool(data=False))
                    return
            self._reset_integrators(keep_vel_int=False)
            self.sensor_loss_start = None
            self.failsafe_landing = False
            self.failsafe_land_start = None
            self.last_land_cmd_sent = None
            self.precision_landing = False
            self.precision_land_start = None
            self.arm_start_time = self._now_sec()
            if self.last_odom_time is not None:
                self.pos_d = self.pos_meas.copy()
                self.vel_d.fill(0.0)
            self.is_armed = True
            self.yaw_hold_pending = self.hold_yaw_at_arm
            if (self.yaw_hold_pending and self.last_imu_time is not None
                    and (self._now_sec() - self.last_imu_time) <= self.imu_timeout):
                self.yaw_d = self.yaw_meas
                self.yaw_hold_pending = False
                self.get_logger().info(
                    f'Drone {self.drone_id}: holding heading {math.degrees(self.yaw_d) % 360.0:.0f} deg')
            self.pub_armed.publish(Bool(data=True))
            self.get_logger().info(f'Drone {self.drone_id} ARMING (holding 1000 us throttle for {self.arm_warmup_sec:.2f}s)')
        elif not arm and self.is_armed:
            self.is_armed = False
            self.arm_start_time = None
            self.sensor_loss_start = None
            self.failsafe_landing = False
            self.failsafe_land_start = None
            self.last_land_cmd_sent = None
            self.precision_landing = False
            self.precision_land_start = None
            self._reset_integrators(keep_vel_int=False)
            self.pub_armed.publish(Bool(data=False))
            self.get_logger().info(f'Drone {self.drone_id} DISARMED')

    def _arm_topic_cb(self, msg: Bool):
        self._set_armed(bool(msg.data))

    def _arm_srv_cb(self, request: SetBool.Request, response: SetBool.Response):
        self._set_armed(bool(request.data))
        response.success = (self.is_armed == bool(request.data))
        response.message = f'Drone {self.drone_id} {"armed" if self.is_armed else "disarmed"}'
        return response

    def _land_topic_cb(self, msg: Bool):
        if msg.data and self.is_armed and not self.precision_landing and not self.failsafe_landing:
            now = self._now_sec()
            self.precision_landing = True
            self.precision_land_start = now
            # Lock current XY so the drone drops straight down from where SPACE was pressed
            if self.last_odom_time is not None and (now - self.last_odom_time) <= self.odom_timeout:
                self.land_x = float(self.pos_meas[0])
                self.land_y = float(self.pos_meas[1])
                self.land_z_start = float(self.pos_meas[2])
            else:
                self.land_x = float(self.pos_d[0])
                self.land_y = float(self.pos_d[1])
                self.land_z_start = float(self.pos_d[2])
            self.get_logger().info(
                f'Drone {self.drone_id}: precision LAND triggered at '
                f'({self.land_x:.2f}, {self.land_y:.2f}, {self.land_z_start:.2f}) m '
                f'at {self.land_descent_speed:.2f} m/s'
            )

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos_meas = np.array([p.x, p.y, p.z], dtype=np.float64)
        self.vel_meas = np.array([v.x, v.y, v.z], dtype=np.float64)
        self.last_odom_time = self._now_sec()

    def _imu_cb(self, msg: SensorMsg):
        # SensorMsg.yaw is raw heading in degrees (0..359) relative to Magnetic North
        self.yaw_meas = wrap_angle_rad(math.radians(float(msg.yaw)))
        v = float(msg.battery)
        if 2.8 <= v <= 4.5 and math.isfinite(v):
            if self.bat_filt is None:
                self.bat_filt = v
            else:
                a = min(max(self.bat_lpf_alpha, 0.001), 1.0)
                self.bat_filt = a * v + (1.0 - a) * self.bat_filt
        self.last_imu_time = self._now_sec()

    def _effective_rc_hover(self) -> int:
        """Piecewise battery-compensated hover throttle (us): rises as voltage drops."""
        v = self.v_bat_ref if self.bat_filt is None else self.bat_filt
        raw = self.rc_hover - self.k_bat_hover * (v - self.v_bat_ref)
        if v < self.v_bat_knee:
            raw += self.k_bat_low_hover * (self.v_bat_knee - v)
        return int(np.clip(round(raw), self.rc_hover_min, self.rc_hover_max))

    def _setpoint_cb(self, msg: Odometry):
        if self.precision_landing:
            return
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos_d = np.array([p.x, p.y, p.z], dtype=np.float64)
        self.vel_d = np.array([v.x, v.y, v.z], dtype=np.float64)
        if not self.hold_yaw_at_arm:
            self.yaw_d = yaw_from_quaternion(msg.pose.pose.orientation)
        self.last_setpoint_time = self._now_sec()

    def _accel_world_to_attitude_thrust(self, ax: float, ay: float, az: float):
        """Convert world-frame desired acceleration (m/s^2) to (phi_d, theta_d, thrust_d)."""
        az_eff = max(float(az), -0.8 * GRAVITY)
        yaw_world = self.yaw_sign * self.yaw_meas      # nose direction, counter-clockwise from world +X
        c_yaw = math.cos(yaw_world)
        s_yaw = math.sin(yaw_world)
        a_fwd = ax * c_yaw + ay * s_yaw
        a_left = -ax * s_yaw + ay * c_yaw

        D = max(math.sqrt(a_fwd**2 + a_left**2 + (az_eff + GRAVITY)**2), 1e-6)
        theta_d = math.asin(max(-1.0, min(1.0, a_fwd / D)))
        phi_d = math.atan2(-a_left, az_eff + GRAVITY)
        thrust_d = self.m * D
        return phi_d, theta_d, thrust_d

    def _compute_attitude_thrust(self):
        """Cascaded Position-PI -> Velocity-PID -> 3D thrust-vectoring inversion."""
        # 1. Outer Position PI + Feedforward Velocity (World Frame)
        err_pos = self.pos_d - self.pos_meas
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -0.6, 0.6)
        v_cmd = self.vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos
        v_xy = float(np.hypot(v_cmd[0], v_cmd[1]))
        if self.max_vel_xy > 0.0 and v_xy > self.max_vel_xy:
            v_cmd[0] *= self.max_vel_xy / v_xy
            v_cmd[1] *= self.max_vel_xy / v_xy
        if self.max_vel_z > 0.0:
            v_cmd[2] = float(np.clip(v_cmd[2], -self.max_vel_z, self.max_vel_z))

        # 2. Inner Velocity PID -> Global Acceleration
        # Clamp allows up to 0.25 * 2.5 = 0.625 m/s^2 (~3.6 deg) of automatic per-drone tilt compensation
        err_vel = v_cmd - self.vel_meas
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -2.5, 2.5)
        der_vel = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel

        ax, ay, az = (
            self.kp_vel * err_vel
            + self.ki_vel * self.int_vel
            + self.kd_vel * der_vel
        )

        return self._accel_world_to_attitude_thrust(float(ax), float(ay), float(az))

    def _angle_deg_to_rc_delta(self, angle_deg: float) -> float:
        """Convert desired tilt angle (deg) to MagisV2 RC offset (us) inverting lookupPitchRollRC."""
        if self.pitch_roll_lookup is None:
            return angle_deg * self.rc_per_deg
        sign = 1.0 if angle_deg >= 0.0 else -1.0
        # desiredAngle (deci-deg) = 2 * rcCommand => 5.0 rcCommand units per deg
        target_cmd = abs(angle_deg) * 5.0
        tbl = self.pitch_roll_lookup
        for i in range(len(tbl) - 1):
            lo, hi = tbl[i], tbl[i + 1]
            if target_cmd <= hi and hi > lo:
                frac = (target_cmd - lo) / float(hi - lo)
                return sign * (i * 100.0 + frac * 100.0)
        return sign * 500.0

    def _to_magis_rc(self, phi_d: float, theta_d: float, thrust_d: float):
        """Map physical attitude (rad) & thrust (N) to MagisV2 1000-2000 us RC PWM."""
        hover_pwm = self._effective_rc_hover()
        if not np.all(np.isfinite([phi_d, theta_d, thrust_d, self.yaw_meas])):
            return 1500, 1500, hover_pwm, 1500

        phi_deg = max(-self.max_angle_deg, min(self.max_angle_deg, math.degrees(phi_d) + self.roll_trim_deg))
        theta_deg = max(-self.max_angle_deg, min(self.max_angle_deg, math.degrees(theta_d) + self.pitch_trim_deg))

        rc_roll = int(np.clip(round(1500.0 + self.roll_sign * self._angle_deg_to_rc_delta(phi_deg)), 1000, 2000))
        rc_pitch = int(np.clip(round(1500.0 + self._angle_deg_to_rc_delta(theta_deg)), 1000, 2000))
        rc_throttle = int(
            np.clip(round(hover_pwm + self.k_thrust * (thrust_d - self.m * GRAVITY)),
                    max(1000, hover_pwm - self.max_throttle_delta),
                    min(2000, hover_pwm + self.max_throttle_delta))
        )

        yaw_err_deg = math.degrees(wrap_angle_rad(self.yaw_d - self.yaw_meas))
        if abs(yaw_err_deg) < self.yaw_deadband_deg:
            yaw_err_deg = 0.0
        rc_yaw = int(np.clip(round(1500.0 + self.yaw_rc_sign * self.kp_yaw * yaw_err_deg),
                             1500 - self.max_yaw_rc_delta, 1500 + self.max_yaw_rc_delta))

        return rc_roll, rc_pitch, rc_throttle, rc_yaw

    def _publish_pluto_msg(
        self,
        rc_roll: int,
        rc_pitch: int,
        rc_throttle: int,
        rc_yaw: int,
        armed: bool,
        command_type: int = 0,
        rc_aux3_override: int | None = None,
    ):
        msg = PlutoMsg()
        msg.rc_roll = int(rc_roll)
        msg.rc_pitch = int(rc_pitch)
        msg.rc_yaw = int(rc_yaw)
        msg.rc_throttle = int(rc_throttle)
        msg.rc_aux1 = self.rc_aux1
        msg.rc_aux2 = self.rc_aux2
        msg.rc_aux3 = self.rc_aux3 if rc_aux3_override is None else int(rc_aux3_override)
        msg.rc_aux4 = self.rc_aux4_arm if armed else self.rc_aux4_disarm
        msg.pluto_index = self.drone_id
        msg.command_type = int(command_type)
        msg.trim_roll = 0
        msg.trim_pitch = 0
        msg.is_auto_pilot_on = False
        self.pub_cmd.publish(msg)

    def _run_failsafe_land(self, now: float):
        """Send firmware LAND (command_type=2) with BARO_MODE ON until touchdown timeout, then disarm."""
        if not self.failsafe_landing:
            self.failsafe_landing = True
            self.failsafe_land_start = now
            self.last_land_cmd_sent = None
            self.get_logger().error(
                f'Drone {self.drone_id}: localization/IMU lost > {self.failsafe_land_delay:.2f}s '
                '-> triggering firmware LAND failsafe (command_type=2, BARO ON)'
            )

        land_elapsed = now - self.failsafe_land_start
        if self.failsafe_land_timeout > 0.0 and land_elapsed >= self.failsafe_land_timeout:
            self.get_logger().info(
                f'Drone {self.drone_id}: firmware LAND failsafe finished ({land_elapsed:.1f}s) -> DISARMING'
            )
            self._set_armed(False)
            self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
            return

        # Re-send LAND every 0.25s in case a UDP packet drops; MagisV2 ignores duplicates once isLanding=true.
        cmd_type = 0
        if self.last_land_cmd_sent is None or (now - self.last_land_cmd_sent) >= 0.25:
            cmd_type = 2
            self.last_land_cmd_sent = now
        self._publish_pluto_msg(
            1500, 1500, 1500, 1500,
            armed=True, command_type=cmd_type, rc_aux3_override=1500,
        )

    def _control_loop(self):
        if not self.is_armed:
            self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
            return

        now = self._now_sec()
        # MagisV2 requires rc_throttle <= mincheck (~1000 us) while rc_aux4 = 1500 to arm
        if self.arm_start_time is not None and (now - self.arm_start_time) < self.arm_warmup_sec:
            self._reset_integrators(keep_vel_int=False)
            self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=True)
            return

        if self.failsafe_landing:
            self._reset_integrators(keep_vel_int=False)
            self._run_failsafe_land(now)
            return

        odom_ok = self.last_odom_time is not None and (now - self.last_odom_time) <= self.odom_timeout
        imu_ok = self.last_imu_time is not None and (now - self.last_imu_time) <= self.imu_timeout

        if not (odom_ok and imu_ok):
            if self.precision_landing:
                self.precision_landing = False
                self._reset_integrators(keep_vel_int=False)
                self._run_failsafe_land(now)
                return
            if self.sensor_loss_start is None:
                self.sensor_loss_start = now
                self.get_logger().warn(
                    f'Drone {self.drone_id}: waiting/lost odom_ok={odom_ok}, imu_ok={imu_ok}; holding before LAND'
                )
            loss_dur = now - self.sensor_loss_start
            keep_vel_int = imu_ok and (loss_dur < self.int_vel_hold_timeout)
            self._reset_integrators(keep_vel_int=keep_vel_int)

            if (not self.enable_failsafe) or loss_dur < self.failsafe_land_delay:
                if keep_vel_int:
                    # Maintain learned per-drone tilt & thrust trim while blind to position
                    ax_hold, ay_hold, az_hold = self.ki_vel * self.int_vel
                    phi_h, theta_h, thrust_h = self._accel_world_to_attitude_thrust(
                        float(ax_hold), float(ay_hold), float(az_hold)
                    )
                    rc_r, rc_p, rc_t_base, rc_y = self._to_magis_rc(phi_h, theta_h, thrust_h)
                    rc_t = max(1000, rc_t_base + self.lost_throttle_offset)
                    self._publish_pluto_msg(rc_r, rc_p, rc_t, rc_y, armed=True)
                else:
                    loss_throttle = max(1000, self._effective_rc_hover() + self.lost_throttle_offset)
                    self._publish_pluto_msg(1500, 1500, loss_throttle, 1500, armed=True)
            else:
                self._run_failsafe_land(now)
            return

        self.sensor_loss_start = None

        if self.yaw_hold_pending:
            self.yaw_d = self.yaw_meas
            self.yaw_hold_pending = False
            self.get_logger().info(
                f'Drone {self.drone_id}: holding heading {math.degrees(self.yaw_d) % 360.0:.0f} deg')

        if self.precision_landing:
            land_elapsed = now - self.precision_land_start
            z_target = self.land_z_start - self.land_descent_speed * land_elapsed
            touched_down = (
                (self.pos_meas[2] <= self.land_touchdown_z and (land_elapsed >= 0.25 or self.land_z_start <= self.land_touchdown_z))
                or z_target <= -0.03
                or land_elapsed >= self.land_timeout_sec
            )
            if touched_down:
                self.get_logger().info(
                    f'Drone {self.drone_id}: precision LAND touchdown at z={self.pos_meas[2]:.3f} m '
                    f'({land_elapsed:.1f} s) -> DISARMING'
                )
                self._set_armed(False)
                self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
                return
            self.pos_d = np.array([self.land_x, self.land_y, z_target], dtype=np.float64)
            self.vel_d = np.array([0.0, 0.0, -self.land_descent_speed], dtype=np.float64)
        else:
            # If setpoints have timed out or not yet arrived, hold current position with zero velocity
            setpoint_ok = (
                self.last_setpoint_time is not None
                and (now - self.last_setpoint_time) <= self.setpoint_timeout
            )
            if not setpoint_ok:
                self.vel_d.fill(0.0)

        phi_d, theta_d, thrust_d = self._compute_attitude_thrust()
        rc_r, rc_p, rc_t, rc_y = self._to_magis_rc(phi_d, theta_d, thrust_d)
        self._publish_pluto_msg(rc_r, rc_p, rc_t, rc_y, armed=True)


def main(args=None):
    rclpy.init(args=args)
    node = PlutoTrajectoryController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node._set_armed(False)
        if rclpy.ok():
            node._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
