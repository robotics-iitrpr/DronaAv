#!/usr/bin/env python3
"""Offboard cascaded position-velocity trajectory controller for Pluto 1.2 (MagisV2).

Subscribes to per-drone localization odometry (position + velocity), raw IMU yaw
(relative to Magnetic North), and trajectory setpoints; runs the cascaded
Position-PI -> Velocity-PID -> 3D thrust-vectoring inversion; and publishes
1000-2000 us RC PWM commands via custom_msgs/msg/PlutoMsg to the official
Pluto ROS 2 interface.

v4 updates (merged from origin/controller_node + swarm-gcs safety hooks):
- Supports live mid-flight PID parameter updates via ROS 2 SetParameters
  (including ki_pos/ki_vel zero-reset, kp_yaw, max_vel_*, bypass_odom_to_arm).
- Preserves learned velocity-integrator (int_vel) tilt/thrust compensation across
  brief odometry dropouts (< int_vel_hold_timeout_sec) so brief tag glitches do
  not reset trim to 1500/1500 and drift out of camera view.
- Sets drone-agnostic trims (0.0 deg), default kp_pos=[1.6, 1.6, 2.0], kp_vel=[2.3, 2.3, 5.0], rc_hover=1730.
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty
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
        self.declare_parameter('kp_pos', [1.6, 1.6, 2.5])
        self.declare_parameter('ki_pos', [0.12, 0.12, 0.12])
        self.declare_parameter('kp_vel', [2.3, 2.3, 6.0])
        self.declare_parameter('ki_vel', [0.30, 0.30, 0.60])
        self.declare_parameter('kd_vel', [0.0, 0.0, 0.15])
        # Soft position box deadband + extra inner-box XY velocity braking (anti-jitter hover)
        self.declare_parameter('pos_deadband_xy', 0.05)            # m (0 disables XY soft box)
        self.declare_parameter('pos_deadband_z', 0.0)              # m (0 disables Z soft box; bypassed in landing)
        self.declare_parameter('pos_deadband_inner_scale', 0.20)   # 0..1 residual position pull at center
        self.declare_parameter('vel_brake_gain', 1.25)             # >=1.0 extra XY velocity damping inside box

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
        self.declare_parameter('rc_hover_max', 1900)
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
        self.declare_parameter('bypass_odom_to_arm', False)      # GCS No-Cam Arm switch: allow in-place arm with IMU only
        self.declare_parameter('no_odom_arm_throttle_pwm', 1000) # Safe ground-idle throttle (us) when armed with bypass_odom_to_arm & no odom
        self.declare_parameter('require_takeoff_to_fly', False)  # Optional: hold idle_arm_throttle_pwm until /swarm/takeoff
        self.declare_parameter('idle_arm_throttle_pwm', 1150)    # Low-spin ground idle throttle (us) while armed & waiting for Takeoff (no flight)
        self.declare_parameter('lost_throttle_offset', -45)       # blind hold (tag/IMU lost): throttle = hover + this, so it eases down instead of climbing
        self.declare_parameter('enable_failsafe', True)           # True: on sensor loss > failsafe_land_delay_sec, trigger BARO LAND and disarm
        self.declare_parameter('failsafe_land_delay_sec', 1.00)   # hold blind trim this long before firmware LAND
        self.declare_parameter('failsafe_land_timeout_sec', 6.0)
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
        self.declare_parameter('use_odom_yaw', True)        # True: use /dN_odom optical ArUco yaw instead of SensorMsg.yaw
        self.declare_parameter('hold_yaw_at_arm', True)
        self.declare_parameter('yaw_deadband_deg', 2.0)      # no yaw command inside this error
        self.declare_parameter('max_yaw_rc_delta', 250)      # rc_yaw limited to 1500 +/- this (us)
        # Limits on the velocity the outer loop may ask for (m/s); <= 0 disables
        self.declare_parameter('max_vel_xy', 0.5)
        self.declare_parameter('max_vel_z', 0.50)
        self.declare_parameter('max_throttle_delta', 220)    # rc_throttle limited to rc_hover +/- this (us)
        self.declare_parameter('land_speed_mps', 0.28)       # gentle monotonic descent speed for /dN_land & /swarm/land
        self.declare_parameter('land_floor_z', 0.06)         # touchdown height (m) for clean auto-disarm
        self.declare_parameter('land_touchdown_hold_sec', 0.30)
        self.declare_parameter('land_max_duration_sec', 12.0)

        self.drone_id = int(self.get_parameter('drone_id').value)
        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.m = float(self.get_parameter('mass_kg').value)

        self.kp_pos = np.array(self.get_parameter('kp_pos').value, dtype=np.float64)
        self.ki_pos = np.array(self.get_parameter('ki_pos').value, dtype=np.float64)
        self.kp_vel = np.array(self.get_parameter('kp_vel').value, dtype=np.float64)
        self.ki_vel = np.array(self.get_parameter('ki_vel').value, dtype=np.float64)
        self.kd_vel = np.array(self.get_parameter('kd_vel').value, dtype=np.float64)
        self.pos_deadband_xy = max(0.0, float(self.get_parameter('pos_deadband_xy').value))
        self.pos_deadband_z = max(0.0, float(self.get_parameter('pos_deadband_z').value))
        self.pos_deadband_inner_scale = float(
            np.clip(float(self.get_parameter('pos_deadband_inner_scale').value), 0.0, 1.0)
        )
        self.vel_brake_gain = max(1.0, float(self.get_parameter('vel_brake_gain').value))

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
        self.bypass_odom_to_arm = bool(self.get_parameter('bypass_odom_to_arm').value)
        self.no_odom_arm_throttle_pwm = int(np.clip(int(self.get_parameter('no_odom_arm_throttle_pwm').value), 1000, 1350))
        self.require_takeoff_to_fly = bool(self.get_parameter('require_takeoff_to_fly').value)
        self.idle_arm_throttle_pwm = int(np.clip(int(self.get_parameter('idle_arm_throttle_pwm').value), 1000, 1300))
        self.enable_failsafe = bool(self.get_parameter('enable_failsafe').value)
        self.lost_throttle_offset = int(self.get_parameter('lost_throttle_offset').value)
        self.failsafe_land_delay = float(self.get_parameter('failsafe_land_delay_sec').value)
        self.failsafe_land_timeout = float(self.get_parameter('failsafe_land_timeout_sec').value)
        self.roll_sign = 1.0 if float(self.get_parameter('roll_sign').value) >= 0.0 else -1.0
        self.yaw_rc_sign = 1.0 if float(self.get_parameter('yaw_rc_sign').value) >= 0.0 else -1.0
        self.yaw_sign = 1.0 if float(self.get_parameter('yaw_sign').value) >= 0.0 else -1.0
        self.use_odom_yaw = bool(self.get_parameter('use_odom_yaw').value)
        self.hold_yaw_at_arm = bool(self.get_parameter('hold_yaw_at_arm').value)
        self.yaw_deadband_deg = float(self.get_parameter('yaw_deadband_deg').value)
        self.max_yaw_rc_delta = int(self.get_parameter('max_yaw_rc_delta').value)
        self.max_vel_xy = float(self.get_parameter('max_vel_xy').value)
        self.max_vel_z = float(self.get_parameter('max_vel_z').value)
        self.max_throttle_delta = int(self.get_parameter('max_throttle_delta').value)
        self.land_speed_mps = max(0.08, float(self.get_parameter('land_speed_mps').value))
        self.land_floor_z = float(self.get_parameter('land_floor_z').value)
        self.land_touchdown_hold_sec = max(0.1, float(self.get_parameter('land_touchdown_hold_sec').value))
        self.land_max_duration_sec = max(2.0, float(self.get_parameter('land_max_duration_sec').value))
        self.yaw_hold_pending = False

        # --- Controller internal state ---
        self.is_armed = False
        self.flight_authorized = not self.require_takeoff_to_fly
        self.arm_start_time = None
        self.operator_landing = False
        self.operator_land_start = None
        self.operator_land_xy = np.zeros(2, dtype=np.float64)
        self.operator_land_z0 = 0.0
        self.touchdown_since = None
        self.int_pos = np.zeros(3, dtype=np.float64)
        self.int_vel = np.zeros(3, dtype=np.float64)
        self.prev_err_vel = np.zeros(3, dtype=np.float64)
        self.der_vel_filt = np.zeros(3, dtype=np.float64)
        self.der_vel_lpf_alpha = 0.25
        self.throttle_sat_dir = 0  # -1 = lower clamp, 0 = unsaturated, +1 = upper clamp

        self.pos_meas = np.zeros(3, dtype=np.float64)
        self.vel_meas = np.zeros(3, dtype=np.float64)
        self.yaw_meas = 0.0  # radians (raw Magnetic North from SensorMsg.yaw)
        self.odom_yaw_meas = 0.0  # radians (world CCW nose angle from /dN_odom quaternion)
        self.imu_to_world_offset = None  # continuous compass->world offset for brief odom dropouts
        self.bat_filt = None  # initialized on first valid IMU battery reading

        self.pos_d = np.zeros(3, dtype=np.float64)
        self.vel_d = np.zeros(3, dtype=np.float64)
        self.yaw_d = 0.0

        self.last_odom_time = None
        self.last_odom_yaw_time = None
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
        self.land_topic = f'{prefix}_land'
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
            Empty, self.land_topic, self._land_cb, 10
        )
        self.sub_swarm_land = self.create_subscription(
            Empty, '/swarm/land', self._land_cb, 10
        )
        self.sub_swarm_takeoff = self.create_subscription(
            Empty, '/swarm/takeoff', self._takeoff_cb, 10
        )
        self.sub_swarm_start_wave = self.create_subscription(
            Empty, '/swarm/start_wave', self._takeoff_cb, 10
        )
        self.sub_drone_takeoff = self.create_subscription(
            Empty, f'{prefix}_takeoff', self._takeoff_cb, 10
        )
        self.sub_estop = self.create_subscription(
            Empty, '/swarm/emergency_stop', self._estop_cb, 10
        )
        self.sub_bypass_loc = self.create_subscription(
            Bool, '/swarm/bypass_localization', self._bypass_loc_cb, 10
        )
        self.sub_drone_bypass_loc = self.create_subscription(
            Bool, f'{prefix}_bypass_localization', self._bypass_loc_cb, 10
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

    def _on_parameters_set(self, parameters):
        """Validate and apply live mid-flight parameter updates atomically."""
        array_updates = {}
        scalar_updates = {}
        for p in parameters:
            if p.name in ('kp_pos', 'ki_pos', 'kp_vel', 'ki_vel', 'kd_vel'):
                try:
                    arr = np.asarray(p.value, dtype=np.float64)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{p.name} must contain three numeric X/Y/Z values',
                    )
                if arr.shape != (3,) or not np.all(np.isfinite(arr)):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{p.name} must contain three finite X/Y/Z values',
                    )
                array_updates[p.name] = arr
            elif p.name in (
                'kp_yaw', 'int_vel_hold_timeout_sec', 'max_vel_xy', 'max_vel_z',
                'pos_deadband_xy', 'pos_deadband_z', 'pos_deadband_inner_scale', 'vel_brake_gain',
            ):
                try:
                    val = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{p.name} must be numeric',
                    )
                if not math.isfinite(val):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{p.name} must be finite',
                    )
                if p.name in ('pos_deadband_xy', 'pos_deadband_z'):
                    val = max(0.0, val)
                elif p.name == 'pos_deadband_inner_scale':
                    val = float(np.clip(val, 0.0, 1.0))
                elif p.name == 'vel_brake_gain':
                    val = max(1.0, val)
                scalar_updates[p.name] = val
            elif p.name == 'lost_throttle_offset':
                try:
                    scalar_updates['lost_throttle_offset'] = int(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='lost_throttle_offset must be an integer',
                    )
            elif p.name == 'bypass_odom_to_arm':
                scalar_updates['bypass_odom_to_arm'] = bool(p.value)
            elif p.name == 'no_odom_arm_throttle_pwm':
                try:
                    scalar_updates['no_odom_arm_throttle_pwm'] = int(
                        np.clip(int(p.value), 1000, 1350)
                    )
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='no_odom_arm_throttle_pwm must be an integer',
                    )
            elif p.name == 'idle_arm_throttle_pwm':
                try:
                    scalar_updates['idle_arm_throttle_pwm'] = int(
                        np.clip(int(p.value), 1000, 1300)
                    )
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='idle_arm_throttle_pwm must be an integer',
                    )
            elif p.name == 'require_takeoff_to_fly':
                scalar_updates['require_takeoff_to_fly'] = bool(p.value)
            elif p.name == 'use_odom_yaw':
                scalar_updates['use_odom_yaw'] = bool(p.value)

        # Only mutate internal state after all parameters passed validation.
        for name, arr in array_updates.items():
            setattr(self, name, arr)
            if name == 'ki_pos':
                self.int_pos = np.where(arr == 0.0, 0.0, self.int_pos)
            elif name == 'ki_vel':
                self.int_vel = np.where(arr == 0.0, 0.0, self.int_vel)
            self.get_logger().info(f'Updated {name} -> {arr.tolist()}')
        for name, val in scalar_updates.items():
            attr = 'int_vel_hold_timeout' if name == 'int_vel_hold_timeout_sec' else name
            setattr(self, attr, val)
            if name == 'kp_yaw':
                self.get_logger().info(f'Updated kp_yaw -> {val}')
            elif name == 'use_odom_yaw':
                if self.is_armed and self.hold_yaw_at_arm:
                    self.yaw_d = self._current_yaw_world()
                self.get_logger().info(f'Updated use_odom_yaw -> {val}')
        return SetParametersResult(successful=True)

    def _bypass_loc_cb(self, msg: Bool):
        enabled = bool(msg.data)
        if enabled != self.bypass_odom_to_arm:
            self.bypass_odom_to_arm = enabled
            self.get_logger().warning(
                f'Drone {self.drone_id}: bypass_odom_to_arm set to {enabled} '
                f'({"No-Cam in-place arm allowed (IMU required)" if enabled else "Full odom + IMU required to arm"})'
            )
    def _reset_integrators(self, keep_vel_int: bool = False):
        self.int_pos.fill(0.0)
        self.prev_err_vel.fill(0.0)
        self.der_vel_filt.fill(0.0)
        self.throttle_sat_dir = 0
        if not keep_vel_int:
            self.int_vel.fill(0.0)

    def _imu_yaw_world(self) -> float:
        """Convert raw IMU compass yaw (CW from Magnetic North) to world CCW radians."""
        return wrap_angle_rad(self.yaw_sign * self.yaw_meas)

    def _odom_yaw_is_fresh(self, now: float) -> bool:
        return (
            self.last_odom_yaw_time is not None
            and (now - self.last_odom_yaw_time) <= self.odom_timeout
        )

    def _current_yaw_world(self, now: float | None = None) -> float:
        """Active drone nose heading in world frame (rad, CCW from world +X)."""
        if now is None:
            now = self._now_sec()
        if self.use_odom_yaw:
            if self._odom_yaw_is_fresh(now):
                return self.odom_yaw_meas
            if self.imu_to_world_offset is not None:
                return wrap_angle_rad(self._imu_yaw_world() + self.imu_to_world_offset)
        return self._imu_yaw_world()

    def _latch_yaw_hold(self, now: float) -> bool:
        """Lock desired heading in world CCW frame once the active yaw source is ready."""
        odom_ready = self.use_odom_yaw and self._odom_yaw_is_fresh(now)
        imu_ready = self.last_imu_time is not None and (now - self.last_imu_time) <= self.imu_timeout
        can_latch = (
            odom_ready
            or (imu_ready and not self.use_odom_yaw)
            or (imu_ready and self.bypass_odom_to_arm and self.last_odom_yaw_time is None)
        )
        if not can_latch:
            return False
        self.yaw_d = self._current_yaw_world(now)
        self.yaw_hold_pending = False
        src = 'odom yaw' if odom_ready else 'IMU compass'
        self.get_logger().info(
            f'Drone {self.drone_id}: holding {src} {math.degrees(self.yaw_d):.1f} deg '
            f'(IMU compass {math.degrees(self.yaw_meas) % 360.0:.0f} deg)'
        )
        return True

    def _set_armed(self, arm: bool):
        if arm and not self.is_armed:
            t_now = self._now_sec()
            if self.require_sensors_to_arm:
                odom_ok = self.last_odom_time is not None and (t_now - self.last_odom_time) <= self.odom_timeout
                imu_ok = self.last_imu_time is not None and (t_now - self.last_imu_time) <= self.imu_timeout
                if self.bypass_odom_to_arm:
                    if not imu_ok:
                        self.get_logger().error(
                            f'Drone {self.drone_id}: REFUSING TO ARM (bypass_odom_to_arm=True) - '
                            f'IMU MISSING/STALE ({self.imu_topic}). Connect Pluto Wi-Fi first.'
                        )
                        self.pub_armed.publish(Bool(data=False))
                        return
                    if not odom_ok:
                        self.get_logger().warning(
                            f'Drone {self.drone_id}: ARMING IN NO-CAM MODE (bypass_odom_to_arm=True, '
                            f'odom missing -> holding safe ground idle {self.no_odom_arm_throttle_pwm} us)'
                        )
                elif not (odom_ok and imu_ok):
                    self.get_logger().error(
                        f'Drone {self.drone_id}: REFUSING TO ARM - '
                        f'odom {"ok" if odom_ok else "MISSING/STALE"} ({self.odom_topic}), '
                        f'IMU {"ok" if imu_ok else "MISSING/STALE"} ({self.imu_topic}). '
                        f'Enable Bypass Localization in GCS for no-cam bench arm, or check ros2 topic hz.')
                    self.pub_armed.publish(Bool(data=False))
                    return
            self._reset_integrators(keep_vel_int=False)
            self.sensor_loss_start = None
            self.failsafe_landing = False
            self.failsafe_land_start = None
            self.last_land_cmd_sent = None
            self.operator_landing = False
            self.operator_land_start = None
            self.touchdown_since = None
            self.arm_start_time = t_now
            self.flight_authorized = not self.require_takeoff_to_fly
            if self.last_odom_time is not None:
                self.pos_d = self.pos_meas.copy()
                self.vel_d.fill(0.0)
            self.is_armed = True
            self.yaw_hold_pending = self.hold_yaw_at_arm
            if self.yaw_hold_pending:
                self._latch_yaw_hold(t_now)
            self.pub_armed.publish(Bool(data=True))
            if self.require_takeoff_to_fly:
                self.get_logger().info(
                    f'Drone {self.drone_id} ARMING ({self.arm_warmup_sec:.2f}s @ 1000 us -> '
                    f'ground idle {self.idle_arm_throttle_pwm} us until Takeoff)'
                )
            else:
                self.get_logger().info(
                    f'Drone {self.drone_id} ARMING (holding 1000 us throttle for {self.arm_warmup_sec:.2f}s)'
                )
        elif not arm and self.is_armed:
            self.is_armed = False
            self.flight_authorized = False
            self.arm_start_time = None
            self.sensor_loss_start = None
            self.failsafe_landing = False
            self.failsafe_land_start = None
            self.last_land_cmd_sent = None
            self.operator_landing = False
            self.operator_land_start = None
            self.touchdown_since = None
            self._reset_integrators(keep_vel_int=False)
            self.pub_armed.publish(Bool(data=False))
            self.get_logger().info(f'Drone {self.drone_id} DISARMED')

    def _arm_topic_cb(self, msg: Bool):
        self._set_armed(bool(msg.data))

    def _takeoff_cb(self, _msg: Empty):
        if not self.is_armed:
            return
        if not self.flight_authorized:
            self.flight_authorized = True
            self.sensor_loss_start = None
            self._reset_integrators(keep_vel_int=False)
            if self.last_odom_time is not None:
                self.pos_d = self.pos_meas.copy()
                self.vel_d.fill(0.0)
            self.get_logger().info(
                f'Drone {self.drone_id}: TAKEOFF authorized -> engaging trajectory controller'
            )

    def _land_cb(self, _msg: Empty):
        if not self.is_armed or self.operator_landing:
            return
        if not self.flight_authorized or (self.bypass_odom_to_arm and self.last_odom_time is None):
            self.get_logger().info(
                f'Drone {self.drone_id}: SAFE LAND while idle on ground -> clean DISARM'
            )
            self._set_armed(False)
            self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
            return
        now = self._now_sec()
        self.operator_landing = True
        self.operator_land_start = now
        self.touchdown_since = None
        self.operator_land_xy = np.array([self.pos_meas[0], self.pos_meas[1]], dtype=np.float64)
        self.operator_land_z0 = max(float(self.pos_meas[2]), self.land_floor_z)
        self.get_logger().info(
            f'Drone {self.drone_id}: SAFE LAND requested from z={self.operator_land_z0:.2f}m '
            f'at {self.land_speed_mps:.2f} m/s (holding XY={self.operator_land_xy.round(2).tolist()})'
        )

    def _estop_cb(self, _msg: Empty):
        self.get_logger().error(
            f'Drone {self.drone_id}: /swarm/emergency_stop received -> IMMEDIATE DISARM'
        )
        self._set_armed(False)
        self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)

    def _arm_srv_cb(self, request: SetBool.Request, response: SetBool.Response):
        self._set_armed(bool(request.data))
        response.success = (self.is_armed == bool(request.data))
        response.message = f'Drone {self.drone_id} {"armed" if self.is_armed else "disarmed"}'
        return response

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        q = msg.pose.pose.orientation
        self.pos_meas = np.array([p.x, p.y, p.z], dtype=np.float64)
        self.vel_meas = np.array([v.x, v.y, v.z], dtype=np.float64)
        now = self._now_sec()
        self.last_odom_time = now
        qn = float(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if math.isfinite(qn) and qn > 1e-6:
            self.odom_yaw_meas = wrap_angle_rad(yaw_from_quaternion(q))
            self.last_odom_yaw_time = now
            if self.last_imu_time is not None and (now - self.last_imu_time) <= self.imu_timeout:
                self.imu_to_world_offset = wrap_angle_rad(
                    self.odom_yaw_meas - self._imu_yaw_world()
                )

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
        if self.operator_landing:
            return
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos_d = np.array([p.x, p.y, p.z], dtype=np.float64)
        self.vel_d = np.array([v.x, v.y, v.z], dtype=np.float64)
        if not self.hold_yaw_at_arm:
            self.yaw_d = wrap_angle_rad(yaw_from_quaternion(msg.pose.pose.orientation))
        self.last_setpoint_time = self._now_sec()

    def _accel_world_to_attitude_thrust(self, ax: float, ay: float, az: float):
        """Convert world-frame desired acceleration (m/s^2) to (phi_d, theta_d, thrust_d)."""
        az_eff = max(float(az), -0.8 * GRAVITY)
        yaw_world = self._current_yaw_world()          # nose direction, counter-clockwise from world +X
        c_yaw = math.cos(yaw_world)
        s_yaw = math.sin(yaw_world)
        a_fwd = ax * c_yaw + ay * s_yaw
        a_left = -ax * s_yaw + ay * c_yaw

        D = max(math.sqrt(a_fwd**2 + a_left**2 + (az_eff + GRAVITY)**2), 1e-6)
        theta_d = math.asin(max(-1.0, min(1.0, a_fwd / D)))
        phi_d = math.atan2(-a_left, az_eff + GRAVITY)
        thrust_d = self.m * D
        return phi_d, theta_d, thrust_d

    def _apply_soft_deadband(self, err_pos: np.ndarray):
        """Apply soft box deadband on position error and boost XY velocity braking inside box."""
        d_xy = max(0.0, float(getattr(self, 'pos_deadband_xy', 0.0)))
        d_z = (
            0.0
            if getattr(self, 'operator_landing', False)
            else max(0.0, float(getattr(self, 'pos_deadband_z', 0.0)))
        )
        boxes = (d_xy, d_xy, d_z)
        inner_scale = float(np.clip(getattr(self, 'pos_deadband_inner_scale', 0.20), 0.0, 1.0))
        brake_gain = max(1.0, float(getattr(self, 'vel_brake_gain', 1.25)))

        err_eff = err_pos.copy()
        err_int = err_pos.copy()
        vel_scale = np.ones(3, dtype=np.float64)

        for i in range(3):
            d = boxes[i]
            if d <= 1e-6:
                continue
            ae = abs(float(err_pos[i]))
            if ae < d:
                r = ae / d
                err_eff[i] = err_pos[i] * (inner_scale + (1.0 - inner_scale) * r * r)
                err_int[i] = 0.0
                if i < 2 and abs(float(self.vel_d[i])) < 0.05:
                    vel_scale[i] = 1.0 + (brake_gain - 1.0) * (1.0 - r * r)
            else:
                err_int[i] = math.copysign(ae - d, float(err_pos[i]))

        return err_eff, err_int, vel_scale

    def _compute_attitude_thrust(self):
        """Cascaded Position-PI (with soft deadband) -> Velocity-PID (with braking) -> thrust-vectoring."""
        # 1. Outer Position PI + Feedforward Velocity (World Frame)
        err_pos = self.pos_d - self.pos_meas
        err_pos_eff, err_int_eff, vel_brake_scale = self._apply_soft_deadband(err_pos)
        sat_dir = int(getattr(self, 'throttle_sat_dir', 0))
        pos_int_step = err_int_eff * self.dt
        if (sat_dir > 0 and err_int_eff[2] > 0.0) or (
            sat_dir < 0 and err_int_eff[2] < 0.0
        ):
            pos_int_step[2] = 0.0
        self.int_pos = np.clip(self.int_pos + pos_int_step, -0.6, 0.6)
        v_cmd = self.vel_d + self.kp_pos * err_pos_eff + self.ki_pos * self.int_pos
        v_xy = float(np.hypot(v_cmd[0], v_cmd[1]))
        if self.max_vel_xy > 0.0 and v_xy > self.max_vel_xy:
            v_cmd[0] *= self.max_vel_xy / v_xy
            v_cmd[1] *= self.max_vel_xy / v_xy
        if self.max_vel_z > 0.0:
            v_cmd[2] = float(np.clip(v_cmd[2], -self.max_vel_z, self.max_vel_z))

        # 2. Inner Velocity PID -> Global Acceleration
        # Clamp allows up to 0.25 * 2.5 = 0.625 m/s^2 (~3.6 deg) of automatic per-drone tilt compensation
        err_vel = v_cmd - self.vel_meas
        vel_int_step = err_vel * self.dt
        if (sat_dir > 0 and err_vel[2] > 0.0) or (
            sat_dir < 0 and err_vel[2] < 0.0
        ):
            vel_int_step[2] = 0.0
        self.int_vel = np.clip(self.int_vel + vel_int_step, -2.5, 2.5)
        der_vel_raw = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel
        alpha_d = float(getattr(self, 'der_vel_lpf_alpha', 0.25))
        prev_der_filt = getattr(self, 'der_vel_filt', None)
        if prev_der_filt is None:
            der_vel_filt = der_vel_raw
        else:
            der_vel_filt = alpha_d * der_vel_raw + (1.0 - alpha_d) * prev_der_filt
        self.der_vel_filt = der_vel_filt

        ax, ay, az = (
            (self.kp_vel * vel_brake_scale) * err_vel
            + self.ki_vel * self.int_vel
            + self.kd_vel * der_vel_filt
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
        yaw_world = self._current_yaw_world()
        if not np.all(np.isfinite([phi_d, theta_d, thrust_d, yaw_world])):
            self.throttle_sat_dir = 0
            return 1500, 1500, hover_pwm, 1500

        phi_deg = max(-self.max_angle_deg, min(self.max_angle_deg, math.degrees(phi_d) + self.roll_trim_deg))
        theta_deg = max(-self.max_angle_deg, min(self.max_angle_deg, math.degrees(theta_d) + self.pitch_trim_deg))

        rc_roll = int(np.clip(round(1500.0 + self.roll_sign * self._angle_deg_to_rc_delta(phi_deg)), 1000, 2000))
        rc_pitch = int(np.clip(round(1500.0 + self._angle_deg_to_rc_delta(theta_deg)), 1000, 2000))
        raw_throttle = round(hover_pwm + self.k_thrust * (thrust_d - self.m * GRAVITY))
        min_thr = max(1000, hover_pwm - self.max_throttle_delta)
        max_thr = min(2000, hover_pwm + self.max_throttle_delta)
        rc_throttle = int(np.clip(raw_throttle, min_thr, max_thr))
        self.throttle_sat_dir = (
            1 if raw_throttle >= max_thr else (-1 if raw_throttle <= min_thr else 0)
        )

        yaw_err_ccw = wrap_angle_rad(self.yaw_d - yaw_world)
        yaw_err_deg = self.yaw_sign * math.degrees(yaw_err_ccw)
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

        # Armed ground idle (no flight) until Takeoff is triggered
        if self.require_takeoff_to_fly and not self.flight_authorized:
            self._reset_integrators(keep_vel_int=False)
            self.sensor_loss_start = None
            if odom_ok:
                self.pos_d = self.pos_meas.copy()
                self.vel_d.fill(0.0)
            idle_pwm = (
                self.no_odom_arm_throttle_pwm
                if (self.bypass_odom_to_arm and self.last_odom_time is None)
                else self.idle_arm_throttle_pwm
            )
            self._publish_pluto_msg(
                1500, 1500, idle_pwm if imu_ok else 1000, 1500, armed=True
            )
            return

        if not (odom_ok and imu_ok):
            # In No-Cam bench arm mode (never received odom), hold safe ground-idle throttle in place
            if self.bypass_odom_to_arm and self.last_odom_time is None and imu_ok:
                self._reset_integrators(keep_vel_int=False)
                self._publish_pluto_msg(
                    1500, 1500, self.no_odom_arm_throttle_pwm, 1500, armed=True
                )
                return
            if self.operator_landing:
                self.operator_landing = False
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
                        float(ax_hold), float(ay_hold),0.0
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
            self._latch_yaw_hold(now)

        if self.operator_landing:
            elapsed = now - (self.operator_land_start if self.operator_land_start is not None else now)
            z_target = max(self.land_floor_z, self.operator_land_z0 - self.land_speed_mps * elapsed)
            self.pos_d = np.array(
                [self.operator_land_xy[0], self.operator_land_xy[1], z_target], dtype=np.float64
            )
            self.vel_d = np.array(
                [0.0, 0.0, -self.land_speed_mps if z_target > self.land_floor_z else 0.0],
                dtype=np.float64,
            )
            if self.pos_meas[2] <= (self.land_floor_z + 0.02):
                if self.touchdown_since is None:
                    self.touchdown_since = now
            else:
                self.touchdown_since = None

            td_ok = (
                self.touchdown_since is not None
                and (now - self.touchdown_since) >= self.land_touchdown_hold_sec
            )
            if td_ok or elapsed >= self.land_max_duration_sec:
                self.get_logger().info(
                    f'Drone {self.drone_id}: safe land touchdown complete (z={self.pos_meas[2]:.2f}m, t={elapsed:.1f}s) -> DISARMING'
                )
                self._set_armed(False)
                self._publish_pluto_msg(1500, 1500, 1000, 1500, armed=False)
                return

        # If setpoints have timed out or not yet arrived, hold current position with zero velocity
        setpoint_ok = (
            self.operator_landing
            or (
                self.last_setpoint_time is not None
                and (now - self.last_setpoint_time) <= self.setpoint_timeout
            )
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
