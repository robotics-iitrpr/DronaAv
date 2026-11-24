#!/usr/bin/env python3
"""
Pluto Closed-Loop Drift Compensation Controller Node (Scalable N = 1..10 Drones).

Real-Hardware & Simulation Hardened Features:
1. Online Adaptive Hover-Throttle & LiPo Battery-Sag Observer (`hover_rc_offset` + `/drone_{i}/battery_v`):
   Eliminates the fixed `rc_hover=1500` / liftoff-deadlock assumption when physical Pluto 1.2 drones
   carry 3-6g ArUco mounts as 1S LiPo voltage sags from 4.2V -> 3.5V.
2. Online CG / Wind Roll-Pitch Trim Observer (`cg_trim_deg`), Shortest-Arc Yaw Wrapping (`_wrap_pi`),
   Low-Pass Filtered Attitude Inversion, Physical PWM Slew-Rate Limiting, & Configurable Axis Signs.
3. 3D Aerodynamic Propwash Cylinder + Predictive CBF + Forward-Invariant Arena Geofence:
   Prevents drones from entering another drone's vertical downwash column (`|dz| < 1.15m` when `d_xy < 0.38m`).
4. 3-Stage Vision-Loss Escalation (`Hover Hold -> Blind Descent -> Auto-Disarm`), Early Touchdown Disarm,
   Runaway-Climb / Swapped-IP Fault Cut, and Instant `/swarm/emergency_stop` Disarm.
"""

import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Int32, Int32MultiArray, String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def to_magis_rc(
    phi_d: float,
    theta_d: float,
    thrust_d: float,
    yaw_meas: float = 0.0,
    yaw_target: float = 0.0,
    drone_mass: float = 0.056,
    gravity: float = 9.81,
    max_angle_deg: float = 18.0,
    rc_hover: float = 1500.0,
    phi_trim_deg: float = 0.0,
    theta_trim_deg: float = 0.0,
    k_thrust: float = 550.0,
    kp_yaw: float = 4.0,
    roll_sign: int = 1,
    pitch_sign: int = 1,
    yaw_sign: int = 1,
    yaw_scale: float = 1.0,
):
    """Map desired roll/pitch/thrust & shortest-arc heading error into MagisV2 [1000..2000] RC channels."""
    if not np.all(np.isfinite([phi_d, theta_d, thrust_d, yaw_meas, yaw_target, rc_hover])):
        return [1500, 1500, int(np.clip(round(rc_hover), 1000, 2000)), 1500]

    rc_per_deg = 500.0 / max(5.0, float(max_angle_deg))
    phi_eff_deg = np.clip(np.degrees(phi_d) + phi_trim_deg, -max_angle_deg, max_angle_deg)
    theta_eff_deg = np.clip(np.degrees(theta_d) + theta_trim_deg, -max_angle_deg, max_angle_deg)
    yaw_err_deg = math.degrees(_wrap_pi(yaw_target - yaw_meas))

    rc_roll = int(np.clip(round(1500.0 + roll_sign * phi_eff_deg * rc_per_deg), 1000, 2000))
    rc_pitch = int(np.clip(round(1500.0 + pitch_sign * theta_eff_deg * rc_per_deg), 1000, 2000))
    rc_throttle = int(
        np.clip(round(rc_hover + k_thrust * (thrust_d - drone_mass * gravity)), 1000, 2000)
    )
    rc_yaw = int(
        np.clip(round(1500.0 - yaw_sign * yaw_scale * kp_yaw * yaw_err_deg), 1000, 2000)
    )
    return [rc_roll, rc_pitch, rc_throttle, rc_yaw]


class PlutoDriftController(Node):
    def __init__(self):
        super().__init__('pluto_drift_controller')

        self.declare_parameter('num_drones', int(os.environ.get('NUM_DRONES', '4')))
        self.declare_parameter('control_rate', 40.0)
        self.declare_parameter('min_separation_m', 0.70)
        self.declare_parameter('hard_separation_m', 0.42)
        self.declare_parameter('repulsion_gain', 0.85)
        self.declare_parameter('cbf_gamma', 3.0)
        self.declare_parameter('arena_half_span_m', float(os.environ.get('ARENA_HALF_SPAN_M', '1.38')))
        self.declare_parameter('arena_max_z_m', float(os.environ.get('ARENA_MAX_Z_M', '2.05')))
        self.declare_parameter('rc_hover_base', int(os.environ.get('RC_HOVER_BASE', '1500')))
        self.declare_parameter('max_tilt_deg', float(os.environ.get('MAX_TILT_DEG', '18.0')))
        self.declare_parameter('max_rc_slew', int(os.environ.get('MAX_RC_SLEW', '60')))
        self.declare_parameter('rc_roll_sign', int(os.environ.get('RC_ROLL_SIGN', '1')))
        self.declare_parameter('rc_pitch_sign', int(os.environ.get('RC_PITCH_SIGN', '1')))
        self.declare_parameter('rc_yaw_sign', int(os.environ.get('RC_YAW_SIGN', '1')))
        self.declare_parameter('lock_initial_yaw', os.environ.get('LOCK_INITIAL_YAW', 'false').lower() == 'true')
        self.declare_parameter('vision_latency_s', float(os.environ.get('VISION_LATENCY_S', '0.0')))

        self.num_drones = max(1, min(10, int(self.get_parameter('num_drones').value)))
        self.max_drones = 10
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.min_separation_m = float(self.get_parameter('min_separation_m').value)
        self.hard_separation_m = float(self.get_parameter('hard_separation_m').value)
        self.repulsion_gain = float(self.get_parameter('repulsion_gain').value)
        self.cbf_gamma = float(self.get_parameter('cbf_gamma').value)
        self.arena_half_span_m = float(self.get_parameter('arena_half_span_m').value)
        self.arena_max_z_m = float(self.get_parameter('arena_max_z_m').value)
        self.rc_hover_base = float(self.get_parameter('rc_hover_base').value)
        self.max_tilt_deg = float(self.get_parameter('max_tilt_deg').value)
        self.max_rc_slew = max(10, int(self.get_parameter('max_rc_slew').value))
        self.rc_roll_sign = 1 if int(self.get_parameter('rc_roll_sign').value) >= 0 else -1
        self.rc_pitch_sign = 1 if int(self.get_parameter('rc_pitch_sign').value) >= 0 else -1
        self.rc_yaw_sign = 1 if int(self.get_parameter('rc_yaw_sign').value) >= 0 else -1
        self.lock_initial_yaw = bool(self.get_parameter('lock_initial_yaw').value)
        self.vision_latency_s = max(0.0, min(0.20, float(self.get_parameter('vision_latency_s').value)))

        # Trajectory & station-keeping gains
        self.kp_xy = 1.60
        self.kd_xy = 0.28
        self.ki_xy = 0.06
        self.max_i_xy = 0.18

        self.kp_z = 2.15
        self.kd_z = 0.30
        self.ki_z = 0.12
        self.max_i_z = 0.22

        self.kp_yaw = 1.5

        self.pluto_mass = 0.056
        self.gravity = 9.81

        self.integrals = {i: np.zeros(3) for i in range(self.max_drones)}
        self.hover_rc_offsets = {i: 0.0 for i in range(self.max_drones)}
        self.cg_trim_deg = {i: np.zeros(2) for i in range(self.max_drones)}  # [phi_trim, theta_trim]
        self.vel_lpf = {i: np.zeros(3) for i in range(self.max_drones)}
        self.prev_rc_out = {i: [1500, 1500, 1000, 1500] for i in range(self.max_drones)}
        self.initial_yaws = {}
        self.battery_v = {}
        self.touchdown_since_wall = {}
        self.runaway_since_wall = {}
        self.fault_latched = set()

        self.desired_states = {}
        self.actual_states = {}
        self.last_odom_wall_time = {}
        self.last_odom_sim_time = {}
        self.watchdog_stage = {}
        self.drone_enabled = {i: False for i in range(self.max_drones)}
        self.disarm_logged = set()
        self.last_disarm_pub_wall = {}
        self.last_enable_pub_wall = {}
        self.estop_latched = False
        self.geofence_warned = set()
        self.last_sim_time = None
        self.idle_until_wall = 0.0

        self.create_subscription(Empty, '/swarm/reset', self.reset_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self.estop_cb, 10)
        self.create_subscription(String, '/swarm/set_task', self.set_task_cb, 10)
        self.create_subscription(Int32, '/swarm/set_num_drones', self.set_num_drones_cb, 10)

        self.cmd_publishers = {}
        self.enable_publishers = {}
        self.rc_publishers = {}
        for i in range(self.max_drones):
            self.create_subscription(
                Odometry,
                f'/drone_{i}/desired_state',
                lambda msg, idx=i: self.desired_state_cb(idx, msg),
                10
            )
            self.create_subscription(
                Odometry,
                f'/aruco/drone_{i}/odometry',
                lambda msg, idx=i: self.actual_state_cb(idx, msg),
                10
            )
            self.create_subscription(
                Float32,
                f'/drone_{i}/battery_v',
                lambda msg, idx=i: self.battery_cb(idx, msg),
                5
            )
            self.cmd_publishers[i] = self.create_publisher(Twist, f'/drone_{i}/pluto_cmd', 10)
            self.enable_publishers[i] = self.create_publisher(Bool, f'/drone_{i}/enable', 10)
            self.rc_publishers[i] = self.create_publisher(Int32MultiArray, f'/drone_{i}/magis_rc', 10)

        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.log_timer = self.create_timer(1.5, self.status_log_callback)

        self.get_logger().info(
            f'Pluto Swarm Drift Controller initialized ({self.control_rate} Hz, CBF+Propwash, '
            f'Adaptive Hover/CG Trim & 3-Stage Watchdog Disarm) for {self.num_drones}/{self.max_drones} drones.'
        )

    def set_num_drones_cb(self, msg: Int32):
        new_n = max(1, min(self.max_drones, int(msg.data)))
        if new_n == self.num_drones:
            return
        now_wall = time.time()
        for i in range(new_n, self.max_drones):
            self._disarm_drone(i, now_wall)
        self.num_drones = new_n
        self.reset_cb(Empty())
        self.get_logger().info(f'Updated active controller drone count via GUI: N={self.num_drones}')

    def battery_cb(self, drone_idx: int, msg: Float32):
        if math.isfinite(msg.data) and 2.5 <= msg.data <= 4.5:
            self.battery_v[drone_idx] = float(msg.data)

    def _disarm_drone(self, drone_idx: int, now_wall: float, reason: str = ''):
        """Cut throttle cleanly and disable Gazebo rotor control without publishing any Twist."""
        self.integrals[drone_idx] = np.zeros(3)
        self.prev_rc_out[drone_idx] = [1500, 1500, 1000, 1500]
        self.rc_publishers[drone_idx].publish(Int32MultiArray(data=[1500, 1500, 1000, 1500]))
        if self.drone_enabled.get(drone_idx, True) or (now_wall - self.last_disarm_pub_wall.get(drone_idx, 0.0)) > 0.5:
            self.enable_publishers[drone_idx].publish(Bool(data=False))
            self.drone_enabled[drone_idx] = False
            self.last_disarm_pub_wall[drone_idx] = now_wall
        if reason and drone_idx not in self.disarm_logged:
            self.get_logger().info(f'[DISARMED] drone_{drone_idx} motors cut cleanly ({reason}).')
            self.disarm_logged.add(drone_idx)

    def reset_cb(self, _msg: Empty):
        now_wall = time.time()
        self.integrals = {i: np.zeros(3) for i in range(self.max_drones)}
        self.hover_rc_offsets = {i: 0.0 for i in range(self.max_drones)}
        self.cg_trim_deg = {i: np.zeros(2) for i in range(self.max_drones)}
        self.vel_lpf = {i: np.zeros(3) for i in range(self.max_drones)}
        self.prev_rc_out = {i: [1500, 1500, 1000, 1500] for i in range(self.max_drones)}
        self.initial_yaws.clear()
        self.touchdown_since_wall.clear()
        self.runaway_since_wall.clear()
        self.fault_latched.clear()
        self.desired_states.clear()
        self.actual_states.clear()
        self.last_odom_wall_time.clear()
        self.last_odom_sim_time.clear()
        self.watchdog_stage.clear()
        self.disarm_logged.clear()
        self.geofence_warned.clear()
        self.estop_latched = False
        self.last_sim_time = None
        self.idle_until_wall = now_wall + 0.55
        for i in range(self.max_drones):
            self._disarm_drone(i, now_wall)

    def estop_cb(self, _msg: Empty):
        now_wall = time.time()
        self.estop_latched = True
        for i in range(self.max_drones):
            self._disarm_drone(i, now_wall, reason='EMERGENCY STOP')

    def set_task_cb(self, msg: String):
        mode = msg.data.strip().lower()
        if mode in ('line_wave', 'circle_wave'):
            self.estop_latched = False
            self.fault_latched.clear()
            self.touchdown_since_wall.clear()

    def desired_state_cb(self, drone_idx, msg):
        if time.time() < self.idle_until_wall:
            return
        pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        vel = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])
        acc = np.array([
            float(msg.twist.covariance[0]),
            float(msg.twist.covariance[1]),
            float(msg.twist.covariance[2]),
        ])
        disarm = float(msg.twist.covariance[3]) > 0.5
        self.desired_states[drone_idx] = {'pos': pos, 'vel': vel, 'acc': acc, 'disarm': disarm}

    def actual_state_cb(self, drone_idx, msg):
        if time.time() < self.idle_until_wall:
            return
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_sim_time is not None and t_sim < self.last_sim_time - 0.5:
            self.reset_cb(Empty())
            return
        if t_sim > 0.0:
            self.last_sim_time = max(self.last_sim_time, t_sim) if self.last_sim_time is not None else t_sim
            self.last_odom_sim_time[drone_idx] = t_sim

        pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        vel = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        if drone_idx not in self.initial_yaws and pos[2] < 0.35:
            self.initial_yaws[drone_idx] = yaw

        self.vel_lpf[drone_idx] = 0.52 * vel + 0.48 * self.vel_lpf.get(drone_idx, vel)
        self.actual_states[drone_idx] = {'pos': pos, 'vel': vel, 'yaw': yaw}
        self.last_odom_wall_time[drone_idx] = time.time()
        self.watchdog_stage.pop(drone_idx, None)

    def _apply_cbf_safety_world(
        self,
        drone_idx: int,
        pos_act: np.ndarray,
        vel_act: np.ndarray,
        v_nom_w: np.ndarray,
        e_world: np.ndarray,
        now_wall: float,
    ):
        """Two-stage predictive CBF + 3D aerodynamic downwash cylinder avoidance."""
        active_n = sum(
            1 for j in range(self.num_drones)
            if (now_wall - self.last_odom_wall_time.get(j, 0.0)) < 1.2
        )
        if active_n <= 4:
            eff_min_sep = self.min_separation_m
            eff_hard_sep = self.hard_separation_m
        else:
            scale_n = max(0.34, 2.22 / ((active_n - 1) * 0.74))
            eff_min_sep = max(0.23, self.min_separation_m * min(1.0, scale_n))
            eff_hard_sep = max(0.19, self.hard_separation_m * min(1.0, scale_n))

        neighbors = []
        for j in range(self.num_drones):
            if j == drone_idx or j not in self.actual_states:
                continue
            if (now_wall - self.last_odom_wall_time.get(j, 0.0)) >= 1.2:
                continue

            other = self.actual_states[j]
            dp = pos_act - other['pos']
            dx, dy, dz = float(dp[0]), float(dp[1]), float(dp[2])
            d_curr = math.hypot(dx, dy)
            dvx = float(vel_act[0] - other['vel'][0])
            dvy = float(vel_act[1] - other['vel'][1])
            d_pred = math.hypot(dx + 0.12 * dvx, dy + 0.12 * dvy)
            d_eff = min(d_curr, d_pred)

            # Real-life aerodynamic propwash protection: extend vertical keep-out to 1.15m inside d_xy < 0.38m
            z_wash_gate = 1.15 if d_eff < 0.38 else 0.45
            if abs(dz) >= z_wash_gate or d_curr <= 1e-4 or d_eff >= eff_min_sep:
                continue

            nx, ny = dx / d_curr, dy / d_curr
            tx, ty = -ny, nx
            neighbors.append((j, nx, ny, tx, ty, d_curr, d_eff, dz, other['vel']))

        if not neighbors:
            return v_nom_w, False

        v_safe = v_nom_w.copy()
        span = max(0.04, eff_min_sep - eff_hard_sep)
        z_trigger_sep = min(0.54, 0.80 * eff_min_sep)

        for j, nx, ny, tx, ty, _d_curr, d_eff, dz, _o_vel in neighbors:
            u = min(2.0, max(0.0, (eff_min_sep - d_eff) / span))
            v_push = self.repulsion_gain * (u ** 1.4)
            v_safe[0] += v_push * nx
            v_safe[1] += v_push * ny

            if -(e_world[0] * nx + e_world[1] * ny) > 0.03:
                v_swirl = 0.45 * min(1.2, u)
                v_safe[0] += v_swirl * tx
                v_safe[1] += v_swirl * ty

            if d_eff < z_trigger_sep and pos_act[2] > 0.30:
                z_sign = 1.0 if (dz > 0.03 or (abs(dz) <= 0.03 and drone_idx > j)) else -1.0
                v_safe[2] += 0.22 * min(1.0, u) * z_sign

        neighbors.sort(key=lambda item: -item[6])
        for _ in range(2):
            for _j, nx, ny, _tx, _ty, _d_curr, d_eff, _dz, o_vel in neighbors:
                v_inward = -(v_safe[0] * nx + v_safe[1] * ny)
                v_other_inward = float(o_vel[0] * nx + o_vel[1] * ny)
                max_closing = self.cbf_gamma * max(0.0, d_eff - eff_hard_sep)
                allowed_inward = 0.5 * max_closing - 0.5 * max(0.0, v_other_inward)
                if v_inward > allowed_inward:
                    excess = v_inward - allowed_inward
                    v_safe[0] += excess * nx
                    v_safe[1] += excess * ny

        return v_safe, True

    def _apply_arena_geofence_world(self, drone_idx: int, pos_act: np.ndarray, vel_act: np.ndarray, v_w: np.ndarray):
        """Forward-invariant predictive CBF keeping drones inside the 3m x 3m arena and camera frustum."""
        v_out = v_w.copy()
        triggered = False
        gamma_g = 3.5
        lim = self.arena_half_span_m

        for ax in (0, 1):
            p_hi = float(pos_act[ax]) + 0.14 * max(0.0, float(vel_act[ax]))
            p_lo = float(pos_act[ax]) + 0.14 * min(0.0, float(vel_act[ax]))
            if p_hi > lim - 0.22:
                v_max_in = gamma_g * (lim - p_hi)
                if v_out[ax] > v_max_in:
                    v_out[ax] = v_max_in
                    triggered = True
            elif p_lo < -lim + 0.22:
                v_min_in = -gamma_g * (lim + p_lo)
                if v_out[ax] < v_min_in:
                    v_out[ax] = v_min_in
                    triggered = True

        z_eff = float(pos_act[2]) + 0.20 * max(0.0, float(vel_act[2]))
        if z_eff > self.arena_max_z_m - 0.35:
            vz_max = 2.6 * (self.arena_max_z_m - z_eff)
            if v_out[2] > vz_max:
                v_out[2] = vz_max
                triggered = True

        if triggered and drone_idx not in self.geofence_warned:
            self.get_logger().warn(
                f'[GEOFENCE] Clamping drone_{drone_idx} inside arena bounds at ({pos_act[0]:.2f},{pos_act[1]:.2f},{pos_act[2]:.2f}m).'
            )
            self.geofence_warned.add(drone_idx)
        elif not triggered:
            self.geofence_warned.discard(drone_idx)

        return v_out, triggered

    def _compute_effective_rc_hover(self, drone_idx: int) -> float:
        vbat = self.battery_v.get(drone_idx)
        v_ff = 190.0 * max(-0.20, min(0.60, 3.95 - vbat)) if vbat is not None else 0.0
        return float(np.clip(self.rc_hover_base + v_ff + self.hover_rc_offsets[drone_idx], 1340.0, 1820.0))

    def _publish_commands(
        self,
        drone_idx: int,
        cmd_vx: float,
        cmd_vy: float,
        cmd_vz: float,
        cmd_yaw_rate: float,
        v_x_b_filt: float,
        v_y_b_filt: float,
        v_z_b_filt: float,
        yaw_act: float,
        yaw_target: float,
        yaw_scale: float = 1.0,
    ):
        now_w = time.time()
        if not self.drone_enabled.get(drone_idx, False) or (now_w - self.last_enable_pub_wall.get(drone_idx, 0.0)) > 0.5:
            self.enable_publishers[drone_idx].publish(Bool(data=True))
            self.drone_enabled[drone_idx] = True
            self.last_enable_pub_wall[drone_idx] = now_w

        cmd_msg = Twist()
        cmd_msg.linear.x = float(cmd_vx)
        cmd_msg.linear.y = float(-cmd_vy)
        cmd_msg.linear.z = float(cmd_vz)
        cmd_msg.angular.z = float(cmd_yaw_rate)
        self.cmd_publishers[drone_idx].publish(cmd_msg)

        # Nonlinear 3D thrust-vectoring inversion using low-pass filtered velocities + adaptive hover/CG trim
        ax_b = 3.0 * (cmd_vx - v_x_b_filt)
        ay_b = 3.0 * (cmd_vy - v_y_b_filt)
        az_eff = max(-0.8 * self.gravity, 4.2 * (cmd_vz - v_z_b_filt))
        d_mag = max(math.sqrt(ax_b ** 2 + ay_b ** 2 + (az_eff + self.gravity) ** 2), 1e-6)
        theta_d = math.asin(max(-1.0, min(1.0, ax_b / d_mag)))
        phi_d = math.atan2(-ay_b, az_eff + self.gravity)
        thrust_d = self.pluto_mass * d_mag

        rc_hover_eff = self._compute_effective_rc_hover(drone_idx)
        phi_trim, theta_trim = self.cg_trim_deg[drone_idx]
        raw_rc = to_magis_rc(
            phi_d,
            theta_d,
            thrust_d,
            yaw_meas=yaw_act,
            yaw_target=yaw_target,
            drone_mass=self.pluto_mass,
            gravity=self.gravity,
            max_angle_deg=self.max_tilt_deg,
            rc_hover=rc_hover_eff,
            phi_trim_deg=float(phi_trim),
            theta_trim_deg=float(theta_trim),
            roll_sign=self.rc_roll_sign,
            pitch_sign=self.rc_pitch_sign,
            yaw_sign=self.rc_yaw_sign,
            yaw_scale=yaw_scale,
        )

        # Physical RC PWM slew-rate limiter (prevents single-tick attitude spikes on brushed motors)
        prev = self.prev_rc_out[drone_idx]
        if prev[2] <= 1050:
            # First armed tick: snap to neutral attitude + smooth initial hover throttle
            slewed_rc = [raw_rc[0], raw_rc[1], max(1150, raw_rc[2]), raw_rc[3]]
        else:
            slewed_rc = [
                int(np.clip(raw_rc[ch_i], prev[ch_i] - self.max_rc_slew, prev[ch_i] + self.max_rc_slew))
                for ch_i in range(4)
            ]
        self.prev_rc_out[drone_idx] = slewed_rc
        self.rc_publishers[drone_idx].publish(Int32MultiArray(data=slewed_rc))

    def control_loop(self):
        now_wall = time.time()
        if self.estop_latched or now_wall < self.idle_until_wall:
            reason = 'EMERGENCY STOP' if self.estop_latched else ''
            for i in range(self.num_drones):
                self._disarm_drone(i, now_wall, reason=reason)
            return

        dt = 1.0 / self.control_rate

        for i in range(self.num_drones):
            if i in self.fault_latched:
                self._disarm_drone(i, now_wall)
                continue
            if i not in self.desired_states or i not in self.actual_states or i not in self.last_odom_wall_time:
                continue

            des = self.desired_states[i]
            act = self.actual_states[i]
            vel_raw = act['vel']
            vel_filt = self.vel_lpf.get(i, vel_raw)
            pos_act = act['pos'] + vel_filt * self.vision_latency_s if self.vision_latency_s > 0.0 else act['pos']
            yaw_act = act['yaw']
            yaw_target = self.initial_yaws.get(i, 0.0) if self.lock_initial_yaw else 0.0

            if des.get('disarm', False):
                self._disarm_drone(i, now_wall, reason=f'z={pos_act[2]:.3f}m')
                continue

            self.disarm_logged.discard(i)

            # 3-Stage Vision-Loss & Communication Watchdog:
            #   Stage 1 (0.65..1.8s sim / 2.2..3.8s wall): Level hover hold
            #   Stage 2 (1.8..5.0s sim  / 3.8..7.5s wall): Controlled blind descent (-0.28 m/s)
            #   Stage 3 (>5.0s sim      / >7.5s wall):     Automatic motor disarm (protects flipped/lost hardware)
            wall_age = now_wall - self.last_odom_wall_time[i]
            sim_age = (
                (self.last_sim_time - self.last_odom_sim_time.get(i, self.last_sim_time))
                if self.last_sim_time is not None else 0.0
            )
            if sim_age > 5.0 or wall_age > 7.5:
                if self.watchdog_stage.get(i) != 3:
                    self.watchdog_stage[i] = 3
                    self.get_logger().error(
                        f'[WATCHDOG STAGE 3] Prolonged localization loss on drone_{i} (sim={sim_age:.2f}s)! Auto-disarming motors.'
                    )
                self._disarm_drone(i, now_wall, reason='watchdog timeout')
                continue
            if sim_age > 0.65 or wall_age > 2.2:
                in_descent = (sim_age > 1.8 or wall_age > 3.8)
                safe_vz = -0.28 if (in_descent or pos_act[2] > self.arena_max_z_m - 0.15) else 0.0
                stg = 2 if in_descent else 1
                if self.watchdog_stage.get(i) != stg:
                    self.watchdog_stage[i] = stg
                    action_str = 'blind safe descent (-0.28m/s)' if safe_vz < 0.0 else 'level hover hold'
                    self.get_logger().warn(
                        f'[WATCHDOG STAGE {stg}] Localization lost for drone_{i} (sim={sim_age:.2f}s, wall={wall_age:.2f}s) -> {action_str}.'
                    )
                self._publish_commands(i, 0.0, 0.0, safe_vz, 0.0, 0.0, 0.0, 0.0, yaw_act, yaw_target, yaw_scale=0.0)
                continue

            # Runaway Altitude / Swapped Marker-IP Hardware Fault Guard
            if pos_act[2] > max(1.85, float(des['pos'][2]) + 0.65) and float(des['vel'][2]) <= 0.0:
                t_rw = self.runaway_since_wall.setdefault(i, now_wall)
                if (now_wall - t_rw) >= 0.45:
                    self.fault_latched.add(i)
                    self.get_logger().error(
                        f'[CRITICAL HARDWARE FAULT] Runaway altitude on drone_{i} (z={pos_act[2]:.2f}m vs des={des["pos"][2]:.2f}m; '
                        'possible DRONE_IPS <-> ArUco ID swap)! Disarming drone immediately!'
                    )
                    self._disarm_drone(i, now_wall, reason='runaway altitude fault')
                    continue
            else:
                self.runaway_since_wall.pop(i, None)

            e_world = des['pos'] - pos_act

            cos_psi = math.cos(yaw_act)
            sin_psi = math.sin(yaw_act)

            e_x_b = cos_psi * e_world[0] + sin_psi * e_world[1]
            e_y_b = -sin_psi * e_world[0] + cos_psi * e_world[1]
            e_z_b = e_world[2]

            v_x_b = cos_psi * vel_raw[0] + sin_psi * vel_raw[1]
            v_y_b = -sin_psi * vel_raw[0] + cos_psi * vel_raw[1]
            v_z_b = vel_raw[2]

            v_x_bf = cos_psi * vel_filt[0] + sin_psi * vel_filt[1]
            v_y_bf = -sin_psi * vel_filt[0] + cos_psi * vel_filt[1]
            v_z_bf = vel_filt[2]

            des_vel = des['vel']
            des_acc = des.get('acc', np.zeros(3))
            vx_des_b = cos_psi * des_vel[0] + sin_psi * des_vel[1]
            vy_des_b = -sin_psi * des_vel[0] + cos_psi * des_vel[1]
            vz_des = des_vel[2]

            vx_lead_w = 1.02 * des_vel[0] + 0.36 * des_acc[0]
            vy_lead_w = 1.02 * des_vel[1] + 0.36 * des_acc[1]
            vz_lead = 1.02 * des_vel[2] + 0.31 * des_acc[2]
            vx_ff_b = cos_psi * vx_lead_w + sin_psi * vy_lead_w
            vy_ff_b = -sin_psi * vx_lead_w + cos_psi * vy_lead_w
            vz_ff = vz_lead

            # Z integral + physical MagisV2 adaptive hover-throttle observer (enabled as soon as des_z > 0.08m -> ZERO liftoff deadlock!)
            landing_flare = (des['pos'][2] < 0.12 and vz_des <= 0.0)
            if not landing_flare and des['pos'][2] > 0.08 and (pos_act[2] < self.arena_max_z_m - 0.15 or e_z_b < 0.0):
                if abs(e_z_b) < 0.35:
                    self.integrals[i][2] = np.clip(self.integrals[i][2] + e_z_b * dt, -self.max_i_z, self.max_i_z)
                e_z_adapt = np.clip(e_z_b + 0.20 * (vz_des - v_z_bf), -0.45, 0.45)
                self.hover_rc_offsets[i] = float(
                    np.clip(self.hover_rc_offsets[i] + 75.0 * e_z_adapt * dt, -120.0, 260.0)
                )

            vz_nom = (
                vz_ff
                + self.kp_z * e_z_b
                + self.kd_z * (vz_des - v_z_b)
                + self.ki_z * self.integrals[i][2]
            )

            # Final landing flare + early physical ground-contact disarm (prevents floor bounce/skittering)
            if landing_flare:
                if des['pos'][2] <= 0.055 and pos_act[2] <= 0.068 and abs(v_z_bf) < 0.06:
                    t_td = self.touchdown_since_wall.setdefault(i, now_wall)
                    if (now_wall - t_td) >= 0.28:
                        self._disarm_drone(i, now_wall, reason=f'touchdown z={pos_act[2]:.3f}m')
                        continue
                else:
                    self.touchdown_since_wall.pop(i, None)

                self.integrals[i][0] *= 0.85
                self.integrals[i][1] *= 0.85
                cmd_vx = 0.0
                cmd_vy = 0.0
                cmd_vz = float(np.clip(vz_nom, -0.50, 0.05))
                cmd_yaw_rate = 0.0
                self._publish_commands(
                    i, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate, v_x_bf, v_y_bf, v_z_bf, yaw_act, yaw_target, yaw_scale=0.0
                )
                continue

            self.touchdown_since_wall.pop(i, None)
            is_airborne = pos_act[2] > 0.10
            cbf_active = False
            yaw_err = _wrap_pi(yaw_target - yaw_act)
            yaw_scale = 1.0 if pos_act[2] > 0.22 else 0.45

            if is_airborne:
                for ax, err, lim in ((0, e_x_b, self.max_i_xy), (1, e_y_b, self.max_i_xy)):
                    if abs(err) < 0.25:
                        self.integrals[i][ax] = np.clip(self.integrals[i][ax] + err * dt, -lim, lim)
                    else:
                        self.integrals[i][ax] *= 0.98

                # Slow physical CG / AC-draft roll-pitch trim observer (up to +/- 4.5 deg)
                self.cg_trim_deg[i][0] = float(np.clip(self.cg_trim_deg[i][0] - 1.35 * np.clip(e_y_b, -0.25, 0.25) * dt, -4.5, 4.5))
                self.cg_trim_deg[i][1] = float(np.clip(self.cg_trim_deg[i][1] + 1.35 * np.clip(e_x_b, -0.25, 0.25) * dt, -4.5, 4.5))

                # Stationary-XY anti-jiggle deadzone
                if math.hypot(des_vel[0], des_vel[1]) < 1e-3:
                    err_xy_mag = math.hypot(e_x_b, e_y_b)
                    v_x_d = 0.0 if (abs(v_x_b) < 0.025 and err_xy_mag < 0.03) else v_x_b
                    v_y_d = 0.0 if (abs(v_y_b) < 0.025 and err_xy_mag < 0.03) else v_y_b
                    kp_xy_eff = self.kp_xy * (0.78 + 0.22 * min(1.0, err_xy_mag / 0.03))
                    yaw_rate_err = 0.0 if abs(yaw_err) < 0.015 else yaw_err
                else:
                    v_x_d = v_x_b
                    v_y_d = v_y_b
                    kp_xy_eff = self.kp_xy
                    yaw_rate_err = yaw_err

                vx_nom_b = (
                    vx_ff_b
                    + kp_xy_eff * e_x_b
                    + self.kd_xy * (vx_des_b - v_x_d)
                    + self.ki_xy * self.integrals[i][0]
                )
                vy_nom_b = (
                    vy_ff_b
                    + kp_xy_eff * e_y_b
                    + self.kd_xy * (vy_des_b - v_y_d)
                    + self.ki_xy * self.integrals[i][1]
                )

                v_nom_w = np.array([
                    cos_psi * vx_nom_b - sin_psi * vy_nom_b,
                    sin_psi * vx_nom_b + cos_psi * vy_nom_b,
                    vz_nom,
                ], dtype=np.float64)
                v_nom_xy = math.hypot(v_nom_w[0], v_nom_w[1])
                if v_nom_xy > 0.60:
                    scale_nom = 0.60 / v_nom_xy
                    v_nom_w[0] *= scale_nom
                    v_nom_w[1] *= scale_nom

                v_safe_w, cbf_active = self._apply_cbf_safety_world(i, pos_act, vel_raw, v_nom_w, e_world, now_wall)
                v_safe_w, gf_active = self._apply_arena_geofence_world(i, pos_act, vel_raw, v_safe_w)
                if cbf_active or gf_active:
                    self.integrals[i][0] *= 0.90
                    self.integrals[i][1] *= 0.90
                    self.cg_trim_deg[i] *= 0.96
                if gf_active:
                    self.integrals[i][2] *= 0.85

                cmd_vx = cos_psi * v_safe_w[0] + sin_psi * v_safe_w[1]
                cmd_vy = -sin_psi * v_safe_w[0] + cos_psi * v_safe_w[1]
                cmd_vz = float(v_safe_w[2])
                cmd_yaw_rate = self.kp_yaw * yaw_scale * yaw_rate_err
            else:
                # Below 10 cm: zero XY integrals (keep Z integral active for liftoff!), gentle XY anti-skate hold
                self.integrals[i][0] = 0.0
                self.integrals[i][1] = 0.0
                cmd_vx = float(np.clip(0.55 * e_x_b, -0.15, 0.15)) if des['pos'][2] > 0.08 else 0.0
                cmd_vy = float(np.clip(0.55 * e_y_b, -0.15, 0.15)) if des['pos'][2] > 0.08 else 0.0
                cmd_vz = float(vz_nom)
                cmd_yaw_rate = 0.0
                yaw_scale = 0.0

            xy_lim = 0.90 if cbf_active else 0.70
            cmd_vx = float(np.clip(cmd_vx, -xy_lim, xy_lim))
            cmd_vy = float(np.clip(cmd_vy, -xy_lim, xy_lim))
            cmd_vz = float(np.clip(cmd_vz, -0.75, 0.75))
            cmd_yaw_rate = float(np.clip(cmd_yaw_rate, -0.8, 0.8))

            self._publish_commands(
                i, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate, v_x_bf, v_y_bf, v_z_bf, yaw_act, yaw_target, yaw_scale=yaw_scale
            )

    def status_log_callback(self):
        active_ids = sorted(set(self.actual_states.keys()) & set(self.desired_states.keys()))
        if not active_ids:
            return

        reports = []
        for i in active_ids:
            act = self.actual_states[i]['pos']
            des = self.desired_states[i]['pos']
            h_err = math.hypot(des[0] - act[0], des[1] - act[1]) * 100.0
            tag = ' [DISARMED]' if not self.drone_enabled.get(i, False) else f' [HovRC={int(self._compute_effective_rc_hover(i))}]'
            reports.append(f'D{i}: ({act[0]:.2f},{act[1]:.2f},{act[2]:.2f}m) err={h_err:.1f}cm{tag}')

        self.get_logger().info(f'Swarm Status: {" | ".join(reports)}')


def main(args=None):
    rclpy.init(args=args)
    node = PlutoDriftController()
    ext_exc = getattr(rclpy.executors, 'ExternalShutdownException', KeyboardInterrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ext_exc):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
