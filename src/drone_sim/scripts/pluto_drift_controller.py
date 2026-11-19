#!/usr/bin/env python3
"""
Pluto Closed-Loop Drift Compensation Controller Node (Scalable N = 1..10 Drones)
(10ft ArUco Vision Feedback + Predictive CBF Safety + Vision-Loss Watchdog +
 Post-Landing Motor Disarm + Nonlinear 3D Thrust-Vectoring & MagisV2 [1000..2000] MSP RC Output).
"""

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Int32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def to_magis_rc(
    phi_d: float,
    theta_d: float,
    thrust_d: float,
    yaw_meas: float = 0.0,
    drone_mass: float = 0.056,
    gravity: float = 9.81,
    max_angle_deg: float = 25.0,
    rc_hover: int = 1500,
    k_thrust: float = 550.0,
    kp_yaw: float = 4.0,
):
    """Map desired roll/pitch/thrust & heading into MagisV2 [1000..2000] RC channels."""
    if not np.all(np.isfinite([phi_d, theta_d, thrust_d, yaw_meas])):
        return [1500, 1500, rc_hover, 1500]

    rc_per_deg = 500.0 / max_angle_deg
    rc_roll = int(np.clip(round(1500 - np.degrees(phi_d) * rc_per_deg), 1000, 2000))
    rc_pitch = int(np.clip(round(1500 + np.degrees(theta_d) * rc_per_deg), 1000, 2000))
    rc_throttle = int(
        np.clip(round(rc_hover + k_thrust * (thrust_d - drone_mass * gravity)), 1000, 2000)
    )
    rc_yaw = int(
        np.clip(round(1500 - kp_yaw * (0.0 - np.degrees(yaw_meas))), 1000, 2000)
    )
    return [rc_roll, rc_pitch, rc_throttle, rc_yaw]


class PlutoDriftController(Node):
    def __init__(self):
        super().__init__('pluto_drift_controller')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('control_rate', 40.0)
        self.declare_parameter('min_separation_m', 0.70)
        self.declare_parameter('hard_separation_m', 0.42)
        self.declare_parameter('repulsion_gain', 0.85)
        self.declare_parameter('cbf_gamma', 3.0)

        self.num_drones = max(1, int(self.get_parameter('num_drones').value))
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.min_separation_m = float(self.get_parameter('min_separation_m').value)
        self.hard_separation_m = float(self.get_parameter('hard_separation_m').value)
        self.repulsion_gain = float(self.get_parameter('repulsion_gain').value)
        self.cbf_gamma = float(self.get_parameter('cbf_gamma').value)

        # Trajectory & station-keeping gains
        self.kp_xy = 1.35
        self.kd_xy = 0.22
        self.ki_xy = 0.05
        self.max_i_xy = 0.15

        # Vertical tracking gains
        self.kp_z = 1.65
        self.kd_z = 0.20
        self.ki_z = 0.08
        self.max_i_z = 0.15

        # Heading lock gain
        self.kp_yaw = 1.5

        # Pluto 1.2 physical constants for MagisV2 thrust-vectoring inversion
        self.pluto_mass = 0.056
        self.gravity = 9.81

        self.integrals = {i: np.zeros(3) for i in range(self.num_drones)}
        self.desired_states = {}
        self.actual_states = {}
        self.last_odom_wall_time = {}
        self.last_odom_sim_time = {}
        self.watchdog_warned = set()
        self.drone_enabled = {i: False for i in range(self.num_drones)}
        self.disarm_logged = set()
        self.last_disarm_pub_wall = {}
        self.last_sim_time = None
        self.idle_until_wall = 0.0

        self.create_subscription(Empty, '/swarm/reset', self.reset_cb, 10)

        self.cmd_publishers = {}
        self.enable_publishers = {}
        self.rc_publishers = {}
        for i in range(self.num_drones):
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
            self.cmd_publishers[i] = self.create_publisher(Twist, f'/drone_{i}/pluto_cmd', 10)
            self.enable_publishers[i] = self.create_publisher(Bool, f'/drone_{i}/enable', 10)
            self.rc_publishers[i] = self.create_publisher(Int32MultiArray, f'/drone_{i}/magis_rc', 10)

        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.log_timer = self.create_timer(1.5, self.status_log_callback)

        self.get_logger().info(
            f'Pluto Swarm Drift Controller initialized ({self.control_rate} Hz, CBF min_sep={self.min_separation_m}m, '
            f'Auto-Disarm & MagisV2 RC enabled) for up to {self.num_drones} drones.'
        )

    def _disarm_drone(self, drone_idx: int, now_wall: float, reason: str = ''):
        """Cut throttle cleanly and disable Gazebo rotor control without publishing any Twist."""
        self.integrals[drone_idx] = np.zeros(3)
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
        self.integrals = {i: np.zeros(3) for i in range(self.num_drones)}
        self.desired_states.clear()
        self.actual_states.clear()
        self.last_odom_wall_time.clear()
        self.last_odom_sim_time.clear()
        self.watchdog_warned.clear()
        self.disarm_logged.clear()
        self.last_sim_time = None
        self.idle_until_wall = now_wall + 0.55
        for i in range(self.num_drones):
            self._disarm_drone(i, now_wall)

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

        self.actual_states[drone_idx] = {'pos': pos, 'vel': vel, 'yaw': yaw}
        self.last_odom_wall_time[drone_idx] = time.time()
        self.watchdog_warned.discard(drone_idx)

    def _apply_cbf_safety_world(
        self,
        drone_idx: int,
        pos_act: np.ndarray,
        vel_act: np.ndarray,
        v_nom_w: np.ndarray,
        e_world: np.ndarray,
        now_wall: float,
    ):
        """Two-stage predictive CBF with dynamic N-drone arena-scaled separation shells."""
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
            if abs(dz) >= 0.45 or d_curr <= 1e-4 or d_eff >= eff_min_sep:
                continue

            nx, ny = dx / d_curr, dy / d_curr
            tx, ty = -ny, nx
            neighbors.append((j, nx, ny, tx, ty, d_curr, d_eff, dz, other['vel']))

        if not neighbors:
            return v_nom_w, False

        v_safe = v_nom_w.copy()
        span = max(0.04, eff_min_sep - eff_hard_sep)
        z_trigger_sep = min(0.54, 0.80 * eff_min_sep)

        # Stage A: Accumulate smooth outward push, right-hand swirl & vertical deconfliction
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

        # Stage B: 2-pass CBF half-space inward-velocity projection (closest neighbor last = highest priority)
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

    def _publish_commands(self, drone_idx: int, cmd_vx: float, cmd_vy: float, cmd_vz: float,
                          cmd_yaw_rate: float, v_x_b: float, v_y_b: float, v_z_b: float, yaw_act: float):
        if not self.drone_enabled.get(drone_idx, False):
            self.enable_publishers[drone_idx].publish(Bool(data=True))
            self.drone_enabled[drone_idx] = True

        cmd_msg = Twist()
        cmd_msg.linear.x = float(cmd_vx)
        cmd_msg.linear.y = float(-cmd_vy)
        cmd_msg.linear.z = float(cmd_vz)
        cmd_msg.angular.z = float(cmd_yaw_rate)
        self.cmd_publishers[drone_idx].publish(cmd_msg)

        # Nonlinear 3D thrust-vectoring inversion to desired Pluto attitude + thrust -> MagisV2 [1000..2000] RC
        ax_b = 3.2 * (cmd_vx - v_x_b)
        ay_b = 3.2 * (cmd_vy - v_y_b)
        az_eff = max(-0.8 * self.gravity, 4.5 * (cmd_vz - v_z_b))
        d_mag = max(math.sqrt(ax_b ** 2 + ay_b ** 2 + (az_eff + self.gravity) ** 2), 1e-6)
        theta_d = math.asin(max(-1.0, min(1.0, ax_b / d_mag)))
        phi_d = math.atan2(-ay_b, az_eff + self.gravity)
        thrust_d = self.pluto_mass * d_mag

        rc_vals = to_magis_rc(
            phi_d, theta_d, thrust_d, yaw_act,
            drone_mass=self.pluto_mass, gravity=self.gravity
        )
        self.rc_publishers[drone_idx].publish(Int32MultiArray(data=rc_vals))

    def control_loop(self):
        now_wall = time.time()
        if now_wall < self.idle_until_wall:
            for i in range(self.num_drones):
                self._disarm_drone(i, now_wall)
            return

        dt = 1.0 / self.control_rate

        for i in range(self.num_drones):
            if i not in self.desired_states or i not in self.actual_states or i not in self.last_odom_wall_time:
                continue

            des = self.desired_states[i]
            act = self.actual_states[i]
            pos_act = act['pos']
            vel_act = act['vel']
            yaw_act = act['yaw']

            # Post-landing automatic disarm (stops residual R/P/T/Y hunting once landed)
            should_disarm = des.get('disarm', False) or (
                des['pos'][2] <= 0.035 and abs(des['vel'][2]) < 1e-4 and pos_act[2] <= 0.065
            )
            if should_disarm:
                self._disarm_drone(i, now_wall, reason=f'z={pos_act[2]:.3f}m')
                continue

            self.disarm_logged.discard(i)

            # Vision-Loss & Communication Watchdog (Sim-Time + Wall Fallback)
            wall_age = now_wall - self.last_odom_wall_time[i]
            sim_age = (
                (self.last_sim_time - self.last_odom_sim_time.get(i, self.last_sim_time))
                if self.last_sim_time is not None else 0.0
            )
            if sim_age > 0.65 or wall_age > 2.2:
                if i not in self.watchdog_warned:
                    self.get_logger().warn(
                        f'[WATCHDOG] ArUco localization lost for drone_{i} (sim={sim_age:.2f}s, wall={wall_age:.2f}s)! Holding hover / safe descent.'
                    )
                    self.watchdog_warned.add(i)
                safe_vz = -0.25 if (sim_age > 1.8 or wall_age > 4.0) else 0.0
                self._publish_commands(i, 0.0, 0.0, safe_vz, 0.0, 0.0, 0.0, 0.0, yaw_act)
                continue

            e_world = des['pos'] - pos_act

            cos_psi = math.cos(yaw_act)
            sin_psi = math.sin(yaw_act)

            e_x_b = cos_psi * e_world[0] + sin_psi * e_world[1]
            e_y_b = -sin_psi * e_world[0] + cos_psi * e_world[1]
            e_z_b = e_world[2]

            v_x_b = cos_psi * vel_act[0] + sin_psi * vel_act[1]
            v_y_b = -sin_psi * vel_act[0] + cos_psi * vel_act[1]
            v_z_b = vel_act[2]

            des_vel = des['vel']
            des_acc = des.get('acc', np.zeros(3))
            vx_des_b = cos_psi * des_vel[0] + sin_psi * des_vel[1]
            vy_des_b = -sin_psi * des_vel[0] + cos_psi * des_vel[1]
            vz_des = des_vel[2]

            vx_lead_w = des_vel[0] + 0.28 * des_acc[0]
            vy_lead_w = des_vel[1] + 0.28 * des_acc[1]
            vz_lead = des_vel[2] + 0.22 * des_acc[2]
            vx_ff_b = cos_psi * vx_lead_w + sin_psi * vy_lead_w
            vy_ff_b = -sin_psi * vx_lead_w + cos_psi * vy_lead_w
            vz_ff = vz_lead

            vz_nom = (
                vz_ff
                + self.kp_z * e_z_b
                + self.kd_z * (vz_des - v_z_b)
                + self.ki_z * self.integrals[i][2]
            )

            # Final landing flare (< 12 cm desired height while descending): zero lateral/yaw trim to prevent ground tilt
            landing_flare = (des['pos'][2] < 0.12 and vz_des <= 0.0)
            if landing_flare:
                self.integrals[i][0] *= 0.85
                self.integrals[i][1] *= 0.85
                cmd_vx = 0.0
                cmd_vy = 0.0
                cmd_vz = float(np.clip(vz_nom, -0.50, 0.05))
                cmd_yaw_rate = 0.0
                self._publish_commands(i, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate, v_x_b, v_y_b, v_z_b, yaw_act)
                continue

            is_airborne = pos_act[2] > 0.10
            cbf_active = False

            if is_airborne:
                for ax, err, lim in ((0, e_x_b, self.max_i_xy), (1, e_y_b, self.max_i_xy), (2, e_z_b, self.max_i_z)):
                    if abs(err) < 0.25:
                        self.integrals[i][ax] = np.clip(self.integrals[i][ax] + err * dt, -lim, lim)
                    else:
                        self.integrals[i][ax] *= 0.98

                # Stationary-XY anti-jiggle deadzone so pure Z waves do not couple vision noise into roll/pitch
                if math.hypot(des_vel[0], des_vel[1]) < 1e-3:
                    err_xy_mag = math.hypot(e_x_b, e_y_b)
                    v_x_d = 0.0 if (abs(v_x_b) < 0.025 and err_xy_mag < 0.03) else v_x_b
                    v_y_d = 0.0 if (abs(v_y_b) < 0.025 and err_xy_mag < 0.03) else v_y_b
                    kp_xy_eff = self.kp_xy * (0.78 + 0.22 * min(1.0, err_xy_mag / 0.03))
                    yaw_cmd_err = 0.0 if abs(yaw_act) < 0.015 else yaw_act
                else:
                    v_x_d = v_x_b
                    v_y_d = v_y_b
                    kp_xy_eff = self.kp_xy
                    yaw_cmd_err = yaw_act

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
                if v_nom_xy > 0.55:
                    scale_nom = 0.55 / v_nom_xy
                    v_nom_w[0] *= scale_nom
                    v_nom_w[1] *= scale_nom

                v_safe_w, cbf_active = self._apply_cbf_safety_world(i, pos_act, vel_act, v_nom_w, e_world, now_wall)
                if cbf_active:
                    self.integrals[i][0] *= 0.90
                    self.integrals[i][1] *= 0.90

                cmd_vx = cos_psi * v_safe_w[0] + sin_psi * v_safe_w[1]
                cmd_vy = -sin_psi * v_safe_w[0] + cos_psi * v_safe_w[1]
                cmd_vz = float(v_safe_w[2])
                cmd_yaw_rate = -self.kp_yaw * yaw_cmd_err
            else:
                self.integrals[i] = np.zeros(3)
                cmd_vx = 0.0
                cmd_vy = 0.0
                cmd_vz = float(vz_nom)
                cmd_yaw_rate = 0.0

            xy_lim = 0.90 if cbf_active else 0.70
            cmd_vx = float(np.clip(cmd_vx, -xy_lim, xy_lim))
            cmd_vy = float(np.clip(cmd_vy, -xy_lim, xy_lim))
            cmd_vz = float(np.clip(cmd_vz, -0.75, 0.75))
            cmd_yaw_rate = float(np.clip(cmd_yaw_rate, -0.8, 0.8))

            self._publish_commands(i, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate, v_x_b, v_y_b, v_z_b, yaw_act)

    def status_log_callback(self):
        active_ids = sorted(set(self.actual_states.keys()) & set(self.desired_states.keys()))
        if not active_ids:
            return

        reports = []
        for i in active_ids:
            act = self.actual_states[i]['pos']
            des = self.desired_states[i]['pos']
            h_err = math.hypot(des[0] - act[0], des[1] - act[1]) * 100.0
            tag = ' [DISARMED]' if not self.drone_enabled.get(i, False) else ''
            reports.append(f'D{i}: ({act[0]:.2f},{act[1]:.2f},{act[2]:.2f}m) err={h_err:.1f}cm{tag}')

        self.get_logger().info(f'Swarm Status: {" | ".join(reports)}')


def main(args=None):
    rclpy.init(args=args)
    node = PlutoDriftController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
