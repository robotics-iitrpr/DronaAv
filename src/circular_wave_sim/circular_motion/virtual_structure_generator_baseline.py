#!/usr/bin/env python3
"""
Virtual Structure Swarm Trajectory Generator Node (Scalable N = 1..10 Drones).
(Scattered Ground Spawn -> Takeoff -> Line Wave / Circular Wave / Safe Landing & Disarm).

Features:
  - Task 1 ('line_wave'): Collinear Y-axis stationary XY formation with vertical transverse wave.
  - Task 2 ('circle_wave'): Equispaced circular orbit formation with synchronized vertical wave.
  - Safety ('land'): Smooth minimum-jerk descent to ground floor (z=0.03m) + automatic disarm flag.
  - Exact O(K^3) Hungarian optimal non-crossing station assignment + Z convergence lanes.
  - Active-drone auto-discovery (supports 1-drone Airlink sandbox through 10-drone swarms).
  - Pre-flight bounds, separation, and velocity validation before execution.
  - Continuous RTF-interpolated Gazebo simulation time for jerk-free trajectory setpoints.
"""

import math
import os
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Int32, String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Vector3, Quaternion


def quintic_scaling(tau: float):
    tau = min(1.0, max(0.0, tau))
    s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
    ds = 30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)
    d2s = 60.0 * tau - 180.0 * (tau ** 2) + 120.0 * (tau ** 3)
    return s, ds, d2s


def solve_hungarian(cost_matrix):
    """Exact O(K^3) Kuhn-Munkres assignment returning perm[row_i] = col_j minimizing sum cost."""
    n = len(cost_matrix)
    if n == 0:
        return []
    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)
    way = [0] * (n + 1)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float('inf')] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float('inf')
            j1 = 0
            row_i0 = cost_matrix[i0 - 1]
            for j in range(1, n + 1):
                if not used[j]:
                    cur = row_i0[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    perm = [0] * n
    for j in range(1, n + 1):
        if p[j] > 0:
            perm[p[j] - 1] = j - 1
    return perm


class VirtualStructureGenerator(Node):
    def __init__(self):
        super().__init__('virtual_structure_generator')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('task_mode', 'line_wave')
        self.declare_parameter('spacing', 0.74)           # Nominal Y-axis spacing (auto-scales for N > 4)
        self.declare_parameter('line_travel_amp', 0.0)    # Zero sideways XY target drift in Task 1 by default
        self.declare_parameter('line_travel_freq', 0.08)  # Optional Y-axis oscillation frequency (Hz)
        self.declare_parameter('circle_radius', 0.74)     # Circular formation radius (m)
        self.declare_parameter('circle_omega', 0.35)      # Circular orbital angular velocity (rad/s)
        self.declare_parameter('z_hover', 1.0)            # Nominal hover altitude (m)
        self.declare_parameter('wave_amplitude', 0.22)    # Vertical wave amplitude (m)
        self.declare_parameter('wave_freq', 0.16)         # Vertical wave frequency (Hz)
        self.declare_parameter('t_takeoff', 3.5)          # Stage 1: vertical takeoff duration (s)
        self.declare_parameter('t_formation', 4.2)        # Stage 2: formation convergence duration (s)
        self.declare_parameter('t_settle', 1.3)           # Stage 3: formation hold/settle duration (s)
        self.declare_parameter('t_land', 3.5)             # Safe landing duration (s)
        self.declare_parameter('publish_rate', 25.0)      # Trajectory update rate (Hz)
        self.declare_parameter('auto_discover_drones', True)
        self.declare_parameter('discovery_timeout_s', 1.5)
        self.declare_parameter('max_init_z_m', 0.50)
        self.declare_parameter(
            'hold_until_command',
            os.environ.get('HOLD_UNTIL_COMMAND', 'false').lower() in ('true', '1', 'yes'),
        )

        self.num_drones = max(1, min(10, int(self.get_parameter('num_drones').value)))
        self.max_drones = 10
        self.task_mode = self.get_parameter('task_mode').value
        self.spacing = float(self.get_parameter('spacing').value)
        self.line_travel_amp = float(self.get_parameter('line_travel_amp').value)
        self.line_travel_freq = float(self.get_parameter('line_travel_freq').value)
        self.circle_radius = float(self.get_parameter('circle_radius').value)
        self.eff_circle_radius = self.circle_radius
        self.circle_omega = float(self.get_parameter('circle_omega').value)
        self.z_hover = float(self.get_parameter('z_hover').value)
        self.wave_amplitude = float(self.get_parameter('wave_amplitude').value)
        self.wave_freq = float(self.get_parameter('wave_freq').value)
        self.t_takeoff = float(self.get_parameter('t_takeoff').value)
        self.t_formation = float(self.get_parameter('t_formation').value)
        self.t_settle = float(self.get_parameter('t_settle').value)
        self.t_land = float(self.get_parameter('t_land').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.auto_discover_drones = bool(self.get_parameter('auto_discover_drones').value)
        self.discovery_timeout_s = float(self.get_parameter('discovery_timeout_s').value)
        self.max_init_z_m = float(self.get_parameter('max_init_z_m').value)
        self.hold_until_command = bool(self.get_parameter('hold_until_command').value)
        self.operator_launch_approved = not self.hold_until_command

        self.omega = 2.0 * math.pi * self.wave_freq
        self.omega_travel = 2.0 * math.pi * self.line_travel_freq

        # Swarm mission state
        self.initial_poses = {}
        self.active_drones = []
        self.stage2_start_z = {}
        self.latest_poses = {}
        self.last_cmd_poses = {}
        self.land_start_poses = {}
        self.target_x = {}
        self.target_y = {}
        self.target_theta0 = {}
        self.target_phase = {}
        self.convergence_z_lanes = {i: 0.0 for i in range(self.max_drones)}
        self.initialized_swarm = False
        self.current_stage = None
        self.start_sim_time = None
        self.land_start_sim_time = None
        self.latest_sim_time = None
        self.latest_stamp_msg = None
        self.first_detect_sim_time = None
        self.first_detect_wall_time = None
        self.anchor_sim_time = None
        self.anchor_wall_time = None
        self.est_rtf = 0.85
        self.last_eval_sim_time = 0.0
        self.ignore_odom_until_wall = 0.0
        self.last_status_pub_mono = 0.0

        self.create_subscription(Empty, '/swarm/reset', self.reset_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self.estop_cb, 10)
        self.create_subscription(String, '/swarm/set_task', self.set_task_cb, 10)
        self.create_subscription(Int32, '/swarm/set_num_drones', self.set_num_drones_cb, 10)
        self.status_pub = self.create_publisher(String, '/swarm/status_text', 10)

        self.odom_subs = {}
        self.publishers_dict = {}
        for i in range(self.max_drones):
            self.odom_subs[i] = self.create_subscription(
                Odometry,
                f'/aruco/drone_{i}/odometry',
                lambda msg, idx=i: self.aruco_odom_cb(idx, msg),
                10
            )
            self.publishers_dict[i] = self.create_publisher(
                Odometry,
                f'/drone_{i}/desired_state',
                10
            )

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.get_logger().info(
            f'Virtual Structure Node started (task={self.task_mode}, drones={self.num_drones}/{self.max_drones}, '
            f'line_travel_amp={self.line_travel_amp:.2f}m, auto_discover={self.auto_discover_drones}). '
            'Waiting for 10ft Overhead ArUco detections...'
        )

    def set_num_drones_cb(self, msg: Int32):
        new_n = max(1, min(self.max_drones, int(msg.data)))
        if new_n == self.num_drones:
            return
        self.num_drones = new_n
        self.reset_cb(Empty())
        self.get_logger().info(f'Updated planned swarm drone count via GUI: N={self.num_drones}')

    def reset_cb(self, _msg: Empty):
        self.initial_poses.clear()
        self.active_drones = []
        self.stage2_start_z.clear()
        self.latest_poses.clear()
        self.last_cmd_poses.clear()
        self.land_start_poses.clear()
        self.target_x.clear()
        self.target_y.clear()
        self.target_theta0.clear()
        self.target_phase.clear()
        self.convergence_z_lanes = {i: 0.0 for i in range(self.max_drones)}
        self.initialized_swarm = False
        self.current_stage = None
        self.start_sim_time = None
        self.land_start_sim_time = None
        self.latest_sim_time = None
        self.first_detect_sim_time = None
        self.first_detect_wall_time = None
        self.anchor_sim_time = None
        self.anchor_wall_time = None
        self.est_rtf = 0.85
        self.last_eval_sim_time = 0.0
        self.operator_launch_approved = not self.hold_until_command
        if self.task_mode in ('land', 'estop'):
            self.task_mode = 'line_wave'
        self.ignore_odom_until_wall = time.time() + 0.55
        self._publish_status_text('RESET: Waiting for ArUco ground settle...')
        self.get_logger().info('Swarm Reset received! Waiting 0.55s for ground settle before re-capturing scattered poses...')

    def estop_cb(self, _msg: Empty):
        self.task_mode = 'estop'
        self.current_stage = None
        self._log_stage_transition('EMERGENCY STOP (DISARMED)', 'Immediate motor kill commanded!')

    def _get_current_sim_time(self) -> float:
        if self.latest_sim_time is None:
            return 0.0
        return max(self.latest_sim_time, self.last_eval_sim_time)

    def set_task_cb(self, msg: String):
        req_mode = msg.data.strip().lower()
        if req_mode not in ('line_wave', 'circle_wave', 'land'):
            self.get_logger().warn(f'Ignoring unknown task_mode "{msg.data}"')
            return

        if not self.initialized_swarm or self.latest_sim_time is None:
            self.task_mode = req_mode
            if req_mode in ('line_wave', 'circle_wave'):
                self.operator_launch_approved = True
                self._try_initialize_swarm(time.monotonic())
            self.get_logger().info(f'Task mode selected before launch: {self.task_mode}')
            return

        t_now = self._get_current_sim_time()
        ids = self.active_drones if self.active_drones else sorted(self.initial_poses.keys())

        if req_mode == 'land':
            for i in ids:
                self.land_start_poses[i] = self.last_cmd_poses.get(
                    i, self.latest_poses.get(i, (0.0, 0.0, self.z_hover))
                )
            self.task_mode = 'land'
            self.land_start_sim_time = t_now
            self.current_stage = None
            self._log_stage_transition(
                'SAFE LANDING',
                f'Descending smoothly from current positions to z=0.03m ({self.t_land:.1f}s)'
            )
            return

        was_grounded = (
            self.task_mode in ('land', 'estop')
            and max(self.latest_poses.get(i, (0.0, 0.0, 0.0))[2] for i in ids) < 0.25
        )

        for i in ids:
            if was_grounded:
                p = self.latest_poses.get(i, self.initial_poses[i])
                self.initial_poses[i] = (p[0], p[1], max(0.03, p[2]))
                self.stage2_start_z[i] = self.z_hover
            else:
                cur = self.last_cmd_poses.get(i, self.latest_poses.get(i, self.initial_poses[i]))
                self.initial_poses[i] = cur
                self.stage2_start_z[i] = cur[2]

        self.task_mode = req_mode
        if self.task_mode == 'line_wave':
            self._assign_line_stations(preserve_start_time=True)
        else:
            self._assign_circle_stations(preserve_start_time=True)

        self.start_sim_time = t_now if was_grounded else (t_now - self.t_takeoff)
        self.current_stage = None
        phase_desc = 'Stage 1 takeoff' if was_grounded else 'smooth Stage 2 convergence'
        self.get_logger().info(f'Switched mission live to {self.task_mode}; executing {phase_desc}.')

    def _try_initialize_swarm(self, now_mono: float):
        if self.initialized_swarm or self.latest_sim_time is None or not self.initial_poses:
            return
        if not self.operator_launch_approved:
            if (now_mono - self.last_status_pub_mono) > 0.5:
                self._publish_status_text(
                    f'STANDBY: {len(self.initial_poses)}/{self.num_drones} READY ON PAD (Click Task 1/2)'
                )
                self.last_status_pub_mono = now_mono
            return
        if self.first_detect_sim_time is None:
            self.first_detect_sim_time = self.latest_sim_time
        if self.first_detect_wall_time is None:
            self.first_detect_wall_time = now_mono

        all_found = len(self.initial_poses) == self.num_drones
        timed_out = self.auto_discover_drones and (
            (self.latest_sim_time - self.first_detect_sim_time) >= self.discovery_timeout_s
            or (now_mono - self.first_detect_wall_time) >= 2.5
        )
        if not (all_found or timed_out):
            return

        if not all_found:
            self.get_logger().info(
                f'Auto-discovered {len(self.initial_poses)}/{self.num_drones} active drone(s): '
                f'{sorted(self.initial_poses.keys())}. Launching swarm!'
            )

        if self.task_mode == 'circle_wave':
            self._assign_circle_stations(preserve_start_time=False)
        else:
            if self.task_mode == 'land':
                self.task_mode = 'line_wave'
            self._assign_line_stations(preserve_start_time=False)

    def aruco_odom_cb(self, drone_idx: int, msg: Odometry):
        if time.time() < self.ignore_odom_until_wall:
            return

        p = msg.pose.pose.position
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.latest_sim_time is not None and t_sim < self.latest_sim_time - 0.5:
            self.reset_cb(Empty())
            return

        now_mono = time.monotonic()
        if t_sim > 0.0:
            self.latest_sim_time = t_sim
            self.latest_stamp_msg = msg.header.stamp
            if self.anchor_sim_time is None or t_sim > self.anchor_sim_time + 1e-4:
                if self.anchor_sim_time is not None and self.anchor_wall_time is not None:
                    dt_s = t_sim - self.anchor_sim_time
                    dt_w = now_mono - self.anchor_wall_time
                    if 0.01 < dt_w < 1.0 and 0.005 < dt_s < 0.5:
                        inst_rtf = min(1.15, max(0.15, dt_s / dt_w))
                        self.est_rtf = 0.65 * self.est_rtf + 0.35 * inst_rtf
                self.anchor_sim_time = t_sim
                self.anchor_wall_time = now_mono

        self.latest_poses[drone_idx] = (p.x, p.y, p.z)

        if not self.initialized_swarm and p.z < self.max_init_z_m:
            is_new = drone_idx not in self.initial_poses
            if is_new or not self.operator_launch_approved:
                self.initial_poses[drone_idx] = (p.x, p.y, max(0.03, p.z))
                self.stage2_start_z[drone_idx] = self.z_hover
            if is_new:
                if self.first_detect_sim_time is None and self.latest_sim_time is not None:
                    self.first_detect_sim_time = self.latest_sim_time
                if self.first_detect_wall_time is None:
                    self.first_detect_wall_time = now_mono
            self._try_initialize_swarm(now_mono)

    def _solve_optimal_assignment(self, starts_xy, targets_xy):
        """Find assignment active_pos_i -> station_rank minimizing total squared distance (exact O(K^3))."""
        k = len(starts_xy)
        cost_matrix = [
            [
                (targets_xy[r][0] - starts_xy[idx][0]) ** 2
                + (targets_xy[r][1] - starts_xy[idx][1]) ** 2
                for r in range(k)
            ]
            for idx in range(k)
        ]
        return solve_hungarian(cost_matrix)

    def _compute_convergence_z_lanes(self, active_ids, starts_xy, perm, targets_xy):
        """Stagger Stage-2 altitude bell offsets if any linear paths pass closer than 0.62 m in XY."""
        k = len(active_ids)
        need_lanes = False
        s_samples = [step / 24.0 for step in range(25)]
        for a in range(k):
            sa = starts_xy[a]
            ta = targets_xy[perm[a]]
            for b in range(a + 1, k):
                sb = starts_xy[b]
                tb = targets_xy[perm[b]]
                for s in s_samples:
                    ax = sa[0] + s * (ta[0] - sa[0])
                    ay = sa[1] + s * (ta[1] - sa[1])
                    bx = sb[0] + s * (tb[0] - sb[0])
                    by = sb[1] + s * (tb[1] - sb[1])
                    if math.hypot(ax - bx, ay - by) < 0.62:
                        need_lanes = True
                        break
                if need_lanes:
                    break
            if need_lanes:
                break

        lane_step = min(0.12, 0.42 / max(1, k - 1)) if k > 1 else 0.0
        for pos_idx, drone_id in enumerate(active_ids):
            if need_lanes and k > 1:
                rank = perm[pos_idx]
                self.convergence_z_lanes[drone_id] = (rank - 0.5 * (k - 1)) * lane_step
            else:
                self.convergence_z_lanes[drone_id] = 0.0

    def _assign_line_stations(self, preserve_start_time: bool = False):
        active_ids = sorted(self.initial_poses.keys())
        self.active_drones = active_ids
        k = len(active_ids)
        eff_spacing = self.spacing if k <= 1 else min(self.spacing, 2.22 / (k - 1))
        y_start = -0.5 * (k - 1) * eff_spacing
        targets_xy = [(0.0, y_start + r * eff_spacing) for r in range(k)]
        phases = [r * (2.0 * math.pi / max(4, k)) for r in range(k)]

        starts_xy = [(self.initial_poses[i][0], self.initial_poses[i][1]) for i in active_ids]
        perm = self._solve_optimal_assignment(starts_xy, targets_xy)
        self._compute_convergence_z_lanes(active_ids, starts_xy, perm, targets_xy)

        assignment_summary = []
        for pos_idx, drone_idx in enumerate(active_ids):
            rank = perm[pos_idx]
            tx, ty = targets_xy[rank]
            self.target_x[drone_idx] = tx
            self.target_y[drone_idx] = ty
            self.target_phase[drone_idx] = phases[rank]
            x0, y0, _ = self.initial_poses[drone_idx]
            assignment_summary.append(
                f'drone_{drone_idx}: ({x0:.2f},{y0:.2f}) -> line=(0.00,{ty:.2f}) z_lane={self.convergence_z_lanes[drone_idx]:+.2f}m'
            )

        if not preserve_start_time:
            self.start_sim_time = self.latest_sim_time
            self.last_eval_sim_time = self.latest_sim_time or 0.0
        self.initialized_swarm = True
        self.get_logger().info(
            f'Line Formation Stations Assigned (K={k}, spacing={eff_spacing:.2f}m):\n  ' + '\n  '.join(assignment_summary)
        )
        self._run_preflight_validation('line_wave')

    def _assign_circle_stations(self, preserve_start_time: bool = False):
        active_ids = sorted(self.initial_poses.keys())
        self.active_drones = active_ids
        k = len(active_ids)
        eff_r = 0.45 if k == 1 else min(1.05, max(self.circle_radius, (k * 0.36) / (2.0 * math.pi)))
        self.eff_circle_radius = eff_r
        targets_xy = [
            (
                eff_r * math.cos(r * (2.0 * math.pi / k)),
                eff_r * math.sin(r * (2.0 * math.pi / k)),
            )
            for r in range(k)
        ]
        phases = [r * (2.0 * math.pi / max(4, k)) for r in range(k)]

        starts_xy = [(self.initial_poses[i][0], self.initial_poses[i][1]) for i in active_ids]
        perm = self._solve_optimal_assignment(starts_xy, targets_xy)
        self._compute_convergence_z_lanes(active_ids, starts_xy, perm, targets_xy)

        assignment_summary = []
        for pos_idx, drone_idx in enumerate(active_ids):
            rank = perm[pos_idx]
            theta0 = rank * (2.0 * math.pi / k)
            tx, ty = targets_xy[rank]
            self.target_theta0[drone_idx] = theta0
            self.target_x[drone_idx] = tx
            self.target_y[drone_idx] = ty
            self.target_phase[drone_idx] = phases[rank]
            x0, y0, _ = self.initial_poses[drone_idx]
            assignment_summary.append(
                f'drone_{drone_idx}: ({x0:.2f},{y0:.2f}) -> circle=({tx:.2f},{ty:.2f}) z_lane={self.convergence_z_lanes[drone_idx]:+.2f}m'
            )

        if not preserve_start_time:
            self.start_sim_time = self.latest_sim_time
            self.last_eval_sim_time = self.latest_sim_time or 0.0
        self.initialized_swarm = True
        self.get_logger().info(
            f'Circle Formation Stations Assigned (K={k}, R={eff_r:.2f}m):\n  ' + '\n  '.join(assignment_summary)
        )
        self._run_preflight_validation('circle_wave')

    def _eval_trajectory_at(self, drone_idx: int, t: float, mode_name: str):
        """Evaluate Stage 1..4 reference position, velocity, and acceleration at relative mission time t."""
        x0, y0, z0 = self.initial_poses[drone_idx]
        x_form = self.target_x[drone_idx]
        y_form = self.target_y[drone_idx]
        phase_i = self.target_phase[drone_idx]

        t1_end = self.t_takeoff
        t2_end = t1_end + self.t_formation
        t3_end = t2_end + self.t_settle

        if t < t1_end:
            tau = t / self.t_takeoff
            s, ds, d2s = quintic_scaling(tau)
            x_des = x0
            y_des = y0
            z_des = z0 + (self.z_hover - z0) * s
            vx_des = 0.0
            vy_des = 0.0
            vz_des = (self.z_hover - z0) * (ds / self.t_takeoff)
            ax_des = 0.0
            ay_des = 0.0
            az_des = (self.z_hover - z0) * (d2s / (self.t_takeoff ** 2))
            return x_des, y_des, z_des, vx_des, vy_des, vz_des, ax_des, ay_des, az_des

        if t < t2_end:
            tau = (t - t1_end) / self.t_formation
            s, ds, d2s = quintic_scaling(tau)
            dx = x_form - x0
            dy = y_form - y0
            z_s2 = self.stage2_start_z.get(drone_idx, self.z_hover)
            dz = self.z_hover - z_s2

            x_des = x0 + dx * s
            y_des = y0 + dy * s
            z_des = z_s2 + dz * s

            inv_t = 1.0 / self.t_formation
            inv_t2 = inv_t * inv_t
            vx_des = dx * ds * inv_t
            vy_des = dy * ds * inv_t
            vz_des = dz * ds * inv_t
            ax_des = dx * d2s * inv_t2
            ay_des = dy * d2s * inv_t2
            az_des = dz * d2s * inv_t2

            z_amp = self.convergence_z_lanes.get(drone_idx, 0.0)
            if abs(z_amp) > 1e-6:
                sin_pi_s = math.sin(math.pi * s)
                cos_pi_s = math.cos(math.pi * s)
                ds_dt = ds * inv_t
                d2s_dt2 = d2s * inv_t2
                z_des += z_amp * sin_pi_s
                vz_des += z_amp * math.pi * cos_pi_s * ds_dt
                az_des += z_amp * math.pi * (
                    cos_pi_s * d2s_dt2 - math.pi * sin_pi_s * (ds_dt * ds_dt)
                )
            return x_des, y_des, z_des, vx_des, vy_des, vz_des, ax_des, ay_des, az_des

        if t < t3_end:
            return x_form, y_form, self.z_hover, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

        t_in_wave = t - t3_end
        t_ramp = 2.0
        if t_in_wave < t_ramp:
            u_r = max(0.0, t_in_wave / t_ramp)
            ramp_scale, ds_r, d2s_r = quintic_scaling(u_r)
            dramp_dt = ds_r / t_ramp
            d2ramp_dt2 = d2s_r / (t_ramp ** 2)
        else:
            u_r = 1.0
            ramp_scale, dramp_dt, d2ramp_dt2 = 1.0, 0.0, 0.0

        phase = self.omega * t_in_wave - phase_i
        sin_p = math.sin(phase)
        cos_p = math.cos(phase)
        z_des = self.z_hover + ramp_scale * self.wave_amplitude * sin_p
        vz_des = self.wave_amplitude * (
            dramp_dt * sin_p + ramp_scale * self.omega * cos_p
        )
        az_des = self.wave_amplitude * (
            (d2ramp_dt2 - ramp_scale * (self.omega ** 2)) * sin_p
            + 2.0 * dramp_dt * self.omega * cos_p
        )

        if mode_name == 'circle_wave':
            k = max(1, len(self.active_drones))
            theta0 = self.target_theta0.get(drone_idx, drone_idx * (2.0 * math.pi / k))
            theta_dot = ramp_scale * self.circle_omega
            theta_ddot = dramp_dt * self.circle_omega
            if t_in_wave < t_ramp:
                int_ramp = t_ramp * (2.5 * (u_r ** 4) - 3.0 * (u_r ** 5) + (u_r ** 6))
                theta_i = theta0 + self.circle_omega * int_ramp
            else:
                theta_i = theta0 + self.circle_omega * (0.5 * t_ramp + (t_in_wave - t_ramp))
            x_des = self.eff_circle_radius * math.cos(theta_i)
            y_des = self.eff_circle_radius * math.sin(theta_i)
            vx_des = -self.eff_circle_radius * theta_dot * math.sin(theta_i)
            vy_des = self.eff_circle_radius * theta_dot * math.cos(theta_i)
            ax_des = -self.eff_circle_radius * (theta_ddot * math.sin(theta_i) + (theta_dot ** 2) * math.cos(theta_i))
            ay_des = self.eff_circle_radius * (theta_ddot * math.cos(theta_i) - (theta_dot ** 2) * math.sin(theta_i))
        else:
            if abs(self.line_travel_amp) > 1e-6:
                travel_phase = self.omega_travel * t_in_wave
                y_travel = ramp_scale * self.line_travel_amp * math.sin(travel_phase)
                vy_travel = self.line_travel_amp * (
                    dramp_dt * math.sin(travel_phase) + ramp_scale * self.omega_travel * math.cos(travel_phase)
                )
                ay_travel = self.line_travel_amp * (
                    2.0 * dramp_dt * self.omega_travel * math.cos(travel_phase)
                    - ramp_scale * (self.omega_travel ** 2) * math.sin(travel_phase)
                )
            else:
                y_travel, vy_travel, ay_travel = 0.0, 0.0, 0.0
            x_des = 0.0
            y_des = y_form + y_travel
            vx_des = 0.0
            vy_des = vy_travel
            ax_des = 0.0
            ay_des = ay_travel

        return x_des, y_des, z_des, vx_des, vy_des, vz_des, ax_des, ay_des, az_des

    def _run_preflight_validation(self, mode_name: str):
        """Sample Stages 1..4 to verify arena bounds, velocity caps, and planned separation before execution."""
        ids = self.active_drones
        if not ids:
            return True
        t_horizon = self.t_takeoff + self.t_formation + self.t_settle + 2.5 + (1.0 / max(0.05, self.wave_freq))
        n_samples = 120
        max_abs_x = 0.0
        max_abs_y = 0.0
        min_z = float('inf')
        max_z = 0.0
        v_max = 0.0
        min_sep_3d = float('inf')

        for s_idx in range(n_samples):
            t_s = t_horizon * (s_idx / max(1, n_samples - 1))
            pts = []
            for d_id in ids:
                x, y, z, vx, vy, vz, _, _, _ = self._eval_trajectory_at(d_id, t_s, mode_name)
                max_abs_x = max(max_abs_x, abs(x))
                max_abs_y = max(max_abs_y, abs(y))
                min_z = min(min_z, z)
                max_z = max(max_z, z)
                v_max = max(v_max, math.sqrt(vx * vx + vy * vy + vz * vz))
                pts.append((x, y, z))
            for a in range(len(pts)):
                for b in range(a + 1, len(pts)):
                    d3 = math.sqrt(
                        (pts[a][0] - pts[b][0]) ** 2
                        + (pts[a][1] - pts[b][1]) ** 2
                        + (pts[a][2] - pts[b][2]) ** 2
                    )
                    if d3 < min_sep_3d:
                        min_sep_3d = d3

        bounds_ok = (max_abs_x <= 1.38 and max_abs_y <= 1.38 and 0.02 <= min_z and max_z <= 2.45)
        sep_ok = (len(ids) < 2) or (min_sep_3d >= 0.22)
        min_sep_str = f'{min_sep_3d:.2f}m' if len(ids) >= 2 else 'N/A(1-drone)'
        tag = 'PASSED' if (bounds_ok and sep_ok) else 'WARNING'
        summary = (
            f'[PRE-FLIGHT VALIDATION {tag}] task={mode_name}, active_drones={len(ids)}, '
            f'bounds_ok={bounds_ok}, min_planned_sep={min_sep_str}, v_max={v_max:.2f}m/s'
        )
        if bounds_ok and sep_ok:
            self.get_logger().info(summary)
        else:
            self.get_logger().warn(summary)
        return bounds_ok and sep_ok

    def _publish_status_text(self, text: str):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def _log_stage_transition(self, stage_name: str, description: str):
        if self.current_stage != stage_name:
            self.current_stage = stage_name
            self.get_logger().info(f'>>> [MISSION STAGE: {stage_name}] {description}')
            self._publish_status_text(f'{self.task_mode.upper()} | {stage_name}')

    def timer_callback(self):
        now_mono = time.monotonic()
        if not self.initialized_swarm:
            self._try_initialize_swarm(now_mono)
            return
        if self.start_sim_time is None or self.latest_sim_time is None:
            return

        if self.anchor_sim_time is not None and self.anchor_wall_time is not None:
            raw_interp = self.anchor_sim_time + max(0.0, now_mono - self.anchor_wall_time) * self.est_rtf
            t_sim_smooth = max(
                self.last_eval_sim_time,
                min(self.anchor_sim_time + 0.090, raw_interp),
            )
        else:
            t_sim_smooth = max(self.last_eval_sim_time, self.latest_sim_time)
        self.last_eval_sim_time = t_sim_smooth

        stamp_out = self.latest_stamp_msg if self.latest_stamp_msg is not None else self.get_clock().now().to_msg()
        ids = self.active_drones if self.active_drones else list(range(self.num_drones))

        # Instant Emergency Stop Mode
        if self.task_mode == 'estop':
            self._log_stage_transition('EMERGENCY STOP (DISARMED)', 'Motors immediately disarmed')
            for i in ids:
                lx0, ly0, _ = self.latest_poses.get(i, self.last_cmd_poses.get(i, (0.0, 0.0, 0.03)))
                self._publish_desired(i, stamp_out, lx0, ly0, 0.030, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
            return

        # Safe Landing Mode
        if self.task_mode == 'land' and self.land_start_sim_time is not None:
            t_l = max(0.0, t_sim_smooth - self.land_start_sim_time)
            z_floor = 0.030
            if t_l < self.t_land:
                self._log_stage_transition('SAFE LANDING', f'Descending smoothly ({t_l:.1f}/{self.t_land:.1f}s)')
                tau = t_l / self.t_land
                s, ds, d2s = quintic_scaling(tau)
                ds_dt = ds / self.t_land
                d2s_dt2 = d2s / (self.t_land ** 2)
                disarm_flag = 0.0
            else:
                self._log_stage_transition('LANDED (DISARMED)', f'Touchdown complete at z={z_floor:.2f}m; motors disarmed')
                s, ds_dt, d2s_dt2 = 1.0, 0.0, 0.0
                disarm_flag = 1.0

            if now_mono - self.last_status_pub_mono > 0.5:
                self._publish_status_text(f'LAND | {self.current_stage}')
                self.last_status_pub_mono = now_mono

            for i in ids:
                lx0, ly0, lz0 = self.land_start_poses.get(i, self.last_cmd_poses.get(i, (0.0, 0.0, self.z_hover)))
                z_des = lz0 + (z_floor - lz0) * s
                vz_des = (z_floor - lz0) * ds_dt
                az_des = (z_floor - lz0) * d2s_dt2
                self._publish_desired(i, stamp_out, lx0, ly0, z_des, 0.0, 0.0, vz_des, 0.0, 0.0, az_des, disarm_flag)
            return

        t = max(0.0, t_sim_smooth - self.start_sim_time)
        t1_end = self.t_takeoff
        t2_end = t1_end + self.t_formation
        t3_end = t2_end + self.t_settle

        if t < t1_end:
            self._log_stage_transition(
                '1/4 VERTICAL TAKEOFF',
                f'Rising from scattered ground spots to z_hover={self.z_hover:.2f}m ({self.t_takeoff:.1f}s)'
            )
        elif t < t2_end:
            target_label = 'collinear Y-axis line' if self.task_mode == 'line_wave' else f'circle R={self.eff_circle_radius:.2f}m'
            self._log_stage_transition(
                f'2/4 {self.task_mode.upper()} CONVERGENCE',
                f'Converging smoothly into {target_label} ({self.t_formation:.1f}s)'
            )
        elif t < t3_end:
            self._log_stage_transition(
                '3/4 FORMATION SETTLE',
                f'Stabilizing {self.task_mode} formation before wave ({self.t_settle:.1f}s)'
            )
        else:
            wave_desc = 'Y-axis vertical rope wave' if self.task_mode == 'line_wave' else 'rotating circular wave'
            self._log_stage_transition(
                f'4/4 {self.task_mode.upper()}',
                f'Executing synchronized {wave_desc} (Amp={self.wave_amplitude}m, Freq={self.wave_freq}Hz)'
            )

        if now_mono - self.last_status_pub_mono > 0.5 and self.current_stage:
            self._publish_status_text(f'{self.task_mode.upper()} | {self.current_stage}')
            self.last_status_pub_mono = now_mono

        for i in ids:
            x_d, y_d, z_d, vx_d, vy_d, vz_d, ax_d, ay_d, az_d = self._eval_trajectory_at(i, t, self.task_mode)
            self._publish_desired(i, stamp_out, x_d, y_d, z_d, vx_d, vy_d, vz_d, ax_d, ay_d, az_d, 0.0)

    def _publish_desired(self, drone_idx: int, stamp_out, x_des: float, y_des: float, z_des: float,
                         vx_des: float, vy_des: float, vz_des: float,
                         ax_des: float = 0.0, ay_des: float = 0.0, az_des: float = 0.0,
                         disarm_flag: float = 0.0):
        self.last_cmd_poses[drone_idx] = (float(x_des), float(y_des), float(z_des))
        msg = Odometry()
        msg.header.stamp = stamp_out
        msg.header.frame_id = 'world'
        msg.child_frame_id = f'drone_{drone_idx}/base_link'
        msg.pose.pose.position = Point(x=float(x_des), y=float(y_des), z=float(z_des))
        msg.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        msg.twist.twist.linear = Vector3(x=float(vx_des), y=float(vy_des), z=float(vz_des))
        msg.twist.twist.angular = Vector3(x=0.0, y=0.0, z=0.0)
        msg.twist.covariance[0] = float(ax_des)
        msg.twist.covariance[1] = float(ay_des)
        msg.twist.covariance[2] = float(az_des)
        msg.twist.covariance[3] = float(disarm_flag)
        self.publishers_dict[drone_idx].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualStructureGenerator()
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
