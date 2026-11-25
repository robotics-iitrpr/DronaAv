#!/usr/bin/env python3
"""
Scalable Multi-UAV Circular Rotating Wave Trajectory Generator.

ROS 2 Jazzy node implementing a 5-stage finite state machine and decoupled
orbital + vertical travelling-wave trajectory generator for N >= 4 quadrotors.

Key Integrated Capabilities:
  - Dynamic N-drone namespace & safe radius scaling (default N=4, R=0.80 m)
  - Selectable localization source ('sim' -> /<ns>/odometry, 'vision' -> /<ns>/vision/odom)
  - Non-crossing minimum-chord circular slot assignment from arbitrary/scattered spawns
  - Symmetric zero-jerk quintic minimum-jerk splines & wave ramp-in / ramp-out envelopes
  - Dual/single 10 ft (3.05 m) overhead camera FOV frustum validation at wave crest
  - Continuous 50 Hz 250 ms telemetry watchdog & 3D pairwise collision guard (d_safe = 0.40 m)
  - Automatic Gazebo clock-rollback ('|<<') & live /swarm/reset mission recovery
"""

from enum import Enum
from functools import partial
import math
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, String


class SwarmState(Enum):
    """Finite state machine phases for circular wave execution."""

    WAITING_ODOM = 0
    TAKEOFF = 1
    ALIGN_CIRCLE = 2
    CIRCULAR_WAVE = 3
    LAND = 4
    COMPLETED = 5


class CircularStructureGenerator(Node):
    """Scalable N-drone circular rotating wave trajectory generator node."""

    def __init__(self) -> None:
        super().__init__('circular_structure_generator')

        # 1. Declare ROS 2 parameters
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')  # 'sim' or 'vision'
        self.declare_parameter('radius', 0.80)
        self.declare_parameter('z_base', 1.30)
        self.declare_parameter('amplitude', 0.30)
        self.declare_parameter('t_rot', 12.0)
        self.declare_parameter('t_wave', 6.0)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('d_safe', 0.40)
        self.declare_parameter('takeoff_duration', 4.0)
        self.declare_parameter('align_duration', 5.0)
        self.declare_parameter('wave_ramp_duration', 2.0)
        self.declare_parameter('max_wave_duration', 0.0)
        self.declare_parameter('land_duration', 4.0)
        self.declare_parameter('settle_tolerance', 0.08)
        self.declare_parameter('watchdog_timeout', 0.25)
        self.declare_parameter('ceiling_height', 3.05)
        self.declare_parameter('camera_hfov_deg', 70.0)
        self.declare_parameter('camera_offset_x', 0.30)

        # 2. Read and validate parameters
        self.num_drones: int = int(self.get_parameter('num_drones').value)
        if self.num_drones < 1:
            raise ValueError('Parameter num_drones must be >= 1.')

        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(self.get_parameter('localization_source').value).lower()
        self.drone_namespaces: List[str] = [
            f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)
        ]

        requested_radius: float = float(self.get_parameter('radius').value)
        self.z_base: float = float(self.get_parameter('z_base').value)
        self.amplitude: float = float(self.get_parameter('amplitude').value)
        self.t_rot: float = float(self.get_parameter('t_rot').value)
        self.t_wave: float = float(self.get_parameter('t_wave').value)
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        self.d_safe: float = float(self.get_parameter('d_safe').value)
        self.takeoff_duration: float = float(self.get_parameter('takeoff_duration').value)
        self.align_duration: float = float(self.get_parameter('align_duration').value)
        self.wave_ramp_duration: float = float(self.get_parameter('wave_ramp_duration').value)
        self.max_wave_duration: float = float(self.get_parameter('max_wave_duration').value)
        self.land_duration: float = float(self.get_parameter('land_duration').value)
        self.settle_tolerance: float = float(self.get_parameter('settle_tolerance').value)
        self.watchdog_timeout: float = float(self.get_parameter('watchdog_timeout').value)
        self.ceiling_height: float = float(self.get_parameter('ceiling_height').value)
        self.camera_hfov_deg: float = float(self.get_parameter('camera_hfov_deg').value)
        self.camera_offset_x: float = abs(float(self.get_parameter('camera_offset_x').value))

        if self.rate_hz <= 0.0:
            raise ValueError('Parameter rate_hz must be > 0.')

        # Clamp wave amplitude if needed so wave troughs never strike the arena floor
        max_safe_amp = max(0.0, self.z_base - 0.20)
        if self.amplitude > max_safe_amp:
            self.get_logger().warn(
                f'Amplitude {self.amplitude:.2f}m reduced to {max_safe_amp:.2f}m for floor safety.'
            )
            self.amplitude = max_safe_amp

        # 3. Compute safe formation radius and verify 10 ft ceiling camera frustum
        self.radius: float = self._compute_and_validate_radius(requested_radius)

        # 4. Precompute angular rates and phase spacing
        self.omega_rot: float = (2.0 * math.pi) / self.t_rot if self.t_rot > 0.0 else 0.0
        self.omega_wave: float = (2.0 * math.pi) / self.t_wave if self.t_wave > 0.0 else 0.0
        self.delta_phi: float = (2.0 * math.pi) / float(self.num_drones)
        self.dt: float = 1.0 / self.rate_hz

        # 5. Finite State Machine & phase integrators
        self.state: SwarmState = SwarmState.WAITING_ODOM
        self.state_start_time: Optional[float] = None
        self.wave_active_time: float = 0.0
        self.orbital_phase: float = 0.0
        self.wave_phase: float = 0.0
        self.landing_requested: bool = False
        self.ramp_down_start_time: Optional[float] = None

        self.center_x: float = 0.0
        self.center_y: float = 0.0
        self.slot_assignment: Dict[str, int] = {
            ns: i for i, ns in enumerate(self.drone_namespaces)
        }
        self.odom_cache: Dict[str, Tuple[float, float, float, float]] = {}
        self.takeoff_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.align_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.land_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.last_commanded_poses: Dict[str, Tuple[float, float, float]] = {}

        self.last_msg_sim_time: Dict[str, float] = {}
        self.ignore_odom_until_wall: float = 0.0
        self._watchdog_frozen: bool = False
        self._collision_frozen: bool = False

        # 6. Create per-drone subscribers and publishers
        self.odom_subs = {}
        self.pose_pubs = {}
        self.vel_pubs = {}

        for ns in self.drone_namespaces:
            odom_topic = (
                f'/{ns}/vision/odom'
                if self.localization_source == 'vision'
                else f'/{ns}/odometry'
            )
            self.odom_subs[ns] = self.create_subscription(
                Odometry,
                odom_topic,
                partial(self._odom_callback, drone_ns=ns),
                10,
            )
            self.pose_pubs[ns] = self.create_publisher(
                PoseStamped,
                f'/{ns}/target_pose',
                10,
            )
            self.vel_pubs[ns] = self.create_publisher(
                Twist,
                f'/{ns}/cmd_vel',
                10,
            )

        self.reset_sub = self.create_subscription(
            Empty,
            '/swarm/reset',
            self._reset_callback,
            10,
        )
        self.land_sub = self.create_subscription(
            Empty,
            '/swarm/land',
            self._land_command_callback,
            10,
        )
        self.state_pub = self.create_publisher(String, '/swarm/state', 10)
        self.timer = self.create_timer(self.dt, self._control_loop)

        self.get_logger().info(
            f'Initialized CircularStructureGenerator | N={self.num_drones} '
            f'({self.drone_namespaces}) | source={self.localization_source} | '
            f'R={self.radius:.2f}m, z_base={self.z_base:.2f}m, amplitude={self.amplitude:.2f}m, '
            f'T_rot={self.t_rot:.1f}s, T_wave={self.t_wave:.1f}s, rate={self.rate_hz:.1f}Hz, '
            f'd_safe={self.d_safe:.2f}m'
        )
        self.get_logger().info('State: WAITING_ODOM - Waiting for odometry from all drones...')

    def _compute_and_validate_radius(self, requested_radius: float) -> float:
        """Compute auto-scaled safe radius and check overhead 10 ft camera FOV frustum."""
        auto_scaled_radius = max(0.80, (self.num_drones * 0.45) / (2.0 * math.pi))
        if self.num_drones > 1:
            chord_safe_radius = (self.d_safe * 1.15) / (2.0 * math.sin(math.pi / self.num_drones))
        else:
            chord_safe_radius = 0.0
        min_safe_radius = max((self.num_drones * 0.45) / (2.0 * math.pi), chord_safe_radius)

        if requested_radius <= 0.0:
            radius = max(auto_scaled_radius, min_safe_radius)
        elif requested_radius < min_safe_radius:
            self.get_logger().warn(
                f'Requested radius {requested_radius:.2f}m is below safe multi-drone bound '
                f'{min_safe_radius:.2f}m for N={self.num_drones}; scaling up to {min_safe_radius:.2f}m.'
            )
            radius = min_safe_radius
        else:
            radius = requested_radius

        # 10 ft (3.05 m) ceiling camera frustum validation at wave crest (z_base + amplitude)
        crest_z = self.z_base + self.amplitude
        vertical_clearance = self.ceiling_height - crest_z
        if vertical_clearance <= 0.20:
            self.get_logger().error(
                f'Wave crest ({crest_z:.2f}m) violates ceiling clearance '
                f'(ceiling={self.ceiling_height:.2f}m)!'
            )
        else:
            half_fov_rad = math.radians(self.camera_hfov_deg * 0.5)
            single_cam_y = vertical_clearance * math.tan(half_fov_rad)
            # 4:3 overhead sensor vertical half-span + dual-camera X offset
            dual_cam_x = vertical_clearance * (0.75 * math.tan(half_fov_rad)) + self.camera_offset_x
            frustum_radius = min(single_cam_y, dual_cam_x)
            if radius > frustum_radius:
                self.get_logger().warn(
                    f'Circle radius ({radius:.2f}m) exceeds 10ft overhead camera frustum '
                    f'({frustum_radius:.2f}m) at wave crest z={crest_z:.2f}m.'
                )
            else:
                self.get_logger().info(
                    f'Camera FOV check passed: R={radius:.2f}m <= frustum={frustum_radius:.2f}m '
                    f'at wave crest z={crest_z:.2f}m (ceiling={self.ceiling_height:.2f}m).'
                )

        return radius

    def _assign_non_crossing_slots(self) -> None:
        """Assign drones to perimeter slots theta_k = k*(2*pi/N) without crossing paths."""
        if self.num_drones == 1:
            self.slot_assignment = {self.drone_namespaces[0]: 0}
            return

        # Sort drones CCW around the locked centroid (center_x, center_y)
        def polar_angle(ns: str) -> float:
            x0, y0, _, _ = self.odom_cache[ns]
            ang = math.atan2(y0 - self.center_y, x0 - self.center_x)
            return ang if ang >= 0.0 else ang + 2.0 * math.pi

        ccw_drones = sorted(self.drone_namespaces, key=polar_angle)

        # Pick cyclic shift minimizing total squared chord travel to perimeter slots
        best_shift = 0
        best_cost = float('inf')
        for shift in range(self.num_drones):
            cost = 0.0
            for rank, ns in enumerate(ccw_drones):
                slot = (rank + shift) % self.num_drones
                theta_slot = float(slot) * self.delta_phi
                gx = self.center_x + self.radius * math.cos(theta_slot)
                gy = self.center_y + self.radius * math.sin(theta_slot)
                x0, y0, _, _ = self.odom_cache[ns]
                cost += (gx - x0) ** 2 + (gy - y0) ** 2
            if cost < best_cost - 1e-9:
                best_cost = cost
                best_shift = shift

        self.slot_assignment = {
            ns: (rank + best_shift) % self.num_drones
            for rank, ns in enumerate(ccw_drones)
        }
        summary = ', '.join(
            f'{ns}->slot {self.slot_assignment[ns]} ({math.degrees(self.slot_assignment[ns] * self.delta_phi):.0f}deg)'
            for ns in self.drone_namespaces
        )
        self.get_logger().info(f'Non-crossing circular slot assignment: {summary}')

    def _now_sec(self) -> float:
        """Return current ROS clock time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _reset_callback(self, _msg: Empty) -> None:
        """Reset FSM, phase accumulators, and pose caches for live simulation restart."""
        zero_twist = Twist()
        for ns in self.drone_namespaces:
            self.vel_pubs[ns].publish(zero_twist)

        self.odom_cache.clear()
        self.takeoff_start_poses.clear()
        self.align_start_poses.clear()
        self.land_start_poses.clear()
        self.last_commanded_poses.clear()

        self.wave_active_time = 0.0
        self.orbital_phase = 0.0
        self.wave_phase = 0.0
        self.landing_requested = False
        self.ramp_down_start_time = None
        self.last_msg_sim_time.clear()
        self._watchdog_frozen = False
        self._collision_frozen = False
        self.ignore_odom_until_wall = time.monotonic() + 0.55

        self.state = SwarmState.WAITING_ODOM
        self.state_start_time = None
        self.get_logger().info(
            '[FSM RESET] Swarm reset triggered; waiting 0.55s for ground settle before re-locking centroid.'
        )

    def _odom_callback(self, msg: Odometry, drone_ns: str) -> None:
        """Cache latest finite 3D position and detect Gazebo clock rollback."""
        if time.monotonic() < self.ignore_odom_until_wall:
            return

        t_msg = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        prev_t = self.last_msg_sim_time.get(drone_ns)
        if prev_t is not None and t_msg > 0.0 and t_msg < prev_t - 0.5:
            self.get_logger().info('Detected simulation clock rollback; auto-resetting trajectory FSM.')
            self._reset_callback(Empty())
            return
        if t_msg > 0.0:
            self.last_msg_sim_time[drone_ns] = t_msg

        pos = msg.pose.pose.position
        if not (math.isfinite(pos.x) and math.isfinite(pos.y) and math.isfinite(pos.z)):
            self.get_logger().warn(
                f'Ignoring non-finite odometry sample on {drone_ns}.',
                throttle_duration_sec=2.0,
            )
            return
        self.odom_cache[drone_ns] = (
            float(pos.x),
            float(pos.y),
            float(pos.z),
            self._now_sec(),
        )

    def _land_command_callback(self, _msg: Empty) -> None:
        """Trigger smooth wave ramp-down and controlled landing on /swarm/land."""
        now_sec = self._now_sec()
        if self.state == SwarmState.CIRCULAR_WAVE and not self.landing_requested:
            self.landing_requested = True
            self.ramp_down_start_time = self.wave_active_time
            self.get_logger().info('Landing requested: ramping wave smoothly to z_base before descent.')
        elif self.state in (SwarmState.TAKEOFF, SwarmState.ALIGN_CIRCLE):
            for ns in self.drone_namespaces:
                self.land_start_poses[ns] = self.last_commanded_poses.get(
                    ns, self.odom_cache[ns][:3]
                )
            self._transition_to(SwarmState.LAND, now_sec)

    @staticmethod
    def _quintic_scaling(tau: float, duration: float) -> Tuple[float, float]:
        """Compute minimum-jerk quintic s(tau) in [0, 1] and time derivative ds/dt."""
        if duration <= 0.0:
            return 1.0, 0.0
        tau_c = max(0.0, min(1.0, tau))
        s = 10.0 * (tau_c ** 3) - 15.0 * (tau_c ** 4) + 6.0 * (tau_c ** 5)
        if tau <= 0.0 or tau >= 1.0:
            ds_dt = 0.0
        else:
            ds_dt = (
                30.0 * (tau_c ** 2) - 60.0 * (tau_c ** 3) + 30.0 * (tau_c ** 4)
            ) / duration
        return s, ds_dt

    def _check_telemetry_watchdog(self, now_sec: float) -> bool:
        """Ensure every drone updated odometry within watchdog_timeout (250 ms)."""
        for ns in self.drone_namespaces:
            if ns not in self.odom_cache:
                return False
            _, _, _, last_rx = self.odom_cache[ns]
            age_sec = now_sec - last_rx
            if age_sec > self.watchdog_timeout:
                if not self._watchdog_frozen:
                    self.get_logger().error(
                        f'[Watchdog Timeout] {ns} odometry stale for '
                        f'{age_sec * 1000.0:.1f}ms (> {self.watchdog_timeout * 1000.0:.0f}ms). '
                        'Holding current positions.'
                    )
                    self._watchdog_frozen = True
                return False

        if self._watchdog_frozen:
            self.get_logger().info('Telemetry restored on all drones. Resuming trajectory.')
            self._watchdog_frozen = False
        return True

    def _compute_min_pairwise_separation(self) -> Tuple[float, Optional[Tuple[str, str]]]:
        """Return minimum 3D Euclidean distance and closest drone pair."""
        min_dist = float('inf')
        closest_pair = None
        for i in range(self.num_drones):
            ns_i = self.drone_namespaces[i]
            xi, yi, zi, _ = self.odom_cache[ns_i]
            for j in range(i + 1, self.num_drones):
                ns_j = self.drone_namespaces[j]
                xj, yj, zj, _ = self.odom_cache[ns_j]
                dist = math.sqrt((xi - xj) ** 2 + (yi - yj) ** 2 + (zi - zj) ** 2)
                if dist < min_dist:
                    min_dist = dist
                    closest_pair = (ns_i, ns_j)
        return min_dist, closest_pair

    def _check_pairwise_separation(self) -> bool:
        """Assert 3D Euclidean separation d_ij >= d_safe across all drone pairs."""
        min_dist, pair = self._compute_min_pairwise_separation()
        if pair is not None and min_dist < self.d_safe:
            if not self._collision_frozen:
                self.get_logger().error(
                    f'[Collision Guard] Separation violation ({pair[0]}, {pair[1]}): '
                    f'd_ij={min_dist:.3f}m < d_safe={self.d_safe:.2f}m. '
                    'Freezing phase integration and holding position.'
                )
                self._collision_frozen = True
            return False

        if self._collision_frozen:
            self.get_logger().info('Pairwise 3D separation clear. Resuming phase integration.')
            self._collision_frozen = False
        return True

    def _publish_setpoint(
        self,
        drone_ns: str,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        stamp_msg,
    ) -> None:
        """Publish time-stamped world-frame PoseStamped and feedforward Twist."""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp_msg
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = float(pos[0])
        pose_msg.pose.position.y = float(pos[1])
        pose_msg.pose.position.z = float(pos[2])
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = 0.0
        pose_msg.pose.orientation.w = 1.0

        vel_msg = Twist()
        vel_msg.linear.x = float(vel[0])
        vel_msg.linear.y = float(vel[1])
        vel_msg.linear.z = float(vel[2])
        vel_msg.angular.x = 0.0
        vel_msg.angular.y = 0.0
        vel_msg.angular.z = 0.0

        self.pose_pubs[drone_ns].publish(pose_msg)
        self.vel_pubs[drone_ns].publish(vel_msg)
        self.last_commanded_poses[drone_ns] = pos

    def _publish_state_status(self) -> None:
        """Publish active FSM state string for HUD and external monitoring."""
        msg = String()
        msg.data = self.state.name
        self.state_pub.publish(msg)

    def _transition_to(self, next_state: SwarmState, now_sec: float) -> None:
        """Log state transition and reset state timer."""
        self.get_logger().info(f'[FSM] {self.state.name} -> {next_state.name}')
        self.state = next_state
        self.state_start_time = now_sec

    def _control_loop(self) -> None:
        """50 Hz finite state machine, safety checks, and trajectory publisher."""
        now_sec = self._now_sec()
        stamp_msg = self.get_clock().now().to_msg()
        self._publish_state_status()

        # STATE 0: WAITING_ODOM
        if self.state == SwarmState.WAITING_ODOM:
            if len(self.odom_cache) < self.num_drones:
                return

            self.center_x = sum(
                self.odom_cache[ns][0] for ns in self.drone_namespaces
            ) / float(self.num_drones)
            self.center_y = sum(
                self.odom_cache[ns][1] for ns in self.drone_namespaces
            ) / float(self.num_drones)

            for ns in self.drone_namespaces:
                x0, y0, z0, _ = self.odom_cache[ns]
                self.takeoff_start_poses[ns] = (x0, y0, z0)
                self.last_commanded_poses[ns] = (x0, y0, z0)

            self._assign_non_crossing_slots()
            self.get_logger().info(
                f'Locked formation centroid (x_c, y_c) = ({self.center_x:.3f}, {self.center_y:.3f}) m'
            )
            self._transition_to(SwarmState.TAKEOFF, now_sec)
            return

        if self.state == SwarmState.COMPLETED:
            for ns in self.drone_namespaces:
                hold_pos = self.last_commanded_poses[ns]
                self._publish_setpoint(ns, hold_pos, (0.0, 0.0, 0.0), stamp_msg)
            return

        # Continuous 50 Hz watchdog & collision checks
        telemetry_ok = self._check_telemetry_watchdog(now_sec)
        separation_ok = self._check_pairwise_separation()

        if not telemetry_ok or not separation_ok:
            for ns in self.drone_namespaces:
                hold_pos = self.last_commanded_poses.get(ns, self.odom_cache[ns][:3])
                self._publish_setpoint(ns, hold_pos, (0.0, 0.0, 0.0), stamp_msg)
            return

        elapsed = now_sec - (self.state_start_time if self.state_start_time is not None else now_sec)

        # STATE 1: TAKEOFF (Smooth quintic ramp to z_base)
        if self.state == SwarmState.TAKEOFF:
            tau = elapsed / self.takeoff_duration if self.takeoff_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.takeoff_duration)

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.takeoff_start_poses[ns]
                dz = self.z_base - z0
                pos = (x0, y0, z0 + s * dz)
                vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, pos, vel, stamp_msg)

            if elapsed >= self.takeoff_duration:
                for ns in self.drone_namespaces:
                    self.align_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

        # STATE 2: ALIGN_CIRCLE (5.0 s quintic minimum-jerk spline to circle perimeter slots)
        elif self.state == SwarmState.ALIGN_CIRCLE:
            tau = elapsed / self.align_duration if self.align_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.align_duration)

            max_err = 0.0
            for ns in self.drone_namespaces:
                x0, y0, z0 = self.align_start_poses[ns]
                slot_idx = self.slot_assignment[ns]
                theta_init = float(slot_idx) * self.delta_phi
                goal_x = self.center_x + self.radius * math.cos(theta_init)
                goal_y = self.center_y + self.radius * math.sin(theta_init)
                goal_z = self.z_base

                dx = goal_x - x0
                dy = goal_y - y0
                dz = goal_z - z0

                pos = (x0 + s * dx, y0 + s * dy, z0 + s * dz)
                vel = (ds_dt * dx, ds_dt * dy, ds_dt * dz)
                self._publish_setpoint(ns, pos, vel, stamp_msg)

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((goal_x - mx) ** 2 + (goal_y - my) ** 2 + (goal_z - mz) ** 2)
                if err > max_err:
                    max_err = err

            if elapsed >= self.align_duration and (
                max_err <= self.settle_tolerance or elapsed >= self.align_duration + 1.5
            ):
                self.wave_active_time = 0.0
                self.orbital_phase = 0.0
                self.wave_phase = 0.0
                self.landing_requested = False
                self.ramp_down_start_time = None
                self._transition_to(SwarmState.CIRCULAR_WAVE, now_sec)

        # STATE 3: CIRCULAR_WAVE (Decoupled orbital rotation + vertical travelling sine wave)
        elif self.state == SwarmState.CIRCULAR_WAVE:
            # Trigger smooth ramp-out automatically before auto-land if max_wave_duration > 0
            if (
                not self.landing_requested
                and self.max_wave_duration > 0.0
                and self.wave_active_time >= max(0.0, self.max_wave_duration - self.wave_ramp_duration)
            ):
                self.landing_requested = True
                self.ramp_down_start_time = self.wave_active_time

            if self.landing_requested and self.ramp_down_start_time is not None:
                ramp_down_elapsed = self.wave_active_time - self.ramp_down_start_time
                if self.wave_ramp_duration > 0.0:
                    tau_out = ramp_down_elapsed / self.wave_ramp_duration
                    s_out, ds_out = self._quintic_scaling(tau_out, self.wave_ramp_duration)
                    alpha = 1.0 - s_out
                    dalpha_dt = -ds_out
                else:
                    alpha, dalpha_dt = 0.0, 0.0
            elif self.wave_ramp_duration > 0.0 and self.wave_active_time < self.wave_ramp_duration:
                tau_in = self.wave_active_time / self.wave_ramp_duration
                alpha, dalpha_dt = self._quintic_scaling(tau_in, self.wave_ramp_duration)
            else:
                alpha, dalpha_dt = 1.0, 0.0

            eff_omega_rot = alpha * self.omega_rot
            eff_omega_wave = alpha * self.omega_wave

            self.orbital_phase += eff_omega_rot * self.dt
            self.wave_phase += eff_omega_wave * self.dt
            self.wave_active_time += self.dt

            max_err = 0.0
            z_summary = []
            for ns in self.drone_namespaces:
                slot_idx = self.slot_assignment[ns]
                phase_offset = float(slot_idx) * self.delta_phi
                theta_i = self.orbital_phase + phase_offset
                wave_arg = self.wave_phase - phase_offset

                cos_theta = math.cos(theta_i)
                sin_theta = math.sin(theta_i)
                sin_wave = math.sin(wave_arg)
                cos_wave = math.cos(wave_arg)

                x_i = self.center_x + self.radius * cos_theta
                y_i = self.center_y + self.radius * sin_theta
                z_i = self.z_base + alpha * self.amplitude * sin_wave

                vx_i = -self.radius * eff_omega_rot * sin_theta
                vy_i = self.radius * eff_omega_rot * cos_theta
                vz_i = (
                    dalpha_dt * self.amplitude * sin_wave
                    + alpha * self.amplitude * eff_omega_wave * cos_wave
                )

                self._publish_setpoint(ns, (x_i, y_i, z_i), (vx_i, vy_i, vz_i), stamp_msg)
                z_summary.append(f'{z_i:.2f}')

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((x_i - mx) ** 2 + (y_i - my) ** 2 + (z_i - mz) ** 2)
                if err > max_err:
                    max_err = err

            min_sep, _ = self._compute_min_pairwise_separation()
            self.get_logger().info(
                f'[Circular Wave] t={self.wave_active_time:.1f}s | '
                f'Z=[{", ".join(z_summary)}]m | MaxErr={max_err:.3f}m | MinSep={min_sep:.2f}m',
                throttle_duration_sec=1.5,
            )

            if (
                self.landing_requested
                and self.ramp_down_start_time is not None
                and (self.wave_active_time - self.ramp_down_start_time) >= self.wave_ramp_duration
            ):
                for ns in self.drone_namespaces:
                    self.land_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.LAND, now_sec)

        # STATE 4: LAND (Smooth quintic descent to ground level)
        elif self.state == SwarmState.LAND:
            tau = elapsed / self.land_duration if self.land_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.land_duration)
            ground_z = 0.05

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.land_start_poses[ns]
                dz = ground_z - z0
                pos = (x0, y0, z0 + s * dz)
                vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, pos, vel, stamp_msg)

            if elapsed >= self.land_duration:
                for ns in self.drone_namespaces:
                    x0, y0, _ = self.land_start_poses[ns]
                    self._publish_setpoint(ns, (x0, y0, ground_z), (0.0, 0.0, 0.0), stamp_msg)
                self._transition_to(SwarmState.COMPLETED, now_sec)
                self.get_logger().info('Swarm landing complete.')

    def stop_all_vehicles(self) -> None:
        """Broadcast multiple zero-velocity Twist bursts for clean motor stop."""
        zero_twist = Twist()
        for _ in range(5):
            for pub in self.vel_pubs.values():
                pub.publish(zero_twist)
            time.sleep(0.02)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CircularStructureGenerator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.get_logger().info('Shutting down CircularStructureGenerator...')
    finally:
        if rclpy.ok():
            node.stop_all_vehicles()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
