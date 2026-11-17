#!/usr/bin/env python3
"""
Scalable Multi-UAV Circular Rotating Wave Trajectory Generator.

Pipeline Role:
  Subscribes to: /<drone_ns>/odometry (nav_msgs/msg/Odometry) at 30 Hz
  Publishes to : /<drone_ns>/target_pose (geometry_msgs/msg/PoseStamped) at 50 Hz
                 /<drone_ns>/cmd_vel (geometry_msgs/msg/Twist) at 50 Hz

Trajectory Kinematics for N Drones (i in 0 .. N-1):
  delta_phi  = 2 * pi / N
  theta_i(t) = phi_orb(t) + i * delta_phi
  x_i(t)     = x_c + R * cos(theta_i(t))
  y_i(t)     = y_c + R * sin(theta_i(t))
  z_i(t)     = z_base + alpha(t) * A * sin(phi_wave(t) - i * delta_phi)
"""

from enum import Enum
import math
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry


class SwarmState(Enum):
    WAITING_ODOM = 0
    TAKEOFF = 1
    ALIGN_CIRCLE = 2
    CIRCULAR_WAVE = 3
    LAND = 4
    COMPLETED = 5


class ScalableCircularWaveGenerator(Node):
    """ROS 2 trajectory generator for N-drone circular rotating wave formations."""

    def __init__(self) -> None:
        super().__init__('circular_structure_generator')

        # 1. Declare ROS 2 Dynamic Parameters (Hardware defaults for 4 drones)
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('drone_namespaces', [''])
        self.declare_parameter('radius', -1.0)             # <= 0.0 triggers auto-scaling (0.80 m for N=4)
        self.declare_parameter('z_base', 1.30)             # Base hover altitude in meters
        self.declare_parameter('amplitude', 0.25)          # Vertical wave amplitude in meters (+/- 25 cm)
        self.declare_parameter('t_rot', 12.0)              # Full orbital revolution period in seconds
        self.declare_parameter('t_wave', 6.0)              # Vertical sine wave period in seconds
        self.declare_parameter('takeoff_duration', 4.0)    # Takeoff ramp duration in seconds
        self.declare_parameter('align_duration', 5.0)      # Quintic circle entry duration in seconds
        self.declare_parameter('wave_ramp_duration', 2.0)  # Smooth velocity ramp-in duration in seconds
        self.declare_parameter('max_wave_duration', 0.0)   # <= 0.0 runs indefinitely; > 0.0 auto-lands
        self.declare_parameter('rate_hz', 50.0)            # Control loop frequency in Hz
        self.declare_parameter('d_safe', 0.40)             # Minimum 3D Euclidean separation in meters
        self.declare_parameter('settle_tolerance', 0.08)   # Alignment settle threshold in meters
        self.declare_parameter('watchdog_timeout', 0.25)   # Telemetry loss threshold in seconds (250 ms)
        self.declare_parameter('ceiling_height', 3.05)     # 10 ft overhead camera mounting height in meters
        self.declare_parameter('camera_hfov_deg', 65.0)    # Horizontal FOV of Logitech Brio 100 in degrees

        # 2. Parse Parameters
        self.num_drones: int = int(self.get_parameter('num_drones').value)
        drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        explicit_ns: List[str] = list(self.get_parameter('drone_namespaces').value)

        if len(explicit_ns) > 0 and explicit_ns[0] != '':
            self.drone_namespaces: List[str] = explicit_ns
            self.num_drones = len(self.drone_namespaces)
        else:
            self.drone_namespaces = [f'{drone_prefix}{i + 1}' for i in range(self.num_drones)]

        if self.num_drones < 1:
            raise ValueError('num_drones must be at least 1.')

        self.z_base: float = float(self.get_parameter('z_base').value)
        self.amplitude: float = float(self.get_parameter('amplitude').value)
        self.t_rot: float = float(self.get_parameter('t_rot').value)
        self.t_wave: float = float(self.get_parameter('t_wave').value)
        self.takeoff_duration: float = float(self.get_parameter('takeoff_duration').value)
        self.align_duration: float = float(self.get_parameter('align_duration').value)
        self.wave_ramp_duration: float = float(self.get_parameter('wave_ramp_duration').value)
        self.max_wave_duration: float = float(self.get_parameter('max_wave_duration').value)
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        self.d_safe: float = float(self.get_parameter('d_safe').value)
        self.settle_tolerance: float = float(self.get_parameter('settle_tolerance').value)
        self.watchdog_timeout: float = float(self.get_parameter('watchdog_timeout').value)
        self.ceiling_height: float = float(self.get_parameter('ceiling_height').value)
        self.camera_hfov_deg: float = float(self.get_parameter('camera_hfov_deg').value)

        # 3. Dynamic Radius Calculation & Camera FOV Validation
        requested_radius: float = float(self.get_parameter('radius').value)
        self.radius: float = self._compute_and_validate_radius(requested_radius)

        # 4. Angular Frequencies & Phase Offsets
        self.omega_rot: float = (2.0 * math.pi) / self.t_rot if self.t_rot > 0.0 else 0.0
        self.omega_wave: float = (2.0 * math.pi) / self.t_wave if self.t_wave > 0.0 else 0.0
        self.delta_phi: float = (2.0 * math.pi) / float(self.num_drones)
        self.dt: float = 1.0 / self.rate_hz

        # 5. State Machine & Phase Accumulators (prevents teleportation after safety freeze)
        self.state: SwarmState = SwarmState.WAITING_ODOM
        self.state_start_time: Optional[float] = None
        self.orbital_phase: float = 0.0
        self.wave_phase: float = 0.0
        self.wave_elapsed_active: float = 0.0

        # Formation center and initial pose caches
        self.center_x: float = 0.0
        self.center_y: float = 0.0
        self.odom_cache: Dict[str, Tuple[float, float, float, float]] = {}
        self.takeoff_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.align_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.land_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.last_commanded_poses: Dict[str, Tuple[float, float, float]] = {}

        # 6. Initialize Subscribers and Publishers Dynamically
        self.odom_subs = {}
        self.pose_pubs = {}
        self.vel_pubs = {}

        for ns in self.drone_namespaces:
            self.odom_subs[ns] = self.create_subscription(
                Odometry,
                f'/{ns}/odometry',
                lambda msg, drone_ns=ns: self._odom_callback(msg, drone_ns),
                10
            )
            self.pose_pubs[ns] = self.create_publisher(PoseStamped, f'/{ns}/target_pose', 10)
            self.vel_pubs[ns] = self.create_publisher(Twist, f'/{ns}/cmd_vel', 10)

        self.timer = self.create_timer(self.dt, self._control_loop)

        self.get_logger().info(
            f'Initialized ScalableCircularWaveGenerator for N={self.num_drones} drones: '
            f'{self.drone_namespaces} | R={self.radius:.2f}m, z_base={self.z_base:.2f}m, '
            f'amp={self.amplitude:.2f}m, omega_rot={self.omega_rot:.3f}rad/s, '
            f'omega_wave={self.omega_wave:.3f}rad/s'
        )
        self.get_logger().info('State: WAITING_ODOM - Awaiting telemetry from all vehicles...')

    def _compute_and_validate_radius(self, requested_radius: float) -> float:
        """Computes safe radius for N drones and validates against overhead camera FOV."""
        # Minimum arc-based and chord-based safe radius with safety margin
        arc_min_radius = (self.num_drones * (self.d_safe + 0.05)) / (2.0 * math.pi)
        if self.num_drones > 1:
            chord_min_radius = (self.d_safe * 1.15) / (2.0 * math.sin(math.pi / self.num_drones))
        else:
            chord_min_radius = 0.50

        min_safe_radius = max(arc_min_radius, chord_min_radius)
        radius = max(0.80, min_safe_radius) if requested_radius <= 0.0 else requested_radius

        if radius < min_safe_radius:
            self.get_logger().warn(
                f'[Safety Warning] Requested radius ({radius:.2f}m) is below minimum safe '
                f'radius ({min_safe_radius:.2f}m) for N={self.num_drones}. Auto-adjusting to {min_safe_radius:.2f}m.'
            )
            radius = min_safe_radius

        # Overhead Camera FOV Trigonometry Check at Peak Wave Crest
        crest_z = self.z_base + self.amplitude
        h_dist = self.ceiling_height - crest_z
        if h_dist <= 0.20:
            self.get_logger().error(
                f'[Geofence Alert] Wave crest ({crest_z:.2f}m) is too close to ceiling ({self.ceiling_height:.2f}m)!'
            )
        else:
            half_fov_rad = math.radians(self.camera_hfov_deg / 2.0)
            max_trackable_radius = (h_dist * math.tan(half_fov_rad)) - 0.20  # 20 cm edge distortion margin
            if radius > max_trackable_radius:
                self.get_logger().warn(
                    f'[FOV Warning] Circle radius ({radius:.2f}m) exceeds single-camera trackable '
                    f'radius ({max_trackable_radius:.2f}m) at crest Z={crest_z:.2f}m! Multi-camera coverage required.'
                )

        return radius

    def _now_sec(self) -> float:
        """Returns current ROS clock time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_callback(self, msg: Odometry, drone_ns: str) -> None:
        """Caches incoming 3D position and arrival time per vehicle."""
        pos = msg.pose.pose.position
        self.odom_cache[drone_ns] = (float(pos.x), float(pos.y), float(pos.z), self._now_sec())

    @staticmethod
    def _quintic_scaling(tau: float, duration: float) -> Tuple[float, float]:
        """Returns minimum-jerk position factor s(tau) and velocity factor ds/dt."""
        tau_c = max(0.0, min(1.0, tau))
        s = 10.0 * (tau_c ** 3) - 15.0 * (tau_c ** 4) + 6.0 * (tau_c ** 5)
        if duration <= 0.0 or tau <= 0.0 or tau >= 1.0:
            ds_dt = 0.0
        else:
            ds_dt = (30.0 * (tau_c ** 2) - 60.0 * (tau_c ** 3) + 30.0 * (tau_c ** 4)) / duration
        return s, ds_dt

    def _check_telemetry_watchdog(self, now_sec: float) -> bool:
        """Verifies all drones have updated odometry within watchdog_timeout (250 ms)."""
        for ns in self.drone_namespaces:
            if ns not in self.odom_cache:
                return False
            _, _, _, last_t = self.odom_cache[ns]
            if (now_sec - last_t) > self.watchdog_timeout:
                self.get_logger().error(
                    f'[Watchdog Freeze] Odometry lost on {ns} for {(now_sec - last_t) * 1000.0:.1f} ms '
                    f'(> {self.watchdog_timeout * 1000.0:.0f} ms). Holding hover positions!'
                )
                return False
        return True

    def _check_pairwise_separation(self) -> bool:
        """Asserts 3D Euclidean distance d_ij >= d_safe across all drone pairs."""
        for i in range(self.num_drones):
            ns_i = self.drone_namespaces[i]
            xi, yi, zi, _ = self.odom_cache[ns_i]
            for j in range(i + 1, self.num_drones):
                ns_j = self.drone_namespaces[j]
                xj, yj, zj, _ = self.odom_cache[ns_j]
                dist = math.sqrt((xi - xj) ** 2 + (yi - yj) ** 2 + (zi - zj) ** 2)
                if dist < self.d_safe:
                    self.get_logger().error(
                        f'[Collision Freeze] Separation breach between {ns_i} and {ns_j}: '
                        f'd_ij={dist:.3f}m (< {self.d_safe:.2f}m). Freezing phase advance!'
                    )
                    return False
        return True

    def _publish_setpoint(
        self,
        drone_ns: str,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        stamp_msg
    ) -> None:
        """Publishes EKF-compliant time-stamped PoseStamped and Twist commands."""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp_msg
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = float(pos[0])
        pose_msg.pose.position.y = float(pos[1])
        pose_msg.pose.position.z = float(pos[2])
        pose_msg.pose.orientation.w = 1.0

        vel_msg = Twist()
        vel_msg.linear.x = float(vel[0])
        vel_msg.linear.y = float(vel[1])
        vel_msg.linear.z = float(vel[2])

        self.pose_pubs[drone_ns].publish(pose_msg)
        self.vel_pubs[drone_ns].publish(vel_msg)
        self.last_commanded_poses[drone_ns] = pos

    def _transition_to(self, new_state: SwarmState, now_sec: float) -> None:
        """Executes state transition logging and timestamp reset."""
        self.get_logger().info(f'>>> [STATE TRANSITION] {self.state.name} >>> {new_state.name} <<<')
        self.state = new_state
        self.state_start_time = now_sec

    def _control_loop(self) -> None:
        """50 Hz main finite state machine and trajectory evaluation loop."""
        now_sec = self._now_sec()
        stamp_msg = self.get_clock().now().to_msg()

        # STATE 0: WAITING_ODOM
        if self.state == SwarmState.WAITING_ODOM:
            if len(self.odom_cache) < self.num_drones:
                return

            # Lock formation center to geometric centroid of initial ground coordinates
            sum_x = sum(self.odom_cache[ns][0] for ns in self.drone_namespaces)
            sum_y = sum(self.odom_cache[ns][1] for ns in self.drone_namespaces)
            self.center_x = sum_x / float(self.num_drones)
            self.center_y = sum_y / float(self.num_drones)

            for ns in self.drone_namespaces:
                x0, y0, z0, _ = self.odom_cache[ns]
                self.takeoff_start_poses[ns] = (x0, y0, z0)
                self.last_commanded_poses[ns] = (x0, y0, z0)

            self.get_logger().info(
                f'Initial Formation Center Locked at ({self.center_x:.2f}, {self.center_y:.2f}, {self.z_base:.2f})'
            )
            self._transition_to(SwarmState.TAKEOFF, now_sec)
            return

        if self.state == SwarmState.COMPLETED:
            return

        # Safety Checks: Watchdog & Pairwise Separation
        telemetry_ok = self._check_telemetry_watchdog(now_sec)
        separation_ok = self._check_pairwise_separation() if self.state != SwarmState.TAKEOFF else True

        if not telemetry_ok or not separation_ok:
            # Non-destructive hover hold at last commanded setpoints with zero velocity
            for ns in self.drone_namespaces:
                hold_pos = self.last_commanded_poses.get(ns, self.odom_cache[ns][:3])
                self._publish_setpoint(ns, hold_pos, (0.0, 0.0, 0.0), stamp_msg)
            return

        elapsed = now_sec - (self.state_start_time or now_sec)

        # STATE 1: TAKEOFF (Smooth vertical climb holding ground X, Y)
        if self.state == SwarmState.TAKEOFF:
            tau = elapsed / self.takeoff_duration
            s, ds_dt = self._quintic_scaling(tau, self.takeoff_duration)

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.takeoff_start_poses[ns]
                dz = self.z_base - z0
                target_pos = (x0, y0, z0 + s * dz)
                target_vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, target_pos, target_vel, stamp_msg)

            if elapsed >= self.takeoff_duration:
                for ns in self.drone_namespaces:
                    self.align_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

        # STATE 2: ALIGN_CIRCLE (Minimum-jerk quintic interpolation to circle perimeter)
        elif self.state == SwarmState.ALIGN_CIRCLE:
            tau = elapsed / self.align_duration
            s, ds_dt = self._quintic_scaling(tau, self.align_duration)

            max_settle_error = 0.0
            for i, ns in enumerate(self.drone_namespaces):
                x0, y0, z0 = self.align_start_poses[ns]
                theta_0 = i * self.delta_phi
                goal_x = self.center_x + self.radius * math.cos(theta_0)
                goal_y = self.center_y + self.radius * math.sin(theta_0)
                goal_z = self.z_base

                dx = goal_x - x0
                dy = goal_y - y0
                dz = goal_z - z0

                target_pos = (x0 + s * dx, y0 + s * dy, z0 + s * dz)
                target_vel = (ds_dt * dx, ds_dt * dy, ds_dt * dz)
                self._publish_setpoint(ns, target_pos, target_vel, stamp_msg)

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((goal_x - mx) ** 2 + (goal_y - my) ** 2 + (goal_z - mz) ** 2)
                if err > max_settle_error:
                    max_settle_error = err

            # Transition once interpolation finishes and drones settle within tolerance (or timeout buffer)
            if elapsed >= self.align_duration and (max_settle_error < self.settle_tolerance or elapsed >= self.align_duration + 2.0):
                self.orbital_phase = 0.0
                self.wave_phase = 0.0
                self.wave_elapsed_active = 0.0
                self._transition_to(SwarmState.CIRCULAR_WAVE, now_sec)

        # STATE 3: CIRCULAR_WAVE (Decoupled planar rotation + vertical travelling wave)
        elif self.state == SwarmState.CIRCULAR_WAVE:
            # Smooth ramp envelope [0 -> 1] over wave_ramp_duration to prevent entry jerk
            if self.wave_ramp_duration > 0.0:
                ramp = min(1.0, self.wave_elapsed_active / self.wave_ramp_duration)
            else:
                ramp = 1.0

            eff_omega_rot = ramp * self.omega_rot
            eff_omega_wave = ramp * self.omega_wave

            # Increment phases strictly by active dt (immune to pause/freeze jumps)
            self.orbital_phase += eff_omega_rot * self.dt
            self.wave_phase += eff_omega_wave * self.dt
            self.wave_elapsed_active += self.dt

            for i, ns in enumerate(self.drone_namespaces):
                theta_i = self.orbital_phase + i * self.delta_phi
                phi_i = -i * self.delta_phi
                wave_arg = self.wave_phase + phi_i

                # 3D Position Waypoint
                x = self.center_x + self.radius * math.cos(theta_i)
                y = self.center_y + self.radius * math.sin(theta_i)
                z = self.z_base + ramp * self.amplitude * math.sin(wave_arg)

                # Analytical Feedforward Velocity
                vx = -self.radius * eff_omega_rot * math.sin(theta_i)
                vy = self.radius * eff_omega_rot * math.cos(theta_i)
                vz = ramp * self.amplitude * eff_omega_wave * math.cos(wave_arg)

                self._publish_setpoint(ns, (x, y, z), (vx, vy, vz), stamp_msg)

            if self.max_wave_duration > 0.0 and self.wave_elapsed_active >= self.max_wave_duration:
                for ns in self.drone_namespaces:
                    self.land_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.LAND, now_sec)

        # STATE 4: LAND (Smooth descent to floor and velocity zeroing)
        elif self.state == SwarmState.LAND:
            tau = elapsed / self.takeoff_duration
            s, ds_dt = self._quintic_scaling(tau, self.takeoff_duration)
            target_ground_z = 0.05

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.land_start_poses[ns]
                dz = target_ground_z - z0
                target_pos = (x0, y0, z0 + s * dz)
                target_vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, target_pos, target_vel, stamp_msg)

            if elapsed >= self.takeoff_duration:
                for ns in self.drone_namespaces:
                    x0, y0, _ = self.land_start_poses[ns]
                    self._publish_setpoint(ns, (x0, y0, target_ground_z), (0.0, 0.0, 0.0), stamp_msg)
                self._transition_to(SwarmState.COMPLETED, now_sec)
                self.get_logger().info('Landing sequence complete. Disengaging generator.')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScalableCircularWaveGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('KeyboardInterrupt detected. Shutting down circular generator...')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
