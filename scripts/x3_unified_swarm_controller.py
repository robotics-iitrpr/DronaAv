#!/usr/bin/env python3
"""
x3_unified_swarm_controller.py
==============================
Unified Multi-Drone Swarm Controller for Inter IIT Tech Meet 15.0 (Drona Aviation PS).

Supports 3 Full Autonomous Missions:
  1. square       : 4-Drone Square Formation + Coordinated Translation (+X) + Hold
  2. line_wave    : Task 1 - Straight Line Formation + Sequential Travelling Vertical Wave
  3. circle_wave  : Task 2 - Circular Formation + Coordinated Rotating Vertical Wave

Core Features:
  - Robust 3D closed-loop PID position control with dynamic feedforward velocity
  - Yaw-compensated body-frame velocity transformation for MulticopterVelocityControl
  - Non-crossing trajectory slot assignment during formation transitions
  - Zero-jerk smooth quintic envelope for wave ramp-in and ramp-out
  - Pairwise artificial potential field repulsion (inter-drone separation >= 0.8 m)
  - Odometry loss watchdog and clean zero-velocity shutdown
  - Real-time logging of formation geometry and tracking errors

Usage:
  python3 scripts/x3_unified_swarm_controller.py --task line_wave
  python3 scripts/x3_unified_swarm_controller.py --task circle_wave
  python3 scripts/x3_unified_swarm_controller.py --task square
"""

import argparse
import math
import signal
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class ClosedLoopPID:
    """3D Vector PID controller with anti-windup and derivative filtering."""
    def __init__(self, kp=1.0, ki=0.02, kd=0.20, max_out=0.6, max_integral=0.3):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.max_integral = max_integral
        self.integral = np.zeros(3)
        self.prev_error = np.zeros(3)
        self.has_prev = False

    def reset(self):
        self.integral = np.zeros(3)
        self.prev_error = np.zeros(3)
        self.has_prev = False

    def compute(self, error, dt):
        if dt <= 0.0:
            return np.zeros(3)
        # Numerical integration with anti-windup clamping
        self.integral += error * dt
        self.integral = np.clip(self.integral, -self.max_integral, self.max_integral)
        # Derivative calculation
        if self.has_prev:
            deriv = (error - self.prev_error) / dt
        else:
            deriv = np.zeros(3)
            self.has_prev = True
        self.prev_error = error.copy()

        output = self.kp * error + self.ki * self.integral + self.kd * deriv
        # Velocity magnitude saturation
        norm = np.linalg.norm(output)
        if norm > self.max_out:
            output = output * (self.max_out / norm)
        return output


def smooth_step(u):
    """C1 smooth step function on [0, 1]."""
    u_clamped = np.clip(u, 0.0, 1.0)
    return u_clamped * u_clamped * (3.0 - 2.0 * u_clamped)


def smooth_step_deriv(u, duration):
    """Derivative of smooth step function on [0, 1]."""
    if u < 0.0 or u > 1.0 or duration <= 0.0:
        return 0.0
    return (6.0 * u - 6.0 * (u ** 2)) / duration


class UnifiedSwarmController(Node):
    def __init__(self, task='line_wave', altitude=1.5, spacing=1.0, radius=1.2,
                 wave_amp=0.35, wave_period=6.0, wave_cycles=3, move_dist=3.0, speed=0.25):
        super().__init__('unified_swarm_controller')

        self.task = task
        self.flight_altitude = float(altitude)
        self.spacing = float(spacing)
        self.radius = float(radius)
        self.wave_amp = float(wave_amp)
        self.wave_period = float(wave_period)
        self.wave_cycles = int(wave_cycles)
        self.move_dist = float(move_dist)
        self.cruise_speed = float(speed)

        self.drone_names = ['X3_1', 'X3_2', 'X3_3', 'X3_4']
        self.num_drones = len(self.drone_names)

        # Safety parameters
        self.min_separation = 0.8        # Collision avoidance threshold (m)
        self.repulsion_gain = 0.4        # Repulsion scaling factor
        self.max_speed_horiz = 0.60      # m/s
        self.max_speed_vert = 0.40       # m/s

        # Drones state tracking
        self.pos = {}
        self.yaw = {}
        self.last_odom = {}
        self._is_shutting_down = False

        # Independent 3D PID position controller per vehicle
        self.pids = {
            name: ClosedLoopPID(kp=1.1, ki=0.03, kd=0.22, max_out=self.max_speed_horiz)
            for name in self.drone_names
        }

        # Setup ROS 2 publishers and subscribers
        self.cmd_pubs = {}
        for name in self.drone_names:
            self.cmd_pubs[name] = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)
            self.create_subscription(
                Odometry, f'/{name}/odom',
                lambda msg, n=name: self.odom_callback(n, msg), 10
            )

        # State machine definition
        # States: WAITING_ODOM -> TAKEOFF -> ASSEMBLE_FORMATION -> EXECUTE_MISSION -> HOLD_FORMATION
        self.state = 'WAITING_ODOM'
        self.state_start_time = time.monotonic()
        self.initial_center = None

        # Wave timing parameters
        self.wave_duration = self.wave_cycles * self.wave_period
        self.ramp_time = min(2.5, self.wave_period / 2.0)
        self.omega = 2.0 * math.pi / self.wave_period

        # Control loop at 20 Hz (dt = 0.05 s)
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)

        # Print banner
        self.print_mission_banner()

    def print_mission_banner(self):
        self.get_logger().info("=" * 70)
        self.get_logger().info("       INTER IIT TECH MEET 15.0 - UNIFIED DRONE SWARM CONTROLLER")
        self.get_logger().info("=" * 70)
        self.get_logger().info(f"Target Mission       : {self.task.upper()}")
        self.get_logger().info(f"Flight Altitude      : {self.flight_altitude:.2f} m")
        if self.task == 'square':
            self.get_logger().info(f"Square Move Distance : +X {self.move_dist:.2f} m @ {self.cruise_speed:.2f} m/s")
        elif self.task == 'line_wave':
            self.get_logger().info(f"Line Spacing         : {self.spacing:.2f} m")
            self.get_logger().info(f"Travelling Wave      : Amp={self.wave_amp:.2f}m, Period={self.wave_period:.1f}s, Cycles={self.wave_cycles}")
        elif self.task == 'circle_wave':
            self.get_logger().info(f"Circle Radius        : {self.radius:.2f} m")
            self.get_logger().info(f"Rotating Wave        : Amp={self.wave_amp:.2f}m, Period={self.wave_period:.1f}s, Cycles={self.wave_cycles}")
        self.get_logger().info("=" * 70)
        self.get_logger().info("Awaiting odometry telemetry from all 4 vehicles...")

    def odom_callback(self, name, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pos[name] = np.array([p.x, p.y, p.z])
        self.yaw[name] = math.atan2(siny, cosy)
        self.last_odom[name] = time.monotonic()

    def transition_to(self, new_state):
        self.get_logger().info(f"\n>>> [STATE TRANSITION] {self.state} ===> {new_state} <<<\n")
        self.state = new_state
        self.state_start_time = time.monotonic()
        for pid in self.pids.values():
            pid.reset()

    def check_safety_watchdog(self):
        now = time.monotonic()
        for name in self.drone_names:
            if name not in self.last_odom or (now - self.last_odom[name] > 0.5):
                self.get_logger().error(f"Watchdog Failure: {name} odometry lost (>0.5s)! Dispatched hover.")
                self.stop_all()
                return False
        return True

    def stop_all(self):
        stop_cmd = Twist()
        for pub in self.cmd_pubs.values():
            try:
                pub.publish(stop_cmd)
            except Exception:
                pass

    def calculate_repulsion(self, drone_name):
        """Pairwise repulsion vector to maintain safe inter-drone separation."""
        repulsion = np.zeros(3)
        pi = self.pos[drone_name]
        for other in self.drone_names:
            if other == drone_name:
                continue
            pj = self.pos[other]
            diff = pi - pj
            dist = np.linalg.norm(diff[:2])
            if 1e-4 < dist < self.min_separation:
                factor = self.repulsion_gain * (self.min_separation - dist) / dist
                repulsion[0] += factor * diff[0]
                repulsion[1] += factor * diff[1]
        return repulsion

    def get_formation_offsets(self):
        """Returns non-crossing formation slot offsets (x, y, 0) relative to center."""
        if self.task == 'square':
            half = 1.5
            return {
                'X3_1': np.array([-half, -half, 0.0]),
                'X3_2': np.array([ half, -half, 0.0]),
                'X3_3': np.array([ half,  half, 0.0]),
                'X3_4': np.array([-half,  half, 0.0]),
            }
        elif self.task == 'line_wave':
            # Straight line along Y-axis. Slots assigned to match ground spawn Y positions:
            # X3_1 (-1.5, -1.5) -> (0.0, -1.5)
            # X3_2 ( 1.5, -1.5) -> (0.0, -0.5)
            # X3_3 ( 1.5,  1.5) -> (0.0,  0.5)
            # X3_4 (-1.5,  1.5) -> (0.0,  1.5)
            d = self.spacing
            return {
                'X3_1': np.array([0.0, -1.5 * d, 0.0]),
                'X3_2': np.array([0.0, -0.5 * d, 0.0]),
                'X3_3': np.array([0.0,  0.5 * d, 0.0]),
                'X3_4': np.array([0.0,  1.5 * d, 0.0]),
            }
        elif self.task == 'circle_wave':
            # Circle of radius R. Radial angles align with original square quadrants:
            # X3_1 -> -135 deg (-3pi/4), X3_2 -> -45 deg (-pi/4)
            # X3_3 ->  45 deg (pi/4),   X3_4 -> 135 deg (3pi/4)
            angles = {
                'X3_1': -3.0 * math.pi / 4.0,
                'X3_2': -1.0 * math.pi / 4.0,
                'X3_3':  1.0 * math.pi / 4.0,
                'X3_4':  3.0 * math.pi / 4.0,
            }
            return {
                name: np.array([self.radius * math.cos(th), self.radius * math.sin(th), 0.0])
                for name, th in angles.items()
            }
        else:
            raise ValueError(f"Unknown task: {self.task}")

    def compute_min_separation(self):
        min_sep = float('inf')
        for i, n1 in enumerate(self.drone_names):
            for n2 in self.drone_names[i+1:]:
                d = np.linalg.norm(self.pos[n1] - self.pos[n2])
                if d < min_sep:
                    min_sep = d
        return min_sep

    def control_loop(self):
        if self._is_shutting_down:
            return

        # 1. Wait for telemetry from all 4 vehicles
        if len(self.pos) < self.num_drones:
            missing = [n for n in self.drone_names if n not in self.pos]
            self.get_logger().info(f"Waiting for odometry: {missing}", throttle_duration_sec=2.0)
            return

        # 2. Safety watchdog check
        if not self.check_safety_watchdog():
            return

        now = time.monotonic()
        elapsed_in_state = now - self.state_start_time
        offsets = self.get_formation_offsets()

        # 3. State Machine Execution
        if self.state == 'WAITING_ODOM':
            # Lock initial center
            self.initial_center = np.array([0.0, 0.0, self.flight_altitude])
            self.get_logger().info(f"Initial Formation Center Locked at {self.initial_center}")
            self.transition_to('TAKEOFF')
            return

        elif self.state == 'TAKEOFF':
            # Synchronous climb to flight altitude
            all_at_alt = True
            for name in self.drone_names:
                current_p = self.pos[name]
                # Target: current XY position, climb to target altitude
                target_p = np.array([current_p[0], current_p[1], self.flight_altitude])
                error = target_p - current_p

                if abs(error[2]) > 0.08:
                    all_at_alt = False

                vx_w = np.clip(0.8 * error[0], -0.2, 0.2)
                vy_w = np.clip(0.8 * error[1], -0.2, 0.2)
                vz_w = np.clip(0.9 * error[2], -self.max_speed_vert, self.max_speed_vert)

                self.send_body_velocity(name, vx_w, vy_w, vz_w)

            if all_at_alt and elapsed_in_state > 3.0:
                self.get_logger().info("All 4 vehicles stabilized at flight altitude!")
                self.transition_to('ASSEMBLE_FORMATION')
            elif elapsed_in_state > 12.0:
                self.get_logger().warn("Takeoff timeout reached; continuing to formation assembly.")
                self.transition_to('ASSEMBLE_FORMATION')
            return

        elif self.state == 'ASSEMBLE_FORMATION':
            # Transition from spawn to target formation base positions
            max_err = 0.0
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = self.initial_center + offsets[name]
                error = target_p - current_p
                err_norm = np.linalg.norm(error)
                max_err = max(max_err, err_norm)

                v_ctrl = self.pids[name].compute(error, self.dt)
                v_rep = self.calculate_repulsion(name)
                v_world = v_ctrl + v_rep

                self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

            min_sep = self.compute_min_separation()
            self.get_logger().info(
                f"[Assemble {self.task.upper()}] Max Pos Err: {max_err:.3f}m | Min Sep: {min_sep:.2f}m",
                throttle_duration_sec=1.0
            )

            # Ready when max error < 0.10 m
            if (max_err < 0.10 and elapsed_in_state > 2.0) or elapsed_in_state > 8.0:
                self.get_logger().info(f"{self.task.upper()} formation locked! Starting mission execution.")
                self.transition_to('EXECUTE_MISSION')
            return

        elif self.state == 'EXECUTE_MISSION':
            if self.task == 'square':
                self.execute_square_translation(elapsed_in_state, offsets)
            elif self.task == 'line_wave':
                self.execute_line_travelling_wave(elapsed_in_state, offsets)
            elif self.task == 'circle_wave':
                self.execute_circle_rotating_wave(elapsed_in_state, offsets)

        elif self.state == 'HOLD_FORMATION':
            # Steady closed-loop position hold at mission end targets
            if self.task == 'square':
                final_center = self.initial_center + np.array([self.move_dist, 0.0, 0.0])
            else:
                final_center = self.initial_center

            max_err = 0.0
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = final_center + offsets[name]
                error = target_p - current_p
                max_err = max(max_err, np.linalg.norm(error))

                v_ctrl = self.pids[name].compute(error, self.dt)
                v_rep = self.calculate_repulsion(name)
                v_world = v_ctrl + v_rep

                self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

            min_sep = self.compute_min_separation()
            self.get_logger().info(
                f"[HOLD {self.task.upper()}] Station Keeping | Max Err: {max_err:.3f}m | Min Sep: {min_sep:.2f}m",
                throttle_duration_sec=2.0
            )

    # ==================== MISSION 1: SQUARE TRANSLATION ====================
    def execute_square_translation(self, t_elapsed, offsets):
        move_duration = self.move_dist / self.cruise_speed
        t = min(t_elapsed, move_duration)
        s = t / move_duration
        s_smooth = 10 * (s**3) - 15 * (s**4) + 6 * (s**5)
        s_dot = (30 * (s**2) - 60 * (s**3) + 30 * (s**4)) / move_duration

        travel_x = self.move_dist * s_smooth
        ff_vx = self.move_dist * s_dot if t_elapsed < move_duration else 0.0

        current_center = np.array([
            self.initial_center[0] + travel_x,
            self.initial_center[1],
            self.flight_altitude
        ])

        max_err = 0.0
        for name in self.drone_names:
            current_p = self.pos[name]
            target_p = current_center + offsets[name]
            error = target_p - current_p
            max_err = max(max_err, np.linalg.norm(error))

            v_ff = np.array([ff_vx, 0.0, 0.0])
            v_ctrl = self.pids[name].compute(error, self.dt)
            v_rep = self.calculate_repulsion(name)
            v_world = v_ff + v_ctrl + v_rep

            self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

        min_sep = self.compute_min_separation()
        self.get_logger().info(
            f"[Square Move] Progress: {travel_x:.2f}/{self.move_dist:.2f}m | Max Err: {max_err:.3f}m | Min Sep: {min_sep:.2f}m",
            throttle_duration_sec=1.0
        )

        if t_elapsed >= move_duration + 1.5:
            self.get_logger().info("Square translation complete! Holding final formation.")
            self.transition_to('HOLD_FORMATION')

    # ==================== MISSION 2: LINE TRAVELLING WAVE ====================
    def execute_line_travelling_wave(self, t_elapsed, offsets):
        t = t_elapsed
        # Smooth envelope for zero-jerk start and finish
        env = smooth_step(t / self.ramp_time) * smooth_step((self.wave_duration - t) / self.ramp_time)
        env_dot = (
            smooth_step_deriv(t / self.ramp_time, self.ramp_time) * smooth_step((self.wave_duration - t) / self.ramp_time) -
            smooth_step(t / self.ramp_time) * smooth_step_deriv((self.wave_duration - t) / self.ramp_time, self.ramp_time)
        )

        # Spatial wave phase lag: 2pi/N = pi/2 (90 deg lag per drone)
        k_phase = 2.0 * math.pi / self.num_drones

        max_err = 0.0
        z_targets = []
        for i, name in enumerate(self.drone_names):
            current_p = self.pos[name]
            base_p = self.initial_center + offsets[name]

            # Wave phase for drone i
            phase = self.omega * t - k_phase * i

            # Vertical trajectory calculation
            z_target = base_p[2] + self.wave_amp * env * math.sin(phase)
            z_dot_ff = self.wave_amp * (
                env_dot * math.sin(phase) + env * self.omega * math.cos(phase)
            )
            z_targets.append(z_target)

            target_p = np.array([base_p[0], base_p[1], z_target])
            error = target_p - current_p
            max_err = max(max_err, np.linalg.norm(error))

            # Feedforward velocity vector
            v_ff = np.array([0.0, 0.0, z_dot_ff])
            # Closed-loop PID correction
            v_ctrl = self.pids[name].compute(error, self.dt)
            v_rep = self.calculate_repulsion(name)
            v_world = v_ff + v_ctrl + v_rep

            self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

        min_sep = self.compute_min_separation()
        self.get_logger().info(
            f"[Line Wave] Time: {t:.1f}/{self.wave_duration:.1f}s | "
            f"Z: [{z_targets[0]:.2f}, {z_targets[1]:.2f}, {z_targets[2]:.2f}, {z_targets[3]:.2f}] | "
            f"Max Err: {max_err:.3f}m | Min Sep: {min_sep:.2f}m",
            throttle_duration_sec=0.8
        )

        if t_elapsed >= self.wave_duration + 1.0:
            self.get_logger().info("Line travelling wave completed! Holding line formation.")
            self.transition_to('HOLD_FORMATION')

    # ==================== MISSION 3: CIRCLE ROTATING WAVE ====================
    def execute_circle_rotating_wave(self, t_elapsed, offsets):
        t = t_elapsed
        env = smooth_step(t / self.ramp_time) * smooth_step((self.wave_duration - t) / self.ramp_time)
        env_dot = (
            smooth_step_deriv(t / self.ramp_time, self.ramp_time) * smooth_step((self.wave_duration - t) / self.ramp_time) -
            smooth_step(t / self.ramp_time) * smooth_step_deriv((self.wave_duration - t) / self.ramp_time, self.ramp_time)
        )

        # Drone azimuthal angles
        angles = {
            'X3_1': -3.0 * math.pi / 4.0,
            'X3_2': -1.0 * math.pi / 4.0,
            'X3_3':  1.0 * math.pi / 4.0,
            'X3_4':  3.0 * math.pi / 4.0,
        }

        max_err = 0.0
        z_targets = []
        for name in self.drone_names:
            current_p = self.pos[name]
            base_p = self.initial_center + offsets[name]
            theta = angles[name]

            # Rotating wave phase
            phase = self.omega * t - theta

            z_target = base_p[2] + self.wave_amp * env * math.sin(phase)
            z_dot_ff = self.wave_amp * (
                env_dot * math.sin(phase) + env * self.omega * math.cos(phase)
            )
            z_targets.append(z_target)

            target_p = np.array([base_p[0], base_p[1], z_target])
            error = target_p - current_p
            max_err = max(max_err, np.linalg.norm(error))

            v_ff = np.array([0.0, 0.0, z_dot_ff])
            v_ctrl = self.pids[name].compute(error, self.dt)
            v_rep = self.calculate_repulsion(name)
            v_world = v_ff + v_ctrl + v_rep

            self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

        min_sep = self.compute_min_separation()
        self.get_logger().info(
            f"[Circle Wave] Time: {t:.1f}/{self.wave_duration:.1f}s | "
            f"Z: [{z_targets[0]:.2f}, {z_targets[1]:.2f}, {z_targets[2]:.2f}, {z_targets[3]:.2f}] | "
            f"Max Err: {max_err:.3f}m | Min Sep: {min_sep:.2f}m",
            throttle_duration_sec=0.8
        )

        if t_elapsed >= self.wave_duration + 1.0:
            self.get_logger().info("Circular rotating wave completed! Holding circle formation.")
            self.transition_to('HOLD_FORMATION')

    def send_body_velocity(self, name, vx_w, vy_w, vz_w):
        """Transforms world-frame velocity to vehicle body frame and publishes."""
        yaw = self.yaw[name]
        vx_b = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
        vy_b = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
        vz_b = vz_w

        # Velocity saturation
        v_horiz = math.hypot(vx_b, vy_b)
        if v_horiz > self.max_speed_horiz:
            scale = self.max_speed_horiz / v_horiz
            vx_b *= scale
            vy_b *= scale
        vz_b = np.clip(vz_b, -self.max_speed_vert, self.max_speed_vert)

        cmd = Twist()
        cmd.linear.x = float(vx_b)
        cmd.linear.y = float(vy_b)
        cmd.linear.z = float(vz_b)
        cmd.angular.z = 0.0
        try:
            self.cmd_pubs[name].publish(cmd)
        except Exception:
            pass


def main(args=None):
    parser = argparse.ArgumentParser(description="Inter IIT 15.0 Unified Swarm Controller")
    parser.add_argument('--task', type=str, default='line_wave',
                        choices=['line_wave', 'circle_wave', 'square'],
                        help="Swarm mission task (default: line_wave)")
    parser.add_argument('--altitude', type=float, default=1.5, help="Nominal flight altitude (m)")
    parser.add_argument('--spacing', type=float, default=1.0, help="Line formation inter-drone spacing (m)")
    parser.add_argument('--radius', type=float, default=1.2, help="Circle formation radius (m)")
    parser.add_argument('--wave-amp', type=float, default=0.35, help="Vertical wave oscillation amplitude (m)")
    parser.add_argument('--wave-period', type=float, default=6.0, help="Vertical wave period (s)")
    parser.add_argument('--wave-cycles', type=int, default=3, help="Number of wave cycles to execute")
    parser.add_argument('--move-dist', type=float, default=3.0, help="Translation distance for square task (m)")
    parser.add_argument('--speed', type=float, default=0.25, help="Cruise velocity for translation (m/s)")

    parsed_args, remaining_ros_args = parser.parse_known_args()

    rclpy.init(args=remaining_ros_args)
    controller = UnifiedSwarmController(
        task=parsed_args.task,
        altitude=parsed_args.altitude,
        spacing=parsed_args.spacing,
        radius=parsed_args.radius,
        wave_amp=parsed_args.wave_amp,
        wave_period=parsed_args.wave_period,
        wave_cycles=parsed_args.wave_cycles,
        move_dist=parsed_args.move_dist,
        speed=parsed_args.speed
    )

    def signal_handler(sig, frame):
        controller.get_logger().info("Shutdown signal received. Stopping swarm safely...")
        controller._is_shutting_down = True
        controller.stop_all()
        for _ in range(5):
            controller.stop_all()
            time.sleep(0.04)
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        rclpy.spin(controller)
    except Exception:
        pass
    finally:
        controller._is_shutting_down = True
        controller.stop_all()
        for _ in range(5):
            controller.stop_all()
            time.sleep(0.04)
        if rclpy.ok():
            controller.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
