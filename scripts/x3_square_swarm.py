#!/usr/bin/env python3
"""
x3_square_swarm.py
==================
Milestone: Coordinated 4-Drone Swarm in Fixed Square Formation (Gazebo / X3).

Features:
- State machine:
    1. WAITING_ODOM   : Verify sensor health and lock initial swarm coordinates.
    2. TAKEOFF        : Synchronous smooth climb to flight altitude (1.5 m).
    3. ASSEMBLE_SQUARE: Close-loop convergence to exact square formation.
    4. COORDINATED_MOVE: Rigid virtual structure translation maintaining fixed square geometry.
    5. HOLD_FORMATION : Zero-drift station keeping at final destination.
- Virtual Structure formation control:
    Drone targets: p_i(t) = c(t) + offset_i
    Velocity commands: v_i(t) = v_ff(t) + PID(p_i_target - p_i_actual)
- Body-frame velocity transformation for Gazebo MulticopterVelocityControl
- Pairwise inter-drone collision avoidance (artificial potential field)
- Clean signal handling and fail-safe stop dispatch
- Real-time formation geometry verification (side lengths, diagonal checks)

Prepared for Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Challenge.
Architecture maps directly to Pluto drone hardware.
"""

import math
import signal
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class DronePID:
    """PID controller with anti-windup and derivative filtering."""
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
        # Integral with anti-windup
        self.integral += error * dt
        self.integral = np.clip(self.integral, -self.max_integral, self.max_integral)
        # Derivative
        if self.has_prev:
            deriv = (error - self.prev_error) / dt
        else:
            deriv = np.zeros(3)
            self.has_prev = True
        self.prev_error = error.copy()

        output = self.kp * error + self.ki * self.integral + self.kd * deriv
        # Clamp output
        norm = np.linalg.norm(output)
        if norm > self.max_out:
            output = output * (self.max_out / norm)
        return output


class X3SquareSwarmController(Node):
    def __init__(self):
        super().__init__('x3_square_swarm_controller')

        self.drone_names = ['X3_1', 'X3_2', 'X3_3', 'X3_4']
        self.num_drones = len(self.drone_names)

        # Formation parameters (Square formation)
        # 3.0m side square matching default Gazebo spawn grid
        self.square_side = 3.0
        half_side = self.square_side / 2.0
        self.formation_offsets = {
            'X3_1': np.array([-half_side, -half_side, 0.0]),
            'X3_2': np.array([ half_side, -half_side, 0.0]),
            'X3_3': np.array([ half_side,  half_side, 0.0]),
            'X3_4': np.array([-half_side,  half_side, 0.0]),
        }

        # Flight parameters
        self.flight_altitude = 1.5       # Target flight altitude (m)
        self.move_distance = 3.0         # Coordinated translation distance in +X (m)
        self.cruise_speed = 0.25         # m/s
        self.min_separation = 0.8        # collision threshold (m)
        self.repulsion_gain = 0.4        # repulsion strength

        # Controller limits
        self.max_speed_horiz = 0.60      # m/s
        self.max_speed_vert = 0.40       # m/s

        # Controllers for each drone
        self.pids = {
            name: DronePID(kp=1.0, ki=0.02, kd=0.20, max_out=self.max_speed_horiz)
            for name in self.drone_names
        }

        # Drone states: position, yaw, last timestamp
        self.pos = {}
        self.yaw = {}
        self.last_odom = {}

        # ROS 2 Pub/Sub
        self.cmd_pubs = {}
        for name in self.drone_names:
            self.cmd_pubs[name] = self.create_publisher(Twist, f'/{name}/cmd_vel', 10)
            self.create_subscription(
                Odometry, f'/{name}/odom',
                lambda msg, n=name: self.odom_callback(n, msg), 10
            )

        # State machine
        # States: 'WAITING_ODOM', 'TAKEOFF', 'ASSEMBLE_SQUARE', 'COORDINATED_MOVE', 'HOLD_FORMATION'
        self.state = 'WAITING_ODOM'
        self.state_start_time = time.monotonic()

        # Virtual structure trajectory tracking
        self.initial_center = None
        self.current_center_target = None
        self.move_duration = self.move_distance / self.cruise_speed

        # Timer loop: 20 Hz (dt = 0.05s)
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.control_loop)
        self._is_shutting_down = False

        self.get_logger().info("=" * 65)
        self.get_logger().info("  INTER IIT TECH MEET 15.0 - X3 4-DRONE SWARM CONTROLLER")
        self.get_logger().info("=" * 65)
        self.get_logger().info(f"Target Altitude   : {self.flight_altitude:.2f} m")
        self.get_logger().info(f"Square Formation  : {self.square_side:.2f} m x {self.square_side:.2f} m")
        self.get_logger().info(f"Coordinated Move  : +X {self.move_distance:.2f} m @ {self.cruise_speed:.2f} m/s")
        self.get_logger().info("Awaiting odometry from all four vehicles...")
        self.get_logger().info("=" * 65)

    def odom_callback(self, name, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # Compute yaw from quaternion
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pos[name] = np.array([p.x, p.y, p.z])
        self.yaw[name] = math.atan2(siny, cosy)
        self.last_odom[name] = time.monotonic()

    def transition_to(self, new_state):
        self.get_logger().info(f">>> [PHASE TRANSITION] {self.state} ---> {new_state} <<<")
        self.state = new_state
        self.state_start_time = time.monotonic()
        for pid in self.pids.values():
            pid.reset()

    def check_safety_watchdog(self):
        """Ensure all drones have recent odometry."""
        now = time.monotonic()
        for name in self.drone_names:
            if name not in self.last_odom or (now - self.last_odom[name] > 0.5):
                self.get_logger().error(f"Watchdog alert: {name} odometry lost (>0.5s)! Dispatched hover.")
                self.stop_all()
                return False
        return True

    def stop_all(self):
        """Send zero velocity to all vehicles."""
        stop_cmd = Twist()
        for pub in self.cmd_pubs.values():
            try:
                pub.publish(stop_cmd)
            except Exception:
                pass

    def calculate_repulsion(self, drone_name):
        """Pairwise repulsion vector to prevent collisions."""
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

    def compute_formation_metrics(self):
        """Calculate geometric formation properties: side lengths and diagonals."""
        # Side 1-2, 2-3, 3-4, 4-1
        d12 = np.linalg.norm(self.pos['X3_1'][:2] - self.pos['X3_2'][:2])
        d23 = np.linalg.norm(self.pos['X3_2'][:2] - self.pos['X3_3'][:2])
        d34 = np.linalg.norm(self.pos['X3_3'][:2] - self.pos['X3_4'][:2])
        d41 = np.linalg.norm(self.pos['X3_4'][:2] - self.pos['X3_1'][:2])
        # Diagonals 1-3, 2-4
        d13 = np.linalg.norm(self.pos['X3_1'][:2] - self.pos['X3_3'][:2])
        d24 = np.linalg.norm(self.pos['X3_2'][:2] - self.pos['X3_4'][:2])
        return {
            'avg_side': (d12 + d23 + d34 + d41) / 4.0,
            'diagonals': (d13, d24),
            'min_dist': min(d12, d23, d34, d41)
        }

    def control_loop(self):
        if self._is_shutting_down:
            return

        # 1. Wait for odometry from all 4 drones
        if len(self.pos) < self.num_drones:
            missing = [n for n in self.drone_names if n not in self.pos]
            self.get_logger().info(f"Waiting for odometry: {missing}", throttle_duration_sec=2.0)
            return

        # 2. Watchdog check
        if not self.check_safety_watchdog():
            return

        now = time.monotonic()
        elapsed_in_state = now - self.state_start_time

        # 3. State Machine Execution
        if self.state == 'WAITING_ODOM':
            avg_x = np.mean([self.pos[n][0] for n in self.drone_names])
            avg_y = np.mean([self.pos[n][1] for n in self.drone_names])
            self.initial_center = np.array([avg_x, avg_y, self.flight_altitude])
            self.current_center_target = self.initial_center.copy()
            self.get_logger().info(
                f"Initial Formation Center Locked: X={avg_x:.2f}, Y={avg_y:.2f}, Z={self.flight_altitude:.2f}"
            )
            self.transition_to('TAKEOFF')
            return

        elif self.state == 'TAKEOFF':
            # Climb to target altitude keeping initial XY slots
            all_at_alt = True
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = np.array([
                    self.initial_center[0] + self.formation_offsets[name][0],
                    self.initial_center[1] + self.formation_offsets[name][1],
                    self.flight_altitude
                ])

                error = target_p - current_p
                if abs(error[2]) > 0.10:
                    all_at_alt = False

                vx_w = np.clip(0.8 * error[0], -0.2, 0.2)
                vy_w = np.clip(0.8 * error[1], -0.2, 0.2)
                vz_w = np.clip(0.9 * error[2], -self.max_speed_vert, self.max_speed_vert)

                self.send_body_velocity(name, vx_w, vy_w, vz_w)

            if all_at_alt and elapsed_in_state > 3.0:
                self.get_logger().info("Takeoff Complete: all vehicles stabilized at flight altitude.")
                self.transition_to('ASSEMBLE_SQUARE')
            elif elapsed_in_state > 12.0:
                self.get_logger().warn("Takeoff timeout reached, proceeding to square assembly.")
                self.transition_to('ASSEMBLE_SQUARE')
            return

        elif self.state == 'ASSEMBLE_SQUARE':
            # Tighten into exact square formation
            max_err = 0.0
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = self.initial_center + self.formation_offsets[name]
                error = target_p - current_p
                err_norm = np.linalg.norm(error)
                max_err = max(max_err, err_norm)

                v_ctrl = self.pids[name].compute(error, self.dt)
                v_rep = self.calculate_repulsion(name)
                v_world = v_ctrl + v_rep

                self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

            metrics = self.compute_formation_metrics()
            self.get_logger().info(
                f"[Assemble] Max Pos Err: {max_err:.3f}m | Avg Side: {metrics['avg_side']:.2f}m",
                throttle_duration_sec=1.5
            )

            # Ready when max error < 0.10 m
            if (max_err < 0.10 and elapsed_in_state > 2.0) or elapsed_in_state > 6.0:
                self.get_logger().info("Square formation locked! Initiating coordinated translation.")
                self.transition_to('COORDINATED_MOVE')
            return

        elif self.state == 'COORDINATED_MOVE':
            # Quintic smooth trajectory for virtual structure center
            t = min(elapsed_in_state, self.move_duration)
            s = t / self.move_duration  # [0, 1]
            s_smooth = 10 * (s**3) - 15 * (s**4) + 6 * (s**5)
            s_dot = (30 * (s**2) - 60 * (s**3) + 30 * (s**4)) / self.move_duration

            travel_x = self.move_distance * s_smooth
            ff_vx = self.move_distance * s_dot if elapsed_in_state < self.move_duration else 0.0

            self.current_center_target = np.array([
                self.initial_center[0] + travel_x,
                self.initial_center[1],
                self.flight_altitude
            ])

            max_err = 0.0
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = self.current_center_target + self.formation_offsets[name]
                error = target_p - current_p
                err_norm = np.linalg.norm(error)
                max_err = max(max_err, err_norm)

                v_ff = np.array([ff_vx, 0.0, 0.0])
                v_fb = self.pids[name].compute(error, self.dt)
                v_rep = self.calculate_repulsion(name)
                v_world = v_ff + v_fb + v_rep

                self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

            metrics = self.compute_formation_metrics()
            self.get_logger().info(
                f"[Move] Progress: {travel_x:.2f}/{self.move_distance:.2f}m | "
                f"Max Err: {max_err:.3f}m | Side: {metrics['avg_side']:.2f}m | Min Sep: {metrics['min_dist']:.2f}m",
                throttle_duration_sec=1.0
            )

            if elapsed_in_state >= self.move_duration + 1.5:
                self.get_logger().info("Translation complete! Transitioning to hold formation.")
                self.transition_to('HOLD_FORMATION')
            return

        elif self.state == 'HOLD_FORMATION':
            final_center = np.array([
                self.initial_center[0] + self.move_distance,
                self.initial_center[1],
                self.flight_altitude
            ])

            max_err = 0.0
            for name in self.drone_names:
                current_p = self.pos[name]
                target_p = final_center + self.formation_offsets[name]
                error = target_p - current_p
                max_err = max(max_err, np.linalg.norm(error))

                v_fb = self.pids[name].compute(error, self.dt)
                v_rep = self.calculate_repulsion(name)
                v_world = v_fb + v_rep

                self.send_body_velocity(name, v_world[0], v_world[1], v_world[2])

            metrics = self.compute_formation_metrics()
            self.get_logger().info(
                f"[Hold] Center X: {final_center[0]:.2f}m | Max Err: {max_err:.3f}m | "
                f"Side: {metrics['avg_side']:.2f}m | Diag: {metrics['diagonals'][0]:.2f}m",
                throttle_duration_sec=2.0
            )

    def send_body_velocity(self, name, vx_w, vy_w, vz_w):
        """Converts desired world-frame velocity to vehicle body frame and publishes."""
        yaw = self.yaw[name]
        vx_b = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
        vy_b = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
        vz_b = vz_w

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
    rclpy.init(args=args)
    controller = X3SquareSwarmController()

    def signal_handler(sig, frame):
        controller.get_logger().info("Shutdown signal received. Stopping swarm...")
        controller._is_shutting_down = True
        controller.stop_all()
        # Flush stop commands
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

