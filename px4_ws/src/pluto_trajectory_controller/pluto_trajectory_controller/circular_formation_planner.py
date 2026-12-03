#!/usr/bin/env python3
"""Coordinated rotating circular formation and vertical wave for PX4 SITL."""

import math
import time
from typing import Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

Vector3 = Tuple[float, float, float]


def _quintic_profile(u: float, duration: float) -> Tuple[float, float]:
    """Return a zero-velocity-at-ends quintic blend and its time derivative."""
    u = min(max(u, 0.0), 1.0)
    position = 10.0 * u**3 - 15.0 * u**4 + 6.0 * u**5
    velocity = (
        (30.0 * u**2 - 60.0 * u**3 + 30.0 * u**4) / duration
        if 0.0 < u < 1.0
        else 0.0
    )
    return position, velocity


def _smooth_step(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


def _smooth_step_derivative(u: float, duration: float) -> float:
    if u < 0.0 or u > 1.0 or duration <= 0.0:
        return 0.0
    return (6.0 * u - 6.0 * u**2) / duration


class CircularFormationPlanner(Node):
    """Take off, assemble a ring, rotate it with a travelling Z wave, then hold."""

    def __init__(self):
        super().__init__("circular_formation_planner")

        self.declare_parameter(
            "vehicle_names", ["x500_0", "x500_1", "x500_2", "x500_3"]
        )
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("z_hover", 0.8)
        self.declare_parameter("floor_z", 0.02)
        self.declare_parameter("radius", 1.0)
        self.declare_parameter("rotation_cycles", 1)
        self.declare_parameter("wave_amp", 0.15)
        self.declare_parameter("wave_period", 6.0)
        self.declare_parameter("wave_cycles", 3)
        self.declare_parameter("t_lift", 2.5)
        self.declare_parameter("t_assemble", 4.0)
        self.declare_parameter("arm_warmup_sec", 0.5)
        self.declare_parameter("odom_timeout_sec", 0.5)

        self.vehicle_names = [
            str(name).strip("/")
            for name in self.get_parameter("vehicle_names").value
        ]
        if not self.vehicle_names or any(not name for name in self.vehicle_names):
            raise ValueError("vehicle_names must contain at least one non-empty name")
        if len(set(self.vehicle_names)) != len(self.vehicle_names):
            raise ValueError("vehicle_names must be unique")

        self.rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.dt = 1.0 / self.rate_hz
        self.z_hover = float(self.get_parameter("z_hover").value)
        self.floor_z = float(self.get_parameter("floor_z").value)
        self.radius = float(self.get_parameter("radius").value)
        self.rotation_cycles = int(self.get_parameter("rotation_cycles").value)
        self.wave_amp = float(self.get_parameter("wave_amp").value)
        self.wave_period = float(self.get_parameter("wave_period").value)
        self.wave_cycles = int(self.get_parameter("wave_cycles").value)
        self.t_lift = float(self.get_parameter("t_lift").value)
        self.t_assemble = float(self.get_parameter("t_assemble").value)
        self.arm_warmup_sec = float(self.get_parameter("arm_warmup_sec").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout_sec").value)
        self._validate_parameters()

        max_wave_amp = max(0.0, self.z_hover - self.floor_z - 0.05)
        if self.wave_amp > max_wave_amp:
            self.get_logger().warning(
                f"wave_amp {self.wave_amp:.2f}m exceeds the safe altitude margin; "
                f"limiting it to {max_wave_amp:.2f}m"
            )
            self.wave_amp = max_wave_amp

        self.wave_duration = self.wave_period * self.wave_cycles
        self.wave_ramp_time = min(2.5, self.wave_period / 2.0)
        self.wave_omega = 2.0 * math.pi / self.wave_period

        self.positions: Dict[str, Vector3] = {}
        self.last_odom_at: Dict[str, float] = {}
        self.armed = {name: False for name in self.vehicle_names}
        self.arm_request_sent = {name: False for name in self.vehicle_names}
        self.spawn_positions: Dict[str, Vector3] = {}
        self.slot_angles: Dict[str, float] = {}
        self.center_x = 0.0
        self.center_y = 0.0
        self.arm_wait_elapsed = 0.0
        self.mission_elapsed = 0.0
        self.last_phase: Optional[str] = None

        self.setpoint_pubs = {}
        self.arm_pubs = {}
        for name in self.vehicle_names:
            prefix = f"/{name}"
            self.setpoint_pubs[name] = self.create_publisher(
                Odometry, f"{prefix}/trajectory_setpoint", 10
            )
            self.arm_pubs[name] = self.create_publisher(Bool, f"{prefix}/arm", 10)
            self.create_subscription(
                Odometry,
                f"{prefix}/vision/odom",
                lambda msg, vehicle=name: self._odom_callback(vehicle, msg),
                10,
            )
            self.create_subscription(
                Bool,
                f"{prefix}/armed",
                lambda msg, vehicle=name: self._armed_callback(vehicle, msg),
                10,
            )

        self.timer = self.create_timer(self.dt, self._control_loop)
        self.get_logger().info(
            f"Circular formation ready for {len(self.vehicle_names)} vehicles; "
            f"radius={self.radius:.2f}m, z_hover={self.z_hover:.2f}m, "
            f"rotation_cycles={self.rotation_cycles}, "
            f"wave_amp={self.wave_amp:.2f}m, wave_period={self.wave_period:.1f}s, "
            f"wave_cycles={self.wave_cycles}"
        )

    def _validate_parameters(self) -> None:
        values = (
            self.rate_hz,
            self.z_hover,
            self.floor_z,
            self.radius,
            self.wave_amp,
            self.wave_period,
            self.t_lift,
            self.t_assemble,
            self.arm_warmup_sec,
            self.odom_timeout,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("circular formation parameters must be finite")
        if self.rate_hz <= 0.0:
            raise ValueError("publish_rate_hz must be positive")
        if self.z_hover <= self.floor_z:
            raise ValueError("z_hover must be above floor_z")
        if self.radius <= 0.0:
            raise ValueError("radius must be positive")
        if self.wave_amp < 0.0:
            raise ValueError("wave_amp must not be negative")
        if self.wave_period <= 0.0 or self.wave_cycles < 1:
            raise ValueError("wave_period and wave_cycles must be positive")
        if self.rotation_cycles == 0:
            raise ValueError("rotation_cycles must not be zero")
        if min(self.t_lift, self.t_assemble, self.odom_timeout) <= 0.0:
            raise ValueError("trajectory durations and odom_timeout_sec must be positive")
        if self.arm_warmup_sec < 0.0:
            raise ValueError("arm_warmup_sec must not be negative")

    def _odom_callback(self, name: str, msg: Odometry) -> None:
        point = msg.pose.pose.position
        position = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(value) for value in position):
            self.get_logger().error(
                f"Ignoring non-finite odometry from {name}",
                throttle_duration_sec=2.0,
            )
            return
        self.positions[name] = position
        self.last_odom_at[name] = time.monotonic()

    def _armed_callback(self, name: str, msg: Bool) -> None:
        self.armed[name] = bool(msg.data)

    def _request_arming(self) -> None:
        for name in self.vehicle_names:
            if self.armed[name] or self.arm_request_sent[name]:
                continue
            self.arm_pubs[name].publish(Bool(data=True))
            self.arm_request_sent[name] = True
            self.get_logger().info(f"Requested Offboard arming for {name}")

    def _lock_formation(self) -> None:
        self.spawn_positions = {
            name: self.positions[name] for name in self.vehicle_names
        }
        self.center_x = sum(
            position[0] for position in self.spawn_positions.values()
        ) / len(self.vehicle_names)
        self.center_y = sum(
            position[1] for position in self.spawn_positions.values()
        ) / len(self.vehicle_names)

        angular_order = sorted(
            self.vehicle_names,
            key=lambda name: (
                math.atan2(
                    self.spawn_positions[name][1] - self.center_y,
                    self.spawn_positions[name][0] - self.center_x,
                ),
                name,
            ),
        )
        start_angle = -3.0 * math.pi / 4.0
        for rank, name in enumerate(angular_order):
            self.slot_angles[name] = (
                start_angle + rank * 2.0 * math.pi / len(self.vehicle_names)
            )
        self.get_logger().info(
            f"Locked circular formation center at "
            f"({self.center_x:.2f}, {self.center_y:.2f})"
        )

    def _is_state_ready(self) -> bool:
        now = time.monotonic()
        return all(
            name in self.last_odom_at
            and now - self.last_odom_at[name] <= self.odom_timeout
            for name in self.vehicle_names
        )

    def _compute_setpoint(
        self, name: str, elapsed: float
    ) -> Tuple[Vector3, Vector3, str]:
        spawn = self.spawn_positions[name]
        slot_angle = self.slot_angles[name]
        ring_x = self.center_x + self.radius * math.cos(slot_angle)
        ring_y = self.center_y + self.radius * math.sin(slot_angle)

        if elapsed <= self.t_lift:
            phase = "TAKEOFF"
            u = min(max(elapsed / self.t_lift, 0.0), 1.0)
            blend = 0.5 * (1.0 - math.cos(math.pi * u))
            blend_rate = (
                0.5 * math.pi * math.sin(math.pi * u) / self.t_lift
                if 0.0 < u < 1.0
                else 0.0
            )
            position = (
                spawn[0],
                spawn[1],
                spawn[2] + blend * (self.z_hover - spawn[2]),
            )
            velocity = (0.0, 0.0, blend_rate * (self.z_hover - spawn[2]))
        elif elapsed <= self.t_lift + self.t_assemble:
            phase = "ASSEMBLE_CIRCLE"
            tau = elapsed - self.t_lift
            blend, blend_rate = _quintic_profile(
                tau / self.t_assemble, self.t_assemble
            )
            position = (
                spawn[0] + blend * (ring_x - spawn[0]),
                spawn[1] + blend * (ring_y - spawn[1]),
                self.z_hover,
            )
            velocity = (
                blend_rate * (ring_x - spawn[0]),
                blend_rate * (ring_y - spawn[1]),
                0.0,
            )
        elif elapsed <= self.t_lift + self.t_assemble + self.wave_duration:
            phase = "ROTATE_WITH_WAVE"
            tau = elapsed - self.t_lift - self.t_assemble
            rotation_blend, rotation_blend_rate = _quintic_profile(
                tau / self.wave_duration, self.wave_duration
            )
            angle = (
                slot_angle
                + 2.0 * math.pi * self.rotation_cycles * rotation_blend
            )
            angular_velocity = (
                2.0 * math.pi * self.rotation_cycles * rotation_blend_rate
            )
            envelope = _smooth_step(tau / self.wave_ramp_time) * _smooth_step(
                (self.wave_duration - tau) / self.wave_ramp_time
            )
            envelope_rate = (
                _smooth_step_derivative(tau / self.wave_ramp_time, self.wave_ramp_time)
                * _smooth_step((self.wave_duration - tau) / self.wave_ramp_time)
                - _smooth_step(tau / self.wave_ramp_time)
                * _smooth_step_derivative(
                    (self.wave_duration - tau) / self.wave_ramp_time,
                    self.wave_ramp_time,
                )
            )
            wave_phase = self.wave_omega * tau - angle
            z_offset = self.wave_amp * envelope * math.sin(wave_phase)
            z_velocity = self.wave_amp * (
                envelope_rate * math.sin(wave_phase)
                + envelope * (self.wave_omega - angular_velocity) * math.cos(wave_phase)
            )
            position = (
                self.center_x + self.radius * math.cos(angle),
                self.center_y + self.radius * math.sin(angle),
                self.z_hover + z_offset,
            )
            velocity = (
                -self.radius * angular_velocity * math.sin(angle),
                self.radius * angular_velocity * math.cos(angle),
                z_velocity,
            )
        else:
            phase = "HOLD_CIRCLE"
            position = (ring_x, ring_y, self.z_hover)
            velocity = (0.0, 0.0, 0.0)

        return position, velocity, phase

    def _publish_setpoint(self, name: str, position: Vector3, velocity: Vector3) -> None:
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.pose.position.x = position[0]
        msg.pose.pose.position.y = position[1]
        msg.pose.pose.position.z = position[2]
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = velocity[0]
        msg.twist.twist.linear.y = velocity[1]
        msg.twist.twist.linear.z = velocity[2]
        self.setpoint_pubs[name].publish(msg)

    def _publish_current_positions(self) -> None:
        for name, position in self.positions.items():
            self._publish_setpoint(name, position, (0.0, 0.0, 0.0))

    def _control_loop(self) -> None:
        if len(self.positions) < len(self.vehicle_names):
            missing = [name for name in self.vehicle_names if name not in self.positions]
            self.get_logger().info(
                f"Waiting for odometry from {missing}", throttle_duration_sec=2.0
            )
            return

        if not self.spawn_positions:
            self._lock_formation()

        if not self._is_state_ready():
            self.get_logger().warning(
                "Odometry is stale; holding the latest measured positions",
                throttle_duration_sec=2.0,
            )
            self._publish_current_positions()
            return

        self._request_arming()
        if not all(self.armed.values()):
            self._publish_current_positions()
            self.get_logger().info(
                "Arm requests sent; waiting for PX4 arming confirmation",
                throttle_duration_sec=2.0,
            )
            return

        if self.arm_wait_elapsed < self.arm_warmup_sec:
            self.arm_wait_elapsed += self.dt
            self._publish_current_positions()
            return

        self.mission_elapsed += self.dt
        for name in self.vehicle_names:
            position, velocity, phase = self._compute_setpoint(
                name, self.mission_elapsed
            )
            if phase != self.last_phase:
                self.last_phase = phase
                self.get_logger().info(f"Circular formation phase: {phase}")
            self._publish_setpoint(name, position, velocity)


def main(args=None):
    rclpy.init(args=args)
    node = CircularFormationPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
