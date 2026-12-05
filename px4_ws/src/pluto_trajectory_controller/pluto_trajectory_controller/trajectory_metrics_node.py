#!/usr/bin/env python3
"""Report aggregate trajectory and multi-drone formation metrics."""

import math
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from pluto_trajectory_controller.trajectory_metrics import (
    calculate_sample_metrics,
    vehicle_names,
)

Vector3 = Tuple[float, float, float]


def _magnitude(vector: Vector3) -> float:
    return math.sqrt(sum(value**2 for value in vector))


@dataclass
class VehicleState:
    name: str
    desired: Optional[Vector3] = None
    measured: Optional[Vector3] = None
    desired_at: Optional[float] = None
    measured_at: Optional[float] = None
    motion_started_at: Optional[float] = None
    stationary_since: Optional[float] = None
    stationary_position: Optional[Vector3] = None


class TrajectoryMetrics(Node):
    """Aggregate and print swarm tracking metrics without opening plots."""

    def __init__(self):
        super().__init__("trajectory_metrics")
        self.declare_parameter("num_drones", 4)
        self.declare_parameter("start_id", 0)
        self.declare_parameter("sample_rate_hz", 10.0)
        self.declare_parameter("report_interval_sec", 5.0)
        self.declare_parameter("stale_timeout_sec", 1.0)
        self.declare_parameter("completion_hold_sec", 1.0)
        self.declare_parameter("position_stability_tolerance_m", 0.02)
        self.declare_parameter("completion_velocity_threshold_mps", 0.05)

        num_drones = int(self.get_parameter("num_drones").value)
        start_id = int(self.get_parameter("start_id").value)
        self.sample_rate_hz = float(
            self.get_parameter("sample_rate_hz").value
        )
        self.report_interval_sec = float(
            self.get_parameter("report_interval_sec").value
        )
        self.stale_timeout_sec = float(
            self.get_parameter("stale_timeout_sec").value
        )
        self.completion_hold_sec = float(
            self.get_parameter("completion_hold_sec").value
        )
        self.position_tolerance = float(
            self.get_parameter("position_stability_tolerance_m").value
        )
        self.velocity_threshold = float(
            self.get_parameter("completion_velocity_threshold_mps").value
        )
        positive_values = (
            self.sample_rate_hz,
            self.report_interval_sec,
            self.stale_timeout_sec,
            self.completion_hold_sec,
        )
        nonnegative_values = (self.position_tolerance, self.velocity_threshold)
        if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
            raise ValueError("rates, timeouts, and hold duration must be positive and finite")
        if not all(
            math.isfinite(value) and value >= 0.0
            for value in nonnegative_values
        ):
            raise ValueError("completion thresholds must be non-negative and finite")

        self.vehicles: Dict[str, VehicleState] = {
            name: VehicleState(name=name)
            for name in vehicle_names(num_drones, start_id)
        }
        if "x500_0" not in self.vehicles:
            raise ValueError(
                "start_id must be 0 so positional error can be measured for x500_0"
            )
        self._subscriptions = []
        for vehicle in self.vehicles.values():
            prefix = f"/{vehicle.name}"
            self._subscriptions.extend(
                (
                    self.create_subscription(
                        Odometry,
                        f"{prefix}/vision/odom",
                        lambda message, state=vehicle: self._on_odometry(
                            state, message
                        ),
                        10,
                    ),
                    self.create_subscription(
                        Odometry,
                        f"{prefix}/trajectory_setpoint",
                        lambda message, state=vehicle: self._on_setpoint(
                            state, message
                        ),
                        10,
                    ),
                )
            )

        self._trajectory_started_at: Optional[float] = None
        self._completed = False
        self._last_report_at = time.monotonic()
        self._sample_count = 0
        self._formation_sum = 0.0
        self._formation_max = 0.0
        self._position_sum = 0.0
        self._position_max = 0.0
        self._minimum_distance = math.inf
        self._synchronization_error: Optional[float] = None
        self.timer = self.create_timer(
            1.0 / self.sample_rate_hz, self._update
        )
        self.get_logger().info(
            f"Trajectory metrics monitoring {', '.join(self.vehicles)}"
        )

    def _valid_position(self, message: Odometry, name: str) -> Optional[Vector3]:
        frame_id = message.header.frame_id
        if frame_id and frame_id != "world":
            self.get_logger().warning(
                f"Ignoring {name} position in frame {frame_id!r}; "
                "expected 'world'"
            )
            return None
        point = message.pose.pose.position
        position = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(value) for value in position):
            self.get_logger().warning(
                f"Ignoring non-finite position from {name}"
            )
            return None
        return position

    def _on_odometry(self, vehicle: VehicleState, message: Odometry) -> None:
        position = self._valid_position(message, vehicle.name)
        if position is None:
            return
        vehicle.measured = position
        vehicle.measured_at = time.monotonic()

    def _on_setpoint(self, vehicle: VehicleState, message: Odometry) -> None:
        position = self._valid_position(message, vehicle.name)
        if position is None:
            return
        velocity_msg = message.twist.twist.linear
        velocity = (
            float(velocity_msg.x),
            float(velocity_msg.y),
            float(velocity_msg.z),
        )
        if not all(math.isfinite(value) for value in velocity):
            self.get_logger().warning(
                f"Ignoring non-finite desired velocity from {vehicle.name}"
            )
            return

        received_at = time.monotonic()
        position_reference = (
            vehicle.stationary_position
            if vehicle.stationary_position is not None
            else vehicle.desired
        )
        moved = (
            position_reference is not None
            and _magnitude(
                (
                    position[0] - position_reference[0],
                    position[1] - position_reference[1],
                    position[2] - position_reference[2],
                )
            )
            > self.position_tolerance
        )
        is_moving = moved or _magnitude(velocity) > self.velocity_threshold
        if is_moving:
            if vehicle.motion_started_at is None:
                vehicle.motion_started_at = received_at
            if self._trajectory_started_at is None:
                self._trajectory_started_at = received_at
                for state in self.vehicles.values():
                    state.stationary_since = None
                    state.stationary_position = None
            vehicle.stationary_since = None
            vehicle.stationary_position = None
        elif vehicle.stationary_since is None:
            vehicle.stationary_since = received_at
            vehicle.stationary_position = position

        vehicle.desired = position
        vehicle.desired_at = received_at

    def _fresh(self, vehicle: VehicleState, now: float) -> bool:
        return (
            vehicle.desired is not None
            and vehicle.measured is not None
            and vehicle.desired_at is not None
            and vehicle.measured_at is not None
            and now - vehicle.desired_at <= self.stale_timeout_sec
            and now - vehicle.measured_at <= self.stale_timeout_sec
        )

    def _update(self) -> None:
        now = time.monotonic()
        states = tuple(self.vehicles.values())
        if self._trajectory_started_at is not None and all(
            self._fresh(vehicle, now) for vehicle in states
        ):
            desired = {
                vehicle.name: vehicle.desired
                for vehicle in states
                if vehicle.desired is not None
            }
            measured = {
                vehicle.name: vehicle.measured
                for vehicle in states
                if vehicle.measured is not None
            }
            sample = calculate_sample_metrics(
                tuple(self.vehicles), desired, measured,
                positional_vehicle="x500_0",
            )
            self._sample_count += 1
            self._formation_sum += sample.mean_formation_error
            self._formation_max = max(
                self._formation_max, sample.maximum_formation_error
            )
            self._position_sum += sample.mean_positional_error
            self._position_max = max(
                self._position_max, sample.maximum_positional_error
            )
            self._minimum_distance = min(
                self._minimum_distance, sample.minimum_inter_drone_distance
            )

        self._update_synchronization_error(states)
        self._maybe_report(now, states)

    def _update_synchronization_error(
        self, states: Tuple[VehicleState, ...]
    ) -> None:
        motion_times = [
            vehicle.motion_started_at
            for vehicle in states
            if vehicle.motion_started_at is not None
        ]
        if len(motion_times) == len(states):
            self._synchronization_error = max(motion_times) - min(motion_times)

    def _maybe_report(self, now: float, states: Tuple[VehicleState, ...]) -> None:
        if not self._completed and self._trajectory_started_at is not None:
            settled = all(
                vehicle.motion_started_at is not None
                and vehicle.stationary_since is not None
                and now - vehicle.stationary_since >= self.completion_hold_sec
                and vehicle.desired_at is not None
                and now - vehicle.desired_at <= self.stale_timeout_sec
                for vehicle in states
            )
            if settled:
                self._completed = True
                self._log_metrics(
                    completion_time=max(
                        vehicle.stationary_since for vehicle in states
                        if vehicle.stationary_since is not None
                    )
                    - self._trajectory_started_at
                )
                return

        if now - self._last_report_at >= self.report_interval_sec:
            self._last_report_at = now
            self._log_metrics(
                completion_time=None,
                waiting_for_motion=self._trajectory_started_at is None,
            )

    def _log_metrics(
        self,
        completion_time: Optional[float],
        waiting_for_motion: bool = False,
    ) -> None:
        if waiting_for_motion:
            self.get_logger().info(
                "Trajectory metrics waiting for desired trajectory motion."
            )
            return
        if self._sample_count == 0:
            self.get_logger().warning(
                "No synchronized fresh odometry/setpoint samples; "
                "trajectory metrics are unavailable."
            )
            return

        synchronization = (
            f"{self._synchronization_error:.3f} s"
            if self._synchronization_error is not None
            else "unavailable"
        )
        completion = (
            f"{completion_time:.3f} s"
            if completion_time is not None
            else "in progress"
        )
        self.get_logger().info(
            "Trajectory metrics "
            f"({self._sample_count} synchronized samples):\n"
            f"Mean formation error: "
            f"{self._formation_sum / self._sample_count:.3f} m\n"
            f"Maximum formation error: {self._formation_max:.3f} m\n"
            f"Mean positional error: "
            f"{self._position_sum / self._sample_count:.3f} m\n"
            f"Maximum positional error: {self._position_max:.3f} m\n"
            f"Synchronization error: {synchronization}\n"
            f"Minimum inter-drone distance: {self._minimum_distance:.3f} m\n"
            f"Trajectory completion time: {completion}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryMetrics()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
