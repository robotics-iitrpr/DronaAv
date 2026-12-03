#!/usr/bin/env python3
"""Graph horizontal distance of each drone from the swarm's best-fit circle."""

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

Point2D = Tuple[float, float]
ResidualSample = Tuple[float, Tuple[float, ...], float]


def vehicle_names(num_drones: int, start_id: int = 0) -> Tuple[str, ...]:
    """Create consecutive camera-world vehicle names."""
    if num_drones < 4:
        raise ValueError(
            "num_drones must be at least 4 to assess concyclicity"
        )
    if start_id < 0:
        raise ValueError("start_id must not be negative")
    return tuple(
        f"x500_{drone_id}"
        for drone_id in range(start_id, start_id + num_drones)
    )


def horizontal_circle_residuals(
    points: Tuple[Point2D, ...],
) -> Tuple[float, ...]:
    """Return each point's absolute radial residual from a fitted circle."""
    if len(points) < 4:
        raise ValueError("at least four points are required")
    if not all(math.isfinite(value) for point in points for value in point):
        raise ValueError("points must contain only finite coordinates")

    center_x = sum(point[0] for point in points) / len(points)
    center_y = sum(point[1] for point in points) / len(points)
    centered = tuple(
        (point[0] - center_x, point[1] - center_y) for point in points
    )
    covariance_xx = sum(x * x for x, _ in centered)
    covariance_yy = sum(y * y for _, y in centered)
    covariance_xy = sum(x * y for x, y in centered)
    determinant = covariance_xx * covariance_yy - covariance_xy**2
    covariance_scale = (covariance_xx + covariance_yy) ** 2
    if (
        covariance_scale <= 0.0
        or determinant <= 1e-12 * covariance_scale
    ):
        raise ValueError("positions do not define a stable circle")

    radial_squares = tuple(x * x + y * y for x, y in centered)
    rhs_x = sum(
        x * radius_squared
        for (x, _), radius_squared in zip(centered, radial_squares)
    )
    rhs_y = sum(
        y * radius_squared
        for (_, y), radius_squared in zip(centered, radial_squares)
    )
    coefficient_x = (
        -rhs_x * covariance_yy + covariance_xy * rhs_y
    ) / determinant
    coefficient_y = (
        -covariance_xx * rhs_y + covariance_xy * rhs_x
    ) / determinant
    fitted_x = -0.5 * coefficient_x
    fitted_y = -0.5 * coefficient_y
    radius_squared = (
        fitted_x * fitted_x
        + fitted_y * fitted_y
        + sum(radial_squares) / len(points)
    )
    if not math.isfinite(radius_squared) or radius_squared <= 0.0:
        raise ValueError("positions do not define a stable circle")
    radius = math.sqrt(radius_squared)

    return tuple(
        abs(math.hypot(x - fitted_x, y - fitted_y) - radius)
        for x, y in centered
    )


@dataclass
class VehiclePosition:
    name: str
    position: Optional[Point2D] = None
    received_at: Optional[float] = None


class ConcyclicityMonitor(Node):
    """Plot each drone's radial residual from the swarm's best-fit circle."""

    def __init__(self):
        super().__init__("concyclicity_monitor")
        self.declare_parameter("num_drones", 4)
        self.declare_parameter("start_id", 0)
        self.declare_parameter("history_sec", 30.0)
        self.declare_parameter("plot_rate_hz", 10.0)
        self.declare_parameter("stale_timeout_sec", 1.0)

        num_drones = int(self.get_parameter("num_drones").value)
        start_id = int(self.get_parameter("start_id").value)
        self.history_sec = float(self.get_parameter("history_sec").value)
        plot_rate_hz = float(self.get_parameter("plot_rate_hz").value)
        self.stale_timeout_sec = float(
            self.get_parameter("stale_timeout_sec").value
        )
        for parameter_name, value in (
            ("history_sec", self.history_sec),
            ("plot_rate_hz", plot_rate_hz),
            ("stale_timeout_sec", self.stale_timeout_sec),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"{parameter_name} must be positive and finite"
                )

        self.vehicles: Dict[str, VehiclePosition] = {
            name: VehiclePosition(name)
            for name in vehicle_names(num_drones, start_id)
        }
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._start_time = self._now()
        self._samples: Deque[ResidualSample] = deque(
            maxlen=max(2, math.ceil(self.history_sec * plot_rate_hz) + 1)
        )
        self._fit_warning_reported = False
        self._subscriptions = [
            self.create_subscription(
                Odometry,
                f"/{vehicle.name}/vision/odom",
                lambda message, item=vehicle: self._on_odometry(item, message),
                10,
            )
            for vehicle in self.vehicles.values()
        ]

        self._plt = self._create_plot()
        self._figure, self._axis, self._lines = self._create_graph()
        self._figure.show()
        self._plt.pause(0.001)
        self.timer = self.create_timer(
            1.0 / plot_rate_hz, self._update_graph, clock=self._steady_clock
        )
        self.get_logger().info(
            "Concyclicity monitor plotting "
            f"{', '.join(self.vehicles)} in the horizontal XY plane"
        )

    def _create_plot(self):
        import matplotlib
        import matplotlib.pyplot as plt

        if matplotlib.get_backend().lower() == "agg":
            raise RuntimeError(
                "Concyclicity monitor needs a graphical Matplotlib backend; "
                "run it in a desktop session or configure MPLBACKEND."
            )
        plt.ion()
        return plt

    def _create_graph(self):
        figure, axis = self._plt.subplots(figsize=(10, 6))
        figure.canvas.manager.set_window_title("Drone concyclicity")
        figure.suptitle(
            "Swarm circular-formation concyclicity (horizontal XY)"
        )
        axis.set_xlabel("Time (s)")
        axis.set_ylabel("Radial residual from best-fit circle (m)")
        axis.grid(True, alpha=0.3)
        lines = {
            name: axis.plot([], [], label=name)[0]
            for name in self.vehicles
        }
        lines["swarm_rms"] = axis.plot(
            [], [], color="black", linewidth=2.5, label="Swarm RMS"
        )[0]
        axis.legend(loc="upper left", ncol=2)
        figure.tight_layout(rect=(0, 0, 1, 0.94))
        return figure, axis, lines

    def _now(self) -> float:
        return self._steady_clock.now().nanoseconds * 1e-9

    def _on_odometry(self, vehicle: VehiclePosition, message: Odometry):
        if message.header.frame_id and message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring {vehicle.name} position in frame "
                f"{message.header.frame_id!r}; expected 'world'"
            )
            return
        point = message.pose.pose.position
        position = (float(point.x), float(point.y))
        if not all(math.isfinite(value) for value in position):
            self.get_logger().warning(
                f"Ignoring non-finite position from {vehicle.name}"
            )
            return
        vehicle.position = position
        vehicle.received_at = self._now()

    def _update_graph(self):
        now = self._now()
        elapsed = now - self._start_time
        positions = []
        all_fresh = True
        for vehicle in self.vehicles.values():
            if (
                vehicle.position is None
                or vehicle.received_at is None
                or now - vehicle.received_at > self.stale_timeout_sec
            ):
                all_fresh = False
                break
            positions.append(vehicle.position)

        if all_fresh:
            try:
                residuals = horizontal_circle_residuals(tuple(positions))
            except ValueError as error:
                if not self._fit_warning_reported:
                    self.get_logger().warning(str(error))
                    self._fit_warning_reported = True
                residuals = (math.nan,) * len(self.vehicles)
            if all(math.isfinite(value) for value in residuals):
                self._fit_warning_reported = False
                rms = math.sqrt(
                    sum(value * value for value in residuals)
                    / len(residuals)
                )
            else:
                rms = math.nan
        else:
            residuals = (math.nan,) * len(self.vehicles)
            rms = math.nan
        self._samples.append((elapsed, residuals, rms))

        samples = tuple(self._samples)
        times = [sample[0] for sample in samples]
        for index, name in enumerate(self.vehicles):
            self._lines[name].set_data(
                times, [sample[1][index] for sample in samples]
            )
        self._lines["swarm_rms"].set_data(
            times, [sample[2] for sample in samples]
        )
        self._axis.relim()
        self._axis.autoscale_view(scalex=False)
        self._axis.set_xlim(
            max(0.0, elapsed - self.history_sec),
            max(self.history_sec, elapsed),
        )
        self._figure.canvas.draw_idle()
        self._figure.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ConcyclicityMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node._plt.close(node._figure)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
