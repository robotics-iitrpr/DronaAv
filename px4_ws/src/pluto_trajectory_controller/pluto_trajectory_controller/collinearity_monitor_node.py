#!/usr/bin/env python3
"""Graph horizontal distance of each drone from the swarm's best-fit line."""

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
DeviationSample = Tuple[float, Tuple[float, ...], float]


def vehicle_names(num_drones: int, start_id: int = 0) -> Tuple[str, ...]:
    """Create consecutive camera-world vehicle names."""
    if num_drones < 2:
        raise ValueError("num_drones must be at least 2")
    if start_id < 0:
        raise ValueError("start_id must not be negative")
    return tuple(
        f"x500_{drone_id}"
        for drone_id in range(start_id, start_id + num_drones)
    )


def horizontal_collinearity_deviations(
    points: Tuple[Point2D, ...],
) -> Tuple[float, ...]:
    """Return each point's absolute distance from the best-fit 2D line."""
    if len(points) < 2:
        raise ValueError("at least two points are required")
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
    angle = 0.5 * math.atan2(
        2.0 * covariance_xy, covariance_xx - covariance_yy
    )
    normal_x = -math.sin(angle)
    normal_y = math.cos(angle)
    return tuple(
        abs(x * normal_x + y * normal_y) for x, y in centered
    )


@dataclass
class VehiclePosition:
    name: str
    position: Optional[Point2D] = None
    received_at: Optional[float] = None


class CollinearityMonitor(Node):
    """Plot each drone's horizontal distance from the swarm's best-fit line."""

    def __init__(self):
        super().__init__("collinearity_monitor")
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
        self._samples: Deque[DeviationSample] = deque(
            maxlen=max(2, math.ceil(self.history_sec * plot_rate_hz) + 1)
        )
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
            "Collinearity monitor plotting "
            f"{', '.join(self.vehicles)} in the horizontal XY plane"
        )

    def _create_plot(self):
        import matplotlib
        import matplotlib.pyplot as plt

        if matplotlib.get_backend().lower() == "agg":
            raise RuntimeError(
                "Collinearity monitor needs a graphical Matplotlib backend; "
                "run it in a desktop session or configure MPLBACKEND."
            )
        plt.ion()
        return plt

    def _create_graph(self):
        figure, axis = self._plt.subplots(figsize=(10, 6))
        figure.canvas.manager.set_window_title("Drone collinearity")
        figure.suptitle("Swarm line-formation collinearity (horizontal XY)")
        axis.set_xlabel("Time (s)")
        axis.set_ylabel("Distance from best-fit line (m)")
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
            deviations = horizontal_collinearity_deviations(tuple(positions))
            rms = math.sqrt(
                sum(deviation * deviation for deviation in deviations)
                / len(deviations)
            )
        else:
            deviations = (math.nan,) * len(self.vehicles)
            rms = math.nan
        self._samples.append((elapsed, deviations, rms))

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
        node = CollinearityMonitor()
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
