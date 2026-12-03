#!/usr/bin/env python3
"""Show each drone's measured and expected XY paths in separate windows."""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

Point2D = Tuple[float, float]


def vehicle_names(num_drones: int, start_id: int = 0) -> Tuple[str, ...]:
    """Create consecutive camera-world vehicle names."""
    if num_drones < 1:
        raise ValueError("num_drones must be at least 1")
    if start_id < 0:
        raise ValueError("start_id must not be negative")
    return tuple(
        f"x500_{drone_id}"
        for drone_id in range(start_id, start_id + num_drones)
    )


@dataclass
class DronePath:
    name: str
    measured_path: Deque[Point2D] = field(default_factory=deque)
    desired_path: Deque[Point2D] = field(default_factory=deque)


class TrajectoryPathMonitor(Node):
    """Plot measured and desired XY paths for a group of drones."""

    def __init__(self):
        super().__init__("trajectory_path_monitor")
        self.declare_parameter("num_drones", 4)
        self.declare_parameter("start_id", 0)
        self.declare_parameter("plot_rate_hz", 10.0)
        self.declare_parameter("max_path_points", 20000)

        num_drones = int(self.get_parameter("num_drones").value)
        start_id = int(self.get_parameter("start_id").value)
        plot_rate_hz = float(self.get_parameter("plot_rate_hz").value)
        max_path_points = int(self.get_parameter("max_path_points").value)
        if not math.isfinite(plot_rate_hz) or plot_rate_hz <= 0.0:
            raise ValueError("plot_rate_hz must be positive and finite")
        if max_path_points < 2:
            raise ValueError("max_path_points must be at least 2")

        self.paths: Dict[str, DronePath] = {
            name: DronePath(
                name=name,
                measured_path=deque(maxlen=max_path_points),
                desired_path=deque(maxlen=max_path_points),
            )
            for name in vehicle_names(num_drones, start_id)
        }
        self._subscriptions = []
        for path in self.paths.values():
            prefix = f"/{path.name}"
            self._subscriptions.extend(
                (
                    self.create_subscription(
                        Odometry,
                        f"{prefix}/vision/odom",
                        lambda message, drone=path: self._on_odometry(
                            drone, message, is_desired=False
                        ),
                        10,
                    ),
                    self.create_subscription(
                        Odometry,
                        f"{prefix}/trajectory_setpoint",
                        lambda message, drone=path: self._on_odometry(
                            drone, message, is_desired=True
                        ),
                        10,
                    ),
                )
            )

        self._plt = self._create_plot()
        self._graphs = self._create_graphs()
        for figure, _, _ in self._graphs.values():
            figure.show()
        self._plt.pause(0.001)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(
            1.0 / plot_rate_hz, self._update_graphs, clock=self._steady_clock
        )
        self.get_logger().info(
            "Trajectory path monitor plotting "
            f"{', '.join(self.paths)} in separate XY windows"
        )

    def _create_plot(self):
        import matplotlib
        import matplotlib.pyplot as plt

        if matplotlib.get_backend().lower() == "agg":
            raise RuntimeError(
                "Trajectory path monitor needs a graphical Matplotlib "
                "backend; "
                "run it in a desktop session or configure MPLBACKEND."
            )
        plt.ion()
        return plt

    def _create_graphs(self):
        graphs = {}
        for path in self.paths.values():
            figure, axis = self._plt.subplots(figsize=(8, 8))
            figure.canvas.manager.set_window_title(
                f"Trajectory path - {path.name}"
            )
            figure.suptitle(f"{path.name}: top-down trajectory")
            axis.set_xlabel("World X (m)")
            axis.set_ylabel("World Y (m)")
            axis.set_aspect("equal", adjustable="datalim")
            axis.grid(True, alpha=0.3)
            measured_line = axis.plot(
                [], [], color="tab:blue", label="Measured path"
            )[0]
            desired_line = axis.plot(
                [],
                [],
                color="tab:orange",
                linestyle="--",
                label="Expected trajectory",
            )[0]
            measured_marker = axis.plot(
                [], [], marker="o", color="tab:blue", linestyle="None",
                label="Current position",
            )[0]
            desired_marker = axis.plot(
                [], [], marker="x", color="tab:orange", linestyle="None",
                label="Current target",
            )[0]
            axis.legend(loc="best")
            figure.tight_layout(rect=(0, 0, 1, 0.95))
            graphs[path.name] = (
                figure,
                axis,
                (measured_line, desired_line, measured_marker, desired_marker),
            )
        return graphs

    def _on_odometry(
        self, path: DronePath, message: Odometry, is_desired: bool
    ):
        if message.header.frame_id and message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring {path.name} position in frame "
                f"{message.header.frame_id!r}; expected 'world'"
            )
            return
        point = message.pose.pose.position
        xy = (float(point.x), float(point.y))
        if not all(math.isfinite(value) for value in xy):
            self.get_logger().warning(
                f"Ignoring non-finite position from {path.name}"
            )
            return
        target_path = path.desired_path if is_desired else path.measured_path
        target_path.append(xy)

    def _update_graphs(self):
        for name, path in self.paths.items():
            figure, axis, lines = self._graphs[name]
            (
                measured_line,
                desired_line,
                measured_marker,
                desired_marker,
            ) = lines
            measured = tuple(path.measured_path)
            desired = tuple(path.desired_path)
            measured_line.set_data(
                [point[0] for point in measured],
                [point[1] for point in measured],
            )
            desired_line.set_data(
                [point[0] for point in desired],
                [point[1] for point in desired],
            )
            if measured:
                measured_marker.set_data([measured[-1][0]], [measured[-1][1]])
            if desired:
                desired_marker.set_data([desired[-1][0]], [desired[-1][1]])
            axis.relim()
            axis.autoscale_view()
            figure.canvas.draw_idle()
            figure.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryPathMonitor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            for figure, _, _ in node._graphs.values():
                node._plt.close(figure)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
