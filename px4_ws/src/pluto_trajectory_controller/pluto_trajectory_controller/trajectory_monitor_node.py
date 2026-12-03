#!/usr/bin/env python3
"""Live plots of desired positions, measured positions, and tracking error."""

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

Vector3 = Tuple[float, float, float]
Sample = Tuple[float, Vector3, Vector3, Vector3]
AXIS_NAMES = ("X", "Y", "Z")
AXIS_COLORS = ("tab:red", "tab:green", "tab:blue")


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


def position_error(desired: Vector3, measured: Vector3) -> Vector3:
    """Return desired minus measured position in the world frame."""
    return (
        desired[0] - measured[0],
        desired[1] - measured[1],
        desired[2] - measured[2],
    )


@dataclass
class VehicleTrace:
    name: str
    measured: Optional[Vector3] = None
    desired: Optional[Vector3] = None
    measured_at: Optional[float] = None
    desired_at: Optional[float] = None
    samples: Deque[Sample] = field(default_factory=deque)


class TrajectoryMonitor(Node):
    """Plot desired/measured position and tracking error for each drone."""

    def __init__(self):
        super().__init__("trajectory_monitor")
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
        if not math.isfinite(self.history_sec) or self.history_sec <= 0.0:
            raise ValueError("history_sec must be positive and finite")
        if not math.isfinite(plot_rate_hz) or plot_rate_hz <= 0.0:
            raise ValueError("plot_rate_hz must be positive and finite")
        if (
            not math.isfinite(self.stale_timeout_sec)
            or self.stale_timeout_sec <= 0.0
        ):
            raise ValueError("stale_timeout_sec must be positive and finite")

        self.traces = {
            name: VehicleTrace(
                name=name,
                samples=deque(
                    maxlen=max(
                        2, math.ceil(self.history_sec * plot_rate_hz) + 1
                    )
                ),
            )
            for name in vehicle_names(num_drones, start_id)
        }
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._start_time = self._now()
        self._subscriptions = []
        for trace in self.traces.values():
            prefix = f"/{trace.name}"
            self._subscriptions.append(
                self.create_subscription(
                    Odometry,
                    f"{prefix}/vision/odom",
                    lambda message, vehicle=trace: self._on_odometry(
                        vehicle, message, is_desired=False
                    ),
                    10,
                )
            )
            self._subscriptions.append(
                self.create_subscription(
                    Odometry,
                    f"{prefix}/trajectory_setpoint",
                    lambda message, vehicle=trace: self._on_odometry(
                        vehicle, message, is_desired=True
                    ),
                    10,
                )
            )

        self._plt = self._create_plot()
        self._figure, self._axes, self._lines = self._create_graphs()
        self._figure.show()
        self._plt.pause(0.001)
        self.timer = self.create_timer(
            1.0 / plot_rate_hz, self._update_graph, clock=self._steady_clock
        )
        self.get_logger().info(
            f"Trajectory monitor plotting {', '.join(self.traces)} "
            f"({self.history_sec:.0f}s history)"
        )

    def _create_plot(self):
        import matplotlib
        import matplotlib.pyplot as plt

        if matplotlib.get_backend().lower() == "agg":
            raise RuntimeError(
                "Trajectory monitor needs a graphical Matplotlib backend; "
                "run it in a desktop session or configure MPLBACKEND."
            )
        plt.ion()
        return plt

    def _create_graphs(self):
        plt = self._plt
        drone_count = len(self.traces)
        figure, axes = plt.subplots(
            drone_count * 2,
            1,
            figsize=(11, max(5, 4 * drone_count)),
            squeeze=False,
        )
        figure.suptitle("Trajectory tracking monitor")
        figure.subplots_adjust(hspace=0.75, top=0.93)
        graph_axes = {}
        graph_lines = {}

        for index, trace in enumerate(self.traces.values()):
            position_axis = axes[index * 2][0]
            error_axis = axes[index * 2 + 1][0]
            position_axis.set_title(
                f"{trace.name}: desired and measured position"
            )
            position_axis.set_ylabel("Position (m)")
            error_axis.set_title(
                f"{trace.name}: position error (desired - measured)"
            )
            error_axis.set_ylabel("Error (m)")
            error_axis.set_xlabel("Time (s)")

            desired_lines = []
            measured_lines = []
            error_lines = []
            for axis_name, color in zip(AXIS_NAMES, AXIS_COLORS):
                desired_lines.append(
                    position_axis.plot(
                        [],
                        [],
                        color=color,
                        linestyle="--",
                        label=f"{axis_name} desired",
                    )[0]
                )
                measured_lines.append(
                    position_axis.plot(
                        [], [], color=color, label=f"{axis_name} measured"
                    )[0]
                )
                error_lines.append(
                    error_axis.plot(
                        [], [], color=color, label=f"{axis_name} error"
                    )[0]
                )

            for axis in (position_axis, error_axis):
                axis.grid(True, alpha=0.3)
                axis.legend(loc="upper left", ncol=3, fontsize="small")
            graph_axes[trace.name] = (position_axis, error_axis)
            graph_lines[trace.name] = (
                desired_lines,
                measured_lines,
                error_lines,
            )

        return figure, graph_axes, graph_lines

    def _now(self) -> float:
        return self._steady_clock.now().nanoseconds * 1e-9

    def _on_odometry(
        self, trace: VehicleTrace, message: Odometry, is_desired: bool
    ):
        if message.header.frame_id and message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring {trace.name} position in frame "
                f"{message.header.frame_id!r}; expected 'world'"
            )
            return
        point = message.pose.pose.position
        position = (float(point.x), float(point.y), float(point.z))
        if not all(math.isfinite(value) for value in position):
            self.get_logger().warning(
                f"Ignoring non-finite position from {trace.name}"
            )
            return

        received_at = self._now()
        if is_desired:
            trace.desired = position
            trace.desired_at = received_at
        else:
            trace.measured = position
            trace.measured_at = received_at

    def _update_graph(self):
        now = self._now()
        elapsed = now - self._start_time
        invalid = (math.nan, math.nan, math.nan)

        for name, trace in self.traces.items():
            measured_value = trace.measured
            desired_value = trace.desired
            measured_at = trace.measured_at
            desired_at = trace.desired_at
            if (
                measured_value is not None
                and desired_value is not None
                and measured_at is not None
                and desired_at is not None
                and now - measured_at <= self.stale_timeout_sec
                and now - desired_at <= self.stale_timeout_sec
            ):
                measured = measured_value
                desired = desired_value
                error = position_error(desired, measured)
            else:
                measured = desired = error = invalid
            trace.samples.append((elapsed, desired, measured, error))

            samples = tuple(trace.samples)
            times = [sample[0] for sample in samples]
            desired_lines, measured_lines, error_lines = self._lines[name]
            for axis_index in range(3):
                desired_values = [sample[1][axis_index] for sample in samples]
                measured_values = [sample[2][axis_index] for sample in samples]
                error_values = [sample[3][axis_index] for sample in samples]
                desired_lines[axis_index].set_data(times, desired_values)
                measured_lines[axis_index].set_data(times, measured_values)
                error_lines[axis_index].set_data(times, error_values)

            for axis in self._axes[name]:
                axis.relim()
                axis.autoscale_view(scalex=False)
                axis.set_xlim(
                    max(0.0, elapsed - self.history_sec),
                    max(self.history_sec, elapsed),
                )

        self._figure.canvas.draw_idle()
        self._figure.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryMonitor()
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
