#!/usr/bin/env python3
import math
import os
import threading
import time
from collections import deque
import tkinter as tk

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboTransportNode
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


DRONE_NAMES = [f"x500_{drone_id}" for drone_id in range(4)]
GAZEBO_POSE_TOPIC = "/world/px4_camera_world/pose/info"
MAX_SYNC_SLOP_SEC = 0.1
PLOT_WINDOW_SEC = 60.0
MAX_SAMPLES = 2000
LINE_COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd")


class PoseErrorPlotter(Node):
    def __init__(self):
        super().__init__("pose_error_plotter")
        self.gazebo_samples = {
            name: deque(maxlen=MAX_SAMPLES) for name in DRONE_NAMES
        }
        self.errors = {name: deque(maxlen=MAX_SAMPLES) for name in DRONE_NAMES}
        self.data_lock = threading.Lock()
        self.start_time_ns = None
        self.sync_slop_ns = int(MAX_SYNC_SLOP_SEC * 1_000_000_000)

        self.gazebo_node = GazeboTransportNode()
        if not self.gazebo_node.subscribe(
            Pose_V, GAZEBO_POSE_TOPIC, self.gazebo_pose_callback
        ):
            raise RuntimeError(
                f"Could not subscribe to Gazebo topic {GAZEBO_POSE_TOPIC}"
            )
        for drone_name in DRONE_NAMES:
            self.create_subscription(
                Odometry,
                f"/{drone_name}/vision/odom",
                lambda msg, name=drone_name: self.odom_callback(msg, name),
                10,
            )
        self.get_logger().info(
            f"Comparing Gazebo poses on {GAZEBO_POSE_TOPIC} with localization odometry"
        )

    def gazebo_pose_callback(self, msg):
        received_ns = time.monotonic_ns()
        poses = {}
        for pose in msg.pose:
            drone_name = pose.name
            if drone_name not in self.gazebo_samples:
                continue
            position = pose.position
            coordinates = (position.x, position.y, position.z)
            if not all(math.isfinite(value) for value in coordinates):
                continue
            poses[drone_name] = (received_ns, position.x, position.y, position.z)

        with self.data_lock:
            for drone_name, sample in poses.items():
                self.gazebo_samples[drone_name].append(sample)

    def odom_callback(self, msg, drone_name):
        received_ns = time.monotonic_ns()
        position = msg.pose.pose.position
        estimate = (position.x, position.y, position.z)
        if not all(math.isfinite(value) for value in estimate):
            return

        with self.data_lock:
            actual_samples = self.gazebo_samples[drone_name]
            if not actual_samples:
                return
            actual = min(actual_samples, key=lambda sample: abs(sample[0] - received_ns))
            if abs(actual[0] - received_ns) > self.sync_slop_ns:
                return

            error = math.sqrt(
                sum(
                    (estimated - truth) ** 2
                    for estimated, truth in zip(estimate, actual[1:])
                )
            )
            if self.start_time_ns is None:
                self.start_time_ns = received_ns
            elapsed_sec = (received_ns - self.start_time_ns) / 1_000_000_000
            self.errors[drone_name].append((elapsed_sec, error))


class PoseErrorWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title("Gazebo vs. Localization Position Error")
        self.root.geometry("1000x600")
        self.root.minsize(640, 400)
        self.canvas = tk.Canvas(self.root, background="white")
        self.canvas.pack(fill="both", expand=True)
        self.root.after(200, self.refresh)

    def refresh(self):
        canvas = self.canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        left, right, top, bottom = 80, width - 30, 45, height - 65
        graph_width = max(1, right - left)
        graph_height = max(1, bottom - top)

        with self.node.data_lock:
            samples = {name: list(values) for name, values in self.node.errors.items()}

        latest_time = max(
            (values[-1][0] for values in samples.values() if values),
            default=0.0,
        )
        left_edge = max(0.0, latest_time - PLOT_WINDOW_SEC)
        right_edge = max(PLOT_WINDOW_SEC, latest_time)
        visible_errors = [
            error
            for values in samples.values()
            for sample_time, error in values
            if sample_time >= left_edge
        ]
        y_max = max(0.1, max(visible_errors, default=0.0) * 1.1)

        canvas.create_text(
            (left + right) / 2,
            18,
            text="3D Position Error: Gazebo vs. Localization",
            font=("TkDefaultFont", 13, "bold"),
        )
        for index in range(5):
            y_value = y_max * index / 4
            y = bottom - graph_height * index / 4
            canvas.create_line(left, y, right, y, fill="#dddddd")
            canvas.create_text(left - 10, y, text=f"{y_value:.2f}", anchor="e")
        for index in range(6):
            x_value = left_edge + (right_edge - left_edge) * index / 5
            x = left + graph_width * index / 5
            canvas.create_line(x, top, x, bottom, fill="#eeeeee")
            canvas.create_text(x, bottom + 20, text=f"{x_value:.1f}")

        canvas.create_line(left, top, left, bottom, fill="black")
        canvas.create_line(left, bottom, right, bottom, fill="black")
        canvas.create_text(
            20,
            (top + bottom) / 2,
            text="Error (m)",
            angle=90,
        )
        canvas.create_text(
            (left + right) / 2,
            height - 18,
            text="Time (s)",
        )
        for index, drone_name in enumerate(DRONE_NAMES):
            legend_x = left + index * min(125, graph_width / len(DRONE_NAMES))
            color = LINE_COLORS[index]
            canvas.create_line(
                legend_x,
                top - 15,
                legend_x + 18,
                top - 15,
                fill=color,
                width=2,
            )
            canvas.create_text(
                legend_x + 23,
                top - 15,
                text=drone_name,
                anchor="w",
            )

            points = []
            for sample_time, error in samples[drone_name]:
                if sample_time < left_edge:
                    continue
                x = (
                    left
                    + (sample_time - left_edge)
                    / (right_edge - left_edge)
                    * graph_width
                )
                y = bottom - error / y_max * graph_height
                points.extend((x, y))
            if len(points) >= 4:
                canvas.create_line(*points, fill=color, width=2)
            elif points:
                canvas.create_oval(
                    points[0] - 3,
                    points[1] - 3,
                    points[0] + 3,
                    points[1] + 3,
                    fill=color,
                    outline=color,
                )

        if not visible_errors:
            canvas.create_text(
                (left + right) / 2,
                (top + bottom) / 2,
                text="Waiting for synchronized Gazebo and localization samples...",
                fill="#555555",
            )
        self.root.after(200, self.refresh)

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = PoseErrorPlotter()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        PoseErrorWindow(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        if not node.gazebo_node.unsubscribe(GAZEBO_POSE_TOPIC):
            node.get_logger().warning(
                f"Could not unsubscribe from Gazebo topic {GAZEBO_POSE_TOPIC}"
            )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
