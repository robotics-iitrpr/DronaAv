#!/usr/bin/env python3
"""Write localization, trajectory, and PX4 attitude telemetry to CSV."""

import csv
import os
import re
import time

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleAttitudeSetpoint, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from pluto_trajectory_controller.vehicle_topics import px4_topic_prefix

PREFIX = "trajectory_run_"
NAME_PATTERN = re.compile(r"^" + re.escape(PREFIX) + r"(\d+)\.csv$")
COLUMNS = (
    "time",
    "armed",
    "offboard",
    "x",
    "y",
    "z",
    "vx_odom",
    "vy_odom",
    "vz_odom",
    "setpoint_x",
    "setpoint_y",
    "setpoint_z",
    "q_d_w",
    "q_d_x",
    "q_d_y",
    "q_d_z",
    "thrust_x",
    "thrust_y",
    "thrust_z",
)


def _open_next_log(directory):
    directory = os.path.abspath(os.path.expanduser(directory))
    os.makedirs(directory, exist_ok=True)
    numbers = [
        int(match.group(1))
        for name in os.listdir(directory)
        if (match := NAME_PATTERN.match(name))
    ]
    path = os.path.join(
        directory, f"{PREFIX}{max(numbers, default=0) + 1}.csv"
    )
    return open(path, "x", newline=""), path


class TrajectoryLogger(Node):
    def __init__(self):
        super().__init__("trajectory_logger")
        self.declare_parameter("vehicle_name", "x500_0")
        self.declare_parameter("px4_namespace", "")
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("log_dir", "trajectory_logs")

        vehicle_name = str(self.get_parameter("vehicle_name").value).strip("/")
        rate_hz = float(self.get_parameter("rate_hz").value)
        log_dir = str(self.get_parameter("log_dir").value)
        if not vehicle_name:
            raise ValueError("vehicle_name must not be empty")
        if rate_hz <= 0.0:
            raise ValueError("rate_hz must be positive")

        self.prefix = f"/{vehicle_name}"
        self.px4_prefix = px4_topic_prefix(
            vehicle_name, str(self.get_parameter("px4_namespace").value)
        )
        self.px4_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.odom = None
        self.setpoint = None
        self.attitude = None
        self.status = None
        self.started_at = time.monotonic()
        self.log_file, self.path = _open_next_log(log_dir)
        self.writer = csv.writer(self.log_file)
        self.writer.writerow(COLUMNS)

        self.create_subscription(
            Odometry, f"{self.prefix}/vision/odom", self._odom_callback, 10
        )
        self.create_subscription(
            Odometry,
            f"{self.prefix}/trajectory_setpoint",
            self._setpoint_callback,
            10,
        )
        self.create_subscription(
            VehicleAttitudeSetpoint,
            f"{self.px4_prefix}/in/vehicle_attitude_setpoint_v1",
            self._attitude_callback,
            self.px4_qos,
        )
        self.create_subscription(
            VehicleStatus,
            f"{self.px4_prefix}/out/vehicle_status_v5",
            self._status_callback,
            self.px4_qos,
        )
        self.create_timer(1.0 / rate_hz, self._write_row)
        self.get_logger().info(f"Logging trajectory data to {self.path}")

    def _odom_callback(self, message):
        self.odom = message

    def _setpoint_callback(self, message):
        self.setpoint = message

    def _attitude_callback(self, message):
        self.attitude = message

    def _status_callback(self, message):
        self.status = message

    def _write_row(self):
        odom = self.odom
        setpoint = self.setpoint
        attitude = self.attitude
        status = self.status
        row = [
            f"{time.monotonic() - self.started_at:.3f}",
            int(
                status is not None
                and status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            ),
            int(
                status is not None
                and status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ),
        ]
        if odom is None:
            row.extend([""] * 6)
        else:
            position = odom.pose.pose.position
            velocity = odom.twist.twist.linear
            row.extend(
                [
                    position.x,
                    position.y,
                    position.z,
                    velocity.x,
                    velocity.y,
                    velocity.z,
                ]
            )
        if setpoint is None:
            row.extend([""] * 3)
        else:
            position = setpoint.pose.pose.position
            row.extend([position.x, position.y, position.z])
        if attitude is None:
            row.extend([""] * 7)
        else:
            row.extend(attitude.q_d)
            row.extend(attitude.thrust_body)
        self.writer.writerow(row)
        self.log_file.flush()

    def close(self):
        if not self.log_file.closed:
            self.log_file.flush()
            self.log_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
