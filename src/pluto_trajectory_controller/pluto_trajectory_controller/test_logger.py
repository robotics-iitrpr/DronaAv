#!/usr/bin/env python3
"""Test/flight logger for Pluto drones. Writes one CSV row every 1/rate_hz seconds.

Each run is saved as <log_dir>/test_logger_<N>.csv, where N is one more than the
highest number already present in <log_dir> (test_logger_1.csv, test_logger_2.csv, ...).
The folder is created if it does not exist.

Started by launch/test_logger.launch.py, which every test launch file includes. Stand-alone:
    ros2 run pluto_trajectory_controller test_logger --ros-args -p drone_id:=1 -p log_dir:=logger
"""
import csv
import os
import re
import time

import rclpy
from custom_msgs.msg import PlutoMsg, SensorMsg
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

PREFIX = 'test_logger_'
_NAME_RE = re.compile(r'^' + re.escape(PREFIX) + r'(\d+)\.csv$')

COLUMNS = [
    't', 'armed',
    'x', 'y', 'z', 'vx', 'vy', 'vz', 'odom_age',
    'sp_x', 'sp_y', 'sp_z', 'sp_age',
    'rc_roll', 'rc_pitch', 'rc_throttle', 'rc_yaw', 'rc_aux4', 'cmd_age',
    'yaw', 'roll', 'pitch', 'mag_x', 'mag_y', 'mag_z', 'battery', 'imu_age',
]


def open_next_log(log_dir):
    """Create log_dir if needed and open the next test_logger_<N>.csv for writing.

    N = (highest existing number in log_dir) + 1, or 1 if there is none.
    Returns (file_object, path).
    """
    log_dir = os.path.abspath(os.path.expanduser(log_dir))
    os.makedirs(log_dir, exist_ok=True)
    while True:
        nums = [int(m.group(1)) for m in map(_NAME_RE.match, os.listdir(log_dir)) if m]
        path = os.path.join(log_dir, f'{PREFIX}{max(nums, default=0) + 1}.csv')
        try:
            # 'x' = fail if it already exists, so two loggers started at the same
            # moment can never overwrite each other's file; just retry with the next N.
            return open(path, 'x', newline=''), path
        except FileExistsError:
            continue


class TestLogger(Node):
    def __init__(self):
        super().__init__('test_logger')
        self.declare_parameter('drone_id', 1)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('log_dir', 'logger')

        drone_id = int(self.get_parameter('drone_id').value)
        rate_hz = float(self.get_parameter('rate_hz').value)
        log_dir = str(self.get_parameter('log_dir').value)

        p = f'/d{drone_id}'
        self.odom = self.sp = self.cmd = self.imu = None
        self.t_odom = self.t_sp = self.t_cmd = self.t_imu = None
        self.armed = False
        self.t0 = time.time()
        self.t_flush = self.t0
        self.f, self.path = open_next_log(log_dir)
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNS)
        self.create_subscription(Odometry, f'{p}_odom', self._odom, 10)
        self.create_subscription(Odometry, f'{p}_trajectory_setpoint', self._sp, 10)
        self.create_subscription(PlutoMsg, f'{p}_drone_command', self._cmd, 10)
        self.create_subscription(SensorMsg, f'{p}_sensor_data', self._imu, 10)
        self.create_subscription(Bool, f'{p}_armed', self._armed, 10)
        self.create_timer(1.0 / max(rate_hz, 1.0), self._tick)
        self.get_logger().info(f'Logging to {self.path} (Ctrl+C to stop)')

    def _odom(self, m): self.odom, self.t_odom = m, time.time()
    def _sp(self, m): self.sp, self.t_sp = m, time.time()
    def _cmd(self, m): self.cmd, self.t_cmd = m, time.time()
    def _imu(self, m): self.imu, self.t_imu = m, time.time()
    def _armed(self, m): self.armed = bool(m.data)

    @staticmethod
    def _age(now, t):
        return '' if t is None else f'{now - t:.3f}'

    def _tick(self):
        now = time.time()
        o, s, c, i = self.odom, self.sp, self.cmd, self.imu
        row = [f'{now - self.t0:.3f}', int(self.armed)]
        if o:
            q, v = o.pose.pose.position, o.twist.twist.linear
            row += [f'{q.x:.4f}', f'{q.y:.4f}', f'{q.z:.4f}', f'{v.x:.4f}', f'{v.y:.4f}', f'{v.z:.4f}']
        else:
            row += [''] * 6
        row.append(self._age(now, self.t_odom))
        if s:
            q = s.pose.pose.position
            row += [f'{q.x:.4f}', f'{q.y:.4f}', f'{q.z:.4f}']
        else:
            row += [''] * 3
        row.append(self._age(now, self.t_sp))
        if c:
            row += [c.rc_roll, c.rc_pitch, c.rc_throttle, c.rc_yaw, c.rc_aux4]
        else:
            row += [''] * 5
        row.append(self._age(now, self.t_cmd))
        if i:
            row += [i.yaw, i.roll, i.pitch, f'{i.mag_x:.1f}', f'{i.mag_y:.1f}', f'{i.mag_z:.1f}', f'{i.battery:.2f}']
        else:
            row += [''] * 7
        row.append(self._age(now, self.t_imu))
        self.w.writerow(row)
        # flush about once a second so little is lost if the process is killed
        if now - self.t_flush >= 1.0:
            self.f.flush()
            self.t_flush = now

    def close(self):
        if not self.f.closed:
            self.f.flush()
            self.f.close()


def main(args=None):
    rclpy.init(args=args)
    node = TestLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.get_logger().info(f'Saved {node.path}')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
