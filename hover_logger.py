#!/usr/bin/env python3
"""Hover/flight logger for Pluto drones. Writes one CSV row every 50 ms.

Usage (sourced workspace, while the localization, plutoserver and controller are running):
    python3 hover_logger.py --drone 1 --out hover1.csv
Stop with Ctrl+C, then send the CSV file.
"""
import argparse
import csv
import time

import rclpy
from custom_msgs.msg import PlutoMsg, SensorMsg
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool

COLUMNS = [
    't', 'armed',
    'x', 'y', 'z', 'vx', 'vy', 'vz', 'odom_age',
    'sp_x', 'sp_y', 'sp_z', 'sp_age',
    'rc_roll', 'rc_pitch', 'rc_throttle', 'rc_yaw', 'rc_aux4', 'cmd_age',
    'yaw', 'roll', 'pitch', 'mag_x', 'mag_y', 'mag_z', 'battery', 'imu_age',
]


class HoverLogger(Node):
    def __init__(self, drone_id, out_path, rate_hz):
        super().__init__(f'hover_logger_d{drone_id}')
        p = f'/d{drone_id}'
        self.odom = self.sp = self.cmd = self.imu = None
        self.t_odom = self.t_sp = self.t_cmd = self.t_imu = None
        self.armed = False
        self.t0 = time.time()
        self.f = open(out_path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNS)
        self.create_subscription(Odometry, f'{p}_odom', self._odom, 10)
        self.create_subscription(Odometry, f'{p}_trajectory_setpoint', self._sp, 10)
        self.create_subscription(PlutoMsg, f'{p}_drone_command', self._cmd, 10)
        self.create_subscription(SensorMsg, f'{p}_sensor_data', self._imu, 10)
        self.create_subscription(Bool, f'{p}_armed', self._armed, 10)
        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(f'Logging to {out_path} (Ctrl+C to stop)')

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

    def close(self):
        self.f.flush()
        self.f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--drone', type=int, default=1)
    ap.add_argument('--out', default='hover.csv')
    ap.add_argument('--rate', type=float, default=20.0)
    args = ap.parse_args()
    rclpy.init()
    node = HoverLogger(args.drone, args.out, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
