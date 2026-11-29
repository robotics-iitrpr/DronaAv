#!/usr/bin/env python3
"""Log real x/y/z error while the drone flies a trajectory.

Run this in a third terminal, alongside aruco_localization and the trajectory
controller:

    ros2 run camera_calibration trajectory_error_logger --ros-args \
        -p drone_id:=1 -p output:=~/trajectory_error_log.csv

Reference = the commanded position on /d{drone_id}_trajectory_setpoint.
Measured = the camera-based estimate on /d{drone_id}_odom.

For each waypoint the logger waits `settle_sec` after the setpoint stops moving,
then averages `window_sec` of samples before writing one row.  This removes
most of the controller's tracking lag, so the remaining error is dominated by
the camera calibration.

Files written on Ctrl+C:
    <output>                 raw per-sample log (also written live)
    <output>.summary.txt     per-waypoint and overall mean/rms/max x/y/z error
"""

import csv
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool


class TrajectoryErrorLogger(Node):
    def __init__(self):
        super().__init__('trajectory_error_logger')

        def p(name, default, dtype=None):
            self.declare_parameter(name, default)
            v = self.get_parameter(name).value
            return dtype(v) if dtype is not None else v

        self.drone_id = p('drone_id', 1, int)
        self.output = os.path.expanduser(
            p('output', '~/trajectory_error_log.csv', str))
        self.reference_topic = p('reference_topic', '', str)
        self.settle_sec = p('settle_sec', 0.6, float)
        self.window_sec = p('window_sec', 1.5, float)
        self.waypoint_tol = p('waypoint_tol', 0.02, float)
        self.reference_max_age = p('reference_max_age', 1.0, float)
        self.min_period = p('min_period', 0.05, float)
        self.armed_only = p('armed_only', False, bool)
        self.save_raw = p('save_raw', True, bool)

        ensure_parent(self.output)
        self._raw_path = os.path.splitext(self.output)[0] + '.raw.csv'
        self._summary_path = self.output + '.summary.txt'

        self._raw_file = open(self._raw_path, 'w', newline='', buffering=1)
        self._raw_writer = csv.writer(self._raw_file)
        self._raw_writer.writerow([
            'wall_time', 'stamp_sec', 'waypoint', 'phase',
            'ref_x_m', 'ref_y_m', 'ref_z_m',
            'x_m', 'y_m', 'z_m',
            'err_x_m', 'err_y_m', 'err_z_m', 'abs_err_m',
        ])

        self._sum_file = open(self.output, 'w', newline='', buffering=1)
        self._sum_writer = csv.writer(self._sum_file)
        self._sum_writer.writerow([
            'waypoint', 'ref_x_m', 'ref_y_m', 'ref_z_m',
            'meas_x_m', 'meas_y_m', 'meas_z_m',
            'err_x_m', 'err_y_m', 'err_z_m',
            'err_x_cm', 'err_y_cm', 'err_z_cm',
            'rms_err_m', 'samples', 'settle_s',
        ])

        # --- state ---
        self._latest_ref = None
        self._latest_ref_wall = 0.0
        self._waypoint_ref = None
        self._waypoint_changed_wall = 0.0
        self._waypoint_index = 0
        self._window = []           # (measured_xyz, error_xyz)
        self._finalized = False
        self._summaries = []
        self._last_sample_wall = 0.0
        self._armed = True

        prefix = f'/d{self.drone_id}'
        self.create_subscription(Odometry, f'{prefix}_odom', self._odom_cb, 20)
        topic = self.reference_topic or f'{prefix}_trajectory_setpoint'
        self.create_subscription(Odometry, topic, self._ref_cb, 20)
        if self.armed_only:
            self.create_subscription(Bool, f'{prefix}_armed', self._armed_cb, 10)

        self.get_logger().info(
            f'Logging {prefix}_odom vs {topic} -> {self.output}')
        self.get_logger().info(
            f'Waypoint tolerance {self.waypoint_tol:.3f} m, settle {self.settle_sec:.2f} s, '
            f'average {self.window_sec:.2f} s. Press Ctrl+C for the summary.')

    # ------------------------------ callbacks ------------------------------ #
    def _armed_cb(self, msg):
        self._armed = bool(msg.data)

    def _ref_cb(self, msg):
        pos = self._position(msg)
        now = time.time()
        self._latest_ref = pos
        self._latest_ref_wall = now

        if (self._waypoint_ref is None
                or np.linalg.norm(pos - self._waypoint_ref) > self.waypoint_tol):
            self._finalize_waypoint()
            self._waypoint_index += 1
            self._waypoint_ref = pos.copy()
            self._waypoint_changed_wall = now
            self._window = []
            self._finalized = False
            self.get_logger().info(
                f'Waypoint {self._waypoint_index}: '
                f'({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m')

    def _odom_cb(self, msg):
        now = time.time()
        if self._latest_ref is None or self._waypoint_ref is None:
            return
        if now - self._latest_ref_wall > self.reference_max_age:
            return
        if self.armed_only and not self._armed:
            return
        if self.min_period > 0.0 and now - self._last_sample_wall < self.min_period:
            return
        self._last_sample_wall = now

        measured = self._position(msg)
        err = measured - self._waypoint_ref
        elapsed = now - self._waypoint_changed_wall
        phase = 'settling' if elapsed < self.settle_sec else 'settled'
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.save_raw:
            self._raw_writer.writerow([
                f'{now:.3f}', f'{stamp:.6f}', self._waypoint_index, phase,
                f'{self._waypoint_ref[0]:.6f}', f'{self._waypoint_ref[1]:.6f}',
                f'{self._waypoint_ref[2]:.6f}',
                f'{measured[0]:.6f}', f'{measured[1]:.6f}', f'{measured[2]:.6f}',
                f'{err[0]:.6f}', f'{err[1]:.6f}', f'{err[2]:.6f}',
                f'{np.linalg.norm(err):.6f}',
            ])

        if phase == 'settled' and not self._finalized:
            self._window.append((measured, err))
            if (elapsed >= self.settle_sec + self.window_sec
                    and len(self._window) >= 2):
                self._finalize_waypoint()

    # ------------------------------- helpers ------------------------------- #
    @staticmethod
    def _position(msg):
        p = msg.pose.pose.position
        return np.array([p.x, p.y, p.z], dtype=float)

    def _finalize_waypoint(self):
        if self._finalized or not self._window or self._waypoint_ref is None:
            return
        positions = np.asarray([x[0] for x in self._window], dtype=float)
        errs = np.asarray([x[1] for x in self._window], dtype=float)
        meas = positions.mean(axis=0)
        mean_err = errs.mean(axis=0)
        rms = float(np.sqrt(np.mean(np.sum(errs ** 2, axis=1))))
        ref = self._waypoint_ref

        self._sum_writer.writerow([
            self._waypoint_index,
            f'{ref[0]:.6f}', f'{ref[1]:.6f}', f'{ref[2]:.6f}',
            f'{meas[0]:.6f}', f'{meas[1]:.6f}', f'{meas[2]:.6f}',
            f'{mean_err[0]:.6f}', f'{mean_err[1]:.6f}', f'{mean_err[2]:.6f}',
            f'{mean_err[0] * 100:.3f}', f'{mean_err[1] * 100:.3f}',
            f'{mean_err[2] * 100:.3f}',
            f'{rms:.6f}', len(errs), f'{self.settle_sec:.2f}',
        ])
        self._summaries.append((mean_err.copy(), rms))
        self._finalized = True
        self.get_logger().info(
            f'Waypoint {self._waypoint_index} settled ({len(errs)} samples): '
            f'err = ({mean_err[0] * 100:+.2f}, {mean_err[1] * 100:+.2f}, '
            f'{mean_err[2] * 100:+.2f}) cm, RMS {rms:.4f} m')

    def finish(self):
        self._finalize_waypoint()
        for f in (self._raw_file, self._sum_file):
            if not f.closed:
                f.close()

        if not self._summaries:
            self.get_logger().warn(
                'No settled waypoints recorded. Hold each setpoint still for at least '
                f'{self.settle_sec + self.window_sec:.1f} s. Raw samples: {self._raw_path}')
            return

        e = np.asarray([s[0] for s in self._summaries], dtype=float)
        lines = [
            f'trajectory error summary from {self.output}',
            f'waypoints: {len(e)}',
            'reference = commanded setpoint; measured = camera odometry',
            '',
            f'{"axis":<6}{"mean_err":>12}{"mean_abs":>12}{"rms":>12}{"max_abs":>12}{"std":>12}  (metres)',
        ]
        for i, axis in enumerate('xyz'):
            lines.append(
                f'{axis:<6}{e[:, i].mean():>12.4f}{np.abs(e[:, i]).mean():>12.4f}'
                f'{np.sqrt(np.mean(e[:, i] ** 2)):>12.4f}{np.abs(e[:, i]).max():>12.4f}'
                f'{e[:, i].std():>12.4f}')
        lines += [
            '',
            f'overall RMS position error: '
            f'{np.sqrt(np.mean(np.sum(e ** 2, axis=1))):.4f} m',
            f'overall max |error|: {np.max(np.linalg.norm(e, axis=1)):.4f} m',
            '',
            'A systematic z bias usually means wrong square size / board scale;',
            'x/y bias points to board origin or principal point;',
            'error that grows with distance points to focal length.',
        ]
        text = '\n'.join(lines) + '\n'
        with open(self._summary_path, 'w') as f:
            f.write(text)
        self.get_logger().info('\n' + text)
        self.get_logger().info(f'Summary saved to {self._summary_path}')


def ensure_parent(path):
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TrajectoryErrorLogger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f'Error: {exc}')
    finally:
        if node is not None:
            node.finish()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
