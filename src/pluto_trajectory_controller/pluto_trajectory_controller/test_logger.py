#!/usr/bin/env python3
"""Test/flight logger for Pluto drones. Writes one CSV row every 1/rate_hz seconds.

Each run is saved as <log_dir>/test_logger_<N>.csv, where N is one more than the
highest number already present in <log_dir> (test_logger_1.csv, test_logger_2.csv, ...).
The folder is created if it does not exist.

Also tracks live PID gains (kp_pos, ki_pos, kp_vel, ki_vel, kd_vel, kp_yaw) from the
trajectory controller node via GetParameters and /parameter_events so mid-flight
parameter updates are recorded on every row.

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
from rcl_interfaces.msg import ParameterEvent, ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from pluto_trajectory_controller.pid_config import resolve_output_dir

PREFIX = 'test_logger_'
_NAME_RE = re.compile(r'^' + re.escape(PREFIX) + r'(\d+)\.csv$')

PID_ARRAY_PARAMS = ('kp_pos', 'ki_pos', 'kp_vel', 'ki_vel', 'kd_vel')
PID_SCALAR_PARAMS = ('kp_yaw',)
ALL_PID_PARAMS = PID_ARRAY_PARAMS + PID_SCALAR_PARAMS

COLUMNS = [
    't', 'armed',
    'x', 'y', 'z', 'vx', 'vy', 'vz', 'odom_age',
    'sp_x', 'sp_y', 'sp_z', 'sp_age',
    'rc_roll', 'rc_pitch', 'rc_throttle', 'rc_yaw', 'rc_aux4', 'cmd_age',
    'yaw', 'roll', 'pitch', 'mag_x', 'mag_y', 'mag_z', 'battery', 'imu_age',
    'kp_pos_x', 'kp_pos_y', 'kp_pos_z',
    'ki_pos_x', 'ki_pos_y', 'ki_pos_z',
    'kp_vel_x', 'kp_vel_y', 'kp_vel_z',
    'ki_vel_x', 'ki_vel_y', 'ki_vel_z',
    'kd_vel_x', 'kd_vel_y', 'kd_vel_z',
    'kp_yaw',
]


def open_next_log(log_dir):
    """Create log_dir if needed and open the next test_logger_<N>.csv for writing.

    N = (highest existing number in log_dir) + 1, or 1 if there is none.
    Returns (file_object, path).
    """
    log_dir = resolve_output_dir(log_dir)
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


def _extract_param_floats(pvalue, expected_len):
    """Extract a list of floats from a rcl_interfaces/ParameterValue."""
    ptype = pvalue.type
    if ptype == ParameterType.PARAMETER_DOUBLE_ARRAY or len(pvalue.double_array_value) > 0:
        vals = [float(v) for v in pvalue.double_array_value]
    elif ptype == ParameterType.PARAMETER_INTEGER_ARRAY or len(pvalue.integer_array_value) > 0:
        vals = [float(v) for v in pvalue.integer_array_value]
    elif ptype == ParameterType.PARAMETER_DOUBLE:
        vals = [float(pvalue.double_value)] * expected_len
    elif ptype == ParameterType.PARAMETER_INTEGER:
        vals = [float(pvalue.integer_value)] * expected_len
    else:
        return None

    if len(vals) < expected_len:
        vals = vals + [vals[-1]] * (expected_len - len(vals)) if vals else None
    return vals[:expected_len] if vals else None


class TestLogger(Node):
    def __init__(self):
        super().__init__('test_logger')
        self.declare_parameter('drone_id', 1)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('log_dir', 'logger')
        # Leave empty to auto-detect the running trajectory controller node,
        # or set explicitly (e.g. '/pluto_trajectory_controller').
        self.declare_parameter('controller_node', '')

        self.drone_id = int(self.get_parameter('drone_id').value)
        rate_hz = float(self.get_parameter('rate_hz').value)
        log_dir = str(self.get_parameter('log_dir').value)
        ctrl_param = str(self.get_parameter('controller_node').value).strip()

        p = f'/d{self.drone_id}'
        self.odom = self.sp = self.cmd = self.imu = None
        self.t_odom = self.t_sp = self.t_cmd = self.t_imu = None
        self.armed = False

        # Cached live PID gains from the controller node
        self.pid_gains = {
            'kp_pos': None,
            'ki_pos': None,
            'kp_vel': None,
            'ki_vel': None,
            'kd_vel': None,
            'kp_yaw': None,
        }
        self._explicit_ctrl_node = bool(ctrl_param)
        self._ctrl_node_fqn = (
            (ctrl_param if ctrl_param.startswith('/') else f'/{ctrl_param}')
            if ctrl_param else None
        )
        self._param_client = None
        self._param_req_in_flight = False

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
        self.create_subscription(ParameterEvent, '/parameter_events', self._param_event, 20)

        if self._ctrl_node_fqn:
            self._init_param_client(self._ctrl_node_fqn)

        # Periodically sync parameters (initial fetch + safety net if an event is missed)
        self.create_timer(0.5, self._sync_controller_params)
        self.create_timer(1.0 / max(rate_hz, 1.0), self._tick)
        self.get_logger().info(f'Logging to {self.path} (Ctrl+C to stop)')

    def _odom(self, m): self.odom, self.t_odom = m, time.time()
    def _sp(self, m): self.sp, self.t_sp = m, time.time()
    def _cmd(self, m): self.cmd, self.t_cmd = m, time.time()
    def _imu(self, m): self.imu, self.t_imu = m, time.time()
    def _armed(self, m): self.armed = bool(m.data)

    def _init_param_client(self, node_fqn: str):
        srv_name = f'{node_fqn.rstrip("/")}/get_parameters'
        self._ctrl_node_fqn = node_fqn
        self._param_client = self.create_client(GetParameters, srv_name)
        self._param_req_in_flight = False
        self.get_logger().info(f'Tracking live PID parameters from {node_fqn}')

    def _discover_controller_node(self):
        candidates = []
        for name, ns in self.get_node_names_and_namespaces():
            if 'trajectory_controller' in name:
                fqn = f'/{name}' if ns == '/' else f'{ns.rstrip("/")}/{name}'
                candidates.append(fqn)
        if not candidates:
            return None
        # Prefer a node matching drone_id if multiple controllers exist
        tag = f'{self.drone_id}'
        for c in candidates:
            if c.endswith(f'_{tag}') or f'/d{tag}' in c:
                return c
        return candidates[0]

    def _sync_controller_params(self):
        if self._param_client is None:
            found = self._discover_controller_node()
            if found:
                self._init_param_client(found)
            else:
                return

        if self._param_req_in_flight or not self._param_client.service_is_ready():
            return

        req = GetParameters.Request()
        req.names = list(ALL_PID_PARAMS)
        self._param_req_in_flight = True
        future = self._param_client.call_async(req)
        future.add_done_callback(self._on_get_params_done)

    def _on_get_params_done(self, future):
        self._param_req_in_flight = False
        try:
            res = future.result()
        except Exception:
            return
        if res is None or len(res.values) != len(ALL_PID_PARAMS):
            return
        for name, pval in zip(ALL_PID_PARAMS, res.values):
            self._apply_param_value(name, pval)

    def _apply_param_value(self, name: str, pval):
        if name in PID_ARRAY_PARAMS:
            vals = _extract_param_floats(pval, 3)
            if vals is not None:
                self.pid_gains[name] = vals
        elif name in PID_SCALAR_PARAMS:
            vals = _extract_param_floats(pval, 1)
            if vals is not None:
                self.pid_gains[name] = vals[0]

    def _param_event(self, event: ParameterEvent):
        params = list(event.new_parameters) + list(event.changed_parameters)
        if not params:
            return

        relevant = [p for p in params if p.name in ALL_PID_PARAMS]
        if not relevant:
            return

        event_node = event.node if event.node.startswith('/') else f'/{event.node}'
        if self._ctrl_node_fqn is not None:
            if event_node != self._ctrl_node_fqn:
                return
        elif not self._explicit_ctrl_node:
            # Lock onto whichever controller node just published PID parameters
            self._init_param_client(event_node)

        for p in relevant:
            self._apply_param_value(p.name, p.value)

    @staticmethod
    def _age(now, t):
        return '' if t is None else f'{now - t:.3f}'

    def _format_pid_row(self):
        out = []
        for name in PID_ARRAY_PARAMS:
            vals = self.pid_gains[name]
            if vals is not None:
                out.extend(f'{v:.4f}' for v in vals)
            else:
                out.extend(['', '', ''])
        yaw_val = self.pid_gains['kp_yaw']
        out.append(f'{yaw_val:.4f}' if yaw_val is not None else '')
        return out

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
        row.extend(self._format_pid_row())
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