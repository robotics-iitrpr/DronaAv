#!/usr/bin/env python3
"""Live PID tuner GUI for pluto_trajectory_controller.

Started automatically by test_logger.launch.py. Talks to the running controller
node (pluto_trajectory_controller_d<drone_id>) through the standard ROS 2
parameter services, so changes apply to the controller immediately.

Buttons:
  Apply all          send every gain now (also used when "Live apply" is off)
  Reload from drone  re-read the gains the controller is currently using
  Save as startup    write ~/.pluto_pid/gains_d<N>.json; the controller loads it on its next start
  Clear startup      delete that file (controller falls back to the defaults in the code)
"""

import json
import queue
import signal
import threading
import tkinter as tk
from pathlib import Path
from tkinter import ttk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterType, ParameterValue, Parameter as ParamMsg
from rcl_interfaces.srv import GetParameters, SetParameters

# (parameter name, title, slider max)
GROUPS = [
    ('kp_pos', 'Position  Kp  (outer loop)', 5.0),
    ('ki_pos', 'Position  Ki  (outer loop)', 1.0),
    ('kp_vel', 'Velocity  Kp  (inner loop)', 10.0),
    ('ki_vel', 'Velocity  Ki  (inner loop)', 2.0),
    ('kd_vel', 'Velocity  Kd  (inner loop)', 1.0),
]
AXES = ('X', 'Y', 'Z')
SEND_DELAY_MS = 150  # debounce while dragging a slider


class TunerNode(Node):
    def __init__(self):
        super().__init__('pid_tuner_gui')
        self.declare_parameter('drone_id', 1)
        self.drone_id = int(self.get_parameter('drone_id').value)
        self.target = f'pluto_trajectory_controller_d{self.drone_id}'
        self.get_cli = self.create_client(GetParameters, f'/{self.target}/get_parameters')
        self.set_cli = self.create_client(SetParameters, f'/{self.target}/set_parameters')
        self.events = queue.Queue()  # worker thread -> Tk thread
        self.stop_requested = False  # set by Ctrl+C / SIGTERM from the launch system

    def ready(self) -> bool:
        return self.get_cli.service_is_ready() and self.set_cli.service_is_ready()

    def fetch(self):
        req = GetParameters.Request()
        req.names = [g[0] for g in GROUPS]
        fut = self.get_cli.call_async(req)
        fut.add_done_callback(lambda f: self.events.put(('fetched', f.result())))

    def send(self, name, values):
        p = ParamMsg()
        p.name = name
        p.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY,
            double_array_value=[float(v) for v in values],
        )
        req = SetParameters.Request()
        req.parameters = [p]
        fut = self.set_cli.call_async(req)
        fut.add_done_callback(lambda f: self.events.put(('set', name, values, f.result())))


class App:
    def __init__(self, root: tk.Tk, node: TunerNode):
        self.root, self.node = root, node
        self.connected = False
        self.suppress = False
        self.pending = {}
        self.vars = {}
        root.title(f'Pluto PID tuner - drone {node.drone_id}')

        top = ttk.Frame(root, padding=8)
        top.pack(fill='both', expand=True)

        self.status = tk.StringVar(value=f'Waiting for {node.target} ...')
        ttk.Label(top, textvariable=self.status, font=('TkDefaultFont', 10, 'bold')).pack(anchor='w')

        opts = ttk.Frame(top)
        opts.pack(anchor='w', pady=(4, 6))
        self.live = tk.BooleanVar(value=True)
        self.link_xy = tk.BooleanVar(value=True)
        ttk.Checkbutton(opts, text='Live apply', variable=self.live).pack(side='left', padx=(0, 12))
        ttk.Checkbutton(opts, text='Link X and Y', variable=self.link_xy).pack(side='left')

        for name, title, vmax in GROUPS:
            box = ttk.LabelFrame(top, text=title, padding=4)
            box.pack(fill='x', pady=3)
            box.columnconfigure(1, weight=1)
            for i, axis in enumerate(AXES):
                var = tk.DoubleVar(value=0.0)
                self.vars[(name, i)] = var
                ttk.Label(box, text=axis, width=2).grid(row=i, column=0)
                ttk.Scale(box, from_=0.0, to=vmax, variable=var, length=320,
                          command=lambda _v, n=name, k=i: self._changed(n, k)
                          ).grid(row=i, column=1, sticky='ew', padx=6)
                sp = ttk.Spinbox(box, from_=0.0, to=vmax, increment=0.01, width=7,
                                 textvariable=var, format='%.3f',
                                 command=lambda n=name, k=i: self._changed(n, k))
                sp.grid(row=i, column=2)
                sp.bind('<Return>', lambda _e, n=name, k=i: self._changed(n, k))
                sp.bind('<FocusOut>', lambda _e, n=name, k=i: self._changed(n, k))

        btns = ttk.Frame(top)
        btns.pack(fill='x', pady=(8, 0))
        for text, cmd in [('Apply all', self.apply_all),
                          ('Reload from drone', self.reload),
                          ('Save as startup', self.save_startup),
                          ('Clear startup', self.clear_startup)]:
            ttk.Button(btns, text=text, command=cmd).pack(side='left', padx=2)

        self._poll()

    # ---- helpers -------------------------------------------------------
    def _group_values(self, name):
        vals = []
        for i in range(3):
            try:
                v = float(self.vars[(name, i)].get())
            except (tk.TclError, ValueError):
                return None  # half-typed number
            vals.append(max(0.0, round(v, 3)))
        return vals

    def _startup_path(self) -> Path:
        return Path.home() / '.pluto_pid' / f'gains_d{self.node.drone_id}.json'

    # ---- user actions ---------------------------------------------------
    def _changed(self, name, i):
        if self.suppress:
            return
        if self.link_xy.get() and i in (0, 1):
            other = self.vars[(name, 1 - i)]
            self.suppress = True
            try:
                other.set(self.vars[(name, i)].get())
            finally:
                self.suppress = False
        if not self.live.get():
            self.status.set('Unsent changes - press "Apply all"')
            return
        if name in self.pending:
            self.root.after_cancel(self.pending[name])
        self.pending[name] = self.root.after(SEND_DELAY_MS, lambda n=name: self._send_group(n))

    def _send_group(self, name):
        self.pending.pop(name, None)
        if not self.connected:
            self.status.set('Not connected to controller - change not sent')
            return
        vals = self._group_values(name)
        if vals is not None:
            self.node.send(name, vals)

    def apply_all(self):
        for name, _t, _m in GROUPS:
            self._send_group(name)

    def reload(self):
        if self.node.ready():
            self.node.fetch()
        else:
            self.status.set(f'Waiting for {self.node.target} ...')

    def save_startup(self):
        data = {}
        for name, _t, _m in GROUPS:
            vals = self._group_values(name)
            if vals is None:
                self.status.set('Fix the invalid number first')
                return
            data[name] = vals
        path = self._startup_path()
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data, indent=2))
        self.status.set(f'Saved startup gains -> {path} (used on next controller start)')

    def clear_startup(self):
        path = self._startup_path()
        if path.is_file():
            path.unlink()
            self.status.set('Startup file removed - controller will use code defaults next start')
        else:
            self.status.set('No startup file to remove')

    # ---- ROS events -> Tk ---------------------------------------------------
    def _set_from_controller(self, values):
        self.suppress = True
        try:
            for (name, _t, _m), v in zip(GROUPS, values):
                arr = list(v.double_array_value)
                for i in range(min(3, len(arr))):
                    self.vars[(name, i)].set(round(arr[i], 3))
        finally:
            self.suppress = False

    def _poll(self):
        if self.node.stop_requested or not rclpy.ok():
            self.root.destroy()
            return
        if not self.connected and self.node.ready():
            self.connected = True
            self.node.fetch()
        elif self.connected and not self.node.ready():
            self.connected = False
            self.status.set(f'Lost {self.node.target} - waiting ...')

        try:
            while True:
                ev = self.node.events.get_nowait()
                if ev[0] == 'fetched' and ev[1] is not None:
                    self._set_from_controller(ev[1].values)
                    self.status.set(f'Connected to {self.node.target} - changes apply live')
                elif ev[0] == 'set':
                    _kind, name, vals, resp = ev
                    res = resp.results[0] if resp and resp.results else None
                    if res is not None and res.successful:
                        self.status.set(f'Applied {name} = {vals}')
                    else:
                        reason = res.reason if res is not None else 'no response'
                        self.status.set(f'REJECTED {name}: {reason}')
        except queue.Empty:
            pass
        self.root.after(50, self._poll)


def _spin(node):
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = TunerNode()

    # Ctrl+C / SIGTERM from `ros2 launch`: just flag it; the Tk poll loop closes the window.
    def _on_signal(_signum, _frame):
        node.stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    threading.Thread(target=_spin, args=(node,), daemon=True).start()
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        node.get_logger().error(f'Cannot open GUI window (no display?): {exc}')
        node.destroy_node()
        rclpy.shutdown()
        return
    root.protocol('WM_DELETE_WINDOW', root.destroy)
    App(root, node)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()