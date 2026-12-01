"""Tkinter PID tuning window backed by the running ROS 2 controller."""

import math
import queue
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter

from .pid_config import DEFAULT_GAINS, load_gains, save_gains


class PidTunerGui(Node):
    def __init__(self):
        super().__init__('pid_tuner_gui')
        self.declare_parameter('drone_id', 1)
        self.declare_parameter('controller_node_name', '/pluto_trajectory_controller_d1')
        self.declare_parameter('config_path', '')
        drone_id = int(self.get_parameter('drone_id').value)
        controller_name = str(self.get_parameter('controller_node_name').value)
        self.config_path = str(self.get_parameter('config_path').value)
        if not self.config_path:
            from .pid_config import ensure_config
            self.config_path = ensure_config()

        self.client = self.create_client(
            SetParameters,
            controller_name + '/set_parameters',
        )
        self.result_queue = queue.Queue()
        self.root = tk.Tk()
        self.root.title(f'Pluto PID Tuner — Drone {drone_id}')
        self.root.resizable(False, False)
        self.entries = {}
        self._build_window()
        self.root.after(100, self._poll_results)
        self.root.protocol('WM_DELETE_WINDOW', self._close_window)

    def _build_window(self):
        outer = ttk.Frame(self.root, padding=14)
        outer.grid(row=0, column=0, sticky='nsew')
        ttk.Label(outer, text='Cascaded PID gains', font=('', 13, 'bold')).grid(
            row=0, column=0, columnspan=4, sticky='w', pady=(0, 4)
        )
        ttk.Label(
            outer,
            text='Edit X, Y, Z values. Apply updates this flight and saves them for future launches.',
        ).grid(row=1, column=0, columnspan=4, sticky='w', pady=(0, 10))

        headers = ('Gain', 'X', 'Y', 'Z')
        for column, label in enumerate(headers):
            ttk.Label(outer, text=label).grid(row=2, column=column, padx=5, pady=3)

        self.gains = load_gains(self.config_path)
        rows = (
            ('kp_pos', 'Position P'),
            ('ki_pos', 'Position I'),
            ('kp_vel', 'Velocity P'),
            ('ki_vel', 'Velocity I'),
            ('kd_vel', 'Velocity D'),
        )
        for row, (name, label) in enumerate(rows, start=3):
            ttk.Label(outer, text=label).grid(row=row, column=0, sticky='w', padx=5, pady=3)
            self.entries[name] = []
            for axis, value in enumerate(self.gains.get(name, DEFAULT_GAINS[name])):
                entry = ttk.Entry(outer, width=11)
                entry.insert(0, f'{float(value):g}')
                entry.grid(row=row, column=axis + 1, padx=5, pady=3)
                self.entries[name].append(entry)

        self.status = tk.StringVar(value='Waiting for controller…')
        ttk.Label(outer, textvariable=self.status).grid(
            row=8, column=0, columnspan=3, sticky='w', pady=(10, 0)
        )
        self.apply_button = ttk.Button(outer, text='Apply and save', command=self._apply)
        self.apply_button.grid(row=8, column=3, sticky='e', padx=5, pady=(10, 0))

    def _read_entries(self):
        gains = {}
        for name, fields in self.entries.items():
            values = [float(field.get()) for field in fields]
            if len(values) != 3 or not all(math.isfinite(value) for value in values):
                raise ValueError(f'{name} needs three finite numbers (X, Y, Z).')
            gains[name] = values
        return gains

    def _apply(self):
        try:
            gains = self._read_entries()
        except ValueError as error:
            messagebox.showerror('Invalid PID values', str(error), parent=self.root)
            return
        if not self.client.service_is_ready():
            self.status.set('Controller parameter service is not ready; retry shortly.')
            return

        self.apply_button.state(['disabled'])
        self.status.set('Applying gains…')
        request = [Parameter(name, Parameter.Type.DOUBLE_ARRAY, values) for name, values in gains.items()]
        future = self.client.set_parameters(request)
        future.add_done_callback(lambda completed: self.result_queue.put((completed, gains)))

    def _poll_results(self):
        handled_result = False
        try:
            future, gains = self.result_queue.get_nowait()
            handled_result = True
            results = future.result()
            failure = next((result.reason for result in results if not result.successful), None)
            if failure:
                self.status.set(f'Controller rejected gains: {failure}')
            else:
                save_gains(gains, self.config_path)
                self.status.set(f'Applied and saved: {self.config_path}')
        except queue.Empty:
            pass
        except Exception as error:  # Report ROS service and filesystem errors in the window.
            self.status.set(f'Could not save/apply gains: {error}')
        finally:
            if handled_result:
                self.apply_button.state(['!disabled'])
            self.root.after(100, self._poll_results)

    def _close_window(self):
        self.root.destroy()
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PidTunerGui()
    executor_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    executor_thread.start()
    try:
        node.root.mainloop()
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        node.destroy_node()
        executor_thread.join(timeout=1.0)
