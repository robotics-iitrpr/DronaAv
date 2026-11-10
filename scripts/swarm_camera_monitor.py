#!/usr/bin/env python3
"""Tk camera monitor with marker-line overlay and Gazebo reset control."""
import base64
import subprocess
import threading
import tkinter as tk
from tkinter import messagebox

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class SwarmCameraMonitor(Node):
    def __init__(self):
        super().__init__('swarm_camera_monitor')
        self.declare_parameter('image_topic', '/overhead_camera/image')
        self.declare_parameter('num_drones', 4)
        image_topic = self.get_parameter('image_topic').value
        self.num_drones = int(self.get_parameter('num_drones').value)
        if not 1 <= self.num_drones <= 50:
            raise ValueError('num_drones must be between 1 and 50')
        self.image_lock = threading.Lock()
        self.latest_png = None
        self.latest_status = 'Waiting for camera image…'
        self.reset_pub = self.create_publisher(Bool, '/swarm/reset', 10)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params = cv2.aruco.DetectorParameters()
        params.adaptiveThreshWinSizeMin = 3
        params.adaptiveThreshWinSizeMax = 31
        params.adaptiveThreshWinSizeStep = 4
        params.minMarkerPerimeterRate = 0.015
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)
        self.create_subscription(Image, image_topic, self.image_callback, 1)
        self.get_logger().info(f'Camera monitor listening on {image_topic}')

    def image_callback(self, msg):
        channels = 3 if msg.encoding.lower() in ('rgb8', 'bgr8') else 4 if msg.encoding.lower() in ('rgba8', 'bgra8') else 0
        row_bytes = msg.width * channels
        if channels == 0 or msg.height == 0 or msg.step < row_bytes or len(msg.data) < msg.height * msg.step:
            with self.image_lock:
                self.latest_status = f'Unsupported image format: {msg.encoding}'
            return

        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = rows[:, :row_bytes].reshape(msg.height, msg.width, channels)
        encoding = msg.encoding.lower()
        if encoding == 'rgb8':
            bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif encoding == 'rgba8':
            bgr = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        elif encoding == 'bgra8':
            bgr = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        else:
            bgr = image.copy()

        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        centers = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                marker_id = int(marker_id)
                if 0 <= marker_id < self.num_drones:
                    center = np.rint(marker_corners.reshape(4, 2).mean(axis=0)).astype(int)
                    centers[marker_id] = tuple(center)
                    cv2.circle(bgr, centers[marker_id], 6, (0, 255, 255), -1)
                    cv2.putText(bgr, f'X3_{marker_id + 1}', (center[0] + 8, center[1] - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)

        ordered = [centers[i] for i in sorted(centers)]
        if len(ordered) >= 2:
            cv2.polylines(bgr, [np.array(ordered, dtype=np.int32)], False, (255, 80, 0), 3, cv2.LINE_AA)
            cv2.putText(bgr, 'VIRTUAL SWARM LINE', (20, 35), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (255, 80, 0), 2, cv2.LINE_AA)

        status = f'Camera {msg.width}x{msg.height} | markers {len(centers)}/{self.num_drones}: '
        status += ', '.join(f'X3_{i + 1}' for i in sorted(centers)) if centers else 'none detected'
        preview = cv2.resize(bgr, (960, 540), interpolation=cv2.INTER_AREA)
        ok, png = cv2.imencode('.png', preview)
        if ok:
            with self.image_lock:
                self.latest_png = base64.b64encode(png.tobytes()).decode('ascii')
                self.latest_status = status


class MonitorWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title('DronaAv Swarm Camera Monitor')
        self.root.geometry('1000x650')
        self.root.minsize(720, 480)
        self.photo = None

        header = tk.Frame(self.root, padx=12, pady=10)
        header.pack(fill='x')
        tk.Label(header, text='Overhead camera · ArUco tracking', font=('TkDefaultFont', 14, 'bold')).pack(side='left')
        tk.Button(header, text='Reset simulation', command=self.reset_simulation,
                  padx=12, pady=6).pack(side='right')

        self.image_label = tk.Label(self.root, bg='#16191d', fg='white', text='Waiting for camera image…')
        self.image_label.pack(fill='both', expand=True, padx=12, pady=(0, 8))
        self.status_label = tk.Label(self.root, text='Waiting for camera image…', anchor='w', padx=12)
        self.status_label.pack(fill='x', pady=(0, 10))
        self.root.protocol('WM_DELETE_WINDOW', self.root.destroy)
        self.root.after(40, self.refresh)

    def refresh(self):
        with self.node.image_lock:
            png = self.node.latest_png
            status = self.node.latest_status
        self.status_label.config(text=status)
        if png:
            self.photo = tk.PhotoImage(data=png, format='png')
            self.image_label.config(image=self.photo, text='')
        self.root.after(40, self.refresh)

    def reset_simulation(self):
        if not messagebox.askyesno('Reset simulation',
                                   'Reset the Gazebo world and restart the swarm mission?'):
            return
        self.status_label.config(text='Resetting Gazebo world…')
        threading.Thread(target=self._do_reset, daemon=True).start()

    def _do_reset(self):
        try:
            result = subprocess.run(
                ['gz', 'service', '-s', '/world/swarm_four/control',
                 '--reqtype', 'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '3000', '--req', 'reset: {all: true}'],
                capture_output=True, text=True, timeout=5, check=False,
            )
            if result.returncode != 0 or 'true' not in result.stdout.lower():
                detail = (result.stderr or result.stdout).strip()[-300:]
                raise RuntimeError(detail or f'gz service exited with {result.returncode}')
            self.node.reset_pub.publish(Bool(data=True))
            message = 'Simulation and swarm mission reset.'
        except Exception as exc:
            message = f'Reset failed: {exc}'
        self.root.after(0, lambda: self.status_label.config(text=message))

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = SwarmCameraMonitor()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        MonitorWindow(node).run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
