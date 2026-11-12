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


PANEL_W, PANEL_H = 640, 360   # each camera is shown at this size


class SwarmCameraMonitor(Node):
    def __init__(self):
        super().__init__('swarm_camera_monitor')
        # Keep these in sync with the cameras in swarm_four.sdf (same defaults as aruco_localizer.py).
        self.declare_parameter('image_topics', ['/overhead_camera/image', '/overhead_camera_2/image'])
        self.declare_parameter('camera_positions', [0.0, -0.25, 3.048, 0.0, 0.25, 3.048])
        self.declare_parameter('num_drones', 4)
        topics = list(self.get_parameter('image_topics').value)
        positions = [float(v) for v in self.get_parameter('camera_positions').value]
        if len(positions) != 3 * len(topics):
            raise ValueError('camera_positions needs 3 numbers (x y z) per entry in image_topics')
        self.num_drones = int(self.get_parameter('num_drones').value)
        if not 1 <= self.num_drones <= 50:
            raise ValueError('num_drones must be between 1 and 50')
        self.num_cameras = len(topics)
        # Image right = world -Y, so the camera with the larger world Y is drawn on the left.
        self.order = sorted(range(self.num_cameras), key=lambda i: -positions[3 * i + 1])
        self.frames = {}          # camera index -> (annotated preview, {marker_id: (x, y, d2)})
        self.image_lock = threading.Lock()
        self.latest_png = None
        self.latest_status = 'Waiting for camera images…'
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
        for idx, topic in enumerate(topics):
            self.create_subscription(Image, topic, lambda m, i=idx: self.image_callback(m, i), 1)
            self.get_logger().info(f'Camera {idx + 1}: monitor listening on {topic}')

    def image_callback(self, msg, idx=0):
        channels = 3 if msg.encoding.lower() in ('rgb8', 'bgr8') else 4 if msg.encoding.lower() in ('rgba8', 'bgra8') else 0
        row_bytes = msg.width * channels
        if channels == 0 or msg.height == 0 or msg.step < row_bytes or len(msg.data) < msg.height * msg.step:
            with self.image_lock:
                self.latest_status = f'Camera {idx + 1}: unsupported image format: {msg.encoding}'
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
        scale = PANEL_W / float(msg.width)
        centers = {}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                marker_id = int(marker_id)
                if 0 <= marker_id < self.num_drones:
                    cx, cy = marker_corners.reshape(4, 2).mean(axis=0)
                    cv2.circle(bgr, (int(cx), int(cy)), 6, (0, 255, 255), -1)
                    cv2.putText(bgr, f'X3_{marker_id + 1}', (int(cx) + 8, int(cy) - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.65 / scale * 0.5, (0, 255, 255), 2, cv2.LINE_AA)
                    d2 = ((cx - msg.width / 2.0) / (msg.width / 2.0)) ** 2 + ((cy - msg.height / 2.0) / (msg.height / 2.0)) ** 2
                    centers[marker_id] = (cx * scale, cy * scale, d2)
        preview = cv2.resize(bgr, (PANEL_W, PANEL_H), interpolation=cv2.INTER_AREA)
        with self.image_lock:
            self.frames[idx] = (preview, centers)
            self._compose_locked()

    def _compose_locked(self):
        """Stitch the camera previews left-to-right in world-Y order and draw the swarm line across them."""
        panels, best = [], {}
        for slot, idx in enumerate(self.order):
            frame = self.frames.get(idx)
            if frame is None:
                panel = np.full((PANEL_H, PANEL_W, 3), 30, dtype=np.uint8)
                cv2.putText(panel, f'camera {idx + 1}: waiting for image', (20, PANEL_H // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2, cv2.LINE_AA)
            else:
                panel = frame[0].copy()
                for marker_id, (x, y, d2) in frame[1].items():
                    # Union of detected drones across cameras (for the status line).
                    if marker_id not in best or d2 < best[marker_id][0]:
                        best[marker_id] = (d2, x + slot * PANEL_W, y)
                # Swarm line drawn inside every camera panel from the markers that camera sees.
                pts = [(int(x), int(y)) for _, (x, y, _) in sorted(frame[1].items())]
                if len(pts) >= 2:
                    cv2.polylines(panel, [np.array(pts, dtype=np.int32)], False, (255, 80, 0), 3, cv2.LINE_AA)
                    cv2.putText(panel, 'VIRTUAL SWARM LINE', (12, PANEL_H - 15), cv2.FONT_HERSHEY_SIMPLEX,
                                0.7, (255, 80, 0), 2, cv2.LINE_AA)
            cv2.putText(panel, f'camera {idx + 1}', (12, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.8, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.rectangle(panel, (0, 0), (PANEL_W - 1, PANEL_H - 1), (90, 90, 90), 1)
            panels.append(panel)
        canvas = np.hstack(panels)
        status = f'{self.num_cameras} cameras | markers {len(best)}/{self.num_drones}: '
        status += ', '.join(f'X3_{i + 1}' for i in sorted(best)) if best else 'none detected'
        ok, png = cv2.imencode('.png', canvas)
        if ok:
            self.latest_png = base64.b64encode(png.tobytes()).decode('ascii')
            self.latest_status = status


class MonitorWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title('DronaAv Swarm Camera Monitor')
        self.root.geometry(f'{max(1000, PANEL_W * node.num_cameras + 40)}x{PANEL_H + 200}')
        self.root.minsize(720, 480)
        self.photo = None

        header = tk.Frame(self.root, padx=12, pady=10)
        header.pack(fill='x')
        tk.Label(header, text='Overhead cameras · ArUco tracking', font=('TkDefaultFont', 14, 'bold')).pack(side='left')
        tk.Button(header, text='Reset simulation', command=self.reset_simulation,
                  padx=12, pady=6).pack(side='right')

        self.image_label = tk.Label(self.root, bg='#16191d', fg='white', text='Waiting for camera image…')
        self.image_label.pack(fill='both', expand=True, padx=12, pady=(0, 8))
        self.status_label = tk.Label(self.root, text='Waiting for camera images…', anchor='w', padx=12)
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
