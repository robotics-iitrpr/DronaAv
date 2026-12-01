#!/usr/bin/env python3
import base64
import math
import threading
import time
import tkinter as tk

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image


PREVIEW_WIDTH = 960
PREVIEW_HEIGHT = 540
IMAGE_TOPIC = "/overhead_camera/image"
ODOM_TOPIC = "/x500_0/vision/odom"
MARKER_ID = 0


class CameraMonitor(Node):
    def __init__(self):
        super().__init__("camera_monitor")
        self.frame_lock = threading.Lock()
        self.latest_png = None
        self.marker_status = "Waiting for camera image..."
        self.pose_status = "Waiting for ArUco localization..."
        self.pose_received_at = None

        aruco = cv2.aruco
        if not hasattr(aruco, "ArucoDetector"):
            raise RuntimeError(
                f"OpenCV {cv2.__version__} lacks ArucoDetector; install "
                "OpenCV 4.7 or newer with the ArUco module."
            )
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        detector_parameters = aruco.DetectorParameters()
        detector_parameters.minMarkerPerimeterRate = 0.01
        detector_parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.detector = aruco.ArucoDetector(self.dictionary, detector_parameters)

        self.create_subscription(Image, IMAGE_TOPIC, self.image_callback, 1)
        self.create_subscription(Odometry, ODOM_TOPIC, self.odom_callback, 10)
        self.get_logger().info(f"Showing {IMAGE_TOPIC} with pose from {ODOM_TOPIC}")

    def image_callback(self, msg):
        if (
            msg.encoding.lower() not in ("rgb8", "bgr8")
            or msg.height == 0
            or msg.width == 0
            or msg.step < msg.width * 3
            or len(msg.data) < msg.height * msg.step
        ):
            with self.frame_lock:
                self.marker_status = f"Unsupported image format: {msg.encoding}"
            return

        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        else:
            image = image.copy()

        corners, ids, _ = self.detector.detectMarkers(
            cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        )
        marker_detected = ids is not None and MARKER_ID in ids.flatten()
        if marker_detected:
            marker_index = int(np.flatnonzero(ids.flatten() == MARKER_ID)[0])
            marker_corners = corners[marker_index]
            cv2.aruco.drawDetectedMarkers(
                image, [marker_corners], np.array([[MARKER_ID]], dtype=np.int32)
            )
            center = marker_corners.reshape(4, 2).mean(axis=0).astype(int)
            cv2.putText(
                image,
                "ArUco ID 0",
                (int(center[0]) + 10, int(center[1]) - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

        preview = cv2.resize(
            image,
            (PREVIEW_WIDTH, PREVIEW_HEIGHT),
            interpolation=cv2.INTER_AREA,
        )
        ok, png = cv2.imencode(".png", preview)
        if not ok:
            self.get_logger().warning("Could not encode camera preview")
            return

        with self.frame_lock:
            self.latest_png = base64.b64encode(png.tobytes()).decode("ascii")
            self.marker_status = (
                "ArUco marker 0 detected"
                if marker_detected
                else "ArUco marker 0 not detected"
            )

    def odom_callback(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0
            - 2.0
            * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        with self.frame_lock:
            self.pose_status = (
                f"World pose: x={position.x:.3f} m, y={position.y:.3f} m, "
                f"z={position.z:.3f} m, yaw={math.degrees(yaw):.1f} deg"
            )
            self.pose_received_at = time.monotonic()


class MonitorWindow:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title("PX4 ArUco Localization")
        self.root.geometry("1000x680")
        self.root.minsize(720, 480)
        self.photo = None

        tk.Label(
            self.root,
            text="Overhead camera | PX4 X500 localization",
            font=("TkDefaultFont", 14, "bold"),
            padx=12,
            pady=10,
        ).pack(fill="x")
        self.image_label = tk.Label(
            self.root,
            bg="#16191d",
            fg="white",
            text="Waiting for camera image...",
        )
        self.image_label.pack(fill="both", expand=True, padx=12, pady=(0, 8))
        self.marker_label = tk.Label(self.root, anchor="w", padx=12)
        self.marker_label.pack(fill="x")
        self.pose_label = tk.Label(self.root, anchor="w", padx=12, pady=8)
        self.pose_label.pack(fill="x")
        self.root.protocol("WM_DELETE_WINDOW", self.root.destroy)
        self.root.after(40, self.refresh)

    def refresh(self):
        with self.node.frame_lock:
            png = self.node.latest_png
            marker_status = self.node.marker_status
            pose_status = self.node.pose_status
            pose_received_at = self.node.pose_received_at

        if pose_received_at is not None and time.monotonic() - pose_received_at > 1.0:
            pose_status += " (stale)"
        self.marker_label.config(text=marker_status)
        self.pose_label.config(text=pose_status)
        if png is not None:
            self.photo = tk.PhotoImage(data=png, format="png")
            self.image_label.config(image=self.photo, text="")
        self.root.after(40, self.refresh)

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = CameraMonitor()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        MonitorWindow(node).run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
