#!/usr/bin/env python3

import threading
import time

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from ament_index_python.packages import get_package_share_directory


# -------------------------------------------------
# HTTP SERVER
# -------------------------------------------------

class CameraHTTPHandler(BaseHTTPRequestHandler):

    node = None
    webpage = None

    def do_GET(self):

        if self.path != "/":
            self.send_error(404)
            return

        html = self.webpage.read_bytes()

        self.send_response(200)
        self.send_header("Content-Type", "text/html")
        self.send_header("Content-Length", str(len(html)))
        self.end_headers()

        self.wfile.write(html)

    def do_POST(self):

        if self.path != "/frame":
            self.send_error(404)
            return

        try:

            content_length = int(
                self.headers.get("Content-Length", 0)
            )

            if content_length <= 0 or content_length > 5_000_000:
                self.send_error(400, "Invalid frame size")
                return

            data = self.rfile.read(content_length)

            frame = cv2.imdecode(
                np.frombuffer(data, dtype=np.uint8),
                cv2.IMREAD_COLOR
            )

            if frame is None:
                self.send_error(400, "Invalid JPEG")
                return

            self.node.update_frame(frame)

            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"OK")

        except Exception as e:

            self.send_error(500, str(e))

    def log_message(self, format, *args):
        pass


# -------------------------------------------------
# ROS 2 NODE
# -------------------------------------------------

class CameraBridge(Node):

    def __init__(self):

        super().__init__("camera_bridge")
        self.declare_parameter("port", 8082)
        self.port = int(self.get_parameter("port").value)

        self.bridge = CvBridge()

        self.frame_lock = threading.Lock()

        self.latest_frame = None
        self.frame_timestamp = None

        self.last_published_timestamp = None

        self.publisher = self.create_publisher(
            Image,
            "/camera/image_raw",
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.01,
            self.publish_frame
        )

        # Webpage location
        package_dir = Path(
        get_package_share_directory("camera_bridge")
        )

        webpage = package_dir / "web" / "index.html"

        CameraHTTPHandler.node = self
        CameraHTTPHandler.webpage = webpage

        self.http_server = ThreadingHTTPServer(
            ("0.0.0.0", self.port),
            CameraHTTPHandler
        )

        self.http_thread = threading.Thread(
            target=self.http_server.serve_forever,
            daemon=True
        )

        self.http_thread.start()

        self.get_logger().info(
            f"Camera HTTP server running on port {self.port}"
        )

        self.get_logger().info(
            f"Open http://localhost:{self.port} to start camera"
        )

        self.get_logger().info(
            "Publishing images on /camera/image_raw"
        )

    def update_frame(self, frame):

        with self.frame_lock:

            self.latest_frame = frame
            self.frame_timestamp = time.perf_counter()

    def publish_frame(self):

        with self.frame_lock:

            if self.latest_frame is None:
                return

            if self.frame_timestamp == self.last_published_timestamp:
                return

            frame = self.latest_frame.copy()

            timestamp = self.frame_timestamp

            self.last_published_timestamp = timestamp

        try:

            msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding="bgr8"
            )

            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "camera_link"

            self.publisher.publish(msg)

        except Exception as e:

            self.get_logger().error(
                f"Image publishing failed: {e}"
            )

    def destroy_node(self):

        self.http_server.shutdown()
        self.http_server.server_close()

        self.http_thread.join(timeout=2)

        super().destroy_node()


# -------------------------------------------------
# MAIN
# -------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = CameraBridge()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()