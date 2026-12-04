#!/usr/bin/env python3
"""
Publish a USB camera feed as a ROS 2 Image topic so the ground_control
MJPEG video server can discover and stream it.

Usage:
    cd /home/speedybyte/DronaAv
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 scripts/usb_camera_publisher.py
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class USBCameraPublisher(Node):
    def __init__(self):
        super().__init__('usb_camera_publisher')

        # Camera device index (0 = /dev/video0)
        device_index = 0
        self.cap = cv2.VideoCapture(device_index)

        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open camera device {device_index}')
            raise RuntimeError(f'Camera device {device_index} not available')

        # Request a reasonable resolution (C270 supports 640x480)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, 30)

        # Publisher on a topic the video server will discover
        self.pub = self.create_publisher(Image, '/camera/image_raw', 10)

        # Timer: publish at ~30 Hz
        self.timer = self.create_timer(1.0 / 30.0, self.timer_callback)

        self.get_logger().info(
            f'USB camera publisher started on /camera/image_raw (device {device_index})'
        )

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame from camera', throttle_duration_sec=2.0)
            return

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.height = frame.shape[0]
        msg.width = frame.shape[1]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = frame.shape[1] * 3
        msg.data = frame.tobytes()

        self.pub.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = USBCameraPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
