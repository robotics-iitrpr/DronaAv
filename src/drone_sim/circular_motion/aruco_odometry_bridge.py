#!/usr/bin/env python3
"""
Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Localization Bridge
Converts OpenCV ArUco detections into ROS 2 Odometry & PoseStamped topics.
"""

import math
import cv2
import cv2.aruco as aruco
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Odometry


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (rad) to geometry_msgs Quaternion."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class ArucoOdometryBridge(Node):
    def __init__(self):
        super().__init__('aruco_odometry_bridge')

        # Parameters
        self.declare_parameter('use_mock', True)          # Set False for live camera
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('pixels_per_meter', 200.0) # Calibrated scale factor

        self.use_mock = self.get_parameter('use_mock').get_parameter_value().bool_value
        self.pixels_per_meter = self.get_parameter('pixels_per_meter').get_parameter_value().double_value
        rate = self.get_parameter('publish_rate_hz').get_parameter_value().double_value

        # Mapping: ArUco Marker ID -> Drone Namespace in swarm controller
        self.drone_map = {
            0: 'X3_1',
            1: 'X3_2',
            2: 'X3_3',
            3: 'X3_4'
        }

        # Initialize Dual Publishers for each drone
        self.odom_publishers = {}
        self.pose_publishers = {}

        for marker_id, drone_name in self.drone_map.items():
            self.odom_publishers[drone_name] = self.create_publisher(
                Odometry,
                f'/{drone_name}/odometry',
                10
            )
            self.pose_publishers[drone_name] = self.create_publisher(
                PoseStamped,
                f'/{drone_name}/pose',
                10
            )

        # OpenCV Tracker Initialization with backward compatibility
        if hasattr(aruco, 'getPredefinedDictionary'):
            self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        else:
            self.aruco_dict = aruco.Dictionary_get(aruco.DICT_4X4_50)

        if hasattr(aruco, 'DetectorParameters'):
            self.parameters = aruco.DetectorParameters()
        else:
            self.parameters = aruco.DetectorParameters_create()

        # Handle OpenCV >= 4.7 vs OpenCV < 4.7
        if hasattr(aruco, 'ArucoDetector'):
            self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)
        else:
            self.detector = None

        if not self.use_mock:
            cam_idx = self.get_parameter('camera_index').get_parameter_value().integer_value
            self.cap = cv2.VideoCapture(cam_idx)
            if not self.cap.isOpened():
                self.get_logger().error(f"Cannot open camera index {cam_idx}. Switching to mock mode.")
                self.use_mock = True
        else:
            self.cap = None
            self.get_logger().info("Running in MOCK ODOMETRY MODE (publishing synthetic ground positions).")

        self.timer = self.create_timer(1.0 / rate, self.update_and_publish)
        self.get_logger().info("ArucoOdometryBridge initialized and publishing.")

    def update_and_publish(self):
        current_time = self.get_clock().now().to_msg()

        if self.use_mock:
            self.publish_mock_data(current_time)
        else:
            self.process_camera_frame(current_time)

    def publish_mock_data(self, timestamp):
        """Publishes static ground takeoff coordinates spaced 1.0m apart."""
        mock_positions = {
            'X3_1': (-1.5, 0.0, 0.0),
            'X3_2': (-0.5, 0.0, 0.0),
            'X3_3': ( 0.5, 0.0, 0.0),
            'X3_4': ( 1.5, 0.0, 0.0),
        }

        for drone_name, (x, y, z) in mock_positions.items():
            self.emit_state(drone_name, timestamp, x, y, z, yaw=0.0)

    def process_camera_frame(self, timestamp):
        ret, frame = self.cap.read()
        if not ret:
            return

        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(frame)
        else:
            corners, ids, _ = aruco.detectMarkers(frame, self.aruco_dict, parameters=self.parameters)

        h, w, _ = frame.shape
        origin_x, origin_y = w // 2, h // 2

        detected_names = set()

        if ids is not None:
            ids_flat = ids.flatten()

            # Check if ground origin marker (ID 100) is in frame
            if 100 in ids_flat:
                idx_100 = np.where(ids_flat == 100)[0][0]
                pts_100 = corners[idx_100][0]
                origin_x = float(pts_100[:, 0].mean())
                origin_y = float(pts_100[:, 1].mean())

            for i, marker_id in enumerate(ids_flat):
                if marker_id in self.drone_map:
                    drone_name = self.drone_map[marker_id]
                    pts = corners[i][0]

                    # Center pixel relative to origin
                    cx = float(pts[:, 0].mean()) - origin_x
                    cy = float(pts[:, 1].mean()) - origin_y

                    # Metric coordinates (X right, Y forward)
                    metric_x = cx / self.pixels_per_meter
                    metric_y = -cy / self.pixels_per_meter
                    metric_z = 0.0

                    # Estimate planar yaw from top two marker corners
                    dx = pts[1, 0] - pts[0, 0]
                    dy = pts[1, 1] - pts[0, 1]
                    yaw = math.atan2(-dy, dx)

                    self.emit_state(drone_name, timestamp, metric_x, metric_y, metric_z, yaw)
                    detected_names.add(drone_name)

    def emit_state(self, drone_name: str, timestamp, x: float, y: float, z: float, yaw: float):
        q = euler_to_quaternion(0.0, 0.0, yaw)

        # 1. Publish Odometry
        odom_msg = Odometry()
        odom_msg.header.stamp = timestamp
        odom_msg.header.frame_id = 'world'
        odom_msg.child_frame_id = f'{drone_name}/base_link'

        odom_msg.pose.pose.position.x = float(x)
        odom_msg.pose.pose.position.y = float(y)
        odom_msg.pose.pose.position.z = float(z)
        odom_msg.pose.pose.orientation = q

        self.odom_publishers[drone_name].publish(odom_msg)

        # 2. Publish PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header.stamp = timestamp
        pose_msg.header.frame_id = 'world'
        pose_msg.pose = odom_msg.pose.pose

        self.pose_publishers[drone_name].publish(pose_msg)

    def destroy_node(self):
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoOdometryBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
