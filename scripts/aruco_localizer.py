#!/usr/bin/env python3
"""Estimate X3 poses from the fixed overhead Gazebo camera and ArUco markers.

The camera pose and intrinsics match swarm_four.sdf. The output topics are
/{X3_N}/vision/odom and contain only camera-derived measurements.
"""
import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image


class ArucoLocalizer(Node):
    IMAGE_WIDTH = 1280
    IMAGE_HEIGHT = 720
    HORIZONTAL_FOV = 1.3962634
    CAMERA_HEIGHT = 7.0
    MARKER_SIZE = 0.28  # black square; white quiet-zone is part of the 30 cm visual
    MARKER_TO_BASE_Z = 0.065
    # OpenCV optical axes (right, down, forward) to world axes for our camera pose.
    R_WORLD_OPTICAL = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    CAMERA_WORLD = np.array([0.0, 0.0, CAMERA_HEIGHT])
    # Marker cells are laid out directly in the base_link XY plane, so their
    # axes align with the drone axes. A quarter-turn here made yaw estimates
    # wrong and caused the controller to command motion in the wrong direction.
    R_DRONE_MARKER = np.eye(3, dtype=np.float64)

    def __init__(self):
        super().__init__('aruco_localizer')
        self.declare_parameter('image_topic', '/overhead_camera/image')
        self.declare_parameter('num_drones', 4)
        self.image_topic = self.get_parameter('image_topic').value
        num_drones = int(self.get_parameter('num_drones').value)
        if not 1 <= num_drones <= 50:
            raise ValueError('num_drones must be between 1 and 50')
        self.fx = self.IMAGE_WIDTH / (2.0 * math.tan(self.HORIZONTAL_FOV / 2.0))
        self.camera_matrix = np.array([
            [self.fx, 0.0, self.IMAGE_WIDTH / 2.0],
            [0.0, self.fx, self.IMAGE_HEIGHT / 2.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if not hasattr(cv2.aruco, 'ArucoDetector'):
            raise RuntimeError(
                f'OpenCV {cv2.__version__} lacks the stable ArucoDetector API. '
                'Install a newer opencv-contrib-python build (4.7 or later) for this Python.'
            )
        parameters = cv2.aruco.DetectorParameters()
        parameters.adaptiveThreshWinSizeMin = 3
        parameters.adaptiveThreshWinSizeMax = 31
        parameters.adaptiveThreshWinSizeStep = 4
        parameters.minMarkerPerimeterRate = 0.015
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 5
        parameters.cornerRefinementMaxIterations = 30
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, parameters)
        self.object_points = np.array([
            [-self.MARKER_SIZE / 2, self.MARKER_SIZE / 2, 0.0],
            [self.MARKER_SIZE / 2, self.MARKER_SIZE / 2, 0.0],
            [self.MARKER_SIZE / 2, -self.MARKER_SIZE / 2, 0.0],
            [-self.MARKER_SIZE / 2, -self.MARKER_SIZE / 2, 0.0],
        ], dtype=np.float64)
        self.pose_publishers = {
            marker_id: self.create_publisher(Odometry, f'/X3_{marker_id + 1}/vision/odom', 10)
            for marker_id in range(num_drones)
        }
        self.create_subscription(Image, self.image_topic, self.image_callback, 10)
        self.get_logger().info(f'Listening for ArUco markers on {self.image_topic}')

    def image_callback(self, msg):
        expected = msg.height * msg.width * 3
        if msg.height != self.IMAGE_HEIGHT or msg.width != self.IMAGE_WIDTH or len(msg.data) < expected:
            self.get_logger().warning('Ignoring image with unexpected dimensions/encoding', throttle_duration_sec=3.0)
            return
        image = np.frombuffer(msg.data, dtype=np.uint8, count=expected).reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        corners, ids, _ = self.detector.detectMarkers(image)
        if ids is None:
            self.get_logger().warning(
                'No ArUco markers detected in overhead image',
                throttle_duration_sec=5.0,
            )
            return
        detected_ids = [int(marker_id) for marker_id in ids.flatten()]
        self.get_logger().info(
            f'Detected ArUco marker IDs: {detected_ids}',
            throttle_duration_sec=3.0,
        )
        for marker_corners, marker_id in zip(corners, detected_ids):
            if marker_id not in self.pose_publishers:
                continue
            success, rvec, tvec = cv2.solvePnP(
                self.object_points, marker_corners.reshape(4, 2),
                self.camera_matrix, self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not success or not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
                self.get_logger().warning(
                    f'Rejecting invalid pose solution for marker {marker_id}',
                    throttle_duration_sec=2.0,
                )
                continue
            rotation_camera_marker, _ = cv2.Rodrigues(rvec)
            rotation_world_marker = self.R_WORLD_OPTICAL @ rotation_camera_marker
            rotation_world_drone = rotation_world_marker @ self.R_DRONE_MARKER.T
            marker_world = self.CAMERA_WORLD + self.R_WORLD_OPTICAL @ tvec.reshape(3)
            base_world = marker_world - rotation_world_drone @ np.array([0.0, 0.0, self.MARKER_TO_BASE_Z])
            yaw = math.atan2(rotation_world_drone[1, 0], rotation_world_drone[0, 0])
            if not np.all(np.isfinite(base_world)) or not math.isfinite(yaw):
                self.get_logger().warning(
                    f'Rejecting non-finite world pose for marker {marker_id}',
                    throttle_duration_sec=2.0,
                )
                continue

            odom = Odometry()
            odom.header.stamp = msg.header.stamp
            odom.header.frame_id = 'world'
            odom.child_frame_id = f'X3_{marker_id + 1}/base_link'
            odom.pose.pose.position.x = float(base_world[0])
            odom.pose.pose.position.y = float(base_world[1])
            odom.pose.pose.position.z = float(base_world[2])
            odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
            odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
            # Conservative fixed uncertainty; this is a simulation prototype.
            odom.pose.covariance[0] = odom.pose.covariance[7] = 0.01 ** 2
            odom.pose.covariance[14] = 0.03 ** 2
            odom.pose.covariance[35] = 0.10 ** 2
            self.pose_publishers[marker_id].publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
