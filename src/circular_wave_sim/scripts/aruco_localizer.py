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
    IMAGE_WIDTH = 1920   # defaults only; actual size is read from each image
    IMAGE_HEIGHT = 1080
    HORIZONTAL_FOV = 0.900    # must match <horizontal_fov> of overhead_camera in swarm_four.sdf
    CAMERA_HEIGHT = 3.048     # must match the overhead_camera <pose> z in swarm_four.sdf
    # Pluto 1.2 sized drone (16 cm): marker scaled by 0.16/0.47 from the X3 design.
    MARKER_SIZE = 0.035   # default only; overridden by the 'marker_size' parameter (must match swarm_world_generator.py)
    MARKER_TO_BASE_Z = 0.065 * 0.16 / 0.47   # marker height above base_link (~0.0221 m)
    # OpenCV optical axes (right, down, forward) to world axes for our camera pose.
    R_WORLD_OPTICAL = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    CAMERA_WORLD = np.array([0.0, 0.0, CAMERA_HEIGHT])
    # Marker cells are laid out directly in the base_link XY plane, so their
    # axes align with the drone axes. A quarter-turn here made yaw estimates
    # wrong and caused the controller to command motion in the wrong direction.
    R_DRONE_MARKER = np.eye(3, dtype=np.float64)

    def __init__(self):
        super().__init__('aruco_localizer')
        # Each camera looks straight down with the same orientation as in swarm_four.sdf
        # (pitch 90 deg, yaw 0); only its world position differs. Keep these in sync with the world.
        self.declare_parameter('image_topics', ['/overhead_camera/image', '/overhead_camera_2/image'])
        self.declare_parameter('camera_positions', [0.0, -0.25, 3.048, 0.0, 0.25, 3.048])  # x y z per camera
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('marker_size', self.MARKER_SIZE)   # black square edge, metres
        self.MARKER_SIZE = float(self.get_parameter('marker_size').value)
        topics = list(self.get_parameter('image_topics').value)
        flat = [float(v) for v in self.get_parameter('camera_positions').value]
        if len(flat) != 3 * len(topics):
            raise ValueError('camera_positions needs 3 numbers (x y z) per entry in image_topics')
        self.cameras = [{'topic': topics[i], 'pos': np.array(flat[3 * i:3 * i + 3])} for i in range(len(topics))]
        self.estimates = {}   # marker_id -> {camera index: (time, position, yaw, weight)}
        num_drones = int(self.get_parameter('num_drones').value)
        if not 1 <= num_drones <= 50:
            raise ValueError('num_drones must be between 1 and 50')
        self._intrinsics_size = None
        self._update_intrinsics(self.IMAGE_WIDTH, self.IMAGE_HEIGHT)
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
        for idx, cam in enumerate(self.cameras):
            self.create_subscription(Image, cam['topic'], lambda m, i=idx: self.image_callback(m, i), 10)
            self.get_logger().info(
                f"Camera {idx}: {cam['topic']} at world position {cam['pos'].tolist()}")

    def _fuse(self, marker_id, cam_idx, position, yaw, weight):
        """Weighted average of the latest fresh estimates of one marker from all cameras."""
        now = self.get_clock().now().nanoseconds * 1e-9
        per_cam = self.estimates.setdefault(marker_id, {})
        per_cam[cam_idx] = (now, position, yaw, weight)
        fresh = [e for e in per_cam.values() if now - e[0] <= self.FUSION_WINDOW_S]
        total = sum(e[3] for e in fresh)
        pos = sum(e[3] * e[1] for e in fresh) / total
        yaw_f = math.atan2(sum(e[3] * math.sin(e[2]) for e in fresh), sum(e[3] * math.cos(e[2]) for e in fresh))
        return pos, yaw_f

    def _update_intrinsics(self, width, height):
        """Pinhole intrinsics from the horizontal FOV for the actual image size."""
        if self._intrinsics_size == (width, height):
            return
        self.fx = width / (2.0 * math.tan(self.HORIZONTAL_FOV / 2.0))
        self.camera_matrix = np.array([
            [self.fx, 0.0, width / 2.0],
            [0.0, self.fx, height / 2.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        self._intrinsics_size = (width, height)
        self.get_logger().info(f'Using {width}x{height} image, fx={self.fx:.1f}px')

    FUSION_WINDOW_S = 0.15   # estimates from different cameras this close in time are averaged

    def image_callback(self, msg, cam_idx=0):
        camera_world = self.cameras[cam_idx]['pos']
        expected = msg.height * msg.width * 3
        if msg.encoding.lower() not in ('rgb8', 'bgr8') or len(msg.data) < expected:
            self.get_logger().warning(
                f'Camera {cam_idx}: ignoring image, encoding={msg.encoding} size={msg.width}x{msg.height}',
                throttle_duration_sec=3.0)
            return
        self._update_intrinsics(msg.width, msg.height)
        image = np.frombuffer(msg.data, dtype=np.uint8, count=expected).reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        corners, ids, _ = self.detector.detectMarkers(image)
        if ids is None:
            self.get_logger().warning(
                f'Camera {cam_idx}: no ArUco markers detected',
                throttle_duration_sec=5.0,
            )
            return
        detected_ids = [int(marker_id) for marker_id in ids.flatten()]
        self.get_logger().info(
            f'Camera {cam_idx}: detected ArUco marker IDs {detected_ids}',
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
            marker_world = camera_world + self.R_WORLD_OPTICAL @ tvec.reshape(3)
            base_world = marker_world - rotation_world_drone @ np.array([0.0, 0.0, self.MARKER_TO_BASE_Z])
            yaw = math.atan2(rotation_world_drone[1, 0], rotation_world_drone[0, 0])
            if not np.all(np.isfinite(base_world)) or not math.isfinite(yaw):
                self.get_logger().warning(
                    f'Rejecting non-finite world pose for marker {marker_id}',
                    throttle_duration_sec=2.0,
                )
                continue

            # Weight by how central the marker is in this camera's image (less distortion).
            cx, cy = marker_corners.reshape(4, 2).mean(axis=0)
            d2 = ((cx - msg.width / 2.0) / (msg.width / 2.0)) ** 2 + ((cy - msg.height / 2.0) / (msg.height / 2.0)) ** 2
            base_world, yaw = self._fuse(marker_id, cam_idx, base_world, yaw, 1.0 / (0.2 + d2))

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
