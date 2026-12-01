#!/usr/bin/env python3
import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class ArucoLocalizer(Node):
    CAMERA_HEIGHT = 5.0
    HORIZONTAL_FOV = 0.9
    MARKER_ID = 0
    MARKER_SIZE = 0.07
    MARKER_TO_BASE_Z = 0.052
    R_WORLD_OPTICAL = np.array(
        [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        dtype=np.float64,
    )
    CAMERA_WORLD = np.array([0.0, 0.0, CAMERA_HEIGHT], dtype=np.float64)
    DISTORTION = np.array([-0.10, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)

    def __init__(self):
        super().__init__("aruco_localizer")
        self.declare_parameter("image_topic", "/overhead_camera/image")
        self.declare_parameter("camera_info_topic", "/overhead_camera/camera_info")
        self.declare_parameter("odom_topic", "/x500_0/vision/odom")

        self.image_topic = self.get_parameter("image_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.publisher = self.create_publisher(Odometry, self.odom_topic, 10)
        self.create_subscription(Image, self.image_topic, self.image_callback, 1)
        self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_callback, 1
        )

        aruco = cv2.aruco
        if not hasattr(aruco, "ArucoDetector"):
            raise RuntimeError(
                f"OpenCV {cv2.__version__} lacks ArucoDetector; install "
                "OpenCV 4.7 or newer with the ArUco module."
            )
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        detector_parameters = aruco.DetectorParameters()
        detector_parameters.adaptiveThreshWinSizeMin = 3
        detector_parameters.adaptiveThreshWinSizeMax = 31
        detector_parameters.adaptiveThreshWinSizeStep = 4
        detector_parameters.minMarkerPerimeterRate = 0.01
        detector_parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        self.detector = aruco.ArucoDetector(self.dictionary, detector_parameters)

        half_size = self.MARKER_SIZE / 2.0
        self.object_points = np.array(
            [
                [-half_size, half_size, 0.0],
                [half_size, half_size, 0.0],
                [half_size, -half_size, 0.0],
                [-half_size, -half_size, 0.0],
            ],
            dtype=np.float64,
        )
        self.intrinsics_size = None
        self.camera_matrix = None
        self.dist_coeffs = self.DISTORTION.copy()
        self.get_logger().info(
            f"Listening to {self.image_topic}; publishing pose on {self.odom_topic}"
        )

    def camera_info_callback(self, msg):
        if (
            msg.width == 0
            or msg.height == 0
            or len(msg.k) != 9
            or len(msg.d) < 4
        ):
            self.get_logger().warning(
                "Ignoring invalid camera calibration",
                throttle_duration_sec=3.0,
            )
            return
        self.camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.zeros(5, dtype=np.float64)
        self.dist_coeffs[: min(len(msg.d), 5)] = msg.d[:5]
        self.intrinsics_size = (msg.width, msg.height)

    def update_intrinsics(self, width, height):
        if self.intrinsics_size == (width, height):
            return
        focal_length = width / (2.0 * math.tan(self.HORIZONTAL_FOV / 2.0))
        self.camera_matrix = np.array(
            [
                [focal_length, 0.0, width / 2.0],
                [0.0, focal_length, height / 2.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        self.dist_coeffs = self.DISTORTION.copy()
        self.intrinsics_size = (width, height)

    def image_callback(self, msg):
        if (
            msg.encoding.lower() not in ("rgb8", "bgr8")
            or msg.height == 0
            or msg.width == 0
            or msg.step < msg.width * 3
            or len(msg.data) < msg.height * msg.step
        ):
            self.get_logger().warning(
                f"Ignoring unsupported camera image: "
                f"{msg.encoding} {msg.width}x{msg.height}",
                throttle_duration_sec=3.0,
            )
            return

        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        else:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(image)
        if ids is None or self.MARKER_ID not in ids.flatten():
            return

        self.update_intrinsics(msg.width, msg.height)
        marker_index = int(np.flatnonzero(ids.flatten() == self.MARKER_ID)[0])
        success, rvec, tvec = cv2.solvePnP(
            self.object_points,
            corners[marker_index].reshape(4, 2),
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not success or not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
            self.get_logger().warning(
                "Rejecting invalid pose solution for ArUco marker 0",
                throttle_duration_sec=2.0,
            )
            return

        rotation_camera_marker, _ = cv2.Rodrigues(rvec)
        rotation_world_drone = self.R_WORLD_OPTICAL @ rotation_camera_marker
        marker_world = self.CAMERA_WORLD + self.R_WORLD_OPTICAL @ tvec.reshape(3)
        base_world = marker_world - rotation_world_drone @ np.array(
            [0.0, 0.0, self.MARKER_TO_BASE_Z]
        )
        yaw = math.atan2(rotation_world_drone[1, 0], rotation_world_drone[0, 0])
        if not np.all(np.isfinite(base_world)) or not math.isfinite(yaw):
            self.get_logger().warning(
                "Rejecting non-finite world pose for ArUco marker 0",
                throttle_duration_sec=2.0,
            )
            return

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = "world"
        odom.child_frame_id = "x500_0/base_link"
        odom.pose.pose.position.x = float(base_world[0])
        odom.pose.pose.position.y = float(base_world[1])
        odom.pose.pose.position.z = float(base_world[2])
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.01**2
        odom.pose.covariance[14] = 0.03**2
        odom.pose.covariance[35] = 0.10**2
        self.publisher.publish(odom)
        self.get_logger().info(
            f"Marker 0 pose: x={base_world[0]:.3f}, y={base_world[1]:.3f}, "
            f"z={base_world[2]:.3f}, yaw={math.degrees(yaw):.1f} deg",
            throttle_duration_sec=1.0,
        )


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


if __name__ == "__main__":
    main()
