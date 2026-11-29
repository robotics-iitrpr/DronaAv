#!/usr/bin/env python3
"""
Interactive chessboard camera calibrator for pluto_localization.

Receives camera frames from the ROS 2 topic /camera/image_raw
instead of accessing the webcam directly.

Generates camera_calibration.npz containing:
    camera_matrix
    dist_coeffs

Controls:
    SPACE / C       Capture sample
    U               Undo last sample
    ENTER / S       Calibrate and save
    Q / ESC         Quit
"""

import argparse
import os
import time

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image


# ==========================================================
# ROS 2 CAMERA SUBSCRIBER
# ==========================================================

class CameraSubscriber(Node):

    def __init__(self, topic):

        super().__init__('camera_calibrator')

        self.bridge = CvBridge()

        self.latest_frame = None
        self.frame_lock = __import__('threading').Lock()

        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image,
            topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Waiting for camera frames on {topic}"
        )

    def image_callback(self, msg):

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            with self.frame_lock:

                self.latest_frame = frame
                self.frame_count += 1

        except Exception as e:

            self.get_logger().error(
                f"Image conversion failed: {e}"
            )

    def read(self):

        with self.frame_lock:

            if self.latest_frame is None:
                return None

            return self.latest_frame.copy()


# ==========================================================
# CALIBRATION
# ==========================================================

def main(args=None):

    parser = argparse.ArgumentParser(
        description='Calibrate overhead camera for pluto_localization'
    )

    parser.add_argument(
        '--camera-topic',
        type=str,
        default='/camera/image_raw',
        help='ROS 2 camera topic'
    )

    parser.add_argument(
        '--width',
        type=int,
        default=1280,
        help='Expected frame width'
    )

    parser.add_argument(
        '--height',
        type=int,
        default=720,
        help='Expected frame height'
    )

    parser.add_argument(
        '--cols',
        type=int,
        default=9,
        help='Inner chessboard corners horizontally'
    )

    parser.add_argument(
        '--rows',
        type=int,
        default=6,
        help='Inner chessboard corners vertically'
    )

    parser.add_argument(
        '--square-cm',
        type=float,
        default=2.5,
        help='Chessboard square size in cm'
    )

    parser.add_argument(
        '--output',
        type=str,
        default='camera_calibration.npz',
        help='Output .npz path'
    )

    parsed, _ = parser.parse_known_args(args)

    # ------------------------------------------------------
    # ROS 2 INITIALIZATION
    # ------------------------------------------------------

    rclpy.init(args=[])

    camera = CameraSubscriber(parsed.camera_topic)

    # ------------------------------------------------------
    # CHESSBOARD CONFIGURATION
    # ------------------------------------------------------

    pattern_size = (
        parsed.cols,
        parsed.rows
    )

    objp = np.zeros(
        (parsed.rows * parsed.cols, 3),
        np.float32
    )

    objp[:, :2] = np.mgrid[
        0:parsed.cols,
        0:parsed.rows
    ].T.reshape(-1, 2) * float(parsed.square_cm)

    criteria = (
        cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
        30,
        0.001
    )

    objpoints = []
    imgpoints = []

    img_size = None

    # ------------------------------------------------------
    # WAIT FOR CAMERA
    # ------------------------------------------------------

    print(f"Camera topic: {parsed.camera_topic}")

    print(
        f"Expected resolution: "
        f"{parsed.width}x{parsed.height}"
    )

    print(
        f"Chessboard: {parsed.cols}x{parsed.rows} "
        f"({parsed.square_cm} cm squares)"
    )

    print("Waiting for camera frames...")

    start_time = time.time()

    try:

        while rclpy.ok():

            rclpy.spin_once(
                camera,
                timeout_sec=0.01
            )

            frame = camera.read()

            if frame is not None:
                break

            if time.time() - start_time > 60:

                raise RuntimeError(
                    f"No frames received on {parsed.camera_topic} "
                    "within 60 seconds."
                )

        if frame is None:
            raise RuntimeError("No camera frames received.")

        h, w = frame.shape[:2]

        img_size = (w, h)

        if (w, h) != (parsed.width, parsed.height):

            print(
                f"WARNING: Received {w}x{h}, "
                f"expected {parsed.width}x{parsed.height}."
            )

            print(
                "Calibration will use the actual received resolution."
            )

        print(
            f"Camera connected: {w}x{h}"
        )

        print(
            "Controls: SPACE/C = capture | U = undo | "
            "ENTER/S = calibrate & save | Q/ESC = quit"
        )

        # --------------------------------------------------
        # CALIBRATION LOOP
        # --------------------------------------------------

        while rclpy.ok():

            # Process incoming ROS 2 image callbacks
            rclpy.spin_once(
                camera,
                timeout_sec=0.001
            )

            frame = camera.read()

            if frame is None:

                key = cv2.waitKey(1) & 0xFF

                if key in (ord('q'), 27):
                    print("Calibration cancelled.")
                    break

                continue

            h, w = frame.shape[:2]

            if (w, h) != img_size:

                raise RuntimeError(
                    f"Camera resolution changed from "
                    f"{img_size[0]}x{img_size[1]} to {w}x{h}. "
                    "Calibration cannot continue with mixed resolutions."
                )

            # ----------------------------------------------
            # CHESSBOARD DETECTION
            # ----------------------------------------------

            gray = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2GRAY
            )

            found, corners = cv2.findChessboardCorners(
                gray,
                pattern_size,
                cv2.CALIB_CB_ADAPTIVE_THRESH
                + cv2.CALIB_CB_NORMALIZE_IMAGE
                + cv2.CALIB_CB_FAST_CHECK
            )

            disp = frame.copy()

            if found:

                corners_sub = cv2.cornerSubPix(
                    gray,
                    corners,
                    (11, 11),
                    (-1, -1),
                    criteria
                )

                cv2.drawChessboardCorners(
                    disp,
                    pattern_size,
                    corners_sub,
                    found
                )

            # ----------------------------------------------
            # DISPLAY STATUS
            # ----------------------------------------------

            status = (
                f'Samples: {len(objpoints)} '
                f'(min 10, rec 15-25) | '
                f'{"BOARD FOUND" if found else "NO BOARD"}'
            )

            cv2.putText(
                disp,
                status,
                (16, 36),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0) if found else (0, 0, 255),
                2
            )

            cv2.putText(
                disp,
                'SPACE: capture | U: undo | '
                'ENTER: calibrate & save | Q: quit',
                (16, h - 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 255),
                2
            )

            cv2.imshow(
                'Camera Calibration',
                cv2.resize(
                    disp,
                    (960, int(960 * h / w))
                )
            )

            key = cv2.waitKey(1) & 0xFF

            # ----------------------------------------------
            # KEYBOARD CONTROLS
            # ----------------------------------------------

            if key in (ord('q'), 27):

                print("Calibration cancelled.")
                break

            elif key in (ord(' '), ord('c')) and found:

                objpoints.append(objp.copy())
                imgpoints.append(corners_sub.copy())

                print(
                    f"Captured sample #{len(objpoints)}"
                )

            elif key == ord('u') and objpoints:

                objpoints.pop()
                imgpoints.pop()

                print(
                    f"Undid last sample "
                    f"({len(objpoints)} remaining)"
                )

            elif key in (13, 10, ord('s')):

                if len(objpoints) < 10:

                    print(
                        f"Need at least 10 samples "
                        f"(currently {len(objpoints)})."
                    )

                    continue

                # ------------------------------------------
                # RUN CAMERA CALIBRATION
                # ------------------------------------------

                print("Running cv2.calibrateCamera...")

                rms, mtx, dist, _, _ = cv2.calibrateCamera(
                    objpoints,
                    imgpoints,
                    img_size,
                    None,
                    None
                )

                output_path = os.path.abspath(
                    os.path.expanduser(parsed.output)
                )

                os.makedirs(
                    os.path.dirname(output_path),
                    exist_ok=True
                )

                np.savez(
                    output_path,
                    camera_matrix=mtx,
                    dist_coeffs=dist
                )

                print()
                print("=" * 50)

                print(
                    f"Saved calibration: {output_path}"
                )

                print(
                    f"Image resolution: {w}x{h}"
                )

                print(
                    f"RMS reprojection error: {rms:.4f} px"
                )

                print("camera_matrix:\n", mtx)

                print(
                    "dist_coeffs:\n",
                    dist.ravel()
                )

                print("=" * 50)

                break

    finally:

        cv2.destroyAllWindows()

        camera.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()