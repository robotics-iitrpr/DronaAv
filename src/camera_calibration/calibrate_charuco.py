#!/usr/bin/env python3
"""
ChArUco camera calibration for the overhead ArUco localization camera.

Camera frames are received through the ROS 2 topic /camera/image_raw
instead of directly accessing the webcam.

Features:
  * Constrained lens model (k3 fixed, tangential distortion zero).
  * Rejects near-duplicate captures.
  * Shows an on-screen coverage map.
  * Removes high-error views and recalibrates.
  * Reports board-tilt diversity.
  * Saves image size + RMS alongside calibration matrices.

Usage:
    python calibrate_charuco.py \
        --camera-topic /camera/image_raw \
        --width 1280 \
        --height 720 \
        --squares-x 7 \
        --squares-y 5 \
        --square-len 0.025 \
        --marker-len 0.018

Controls:
    C       Capture sample
    U       Undo last sample
    Q       Finish and calibrate
    ESC     Abort
"""

import argparse
import os
import sys
import time
import threading

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cv_bridge import CvBridge
from sensor_msgs.msg import Image


GRID_X, GRID_Y = 4, 3
MIN_CORNERS = 12
DUP_PX = 25.0
MIN_VIEWS = 25


# ==========================================================
# ROS 2 CAMERA SUBSCRIBER
# ==========================================================

class CameraSubscriber(Node):

    def __init__(self, topic):

        super().__init__('charuco_camera_calibrator')

        self.bridge = CvBridge()

        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image,
            topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Subscribed to camera topic: {topic}"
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
                f"Camera image conversion failed: {e}"
            )

    def read(self):

        with self.frame_lock:

            if self.latest_frame is None:
                return None

            return self.latest_frame.copy()


# ==========================================================
# CALIBRATION HELPERS
# ==========================================================

def per_view_errors(obj_points, img_points, rvecs, tvecs, K, D):

    errs = []

    for o, i, r, t in zip(obj_points, img_points, rvecs, tvecs):

        proj, _ = cv2.projectPoints(o, r, t, K, D)

        d = proj.reshape(-1, 2) - i.reshape(-1, 2)

        errs.append(
            float(np.sqrt(np.mean(np.sum(d ** 2, axis=1))))
        )

    return np.array(errs)


def calibrate(obj_points, img_points, image_size):
    """Calibrate, prune bad views once, recalibrate. Returns a result dict."""

    flags = (
        cv2.CALIB_FIX_K3 |
        cv2.CALIB_ZERO_TANGENT_DIST
    )

    keep = list(range(len(obj_points)))

    rms, K, D, rv, tv = cv2.calibrateCamera(
        [obj_points[k] for k in keep],
        [img_points[k] for k in keep],
        image_size,
        None,
        None,
        flags=flags
    )

    errs = per_view_errors(
        [obj_points[k] for k in keep],
        [img_points[k] for k in keep],
        rv,
        tv,
        K,
        D
    )

    thresh = max(2.0 * float(np.mean(errs)), 1.0)

    good = [
        k for k, e in zip(keep, errs)
        if e <= thresh
    ]

    dropped = len(keep) - len(good)

    if dropped and len(good) >= 10:

        keep = good

        rms, K, D, rv, tv = cv2.calibrateCamera(
            [obj_points[k] for k in keep],
            [img_points[k] for k in keep],
            image_size,
            None,
            None,
            flags=flags
        )

        errs = per_view_errors(
            [obj_points[k] for k in keep],
            [img_points[k] for k in keep],
            rv,
            tv,
            K,
            D
        )

    else:

        dropped = 0

    tilts = []

    for r in rv:

        R, _ = cv2.Rodrigues(r)

        tilts.append(
            float(
                np.degrees(
                    np.arccos(
                        np.clip(abs(R[2, 2]), 0.0, 1.0)
                    )
                )
            )
        )

    return dict(
        rms=float(rms),
        K=K,
        D=D,
        errs=errs,
        tilts=np.array(tilts),
        dropped=dropped,
        used=len(keep)
    )


def sanity_report(res, image_size, coverage):

    K, D = res['K'], res['D'].ravel()

    w, h = image_size

    warns = []

    if res['rms'] > 0.8:

        warns.append(
            f"RMS {res['rms']:.2f}px is high (want < ~0.5): "
            "board not flat / wrong square size / blur."
        )

    if (
        abs(K[0, 2] - w / 2) > 0.05 * w
        or abs(K[1, 2] - h / 2) > 0.05 * h
    ):

        warns.append(
            f"principal point ({K[0, 2]:.0f},{K[1, 2]:.0f}) "
            f"is far from the image centre ({w / 2:.0f},{h / 2:.0f}): "
            "usually too little tilt/edge coverage."
        )

    ratio = K[0, 0] / K[1, 1]

    if abs(ratio - 1.0) > 0.02:

        warns.append(
            f"fx/fy = {ratio:.3f} (should be ~1.00)."
        )

    if abs(D[0]) > 0.6 or abs(D[1]) > 1.5:

        warns.append(
            f"distortion k1={D[0]:.2f}, k2={D[1]:.2f} "
            "look extreme for a webcam."
        )

    tilted = int(
        np.sum(res['tilts'] > 20.0)
    )

    if tilted < max(5, 0.3 * res['used']):

        warns.append(
            f"only {tilted}/{res['used']} views are tilted > 20 deg: "
            "tilt the board more (focal length, hence Z scale, "
            "is weakly constrained by frontal views)."
        )

    if coverage < 0.85:

        warns.append(
            f"image coverage {coverage * 100:.0f}%: "
            "get the board into every corner/edge region."
        )

    return warns


# ==========================================================
# MAIN
# ==========================================================

def main():

    ap = argparse.ArgumentParser(
        description='ChArUco camera calibration using ROS 2 images'
    )

    ap.add_argument(
        '--camera-topic',
        default='/camera/image_raw',
        help='ROS 2 camera image topic'
    )

    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)

    ap.add_argument('--squares-x', type=int, default=7)
    ap.add_argument('--squares-y', type=int, default=5)

    ap.add_argument(
        '--square-len',
        type=float,
        default=0.025,
        help='Printed square side, metres'
    )

    ap.add_argument(
        '--marker-len',
        type=float,
        default=0.018,
        help='Printed marker side, metres'
    )

    ap.add_argument(
        '--min-views',
        type=int,
        default=MIN_VIEWS
    )

    ap.add_argument(
        '--output',
        default='camera_calibration.npz'
    )

    a = ap.parse_args()

    # ------------------------------------------------------
    # ROS 2 INITIALIZATION
    # ------------------------------------------------------

    rclpy.init()

    camera = CameraSubscriber(a.camera_topic)

    aborted = False

    try:

        # --------------------------------------------------
        # CHARUCO BOARD CONFIGURATION
        # --------------------------------------------------

        aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )

        board = cv2.aruco.CharucoBoard(
            (a.squares_x, a.squares_y),
            a.square_len,
            a.marker_len,
            aruco_dict
        )

        detector = cv2.aruco.CharucoDetector(board)

        # --------------------------------------------------
        # WAIT FOR CAMERA
        # --------------------------------------------------

        print(f"Camera topic: {a.camera_topic}")

        print(
            f"Expected resolution: {a.width}x{a.height}"
        )

        print("Waiting for camera frames...")

        frame = None
        start_time = time.time()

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
                    f"No frames received on {a.camera_topic} "
                    "within 60 seconds."
                )

        if frame is None:
            raise RuntimeError("No camera frames received.")

        image_size = (
            frame.shape[1],
            frame.shape[0]
        )

        if image_size != (a.width, a.height):

            print(
                f"WARNING: Camera delivers "
                f"{image_size[0]}x{image_size[1]} instead of "
                f"{a.width}x{a.height}."
            )

            print(
                "Calibration will use the actual received resolution. "
                "Ensure localization uses this same resolution."
            )

        print(
            f"Calibrating at {image_size[0]}x{image_size[1]}. "
            "This MUST equal the resolution the localization node runs at."
        )

        print(
            "Keys: c = capture | u = undo | "
            "q = finish & calibrate | ESC = abort"
        )

        print(
            'Vary distance (about 1 to 2.5 m), TILT the board '
            '+-30..45 deg, and cover every corner/edge. '
            f'Aim for {a.min_views}+ views.'
        )

        # --------------------------------------------------
        # CAPTURE STORAGE
        # --------------------------------------------------

        captures = []

        coverage_mask = np.zeros(
            (GRID_Y, GRID_X),
            dtype=bool
        )

        dots = np.zeros(
            (image_size[1], image_size[0], 3),
            np.uint8
        )

        def recompute_coverage():

            coverage_mask[:] = False
            dots[:] = 0

            for c, _ in captures:

                for x, y in c.reshape(-1, 2):

                    coverage_mask[
                        min(
                            GRID_Y - 1,
                            int(y / image_size[1] * GRID_Y)
                        ),
                        min(
                            GRID_X - 1,
                            int(x / image_size[0] * GRID_X)
                        )
                    ] = True

                    cv2.circle(
                        dots,
                        (int(x), int(y)),
                        3,
                        (0, 160, 0),
                        -1
                    )

        # --------------------------------------------------
        # CALIBRATION CAPTURE LOOP
        # --------------------------------------------------

        while rclpy.ok():

            # Process incoming ROS 2 messages
            rclpy.spin_once(
                camera,
                timeout_sec=0.001
            )

            frame = camera.read()

            if frame is None:

                key = cv2.waitKey(1) & 0xFF

                if key == 27:
                    aborted = True
                    print("Calibration aborted.")
                    break

                continue

            h, w = frame.shape[:2]

            if (w, h) != image_size:

                raise RuntimeError(
                    f"Camera resolution changed from "
                    f"{image_size[0]}x{image_size[1]} to {w}x{h}. "
                    "Calibration cannot continue with mixed resolutions."
                )

            disp = cv2.addWeighted(
                frame,
                1.0,
                dots,
                0.8,
                0
            )

            gray = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2GRAY
            )

            corners, ids, mcorners, mids = detector.detectBoard(gray)

            n = 0 if ids is None else len(ids)

            if mids is not None and len(mids):

                cv2.aruco.drawDetectedMarkers(
                    disp,
                    mcorners,
                    mids
                )

            if n:

                for x, y in corners.reshape(-1, 2):

                    cv2.circle(
                        disp,
                        (int(x), int(y)),
                        4,
                        (0, 255, 255),
                        -1
                    )

            # ----------------------------------------------
            # COVERAGE GRID
            # ----------------------------------------------

            for gx in range(GRID_X):

                for gy in range(GRID_Y):

                    x0 = gx * image_size[0] // GRID_X
                    x1 = (gx + 1) * image_size[0] // GRID_X

                    y0 = gy * image_size[1] // GRID_Y
                    y1 = (gy + 1) * image_size[1] // GRID_Y

                    col = (
                        (0, 200, 0)
                        if coverage_mask[gy, gx]
                        else (0, 0, 220)
                    )

                    cv2.rectangle(
                        disp,
                        (x0 + 2, y0 + 2),
                        (x1 - 2, y1 - 2),
                        col,
                        1
                    )

            cv2.putText(
                disp,
                f'views {len(captures)}/{a.min_views} | '
                f'corners {n} | '
                f'coverage {coverage_mask.mean() * 100:.0f}% '
                '(red cells = empty)',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2
            )

            cv2.imshow(
                'ChArUco calibration',
                disp
            )

            key = cv2.waitKey(1) & 0xFF

            # ----------------------------------------------
            # CAPTURE
            # ----------------------------------------------

            if key == ord('c'):

                if n < MIN_CORNERS:

                    print(
                        f'Only {n} corners '
                        f'(need {MIN_CORNERS}+). '
                        'Move closer / fix lighting.'
                    )

                    continue

                dup = False

                cur = {
                    int(i): p
                    for i, p in zip(
                        ids.flatten(),
                        corners.reshape(-1, 2)
                    )
                }

                for pc, pi in captures:

                    prev = {
                        int(i): p
                        for i, p in zip(
                            pi.flatten(),
                            pc.reshape(-1, 2)
                        )
                    }

                    common = set(cur) & set(prev)

                    if (
                        len(common) >= 6
                        and np.mean([
                            np.linalg.norm(cur[k] - prev[k])
                            for k in common
                        ]) < DUP_PX
                    ):

                        dup = True
                        break

                if dup:

                    print(
                        'Too similar to an earlier view: '
                        'move/tilt the board first.'
                    )

                    continue

                captures.append(
                    (corners.copy(), ids.copy())
                )

                recompute_coverage()

                print(
                    f'Captured view {len(captures)} ({n} corners)'
                )

            # ----------------------------------------------
            # UNDO
            # ----------------------------------------------

            elif key == ord('u') and captures:

                captures.pop()

                recompute_coverage()

                print(
                    f'Undid last view ({len(captures)} left)'
                )

            # ----------------------------------------------
            # FINISH
            # ----------------------------------------------

            elif key == ord('q'):

                break

            # ----------------------------------------------
            # ABORT
            # ----------------------------------------------

            elif key == 27:

                aborted = True

                print('Calibration aborted.')

                break

        cv2.destroyAllWindows()

        if aborted:
            return

        # --------------------------------------------------
        # VALIDATE CAPTURES
        # --------------------------------------------------

        if len(captures) < 10:

            print(
                f'Only {len(captures)} views: need at least 10 '
                f'({a.min_views}+ recommended). Nothing saved.'
            )

            return

        obj_points = []
        img_points = []

        for c, i in captures:

            o, p = board.matchImagePoints(c, i)

            if o is not None and p is not None and len(o) >= 6:

                obj_points.append(o)
                img_points.append(p)

        if len(obj_points) < 10:

            raise RuntimeError(
                f"Only {len(obj_points)} valid calibration views "
                "after board matching. Need at least 10."
            )

        # --------------------------------------------------
        # RUN CALIBRATION
        # --------------------------------------------------

        res = calibrate(
            obj_points,
            img_points,
            image_size
        )

        K, D = res['K'], res['D']

        print(
            f"\nRMS reprojection error: {res['rms']:.3f} px "
            f"(views used {res['used']}, "
            f"dropped {res['dropped']} outliers)"
        )

        print(
            f"Per-view error: mean {res['errs'].mean():.2f}, "
            f"max {res['errs'].max():.2f} px"
        )

        print(
            f"Board tilt: median {np.median(res['tilts']):.0f} deg, "
            f"{int(np.sum(res['tilts'] > 20))} views > 20 deg"
        )

        print('camera_matrix:\n', K)

        print('dist_coeffs:', D.ravel())

        # --------------------------------------------------
        # SANITY REPORT
        # --------------------------------------------------

        for warning in sanity_report(
            res,
            image_size,
            float(coverage_mask.mean())
        ):

            print('WARNING:', warning)

        # --------------------------------------------------
        # SAVE CALIBRATION
        # --------------------------------------------------

        output_path = os.path.abspath(
            os.path.expanduser(a.output)
        )

        output_dir = os.path.dirname(output_path)

        os.makedirs(
            output_dir,
            exist_ok=True
        )

        np.savez(
            output_path,
            camera_matrix=K,
            dist_coeffs=D,
            image_size=np.array(image_size),
            rms=res['rms']
        )

        print()
        print('=' * 55)
        print(f'Saved calibration: {output_path}')
        print(f'Image resolution: {image_size[0]}x{image_size[1]}')
        print(f'RMS reprojection error: {res["rms"]:.4f} px')
        print('=' * 55)

    finally:

        cv2.destroyAllWindows()

        camera.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()