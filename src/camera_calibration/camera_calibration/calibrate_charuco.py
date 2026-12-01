#!/usr/bin/env python3
"""Headless ChArUco camera calibration node.

Camera input:
    ROS 2 Image topic only (default: /camera/image_raw).

No direct video-device access.
No V4L2 commands.
No GUI or OpenCV display windows.

CLI commands:
    c       Capture current view
    u       Undo last capture
    q       Finish calibration and save
    a       Abort without saving
    Ctrl+C  Finish calibration and save

File triggers:
    touch calib_save_now
    touch calib_abort_now
"""

import csv
import os
import queue
import signal
import sys
import threading
import time

import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


GRID_X, GRID_Y = 4, 3
MIN_CORNERS = 12
DUP_PX = 25.0
MIN_VIEWS = 25


# --------------------------------------------------------------------------- #
# Calibration helpers
# --------------------------------------------------------------------------- #

def per_view_errors(obj_points, img_points, rvecs, tvecs, K, D):
    errs = []

    for o, i, r, t in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        d = proj.reshape(-1, 2) - i.reshape(-1, 2)

        errs.append(
            float(np.sqrt(np.mean(np.sum(d ** 2, axis=1))))
        )

    return np.array(errs)


def per_view_axis_errors(obj_points, img_points, rvecs, tvecs, K, D):
    exs, eys = [], []

    for o, i, r, t in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        d = proj.reshape(-1, 2) - i.reshape(-1, 2)

        exs.append(float(np.mean(np.abs(d[:, 0]))))
        eys.append(float(np.mean(np.abs(d[:, 1]))))

    return np.array(exs), np.array(eys)


def calibrate(obj_points, img_points, image_size):
    """Calibrate, prune bad views once, and recalibrate."""

    flags = cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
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
        rv, tv, K, D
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
            rv, tv, K, D
        )
    else:
        dropped = 0

    tilts = []

    for r in rv:
        R, _ = cv2.Rodrigues(r)

        tilts.append(
            float(np.degrees(
                np.arccos(
                    np.clip(abs(R[2, 2]), 0.0, 1.0)
                )
            ))
        )

    used_obj = [obj_points[k] for k in keep]
    used_img = [img_points[k] for k in keep]

    err_x, err_y = per_view_axis_errors(
        used_obj, used_img, rv, tv, K, D
    )

    return dict(
        rms=float(rms),
        K=K,
        D=D,
        errs=errs,
        tilts=np.array(tilts),
        dropped=dropped,
        used=len(keep),
        kept=keep,
        err_x=err_x,
        err_y=err_y,
        tvecs=tv
    )


def sanity_report(res, image_size, coverage):
    """Warn about suspicious calibration results."""

    K = res['K']
    D = res['D'].ravel()

    w, h = image_size
    warns = []

    if res['rms'] > 0.8:
        warns.append(
            f"RMS {res['rms']:.2f}px is high (want < ~0.5): "
            "board not flat / wrong square size / blur."
        )

    if (abs(K[0, 2] - w / 2) > 0.05 * w or
            abs(K[1, 2] - h / 2) > 0.05 * h):
        warns.append(
            f"Principal point ({K[0, 2]:.0f},{K[1, 2]:.0f}) "
            "is far from image centre."
        )

    ratio = K[0, 0] / K[1, 1]

    if abs(ratio - 1.0) > 0.02:
        warns.append(f"fx/fy = {ratio:.3f} (should be ~1.00).")

    if abs(D[0]) > 0.6 or abs(D[1]) > 1.5:
        warns.append(
            f"Distortion k1={D[0]:.2f}, k2={D[1]:.2f} "
            "looks extreme."
        )

    tilted = int(np.sum(res['tilts'] > 20.0))

    if tilted < max(5, 0.3 * res['used']):
        warns.append(
            f"Only {tilted}/{res['used']} views are tilted > 20 deg. "
            "Tilt the board more."
        )

    if coverage < 0.85:
        warns.append(
            f"Image coverage {coverage * 100:.0f}%: "
            "get the board into every corner/edge region."
        )

    return warns


def make_charuco_board(
        squares_x, squares_y, square_len, marker_len, aruco_dict):

    board = cv2.aruco.CharucoBoard(
        (int(squares_x), int(squares_y)),
        float(square_len),
        float(marker_len),
        aruco_dict
    )

    if hasattr(board, 'setLegacyPattern'):
        board.setLegacyPattern(True)

    return board


# --------------------------------------------------------------------------- #
# ROS 2 node
# --------------------------------------------------------------------------- #

class CalibrateCharucoNode(Node):

    def __init__(self):
        super().__init__('calibrate_charuco')

        def p(name, default, dtype=None):
            self.declare_parameter(name, default)
            value = self.get_parameter(name).value

            return dtype(value) if dtype is not None else value

        # ROS 2 camera topic ONLY.
        self.camera_topic = p(
            'camera_topic', '/camera/image_raw', str
        )

        self.width = p('width', 1280, int)
        self.height = p('height', 720, int)

        self.bridge = CvBridge()

        self._frame_lock = threading.Lock()
        self._frame = None
        self._new_frame = False

        self.image_subscription = self.create_subscription(
            Image,
            self.camera_topic,
            self._image_callback,
            qos_profile_sensor_data
        )

        # Board configuration.
        self.squares_x = p('squares_x', 5, int)
        self.squares_y = p('squares_y', 7, int)

        self.square_len = p('square_len', 0.040, float)
        self.marker_len = p('marker_len', 0.030, float)

        self.min_views = p('min_views', MIN_VIEWS, int)

        self.output = p(
            'output', 'camera_calibration.npz', str
        )

        self.log_file = p(
            'log_file', 'camera_calibration_log.csv', str
        )

        # Optional detection fallbacks.
        self.detect_scale = min(
            1.0,
            max(0.25, p('detect_scale', 1.0, float))
        )

        self.gamma = p('gamma', 1.0, float)
        self.clahe = p('clahe', False, bool)

        # ChArUco detector.
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_4X4_50
        )

        self.board = make_charuco_board(
            self.squares_x,
            self.squares_y,
            self.square_len,
            self.marker_len,
            self.aruco_dict
        )

        self.detector = (
            cv2.aruco.CharucoDetector(self.board)
            if hasattr(cv2.aruco, 'CharucoDetector')
            else None
        )

        # CLI command handling.
        self._command_queue = queue.Queue()
        self._interrupt_requested = False

        self._stdin_thread = threading.Thread(
            target=self._stdin_reader,
            daemon=True
        )

        self._stdin_thread.start()

        # Calibration state.
        self.captures = []

        self.coverage = np.zeros(
            (GRID_Y, GRID_X), dtype=bool
        )

        self.image_size = None
        self._measured_fps = 0.0

        self.latest_detection = None

        # Wait for ROS 2 camera publisher.
        self.get_logger().info(
            f'Waiting for camera frames on {self.camera_topic}...'
        )

        frame = None
        deadline = time.monotonic() + 30.0

        while (
            rclpy.ok()
            and frame is None
            and time.monotonic() < deadline
        ):
            rclpy.spin_once(self, timeout_sec=0.1)
            frame = self._read_frame()

        if frame is None:
            raise RuntimeError(
                f'No frames received on {self.camera_topic} '
                'within 30 seconds.'
            )

        self.image_size = (
            frame.shape[1],
            frame.shape[0]
        )

        if self.image_size != (self.width, self.height):
            self.get_logger().warning(
                f'Expected {self.width}x{self.height}, '
                f'publisher sends {self.image_size[0]}x'
                f'{self.image_size[1]}. '
                'Calibration uses actual image dimensions.'
            )

        self.get_logger().info(
            f'Camera resolution: {self.image_size[0]}x'
            f'{self.image_size[1]}'
        )

        self.get_logger().info(
            f'Board: {self.squares_x}x{self.squares_y}, '
            f'DICT_4X4_50, '
            f'square {self.square_len * 1000:.0f} mm, '
            f'marker {self.marker_len * 1000:.0f} mm.'
        )

        self.get_logger().info(
            'Calibration is running in HEADLESS mode.'
        )

        self.get_logger().info(
            'Commands: c=capture | u=undo | q=finish | a=abort'
        )

        self.get_logger().info(
            'You can also use Ctrl+C to finish and save.'
        )

        self.get_logger().info(
            f'Aim for at least {self.min_views} views. '
            'Vary distance, tilt the board +-30-45 degrees, '
            'and cover all image corners.'
        )

    # ----------------------------------------------------------------------- #
    # CLI input
    # ----------------------------------------------------------------------- #

    def _stdin_reader(self):
        """Read terminal commands without blocking ROS image processing."""

        while True:
            try:
                line = sys.stdin.readline()

                if not line:
                    break

                command = line.strip().lower()

                if command:
                    self._command_queue.put(command)

            except Exception:
                break

    def _process_commands(self):
        while True:
            try:
                command = self._command_queue.get_nowait()
            except queue.Empty:
                break

            if command == 'c':
                self._capture_latest()

            elif command == 'u':
                self._undo()

            elif command == 'q':
                self.get_logger().info(
                    'Finish requested.'
                )
                return 'finish'

            elif command == 'a':
                self.get_logger().warning(
                    'Calibration aborted by user.'
                )
                return 'abort'

            else:
                self.get_logger().warning(
                    f'Unknown command: {command}. '
                    'Use c, u, q, or a.'
                )

        return None

    # ----------------------------------------------------------------------- #
    # ROS camera input
    # ----------------------------------------------------------------------- #

    def _image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as exc:
            self.get_logger().error(
                f'Camera image conversion failed: {exc}'
            )
            return

        with self._frame_lock:
            self._frame = frame
            self._new_frame = True

    def _read_frame(self):
        with self._frame_lock:
            if not self._new_frame:
                return None

            self._new_frame = False

            return self._frame.copy()

    # ----------------------------------------------------------------------- #
    # Detection
    # ----------------------------------------------------------------------- #

    def _preprocess(self, gray):
        proc = gray

        if self.gamma != 1.0:
            lut = np.array([
                ((i / 255.0) ** self.gamma) * 255
                for i in range(256)
            ]).astype('uint8')

            proc = cv2.LUT(proc, lut)

        if self.clahe:
            proc = cv2.createCLAHE(
                clipLimit=2.0,
                tileGridSize=(8, 8)
            ).apply(proc)

        return proc

    def _detect_legacy(self, gray):
        """OpenCV 4.6 fallback."""

        par = cv2.aruco.DetectorParameters_create()

        par.adaptiveThreshConstant = 3
        par.minMarkerPerimeterRate = 0.015

        mc, mi, _ = cv2.aruco.detectMarkers(
            gray,
            self.aruco_dict,
            parameters=par
        )

        if mi is None or len(mi) == 0:
            return 0, None, None, None, None

        n, corners, ids = cv2.aruco.interpolateCornersCharuco(
            mc, mi, gray, self.board
        )

        n = int(n or 0)

        if n == 0:
            return 0, None, None, mc, mi

        return (
            n,
            corners.reshape(-1, 1, 2),
            ids.reshape(-1, 1),
            mc,
            mi
        )

    def _detect(self, gray):
        scale = self.detect_scale

        small = (
            gray if scale >= 1.0
            else cv2.resize(
                gray,
                None,
                fx=scale,
                fy=scale,
                interpolation=cv2.INTER_AREA
            )
        )

        if self.detector is not None:

            corners, ids, mcorners, mids = (
                self.detector.detectBoard(small)
            )

            n = 0 if ids is None else len(ids)

            if n == 0 and (
                self.gamma != 1.0 or self.clahe
            ):
                enhanced = self._preprocess(small)

                c2, i2, m2, mi2 = (
                    self.detector.detectBoard(enhanced)
                )

                n2 = 0 if i2 is None else len(i2)

                if n2 > n:
                    corners, ids = c2, i2
                    mcorners, mids = m2, mi2
                    n = n2

        else:
            n, corners, ids, mcorners, mids = (
                self._detect_legacy(small)
            )

        if scale < 1.0:

            if corners is not None:
                corners = (
                    corners.reshape(-1, 1, 2) / scale
                )

            if mcorners:
                mcorners = [
                    np.asarray(c).reshape(-1, 1, 2) / scale
                    for c in mcorners
                ]

        return n, corners, ids, mcorners, mids

    # ----------------------------------------------------------------------- #
    # Coverage and capture
    # ----------------------------------------------------------------------- #

    def _recompute_coverage(self):
        self.coverage[:] = False

        for corners, _ in self.captures:

            for x, y in np.asarray(corners).reshape(-1, 2):

                gx = min(
                    GRID_X - 1,
                    max(
                        0,
                        int(x / self.image_size[0] * GRID_X)
                    )
                )

                gy = min(
                    GRID_Y - 1,
                    max(
                        0,
                        int(y / self.image_size[1] * GRID_Y)
                    )
                )

                self.coverage[gy, gx] = True

    def _capture_latest(self):
        if self.latest_detection is None:
            self.get_logger().warning(
                'No camera detection available yet.'
            )
            return

        corners, ids, n = self.latest_detection

        self._capture(corners, ids, n)

    def _capture(self, corners, ids, n):

        if corners is None or ids is None:
            self.get_logger().warning(
                'No ChArUco board detected in the latest frame.'
            )
            return

        if n < MIN_CORNERS:
            self.get_logger().info(
                f'Only {n} corners detected. '
                f'Need {MIN_CORNERS}+. Move closer or fix lighting.'
            )
            return

        cur = {
            int(i): p
            for i, p in zip(
                np.asarray(ids).reshape(-1),
                np.asarray(corners).reshape(-1, 2)
            )
        }

        for pc, pi in self.captures:

            prev = {
                int(i): p
                for i, p in zip(
                    np.asarray(pi).reshape(-1),
                    np.asarray(pc).reshape(-1, 2)
                )
            }

            common = set(cur) & set(prev)

            if len(common) >= 6 and np.mean([
                np.linalg.norm(cur[k] - prev[k])
                for k in common
            ]) < DUP_PX:

                self.get_logger().info(
                    'Too similar to an earlier view. '
                    'Move or tilt the board first.'
                )
                return

        self.captures.append(
            (corners.copy(), ids.copy())
        )

        self._recompute_coverage()

        self.get_logger().info(
            f'Captured view {len(self.captures)} '
            f'({n} corners). '
            f'Coverage: {self.coverage.mean() * 100:.0f}%'
        )

    def _undo(self):

        if not self.captures:
            self.get_logger().warning(
                'No captured views to undo.'
            )
            return

        self.captures.pop()

        self._recompute_coverage()

        self.get_logger().info(
            f'Undid last view. '
            f'{len(self.captures)} views remaining.'
        )

    # ----------------------------------------------------------------------- #
    # Main loop
    # ----------------------------------------------------------------------- #

    def run(self):

        aborted = False

        fps_acc = 0.0
        fps_n = 0
        last_t = time.perf_counter()

        self.get_logger().info(
            'Waiting for calibration commands...'
        )

        while rclpy.ok() and not self._interrupt_requested:

            rclpy.spin_once(
                self,
                timeout_sec=0.01
            )

            # Process terminal commands.
            command_result = self._process_commands()

            if command_result == 'finish':
                break

            if command_result == 'abort':
                aborted = True
                break

            # File-based commands.
            if os.path.exists('calib_save_now'):
                os.remove('calib_save_now')
                break

            if os.path.exists('calib_abort_now'):
                os.remove('calib_abort_now')
                aborted = True
                break

            # Read the latest ROS image.
            frame = self._read_frame()

            if frame is None:
                continue

            t = time.perf_counter()
            dt = t - last_t
            last_t = t

            if dt < 0.5:
                fps_acc += dt
                fps_n += 1

                if fps_acc >= 1.0:
                    self._measured_fps = fps_n / fps_acc
                    fps_acc = 0.0
                    fps_n = 0

            # Detection only. No GUI operations.
            gray = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2GRAY
            )

            n, corners, ids, mcorners, mids = (
                self._detect(gray)
            )

            self.latest_detection = (
                corners,
                ids,
                n
            )

        # Ctrl+C follows the normal finish/save path.
        if self._interrupt_requested:
            self.get_logger().info(
                'Finishing calibration after Ctrl+C.'
            )

        if not rclpy.ok():
            return

        if aborted:
            self.get_logger().warning(
                f'Aborted. {len(self.captures)} views discarded. '
                'No calibration file written.'
            )
            return

        self.get_logger().info(
            f'Capture loop ended. '
            f'Measured rate: {self._measured_fps:.1f} FPS '
            f'at {self.image_size[0]}x{self.image_size[1]}. '
            f'{len(self.captures)} views captured.'
        )

        self._finish()

    # ----------------------------------------------------------------------- #
    # Calibration logging
    # ----------------------------------------------------------------------- #

    def _write_calibration_log(self, res):

        path = self.log_file

        parent = os.path.dirname(path)

        if parent:
            os.makedirs(parent, exist_ok=True)

        tvecs = np.asarray([
            np.asarray(t).ravel()
            for t in res['tvecs']
        ])

        with open(path, 'w', newline='') as f:

            w = csv.writer(f)

            w.writerow([
                'view',
                'corners',
                'reproj_rms_px',
                'err_x_px',
                'err_y_px',
                'board_x_m',
                'board_y_m',
                'board_z_m',
                'tilt_deg'
            ])

            for j, orig in enumerate(res['kept']):

                n_corner = len(
                    self.captures[orig][1]
                )

                tv = tvecs[j]

                w.writerow([
                    orig + 1,
                    n_corner,
                    f"{res['errs'][j]:.4f}",
                    f"{res['err_x'][j]:.4f}",
                    f"{res['err_y'][j]:.4f}",
                    f'{tv[0]:.4f}',
                    f'{tv[1]:.4f}',
                    f'{tv[2]:.4f}',
                    f"{res['tilts'][j]:.1f}"
                ])

        summary_path = path + '.summary.txt'

        lines = [
            f'Calibration error summary from {self.output}',
            f'image size: {self.image_size[0]}x{self.image_size[1]}',
            f'board: {self.squares_x}x{self.squares_y}, '
            f'square_len {self.square_len:.4f} m, '
            f'marker_len {self.marker_len:.4f} m',
            f'views used: {res["used"]} '
            f'(dropped outliers: {res["dropped"]})',
            f'RMS reprojection error: {res["rms"]:.4f} px',
            f'mean |err_x|: '
            f'{np.mean(np.abs(res["err_x"])):.4f} px',
            f'mean |err_y|: '
            f'{np.mean(np.abs(res["err_y"])):.4f} px',
            f'max per-view reprojection: '
            f'{np.max(res["errs"]):.4f} px',
            f'board tilt: median '
            f'{np.median(res["tilts"]):.1f} deg, '
            f'{int(np.sum(res["tilts"] > 20))} views > 20 deg',
            '',
            f'{"axis":<8}{"mean_m":>12}{"std_m":>12}'
            f'{"min_m":>12}{"max_m":>12}  (board position)'
        ]

        for i, axis in enumerate('xyz'):

            col = tvecs[:, i]

            lines.append(
                f'{axis:<8}{col.mean():>12.4f}'
                f'{col.std():>12.4f}'
                f'{col.min():>12.4f}'
                f'{col.max():>12.4f}'
            )

        lines.append('')
        lines.append(
            'err_x_px / err_y_px are mean absolute '
            'reprojection errors in image pixels.'
        )

        lines.append(
            'board_x/y/z_m are the recovered board position '
            'for each view (metres).'
        )

        with open(summary_path, 'w') as f:
            f.write('\n'.join(lines) + '\n')

        self.get_logger().info(
            f'Saved per-view error log: {path}'
        )

        self.get_logger().info(
            f'Saved calibration summary: {summary_path}'
        )

    # ----------------------------------------------------------------------- #
    # Finish calibration
    # ----------------------------------------------------------------------- #

    def _finish(self):

        if len(self.captures) < 10:
            self.get_logger().error(
                f'Only {len(self.captures)} views. '
                'Need at least 10 (25+ recommended). '
                'Nothing saved.'
            )
            return

        obj_points = []
        img_points = []

        for corners, ids in self.captures:

            o, p = self.board.matchImagePoints(
                corners,
                ids
            )

            if (
                o is not None
                and p is not None
                and len(o) >= 6
            ):

                obj_points.append(
                    np.asarray(o, dtype=np.float32)
                )

                img_points.append(
                    np.asarray(p, dtype=np.float32)
                )

        if len(obj_points) < 10:
            self.get_logger().error(
                'Not enough valid calibration views.'
            )
            return

        self.get_logger().info(
            'Starting camera calibration...'
        )

        res = calibrate(
            obj_points,
            img_points,
            self.image_size
        )

        K = res['K']
        D = res['D']

        self.get_logger().info(
            f"RMS reprojection error: {res['rms']:.3f} px "
            f"(views used {res['used']}, "
            f"dropped {res['dropped']} outliers)"
        )

        self.get_logger().info(
            f"Per-view error: mean {res['errs'].mean():.2f}, "
            f"max {res['errs'].max():.2f} px"
        )

        self.get_logger().info(
            f"Board tilt: median "
            f"{np.median(res['tilts']):.0f} deg, "
            f"{int(np.sum(res['tilts'] > 20))} views > 20 deg"
        )

        self.get_logger().info(
            'camera_matrix:\n' + str(K)
        )

        self.get_logger().info(
            'dist_coeffs: ' + str(D.ravel())
        )

        for warning in sanity_report(
            res,
            self.image_size,
            float(self.coverage.mean())
        ):
            self.get_logger().warning(warning)

        np.savez(
            self.output,
            camera_matrix=K,
            dist_coeffs=D,
            image_size=np.array(self.image_size),
            rms=res['rms']
        )

        self.get_logger().info(
            f'Saved calibration: {self.output}'
        )

        self._write_calibration_log(res)


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #

def main(args=None):

    rclpy.init(args=args)

    node = None

    old_sigint = signal.getsignal(signal.SIGINT)

    def _on_sigint(signum, frame):

        if node is None or node._interrupt_requested:
            raise KeyboardInterrupt

        node.get_logger().warning(
            'Ctrl+C received: finishing calibration and saving...'
        )

        node._interrupt_requested = True

    signal.signal(
        signal.SIGINT,
        _on_sigint
    )

    try:

        node = CalibrateCharucoNode()
        node.run()

    except KeyboardInterrupt:
        pass

    except Exception as exc:

        if node is not None:
            node.get_logger().error(
                f'Error: {exc}'
            )
        else:
            print(
                f'Error: {exc}',
                file=sys.stderr
            )

    finally:

        signal.signal(
            signal.SIGINT,
            old_sigint
        )

        if node is not None:
            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
