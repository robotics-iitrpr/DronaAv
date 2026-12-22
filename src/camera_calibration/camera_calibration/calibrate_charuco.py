#!/usr/bin/env python3
"""ChArUco camera calibration node for the overhead ArUco localization camera.

The calibration algorithm is the tested standalone calibration flow:
OpenCV 4.11 ``CharucoDetector``/``CharucoBoard`` with the legacy pattern,
constrained lens model (k3 fixed, tangential distortion zero), duplicate
rejection, coverage grid, per-view errors, one outlier-pruning pass, tilt
diversity analysis and warn-only sanity checks.

Run with::

    ros2 run camera_calibration calibrate_charuco --ros-args -p camera_index:=2

or with the launch file (also opens qv4l2 for live hardware tuning)::

    ros2 launch camera_calibration camera_calibration.launch.py

Hardware controls are read from/written to the real camera with v4l2-ctl and
saved to a YAML file; values are restored once at startup, never continuously.
"""

import csv
import os
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node

from camera_calibration.paths import find_workspace_root, resolve_project_path
from camera_calibration.v4l2_settings import restore_settings, save_settings

GRID_X, GRID_Y = 4, 3      # coverage map cells
MIN_CORNERS = 12           # corners needed to accept a capture
DUP_PX = 25.0              # mean corner motion below this = duplicate view
MIN_VIEWS = 25


# --------------------------------------------------------------------------- #
# Calibration helpers (kept identical to the supplied working script)
# --------------------------------------------------------------------------- #
def per_view_errors(obj_points, img_points, rvecs, tvecs, K, D):
    errs = []
    for o, i, r, t in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        d = proj.reshape(-1, 2) - i.reshape(-1, 2)
        errs.append(float(np.sqrt(np.mean(np.sum(d ** 2, axis=1)))))
    return np.array(errs)


def per_view_axis_errors(obj_points, img_points, rvecs, tvecs, K, D):
    """Mean absolute reprojection error along image x and y, per view."""
    exs, eys = [], []
    for o, i, r, t in zip(obj_points, img_points, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, D)
        d = proj.reshape(-1, 2) - i.reshape(-1, 2)
        exs.append(float(np.mean(np.abs(d[:, 0]))))
        eys.append(float(np.mean(np.abs(d[:, 1]))))
    return np.array(exs), np.array(eys)


def calibrate(obj_points, img_points, image_size):
    """Calibrate, prune bad views once, recalibrate. Returns a result dict."""
    flags = cv2.CALIB_FIX_K3 | cv2.CALIB_ZERO_TANGENT_DIST
    keep = list(range(len(obj_points)))

    rms, K, D, rv, tv = cv2.calibrateCamera(
        [obj_points[k] for k in keep], [img_points[k] for k in keep],
        image_size, None, None, flags=flags)
    errs = per_view_errors(
        [obj_points[k] for k in keep], [img_points[k] for k in keep], rv, tv, K, D)

    thresh = max(2.0 * float(np.mean(errs)), 1.0)
    good = [k for k, e in zip(keep, errs) if e <= thresh]
    dropped = len(keep) - len(good)
    if dropped and len(good) >= 10:
        keep = good
        rms, K, D, rv, tv = cv2.calibrateCamera(
            [obj_points[k] for k in keep], [img_points[k] for k in keep],
            image_size, None, None, flags=flags)
        errs = per_view_errors(
            [obj_points[k] for k in keep], [img_points[k] for k in keep], rv, tv, K, D)
    else:
        dropped = 0

    tilts = []
    for r in rv:
        R, _ = cv2.Rodrigues(r)
        tilts.append(float(np.degrees(np.arccos(np.clip(abs(R[2, 2]), 0.0, 1.0)))))

    used_obj = [obj_points[k] for k in keep]
    used_img = [img_points[k] for k in keep]
    err_x, err_y = per_view_axis_errors(used_obj, used_img, rv, tv, K, D)

    return dict(rms=float(rms), K=K, D=D, errs=errs, tilts=np.array(tilts),
                dropped=dropped, used=len(keep), kept=keep,
                err_x=err_x, err_y=err_y, tvecs=tv)


def sanity_report(res, image_size, coverage):
    """Warn about suspicious calibration results (does not block saving)."""
    K, D = res['K'], res['D'].ravel()
    w, h = image_size
    warns = []
    if res['rms'] > 0.8:
        warns.append(
            f"RMS {res['rms']:.2f}px is high (want < ~0.5): board not flat / "
            "wrong square size / blur.")
    if abs(K[0, 2] - w / 2) > 0.05 * w or abs(K[1, 2] - h / 2) > 0.05 * h:
        warns.append(
            f"principal point ({K[0, 2]:.0f},{K[1, 2]:.0f}) is far from the "
            f"image centre ({w / 2:.0f},{h / 2:.0f}): usually too little tilt/edge coverage.")
    ratio = K[0, 0] / K[1, 1]
    if abs(ratio - 1.0) > 0.02:
        warns.append(f"fx/fy = {ratio:.3f} (should be ~1.00).")
    if abs(D[0]) > 0.6 or abs(D[1]) > 1.5:
        warns.append(f"distortion k1={D[0]:.2f}, k2={D[1]:.2f} look extreme for a webcam.")
    tilted = int(np.sum(res['tilts'] > 20.0))
    if tilted < max(5, 0.3 * res['used']):
        warns.append(
            f"only {tilted}/{res['used']} views are tilted > 20 deg: tilt the board more "
            "(focal length, hence Z scale, is weakly constrained by frontal views).")
    if coverage < 0.85:
        warns.append(
            f"image coverage {coverage * 100:.0f}%: get the board into every corner/edge region.")
    return warns


def make_charuco_board(squares_x, squares_y, square_len, marker_len, aruco_dict):
    """Build the same board as the supplied script (legacy ID pattern)."""
    if hasattr(cv2.aruco, 'CharucoBoard'):
        board = cv2.aruco.CharucoBoard(
            (int(squares_x), int(squares_y)), float(square_len),
            float(marker_len), aruco_dict)
        # Critical for matching the printed board and pluto_localization IDs.
        if hasattr(board, 'setLegacyPattern'):
            board.setLegacyPattern(True)
    else:  # OpenCV 4.6 fallback
        board = cv2.aruco.CharucoBoard_create(
            int(squares_x), int(squares_y), float(square_len),
            float(marker_len), aruco_dict)
    return board


# --------------------------------------------------------------------------- #
# ROS2 node
# --------------------------------------------------------------------------- #
class CalibrateCharucoNode(Node):
    def __init__(self):
        super().__init__('calibrate_charuco')

        def p(name, default, dtype=None):
            self.declare_parameter(name, default)
            v = self.get_parameter(name).value
            return dtype(v) if dtype is not None else v

        # Camera defaults: /dev/video2 (same overhead camera as localization),
        # V4L2, MJPG, 1280x720 @ 30 fps.
        self.camera_index = p('camera_index', 2, int)
        self.camera_device = p('camera_device', '/dev/video2', str)
        self.backend = p('backend', 'v4l2', str)
        self.image_format = p('image_format', 'MJPG', str).upper()
        self.width = p('width', 1280, int)
        self.height = p('height', 720, int)
        self.target_fps = p('fps', 30, int)

        # Board defaults: 5x7 squares, 40 mm checker squares / 30 mm markers.
        self.squares_x = p('squares_x', 5, int)
        self.squares_y = p('squares_y', 7, int)
        self.square_len = p('square_len', 0.040, float)
        self.marker_len = p('marker_len', 0.030, float)
        self.min_views = p('min_views', MIN_VIEWS, int)
        # Resolve once to absolute paths: calibration must not depend on the
        # directory `ros2 launch` happened to be started from.
        self.output = resolve_project_path(
            p('output', 'config/camera_calibration.npz', str))
        self.log_file = resolve_project_path(
            p('log_file', 'config/camera_calibration_log.csv', str))

        # Real hardware settings (read from v4l2-ctl, never invented here).
        self.camera_settings_file = resolve_project_path(
            p('camera_settings_file', 'config/camera_settings.yaml', str))
        # File triggers live in the workspace root, not the launch directory.
        trigger_dir = find_workspace_root()
        self.save_trigger = os.path.join(trigger_dir, 'calib_save_now')
        self.abort_trigger = os.path.join(trigger_dir, 'calib_abort_now')
        self.save_settings_trigger = os.path.join(
            trigger_dir, 'calib_save_camera_settings_now')
        self.restore_camera_settings = p('restore_camera_settings', True, bool)
        self.save_camera_settings_on_finish = p(
            'save_camera_settings_on_finish', False, bool)

        # Optional detection fallbacks.  The supplied script uses full
        # resolution, raw grayscale + CharucoDetector defaults: that is the
        # primary path.  These only help when detection fails completely.
        self.detect_scale = min(1.0, max(0.25, p('detect_scale', 1.0, float)))
        self.gamma = p('gamma', 1.0, float)
        self.clahe = p('clahe', False, bool)
        # Backwards-compatible parameter names; accepted but no longer used to
        # override hardware.  Use qv4l2 + camera_settings.yaml instead.
        for name, default in (
                ('adaptive_thresh_constant', 3),
                ('min_marker_perimeter_rate', 0.015),
                ('corner_refinement', True),
                ('auto_exposure', -1), ('exposure', -1), ('gain', -1),
                ('power_line_frequency', -1)):
            self.declare_parameter(name, default)

        self.image_format = self.image_format if self.image_format in ('MJPG', 'YUYV') else 'MJPG'

        # --- ChArUco board / detector (OpenCV 4.11 source-of-truth API) ---
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.board = make_charuco_board(
            self.squares_x, self.squares_y, self.square_len,
            self.marker_len, self.aruco_dict)
        self.detector = (cv2.aruco.CharucoDetector(self.board)
                         if hasattr(cv2.aruco, 'CharucoDetector') else None)

        # Restore once.  qv4l2 is started by the launch file after a delay, so
        # this cannot fight with manual GUI changes.
        if self.restore_camera_settings:
            self._restore_camera_settings()

        # --- Camera ---
        self.cap = self._open_camera()

        # Warm up (first MJPG frame is often stale/black).
        frame = None
        for _ in range(30):
            ok, f = self.cap.read()
            if ok and f is not None:
                frame = f
                break
            time.sleep(0.05)
        if frame is None:
            raise RuntimeError(f'No frames from camera {self.camera_index}')

        self.image_size = (frame.shape[1], frame.shape[0])
        if self.image_size != (self.width, self.height):
            self.get_logger().warning(
                f'Requested {self.width}x{self.height}, camera delivers '
                f'{self.image_size[0]}x{self.image_size[1]}. Calibration uses the actual size.')

        self.get_logger().info(
            f'Calibrating at {self.image_size[0]}x{self.image_size[1]} '
            f'({self.image_format}). This MUST equal the localization node resolution.')
        self.get_logger().info(
            f'Board: {self.squares_x}x{self.squares_y}, DICT_4X4_50, '
            f'square {self.square_len * 1000:.0f} mm, marker {self.marker_len * 1000:.0f} mm.')
        self.get_logger().info('Keys: c = capture | u = undo | q = finish & calibrate | ESC = abort')
        self.get_logger().info(
            'If keys do not work: Ctrl+C also saves, or run '
            f'`touch {self.save_trigger}` (`touch {self.abort_trigger}` to discard).')
        self.get_logger().info(
            f'Hardware settings: {self.camera_settings_file}. After tuning in qv4l2, run '
            f'`touch {self.save_settings_trigger}` to save them.')
        self.get_logger().info(
            'Vary distance (about 1 to 2.5 m), TILT the board +-30..45 deg, and cover '
            f'every corner/edge of the image. Aim for {self.min_views}+ views.')

        self.captures = []   # list of (charuco_corners, charuco_ids)
        self._interrupt_requested = False
        self.coverage = np.zeros((GRID_Y, GRID_X), dtype=bool)
        self.dots = np.zeros((self.image_size[1], self.image_size[0], 3), np.uint8)
        self._measured_fps = 0.0

    # ---------------------------- camera settings --------------------------- #
    def _restore_camera_settings(self):
        try:
            result = restore_settings(self.camera_device, self.camera_settings_file)
        except (OSError, RuntimeError) as exc:
            self.get_logger().warning(f'Could not restore camera settings: {exc}')
            return
        if result['missing_file']:
            self.get_logger().info(
                f'No camera settings file at {self.camera_settings_file}; '
                'hardware settings left as they are.')
            return
        self.get_logger().info(
            f'Restored {len(result["applied"])} V4L2 controls from '
            f'{self.camera_settings_file} (once, at startup).')
        for item in result['failed']:
            self.get_logger().warning(f'Could not restore camera control {item}')

    def _save_camera_settings(self):
        try:
            count = save_settings(self.camera_device, self.camera_settings_file)
        except (OSError, RuntimeError) as exc:
            self.get_logger().warning(f'Could not save camera settings: {exc}')
            return
        self.get_logger().info(
            f'Saved {count} real V4L2 controls from {self.camera_device} '
            f'-> {self.camera_settings_file}')

    # ---------------------------- camera ------------------------------------ #
    def _open_camera(self):
        if self.backend == 'v4l2':
            backend = cv2.CAP_V4L2
        elif self.backend == 'dshow':
            backend = cv2.CAP_DSHOW
        elif self.backend == 'any':
            backend = cv2.CAP_ANY
        else:  # auto
            backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_DSHOW
        cap = cv2.VideoCapture(self.camera_index, backend)
        if not cap.isOpened():
            raise RuntimeError(f'Could not open camera index {self.camera_index}')

        # ORDER MATTERS: fourcc first, then resolution.  Setting the resolution
        # first locks some UVC cameras into YUYV and caps 720p at 10 fps.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.image_format))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, float(self.target_fps))
        # Do NOT set CAP_PROP_BUFFERSIZE=1: it halves the rate on the C270.
        return cap

    # ---------------------------- detection --------------------------------- #
    def _preprocess(self, gray):
        proc = gray
        if self.gamma != 1.0:
            lut = np.array([((i / 255.0) ** self.gamma) * 255
                            for i in range(256)]).astype('uint8')
            proc = cv2.LUT(proc, lut)
        if self.clahe:
            proc = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(proc)
        return proc

    def _detect_legacy(self, gray):
        """OpenCV 4.6 fallback; not used with OpenCV 4.11."""
        par = cv2.aruco.DetectorParameters_create()
        par.adaptiveThreshConstant = 3
        par.minMarkerPerimeterRate = 0.015
        mc, mi, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=par)
        if mi is None or len(mi) == 0:
            return 0, None, None, None, None
        n, corners, ids = cv2.aruco.interpolateCornersCharuco(mc, mi, gray, self.board)
        n = int(n or 0)
        if n == 0:
            return 0, None, None, mc, mi
        return n, corners.reshape(-1, 1, 2), ids.reshape(-1, 1), mc, mi

    def _detect(self, gray):
        """Return (count, charuco_corners, ids, marker_corners, marker_ids).

        Coordinates are always full-resolution image pixels.  The primary path
        is exactly the supplied script: CharucoDetector on raw grayscale.
        Gamma/CLAHE and downscaling are only fallbacks if that finds nothing.
        """
        scale = self.detect_scale
        small = gray if scale >= 1.0 else cv2.resize(
            gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)

        if self.detector is not None:
            corners, ids, mcorners, mids = self.detector.detectBoard(small)
            n = 0 if ids is None else len(ids)
            if n == 0 and (self.gamma != 1.0 or self.clahe):
                enhanced = self._preprocess(small)
                c2, i2, m2, mi2 = self.detector.detectBoard(enhanced)
                n2 = 0 if i2 is None else len(i2)
                if n2 > n:
                    corners, ids, mcorners, mids = c2, i2, m2, mi2
                    n = n2
        else:
            n, corners, ids, mcorners, mids = self._detect_legacy(small)

        if scale < 1.0:
            if corners is not None:
                corners = corners.reshape(-1, 1, 2) / scale
            if mcorners:
                mcorners = [np.asarray(c).reshape(-1, 1, 2) / scale for c in mcorners]
        return n, corners, ids, mcorners, mids

    # ---------------------------- display ----------------------------------- #
    def _recompute_coverage(self):
        self.coverage[:] = False
        self.dots[:] = 0
        for c, _ in self.captures:
            for x, y in np.asarray(c).reshape(-1, 2):
                cv2.circle(self.dots, (int(x), int(y)), 3, (0, 160, 0), -1)
                gx = min(GRID_X - 1, max(0, int(x / self.image_size[0] * GRID_X)))
                gy = min(GRID_Y - 1, max(0, int(y / self.image_size[1] * GRID_Y)))
                self.coverage[gy, gx] = True

    def _draw_display(self, frame, corners, n, mcorners, mids):
        disp = cv2.addWeighted(frame, 1.0, self.dots, 0.8, 0)
        if mcorners and mids is not None:
            cv2.aruco.drawDetectedMarkers(disp, mcorners, mids)
        if n > 0:
            for x, y in np.asarray(corners).reshape(-1, 2):
                cv2.circle(disp, (int(x), int(y)), 4, (0, 255, 255), -1)

        for gx in range(GRID_X):
            for gy in range(GRID_Y):
                x0, x1 = gx * self.image_size[0] // GRID_X, (gx + 1) * self.image_size[0] // GRID_X
                y0, y1 = gy * self.image_size[1] // GRID_Y, (gy + 1) * self.image_size[1] // GRID_Y
                col = (0, 200, 0) if self.coverage[gy, gx] else (0, 0, 220)
                cv2.rectangle(disp, (x0 + 2, y0 + 2), (x1 - 2, y1 - 2), col, 1)

        cv2.putText(
            disp,
            f'views {len(self.captures)}/{self.min_views} | corners {n} | '
            f'coverage {self.coverage.mean() * 100:.0f}% (red cells = empty) | '
            f'fps {self._measured_fps:.0f}',
            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        return disp

    # ---------------------------- main loop --------------------------------- #
    def run(self):
        cv2.namedWindow('ChArUco calibration', cv2.WINDOW_AUTOSIZE)
        aborted = False
        fps_acc, fps_n, last_t = 0.0, 0, time.perf_counter()
        try:
            while rclpy.ok() and not self._interrupt_requested:
                ok, frame = self.cap.read()
                if not ok or frame is None:
                    continue
                t = time.perf_counter()
                dt = t - last_t
                last_t = t
                if dt < 0.5:
                    fps_acc += dt
                    fps_n += 1
                    if fps_acc >= 1.0:
                        self._measured_fps = fps_n / fps_acc
                        fps_acc, fps_n = 0.0, 0

                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                n, corners, ids, mcorners, mids = self._detect(gray)
                disp = self._draw_display(frame, corners, n, mcorners, mids)
                cv2.imshow('ChArUco calibration', disp)
                key = cv2.waitKey(1) & 0xFF

                if key == ord('c'):
                    self._capture(corners, ids, n)
                elif key == ord('u'):
                    if self.captures:
                        self.captures.pop()
                        self._recompute_coverage()
                        self.get_logger().info(f'Undid last view ({len(self.captures)} left)')
                elif key == ord('q'):
                    break
                elif key == 27:  # ESC: quit without calibrating / saving
                    aborted = True
                    break

                # Fallback file triggers when the OpenCV window lacks focus.
                if os.path.exists(self.save_settings_trigger):
                    os.remove(self.save_settings_trigger)
                    self._save_camera_settings()
                if os.path.exists(self.save_trigger):
                    os.remove(self.save_trigger)
                    break
                if os.path.exists(self.abort_trigger):
                    os.remove(self.abort_trigger)
                    aborted = True
                    break
        finally:
            self.cap.release()
            cv2.destroyAllWindows()

        # On SIGTERM rclpy's context is already shut down, so logging here
        # would produce "publisher's context is invalid" noise.
        if rclpy.ok():
            if aborted:
                self.get_logger().info(
                    f'Aborted. {len(self.captures)} views discarded; no file written.')
            else:
                self.get_logger().info(
                    f'Capture loop ended. Measured rate: {self._measured_fps:.1f} fps '
                    f'at {self.image_size[0]}x{self.image_size[1]} '
                    f'({len(self.captures)} views captured).')
                if self.save_camera_settings_on_finish:
                    self._save_camera_settings()
                self._finish()

    def _capture(self, corners, ids, n):
        if n < MIN_CORNERS:
            self.get_logger().info(
                f'Only {n} corners (need {MIN_CORNERS}+). Move closer / fix lighting.')
            return
        cur = {int(i): p for i, p in zip(
            np.asarray(ids).reshape(-1), np.asarray(corners).reshape(-1, 2))}
        for pc, pi in self.captures:
            prev = {int(i): p for i, p in zip(
                np.asarray(pi).reshape(-1), np.asarray(pc).reshape(-1, 2))}
            common = set(cur) & set(prev)
            if len(common) >= 6 and np.mean(
                    [np.linalg.norm(cur[k] - prev[k]) for k in common]) < DUP_PX:
                self.get_logger().info(
                    'Too similar to an earlier view: move/tilt the board first.')
                return
        self.captures.append((corners.copy(), ids.copy()))
        self._recompute_coverage()
        self.get_logger().info(f'Captured view {len(self.captures)} ({n} corners)')

    def _write_calibration_log(self, res):
        """Write per-view reprojection errors and board pose for post-check."""
        path = self.log_file
        parent = os.path.dirname(path)
        if parent:
            os.makedirs(parent, exist_ok=True)

        tvecs = np.asarray([np.asarray(t).ravel() for t in res['tvecs']])
        with open(path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow([
                'view', 'corners', 'reproj_rms_px', 'err_x_px', 'err_y_px',
                'board_x_m', 'board_y_m', 'board_z_m', 'tilt_deg',
            ])
            for j, orig in enumerate(res['kept']):
                n_corner = 0 if self.captures[orig][1] is None else len(self.captures[orig][1])
                tv = tvecs[j]   # object points are in metres, so tvec is metres
                w.writerow([
                    orig + 1, n_corner,
                    f"{res['errs'][j]:.4f}",
                    f"{res['err_x'][j]:.4f}",
                    f"{res['err_y'][j]:.4f}",
                    f'{tv[0]:.4f}', f'{tv[1]:.4f}', f'{tv[2]:.4f}',
                    f"{res['tilts'][j]:.1f}",
                ])

        summary_path = path + '.summary.txt'
        lines = [
            f'calibration error summary from {self.output}',
            f'image size: {self.image_size[0]}x{self.image_size[1]}',
            f'board: {self.squares_x}x{self.squares_y}, '
            f'square_len {self.square_len:.4f} m, marker_len {self.marker_len:.4f} m',
            f'views used: {res["used"]} (dropped outliers: {res["dropped"]})',
            f'RMS reprojection error: {res["rms"]:.4f} px',
            f'mean |err_x|: {np.mean(np.abs(res["err_x"])):.4f} px',
            f'mean |err_y|: {np.mean(np.abs(res["err_y"])):.4f} px',
            f'max per-view reprojection: {np.max(res["errs"]):.4f} px',
            f'board tilt: median {np.median(res["tilts"]):.1f} deg, '
            f'{int(np.sum(res["tilts"] > 20))} views > 20 deg',
            '',
            f'{"axis":<8}{"mean_m":>12}{"std_m":>12}{"min_m":>12}{"max_m":>12}  (board position)',
        ]
        for i, axis in enumerate('xyz'):
            col = tvecs[:, i]
            lines.append(
                f'{axis:<8}{col.mean():>12.4f}{col.std():>12.4f}'
                f'{col.min():>12.4f}{col.max():>12.4f}')
        lines.append('')
        lines.append('err_x_px / err_y_px are mean absolute reprojection errors in image pixels.')
        lines.append('board_x/y/z_m are the recovered board position for each view (metres).')
        with open(summary_path, 'w') as f:
            f.write('\n'.join(lines) + '\n')

        self.get_logger().info(f'Saved per-view error log: {path}')
        self.get_logger().info(f'Saved calibration summary: {summary_path}')

    def _finish(self):
        if len(self.captures) < 10:
            self.get_logger().error(
                f'Only {len(self.captures)} views: need at least 10 (25+ recommended). Nothing saved.')
            return

        obj_points, img_points = [], []
        for c, ids in self.captures:
            # Exactly the supplied script: let the board map detected corner IDs
            # to object points.  Do not reimplement the Charuco ID ordering.
            o, p = self.board.matchImagePoints(c, ids)
            if o is not None and p is not None and len(o) >= 6:
                obj_points.append(np.asarray(o, dtype=np.float32))
                img_points.append(np.asarray(p, dtype=np.float32))

        if len(obj_points) < 10:
            self.get_logger().error('Not enough valid calibration views.')
            return

        res = calibrate(obj_points, img_points, self.image_size)
        K, D = res['K'], res['D']

        self.get_logger().info(
            f"RMS reprojection error: {res['rms']:.3f} px "
            f"(views used {res['used']}, dropped {res['dropped']} outliers)")
        self.get_logger().info(
            f"Per-view error: mean {res['errs'].mean():.2f}, max {res['errs'].max():.2f} px")
        self.get_logger().info(
            f"Board tilt: median {np.median(res['tilts']):.0f} deg, "
            f"{int(np.sum(res['tilts'] > 20))} views > 20 deg")
        self.get_logger().info('camera_matrix:\n' + str(K))
        self.get_logger().info('dist_coeffs: ' + str(D.ravel()))

        for w in sanity_report(res, self.image_size, float(self.coverage.mean())):
            self.get_logger().warning(w)

        parent = os.path.dirname(self.output)
        if parent:
            os.makedirs(parent, exist_ok=True)
        np.savez(self.output, camera_matrix=K, dist_coeffs=D,
                 image_size=np.array(self.image_size), rms=res['rms'])
        self.get_logger().info(f'Saved {self.output}')
        self._write_calibration_log(res)


def main(args=None):
    rclpy.init(args=args)
    node = None
    old_sigint = signal.getsignal(signal.SIGINT)

    # rclpy's default SIGINT handler shuts down the context immediately, which
    # used to lose every capture.  Just flag the loop instead; the normal
    # q/save path then runs on the way out.
    def _on_sigint(signum, frame):
        if node is None or node._interrupt_requested:
            raise KeyboardInterrupt  # second Ctrl+C forces an immediate exit
        node.get_logger().warn('Ctrl+C received: saving captures before exit...')
        node._interrupt_requested = True

    signal.signal(signal.SIGINT, _on_sigint)
    try:
        node = CalibrateCharucoNode()
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().error(f'Error: {exc}')
        else:
            print(f'Error: {exc}', file=sys.stderr)
    finally:
        signal.signal(signal.SIGINT, old_sigint)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
