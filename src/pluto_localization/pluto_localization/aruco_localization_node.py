#!/usr/bin/env python3
"""Overhead-camera ArUco localization node for Pluto drones.

Tracks the marker on the drone with a ceiling-mounted camera, converts its pose
into a floor-aligned world frame (metres, +Z up) and publishes it as
nav_msgs/msg/Odometry on /d{drone_id}_odom for pluto_trajectory_controller.

It also listens to /d{drone_id}_trajectory_setpoint (to overlay the planner's
target on the camera view) and /d{drone_id}_armed, and can publish
std_msgs/Bool on /d{drone_id}_arm from the camera window (a = arm, k = disarm),
as well as std_msgs/Empty on /d{drone_id}_land when SPACE or h is pressed.

Derived from aruco_pose_floor.py (same detection, filtering and floor calibration).
"""

import json
import math
import os
import sys
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, Empty, String

from camera_calibration.paths import resolve_project_path

try:
    from cv_bridge import CvBridge
except ImportError:
    CvBridge = None

# ==========================================
# Tuning (units: centimetres inside this file, metres on the ROS topics)
# ==========================================
ARUCO_DICT = cv2.aruco.DICT_4X4_50

FILTER_LEN = 5                 # raw samples retained solely for HUD hold-still jitter readout
SAMPLE_FRAMES = 30             # frames averaged for each floor calibration point (per tag)
SAMPLE_TIMEOUT_S = 6.0         # give up on tags that did not collect SAMPLE_FRAMES in this time
SAMPLE_MAX_SPREAD_CM = 1.0     # warn when a tag moved more than this while being sampled
SAMPLE_REJECT_SPREAD_CM = 2.0  # reject floor sample if hold-still noise exceeds this (cm)
FLOOR_MAX_TILT_DEG = 25.0      # reject floor fit tilted farther than this from vertical (deg)
FLOOR_MAX_RMS_CM = 2.0         # reject floor fit whose residual RMS exceeds this (cm)
KF_ACCEL_STD_CMS = 450.0       # constant-velocity KF process accel noise std (cm/s^2)
KF_MEAS_XY_CM = 0.5            # XY solvePnP measurement noise std (cm)
KF_MEAS_Z_CM = 2.0             # Z (depth) solvePnP measurement noise std (cm; larger than XY)
SPEED_DEADBAND_CMS = 3.0       # on-screen speed readout only; NOT applied to the published velocity
JUMP_RESET_CM = 30.0           # step-to-step jump bigger than this = real discontinuity, restart filter
MAX_JUMP_CM = 45.0             # a single-frame jump this big is treated as a bad pose and skipped ...
MAX_CONSEC_REJECTS = 5         # ... for at most this many frames in a row, then accepted as real
MAX_REPROJ_PX = 3.0            # reject frames whose pose fits the corners badly
MAX_PUB_SPEED_MS = 3.0         # published velocity is clipped to +/- this per axis (m/s)
LOST_TIMEOUT_S = 0.5
EDGE_MARGIN_PX = 60            # warn when the tag gets this close to the image border (half a tag = lost tag)

ARM_ODOM_MAX_AGE_S = 0.15      # refuse to arm unless /dN_odom was published this recently
SETPOINT_MAX_AGE_S = 1.0       # hide the setpoint overlay if the planner went quiet
FULL_SCAN_PERIOD_S = 0.5       # with ROI tracking, full-frame scan this often to (re)find untracked tags


def rotation_angle_between(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return np.arccos(np.clip(c, -1.0, 1.0))


def _resolve_repo_config_path(path):
    """Resolve a calibration/config file independently of the CWD."""
    return resolve_project_path(path, default_subdir='config')


def load_camera_calibration(path):
    """Load the NPZ written by camera_calibration and return (K, D, size).

    ``size`` is the (width, height) stored in the calibration file, or None for
    older NPZ files.  Validating the matrices here avoids silently running the
    localizer with a mismatched camera model.
    """
    calib_path = _resolve_repo_config_path(path)
    try:
        calib = np.load(calib_path)
        K = np.asarray(calib['camera_matrix'], dtype=np.float64)
        D = np.asarray(calib['dist_coeffs'], dtype=np.float64).ravel()
    except (OSError, KeyError) as exc:
        raise RuntimeError(
            f"Cannot load camera calibration '{calib_path}' (cwd: {os.getcwd()}): {exc}. "
            "Set 'calibration_file' explicitly or point DRONAAV_ROOT at the workspace.") from exc

    if K.shape != (3, 3):
        raise RuntimeError(f'{calib_path}: camera_matrix must be 3x3, got {K.shape}')
    if D.size not in (4, 5, 8, 12, 14):
        raise RuntimeError(
            f'{calib_path}: unsupported dist_coeffs length {D.size}')

    size = None
    if 'image_size' in calib.files:
        values = np.asarray(calib['image_size']).ravel()
        if values.size >= 2:
            size = (int(values[0]), int(values[1]))
    return K, D.reshape(1, -1), size, calib_path


# ==========================================
# Threaded camera (latest frame only)
# ==========================================
class LatestFrameCamera:
    def __init__(self, index, w, h, fps=30, image_format='MJPG'):
        backend = cv2.CAP_V4L2 if sys.platform.startswith('linux') else cv2.CAP_DSHOW
        self.cap = cv2.VideoCapture(index, backend)
        # FourCC before resolution: otherwise some UVC cameras lock to YUYV.
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*image_format))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        # Hardware exposure/gain/brightness are applied via config/camera_settings.yaml (v4l2-ctl).
        self.lock = threading.Lock()
        self.frame = None
        self.new = False
        self.running = True
        self.cap_count = 0
        self.ts = 0.0
        self.read_ts = 0.0
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def opened(self):
        return self.cap.isOpened()

    def start(self):
        self.thread.start()

    def _loop(self):
        while self.running:
            ret, f = self.cap.read()
            if ret and f is not None:
                with self.lock:
                    self.frame = f
                    self.new = True
                    self.cap_count += 1
                    self.ts = time.perf_counter()

    def read(self):
        with self.lock:
            if not self.new:
                return None
            self.new = False
            self.read_ts = self.ts
            return self.frame

    def release(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=1)
        self.cap.release()


class RosTopicCamera:
    """Latest-frame camera adapter reading from a ROS 2 sensor_msgs/Image topic (Docker/Airlink)."""

    def __init__(self, node: Node, topic: str = '/camera/image_raw'):
        self.node = node
        self.topic = topic
        self.bridge = CvBridge() if CvBridge is not None else None
        self.lock = threading.Lock()
        self.frame = None
        self.new = False
        self.cap_count = 0
        self.ts = 0.0
        self.read_ts = 0.0
        self.subscription = self.node.create_subscription(
            Image, topic, self._image_cb, qos_profile_sensor_data
        )

    def _decode_image(self, msg: Image):
        if self.bridge is not None:
            try:
                return self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            except Exception:
                pass
        enc = str(msg.encoding).lower()
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if enc in ('bgr8', 'rgb8'):
            img = buf.reshape((msg.height, msg.width, 3))
            return img[:, :, ::-1].copy() if enc == 'rgb8' else img.copy()
        if enc in ('mono8', '8uc1'):
            gray = buf.reshape((msg.height, msg.width))
            return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        return None

    def _image_cb(self, msg: Image):
        img = self._decode_image(msg)
        if img is None:
            return
        with self.lock:
            self.frame = img
            self.new = True
            self.cap_count += 1
            self.ts = time.perf_counter()

    def opened(self):
        return True

    def start(self):
        pass

    def read(self):
        with self.lock:
            if not self.new:
                return None
            self.new = False
            self.read_ts = self.ts
            return self.frame

    def release(self):
        try:
            self.node.destroy_subscription(self.subscription)
        except Exception:
            pass


# ==========================================
# Per-marker track (constant-velocity Kalman filter on tvec = x, y, z in cm, camera frame)
# ==========================================
class Track:
    def __init__(self):
        self.hist = deque(maxlen=FILTER_LEN)
        self.x = None                    # state [px, py, pz, vx, vy, vz] (cm, cm/s)
        self.P = None                    # 6x6 covariance
        self.last_raw = None
        self.last_ts = None
        self.t = None
        self.v = None                    # velocity in camera frame, cm/s
        self.R = None
        self.yaw_world = None            # smoothed drone nose yaw in world frame (rad, CCW from +X)
        self.last_seen = 0.0
        self.reproj = 0.0
        self.jitter = np.zeros(3)
        self.rejects = 0

    def reset(self):
        self.hist.clear()
        self.x = None
        self.P = None
        self.last_raw = None
        self.last_ts = None
        self.t = None
        self.v = None
        self.yaw_world = None

    def predict_pos(self, ts):
        """Extrapolate marker camera-frame position (cm) to timestamp ts for ROI cropping."""
        if self.x is None or self.last_ts is None:
            return None
        dt = min(max(float(ts - self.last_ts), 0.0), 0.25)
        return self.x[:3] + self.x[3:6] * dt

    def update(self, t_cm, R, reproj, ts):
        # Reset after a tracking gap or real step-to-step discontinuity (comparing against raw sample
        # avoids false resets during fast flight).
        if self.last_ts is not None and (
            (ts - self.last_ts) > LOST_TIMEOUT_S
            or np.linalg.norm(t_cm - self.last_raw) > JUMP_RESET_CM
        ):
            self.reset()

        t_cm = np.asarray(t_cm, dtype=np.float64)
        self.hist.append(t_cm.copy())
        self.jitter = np.std(np.array(self.hist), axis=0) if len(self.hist) > 2 else np.zeros(3)

        if self.x is None:
            self.x = np.array([t_cm[0], t_cm[1], t_cm[2], 0.0, 0.0, 0.0], dtype=np.float64)
            self.P = np.diag([1.0, 1.0, 4.0, 1e4, 1e4, 1e4])
            self.t = self.x[:3].copy()
            self.v = self.x[3:6].copy()
        else:
            dt = max(1e-3, min(float(ts - self.last_ts), 0.5))
            F = np.eye(6, dtype=np.float64)
            F[0:3, 3:6] = dt * np.eye(3, dtype=np.float64)

            q = KF_ACCEL_STD_CMS ** 2
            Q = np.zeros((6, 6), dtype=np.float64)
            q_pp = 0.25 * (dt ** 4) * q
            q_pv = 0.5 * (dt ** 3) * q
            q_vv = (dt ** 2) * q
            for ax in range(3):
                Q[ax, ax] = q_pp
                Q[ax, ax + 3] = q_pv
                Q[ax + 3, ax] = q_pv
                Q[ax + 3, ax + 3] = q_vv

            x_pred = F @ self.x
            P_pred = F @ self.P @ F.T + Q

            R_meas = np.diag([KF_MEAS_XY_CM ** 2, KF_MEAS_XY_CM ** 2, KF_MEAS_Z_CM ** 2])
            y = t_cm - x_pred[:3]
            S = P_pred[:3, :3] + R_meas
            K = P_pred[:, :3] @ np.linalg.inv(S)

            I_KH = np.eye(6, dtype=np.float64)
            I_KH[:, :3] -= K
            self.x = x_pred + K @ y
            # Joseph form keeps covariance symmetric and positive semi-definite
            self.P = I_KH @ P_pred @ I_KH.T + K @ R_meas @ K.T
            self.t = self.x[:3].copy()
            self.v = self.x[3:6].copy()

        self.last_raw = t_cm.copy()
        self.last_ts = float(ts)
        self.R = R
        self.reproj = reproj
        self.last_seen = time.time()


# ==========================================
# Geometry helpers
# ==========================================
def fit_plane(points):
    """Fit the floor plane to marker positions (camera frame, cm) recorded with the drone on the floor."""
    P = np.array(points)
    c = P.mean(axis=0)
    _, _, Vt = np.linalg.svd(P - c)
    n = Vt[-1]
    if n @ (-c) < 0:              # normal points UP = toward the ceiling camera
        n = -n
    rms = float(np.sqrt(np.mean(((P - c) @ n) ** 2)))
    ex = np.array([1.0, 0.0, 0.0]) - n * n[0]   # camera x-axis projected on the floor
    ex_norm = float(np.linalg.norm(ex))
    if ex_norm < 1e-6:
        ex = np.array([0.0, 1.0, 0.0]) - n * n[1]
        ex_norm = float(np.linalg.norm(ex))
    ex /= ex_norm
    ey = np.cross(n, ex)
    origin = P[0] - ((P[0] - c) @ n) * n        # first point, snapped onto the plane
    tilt = float(np.degrees(np.arccos(np.clip(abs(n[2]), -1, 1))))
    return dict(n=n, ex=ex, ey=ey, origin=origin, rms=rms, count=len(P), tilt=tilt)


def floor_plane_rejection_reason(
    plane,
    max_tilt_deg=FLOOR_MAX_TILT_DEG,
    max_rms_cm=FLOOR_MAX_RMS_CM,
):
    """Return a rejection reason string if the fitted floor plane fails sanity checks, else None."""
    if plane is None:
        return None
    tilt = float(plane['tilt'])
    rms = float(plane['rms'])
    if not math.isfinite(tilt) or not math.isfinite(rms):
        return 'non-finite fit'
    if tilt > float(max_tilt_deg):
        return f'tilt {tilt:.1f} deg > {float(max_tilt_deg):.1f} deg'
    if rms > float(max_rms_cm):
        return f'RMS {rms:.2f} cm > {float(max_rms_cm):.2f} cm'
    return None


def estimate_pose(img_pts, prev_R, obj_points, camera_matrix, dist_coeffs):
    """Pose of a square marker (same corner model as estimatePoseSingleMarkers)."""
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        obj_points, img_pts, camera_matrix, dist_coeffs,
        flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if n == 0:
        return None
    errs = np.array(errs).flatten()

    cands = []
    for k in range(n):
        R, _ = cv2.Rodrigues(rvecs[k])
        t = tvecs[k].flatten()
        if t[2] > 0 and float(R[:, 2] @ t) < 0:   # marker must face the camera
            cands.append((errs[k], rvecs[k], tvecs[k], R))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])

    chosen = cands[0]
    if len(cands) > 1 and cands[1][0] > 1e-9 and cands[0][0] / cands[1][0] > 0.5 and prev_R is not None:
        chosen = min(cands, key=lambda c: rotation_angle_between(c[3], prev_R))

    _, rvec, tvec, _ = chosen
    proj, _ = cv2.projectPoints(obj_points, rvec, tvec, camera_matrix, dist_coeffs)
    reproj = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - img_pts) ** 2, axis=1))))
    return rvec, tvec, reproj


# ==========================================
# Node
# ==========================================
class ArucoLocalization(Node):
    """Publishes /d{drone_id}_odom from an overhead ArUco camera."""

    def __init__(self):
        super().__init__('aruco_localization')

        self.declare_parameter('drone_id', 1)
        self.declare_parameter('marker_id', -1)             # -1 = the only marker in view
        self.declare_parameter('drone_ids', '')             # optional CSV e.g. '1,2,3,4' (defaults 1..N if marker_ids set)
        self.declare_parameter('marker_ids', '')            # optional CSV e.g. '0,1,2,3' -> /d1..d4_odom
        self.declare_parameter('marker_size_cm', 8.5)       # outer black square (cm), matches launch/docs
        self.declare_parameter('camera_index', 2)
        self.declare_parameter('camera_topic', '')          # if non-empty (e.g. '/camera/image_raw'), subscribe instead of V4L2
        self.declare_parameter('frame_width', 1280)         # MUST match the calibration resolution
        self.declare_parameter('frame_height', 720)
        self.declare_parameter('fps', 30)
        self.declare_parameter('image_format', 'MJPG')
        self.declare_parameter('calibration_file', 'config/camera_calibration.npz')
        self.declare_parameter('camera_device', '')
        self.declare_parameter('camera_settings_file', 'config/camera_settings.yaml')
        self.declare_parameter('restore_camera_settings', True)
        self.declare_parameter('use_calibration_resolution', True)
        self.declare_parameter('north_angle_deg', 0.0)      # Magnetic North, measured from floor +X, CCW from above
        self.declare_parameter('marker_nose_deg', 90.0)     # Physical nose angle CCW from ArUco +X (90 = tag top +Y)
        self.declare_parameter('floor_calibration_file', 'floor_calibration.json')
        self.declare_parameter('detect_scale', 1.0)         # lower (0.75 / 0.5) only if too slow
        self.declare_parameter('roi_size_px', 220)          # crop around KF-predicted tag (<=0 disables ROI)
        self.declare_parameter('display_scale', 0.5)
        self.declare_parameter('headless', False)           # True skips cv2.imshow (auto-enabled if DISPLAY unset)
        self.declare_parameter('debug_image_fps', 15.0)     # /overhead_camera/aruco_debug JPEG stream cap
        self.declare_parameter('corner_refine', 'apriltag')  # 'apriltag' (parallel ROI line-fit, least z noise) or 'subpix'

        self.drone_id = int(self.get_parameter('drone_id').value)
        self.marker_id = int(self.get_parameter('marker_id').value)
        self.drone_ids, self.marker_ids = self._parse_drone_marker_map(
            str(self.get_parameter('drone_ids').value),
            str(self.get_parameter('marker_ids').value),
        )
        self.marker_to_drone = dict(zip(self.marker_ids, self.drone_ids))
        self.drone_to_marker = dict(zip(self.drone_ids, self.marker_ids))
        self.drone_ids = list(self.drone_ids)
        self.marker_ids = list(self.marker_ids)
        self.multi_marker_mode = bool(
            str(self.get_parameter('drone_ids').value).strip()
            or str(self.get_parameter('marker_ids').value).strip())
        self.drone_id = self.drone_ids[0]
        self.marker_id = self.marker_ids[0] if self.marker_ids else self.marker_id
        self.selected_drone_id = self.drone_id
        self.camera_index = int(self.get_parameter('camera_index').value)
        self.camera_topic = str(self.get_parameter('camera_topic').value or '').strip()
        self.frame_w = int(self.get_parameter('frame_width').value)
        self.frame_h = int(self.get_parameter('frame_height').value)
        self.fps = int(self.get_parameter('fps').value)
        self.image_format = str(self.get_parameter('image_format').value).upper()
        raw_camera_device = str(self.get_parameter('camera_device').value or '').strip()
        self.camera_device = (
            raw_camera_device if raw_camera_device else f'/dev/video{self.camera_index}'
        )
        self.camera_settings_file = _resolve_repo_config_path(
            str(self.get_parameter('camera_settings_file').value))
        self.restore_camera_settings = bool(
            self.get_parameter('restore_camera_settings').value)
        self.use_calibration_resolution = bool(
            self.get_parameter('use_calibration_resolution').value)
        self.detect_scale = float(self.get_parameter('detect_scale').value)
        self.roi_size_px = int(self.get_parameter('roi_size_px').value)
        self.display_scale = float(self.get_parameter('display_scale').value)
        self.headless = bool(self.get_parameter('headless').value) or (
            sys.platform.startswith('linux') and not os.environ.get('DISPLAY')
        )
        self.debug_image_fps = max(1.0, float(self.get_parameter('debug_image_fps').value))
        self.marker_nose_deg = float(self.get_parameter('marker_nose_deg').value)
        # Keep the floor file at the workspace root (where existing installs
        # already keep it) even when the launch was started elsewhere.
        self.floor_calib_file = resolve_project_path(
            str(self.get_parameter('floor_calibration_file').value),
            default_subdir='',
        )
        phi = math.radians(float(self.get_parameter('north_angle_deg').value))
        self.cphi, self.sphi = math.cos(phi), math.sin(phi)

        if not hasattr(cv2.aruco, 'ArucoDetector'):
            raise RuntimeError(
                f'OpenCV {cv2.__version__} has no cv2.aruco.ArucoDetector. '
                'Install OpenCV >= 4.7 with aruco (pip install opencv-contrib-python).')

        # --- camera calibration ---
        self.camera_matrix, self.dist_coeffs, calib_size, calib_path = load_camera_calibration(
            self.get_parameter('calibration_file').value)
        if calib_size is not None:
            if calib_size != (self.frame_w, self.frame_h):
                self.get_logger().warning(
                    f'Calibration was saved at {calib_size[0]}x{calib_size[1]} but '
                    f'frame_width/frame_height were {self.frame_w}x{self.frame_h}. '
                    'Using the calibration resolution.')
            if self.use_calibration_resolution:
                self.frame_w, self.frame_h = calib_size
        else:
            self.get_logger().warning(
                f'{calib_path} has no image_size; using frame_width/frame_height '
                f'({self.frame_w}x{self.frame_h}).')

        half = float(self.get_parameter('marker_size_cm').value) / 2.0
        self.half = half
        # Marker corners in marker units (cm) -> tvec comes out directly in cm
        self.obj_points = np.array([
            [-half,  half, 0],   # Top-Left
            [half,  half, 0],    # Top-Right
            [half, -half, 0],    # Bottom-Right
            [-half, -half, 0],   # Bottom-Left
        ], dtype=np.float32)

        # Corner refinement drives z noise (depth comes from the tag's apparent size). AprilTag-style
        # line fitting is more stable than cornerSubPix; it needs full-res detection (detect_scale 1.0).
        self.builtin_refine = (str(self.get_parameter('corner_refine').value).lower() == 'apriltag'
                               and self.detect_scale == 1.0)
        # Keep full-frame acquisition scan fast (NONE + cornerSubPix on detected corners) so missing tags never stall the loop
        self.detector = self._make_detector(min_perim_rate=0.02, use_apriltag=False, is_roi=False)
        roi_perim = 0.02 * max(self.frame_w, self.frame_h) / max(self.roi_size_px, 1) if self.roi_size_px > 0 else 0.05
        self.roi_detector = (
            self._make_detector(min_perim_rate=min(roi_perim, 0.2), use_apriltag=self.builtin_refine, is_roi=True)
            if self.roi_size_px > 0
            else None
        )
        max_roi_workers = min(4, max(2, len(self.marker_ids) if self.marker_ids else 4))
        self._roi_detectors = (
            [
                self._make_detector(min_perim_rate=min(roi_perim, 0.2), use_apriltag=self.builtin_refine, is_roi=True)
                for _ in range(max_roi_workers)
            ]
            if (self.roi_size_px > 0 and self.builtin_refine)
            else []
        )
        self._roi_executor = (
            ThreadPoolExecutor(max_workers=max_roi_workers, thread_name_prefix='aruco_roi')
            if (self.roi_size_px > 0 and self.builtin_refine)
            else None
        )
        self.subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.001)

        # --- state ---
        self.tracks = {}
        self.plane = None          # dict(n, ex, ey, origin, rms, count, tilt)
        self.floor_fit_error = None  # rejection reason when a fit fails tilt/RMS sanity checks
        self.cal_points = []       # marker positions (camera frame, cm) with the drones resting on the floor
        self.cal_tags = []         # ArUco id of each calibration point (parallel to cal_points)
        self.cal_batches = []      # points added per P press, so U undoes one whole press
        self.sampling = False
        self.sample_bufs = {}      # marker id -> raw positions collected during the current P press
        self.sample_deadline = 0.0
        # per-drone overlay state (world frame, cm)
        self.sp_pos_cm = {d: None for d in self.drone_ids}          # latest planner setpoint
        self.sp_wall = {d: 0.0 for d in self.drone_ids}
        self.sp_trail = {d: deque(maxlen=600) for d in self.drone_ids}
        self.actual_trail = {d: deque(maxlen=600) for d in self.drone_ids}
        self.planned_path_cm = {d: None for d in self.drone_ids}
        self._last_full_scan = 0.0
        self.armed_status = {drone_id: False for drone_id in self.drone_ids}
        self.fullscreen = False
        self.circle_center_m = (0.0, 0.0)
        self.pick_center_mode = False
        self._hover_canvas_pt = None
        self._btn_set_center_rect = None
        self._btn_reset_center_rect = None
        self.last_pub_wall = {drone_id: 0.0 for drone_id in self.drone_ids}
        self.pub_count = {drone_id: 0 for drone_id in self.drone_ids}
        self.pub_hz = {drone_id: 0.0 for drone_id in self.drone_ids}
        self.cam = None
        self._last_warn = {}
        self.diag = self._new_diag()
        self.diag_t = time.time()

        # --- ROS interfaces ---
        self.pub_odom = {}
        self.pub_arm = {}
        self.pub_land = {}
        self.arm_subscriptions = []
        for drone_id in self.drone_ids:
            prefix = f'/d{drone_id}'
            self.pub_odom[drone_id] = self.create_publisher(Odometry, f'{prefix}_odom', 10)
            self.pub_arm[drone_id] = self.create_publisher(Bool, f'{prefix}_arm', 10)
            self.pub_land[drone_id] = self.create_publisher(Empty, f'{prefix}_land', 10)
            self.arm_subscriptions.append(self.create_subscription(
                Bool, f'{prefix}_armed',
                lambda msg, did=drone_id: self._armed_cb(did, msg), 10))
            self.arm_subscriptions.append(self.create_subscription(
                Odometry, f'{prefix}_trajectory_setpoint',
                lambda msg, did=drone_id: self._setpoint_cb(did, msg), 10))
            self.arm_subscriptions.append(self.create_subscription(
                Path, f'{prefix}_trajectory_path',
                lambda msg, did=drone_id: self._path_cb(did, msg), 10))
            self.arm_subscriptions.append(self.create_subscription(
                String, f'{prefix}_align_nose', self._align_nose_cb, 10))

        self.pub_debug_image = self.create_publisher(
            CompressedImage, '/overhead_camera/aruco_debug', 10
        )
        self.pub_aruco_diag = self.create_publisher(String, '/aruco/diagnostics', 10)
        self.pub_origin_locked = self.create_publisher(Bool, '/aruco/origin_locked', 10)
        center_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub_circle_center = self.create_publisher(Point, '/swarm/set_center', center_qos)
        self._last_debug_pub = 0.0
        self._last_diag_pub = 0.0
        self._prev_gray_small = None
        self._frozen_streak = 0
        self._latest_fps = 0.0
        self.create_subscription(String, '/aruco/floor_cal_cmd', self._floor_cal_cmd_cb, 10)

        # Apply the tuned V4L2 settings once (only when using direct local camera).
        if not self.camera_topic:
            self._restore_camera_settings()
        self._load_saved_floor_calibration()
        self._publish_circle_center()

        mode_str = (
            f'multi-drone map {self.marker_to_drone}'
            if self.marker_to_drone
            else f'drone {self.drone_id} -> {prefix}_odom (marker_id={"any" if self.marker_id < 0 else self.marker_id})'
        )
        src_str = f'ROS topic {self.camera_topic}' if self.camera_topic else f'camera_index={self.camera_index}'
        self.get_logger().info(
            f'ArUco localization -> {", ".join(f"/d{did}_odom" for did in self.drone_ids)} via {src_str} | '
            f'marker map={self.drone_to_marker if self.marker_ids else "single marker"}, '
            f'north_angle={math.degrees(phi):.1f} deg | headless={self.headless}.'
        )

    def _parse_drone_marker_map(self, drone_ids_csv, marker_ids_csv):
        """Return configured drone/marker IDs, supporting marker_ids-only or paired drone_ids+marker_ids."""
        if not drone_ids_csv.strip() and not marker_ids_csv.strip():
            ids = [self.drone_id]
            markers = [self.marker_id] if self.marker_id >= 0 else []
            return ids, markers
        if not marker_ids_csv.strip():
            raise RuntimeError('Set marker_ids when drone_ids is provided.')
        try:
            markers = [int(value.strip()) for value in marker_ids_csv.split(',') if value.strip()]
            if drone_ids_csv.strip():
                ids = [int(value.strip()) for value in drone_ids_csv.split(',') if value.strip()]
            else:
                ids = list(range(1, len(markers) + 1))
        except ValueError as exc:
            raise RuntimeError('drone_ids and marker_ids must be comma-separated integers.') from exc
        if not ids or len(ids) != len(markers):
            raise RuntimeError('drone_ids and marker_ids must contain the same nonzero number of IDs.')
        if len(set(ids)) != len(ids) or len(set(markers)) != len(markers):
            raise RuntimeError('Each drone ID and marker ID must be unique.')
        if any(drone_id < 1 or drone_id > 4 for drone_id in ids):
            raise RuntimeError('drone_ids must be in the range 1..4.')
        if any(marker_id < 0 for marker_id in markers):
            raise RuntimeError('marker_ids must be nonnegative ArUco IDs.')
        return ids, markers

    def _marker_allowed(self, marker_id):
        if self.multi_marker_mode:
            return marker_id in self.marker_to_drone
        return self.marker_id < 0 or marker_id == self.marker_id

    def _restore_camera_settings(self):
        """Apply saved real V4L2 controls once; never while streaming."""
        if not self.restore_camera_settings:
            self.get_logger().info(
                'Camera settings restore disabled; using current hardware values.')
            return
        try:
            from camera_calibration.v4l2_settings import restore_settings
        except ImportError as exc:
            self.get_logger().warning(
                f'Cannot import camera_calibration.v4l2_settings: {exc}. '
                'Camera hardware settings were not restored.')
            return
        try:
            settings_path = _resolve_repo_config_path(self.camera_settings_file)
            result = restore_settings(self.camera_device, settings_path)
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

    # ------------------------------------------------------------------ ROS callbacks
    def _setpoint_cb(self, drone_id: int, msg: Odometry):
        p = msg.pose.pose.position
        pt_cm = np.array([p.x, p.y, p.z], dtype=np.float64) * 100.0
        self.sp_pos_cm[drone_id] = pt_cm
        self.sp_wall[drone_id] = time.time()
        trail = self.sp_trail[drone_id]
        if not trail or np.linalg.norm(pt_cm - trail[-1]) >= 1.5:
            trail.append(pt_cm)

    def _path_cb(self, drone_id: int, msg: Path):
        if not msg.poses:
            return
        self.planned_path_cm[drone_id] = np.array(
            [[ps.pose.position.x, ps.pose.position.y, ps.pose.position.z] for ps in msg.poses],
            dtype=np.float64,
        ) * 100.0

    def _armed_cb(self, drone_id: int, msg: Bool):
        armed_now = bool(msg.data)
        if armed_now and not self.armed_status[drone_id]:
            self.sp_trail[drone_id].clear()
            self.actual_trail[drone_id].clear()
        self.armed_status[drone_id] = armed_now

    @staticmethod
    def _new_diag():
        return {'frames': 0, 'no_marker': 0, 'pose_fail': 0, 'reproj': 0, 'jump': 0, 'max_reproj': 0.0}

    def _report_diag(self):
        """Every 2 s: if many frames gave no usable pose, say why (helps find out why the tag gets lost)."""
        now = time.time()
        if now - self.diag_t < 2.0:
            return
        d = self.diag
        bad = d['no_marker'] + d['pose_fail'] + d['reproj'] + d['jump']
        if d['frames'] and bad > 0.1 * d['frames']:
            self.get_logger().warn(
                f"Last {now - self.diag_t:.0f} s: {bad}/{d['frames']} frames gave no pose "
                f"[no marker seen: {d['no_marker']}, reprojection > {MAX_REPROJ_PX:.0f} px: {d['reproj']} "
                f"(worst {d['max_reproj']:.1f} px), jump > {MAX_JUMP_CM:.0f} cm: {d['jump']}, pose failed: {d['pose_fail']}]")
        self.diag = self._new_diag()
        self.diag_t = now

    def _warn_throttled(self, key, text, period=2.0):
        now = time.time()
        if now - self._last_warn.get(key, 0.0) >= period:
            self._last_warn[key] = now
            self.get_logger().warn(text)

    # ------------------------------------------------------------------ frames: camera <-> world
    def _floor_to_world(self, f):
        c, s = self.cphi, self.sphi
        return np.array([c * f[0] + s * f[1], -s * f[0] + c * f[1], f[2]])

    def _world_to_floor(self, w):
        c, s = self.cphi, self.sphi
        return np.array([c * w[0] - s * w[1], s * w[0] + c * w[1], w[2]])

    def _to_world(self, t_cm):
        """Camera-frame position (cm) -> world position (cm). Requires a floor calibration."""
        pl = self.plane
        d = np.asarray(t_cm) - pl['origin']
        return self._floor_to_world(np.array([d @ pl['ex'], d @ pl['ey'], d @ pl['n']]))

    def _vel_to_world(self, v_cms):
        pl = self.plane
        return self._floor_to_world(np.array([v_cms @ pl['ex'], v_cms @ pl['ey'], v_cms @ pl['n']]))

    def _world_to_cam(self, w_cm):
        pl = self.plane
        f = self._world_to_floor(w_cm)
        return pl['origin'] + f[0] * pl['ex'] + f[1] * pl['ey'] + f[2] * pl['n']

    def _refit(self, save=True):
        if len(self.cal_points) < 3:
            self.plane = None
            self.floor_fit_error = None
            return
        candidate = fit_plane(self.cal_points)
        reason = floor_plane_rejection_reason(candidate)
        if reason is not None:
            self.plane = None
            self.floor_fit_error = reason
            self.get_logger().error(
                f"Rejected floor plane from {candidate['count']} points ({reason}; "
                f"RMS {candidate['rms']:.2f} cm, tilt {candidate['tilt']:.1f} deg) - "
                'not saving. Press U to undo or X to clear and recalibrate.'
            )
            return
        self.plane = candidate
        self.floor_fit_error = None
        self.get_logger().info(
            f"Floor plane from {self.plane['count']} points | fit RMS {self.plane['rms']:.2f} cm | "
            f"camera tilt from vertical {self.plane['tilt']:.1f} deg")
        pts = np.array(self.cal_points)
        # nearly collinear points leave the plane tilt undetermined
        sv = np.linalg.svd(pts - pts.mean(axis=0), compute_uv=False)
        minor = float(sv[1] / math.sqrt(len(pts)))
        if minor < 5.0:
            self.get_logger().warn(
                f'Calibration points are nearly in a line (spread {minor:.1f} cm across it). '
                'Move the drones to spread-out spots and press P again.')
        # per-tag offset along the floor normal: reveals tags mounted at different heights
        tags = sorted(set(self.cal_tags))
        if len(tags) > 1:
            pl = self.plane
            off = {t: float(np.mean([(p - pl['origin']) @ pl['n']
                                     for p, tg in zip(pts, self.cal_tags) if tg == t])) for t in tags}
            self.get_logger().info(
                'Tag height vs fitted floor (cm): ' + ', '.join(f'm{t} {o:+.2f}' for t, o in off.items()))
            if max(off.values()) - min(off.values()) > 1.0:
                self.get_logger().warn(
                    'Tag heights are inconsistent with one floor plane (spread > 1 cm). Mount all tags at the '
                    'same height above the drone base, otherwise drones will report different heights on the ground.')
        if save:
            self._save_floor_calibration()

    def _align_nose_cb(self, msg: String):
        try:
            req = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        mode = req.get('mode', '')
        if mode == 'delta':
            self._adjust_nose_deg(float(req.get('deg', 0.0)))
        elif mode == 'set':
            self.marker_nose_deg = ((float(req.get('deg', 90.0)) + 180.0) % 360.0) - 180.0
            for tr in self.tracks.values():
                tr.yaw_world = None
            self._save_floor_calibration()
        elif mode == 'align_plus_x':
            self._align_nose_to_world_x()

    def _adjust_nose_deg(self, delta_deg: float):
        self.marker_nose_deg = ((self.marker_nose_deg + float(delta_deg) + 180.0) % 360.0) - 180.0
        for tr in self.tracks.values():
            tr.yaw_world = None
        self._save_floor_calibration()

    def _align_nose_to_world_x(self):
        if self.plane is None or len(self.tracks) != 1:
            return
        tr = next(iter(self.tracks.values()))
        if tr.R is None:
            return
        dx_cam = self._world_to_cam(np.array([1.0, 0.0, 0.0])) - self._world_to_cam(np.array([0.0, 0.0, 0.0]))
        cx = float(tr.R[:, 0] @ dx_cam)
        cy = float(tr.R[:, 1] @ dx_cam)
        if math.hypot(cx, cy) < 1e-6:
            return
        self.marker_nose_deg = math.degrees(math.atan2(cy, cx))
        tr.yaw_world = 0.0
        self._save_floor_calibration()

    def _save_floor_calibration(self):
        if not self.floor_calib_file:
            return
        try:
            payload = {
                'marker_size_cm': round(float(self.half * 2.0), 4),
                'marker_nose_deg': round(float(self.marker_nose_deg), 3),
                'circle_center_m': [
                    round(float(self.circle_center_m[0]), 4),
                    round(float(self.circle_center_m[1]), 4),
                ],
                'cal_points': [np.asarray(p, dtype=float).tolist() for p in self.cal_points],
                'cal_tags': [int(t) for t in self.cal_tags],
            }
            with open(self.floor_calib_file, 'w', encoding='utf-8') as f:
                json.dump(payload, f, indent=2)
        except OSError as exc:
            self.get_logger().warning(f'Could not save {self.floor_calib_file}: {exc}')

    def _load_saved_floor_calibration(self):
        if not self.floor_calib_file or not os.path.exists(self.floor_calib_file):
            return
        try:
            with open(self.floor_calib_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if 'marker_nose_deg' in data:
                self.marker_nose_deg = float(data['marker_nose_deg'])
            cc = data.get('circle_center_m')
            if (
                isinstance(cc, list)
                and len(cc) == 2
                and all(isinstance(v, (int, float)) and math.isfinite(float(v)) for v in cc)
            ):
                self.circle_center_m = (float(cc[0]), float(cc[1]))
            cur_size = float(self.half * 2.0)
            saved_size = float(data.get('marker_size_cm', cur_size))
            scale = (cur_size / saved_size) if saved_size > 0.1 else 1.0
            pts = data.get('cal_points', [])
            if isinstance(pts, list) and len(pts) >= 3:
                valid_pts = [np.asarray(p, dtype=np.float64) * scale for p in pts if len(p) == 3]
                self.cal_points = valid_pts
                saved_tags = data.get('cal_tags', [])
                if isinstance(saved_tags, list) and len(saved_tags) == len(valid_pts):
                    self.cal_tags = [int(t) for t in saved_tags]
                else:
                    default_tag = self.marker_ids[0] if self.marker_ids else max(0, self.marker_id)
                    self.cal_tags = [default_tag] * len(valid_pts)
                self._refit(save=(abs(scale - 1.0) > 1e-4))
                if self.plane is not None:
                    self.get_logger().info(
                        f'Restored saved floor ({len(self.cal_points)} pts) from {self.floor_calib_file}'
                    )
                else:
                    self.get_logger().warning(
                        f'Rejected saved floor in {self.floor_calib_file} ({self.floor_fit_error}); '
                        'press X to clear and recalibrate before arming.'
                    )
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'Ignoring invalid {self.floor_calib_file}: {exc}')

    def _nose_cam_vec(self, R):
        off = math.radians(self.marker_nose_deg)
        v = math.cos(off) * R[:, 0] + math.sin(off) * R[:, 1]
        nrm = float(np.linalg.norm(v))
        return v / nrm if nrm > 1e-6 else R[:, 1]

    def _update_track_yaw(self, track):
        if self.plane is None or track.R is None:
            return
        w_nose = self._vel_to_world(self._nose_cam_vec(track.R))
        if math.hypot(float(w_nose[0]), float(w_nose[1])) < 1e-4:
            return
        raw_yaw = math.atan2(float(w_nose[1]), float(w_nose[0]))
        if track.yaw_world is None:
            track.yaw_world = raw_yaw
        else:
            diff = math.atan2(math.sin(raw_yaw - track.yaw_world), math.cos(raw_yaw - track.yaw_world))
            track.yaw_world = math.atan2(
                math.sin(track.yaw_world + 0.45 * diff),
                math.cos(track.yaw_world + 0.45 * diff),
            )

    def _velocity_info(self, track):
        """(speed, horizontal, vertical, components) in cm/s for the on-screen readout."""
        v = track.v
        if v is None:
            return None
        speed = float(np.linalg.norm(v))
        if speed < SPEED_DEADBAND_CMS:
            return 0.0, 0.0, 0.0, np.zeros(3)
        vw = self._vel_to_world(v) if self.plane is not None else v
        return speed, float(np.hypot(vw[0], vw[1])), float(vw[2]), vw

    # ------------------------------------------------------------------ publishing
    def _publish_odom(self, drone_id, track, t_frame):
        p_cm = self._to_world(track.t)
        v_cms = self._vel_to_world(track.v) if track.v is not None else np.zeros(3)
        v_cms = np.clip(v_cms, -MAX_PUB_SPEED_MS * 100.0, MAX_PUB_SPEED_MS * 100.0)
        if not (np.all(np.isfinite(p_cm)) and np.all(np.isfinite(v_cms))):
            self._warn_throttled('nonfinite', 'Non-finite pose/velocity, skipping this frame.')
            return

        self._update_track_yaw(track)
        latency = min(max(time.perf_counter() - t_frame, 0.0), 0.2)
        msg = Odometry()
        msg.header.stamp = (self.get_clock().now() - Duration(seconds=latency)).to_msg()
        msg.header.frame_id = 'world'
        msg.child_frame_id = f'd{drone_id}_marker'
        msg.pose.pose.position.x = float(p_cm[0]) / 100.0
        msg.pose.pose.position.y = float(p_cm[1]) / 100.0
        msg.pose.pose.position.z = float(p_cm[2]) / 100.0
        if track.yaw_world is not None and math.isfinite(track.yaw_world):
            half_y = 0.5 * float(track.yaw_world)
            msg.pose.pose.orientation.x = 0.0
            msg.pose.pose.orientation.y = 0.0
            msg.pose.pose.orientation.z = math.sin(half_y)
            msg.pose.pose.orientation.w = math.cos(half_y)
        else:
            msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(v_cms[0]) / 100.0
        msg.twist.twist.linear.y = float(v_cms[1]) / 100.0
        msg.twist.twist.linear.z = float(v_cms[2]) / 100.0
        self.pub_odom[drone_id].publish(msg)
        self.last_pub_wall[drone_id] = time.time()
        self.pub_count[drone_id] += 1
        trail = self.actual_trail[drone_id]
        if not trail or np.linalg.norm(p_cm - trail[-1]) >= 1.5:
            trail.append(p_cm.copy())

    def _publish_gcs_outputs(self, frame, gray, fresh, ids, t_frame):
        """Publish /overhead_camera/aruco_debug (CompressedImage) and /aruco/diagnostics for GCS."""
        now_wall = time.time()
        # 1. Zero-idle-cost JPEG stream for ground_control/video_server & React CameraPanel
        if (
            self.pub_debug_image.get_subscription_count() > 0
            and (now_wall - self._last_debug_pub) >= (1.0 / self.debug_image_fps)
        ):
            ok, encoded = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                cmsg = CompressedImage()
                cmsg.header.stamp = self.get_clock().now().to_msg()
                cmsg.header.frame_id = 'overhead_camera'
                cmsg.format = 'jpeg'
                cmsg.data = encoded.tobytes()
                self.pub_debug_image.publish(cmsg)
                self._last_debug_pub = now_wall

        # 2. Optical & tracking diagnostics at ~10 Hz for Pre-Flight Validator
        if (now_wall - self._last_diag_pub) < 0.10:
            return
        self._last_diag_pub = now_wall

        small_gray = cv2.resize(gray, (160, 90), interpolation=cv2.INTER_AREA)
        if self._prev_gray_small is not None and np.array_equal(small_gray, self._prev_gray_small):
            self._frozen_streak += 1
        else:
            self._frozen_streak = 0
        self._prev_gray_small = small_gray

        exp_mean = float(np.mean(small_gray))
        glare_pct = float(np.mean(small_gray >= 250) * 100.0)
        sharpness = float(cv2.Laplacian(small_gray, cv2.CV_64F).var())

        dup_cnt = 0
        if ids is not None:
            flat_ids = [int(x) for x in ids.flatten()]
            dup_cnt = len(flat_ids) - len(set(flat_ids))

        fh, fw = gray.shape[:2]
        detections = []
        for mid, tr in fresh.items():
            did = self.marker_to_drone.get(mid, self.drone_id)
            in_80 = True
            cam_roll_deg, cam_pitch_deg, cam_yaw_deg = 0.0, 0.0, 0.0
            if tr.t is not None and tr.t[2] > 1.0:
                pr, _ = cv2.projectPoints(
                    tr.t.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                    self.camera_matrix, self.dist_coeffs,
                )
                ux, uy = float(pr[0, 0, 0]), float(pr[0, 0, 1])
                in_80 = (0.10 * fw <= ux <= 0.90 * fw) and (0.10 * fh <= uy <= 0.90 * fh)
            if tr.R is not None and self.plane is not None:
                n_world = self._vel_to_world(tr.R[:, 2])
                n_norm = float(np.linalg.norm(n_world))
                if n_norm > 1e-6:
                    nw = n_world / n_norm
                    cam_roll_deg = math.degrees(math.atan2(float(nw[1]), max(1e-6, abs(float(nw[2])))))
                    cam_pitch_deg = math.degrees(math.atan2(-float(nw[0]), max(1e-6, abs(float(nw[2])))))
            if tr.yaw_world is not None:
                cam_yaw_deg = math.degrees(float(tr.yaw_world))
            detections.append({
                'drone_id': int(did),
                'namespace': f'd{did}',
                'marker_id': int(mid),
                'detected': True,
                'cam_roll_deg': round(cam_roll_deg, 2),
                'cam_pitch_deg': round(cam_pitch_deg, 2),
                'cam_yaw_deg': round(cam_yaw_deg, 2),
                'in_inner_80_fov': bool(in_80),
            })

        origin_ok = self.plane is not None
        self.pub_origin_locked.publish(Bool(data=origin_ok))
        payload = {
            'timestamp': now_wall,
            'fps': round(float(self._latest_fps), 1),
            'frame_age_ms': round(max(0.0, (time.perf_counter() - t_frame) * 1000.0), 1),
            'marker_size_m': round(float(self.half * 2.0) / 100.0, 5),
            'origin_locked': origin_ok,
            'origin_lock_pct': 100.0 if origin_ok else 0.0,
            'circle_center_m': [
                round(float(self.circle_center_m[0]), 4),
                round(float(self.circle_center_m[1]), 4),
            ],
            'floor_points': len(self.cal_points),
            'floor_rms_cm': round(float(self.plane['rms']), 2) if self.plane is not None else None,
            'floor_tilt_deg': round(float(self.plane['tilt']), 1) if self.plane is not None else None,
            'floor_fit_error': self.floor_fit_error,
            'floor_sampling': bool(self.sampling),
            'floor_sample_progress': min((len(b) for b in self.sample_bufs.values()), default=0),
            'floor_sample_target': SAMPLE_FRAMES,
            'duplicate_id_count': int(dup_cnt),
            'exposure_mean': round(exp_mean, 1),
            'glare_clipped_pct': round(glare_pct, 2),
            'laplacian_sharpness': round(sharpness, 1),
            'frozen_frame': bool(self._frozen_streak >= 10),
            'detections': detections,
        }
        self.pub_aruco_diag.publish(String(data=json.dumps(payload, separators=(',', ':'))))

    def _arm_blockers(self, drone_id):
        """Why this drone must not be armed right now, or None if it is OK."""
        if self.plane is None:
            return 'floor is not calibrated'
        if time.time() - self.last_pub_wall[drone_id] > ARM_ODOM_MAX_AGE_S:
            return 'marker is not being tracked (no fresh /odom)'
        return None

    def _set_arm(self, arm, drone_id=None):
        """Arm/disarm one drone (default: the selected one). Returns True if it was sent."""
        drone_id = self.selected_drone_id if drone_id is None else drone_id
        if arm:
            why = self._arm_blockers(drone_id)
            if why:
                self.get_logger().warn(f'Refusing to arm drone {drone_id}: {why}.')
                return False
        self.pub_arm[drone_id].publish(Bool(data=bool(arm)))
        self.get_logger().info(f'Sent {"ARM" if arm else "DISARM"} on /d{drone_id}_arm')
        return True

    def _set_arm_all(self, arm):
        """Arm/disarm every configured drone back-to-back.

        ARM is all-or-nothing: if any drone is not ready (floor not calibrated or its marker not
        tracked) nothing is armed, so a swarm never starts with a drone missing. DISARM always goes
        to every drone.
        """
        if arm:
            blocked = {d: self._arm_blockers(d) for d in self.drone_ids}
            blocked = {d: why for d, why in blocked.items() if why}
            if blocked:
                detail = '; '.join(f'd{d}: {why}' for d, why in blocked.items())
                self.get_logger().warn(f'Refusing to ARM ALL - {detail}')
                return False
        for drone_id in self.drone_ids:
            self.pub_arm[drone_id].publish(Bool(data=bool(arm)))
        self.get_logger().info(
            f'Sent {"ARM" if arm else "DISARM"} ALL on '
            + ', '.join(f'/d{d}_arm' for d in self.drone_ids))
        return True

    def _land_all(self):
        """Request a controlled soft landing on /d{drone_id}_land for every configured drone."""
        for drone_id in self.drone_ids:
            self.pub_land[drone_id].publish(Empty())
        self.get_logger().info(
            'Sent LAND on '
            + ', '.join(f'/d{d}_land' for d in self.drone_ids))

    def _calibration_tags(self):
        """Tags taking part in floor calibration right now: configured tags currently in view."""
        now = time.time()

        def visible(mid):
            tr = self.tracks.get(mid)
            return tr is not None and tr.t is not None and (now - tr.last_seen) <= 0.25

        if self.marker_ids:
            return [m for m in self.marker_ids if visible(m)]
        seen = [m for m in self.tracks if visible(m)]
        return seen if len(seen) == 1 else []   # without marker_ids only a single tag is unambiguous

    def _start_sampling(self):
        """P: collect a floor point from EVERY configured tag that is in view, all at once."""
        tags = self._calibration_tags()
        if not tags:
            if not self.marker_ids and len(self.tracks) > 1:
                self.get_logger().warn(
                    'Several tags in view and marker_ids is not set: set drone_ids/marker_ids to calibrate.')
            else:
                self.get_logger().warn('Floor calibration: no configured marker is in view.')
            return
        self.sampling = True
        self.sample_bufs = {m: [] for m in tags}
        self.sample_deadline = time.time() + SAMPLE_TIMEOUT_S
        self.get_logger().info(
            f'Sampling {len(tags)} tag(s): ' + ', '.join(
                f'd{self.marker_to_drone[m]}/m{m}' if m in self.marker_to_drone else f'm{m}' for m in tags)
            + ' - keep everything still.')

    def _sampling_text(self):
        got = min((len(b) for b in self.sample_bufs.values()), default=0)
        return f'SAMPLING {got}/{SAMPLE_FRAMES} on {len(self.sample_bufs)} tag(s) - keep still'

    def _update_sampling(self):
        """Finish the current P press once every sampled tag has enough frames (or on timeout)."""
        if not self.sampling:
            return
        done = [m for m, b in self.sample_bufs.items() if len(b) >= SAMPLE_FRAMES]
        if len(done) < len(self.sample_bufs) and time.time() < self.sample_deadline:
            return
        self.sampling = False
        bufs, self.sample_bufs = self.sample_bufs, {}
        missing = [m for m in bufs if m not in done]
        if missing:
            self.get_logger().warn(
                'Tag(s) ' + ', '.join(f'm{m}' for m in missing) +
                ' were lost or too unstable while sampling and were skipped.')
        if not done:
            self.get_logger().warn('Floor calibration: no points saved, press P again.')
            return
        order = [m for m in self.marker_ids if m in done] + [m for m in done if m not in self.marker_ids]
        kept = 0
        for mid in order:
            buf = np.array(bufs[mid])
            spread = float(np.max(np.std(buf, axis=0)))
            if spread > SAMPLE_REJECT_SPREAD_CM:
                self.get_logger().warn(
                    f'Rejected floor sample from tag m{mid} (hold-still noise {spread:.2f} cm > '
                    f'{SAMPLE_REJECT_SPREAD_CM:.2f} cm) - keep still and press P again.')
                continue
            self.cal_points.append(np.median(buf, axis=0))
            self.cal_tags.append(mid)
            kept += 1
            self.get_logger().info(
                f'Point {len(self.cal_points)} saved from tag m{mid} (hold-still noise {spread:.2f} cm)')
            if spread > SAMPLE_MAX_SPREAD_CM:
                self.get_logger().warn(
                    f'Tag m{mid} moved {spread:.2f} cm while sampling - press U and redo this step.')
        if kept:
            self.cal_batches.append(kept)
            self._refit()
        elif self.plane is None:
            self.floor_fit_error = f'sample noise > {SAMPLE_REJECT_SPREAD_CM:.1f} cm'

    def _make_detector(self, min_perim_rate, use_apriltag=False, is_roi=False):
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = (
            cv2.aruco.CORNER_REFINE_APRILTAG if use_apriltag else cv2.aruco.CORNER_REFINE_NONE
        )
        if is_roi:
            params.adaptiveThreshWinSizeMin = 11
            params.adaptiveThreshWinSizeMax = 35
            params.adaptiveThreshWinSizeStep = 12
        else:
            params.adaptiveThreshWinSizeMin = 3
            params.adaptiveThreshWinSizeMax = 43
            params.adaptiveThreshWinSizeStep = 8
        params.adaptiveThreshConstant = 5
        params.minMarkerPerimeterRate = float(min_perim_rate)
        params.perspectiveRemovePixelPerCell = 8
        params.perspectiveRemoveIgnoredMarginPerCell = 0.2
        params.minOtsuStdDev = 3.0
        return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT), params)

    def _roi_for_track(self, tr, t_frame, fw, fh):
        """Kalman-predicted ROI (x0, y0, x1, y1) around one tracked tag, or None."""
        if tr is None or tr.last_ts is None or (t_frame - tr.last_ts) > 0.25:
            return None
        p_pred = tr.predict_pos(t_frame)
        if p_pred is None or p_pred[2] <= 1.0:
            return None
        pr, _ = cv2.projectPoints(
            p_pred.reshape(1, 1, 3), np.zeros(3), np.zeros(3), self.camera_matrix, self.dist_coeffs
        )
        cx, cy = float(pr[0, 0, 0]), float(pr[0, 0, 1])
        if not (math.isfinite(cx) and math.isfinite(cy)):
            return None
        if cx < -0.25 * fw or cx > 1.25 * fw or cy < -0.25 * fh or cy > 1.25 * fh:
            return None
        half_w = self.roi_size_px // 2
        x0 = max(0, min(fw - self.roi_size_px, int(round(cx)) - half_w))
        y0 = max(0, min(fh - self.roi_size_px, int(round(cy)) - half_w))
        x1 = min(fw, x0 + self.roi_size_px)
        y1 = min(fh, y0 + self.roi_size_px)
        if (x1 - x0) < 64 or (y1 - y0) < 64:
            return None
        return (x0, y0, x1, y1)

    def _detect_in_roi(self, gray, roi, detector=None):
        """Detect allowed markers inside one ROI; returns [(marker_id, corners(1,4,2) in full-frame px)]."""
        x0, y0, x1, y1 = roi
        patch = gray[y0:y1, x0:x1]
        if self.detect_scale != 1.0:
            patch = cv2.resize(patch, None, fx=self.detect_scale, fy=self.detect_scale,
                               interpolation=cv2.INTER_AREA)
        det = detector if detector is not None else self.roi_detector
        corners, ids, _ = det.detectMarkers(patch)
        out = []
        if ids is not None:
            for c, marker_id in zip(corners, ids.flatten()):
                mid = int(marker_id)
                if not self._marker_allowed(mid):
                    continue
                pts = c / self.detect_scale
                pts[..., 0] += x0
                pts[..., 1] += y0
                out.append((mid, pts))
        return out

    def _detect_full(self, gray, t_frame):
        small = (
            cv2.resize(gray, None, fx=self.detect_scale, fy=self.detect_scale, interpolation=cv2.INTER_AREA)
            if self.detect_scale != 1.0 else gray
        )
        corners, ids, _ = self.detector.detectMarkers(small)
        if corners:
            corners = [c / self.detect_scale for c in corners]
        self._last_full_scan = t_frame
        return corners, ids

    def _detect_markers(self, gray, t_frame):
        """Detect inside one Kalman-predicted ROI per tracked tag (multi-drone aware).

        Falls back to a full-frame scan when a tracked tag is missing from its ROI, or - while some
        configured tags are not currently tracked - every FULL_SCAN_PERIOD_S so they are (re)acquired.
        Returns (corners, ids, rois_used); rois_used is empty for a full-frame scan.
        """
        fh, fw = gray.shape[:2]
        if self.roi_detector is not None and self.roi_size_px > 0:
            if self.marker_ids:
                configured = list(self.marker_ids)
            elif len(self.tracks) == 1:
                configured = list(self.tracks.keys())
            else:
                configured = []
            rois = {}
            for mid in configured:
                roi = self._roi_for_track(self.tracks.get(mid), t_frame, fw, fh)
                if roi is not None:
                    rois[mid] = roi
            if rois:
                found = {}
                roi_items = list(rois.values())
                if len(roi_items) >= 2 and self._roi_executor is not None and self._roi_detectors:
                    futs = [
                        self._roi_executor.submit(
                            self._detect_in_roi,
                            gray,
                            roi,
                            self._roi_detectors[idx % len(self._roi_detectors)],
                        )
                        for idx, roi in enumerate(roi_items)
                    ]
                    for fut in futs:
                        for mid, pts in fut.result():
                            found.setdefault(mid, pts)
                else:
                    for roi in roi_items:
                        for mid, pts in self._detect_in_roi(gray, roi):
                            found.setdefault(mid, pts)
                all_found = all(mid in found for mid in rois)
                scan_due = (len(rois) < len(configured)
                            and (t_frame - self._last_full_scan) > FULL_SCAN_PERIOD_S)
                if all_found and not scan_due:
                    ids = np.array(list(found.keys()), dtype=np.int32).reshape(-1, 1)
                    return list(found.values()), ids, list(rois.values())
        corners, ids = self._detect_full(gray, t_frame)
        return corners, ids, []

    # ------------------------------------------------------------------ per-frame processing
    def _process_frame(self, frame, t_frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, active_rois = self._detect_markers(gray, t_frame)
        for r in active_rois:
            cv2.rectangle(frame, (r[0], r[1]), (r[2], r[3]), (180, 140, 0), 1)

        now = time.time()
        fresh = {}      # marker id -> Track updated by THIS frame
        rejected = False
        self.diag['frames'] += 1

        if ids is not None:
            for i, marker_id in enumerate(ids.flatten()):
                mid = int(marker_id)
                if not self._marker_allowed(mid):
                    continue
                track = self.tracks.setdefault(mid, Track())

                pts = corners[i].reshape(4, 1, 2).astype(np.float32)
                if (not self.builtin_refine) or (not active_rois):
                    cv2.cornerSubPix(gray, pts, (5, 5), (-1, -1), self.subpix_criteria)
                img_pts = pts.reshape(4, 2)

                cv2.polylines(frame, [img_pts.astype(np.int32)], True, (0, 255, 255), 3, cv2.LINE_AA)
                fh, fw = frame.shape[:2]
                edge = min(float(img_pts[:, 0].min()), float(img_pts[:, 1].min()),
                           fw - float(img_pts[:, 0].max()), fh - float(img_pts[:, 1].max()))
                if edge < EDGE_MARGIN_PX:
                    cv2.putText(frame, 'TAG NEAR EDGE', (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
                    self._warn_throttled('edge', 'Tag is within %d px of the image edge - it will be lost if it leaves the frame.' % EDGE_MARGIN_PX)

                result = estimate_pose(img_pts, track.R, self.obj_points, self.camera_matrix, self.dist_coeffs)
                if result is None:
                    self.diag['pose_fail'] += 1
                    rejected = True
                    continue
                rvec, tvec, reproj = result
                if reproj > MAX_REPROJ_PX:
                    self.diag['reproj'] += 1
                    self.diag['max_reproj'] = max(self.diag['max_reproj'], reproj)
                    rejected = True
                    continue

                raw = tvec.flatten()
                if (track.t is not None and np.linalg.norm(raw - track.t) > MAX_JUMP_CM
                        and track.rejects < MAX_CONSEC_REJECTS):
                    track.rejects += 1      # implausible single-frame jump (e.g. flipped pose): skip it
                    self.diag['jump'] += 1
                    rejected = True
                    continue
                track.rejects = 0

                R, _ = cv2.Rodrigues(rvec)
                track.update(raw, R, reproj, t_frame)
                fresh[mid] = track

                if (
                    self.sampling
                    and mid in self.sample_bufs
                    and len(self.sample_bufs[mid]) < SAMPLE_FRAMES
                    and (bool(active_rois) or not self.builtin_refine or self.roi_size_px <= 0)
                ):
                    self.sample_bufs[mid].append(raw.copy())

                self._annotate_marker(frame, mid, track, img_pts, rvec, tvec)

        self._update_sampling()

        # --- publish every configured drone marker from this single camera frame ---
        if self.plane is not None and fresh:
            if self.multi_marker_mode:
                for mid, track in fresh.items():
                    self._publish_odom(self.marker_to_drone[mid], track, t_frame)
            elif len(fresh) > 1:
                self._warn_throttled(
                    'multi', 'Several markers in view and marker_id/marker_ids is not set -> not publishing. '
                             'Set marker_id (single drone) or marker_ids:="0,1,2,3" (swarm).')
            else:
                track = next(iter(fresh.values()))
                drone_id = self.marker_to_drone.get(next(iter(fresh)), self.drone_id)
                self._publish_odom(drone_id, track, t_frame)

        if not fresh and not rejected:
            self.diag['no_marker'] += 1
        self._report_diag()

        for mid in list(self.tracks.keys()):
            if now - self.tracks[mid].last_seen > LOST_TIMEOUT_S:
                del self.tracks[mid]

        fh, fw = frame.shape[:2]
        cv2.rectangle(frame, (EDGE_MARGIN_PX, EDGE_MARGIN_PX), (fw - EDGE_MARGIN_PX, fh - EDGE_MARGIN_PX),
                      (0, 140, 255), 1)
        self._draw_camera_x_arrow(frame)
        self._draw_circle_center(frame)
        self._draw_setpoint(frame)
        self._publish_gcs_outputs(frame, gray, fresh, ids, t_frame)

    def _floor_status_hud(self, compact=True):
        """Return (message, bgr_color) describing the floor calibration state."""
        if self.sampling:
            return self._sampling_text(), (0, 165, 255)
        if self.plane is None:
            if self.floor_fit_error:
                msg = (
                    f'Floor REJECTED ({self.floor_fit_error}) - U undo / X clear'
                    if compact
                    else f'Floor REJECTED: {self.floor_fit_error} | Press U to undo or X to clear and recalibrate'
                )
                return msg, (0, 60, 255)
            msg = (
                f'Floor: {len(self.cal_points)}/6 pts - drones on floor, press P'
                if compact
                else f'Floor not calibrated: {len(self.cal_points)} pts. '
                     'Rest the drone(s) on the floor, press P (need 6+ spread-out points)'
            )
            return msg, (0, 220, 255) if compact else (0, 255, 255)
        msg = (
            f"Floor OK ({self.plane['count']} pts, RMS {self.plane['rms']:.2f} cm, tilt {self.plane['tilt']:.1f} deg)"
            if compact
            else f"Floor OK: {self.plane['count']} pts | RMS {self.plane['rms']:.2f} cm | "
                 f"tilt {self.plane['tilt']:.1f} deg | P add  U undo  X clear"
        )
        return msg, (0, 220, 0) if compact else (0, 255, 0)

    def _compose_ui(self, frame, fps=0.0, cam_fps=0.0):
        """Render telemetry & status into a right-hand sidebar outside the camera feed."""
        h, w = frame.shape[:2]
        sidebar_w = 460
        canvas = np.zeros((h, w + sidebar_w, 3), dtype=np.uint8)
        canvas[:, :w] = frame
        canvas[:, w:] = (24, 24, 28)
        cv2.line(canvas, (w, 0), (w, h), (70, 70, 80), 2)

        sx = w + 16
        y = 32
        cv2.putText(canvas, f'DRONES {", ".join(map(str, self.drone_ids))} TELEMETRY', (sx, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2)
        y += 28
        cv2.putText(canvas, f'Process: {fps:.1f} FPS | Cam: {cam_fps:.1f} FPS', (sx, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (160, 200, 255), 1)
        y += 24

        states = [
            f'd{did}: {self.pub_hz[did]:.0f}Hz' if time.time() - self.last_pub_wall[did] < ARM_ODOM_MAX_AGE_S
            else f'd{did}: LOST'
            for did in self.drone_ids
        ]
        cv2.putText(canvas, ' | '.join(states), (sx, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.56,
                    (0, 230, 0) if all(time.time() - self.last_pub_wall[d] < ARM_ODOM_MAX_AGE_S
                                       for d in self.drone_ids) else (0, 80, 255), 2)
        y += 26

        fmsg, fcol = self._floor_status_hud(compact=True)
        cv2.putText(canvas, fmsg, (sx, y), cv2.FONT_HERSHEY_SIMPLEX, 0.52, fcol, 1)
        y += 18
        cv2.line(canvas, (sx, y), (w + sidebar_w - 16, y), (60, 60, 70), 1)
        y += 26

        if not self.tracks:
            cv2.putText(canvas, 'No marker in view', (sx, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.58, (120, 120, 130), 1)
        for mid, tr in self.tracks.items():
            if tr.t is None:
                continue
            x, y_cam, z = tr.t
            distance = np.sqrt(z ** 2 + x ** 2 + y_cam ** 2)
            did = self.marker_to_drone.get(mid, self.drone_id)
            if len(self.tracks) > 2:
                # compact two-line block so 3-4 drones fit in the sidebar
                if self.plane is not None:
                    wx, wy, wz = self._to_world(tr.t)
                    line1 = f'd{did}/m{mid} X{wx:7.1f} Y{wy:7.1f} Z{wz:6.1f}'
                else:
                    line1 = f'd{did}/m{mid} cam X{x:6.1f} Y{y_cam:6.1f} Z{z:6.1f}'
                cv2.putText(canvas, line1, (sx, y), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1)
                y += 22
                vinfo = self._velocity_info(tr)
                spd = vinfo[0] if vinfo is not None else 0.0
                cv2.putText(canvas, f'   v {spd:5.1f} cm/s | reproj {tr.reproj:.2f}px | +/-{float(np.max(tr.jitter)):.2f}',
                            (sx, y), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 130, 255), 1)
                y += 34
                continue
            if self.plane is not None:
                wx, wy, wz = self._to_world(tr.t)
                cv2.putText(canvas, f'Drone {did} / marker {mid} - World (cm)', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2)
                y += 26
                cv2.putText(canvas, f'X: {wx:7.2f}  +/-{tr.jitter[0]:.2f}', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (80, 80, 255), 2)
                y += 26
                cv2.putText(canvas, f'Y: {wy:7.2f}  +/-{tr.jitter[1]:.2f}', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (80, 255, 80), 2)
                y += 26
                cv2.putText(canvas, f'Z: {wz:7.2f}  +/-{tr.jitter[2]:.2f} (H)', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 160, 40), 2)
            else:
                cv2.putText(canvas, f'Drone {did} / marker {mid} - Camera (cm)', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 255), 2)
                y += 26
                cv2.putText(canvas, f'X: {x:7.2f}', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (80, 80, 255), 2)
                y += 26
                cv2.putText(canvas, f'Y: {y_cam:7.2f}', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (80, 255, 80), 2)
                y += 26
                cv2.putText(canvas, f'Z: {z:7.2f} (depth)', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 160, 40), 2)
            y += 26
            cv2.putText(canvas, f'Dist: {distance:.1f} cm | Reproj: {tr.reproj:.2f} px', (sx, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 1)
            y += 24
            vinfo = self._velocity_info(tr)
            if vinfo is not None:
                spd, vh, vv, vf = vinfo
                cv2.putText(canvas, f'Speed: {spd:5.1f} cm/s ({spd / 100:.2f} m/s)', (sx, y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 100, 255), 2)
                y += 22
                cv2.putText(canvas, f'Horiz {vh:.1f} | Vert {vv:+.1f} | Vx {vf[0]:+.1f} Vy {vf[1]:+.1f}',
                            (sx, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 130, 255), 1)
                y += 22
            y += 14

        # Circle center display & mouse picker buttons above bottom legend
        cx_m, cy_m = self.circle_center_m
        cv2.putText(canvas, f'Circle Center: ({cx_m:+.2f}, {cy_m:+.2f}) m', (sx, h - 164),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 160, 255), 1)
        btn_y0, btn_y1 = h - 154, h - 120
        set_x0, set_x1 = sx, sx + 255
        rst_x0, rst_x1 = sx + 265, w + sidebar_w - 16
        self._btn_set_center_rect = (set_x0, btn_y0, set_x1, btn_y1)
        self._btn_reset_center_rect = (rst_x0, btn_y0, rst_x1, btn_y1)

        set_fill = (0, 140, 230) if self.pick_center_mode else (150, 90, 30)
        set_border = (0, 220, 255) if self.pick_center_mode else (220, 180, 120)
        set_label = 'CLICK CAM IMAGE...' if self.pick_center_mode else 'SET CENTER (Mouse)'
        cv2.rectangle(canvas, (set_x0, btn_y0), (set_x1, btn_y1), set_fill, -1)
        cv2.rectangle(canvas, (set_x0, btn_y0), (set_x1, btn_y1), set_border, 1)
        cv2.putText(canvas, set_label, (set_x0 + 12, btn_y0 + 23),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 1, cv2.LINE_AA)

        cv2.rectangle(canvas, (rst_x0, btn_y0), (rst_x1, btn_y1), (55, 55, 68), -1)
        cv2.rectangle(canvas, (rst_x0, btn_y0), (rst_x1, btn_y1), (130, 130, 150), 1)
        cv2.putText(canvas, 'RESET (0, 0)', (rst_x0 + 18, btn_y0 + 23),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.50, (230, 230, 240), 1, cv2.LINE_AA)

        # Bottom legend & controls in sidebar
        cv2.line(canvas, (sx, h - 110), (w + sidebar_w - 16, h - 110), (60, 60, 70), 1)
        cv2.putText(canvas, 'Path: Amber=Plan | Green=Target | Cyan=Actual',
                    (sx, h - 86), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 200), 1)
        cv2.putText(canvas, f'1-4:select drone (now d{self.selected_drone_id})  A:arm  K:disarm',
                    (sx, h - 62), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (180, 220, 255), 1)
        cv2.putText(canvas, 'G:ARM ALL   SPACE/H:LAND ALL',
                    (sx, h - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (120, 200, 255), 1)
        cv2.putText(canvas, 'P:floor U:undo X:clear C:center R:reset F:full Q:quit',
                    (sx, h - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 220, 255), 1)
        return canvas

    # ------------------------------------------------------------------ drawing
    @staticmethod
    def _draw_camera_x_arrow(frame):
        """Draw a permanent arrow showing the camera-frame +X direction (+u right in image)."""
        fh, _ = frame.shape[:2]
        x0 = EDGE_MARGIN_PX + 20
        y0 = max(EDGE_MARGIN_PX + 40, fh - EDGE_MARGIN_PX - 26)
        x1 = x0 + 95
        cv2.arrowedLine(frame, (x0, y0), (x1, y0), (20, 20, 20), 6, cv2.LINE_AA, tipLength=0.22)
        cv2.arrowedLine(frame, (x0, y0), (x1, y0), (0, 0, 255), 3, cv2.LINE_AA, tipLength=0.22)
        cv2.putText(frame, 'CAM +X', (x0, y0 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (20, 20, 20), 4, cv2.LINE_AA)
        cv2.putText(frame, 'CAM +X', (x0, y0 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 255), 2, cv2.LINE_AA)

    def _world_axes_px(self, t_cm):
        """Pixel positions of the tag centre and of the tips of the world X, Y, Z axes drawn from it."""
        pl = self.plane
        length = 5.0 * self.half                      # 2.5 x the marker size (cm)
        dirs = []
        for unit in (np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])):
            f = self._world_to_floor(unit)
            dirs.append(f[0] * pl['ex'] + f[1] * pl['ey'] + f[2] * pl['n'])
        pts = np.array([t_cm] + [np.asarray(t_cm) + length * d for d in dirs], dtype=np.float64).reshape(-1, 1, 3)
        pr, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.camera_matrix, self.dist_coeffs)
        pr = pr.reshape(-1, 2)
        return pr[0], pr[1:]

    def _draw_world_axes(self, frame, t_cm):
        """Real-world axes (the frame published on /dN_odom) drawn on the tag: X red, Y green, Z blue."""
        if self.plane is None or t_cm[2] <= 1.0:
            return
        o_f, tips = self._world_axes_px(t_cm)
        o = (int(round(o_f[0])), int(round(o_f[1])))
        for name, tip, col in zip('XYZ', tips, ((0, 0, 255), (0, 255, 0), (255, 80, 0))):
            p = (int(round(tip[0])), int(round(tip[1])))
            if math.hypot(p[0] - o[0], p[1] - o[1]) < 12:
                # axis points (almost) straight at the camera: draw the usual 'out of the screen' symbol
                cv2.circle(frame, o, 10, col, 3, cv2.LINE_AA)
                cv2.circle(frame, o, 3, col, -1, cv2.LINE_AA)
                cv2.putText(frame, name, (o[0] + 14, o[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2, cv2.LINE_AA)
            else:
                cv2.arrowedLine(frame, o, p, col, 4, cv2.LINE_AA, tipLength=0.22)
                cv2.putText(frame, name, (p[0] + 8, p[1] + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2, cv2.LINE_AA)

    def _annotate_marker(self, frame, mid, track, img_pts, rvec, tvec):
        cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.half * 1.5, 2)
        self._draw_world_axes(frame, track.t)

        x, y, z = track.t
        dtag = f'd{self.marker_to_drone[mid]} ' if (mid in self.marker_to_drone and len(self.drone_ids) > 1) else ''
        if self.plane is not None:
            wx, wy, wz = self._to_world(track.t)
            title = f'{dtag}id: {mid} Height: {wz:.1f}'
            sub = f'x:{wx:.1f} y:{wy:.1f}'
        else:
            title = f'{dtag}id: {mid} Dist: {np.sqrt(x * x + y * y + z * z):.1f}'
            sub = f'x:{x:.1f} y:{y:.1f} z:{z:.1f}'
        tl = img_pts[0].astype(int)
        br = img_pts[2].astype(int)
        cv2.putText(frame, title, (int(tl[0]), max(30, int(tl[1]) - 15)),
                    cv2.FONT_HERSHEY_PLAIN, 2.0, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.putText(frame, sub, (int(br[0]), int(br[1]) + 30),
                    cv2.FONT_HERSHEY_PLAIN, 1.8, (0, 0, 255), 2, cv2.LINE_AA)
        vinfo = self._velocity_info(track)
        if vinfo is not None:
            spd = vinfo[0]
            cv2.putText(frame, f'v:{spd:.0f} cm/s', (int(br[0]), int(br[1]) + 60),
                        cv2.FONT_HERSHEY_PLAIN, 1.8, (255, 0, 255), 2, cv2.LINE_AA)
            if spd > 0:   # arrow = where the marker will be in 0.5 s at this velocity
                ahead = np.array([track.t, track.t + track.v * 0.5], dtype=np.float64)
                pr, _ = cv2.projectPoints(ahead, np.zeros(3), np.zeros(3), self.camera_matrix, self.dist_coeffs)
                p0 = tuple(int(c) for c in pr[0, 0])
                p1 = tuple(int(c) for c in pr[1, 0])
                cv2.arrowedLine(frame, p0, p1, (255, 0, 255), 3, tipLength=0.25)

    def _project_world_polyline(self, pts_world_cm):
        if self.plane is None or pts_world_cm is None or len(pts_world_cm) < 2:
            return None
        pts_cam = np.array([self._world_to_cam(pt) for pt in pts_world_cm], dtype=np.float64)
        valid = pts_cam[:, 2] > 1.0
        if np.sum(valid) < 2:
            return None
        pts_cam = pts_cam[valid]
        pr, _ = cv2.projectPoints(
            pts_cam.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
            self.camera_matrix, self.dist_coeffs,
        )
        return pr.reshape(-1, 2).astype(np.int32)

    def _publish_circle_center(self):
        msg = Point()
        msg.x = float(self.circle_center_m[0])
        msg.y = float(self.circle_center_m[1])
        msg.z = 0.0
        self.pub_circle_center.publish(msg)

    def _pixel_to_world_floor_m(self, px, py):
        """Intersect camera pixel (px, py) with calibrated floor plane; return world (x, y) m."""
        if self.plane is None:
            return None
        pts = cv2.undistortPoints(
            np.array([[[float(px), float(py)]]], dtype=np.float64),
            self.camera_matrix,
            self.dist_coeffs,
        )
        ray = np.array([float(pts[0, 0, 0]), float(pts[0, 0, 1]), 1.0], dtype=np.float64)
        pl = self.plane
        denom = float(ray @ pl['n'])
        if abs(denom) < 1e-6:
            return None
        s = float(pl['origin'] @ pl['n']) / denom
        if s <= 0.0 or not math.isfinite(s):
            return None
        w_cm = self._to_world(s * ray)
        wx_m = float(w_cm[0]) / 100.0
        wy_m = float(w_cm[1]) / 100.0
        if not (math.isfinite(wx_m) and math.isfinite(wy_m)):
            return None
        return wx_m, wy_m

    def _draw_circle_center(self, frame):
        """Draw active circle formation center crosshair and mouse picker reticle."""
        if self.plane is not None:
            cx_m, cy_m = self.circle_center_m
            p_cam = self._world_to_cam(np.array([cx_m * 100.0, cy_m * 100.0, 0.0]))
            if p_cam[2] > 1.0:
                pr, _ = cv2.projectPoints(
                    p_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                    self.camera_matrix, self.dist_coeffs,
                )
                u, v = (int(round(c)) for c in pr[0, 0])
                cv2.circle(frame, (u, v), 16, (255, 0, 255), 2, cv2.LINE_AA)
                cv2.drawMarker(frame, (u, v), (255, 0, 255), cv2.MARKER_CROSS, 28, 2, cv2.LINE_AA)
                cv2.putText(
                    frame, f'CENTER ({cx_m:+.2f}, {cy_m:+.2f})m', (u + 20, v + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2, cv2.LINE_AA,
                )
        if self.pick_center_mode:
            cv2.putText(
                frame, 'PICK CENTER: Click target spot on floor (C / button to cancel)',
                (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 220, 255), 2, cv2.LINE_AA,
            )
            if self._hover_canvas_pt is not None:
                hx, hy = self._hover_canvas_pt
                if 0 <= hx < self.frame_w and 0 <= hy < self.frame_h:
                    cv2.drawMarker(frame, (hx, hy), (0, 220, 255), cv2.MARKER_CROSS, 24, 2, cv2.LINE_AA)
                    wxy = self._pixel_to_world_floor_m(hx, hy)
                    if wxy is not None:
                        cv2.putText(
                            frame, f'({wxy[0]:+.2f}, {wxy[1]:+.2f})m', (hx + 14, hy - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2, cv2.LINE_AA,
                        )

    def _mouse_cb(self, event, mx, my, _flags, _param):
        scale = 1.0 if (self.fullscreen or self.display_scale == 1.0) else self.display_scale
        if scale <= 0.0:
            scale = 1.0
        cx = float(mx) / scale
        cy = float(my) / scale

        if event == cv2.EVENT_MOUSEMOVE:
            self._hover_canvas_pt = (int(round(cx)), int(round(cy)))
            return
        if event != cv2.EVENT_LBUTTONDOWN:
            return

        if self._btn_set_center_rect is not None:
            x0, y0, x1, y1 = self._btn_set_center_rect
            if x0 <= cx <= x1 and y0 <= cy <= y1:
                if self.plane is None:
                    self.get_logger().warn('Calibrate floor first (press P) before setting circle center.')
                    self.pick_center_mode = False
                else:
                    self.pick_center_mode = not self.pick_center_mode
                    self.get_logger().info(
                        'Circle center picker ACTIVE: click target spot on camera image.'
                        if self.pick_center_mode
                        else 'Circle center picker cancelled.'
                    )
                return

        if self._btn_reset_center_rect is not None:
            x0, y0, x1, y1 = self._btn_reset_center_rect
            if x0 <= cx <= x1 and y0 <= cy <= y1:
                self.pick_center_mode = False
                self.circle_center_m = (0.0, 0.0)
                self._save_floor_calibration()
                self._publish_circle_center()
                self.get_logger().info('Circle center reset to (0.00, 0.00) m -> /swarm/set_center')
                return

        if self.pick_center_mode and 0.0 <= cx < float(self.frame_w) and 0.0 <= cy < float(self.frame_h):
            world_xy = self._pixel_to_world_floor_m(cx, cy)
            if world_xy is None:
                self.get_logger().warn('Could not intersect clicked pixel with calibrated floor plane.')
                return
            self.circle_center_m = world_xy
            self.pick_center_mode = False
            self._save_floor_calibration()
            self._publish_circle_center()
            self.get_logger().info(
                f'Circle center set from mouse click ({int(round(cx))}, {int(round(cy))}) -> '
                f'world ({world_xy[0]:+.3f}, {world_xy[1]:+.3f}) m -> /swarm/set_center'
            )

    def _draw_setpoint(self, frame):
        """Overlay every drone's planned path, trails and next target on the camera image."""
        if self.plane is None:
            return
        multi = len(self.drone_ids) > 1
        for drone_id in self.drone_ids:
            # 1. Full planned path preview (/dN_trajectory_path) in amber/yellow
            planned = self.planned_path_cm[drone_id]
            if planned is not None:
                px_plan = self._project_world_polyline(planned)
                if px_plan is not None:
                    cv2.polylines(frame, [px_plan], False, (0, 210, 255), 2, cv2.LINE_AA)

            # 2. Setpoint trail so far in green
            if len(self.sp_trail[drone_id]) >= 2:
                px_sp = self._project_world_polyline(np.array(self.sp_trail[drone_id]))
                if px_sp is not None:
                    cv2.polylines(frame, [px_sp], False, (0, 200, 0), 2, cv2.LINE_AA)

            # 3. Actual drone trail in cyan
            if len(self.actual_trail[drone_id]) >= 2:
                px_act = self._project_world_polyline(np.array(self.actual_trail[drone_id]))
                if px_act is not None:
                    cv2.polylines(frame, [px_act], False, (255, 255, 0), 2, cv2.LINE_AA)

            # 4. Next target point
            sp = self.sp_pos_cm[drone_id]
            if sp is None or time.time() - self.sp_wall[drone_id] > SETPOINT_MAX_AGE_S:
                continue
            p_cam = self._world_to_cam(sp)
            if p_cam[2] <= 1.0:
                continue
            pr, _ = cv2.projectPoints(p_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3),
                                      self.camera_matrix, self.dist_coeffs)
            u, v = (int(c) for c in pr[0, 0])
            cv2.circle(frame, (u, v), 22, (0, 200, 0), 3, cv2.LINE_AA)
            cv2.drawMarker(frame, (u, v), (0, 200, 0), cv2.MARKER_CROSS, 30, 2, cv2.LINE_AA)
            cv2.putText(frame, f'TARGET d{drone_id}' if multi else 'TARGET', (u + 28, v - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 0), 2)

    def _draw_panel(self, frame):
        """Fixed readout panel (filtered values, cm)."""
        panel_y = 100
        for mid, tr in self.tracks.items():
            if tr.t is None:
                continue
            x, y, z = tr.t
            distance = np.sqrt(z ** 2 + x ** 2 + y ** 2)
            cv2.rectangle(frame, (10, panel_y - 40), (900, panel_y + 260), (0, 0, 0), -1)
            if self.plane is not None:
                wx, wy, wz = self._to_world(tr.t)
                cv2.putText(frame, f'Drone marker {mid} - world frame (cm)', (20, panel_y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                cv2.putText(frame, f'X: {wx:8.2f}  +/-{tr.jitter[0]:.2f}', (20, panel_y + 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
                cv2.putText(frame, f'Y: {wy:8.2f}  +/-{tr.jitter[1]:.2f}', (20, panel_y + 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                cv2.putText(frame, f'Z: {wz:8.2f}  +/-{tr.jitter[2]:.2f}  (HEIGHT)', (20, panel_y + 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 128, 0), 2)
            else:
                cv2.putText(frame, f'Marker {mid} - camera frame (cm), not calibrated', (20, panel_y),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                cv2.putText(frame, f'X: {x:8.2f}', (20, panel_y + 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
                cv2.putText(frame, f'Y: {y:8.2f}', (20, panel_y + 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
                cv2.putText(frame, f'Z: {z:8.2f}  (depth from ceiling cam)', (20, panel_y + 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 128, 0), 2)
            cv2.putText(frame, f'Dist {distance:.1f} cm | Reproj err {tr.reproj:.2f}px', (20, panel_y + 165),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            vinfo = self._velocity_info(tr)
            if vinfo is not None:
                spd, vh, vv, vf = vinfo
                cv2.putText(frame, f'SPEED: {spd:6.1f} cm/s  ({spd / 100:.2f} m/s)', (20, panel_y + 205),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 0, 255), 2)
                cv2.putText(frame, f'Horiz {vh:.1f} | Vert {vv:+.1f} | Vx {vf[0]:+.1f}  Vy {vf[1]:+.1f} cm/s',
                            (20, panel_y + 240), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 255), 2)
            panel_y += 310

    def _draw_status(self, frame):
        h = frame.shape[0]
        msg, col = self._floor_status_hud(compact=False)
        cv2.putText(frame, msg, (20, h - 70), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)

        states = ' | '.join(
            f'd{did} {self.pub_hz[did]:.0f}Hz {"ARMED" if self.armed_status[did] else "disarmed"}'
            if time.time() - self.last_pub_wall[did] < ARM_ODOM_MAX_AGE_S
            else f'd{did} LOST {"ARMED" if self.armed_status[did] else "disarmed"}'
            for did in self.drone_ids)
        cv2.putText(frame, f'{states} | sel d{self.selected_drone_id}: 1-4 select, A/K arm/disarm, G arm all, SPACE/H land all',
                    (20, h - 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                    (0, 255, 0) if all(time.time() - self.last_pub_wall[d] < ARM_ODOM_MAX_AGE_S
                                       for d in self.drone_ids) else (0, 0, 255), 2)

    # ------------------------------------------------------------------ keys & ROS actions
    def _apply_floor_action(self, action: str):
        """Handle floor-calibration, track-reset, and circle-center actions via keyboard or /aruco/floor_cal_cmd."""
        raw = action.strip()
        if raw.startswith('{'):
            try:
                payload = json.loads(raw)
            except ValueError as exc:
                self.get_logger().warning(f'Invalid JSON on /aruco/floor_cal_cmd "{raw}": {exc}')
                return
            if not isinstance(payload, dict):
                return
            cmd = str(payload.get('cmd') or payload.get('action') or '').strip().lower()
            if cmd == 'set_center_norm':
                try:
                    nx = min(1.0, max(0.0, float(payload['nx'])))
                    ny = min(1.0, max(0.0, float(payload['ny'])))
                except (KeyError, TypeError, ValueError):
                    self.get_logger().warning(f'Invalid set_center_norm payload: {raw}')
                    return
                px = nx * float(self.frame_w)
                py = ny * float(self.frame_h)
                if self.plane is None:
                    self.get_logger().warning('Calibrate floor first before picking circle center from Web Portal.')
                    return
                world_xy = self._pixel_to_world_floor_m(px, py)
                if world_xy is None:
                    self.get_logger().warning('Clicked Web Portal point could not intersect floor plane.')
                    return
                self.circle_center_m = world_xy
                self.pick_center_mode = False
                self._save_floor_calibration()
                self._publish_circle_center()
                self.get_logger().info(
                    f'Circle center set from Web Portal click (norm {nx:.3f}, {ny:.3f}) -> '
                    f'world ({world_xy[0]:+.3f}, {world_xy[1]:+.3f}) m -> /swarm/set_center'
                )
                return
            if cmd == 'reset_center':
                act = 'reset_center'
            else:
                act = cmd
        else:
            act = raw.lower()

        if act in ('reset_tracks', 'r'):
            for tr in self.tracks.values():
                tr.reset()
            was_sampling = self.sampling
            self.sampling = False
            self.sample_bufs = {}
            if was_sampling:
                self.get_logger().info('Marker Kalman tracks reset (and active floor sample cancelled).')
            else:
                self.get_logger().info('Marker Kalman tracks reset.')
        elif act in ('cancel_sample', 'cancel'):
            if self.sampling:
                self.sampling = False
                self.sample_bufs = {}
                self.get_logger().info('Cancelled active floor point sampling.')
        elif act in ('add_point', 'p'):
            self._start_sampling()
        elif act in ('undo', 'u'):
            if self.cal_points:
                n = self.cal_batches.pop() if self.cal_batches else 1
                del self.cal_points[-n:]
                del self.cal_tags[-n:]
                self._refit()
                self.get_logger().info(f'Removed last floor batch ({len(self.cal_points)} remaining).')
        elif act in ('reset_center', 'clear_center'):
            self.circle_center_m = (0.0, 0.0)
            self.pick_center_mode = False
            self._save_floor_calibration()
            self._publish_circle_center()
            self.get_logger().info('Circle center reset to (0.00, 0.00) m -> /swarm/set_center')
        elif act in ('clear', 'x'):
            self.cal_points.clear()
            self.cal_tags.clear()
            self.cal_batches.clear()
            self.plane = None
            self.floor_fit_error = None
            self.sampling = False
            self.sample_bufs = {}
            self.circle_center_m = (0.0, 0.0)
            self.pick_center_mode = False
            self._save_floor_calibration()
            self._publish_circle_center()
            self.get_logger().info('Cleared all floor calibration points.')

    def _floor_cal_cmd_cb(self, msg: String):
        self._apply_floor_action(msg.data)

    def _handle_key(self, key):
        """Returns False when the user asked to quit."""
        if key == ord('q'):
            return False
        elif key == ord('r'):
            self._apply_floor_action('reset_tracks')
        elif key == ord('p'):
            self._apply_floor_action('add_point')
        elif key == ord('u'):
            self._apply_floor_action('undo')
        elif key == ord('x'):
            self._apply_floor_action('clear')
        elif key == ord('c'):
            if self.plane is None:
                self.get_logger().warn('Calibrate floor first (press P) before setting circle center.')
                self.pick_center_mode = False
            else:
                self.pick_center_mode = not self.pick_center_mode
        elif key == ord('a'):
            self._set_arm(True)
        elif key == ord('k'):
            self._set_arm(False)
        elif key == ord('g'):
            self._set_arm_all(True)
        elif key in (ord('h'), 32):
            self._land_all()
        elif ord('1') <= key <= ord('4') and key - ord('0') in self.drone_ids:
            self.selected_drone_id = key - ord('0')
            self.get_logger().info(f'Selected drone {self.selected_drone_id} for A/K controls.')
        elif key == ord('f'):
            self.fullscreen = not self.fullscreen
            prop = cv2.WINDOW_FULLSCREEN if self.fullscreen else cv2.WINDOW_NORMAL
            cv2.setWindowProperty(f'ArUco localization d{self.drone_id}', cv2.WND_PROP_FULLSCREEN, prop)
        return True

    # ------------------------------------------------------------------ main loop
    def run(self):
        if self.camera_topic:
            self.cam = RosTopicCamera(self, self.camera_topic)
        else:
            self.cam = LatestFrameCamera(
                self.camera_index, self.frame_w, self.frame_h,
                self.fps, self.image_format)
            if not self.cam.opened():
                raise RuntimeError(f'Could not open camera at index {self.camera_index}.')
            self.cam.start()

        first = None
        t0 = time.time()
        wait_limit = 15.0 if self.camera_topic else 3.0
        while first is None and rclpy.ok() and (time.time() - t0 < wait_limit):
            if self.camera_topic:
                rclpy.spin_once(self, timeout_sec=0.02)
            first = self.cam.read()
            if first is None:
                time.sleep(0.01)
        if first is None:
            raise RuntimeError(
                f'No frames received from {"ROS topic " + self.camera_topic if self.camera_topic else "camera"}.'
            )

        h, w = first.shape[:2]
        if (w, h) != (self.frame_w, self.frame_h):
            raise RuntimeError(
                f'Camera delivers {w}x{h} but the calibration/parameters expect '
                f'{self.frame_w}x{self.frame_h}; positions would be wrong. '
                'Fix frame_width/frame_height (and recalibrate if needed).')
        self.get_logger().info(
            'Keys: q quit | r reset filters | p add floor points (all visible tags) | u undo last P | x clear calibration | '
            '1-4 select drone | a/k arm/disarm selected | g ARM ALL | SPACE or h LAND ALL')

        fps_t = time.time()
        fps_count = 0
        fps = 0.0
        cam_fps = 0.0
        window = f'ArUco localization d{self.drone_id}'
        if not self.headless:
            cv2.namedWindow(window, cv2.WINDOW_NORMAL)
            cv2.setMouseCallback(window, self._mouse_cb)

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)

            frame = self.cam.read()
            if frame is None:
                if not self.headless:
                    if not self._handle_key(cv2.waitKey(1) & 0xFF):
                        break
                else:
                    time.sleep(0.002)
                continue

            self._process_frame(frame, self.cam.read_ts)

            fps_count += 1
            if time.time() - fps_t >= 1.0:
                dt = time.time() - fps_t
                fps = fps_count / dt
                self._latest_fps = fps
                cam_fps = self.cam.cap_count / dt
                for drone_id in self.drone_ids:
                    self.pub_hz[drone_id] = self.pub_count[drone_id] / dt
                self.cam.cap_count = 0
                self.pub_count = {drone_id: 0 for drone_id in self.drone_ids}
                fps_count = 0
                fps_t = time.time()

            if not self.headless:
                canvas = self._compose_ui(frame, fps=fps, cam_fps=cam_fps)
                preview = cv2.resize(canvas, None, fx=self.display_scale, fy=self.display_scale,
                                     interpolation=cv2.INTER_LINEAR) if (not self.fullscreen and self.display_scale != 1.0) else canvas
                cv2.imshow(window, preview)
                if not self._handle_key(cv2.waitKey(1) & 0xFF):
                    break

    def shutdown(self):
        # Intentionally does NOT publish a disarm: if the drone is flying, cutting the motors
        # would drop it. When /dN_odom stops, pluto_trajectory_controller's sensor-loss
        # failsafe takes over (brief hover, then a gentle descent).
        if getattr(self, '_roi_executor', None) is not None:
            self._roi_executor.shutdown(wait=False)
            self._roi_executor = None
        if self.cam is not None:
            self.cam.release()
        if not self.headless:
            cv2.destroyAllWindows()
        self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoLocalization()
        node.run()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(f'[aruco_localization] ERROR: {e}', file=sys.stderr)
    finally:
        if node is not None:
            node.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
