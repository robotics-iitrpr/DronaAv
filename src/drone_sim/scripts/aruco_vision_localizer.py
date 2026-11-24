#!/usr/bin/env python3
"""
Overhead Ceiling Camera ArUco Vision Localizer, Live HUD & Telemetry Logger.

Real-Hardware & Simulation Features:
1. 3-Camera T-Bar Stereo Triangulation + Single-Camera Upright IPPE/PnP + General Extrinsics Shoelace Fallback,
   with full radial/tangential lens undistortion (`cv2.undistortPoints`) for real USB webcams (e.g. Logitech C920).
2. One-Click Floor & Camera Tilt Auto-Calibration (`/aruco/calibrate_floor` or HUD key `[C]`):
   Automatically estimates real ceiling height `H` and camera mount roll/pitch tilt (`R_w_c`) from
   markers resting on the arena floor (`0..N-1` or dedicated floor reference IDs `40..43`).
3. Per-Drone Marker Mounting Yaw Offset Calibration (`marker_yaw_offsets_deg` / `MARKER_YAW_OFFSETS_DEG`),
   CLAHE glare-recovery fallback under harsh indoor LEDs, and Constant-Velocity Alpha-Beta + Coasting filter.
4. Clock-Domain Isolation (`host_webcam` Unix epoch vs Gazebo sim time) and 16:9 aspect-ratio HUD letterboxing.
"""

import collections
import csv
import json
import math
import os
import random
import shutil
import subprocess
import sys
import threading
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from std_msgs.msg import Empty, Float32, Int32, String, Int32MultiArray
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Vector3, Quaternion

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from generate_swarm_world import build_drone_model_xml, get_scattered_spawns  # noqa: E402


def _wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_cam_extrinsics(x: float, y: float, z: float, roll: float, pitch: float, yaw: float):
    """Compute world camera position and R_w_c / R_c_w from SDF link pose (X forward, Z up -> optical Z forward)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    r_x = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    r_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    r_z = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    r_w_link = r_z @ r_y @ r_x
    r_link_opt = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]], dtype=np.float64)
    r_w_c = r_w_link @ r_link_opt
    p_w = np.array([x, y, z], dtype=np.float64)
    return p_w, r_w_c, r_w_c.T


def build_default_K(width: float, height: float, hfov_rad: float) -> np.ndarray:
    """Build symmetric pinhole camera intrinsic matrix from resolution and horizontal FOV."""
    fx = (width / 2.0) / math.tan(hfov_rad / 2.0)
    return np.array([
        [fx, 0.0, width / 2.0],
        [0.0, fx, height / 2.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)


class ArucoVisionLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_vision_localizer')

        self.declare_parameter('num_drones', int(os.environ.get('NUM_DRONES', '4')))
        self.declare_parameter('ceiling_height_m', float(os.environ.get('CEILING_HEIGHT_M', '3.048')))
        self.declare_parameter('marker_size_m', float(os.environ.get('MARKER_SIZE_M', '0.070')))
        self.declare_parameter('marker_z_offset_m', float(os.environ.get('MARKER_Z_OFFSET_M', '0.028')))
        self.declare_parameter('resting_base_z_m', float(os.environ.get('RESTING_BASE_Z_M', '0.032')))
        self.declare_parameter('marker_yaw_offsets_deg', os.environ.get('MARKER_YAW_OFFSETS_DEG', ''))
        self.declare_parameter('circle_radius_m', 0.74)
        self.declare_parameter('show_gui', True)
        self.declare_parameter('use_multi_cam', True)

        self.max_drones = 10
        self.num_drones = max(1, min(self.max_drones, int(self.get_parameter('num_drones').value)))
        self.initial_sdf_drones = self.num_drones
        self.ceiling_height = float(self.get_parameter('ceiling_height_m').value)
        self.marker_size = float(self.get_parameter('marker_size_m').value)
        self.marker_z_offset = float(self.get_parameter('marker_z_offset_m').value)
        self.resting_base_z = float(self.get_parameter('resting_base_z_m').value)
        self.circle_radius = float(self.get_parameter('circle_radius_m').value)
        self.show_gui = bool(self.get_parameter('show_gui').value)
        self.use_multi_cam = bool(self.get_parameter('use_multi_cam').value)

        yaw_off_str = str(self.get_parameter('marker_yaw_offsets_deg').value).strip()
        self.marker_yaw_offsets = {}
        if yaw_off_str:
            for idx, tok in enumerate(yaw_off_str.split(',')):
                tok = tok.strip()
                if tok:
                    self.marker_yaw_offsets[idx] = math.radians(float(tok))

        self._rebuild_marker_geometry()
        # Transform from FLU body frame (+X fwd=top, +Y left) to canonical IPPE frame (+X right, +Y up)
        self.r_ippe_b = np.array([
            [0.0, -1.0, 0.0],
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0],
        ], dtype=np.float64)

        def _cam_entry(x, y, z, r, p, yw, w, h, fov):
            p_w, r_w_c, r_c_w = build_cam_extrinsics(x, y, z, r, p, yw)
            return {
                'p_w': p_w,
                'R_w_c': r_w_c,
                'R_c_w': r_c_w,
                'K': build_default_K(w, h, fov),
                'dist': np.zeros(5, dtype=np.float64),
            }

        self.cameras = {
            'overhead': _cam_entry(0.0, 0.0, self.ceiling_height, 0.0, math.pi / 2.0, 0.0, 1280.0, 1280.0, 1.28),
            'east': _cam_entry(0.28, 0.0, self.ceiling_height, 0.0, math.pi / 2.0, 0.0, 1152.0, 1152.0, 1.34),
            'west': _cam_entry(-0.28, 0.0, self.ceiling_height, 0.0, math.pi / 2.0, 0.0, 1152.0, 1152.0, 1.34),
        }
        self.p_cam_w = self.cameras['overhead']['p_w']
        self.R_w_c = self.cameras['overhead']['R_w_c']
        self.R_c_w = self.cameras['overhead']['R_c_w']
        self.K = self.cameras['overhead']['K']
        self.dist_coeffs = self.cameras['overhead']['dist']

        self.use_new_aruco_api = hasattr(cv2.aruco, 'ArucoDetector')
        if self.use_new_aruco_api:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()

        # Tuned for 4-7 cm micro-markers (~14-40 px apparent span) & indoor vibration/lighting
        self.aruco_params.minMarkerPerimeterRate = 0.01
        self.aruco_params.polygonalApproxAccuracyRate = 0.05
        self.aruco_params.adaptiveThreshWinSizeMin = 3
        self.aruco_params.adaptiveThreshWinSizeMax = 23
        self.aruco_params.adaptiveThreshWinSizeStep = 10
        if hasattr(self.aruco_params, 'minOtsuStdDev'):
            self.aruco_params.minOtsuStdDev = 4.0
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params.cornerRefinementWinSize = 3
        if self.use_new_aruco_api:
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))

        cam_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(
            CameraInfo, '/overhead_camera/camera_info',
            lambda m: self.camera_info_cb('overhead', m), 10
        )
        self.create_subscription(
            Image, '/overhead_camera/image_raw',
            lambda m: self.cam_image_cb('overhead', m), cam_qos
        )
        if self.use_multi_cam:
            self.create_subscription(
                CameraInfo, '/side_camera_east/camera_info',
                lambda m: self.camera_info_cb('east', m), 10
            )
            self.create_subscription(
                Image, '/side_camera_east/image_raw',
                lambda m: self.cam_image_cb('east', m), cam_qos
            )
            self.create_subscription(
                CameraInfo, '/side_camera_west/camera_info',
                lambda m: self.camera_info_cb('west', m), 10
            )
            self.create_subscription(
                Image, '/side_camera_west/image_raw',
                lambda m: self.cam_image_cb('west', m), cam_qos
            )

        self.create_subscription(String, '/swarm/status_text', self.status_text_cb, 10)
        self.create_subscription(String, '/swarm/set_task', self.external_task_cb, 10)
        self.create_subscription(String, '/swarm/request_restart', self.external_restart_cb, 10)
        self.create_subscription(Int32, '/swarm/request_num_drones', self.request_num_drones_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self.external_estop_cb, 10)
        self.create_subscription(String, '/aruco/simulate_dropout', self.simulate_dropout_cb, 10)
        self.create_subscription(Empty, '/aruco/calibrate_floor', self.calibrate_floor_cb, 10)
        self.create_subscription(String, '/aruco/set_config', self.set_aruco_config_cb, 10)

        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)
        self.estop_pub = self.create_publisher(Empty, '/swarm/emergency_stop', 10)
        self.task_pub = self.create_publisher(String, '/swarm/set_task', 10)
        self.num_drones_pub = self.create_publisher(Int32, '/swarm/set_num_drones', 10)
        self.debug_img_pub = self.create_publisher(Image, '/overhead_camera/aruco_debug', 5)

        self.desired_poses = {}
        self.gt_poses = {}
        self.latest_magis_rc = {}
        self.latest_tof = {}
        self.latest_battery_v = {}
        self.odom_pubs = {}
        for i in range(self.max_drones):
            self.create_subscription(
                Odometry,
                f'/drone_{i}/desired_state',
                lambda msg, idx=i: self.desired_cb(idx, msg),
                10
            )
            self.create_subscription(
                Odometry,
                f'/model/drone_{i}/odometry',
                lambda msg, idx=i: self.gt_cb(idx, msg),
                10
            )
            self.create_subscription(
                Int32MultiArray,
                f'/drone_{i}/magis_rc',
                lambda msg, idx=i: self.magis_rc_cb(idx, msg),
                10
            )
            self.create_subscription(
                Float32,
                f'/drone_{i}/tof_range',
                lambda msg, idx=i: self.tof_cb(idx, msg),
                10
            )
            self.create_subscription(
                Float32,
                f'/drone_{i}/battery_v',
                lambda msg, idx=i: self.battery_cb(idx, msg),
                5
            )
            self.odom_pubs[i] = self.create_publisher(Odometry, f'/aruco/drone_{i}/odometry', 10)

        self.filtered_poses = {}
        self.filtered_vels = {}
        self.filtered_yaws = {}
        self.prev_tick_poses = {}
        self.prev_tick_vels = {}
        self.prev_tick_times = {}
        self.last_measured_sim_times = {}
        self.coasting_logged = set()
        self.simulated_dropout_until = {}
        self.ever_tracked_ids = set()
        self.pose_trails = {i: collections.deque(maxlen=32) for i in range(self.max_drones)}
        self.cam_detections = {'overhead': {}, 'east': {}, 'west': {}}
        self.latest_floor_ref_corners = {}
        self.aux_preview_bgr = {'east': None, 'west': None}
        self.last_fusion_cam_counts = {}
        self.cam_frame_sim_time = {'overhead': -1.0, 'east': -1.0, 'west': -1.0}
        self.cam_last_wall_time = {'overhead': 0.0, 'east': 0.0, 'west': 0.0}
        self.pending_tick = None
        self.latest_corners = {}
        self.last_sim_times = {}
        self.global_last_sim_time = 0.0
        self.wall_clock_epoch0 = None
        self.host_webcam_until_mono = 0.0
        self.using_real_camera = False
        self.latest_bgr_frame = None
        self.reset_in_progress = False
        self.banner_flash_until = 0.0
        self.banner_text = ''
        self.active_task_mode = 'line_wave'
        self.swarm_status_text = 'Waiting for 10ft ArUco lock...'
        self.gz_available = shutil.which('gz') is not None

        # Clickable Button Rectangles in 1000x640 HUD coordinates (6 Mission/Safety + 2 Drone Count +/-)
        self.btn_task1 = (652, 8, 762, 35)
        self.btn_task2 = (768, 8, 892, 35)
        self.btn_land = (898, 8, 988, 35)
        self.btn_restart = (652, 39, 758, 65)
        self.btn_randomize = (764, 39, 876, 65)
        self.btn_estop = (882, 39, 988, 65)
        self.btn_drones_minus = (850, 248, 878, 267)
        self.btn_drones_plus = (958, 248, 986, 267)
        self.mouse_callback_registered = False

        self.gui_available = bool(self.show_gui)
        self.window_name = 'Drona Swarm Monitor | 10ft Overhead Camera & Desired vs Current Overlay'

        self._init_csv_loggers()

        self.frame_count = 0
        self.hud_tick = 0
        self.fusion_gate_timer = self.create_timer(0.010, self._check_pending_fusion_cb)
        self.log_timer = self.create_timer(1.5, self.log_status_cb)
        self.csv_timer = self.create_timer(0.20, self.csv_log_cb)
        self.csv_flush_timer = self.create_timer(2.5, self.flush_csv_cb)
        if self.gui_available:
            self.gui_timer = self.create_timer(0.066, self.gui_render_cb)
        else:
            self.debug_pub_timer = self.create_timer(0.20, self.hud_pub_cb)

        self.get_logger().info(
            'ArUco Overhead Vision Localizer active! '
            'Shortcuts: [1]=Line, [2]=Circle, [L]=Land, [C]=Calibrate Floor/Tilt, [R]=Restart, [N]=Random, [E]=E-STOP.'
        )

    def _init_csv_loggers(self):
        self.csv_lock = threading.Lock()
        self._ws_file_lock = threading.Lock()
        self._ws_flush_in_progress = False
        self.csv_rows = []
        self.tmp_flushed_count = 0
        self.ws_flushed_count = 0
        self.last_ws_flush_time = time.monotonic()

        header = [
            'sim_time', 'task_mode', 'drone_id',
            'des_x', 'des_y', 'des_z',
            'aruco_x', 'aruco_y', 'aruco_z',
            'gt_x', 'gt_y', 'gt_z',
            'pos_err_cm', 'aruco_err_cm', 'min_sep_m',
            'rc_roll', 'rc_pitch', 'rc_throttle', 'rc_yaw'
        ]
        self.tmp_csv_path = None
        self.ws_csv_path = None

        try:
            with open('/tmp/drona_swarm_telemetry.csv', 'w', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(header)
            self.tmp_csv_path = '/tmp/drona_swarm_telemetry.csv'
            self.get_logger().info(f'Flight telemetry CSV logging to: {self.tmp_csv_path}')
        except OSError:
            pass

        for ws_base in [
            os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'telemetry_logs'),
            os.path.expanduser('~/DronaAv/telemetry_logs'),
            os.path.join(os.getcwd(), 'telemetry_logs'),
        ]:
            try:
                norm_dir = os.path.abspath(ws_base)
                os.makedirs(norm_dir, exist_ok=True)
                cand = os.path.join(norm_dir, 'swarm_flight_log.csv')
                with open(cand, 'w', newline='', encoding='utf-8') as f:
                    csv.writer(f).writerow(header)
                self.ws_csv_path = cand
                self.get_logger().info(f'Flight telemetry CSV logging to: {self.ws_csv_path}')
                break
            except OSError:
                continue

        self.event_log_paths = []
        for ev_cand in [
            '/tmp/drona_swarm_events.log',
            os.path.join(os.path.dirname(self.ws_csv_path), 'swarm_events.log') if self.ws_csv_path else None,
        ]:
            if not ev_cand:
                continue
            try:
                with open(ev_cand, 'w', encoding='utf-8') as f:
                    f.write(f'# Drona Swarm System Events Log (started {time.strftime("%Y-%m-%d %H:%M:%S")})\n')
                self.event_log_paths.append(ev_cand)
            except OSError:
                pass
        self._log_event('INIT', f'Localizer started (num_drones={self.num_drones}, multi_cam={self.use_multi_cam})')

    def _log_event(self, category: str, message: str):
        line = f'[{time.strftime("%H:%M:%S")} | sim={self.global_last_sim_time:6.2f}s] [{category}] {message}\n'
        for p in getattr(self, 'event_log_paths', []):
            try:
                with open(p, 'a', encoding='utf-8') as f:
                    f.write(line)
            except OSError:
                pass

    def status_text_cb(self, msg: String):
        if msg.data != self.swarm_status_text:
            self.swarm_status_text = msg.data
            self._log_event('STAGE', msg.data)

    def external_task_cb(self, msg: String):
        mode = msg.data.strip().lower()
        if mode in ('line_wave', 'circle_wave', 'land'):
            self.active_task_mode = mode
            self._log_event('TASK_CMD', f'Mode -> {mode}')

    def external_estop_cb(self, _msg: Empty):
        self.active_task_mode = 'estop'
        self.banner_text = 'EMERGENCY STOP - MOTORS KILLED!'
        self.banner_flash_until = time.time() + 2.5
        self._log_event('E_STOP', 'Emergency motor stop triggered')

    def simulate_dropout_cb(self, msg: String):
        """Inject controlled marker blackout '<drone_id>:<duration_s>' to validate interruption resilience."""
        try:
            parts = msg.data.strip().split(':')
            d_id = int(parts[0])
            dur = float(parts[1]) if len(parts) > 1 else 0.35
            self.simulated_dropout_until[d_id] = self.global_last_sim_time + max(0.05, min(2.0, dur))
            self._log_event('DROPOUT_TEST', f'Injected {dur:.2f}s tracking blackout on drone_{d_id}')
        except Exception:
            pass

    def _rebuild_marker_geometry(self):
        half_l = self.marker_size / 2.0
        self.obj_pts = np.array([
            [ half_l,  half_l, 0.0],
            [ half_l, -half_l, 0.0],
            [-half_l, -half_l, 0.0],
            [-half_l,  half_l, 0.0],
        ], dtype=np.float64)
        # Canonical OpenCV SOLVEPNP_IPPE_SQUARE order: [-L,+L,0], [+L,+L,0], [+L,-L,0], [-L,-L,0]
        self.ippe_obj_pts = np.array([
            [-half_l,  half_l, 0.0],
            [ half_l,  half_l, 0.0],
            [ half_l, -half_l, 0.0],
            [-half_l, -half_l, 0.0],
        ], dtype=np.float64)

    def calibrate_floor_cb(self, _msg: Empty):
        self.calibrate_floor_extrinsics()

    def set_aruco_config_cb(self, msg: String):
        try:
            cfg = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'[ARUCO CFG] Invalid JSON config: {exc}')
            return

        changed = False
        if cfg.get('marker_size_m') is not None:
            ms = float(cfg['marker_size_m'])
            if 0.02 <= ms <= 0.25:
                self.marker_size = ms
                self._rebuild_marker_geometry()
                changed = True

        if cfg.get('ceiling_height_m') is not None:
            ch = float(cfg['ceiling_height_m'])
            if 1.2 <= ch <= 6.0:
                self.ceiling_height = ch
                self.cameras['overhead']['p_w'][2] = self.ceiling_height
                self.p_cam_w = self.cameras['overhead']['p_w']
                for k in ('east', 'west'):
                    if k in self.cameras:
                        self.cameras[k]['p_w'][2] = self.ceiling_height
                changed = True

        if changed:
            self.banner_text = f'ARUCO CFG: {self.marker_size * 100.0:.1f}cm | H={self.ceiling_height:.2f}m'
            self.banner_flash_until = time.monotonic() + 2.5
            self.get_logger().info(f'[ARUCO CFG] {self.banner_text}')

    def calibrate_floor_extrinsics(self) -> bool:
        """
        One-click real-world camera height + mount tilt calibration from markers resting flat on the floor.
        Uses 2-pass undistorted projective area depth + 3D SVD plane fitting across floor markers
        (immune to 20-25px single-marker PnP normal noise on 720p/1080p webcams).
        """
        cam = self.cameras['overhead']
        source_items = (
            [(mid, pts, 0.002) for mid, pts in self.latest_floor_ref_corners.items()]
            if self.latest_floor_ref_corners
            else [(mid, pts, self.resting_base_z + self.marker_z_offset) for mid, pts in self.latest_corners.items()]
        )
        if not source_items:
            self.get_logger().warn('[CALIBRATE] No ArUco markers visible in overhead camera for floor calibration!')
            return False

        ray_entries = []  # (mid, cx_n, cy_n, dx_n, dy_n, area_n, z_true)
        for mid, img_pts, z_true in source_items:
            norm_pts = self._undistort_norm_pts(cam, img_pts)
            xn, yn = norm_pts[:, 0], norm_pts[:, 1]
            area_n = float(0.5 * abs(np.dot(xn, np.roll(yn, -1)) - np.dot(yn, np.roll(xn, -1))))
            if area_n > 1e-6:
                dx_n = float(0.5 * (xn[0] + xn[1]) - 0.5 * (xn[2] + xn[3]))
                dy_n = float(0.5 * (yn[0] + yn[1]) - 0.5 * (yn[2] + yn[3]))
                ray_entries.append((int(mid), float(np.mean(xn)), float(np.mean(yn)), dx_n, dy_n, area_n, float(z_true)))

        if not ray_entries:
            self.get_logger().warn('[CALIBRATE] Invalid marker geometry for floor calibration!')
            return False

        # Relaxed fixed-point projective depth + SVD plane fit: Z_c = L * sqrt(|r_hat . n_z_c| / area_n)
        n_z_c = np.array([0.0, 0.0, -1.0], dtype=np.float64)
        pts_c = np.zeros((len(ray_entries), 3), dtype=np.float64)
        for _pass_idx in range(5):
            for idx_r, (_mid, cx_n, cy_n, _dxn, _dyn, area_n, _zt) in enumerate(ray_entries):
                r_dot_n = max(0.35, abs(cx_n * n_z_c[0] + cy_n * n_z_c[1] + n_z_c[2]))
                z_c = (self.marker_size * 0.990) * math.sqrt(r_dot_n / area_n)
                pts_c[idx_r] = [cx_n * z_c, cy_n * z_c, z_c]
            if len(ray_entries) >= 3:
                centered = pts_c - np.mean(pts_c, axis=0)
                _, sing_vals, vt = np.linalg.svd(centered)
                if len(sing_vals) >= 2 and sing_vals[1] > 0.08:
                    n_cand = vt[-1, :].copy()
                    if n_cand[2] > 0.0:
                        n_cand = -n_cand
                    if n_cand[2] < -0.70:
                        n_blend = 0.67 * (n_cand / np.linalg.norm(n_cand)) + 0.33 * n_z_c
                        n_z_c = n_blend / np.linalg.norm(n_blend)

        # Recover full 3D camera yaw + tilt: align world +X with floor markers' forward (+X) edges (accounting for sticker yaw offsets)
        x_candidates = []
        for idx_r, (mid, _cx, _cy, dx_n, dy_n, _ar, _zt) in enumerate(ray_entries):
            v_s = np.array([dx_n, dy_n, 0.0], dtype=np.float64)
            v_t = v_s - np.dot(v_s, n_z_c) * n_z_c
            vn = float(np.linalg.norm(v_t))
            if vn > 1e-6:
                v_t /= vn
                psi_off = self.marker_yaw_offsets.get(mid, 0.0)
                x_cand = math.cos(psi_off) * v_t - math.sin(psi_off) * np.cross(n_z_c, v_t)
                x_candidates.append(x_cand)

        x_ref_c = np.mean(x_candidates, axis=0) if x_candidates else np.array([0.0, -1.0, 0.0], dtype=np.float64)
        if np.linalg.norm(x_ref_c) < 1e-3:
            x_ref_c = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        x_axis_c = x_ref_c - np.dot(x_ref_c, n_z_c) * n_z_c
        x_axis_c /= np.linalg.norm(x_axis_c)
        y_axis_c = np.cross(n_z_c, x_axis_c)
        y_axis_c /= np.linalg.norm(y_axis_c)

        r_c_w_new = np.column_stack([x_axis_c, y_axis_c, n_z_c])
        r_w_c_new = r_c_w_new.T

        # Estimate true ceiling height H so floor markers lie at their exact resting height z_true
        h_estimates = []
        xy_world_pts = []
        for idx_r, (_mid, _cx, _cy, _dxn, _dyn, _ar, z_true) in enumerate(ray_entries):
            v_w = r_w_c_new @ pts_c[idx_r]
            h_estimates.append(z_true - float(v_w[2]))
            xy_world_pts.append(v_w[:2])
        h_new = float(np.median(h_estimates))

        if self.latest_floor_ref_corners:
            mean_v_xy = np.mean(xy_world_pts, axis=0)
            cam_x, cam_y = -float(mean_v_xy[0]), -float(mean_v_xy[1])
        else:
            cam_x, cam_y = 0.0, 0.0

        self.ceiling_height = h_new
        cam['p_w'] = np.array([cam_x, cam_y, h_new], dtype=np.float64)
        cam['R_w_c'] = r_w_c_new
        cam['R_c_w'] = r_c_w_new
        self.p_cam_w = cam['p_w']
        self.R_w_c = r_w_c_new
        self.R_c_w = r_c_w_new

        for side_key, dx_bar in (('east', 0.28), ('west', -0.28)):
            if side_key in self.cameras:
                self.cameras[side_key]['p_w'] = np.array([cam_x + dx_bar, cam_y, h_new], dtype=np.float64)
                self.cameras[side_key]['R_w_c'] = r_w_c_new.copy()
                self.cameras[side_key]['R_c_w'] = r_c_w_new.copy()

        tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, -float(n_z_c[2])))))
        self._clear_local_filter_state()
        self.reset_pub.publish(Empty())
        self.banner_text = f'FLOOR CALIBRATED: H={h_new:.2f}m, TILT={tilt_deg:.1f}deg'
        self.banner_flash_until = time.time() + 2.6
        msg_str = f'Floor & tilt calibrated from {len(ray_entries)} marker(s): H={h_new:.3f}m, cam_tilt={tilt_deg:.2f}deg'
        self.get_logger().info(f'[CALIBRATED] {msg_str}')
        self._log_event('CALIBRATED', msg_str)
        return True

    def tof_cb(self, drone_idx: int, msg: Float32):
        if math.isfinite(msg.data) and 0.01 <= msg.data <= 3.0:
            self.latest_tof[drone_idx] = (float(msg.data), time.monotonic())

    def battery_cb(self, drone_idx: int, msg: Float32):
        if math.isfinite(msg.data) and 2.0 <= msg.data <= 5.0:
            self.latest_battery_v[drone_idx] = float(msg.data)

    def external_restart_cb(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == 'randomize':
            self.trigger_sim_restart(randomize_spawns=True)
        elif cmd in ('restart', 'reset', ''):
            self.trigger_sim_restart(randomize_spawns=False)

    def magis_rc_cb(self, drone_idx: int, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.latest_magis_rc[drone_idx] = list(msg.data[:4])

    def _clear_local_filter_state(self):
        self.filtered_poses.clear()
        self.filtered_vels.clear()
        self.filtered_yaws.clear()
        self.prev_tick_poses.clear()
        self.prev_tick_vels.clear()
        self.prev_tick_times.clear()
        self.last_measured_sim_times.clear()
        self.coasting_logged.clear()
        self.simulated_dropout_until.clear()
        self.ever_tracked_ids.clear()
        for tr in self.pose_trails.values():
            tr.clear()
        for cam_map in self.cam_detections.values():
            cam_map.clear()
        self.cam_frame_sim_time = {'overhead': -1.0, 'east': -1.0, 'west': -1.0}
        self.pending_tick = None
        self.last_fusion_cam_counts.clear()
        self.latest_corners.clear()
        self.last_sim_times.clear()
        self.desired_poses.clear()

    def _send_task_command(self, task_mode: str):
        self.active_task_mode = task_mode
        self.task_pub.publish(String(data=task_mode))
        labels = {
            'line_wave': 'SWITCHED TO TASK 1: LINE WAVE',
            'circle_wave': 'SWITCHED TO TASK 2: CIRCLE WAVE',
            'land': 'EXECUTING SAFE LANDING...',
        }
        self.banner_text = labels.get(task_mode, task_mode.upper())
        self.banner_flash_until = time.time() + 1.8

    def request_num_drones_cb(self, msg: Int32):
        self.set_deployed_drones(int(msg.data))

    def set_deployed_drones(self, new_n: int):
        """Live GUI swarm size scaling (1..10 drones) across ROS 2 nodes and Gazebo world."""
        target_n = max(1, min(self.max_drones, int(new_n)))
        if target_n == self.num_drones or self.reset_in_progress:
            return
        self.num_drones = target_n
        self.circle_radius = (
            0.45 if target_n == 1 else min(1.05, max(0.74, (target_n * 0.36) / (2.0 * math.pi)))
        )
        self.num_drones_pub.publish(Int32(data=target_n))
        self._log_event('DRONE_COUNT', f'Updated deployed drone count via GUI -> N={target_n}')
        self.get_logger().info(f'>>> GUI updated deployed drone count: N={target_n}')
        label = f'DEPLOYING {target_n} DRONE{"S" if target_n != 1 else ""}...'
        self.trigger_sim_restart(randomize_spawns=False, custom_banner=label)

    def trigger_sim_restart(self, randomize_spawns: bool = False, custom_banner: str = ''):
        if self.reset_in_progress:
            return
        self.reset_in_progress = True
        if custom_banner:
            self.banner_text = custom_banner
        else:
            self.banner_text = 'RANDOMIZING SPAWNS & RESTARTING...' if randomize_spawns else 'RESTARTING MISSION...'
        self.banner_flash_until = time.time() + 2.2

        self._clear_local_filter_state()
        self.num_drones_pub.publish(Int32(data=self.num_drones))
        self.reset_pub.publish(Empty())

        if not self.gz_available or self.using_real_camera:
            if self.active_task_mode in ('land', 'estop'):
                self.active_task_mode = 'line_wave'
            self.reset_in_progress = False
            self.get_logger().info(f'>>> Mission state reset (N={self.num_drones}, real hardware / non-Gazebo mode).')
            return

        def _worker():
            try:
                target_n = self.num_drones
                subprocess.run(
                    [
                        'gz', 'service', '-s', '/world/multicopter/control',
                        '--reqtype', 'gz.msgs.WorldControl',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1500',
                        '--req', 'reset: {all: true}, pause: false',
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )

                if randomize_spawns:
                    pts = []
                    min_sp = 0.62 if target_n <= 4 else max(0.38, 0.62 - 0.04 * (target_n - 4))
                    for _ in range(target_n):
                        for _attempt in range(120):
                            rx = round(random.uniform(-1.00, 1.00), 2)
                            ry = round(random.uniform(-1.10, 1.10), 2)
                            if all(math.hypot(rx - px, ry - py) >= min_sp for px, py in pts):
                                pts.append((rx, ry))
                                break
                        else:
                            cols = [-0.90, 0.0, 0.90]
                            rows = [-1.05, -0.35, 0.35, 1.05]
                            grid_pts = [(cx, cy) for cy in rows for cx in cols]
                            fallback = next(
                                (p for p in grid_pts if all(math.hypot(p[0] - px, p[1] - py) >= min_sp for px, py in pts)),
                                grid_pts[len(pts) % len(grid_pts)]
                            )
                            pts.append(fallback)
                else:
                    pts = get_scattered_spawns(target_n)

                # 1. Position or dynamically spawn active drones 0 .. target_n - 1
                for idx, (rx, ry) in enumerate(pts):
                    yaw_val = round(random.uniform(-0.35, 0.35), 3) if randomize_spawns else 0.0
                    qz = math.sin(0.5 * yaw_val)
                    qw = math.cos(0.5 * yaw_val)
                    if idx < self.initial_sdf_drones:
                        if randomize_spawns or target_n != self.initial_sdf_drones:
                            req_str = (
                                f'name: "drone_{idx}", '
                                f'position: {{x: {rx}, y: {ry}, z: 0.035}}, '
                                f'orientation: {{x: 0.0, y: 0.0, z: {qz:.4f}, w: {qw:.4f}}}'
                            )
                            subprocess.run(
                                [
                                    'gz', 'service', '-s', '/world/multicopter/set_pose',
                                    '--reqtype', 'gz.msgs.Pose',
                                    '--reptype', 'gz.msgs.Boolean',
                                    '--timeout', '1000',
                                    '--req', req_str,
                                ],
                                stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL,
                            )
                    else:
                        sdf_path = f'/tmp/gui_spawn_drone_{idx}.sdf'
                        model_xml = build_drone_model_xml(idx, rx, ry, self.marker_size)
                        with open(sdf_path, 'w', encoding='utf-8') as sf:
                            sf.write(f'<?xml version="1.0" ?>\n<sdf version="1.6">\n{model_xml}\n</sdf>\n')
                        subprocess.run(
                            [
                                'gz', 'service', '-s', '/world/multicopter/create',
                                '--reqtype', 'gz.msgs.EntityFactory',
                                '--reptype', 'gz.msgs.Boolean',
                                '--timeout', '2000',
                                '--req', f'sdf_filename: "{sdf_path}"',
                            ],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                        )

                # 2. Park any surplus initial SDF drones (target_n .. initial_sdf_drones - 1) safely outside arena & camera FOV
                for park_idx in range(target_n, self.initial_sdf_drones):
                    px_out = 3.8 + 0.45 * park_idx
                    req_park = (
                        f'name: "drone_{park_idx}", '
                        f'position: {{x: {px_out:.2f}, y: 3.80, z: 0.035}}, '
                        f'orientation: {{x: 0.0, y: 0.0, z: 0.0, w: 1.0}}'
                    )
                    subprocess.run(
                        [
                            'gz', 'service', '-s', '/world/multicopter/set_pose',
                            '--reqtype', 'gz.msgs.Pose',
                            '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '1000',
                            '--req', req_park,
                        ],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    )

                subprocess.run(
                    [
                        'gz', 'service', '-s', '/world/multicopter/control',
                        '--reqtype', 'gz.msgs.WorldControl',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1000',
                        '--req', 'pause: false',
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                time.sleep(0.15)
                self._clear_local_filter_state()
                self.global_last_sim_time = 0.0
                if self.active_task_mode in ('land', 'estop'):
                    self.active_task_mode = 'line_wave'
                self.num_drones_pub.publish(Int32(data=target_n))
                self.reset_pub.publish(Empty())
                self.get_logger().info(
                    f'>>> Simulation active with N={target_n} drones!' + (' (Random spawns)' if randomize_spawns else '')
                )
            finally:
                self.reset_in_progress = False

        threading.Thread(target=_worker, daemon=True).start()

    def _trigger_estop(self):
        self.active_task_mode = 'estop'
        self.estop_pub.publish(Empty())
        self.banner_text = 'EMERGENCY STOP - MOTORS KILLED!'
        self.banner_flash_until = time.time() + 2.5
        self._log_event('E_STOP', 'Emergency motor stop triggered from HUD')

    def on_mouse_click(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if self.btn_task1[0] <= x <= self.btn_task1[2] and self.btn_task1[1] <= y <= self.btn_task1[3]:
            self._send_task_command('line_wave')
        elif self.btn_task2[0] <= x <= self.btn_task2[2] and self.btn_task2[1] <= y <= self.btn_task2[3]:
            self._send_task_command('circle_wave')
        elif self.btn_land[0] <= x <= self.btn_land[2] and self.btn_land[1] <= y <= self.btn_land[3]:
            self._send_task_command('land')
        elif self.btn_restart[0] <= x <= self.btn_restart[2] and self.btn_restart[1] <= y <= self.btn_restart[3]:
            self.trigger_sim_restart(randomize_spawns=False)
        elif self.btn_randomize[0] <= x <= self.btn_randomize[2] and self.btn_randomize[1] <= y <= self.btn_randomize[3]:
            self.trigger_sim_restart(randomize_spawns=True)
        elif self.btn_estop[0] <= x <= self.btn_estop[2] and self.btn_estop[1] <= y <= self.btn_estop[3]:
            self._trigger_estop()
        elif self.btn_drones_minus[0] <= x <= self.btn_drones_minus[2] and self.btn_drones_minus[1] <= y <= self.btn_drones_minus[3]:
            self.set_deployed_drones(self.num_drones - 1)
        elif self.btn_drones_plus[0] <= x <= self.btn_drones_plus[2] and self.btn_drones_plus[1] <= y <= self.btn_drones_plus[3]:
            self.set_deployed_drones(self.num_drones + 1)

    def camera_info_cb(self, cam_id: str, msg: CameraInfo):
        cam = self.cameras.get(cam_id)
        if cam is None:
            return
        is_host = msg.header.frame_id.startswith('host_')
        if not is_host and time.monotonic() < self.host_webcam_until_mono:
            return
        if len(msg.k) == 9 and msg.k[0] > 0:
            cam['K'] = np.array(msg.k, dtype=np.float64).reshape((3, 3))
        if len(msg.d) > 0:
            cam['dist'] = np.array(msg.d, dtype=np.float64)
        else:
            cam['dist'] = np.zeros(5, dtype=np.float64)
        if cam_id == 'overhead':
            self.K = cam['K']
            self.dist_coeffs = cam['dist']

    def desired_cb(self, drone_idx: int, msg: Odometry):
        p = msg.pose.pose.position
        self.desired_poses[drone_idx] = np.array([p.x, p.y, p.z], dtype=np.float64)

    def gt_cb(self, drone_idx: int, msg: Odometry):
        p = msg.pose.pose.position
        self.gt_poses[drone_idx] = np.array([p.x, p.y, p.z], dtype=np.float64)

    @staticmethod
    def _undistort_norm_pts(cam: dict, img_pts: np.ndarray) -> np.ndarray:
        """Convert pixel coordinates (N,2) to undistorted normalized optical coordinates (x_n, y_n)."""
        k_mat = cam['K']
        dist = cam['dist']
        if dist is not None and len(dist) >= 4 and np.any(np.abs(dist) > 1e-8):
            und = cv2.undistortPoints(img_pts.reshape(-1, 1, 2), k_mat, dist)
            return und.reshape(-1, 2)
        fx, fy = k_mat[0, 0], k_mat[1, 1]
        cx_k, cy_k = k_mat[0, 2], k_mat[1, 2]
        out = np.empty_like(img_pts, dtype=np.float64)
        out[:, 0] = (img_pts[:, 0] - cx_k) / fx
        out[:, 1] = (img_pts[:, 1] - cy_k) / fy
        return out

    def project_world_to_pixel(self, p_world: np.ndarray):
        p_cam = self.R_c_w @ (p_world - self.p_cam_w)
        if p_cam[2] <= 0.05:
            return None
        if self.dist_coeffs is not None and len(self.dist_coeffs) >= 4 and np.any(np.abs(self.dist_coeffs) > 1e-8):
            uv_proj, _ = cv2.projectPoints(
                p_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.dist_coeffs
            )
            u, v = float(uv_proj[0, 0, 0]), float(uv_proj[0, 0, 1])
        else:
            u = self.K[0, 0] * (p_cam[0] / p_cam[2]) + self.K[0, 2]
            v = self.K[1, 1] * (p_cam[1] / p_cam[2]) + self.K[1, 2]
        return int(round(u)), int(round(v))

    def _compute_min_separation(self):
        ids = sorted(self.filtered_poses.keys())
        if len(ids) < 2:
            return None
        min_d = float('inf')
        for idx_a in range(len(ids)):
            for idx_b in range(idx_a + 1, len(ids)):
                d = float(np.linalg.norm(self.filtered_poses[ids[idx_a]] - self.filtered_poses[ids[idx_b]]))
                if d < min_d:
                    min_d = d
        return min_d

    def _triangulate_marker_3d(self, views):
        """Triangulate 4 ordered undistorted ArUco corners in 3D world space and align body frame via Kabsch SVD."""
        p_corners = np.zeros((4, 3), dtype=np.float64)
        rays_by_cam = []
        for cam_id, img_pts in views:
            cam = self.cameras[cam_id]
            norm_pts = self._undistort_norm_pts(cam, img_pts)
            dirs = np.empty((4, 3), dtype=np.float64)
            for c_idx in range(4):
                ray_c = np.array([norm_pts[c_idx, 0], norm_pts[c_idx, 1], 1.0])
                d_w = cam['R_w_c'] @ ray_c
                d_w /= np.linalg.norm(d_w)
                dirs[c_idx] = d_w
            rays_by_cam.append((cam['p_w'], dirs))

        for c_idx in range(4):
            mat_a = np.zeros((3, 3), dtype=np.float64)
            vec_b = np.zeros(3, dtype=np.float64)
            for p_cam, dirs in rays_by_cam:
                d_w = dirs[c_idx]
                p_proj = np.eye(3) - np.outer(d_w, d_w)
                mat_a += p_proj
                vec_b += p_proj @ p_cam
            if abs(np.linalg.det(mat_a)) < 1e-4:
                return None
            try:
                p_c = np.linalg.solve(mat_a, vec_b)
            except np.linalg.LinAlgError:
                return None
            for p_cam, dirs in rays_by_cam:
                diff = p_c - p_cam
                d_w = dirs[c_idx]
                perp = float(np.linalg.norm(diff - np.dot(diff, d_w) * d_w))
                if perp >= 0.05:
                    return None
            p_corners[c_idx] = p_c

        p_marker_w = np.mean(p_corners, axis=0)
        if not (-0.08 <= p_marker_w[2] <= (self.ceiling_height - 0.20)):
            return None
        side_len = float(np.linalg.norm(p_corners[1] - p_corners[0]))
        if not (0.6 * self.marker_size < side_len < 1.45 * self.marker_size):
            return None

        q_pts = p_corners - p_marker_w
        h_mat = self.obj_pts.T @ q_pts
        u_mat, _, vt_mat = np.linalg.svd(h_mat)
        r_w_b = vt_mat.T @ u_mat.T
        if np.linalg.det(r_w_b) < 0.0:
            vt_mat[-1, :] *= -1.0
            r_w_b = vt_mat.T @ u_mat.T
        if r_w_b[2, 2] <= 0.55:
            return None

        p_raw = p_marker_w - r_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
        yaw = math.atan2(r_w_b[1, 0], r_w_b[0, 0])
        return p_raw, yaw, len(views)

    def _solve_single_cam_pnp(self, cam_id: str, img_pts: np.ndarray, prev_pos):
        """Upright single-camera IPPE + iterative refinement anchored by undistorted projective Shoelace Z."""
        cam = self.cameras[cam_id]
        k_mat = cam['K']
        dist = cam['dist']
        r_w_c = cam['R_w_c']
        p_cam_w = cam['p_w']

        p_shoelace = None
        yaw_shoelace = 0.0
        if cam_id == 'overhead':
            norm_pts = self._undistort_norm_pts(cam, img_pts)
            xn, yn = norm_pts[:, 0], norm_pts[:, 1]
            area_n = 0.5 * abs(np.dot(xn, np.roll(yn, -1)) - np.dot(yn, np.roll(xn, -1)))
            if area_n >= 1e-6:
                cx_n = float(np.mean(xn))
                cy_n = float(np.mean(yn))
                n_z_c = cam['R_c_w'][:, 2]
                r_dot_n = max(0.35, abs(cx_n * n_z_c[0] + cy_n * n_z_c[1] + n_z_c[2]))
                z_cam_seed = (self.marker_size * 0.990) * math.sqrt(r_dot_n / area_n)
                p_marker_c = np.array([cx_n * z_cam_seed, cy_n * z_cam_seed, z_cam_seed], dtype=np.float64)
                p_shoelace = (p_cam_w + r_w_c @ p_marker_c) - np.array([0.0, 0.0, self.marker_z_offset])
                dx_n = 0.5 * (xn[0] + xn[1]) - 0.5 * (xn[2] + xn[3])
                dy_n = 0.5 * (yn[0] + yn[1]) - 0.5 * (yn[2] + yn[3])
                v_x_w = r_w_c @ np.array([dx_n, dy_n, 0.0], dtype=np.float64)
                yaw_shoelace = math.atan2(v_x_w[1], v_x_w[0])

        side_px = 0.5 * (
            float(np.linalg.norm(img_pts[1] - img_pts[0]))
            + float(np.linalg.norm(img_pts[2] - img_pts[1]))
        )
        # On <30px micro-markers (720p at 2.7m), homography PnP suffers planar depth jitter; Shoelace is sub-cm exact
        if cam_id == 'overhead' and side_px < 30.0 and p_shoelace is not None:
            return p_shoelace, yaw_shoelace, 1

        try:
            num_sols, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                self.ippe_obj_pts, img_pts, k_mat, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
        except Exception:
            num_sols, rvecs, tvecs = 0, [], []

        best_cand = None
        best_score = 1e9
        for k_idx in range(num_sols):
            rvec_k, tvec_k = rvecs[k_idx], tvecs[k_idx]
            if not (np.all(np.isfinite(rvec_k)) and np.all(np.isfinite(tvec_k))):
                continue
            tz = float(tvec_k[2, 0])
            if not (0.35 < tz < 4.5):
                continue
            r_c_ippe, _ = cv2.Rodrigues(rvec_k)
            r_c_m = r_c_ippe @ self.r_ippe_b
            rvec_body, _ = cv2.Rodrigues(r_c_m)
            r_w_b = r_w_c @ r_c_m
            if r_w_b[2, 2] <= 0.78:
                continue
            p_marker_w = p_cam_w + r_w_c @ tvec_k.flatten()
            p_cand = p_marker_w - r_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
            if p_shoelace is not None and abs(p_cand[2] - p_shoelace[2]) > 0.045:
                continue
            yaw_cand = math.atan2(r_w_b[1, 0], r_w_b[0, 0])
            tilt_pen = 1.5 * abs(1.0 - r_w_b[2, 2])
            dist_pen = 0.20 * float(np.linalg.norm(p_cand - prev_pos)) if prev_pos is not None else 0.0
            score = tilt_pen + dist_pen
            if score < best_score:
                best_score = score
                best_cand = (rvec_body, tvec_k.copy(), p_cand, yaw_cand, float(r_w_b[2, 2]))

        if best_cand is not None:
            rvec_0, tvec_0, p_ippe, yaw_ippe, zz_ippe = best_cand
            ok, rvec, tvec = cv2.solvePnP(
                self.obj_pts, img_pts, k_mat, dist,
                rvec=rvec_0, tvec=tvec_0,
                useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE
            )
            if ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)):
                tz = float(tvec[2, 0])
                r_c_m, _ = cv2.Rodrigues(rvec)
                r_w_b = r_w_c @ r_c_m
                if r_w_b[2, 2] > 0.90 and 0.35 < tz < 4.5:
                    p_marker_w = p_cam_w + r_w_c @ tvec.flatten()
                    p_raw = p_marker_w - r_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
                    if abs(p_raw[2] - p_ippe[2]) <= 0.05:
                        yaw = math.atan2(r_w_b[1, 0], r_w_b[0, 0])
                        return p_raw, yaw, 1
            if zz_ippe > 0.88:
                return p_ippe, yaw_ippe, 1

        if p_shoelace is not None:
            return p_shoelace, yaw_shoelace, 1
        return None

    def _estimate_marker_pose(self, marker_id: int, views, prev_pos):
        res = None
        if len(views) >= 2:
            res = self._triangulate_marker_3d(views)
        if res is None:
            ordered = sorted(views, key=lambda v: 0 if v[0] == 'overhead' else 1)
            for cam_id, img_pts in ordered:
                res = self._solve_single_cam_pnp(cam_id, img_pts, prev_pos)
                if res is not None:
                    break
        if res is None:
            return None
        p_raw, yaw_raw, n_views = res
        yaw_off = self.marker_yaw_offsets.get(marker_id, 0.0)
        if abs(yaw_off) > 1e-6:
            yaw_raw = _wrap_pi(yaw_raw - yaw_off)
        return p_raw, yaw_raw, n_views

    def _check_pending_fusion_cb(self):
        if self.pending_tick is not None and (time.monotonic() - self.pending_tick[2]) >= 0.140:
            pt_sim, pt_stamp, _ = self.pending_tick
            self.pending_tick = None
            self._fuse_and_publish(pt_sim, pt_stamp)

    def _publish_odom_estimate(self, marker_id: int, stamp_msg, pos_filt: np.ndarray, vel_filt: np.ndarray, yaw: float):
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp_msg
        odom_msg.header.frame_id = 'world'
        odom_msg.child_frame_id = f'drone_{marker_id}/base_link'
        odom_msg.pose.pose.position = Point(
            x=float(pos_filt[0]),
            y=float(pos_filt[1]),
            z=float(pos_filt[2]),
        )
        half_yaw = 0.5 * yaw
        odom_msg.pose.pose.orientation = Quaternion(
            x=0.0,
            y=0.0,
            z=math.sin(half_yaw),
            w=math.cos(half_yaw),
        )
        odom_msg.twist.twist.linear = Vector3(
            x=float(vel_filt[0]),
            y=float(vel_filt[1]),
            z=float(vel_filt[2]),
        )
        self.odom_pubs[marker_id].publish(odom_msg)

    def _fuse_and_publish(self, t_sim: float, stamp_msg):
        for marker_id in range(self.num_drones):
            dropout_until = self.simulated_dropout_until.get(marker_id, -1.0)
            views = []
            if t_sim > dropout_until:
                for cam_id in ('overhead', 'east', 'west'):
                    entry = self.cam_detections[cam_id].get(marker_id)
                    if entry is not None and abs(t_sim - entry[0]) <= 0.035:
                        views.append((cam_id, entry[1]))

            if not views:
                last_meas_t = self.last_measured_sim_times.get(marker_id)
                last_pub_t = self.last_sim_times.get(marker_id)
                if (
                    last_meas_t is not None
                    and last_pub_t is not None
                    and marker_id in self.filtered_poses
                    and self.filtered_poses[marker_id][2] > 0.12
                ):
                    dt_since_meas = t_sim - last_meas_t
                    dt_step = t_sim - last_pub_t
                    if 0.030 < dt_step <= 0.25 and 0.030 < dt_since_meas <= 0.45:
                        vel_coast = self.filtered_vels.get(marker_id, np.zeros(3)) * 0.84
                        pos_coast = self.filtered_poses[marker_id] + vel_coast * dt_step
                        pos_coast[2] = max(0.05, float(pos_coast[2]))
                        yaw_coast = self.filtered_yaws.get(marker_id, 0.0)
                        self.filtered_poses[marker_id] = pos_coast
                        self.filtered_vels[marker_id] = vel_coast
                        self.last_sim_times[marker_id] = t_sim
                        self.last_fusion_cam_counts[marker_id] = 0
                        self.pose_trails[marker_id].append(pos_coast.copy())
                        self._publish_odom_estimate(marker_id, stamp_msg, pos_coast, vel_coast, yaw_coast)
                        if marker_id not in self.coasting_logged:
                            self.coasting_logged.add(marker_id)
                            self._log_event('COAST_START', f'drone_{marker_id} coasting across vision interruption')
                continue

            last_t = self.last_sim_times.get(marker_id)
            if last_t is not None:
                if t_sim < last_t - 0.025:
                    continue
                if abs(t_sim - last_t) <= 0.025 and len(views) <= self.last_fusion_cam_counts.get(marker_id, 0):
                    continue

            is_new_tick = (last_t is None) or (t_sim > last_t + 0.025)
            if is_new_tick and marker_id in self.filtered_poses:
                self.prev_tick_poses[marker_id] = self.filtered_poses[marker_id].copy()
                self.prev_tick_vels[marker_id] = self.filtered_vels.get(marker_id, np.zeros(3)).copy()
                self.prev_tick_times[marker_id] = last_t

            ref_prev_pos = self.prev_tick_poses.get(marker_id)
            est = self._estimate_marker_pose(marker_id, views, ref_prev_pos)
            if est is None:
                continue
            p_raw, yaw, num_views = est

            # Optional VL53L1X/L0X ToF rangefinder Z fusion when present on Airlink hardware
            tof_entry = self.latest_tof.get(marker_id)
            if tof_entry is not None and (time.monotonic() - tof_entry[1]) < 0.35:
                p_raw = p_raw.copy()
                p_raw[2] = 0.75 * tof_entry[0] + 0.25 * p_raw[2]

            if ref_prev_pos is not None and marker_id in self.prev_tick_times:
                dt_sim = t_sim - self.prev_tick_times[marker_id]
                prev_vel = self.prev_tick_vels.get(marker_id, np.zeros(3))
                if 0.005 < dt_sim < 0.5:
                    p_pred = ref_prev_pos + prev_vel * min(dt_sim, 0.16)
                    innov = p_raw - p_pred
                    innov_norm = float(np.linalg.norm(innov))
                    if innov_norm > 0.32:
                        innov = innov * (0.32 / innov_norm)
                    alpha_pos = 0.84 if num_views >= 2 else 0.74
                    beta_vel = 0.36 if num_views >= 2 else 0.26
                    pos_filt = p_pred + alpha_pos * innov
                    vel_filt = np.clip(prev_vel + (beta_vel / dt_sim) * innov, -1.6, 1.6)
                else:
                    pos_filt = 0.85 * p_raw + 0.15 * ref_prev_pos
                    vel_filt = prev_vel
            else:
                pos_filt = p_raw
                vel_filt = np.zeros(3)

            if marker_id in self.coasting_logged:
                self.coasting_logged.discard(marker_id)
                self._log_event('COAST_RECOVERED', f'drone_{marker_id} re-acquired [{num_views}C] lock')

            self.ever_tracked_ids.add(marker_id)
            self.filtered_poses[marker_id] = pos_filt
            self.filtered_vels[marker_id] = vel_filt
            self.filtered_yaws[marker_id] = yaw
            self.last_sim_times[marker_id] = t_sim
            self.last_measured_sim_times[marker_id] = t_sim
            self.last_fusion_cam_counts[marker_id] = num_views
            if is_new_tick:
                self.pose_trails[marker_id].append(pos_filt.copy())

            self._publish_odom_estimate(marker_id, stamp_msg, pos_filt, vel_filt, yaw)

    def _detect_markers_in_gray(self, gray: np.ndarray):
        if self.use_new_aruco_api:
            return self.detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)

    def cam_image_cb(self, cam_id: str, msg: Image):
        if msg.width == 0 or msg.height == 0:
            return

        now_wall = time.monotonic()
        is_host = msg.header.frame_id.startswith('host_')
        if is_host:
            if not self.using_real_camera:
                self.using_real_camera = True
                self._clear_local_filter_state()
                self.global_last_sim_time = 0.0
                self.wall_clock_epoch0 = None
                self.reset_pub.publish(Empty())
                self.get_logger().info('Switched active vision source to live host camera (isolated from Gazebo clock).')
            self.host_webcam_until_mono = now_wall + 2.5
        elif now_wall < self.host_webcam_until_mono:
            return
        elif self.using_real_camera and (now_wall >= self.host_webcam_until_mono):
            self.using_real_camera = False
            self.wall_clock_epoch0 = None

        t_raw = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # Normalize Unix epoch timestamps (t_raw > 1e8) to relative mission seconds starting at 0.0
        if t_raw > 1.0e8:
            if self.wall_clock_epoch0 is None:
                self.wall_clock_epoch0 = t_raw - 0.02
            t_sim = max(0.01, t_raw - self.wall_clock_epoch0)
            sec_i = int(t_sim)
            nsec_i = int(round((t_sim - sec_i) * 1e9))
            norm_stamp = type(msg.header.stamp)(sec=sec_i, nanosec=min(999999999, max(0, nsec_i)))
        else:
            t_sim = t_raw
            norm_stamp = msg.header.stamp

        if (
            not is_host
            and cam_id == 'overhead'
            and self.global_last_sim_time > 1.0
            and t_sim < self.global_last_sim_time - 0.5
            and not self.reset_in_progress
        ):
            self.get_logger().info('Detected Gazebo World Reset! Resetting ROS 2 Swarm nodes...')
            self._clear_local_filter_state()
            self.reset_pub.publish(Empty())
            self.banner_text = 'GAZEBO RESET DETECTED - RESTARTING MISSION'
            self.banner_flash_until = time.time() + 2.0
            if self.gz_available:
                threading.Thread(
                    target=lambda: subprocess.run(
                        [
                            'gz', 'service', '-s', '/world/multicopter/control',
                            '--reqtype', 'gz.msgs.WorldControl',
                            '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '1000',
                            '--req', 'pause: false',
                        ],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                    ),
                    daemon=True,
                ).start()

        self.global_last_sim_time = max(self.global_last_sim_time, t_sim) if t_sim >= self.global_last_sim_time - 0.5 else t_sim

        channels = max(1, len(msg.data) // (msg.width * msg.height))
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, channels))

        if channels == 3:
            if msg.encoding.lower() == 'bgr8':
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                bgr_frame = frame if cam_id != 'overhead' else frame.copy()
            else:
                gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
                bgr_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        else:
            gray = frame[:, :, 0]
            bgr_frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        if cam_id == 'overhead':
            self.latest_bgr_frame = bgr_frame

        if self.reset_in_progress:
            return

        corners, ids, _ = self._detect_markers_in_gray(gray)

        detected_now = {}
        floor_refs = {}
        if ids is not None and len(ids) > 0:
            for corner_arr, marker_id_arr in zip(corners, ids):
                marker_id = int(marker_id_arr[0])
                pts_f = corner_arr[0].astype(np.float64)
                if 0 <= marker_id < self.num_drones:
                    detected_now[marker_id] = pts_f
                elif 40 <= marker_id <= 43:
                    floor_refs[marker_id] = pts_f

        # CLAHE glare-recovery pass ONLY when a previously tracked drone drops out on overhead camera
        if cam_id == 'overhead' and self.ever_tracked_ids and not self.ever_tracked_ids.issubset(detected_now.keys()):
            missing_non_sim = [
                mid for mid in self.ever_tracked_ids
                if mid not in detected_now and t_sim > self.simulated_dropout_until.get(mid, -1.0)
            ]
            if missing_non_sim:
                gray_eq = self.clahe.apply(gray)
                c_eq, i_eq, _ = self._detect_markers_in_gray(gray_eq)
                if i_eq is not None and len(i_eq) > 0:
                    for corner_arr, marker_id_arr in zip(c_eq, i_eq):
                        marker_id = int(marker_id_arr[0])
                        if marker_id in missing_non_sim:
                            detected_now[marker_id] = corner_arr[0].astype(np.float64)

        self.cam_detections[cam_id] = {
            mid: (t_sim, pts) for mid, pts in detected_now.items()
        }
        self.cam_frame_sim_time[cam_id] = t_sim
        self.cam_last_wall_time[cam_id] = now_wall

        if cam_id == 'overhead':
            self.frame_count += 1
            self.latest_corners = detected_now
            self.latest_floor_ref_corners = floor_refs
        else:
            thumb = cv2.resize(bgr_frame, (108, 108))
            sx_t = 108.0 / float(msg.width)
            sy_t = 108.0 / float(msg.height)
            for pts in detected_now.values():
                pts_t = pts.copy()
                pts_t[:, 0] *= sx_t
                pts_t[:, 1] *= sy_t
                cv2.polylines(thumb, [pts_t.astype(np.int32)], True, (60, 255, 80), 1, cv2.LINE_AA)
            self.aux_preview_bgr[cam_id] = thumb

        active_sides = (
            [c for c in ('east', 'west') if (now_wall - self.cam_last_wall_time[c]) < 1.5]
            if self.use_multi_cam else []
        )

        if cam_id == 'overhead':
            if self.pending_tick is not None and abs(self.pending_tick[0] - t_sim) > 0.025:
                old_t, old_stamp, _ = self.pending_tick
                self.pending_tick = None
                self._fuse_and_publish(old_t, old_stamp)

            if not active_sides or all(abs(self.cam_frame_sim_time[c] - t_sim) <= 0.025 for c in active_sides):
                self.pending_tick = None
                self._fuse_and_publish(t_sim, norm_stamp)
            else:
                self.pending_tick = (t_sim, norm_stamp, now_wall)
        else:
            if self.pending_tick is not None:
                pt_sim, pt_stamp, _ = self.pending_tick
                if all(abs(self.cam_frame_sim_time[c] - pt_sim) <= 0.025 for c in active_sides):
                    self.pending_tick = None
                    self._fuse_and_publish(pt_sim, pt_stamp)
            elif abs(self.cam_frame_sim_time['overhead'] - t_sim) <= 0.025:
                self._fuse_and_publish(t_sim, norm_stamp)
            elif (now_wall - self.cam_last_wall_time['overhead']) > 0.60:
                self._fuse_and_publish(t_sim, norm_stamp)

    def build_hud_image(self) -> np.ndarray:
        cam_h, cam_w = 640, 640
        panel_w = 360
        hud = np.zeros((cam_h, cam_w + panel_w, 3), dtype=np.uint8)
        hud[:, cam_w:] = (24, 26, 32)

        if self.latest_bgr_frame is not None:
            fh, fw = self.latest_bgr_frame.shape[:2]
            if fh == cam_h and fw == cam_w:
                cam_view = self.latest_bgr_frame.copy()
                scale_x, scale_y, pad_x, pad_y = 1.0, 1.0, 0, 0
            elif fh == fw:
                cam_view = cv2.resize(self.latest_bgr_frame, (cam_w, cam_h))
                scale_x = cam_w / float(fw)
                scale_y = cam_h / float(fh)
                pad_x, pad_y = 0, 0
            else:
                # Aspect-preserving letterbox for 16:9 / 4:3 physical USB webcams (e.g. Logitech C920)
                cam_view = np.full((cam_h, cam_w, 3), 18, dtype=np.uint8)
                scale = min(cam_w / float(fw), cam_h / float(fh))
                nw, nh = max(1, int(round(fw * scale))), max(1, int(round(fh * scale)))
                pad_x = (cam_w - nw) // 2
                pad_y = (cam_h - nh) // 2
                cam_view[pad_y:pad_y + nh, pad_x:pad_x + nw] = cv2.resize(self.latest_bgr_frame, (nw, nh))
                scale_x, scale_y = scale, scale
        else:
            cam_view = np.full((cam_h, cam_w, 3), 35, dtype=np.uint8)
            cv2.putText(
                cam_view, 'Waiting for 10ft Overhead Camera Feed...',
                (105, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (180, 200, 220), 2, cv2.LINE_AA
            )
            scale_x, scale_y, pad_x, pad_y = 1.0, 1.0, 0, 0

        def to_view_px(p_world: np.ndarray):
            uv = self.project_world_to_pixel(p_world)
            if uv is None:
                return None
            return int(round(uv[0] * scale_x + pad_x)), int(round(uv[1] * scale_y + pad_y))

        # 1. Target Reference Geometry
        if self.active_task_mode == 'circle_wave':
            n_seg = 36
            angles = np.linspace(0.0, 2.0 * math.pi, n_seg + 1)
            for k in range(n_seg):
                if k % 2 == 1:
                    continue
                pa = to_view_px(np.array([
                    self.circle_radius * math.cos(angles[k]),
                    self.circle_radius * math.sin(angles[k]),
                    1.0 + self.marker_z_offset
                ]))
                pb = to_view_px(np.array([
                    self.circle_radius * math.cos(angles[k + 1]),
                    self.circle_radius * math.sin(angles[k + 1]),
                    1.0 + self.marker_z_offset
                ]))
                if pa is not None and pb is not None:
                    cv2.line(cam_view, pa, pb, (200, 190, 60), 2, cv2.LINE_AA)
        else:
            p_line_a = to_view_px(np.array([0.0, -1.25, 1.0 + self.marker_z_offset]))
            p_line_b = to_view_px(np.array([0.0,  1.25, 1.0 + self.marker_z_offset]))
            if p_line_a is not None and p_line_b is not None:
                for s in np.linspace(0.0, 1.0, 25):
                    s2 = min(1.0, s + 0.022)
                    xa = int(p_line_a[0] + (p_line_b[0] - p_line_a[0]) * s)
                    ya = int(p_line_a[1] + (p_line_b[1] - p_line_a[1]) * s)
                    xb = int(p_line_a[0] + (p_line_b[0] - p_line_a[0]) * s2)
                    yb = int(p_line_a[1] + (p_line_b[1] - p_line_a[1]) * s2)
                    cv2.line(cam_view, (xa, ya), (xb, yb), (200, 180, 60), 1, cv2.LINE_AA)

        # 2. Trajectory History Trails & Desired vs Current ArUco Overlays
        trail_palette = [(255, 200, 70), (90, 255, 160), (255, 140, 220), (110, 220, 255)]
        for i in range(self.num_drones):
            trail = self.pose_trails.get(i)
            if trail and len(trail) >= 2:
                t_col = trail_palette[i % len(trail_palette)]
                pts_tr = [
                    to_view_px(tp + np.array([0.0, 0.0, self.marker_z_offset]))
                    for tp in trail
                ]
                pts_tr = [pt for pt in pts_tr if pt is not None]
                for k_tr in range(len(pts_tr) - 1):
                    cv2.line(cam_view, pts_tr[k_tr], pts_tr[k_tr + 1], t_col, 1, cv2.LINE_AA)

            uv_des = None
            uv_cur = None

            if i in self.desired_poses:
                uv_des = to_view_px(self.desired_poses[i] + np.array([0.0, 0.0, self.marker_z_offset]))
            if i in self.filtered_poses:
                uv_cur = to_view_px(self.filtered_poses[i] + np.array([0.0, 0.0, self.marker_z_offset]))

            if uv_cur is not None and uv_des is not None:
                if math.hypot(uv_des[0] - uv_cur[0], uv_des[1] - uv_cur[1]) > 3.0:
                    cv2.arrowedLine(
                        cam_view, uv_cur, uv_des, (0, 140, 255), 2, cv2.LINE_AA, tipLength=0.22
                    )

            if uv_des is not None:
                dx, dy = uv_des
                cv2.circle(cam_view, (dx, dy), 15, (255, 225, 0), 2, cv2.LINE_AA)
                cv2.line(cam_view, (dx - 20, dy), (dx - 10, dy), (255, 225, 0), 2, cv2.LINE_AA)
                cv2.line(cam_view, (dx + 10, dy), (dx + 20, dy), (255, 225, 0), 2, cv2.LINE_AA)
                cv2.line(cam_view, (dx, dy - 20), (dx, dy - 10), (255, 225, 0), 2, cv2.LINE_AA)
                cv2.line(cam_view, (dx, dy + 10), (dx, dy + 20), (255, 225, 0), 2, cv2.LINE_AA)
                cv2.putText(
                    cam_view, f'Des D{i}', (dx + 16, dy - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 235, 80), 1, cv2.LINE_AA
                )

            if i in self.latest_corners:
                pts_scaled = self.latest_corners[i].copy()
                pts_scaled[:, 0] = pts_scaled[:, 0] * scale_x + pad_x
                pts_scaled[:, 1] = pts_scaled[:, 1] * scale_y + pad_y
                cv2.polylines(cam_view, [pts_scaled.astype(np.int32)], True, (60, 255, 80), 2, cv2.LINE_AA)

            if uv_cur is not None:
                cx, cy = uv_cur
                cv2.circle(cam_view, (cx, cy), 5, (40, 255, 60), -1, cv2.LINE_AA)
                cv2.circle(cam_view, (cx, cy), 7, (10, 80, 10), 1, cv2.LINE_AA)
                cv2.putText(
                    cam_view, f'Cur D{i}', (cx + 12, cy + 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 255, 100), 1, cv2.LINE_AA
                )

        # Top Legend Bar + Min Separation Badge on Camera View
        overlay_bar = cam_view.copy()
        cv2.rectangle(overlay_bar, (8, 8), (632, 42), (18, 20, 26), -1)
        cam_view = cv2.addWeighted(overlay_bar, 0.74, cam_view, 0.26, 0)
        cam_lbl = f'H={self.ceiling_height:.2f}m'
        cv2.putText(cam_view, cam_lbl, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 245, 255), 1, cv2.LINE_AA)
        cv2.circle(cam_view, (112, 25), 6, (255, 225, 0), 2, cv2.LINE_AA)
        cv2.putText(cam_view, 'Desired', (123, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 235, 80), 1, cv2.LINE_AA)
        cv2.circle(cam_view, (200, 25), 5, (60, 255, 80), -1, cv2.LINE_AA)
        cv2.putText(cam_view, 'ArUco', (211, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 255, 100), 1, cv2.LINE_AA)
        cv2.line(cam_view, (275, 25), (295, 25), (0, 140, 255), 2, cv2.LINE_AA)
        cv2.putText(cam_view, 'Drift', (300, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 180, 255), 1, cv2.LINE_AA)

        min_sep = self._compute_min_separation()
        if min_sep is not None:
            sep_col = (80, 255, 110) if min_sep >= 0.50 else (60, 90, 255)
            cv2.putText(
                cam_view, f'Min Sep: {min_sep:.2f}m', (490, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, sep_col, 2, cv2.LINE_AA
            )
        else:
            cv2.putText(
                cam_view, 'Min Sep: --', (490, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (160, 170, 185), 1, cv2.LINE_AA
            )

        for label_txt, thumb_key, x_off in (('CAM-W', 'west', 10), ('CAM-E', 'east', 522)):
            thumb = self.aux_preview_bgr.get(thumb_key)
            if thumb is not None:
                y_off = 522
                cam_view[y_off:y_off + 108, x_off:x_off + 108] = thumb
                cv2.rectangle(cam_view, (x_off, y_off), (x_off + 108, y_off + 108), (90, 175, 240), 1)
                cv2.putText(
                    cam_view, label_txt, (x_off + 4, y_off + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, (210, 240, 255), 1, cv2.LINE_AA
                )

        if time.time() < self.banner_flash_until and self.banner_text:
            cv2.rectangle(cam_view, (75, 292), (565, 338), (20, 95, 45), -1)
            cv2.rectangle(cam_view, (75, 292), (565, 338), (90, 255, 130), 2)
            cv2.putText(
                cam_view, self.banner_text, (90, 321),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, (245, 255, 245), 2, cv2.LINE_AA
            )

        hud[:, :cam_w] = cam_view
        cv2.line(hud, (cam_w, 0), (cam_w, cam_h), (70, 80, 95), 2)

        # 3. 6 Interactive GUI Buttons
        def draw_btn(rect, label, fill_bgr, border_bgr, text_bgr=(245, 250, 255)):
            x1, y1, x2, y2 = rect
            cv2.rectangle(hud, (x1, y1), (x2, y2), fill_bgr, -1)
            cv2.rectangle(hud, (x1, y1), (x2, y2), border_bgr, 1)
            cv2.putText(hud, label, (x1 + 8, y1 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.40, text_bgr, 1, cv2.LINE_AA)

        t1_active = self.active_task_mode == 'line_wave'
        t2_active = self.active_task_mode == 'circle_wave'
        ld_active = self.active_task_mode == 'land'

        draw_btn(self.btn_task1, 'TASK 1: LINE(1)', (45, 115, 175) if t1_active else (46, 52, 64), (100, 210, 255))
        draw_btn(self.btn_task2, 'TASK 2: CIRCLE(2)', (45, 115, 175) if t2_active else (46, 52, 64), (100, 210, 255))
        draw_btn(self.btn_land, 'LAND(L)', (45, 45, 165) if ld_active else (85, 42, 42), (110, 120, 255))

        rst_fill = (60, 65, 70) if self.reset_in_progress else (42, 118, 62)
        rnd_fill = (60, 65, 70) if self.reset_in_progress else (130, 82, 38)
        est_fill = (30, 30, 210) if self.active_task_mode == 'estop' else (42, 42, 145)
        draw_btn(self.btn_restart, 'RESTART (R)', rst_fill, (100, 220, 130))
        draw_btn(self.btn_randomize, 'RANDOM (N)', rnd_fill, (245, 175, 95))
        draw_btn(self.btn_estop, 'E-STOP (E)', est_fill, (110, 110, 255))

        px0, pw = cam_w + 14, panel_w - 28
        cv2.putText(
            hud, f'STAGE: {self.swarm_status_text[:40]}', (px0, 82),
            cv2.FONT_HERSHEY_SIMPLEX, 0.39, (180, 225, 255), 1, cv2.LINE_AA
        )

        # 4. Side-Elevation Wave Plot + Live Sync Score
        py0, ph = 92, 154
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (36, 40, 48), -1)
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (75, 85, 105), 1)
        active_errs = [
            float(np.linalg.norm(self.desired_poses[k] - self.filtered_poses[k]))
            for k in range(self.num_drones)
            if k in self.desired_poses and k in self.filtered_poses
        ]
        if active_errs:
            sync_pct = max(0.0, min(100.0, 100.0 * (1.0 - (sum(active_errs) / len(active_errs)) / 0.25)))
            plot_hdr = f'SIDE ELEVATION (Y vs Z) | SYNC: {sync_pct:4.1f}%'
        else:
            plot_hdr = 'SIDE ELEVATION (Y vs Z)'
        cv2.putText(
            hud, plot_hdr, (px0 + 8, py0 + 16),
            cv2.FONT_HERSHEY_SIMPLEX, 0.37, (200, 215, 235), 1, cv2.LINE_AA
        )

        def yz_to_plot(y_val: float, z_val: float):
            u_p = px0 + 18 + int(((y_val + 2.4) / 4.8) * (pw - 36))
            v_p = py0 + ph - 12 - int((min(1.65, max(-0.05, z_val)) / 1.6) * (ph - 26))
            return u_p, v_p

        _, vh = yz_to_plot(0.0, 1.0)
        _, vg = yz_to_plot(0.0, 0.0)
        cv2.line(hud, (px0 + 8, vg), (px0 + pw - 8, vg), (90, 95, 110), 1)
        cv2.line(hud, (px0 + 8, vh), (px0 + pw - 8, vh), (80, 100, 120), 1)
        cv2.putText(hud, '1.0m', (px0 + 4, vh - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (140, 165, 190), 1, cv2.LINE_AA)

        des_pts_plot = []
        for i in range(self.num_drones):
            if i in self.desired_poses:
                dp = self.desired_poses[i]
                up, vp = yz_to_plot(dp[1], dp[2])
                des_pts_plot.append((dp[1], up, vp, i))
        des_pts_plot.sort(key=lambda item: item[0])
        for k in range(len(des_pts_plot) - 1):
            cv2.line(
                hud,
                (des_pts_plot[k][1], des_pts_plot[k][2]),
                (des_pts_plot[k + 1][1], des_pts_plot[k + 1][2]),
                (160, 150, 50), 1, cv2.LINE_AA
            )

        for i in range(self.num_drones):
            if i in self.desired_poses:
                dp = self.desired_poses[i]
                ud, vd = yz_to_plot(dp[1], dp[2])
                cv2.circle(hud, (ud, vd), 7, (255, 225, 0), 2, cv2.LINE_AA)
            if i in self.filtered_poses:
                cp = self.filtered_poses[i]
                uc, vc = yz_to_plot(cp[1], cp[2])
                if i in self.desired_poses:
                    dp = self.desired_poses[i]
                    ud, vd = yz_to_plot(dp[1], dp[2])
                    cv2.line(hud, (uc, vc), (ud, vd), (0, 140, 255), 1, cv2.LINE_AA)
                cv2.circle(hud, (uc, vc), 4, (60, 255, 80), -1, cv2.LINE_AA)
                cv2.putText(hud, f'D{i}', (uc - 8, vc - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (180, 255, 190), 1, cv2.LINE_AA)

        # 5. Per-Drone Telemetry Cards + Interactive Drone Count Stepper [- DRONES: N +]
        cv2.putText(
            hud, 'SWARM TELEMETRY', (px0, 263),
            cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 230, 245), 1, cv2.LINE_AA
        )
        minus_fill = (42, 46, 54) if self.num_drones <= 1 else (52, 82, 120)
        plus_fill = (42, 46, 54) if self.num_drones >= self.max_drones else (52, 82, 120)
        cv2.rectangle(hud, (self.btn_drones_minus[0], self.btn_drones_minus[1]), (self.btn_drones_minus[2], self.btn_drones_minus[3]), minus_fill, -1)
        cv2.rectangle(hud, (self.btn_drones_minus[0], self.btn_drones_minus[1]), (self.btn_drones_minus[2], self.btn_drones_minus[3]), (110, 195, 255), 1)
        cv2.putText(hud, '-', (self.btn_drones_minus[0] + 9, self.btn_drones_minus[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (245, 250, 255), 1, cv2.LINE_AA)

        cv2.rectangle(hud, (881, 248), (955, 267), (32, 46, 62), -1)
        cv2.rectangle(hud, (881, 248), (955, 267), (85, 175, 235), 1)
        cv2.putText(
            hud, f'DRONES:{self.num_drones:2d}', (886, 262),
            cv2.FONT_HERSHEY_SIMPLEX, 0.36, (130, 230, 255), 1, cv2.LINE_AA
        )

        cv2.rectangle(hud, (self.btn_drones_plus[0], self.btn_drones_plus[1]), (self.btn_drones_plus[2], self.btn_drones_plus[3]), plus_fill, -1)
        cv2.rectangle(hud, (self.btn_drones_plus[0], self.btn_drones_plus[1]), (self.btn_drones_plus[2], self.btn_drones_plus[3]), (110, 195, 255), 1)
        cv2.putText(hud, '+', (self.btn_drones_plus[0] + 8, self.btn_drones_plus[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (245, 250, 255), 1, cv2.LINE_AA)

        card_y0 = 270
        avail_h = 364
        n_cards = max(1, self.num_drones)
        gap = 4 if n_cards <= 4 else (3 if n_cards <= 6 else 2)
        card_h = min(88, max(32, (avail_h - gap * (n_cards - 1)) // n_cards))
        for i in range(self.num_drones):
            cy_top = card_y0 + i * (card_h + gap)
            cv2.rectangle(hud, (px0, cy_top), (px0 + pw, cy_top + card_h), (34, 38, 46), -1)
            cv2.rectangle(hud, (px0, cy_top), (px0 + pw, cy_top + card_h), (65, 75, 92), 1)

            des_str = 'Des: waiting...'
            cur_str = 'Cur: waiting...'
            err_str = '--'
            err_col = (160, 165, 175)

            if i in self.desired_poses:
                d = self.desired_poses[i]
                des_str = f'Des: ({d[0]:+5.2f}, {d[1]:+5.2f}, {d[2]:4.2f}m)'

            if i in self.filtered_poses:
                c = self.filtered_poses[i]
                cur_str = f'Cur: ({c[0]:+5.2f}, {c[1]:+5.2f}, {c[2]:4.2f}m)'
                if i in self.desired_poses:
                    err_3d = np.linalg.norm(self.desired_poses[i] - c) * 100.0
                    err_str = f'Err: {err_3d:4.1f}cm'
                    err_col = (80, 255, 110) if err_3d < 10.0 else ((60, 220, 255) if err_3d < 30.0 else (60, 140, 255))

            vis_acc_str = ''
            n_cams = self.last_fusion_cam_counts.get(i, -1)
            cam_tag = '[COAST]' if (n_cams == 0 and i in self.filtered_poses) else (f'[{n_cams}C]' if n_cams > 0 else '')
            if i in self.latest_battery_v:
                vis_acc_str = f'{cam_tag} {self.latest_battery_v[i]:.2f}V'.strip()
            elif i in self.filtered_poses and i in self.gt_poses:
                vacc = np.linalg.norm(self.filtered_poses[i] - self.gt_poses[i]) * 100.0
                vis_acc_str = f'{cam_tag} {vacc:.1f}cm' if cam_tag else f'PnP:{vacc:.1f}cm'
            elif cam_tag:
                vis_acc_str = cam_tag

            rc = self.latest_magis_rc.get(i, [1500, 1500, 1500, 1500])
            is_disarmed = (rc[2] <= 1050)
            rc_str = f'RC: DISARMED (T{rc[2]})' if is_disarmed else f'RC: R{rc[0]} P{rc[1]} T{rc[2]} Y{rc[3]}'
            rc_col = (140, 190, 255) if is_disarmed else (175, 200, 230)

            if card_h >= 72:
                cv2.putText(hud, f'DRONE {i} (ID {i})', (px0 + 8, cy_top + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (240, 245, 255), 1, cv2.LINE_AA)
                cv2.putText(hud, err_str, (px0 + pw - 98, cy_top + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.42, err_col, 1, cv2.LINE_AA)
                cv2.putText(hud, des_str, (px0 + 8, cy_top + 37), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 230, 90), 1, cv2.LINE_AA)
                cv2.putText(hud, cur_str, (px0 + 8, cy_top + 56), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (100, 255, 120), 1, cv2.LINE_AA)
                cv2.putText(hud, rc_str, (px0 + 8, cy_top + 76), cv2.FONT_HERSHEY_SIMPLEX, 0.36, rc_col, 1, cv2.LINE_AA)
                if vis_acc_str:
                    cv2.putText(hud, vis_acc_str, (px0 + pw - 86, cy_top + 76), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (150, 195, 235), 1, cv2.LINE_AA)
            elif card_h >= 48:
                cv2.putText(hud, f'D{i} {err_str}', (px0 + 8, cy_top + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38, err_col, 1, cv2.LINE_AA)
                if vis_acc_str:
                    cv2.putText(hud, vis_acc_str, (px0 + pw - 88, cy_top + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (150, 195, 235), 1, cv2.LINE_AA)
                if i in self.filtered_poses and i in self.desired_poses:
                    c = self.filtered_poses[i]
                    d = self.desired_poses[i]
                    mid_str = f'Cur:({c[0]:+.2f},{c[1]:+.2f},{c[2]:.2f}) DesZ:{d[2]:.2f}m'
                else:
                    mid_str = cur_str
                cv2.putText(hud, mid_str, (px0 + 8, cy_top + 33), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (100, 255, 120), 1, cv2.LINE_AA)
                cv2.putText(hud, rc_str, (px0 + 8, cy_top + card_h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.34, rc_col, 1, cv2.LINE_AA)
            else:
                if i in self.filtered_poses:
                    c = self.filtered_poses[i]
                    top_str = f'D{i} ({c[0]:+.2f},{c[1]:+.2f},{c[2]:.2f})'
                else:
                    top_str = f'D{i} waiting...'
                cv2.putText(hud, top_str, (px0 + 6, cy_top + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (235, 245, 255), 1, cv2.LINE_AA)
                cv2.putText(hud, err_str, (px0 + pw - 82, cy_top + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.33, err_col, 1, cv2.LINE_AA)
                cv2.putText(hud, rc_str, (px0 + 6, cy_top + card_h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.32, rc_col, 1, cv2.LINE_AA)
                if vis_acc_str:
                    cv2.putText(hud, vis_acc_str, (px0 + pw - 82, cy_top + card_h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (150, 195, 235), 1, cv2.LINE_AA)

        return hud

    def _publish_hud_debug(self, hud: np.ndarray):
        rgb_hud = cv2.cvtColor(hud, cv2.COLOR_BGR2RGB)
        out_msg = Image()
        out_msg.header.stamp = self.get_clock().now().to_msg()
        out_msg.header.frame_id = 'overhead_camera'
        out_msg.height = rgb_hud.shape[0]
        out_msg.width = rgb_hud.shape[1]
        out_msg.encoding = 'rgb8'
        out_msg.is_bigendian = 0
        out_msg.step = rgb_hud.shape[1] * 3
        out_msg.data = rgb_hud.tobytes()
        self.debug_img_pub.publish(out_msg)

    def hud_pub_cb(self):
        if self.debug_img_pub.get_subscription_count() <= 0:
            return
        hud = self.build_hud_image()
        self._publish_hud_debug(hud)

    def gui_render_cb(self):
        if not self.gui_available:
            return
        try:
            self.hud_tick += 1
            hud = self.build_hud_image()
            if (self.hud_tick % 3) == 0 and self.debug_img_pub.get_subscription_count() > 0:
                self._publish_hud_debug(hud)
            cv2.imshow(self.window_name, hud)
            if not self.mouse_callback_registered:
                cv2.setMouseCallback(self.window_name, self.on_mouse_click)
                self.mouse_callback_registered = True

            key = cv2.waitKey(1) & 0xFF
            if key == ord('1'):
                self._send_task_command('line_wave')
            elif key == ord('2'):
                self._send_task_command('circle_wave')
            elif key in (ord('l'), ord('L')):
                self._send_task_command('land')
            elif key in (ord('c'), ord('C')):
                self.calibrate_floor_extrinsics()
            elif key in (ord('r'), ord('R')):
                self.trigger_sim_restart(randomize_spawns=False)
            elif key in (ord('n'), ord('N')):
                self.trigger_sim_restart(randomize_spawns=True)
            elif key in (ord('e'), ord('E'), ord(' ')):
                self._trigger_estop()
            elif key in (ord('+'), ord('=')):
                self.set_deployed_drones(self.num_drones + 1)
            elif key in (ord('-'), ord('_')):
                self.set_deployed_drones(self.num_drones - 1)
        except Exception as exc:
            self.get_logger().warn(f'Disabling OpenCV GUI window ({exc})')
            self.gui_available = False
            if not hasattr(self, 'debug_pub_timer'):
                self.debug_pub_timer = self.create_timer(0.20, self.hud_pub_cb)

    def csv_log_cb(self):
        if (not self.tmp_csv_path and not self.ws_csv_path) or not self.filtered_poses:
            return
        min_sep = self._compute_min_separation()
        min_sep_str = f'{min_sep:.4f}' if min_sep is not None else ''
        batch = []
        for i in range(self.num_drones):
            if i not in self.filtered_poses:
                continue
            ap = self.filtered_poses[i]
            dp = self.desired_poses.get(i)
            gp = self.gt_poses.get(i)
            pos_err = f'{np.linalg.norm(dp - ap) * 100.0:.2f}' if dp is not None else ''
            aruco_err = f'{np.linalg.norm(ap - gp) * 100.0:.2f}' if gp is not None else ''
            rc = self.latest_magis_rc.get(i, [1500, 1500, 1500, 1500])
            row = [
                f'{self.global_last_sim_time:.3f}', self.active_task_mode, i,
                f'{dp[0]:.4f}' if dp is not None else '', f'{dp[1]:.4f}' if dp is not None else '', f'{dp[2]:.4f}' if dp is not None else '',
                f'{ap[0]:.4f}', f'{ap[1]:.4f}', f'{ap[2]:.4f}',
                f'{gp[0]:.4f}' if gp is not None else '', f'{gp[1]:.4f}' if gp is not None else '', f'{gp[2]:.4f}' if gp is not None else '',
                pos_err, aruco_err, min_sep_str,
                rc[0], rc[1], rc[2], rc[3]
            ]
            batch.append(row)
        if batch:
            with self.csv_lock:
                self.csv_rows.extend(batch)

    def _flush_tmp_csv(self):
        if not self.tmp_csv_path:
            return
        with self.csv_lock:
            end_idx = len(self.csv_rows)
            if end_idx <= self.tmp_flushed_count:
                return
            chunk = self.csv_rows[self.tmp_flushed_count:end_idx]
            self.tmp_flushed_count = end_idx
        try:
            with open(self.tmp_csv_path, 'a', newline='', encoding='utf-8') as f:
                csv.writer(f).writerows(chunk)
        except OSError:
            pass

    def _flush_workspace_csv(self):
        if not self.ws_csv_path:
            return
        with self._ws_file_lock:
            try:
                with self.csv_lock:
                    end_idx = len(self.csv_rows)
                    if end_idx <= self.ws_flushed_count:
                        return
                    start_idx = self.ws_flushed_count
                    chunk = self.csv_rows[start_idx:end_idx]
                with open(self.ws_csv_path, 'a', newline='', encoding='utf-8') as f:
                    csv.writer(f).writerows(chunk)
                with self.csv_lock:
                    if self.ws_flushed_count == start_idx:
                        self.ws_flushed_count = end_idx
                self.last_ws_flush_time = time.monotonic()
            except OSError:
                pass
            finally:
                self._ws_flush_in_progress = False

    def flush_csv_cb(self):
        self._flush_tmp_csv()
        if (
            self.ws_csv_path
            and not self._ws_flush_in_progress
            and (time.monotonic() - self.last_ws_flush_time) >= 10.0
        ):
            with self.csv_lock:
                has_pending = len(self.csv_rows) > self.ws_flushed_count
            if has_pending:
                self._ws_flush_in_progress = True
                threading.Thread(target=self._flush_workspace_csv, daemon=True).start()

    def log_status_cb(self):
        if self.reset_in_progress:
            return
        if not self.filtered_poses:
            self.get_logger().warn('Waiting for ArUco detections from 10ft overhead camera (/overhead_camera/image_raw)...')
            return

        items = []
        for i in range(self.num_drones):
            if i in self.filtered_poses:
                est = self.filtered_poses[i]
                nc = self.last_fusion_cam_counts.get(i, 1)
                if i in self.gt_poses:
                    err_cm = np.linalg.norm(est - self.gt_poses[i]) * 100.0
                    items.append(f'D{i}:({est[0]:.2f},{est[1]:.2f},{est[2]:.2f}m | {err_cm:.1f}cm [{nc}C])')
                else:
                    items.append(f'D{i}:({est[0]:.2f},{est[1]:.2f},{est[2]:.2f}m [{nc}C])')
            else:
                items.append(f'D{i}:LOST')

        self.get_logger().info(f'[Multi-Cam ArUco Vision]: {" | ".join(items)}')

    def destroy_node(self):
        self._flush_tmp_csv()
        self._flush_workspace_csv()
        if self.gui_available:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArucoVisionLocalizer()
    ext_exc = getattr(rclpy.executors, 'ExternalShutdownException', KeyboardInterrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ext_exc):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
