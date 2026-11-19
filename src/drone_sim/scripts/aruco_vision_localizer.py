#!/usr/bin/env python3
"""
Overhead Ceiling Camera (10 ft / 3.048m) ArUco Vision Localizer, Live HUD & Telemetry Logger.
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.

Features:
1. 10ft Ceiling Camera ArUco 6-DoF Pose + Velocity Estimation (`/aruco/drone_{i}/odometry`)
   with anti-flip SOLVEPNP_IPPE_SQUARE + analytical perspective seed & EMA filtering.
2. Live 1000x640 OpenCV Monitor Window & 10 Hz `/overhead_camera/aruco_debug` stream:
   - Left Pane:  10ft Camera Feed + Target Line/Circle Overlay + Desired Target Bullseyes +
                 Detected ArUco Markers + Drift Error Vectors + Live Min-Separation badge.
   - Right Pane: 5 Clickable Buttons ([TASK 1: LINE (1)], [TASK 2: CIRCLE (2)], [LAND (L)],
                 [RESTART SIM (R)], [RANDOM SPAWN (N)]), Side-Elevation Z-Wave Plot,
                 and Per-Drone Telemetry Cards with MagisV2 [1000..2000] RC channels.
3. Automatic 5 Hz CSV Flight Telemetry Logger (`/tmp/drona_swarm_telemetry.csv` and workspace copy).
"""

import csv
import math
import os
import random
import threading
import time
import subprocess
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from std_msgs.msg import Empty, String, Int32MultiArray
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Vector3, Quaternion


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

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('ceiling_height_m', 3.048)   # 10 feet = 3.048 meters
        self.declare_parameter('marker_size_m', 0.070)      # 7.0 cm Pluto-scale ArUco border
        self.declare_parameter('marker_z_offset_m', 0.028)  # 2.8 cm above Pluto/X3 base_link origin
        self.declare_parameter('circle_radius_m', 0.74)     # Circular formation overlay radius
        self.declare_parameter('show_gui', True)
        self.declare_parameter('use_multi_cam', True)       # 3-camera stereo triangulation when side cams active

        self.num_drones = self.get_parameter('num_drones').value
        self.ceiling_height = self.get_parameter('ceiling_height_m').value
        self.marker_size = self.get_parameter('marker_size_m').value
        self.marker_z_offset = self.get_parameter('marker_z_offset_m').value
        self.circle_radius = self.get_parameter('circle_radius_m').value
        self.show_gui = self.get_parameter('show_gui').value
        self.use_multi_cam = bool(self.get_parameter('use_multi_cam').value)

        half_l = self.marker_size / 2.0
        self.obj_pts = np.array([
            [ half_l,  half_l, 0.0],
            [ half_l, -half_l, 0.0],
            [-half_l, -half_l, 0.0],
            [-half_l,  half_l, 0.0],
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

        # Tuned for 7.0 cm micro-markers (~14-35 px apparent span) before creating ArucoDetector
        self.aruco_params.minMarkerPerimeterRate = 0.01
        self.aruco_params.adaptiveThreshWinSizeMin = 3
        self.aruco_params.adaptiveThreshWinSizeMax = 23
        self.aruco_params.adaptiveThreshWinSizeStep = 10
        self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.aruco_params.cornerRefinementWinSize = 3
        if self.use_new_aruco_api:
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        # Subscriptions & Publications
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

        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)
        self.task_pub = self.create_publisher(String, '/swarm/set_task', 10)
        self.debug_img_pub = self.create_publisher(Image, '/overhead_camera/aruco_debug', 5)

        self.desired_poses = {}
        self.gt_poses = {}
        self.latest_magis_rc = {}
        self.odom_pubs = {}
        for i in range(self.num_drones):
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
            self.odom_pubs[i] = self.create_publisher(Odometry, f'/aruco/drone_{i}/odometry', 10)

        self.filtered_poses = {}
        self.filtered_vels = {}
        self.filtered_yaws = {}
        self.prev_tick_poses = {}
        self.prev_tick_vels = {}
        self.prev_tick_times = {}
        self.cam_detections = {'overhead': {}, 'east': {}, 'west': {}}
        self.aux_preview_bgr = {'east': None, 'west': None}
        self.last_fusion_cam_counts = {}
        self.cam_frame_sim_time = {'overhead': -1.0, 'east': -1.0, 'west': -1.0}
        self.cam_last_wall_time = {'overhead': 0.0, 'east': 0.0, 'west': 0.0}
        self.pending_tick = None
        self.latest_corners = {}
        self.last_sim_times = {}
        self.global_last_sim_time = 0.0
        self.latest_bgr_frame = None
        self.reset_in_progress = False
        self.banner_flash_until = 0.0
        self.banner_text = ''
        self.active_task_mode = 'line_wave'
        self.swarm_status_text = 'Waiting for 10ft ArUco lock...'

        # 5 Clickable Button Rectangles (x1, y1, x2, y2) in 1000x640 HUD coordinates
        self.btn_task1 = (652, 8, 762, 35)
        self.btn_task2 = (768, 8, 892, 35)
        self.btn_land = (898, 8, 988, 35)
        self.btn_restart = (652, 39, 816, 65)
        self.btn_randomize = (824, 39, 988, 65)
        self.mouse_callback_registered = False

        self.gui_available = bool(self.show_gui)
        self.window_name = 'Drona Swarm Monitor | 10ft Overhead Camera & Desired vs Current Overlay'

        # Setup CSV flight telemetry logger
        self._init_csv_loggers()

        self.frame_count = 0
        self.hud_tick = 0
        self.fusion_gate_timer = self.create_timer(0.010, self._check_pending_fusion_cb)
        self.log_timer = self.create_timer(1.5, self.log_status_cb)
        self.csv_timer = self.create_timer(0.20, self.csv_log_cb)        # 5 Hz in-memory CSV buffering
        self.csv_flush_timer = self.create_timer(2.5, self.flush_csv_cb)  # 2.5s /tmp flush, 10s async workspace flush
        if self.gui_available:
            self.gui_timer = self.create_timer(0.066, self.gui_render_cb)  # 15 Hz local OpenCV HUD (+ 5 Hz debug pub when subscribed)
        else:
            self.debug_pub_timer = self.create_timer(0.20, self.hud_pub_cb)  # 5 Hz HUD stream when subscribed

        self.get_logger().info(
            'ArUco Overhead Vision Localizer, Multi-Task HUD & 5 Hz CSV Logger active! '
            'Shortcuts: [1]=Line, [2]=Circle, [L]=Land, [R]=Restart, [N]=Randomize.'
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

        # Also attempt workspace telemetry_logs copy if writable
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

    def status_text_cb(self, msg: String):
        self.swarm_status_text = msg.data

    def external_task_cb(self, msg: String):
        mode = msg.data.strip().lower()
        if mode in ('line_wave', 'circle_wave', 'land'):
            self.active_task_mode = mode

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

    def trigger_sim_restart(self, randomize_spawns: bool = False):
        if self.reset_in_progress:
            return
        self.reset_in_progress = True
        self.banner_text = 'RANDOMIZING SPAWNS & RESTARTING...' if randomize_spawns else 'RESTARTING SIMULATION...'
        self.banner_flash_until = time.time() + 2.2

        self._clear_local_filter_state()
        self.reset_pub.publish(Empty())

        def _worker():
            try:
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
                    min_sp = 0.62 if self.num_drones <= 4 else max(0.38, 0.62 - 0.04 * (self.num_drones - 4))
                    for _ in range(self.num_drones):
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

                    for idx, (rx, ry) in enumerate(pts):
                        yaw_rand = round(random.uniform(-0.35, 0.35), 3)
                        qz = math.sin(0.5 * yaw_rand)
                        qw = math.cos(0.5 * yaw_rand)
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
                if self.active_task_mode == 'land':
                    self.active_task_mode = 'line_wave'
                self.reset_pub.publish(Empty())
                self.get_logger().info(
                    '>>> Simulation restarted via GUI!' + (' (Random spawns)' if randomize_spawns else '')
                )
            finally:
                self.reset_in_progress = False

        threading.Thread(target=_worker, daemon=True).start()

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

    def camera_info_cb(self, cam_id: str, msg: CameraInfo):
        cam = self.cameras.get(cam_id)
        if cam is None:
            return
        if len(msg.k) == 9 and msg.k[0] > 0:
            cam['K'] = np.array(msg.k, dtype=np.float64).reshape((3, 3))
        if len(msg.d) > 0:
            cam['dist'] = np.array(msg.d, dtype=np.float64)
        if cam_id == 'overhead':
            self.K = cam['K']
            self.dist_coeffs = cam['dist']

    def desired_cb(self, drone_idx: int, msg: Odometry):
        p = msg.pose.pose.position
        self.desired_poses[drone_idx] = np.array([p.x, p.y, p.z], dtype=np.float64)

    def gt_cb(self, drone_idx: int, msg: Odometry):
        p = msg.pose.pose.position
        self.gt_poses[drone_idx] = np.array([p.x, p.y, p.z], dtype=np.float64)

    def project_world_to_pixel(self, p_world: np.ndarray):
        p_cam = self.R_c_w @ (p_world - self.p_cam_w)
        if p_cam[2] <= 0.05:
            return None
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
        """Triangulate 4 ordered ArUco corners in 3D world space and align body frame via Kabsch SVD."""
        p_corners = np.zeros((4, 3), dtype=np.float64)
        rays_by_cam = []
        for cam_id, img_pts in views:
            cam = self.cameras[cam_id]
            k_mat = cam['K']
            fx, fy = k_mat[0, 0], k_mat[1, 1]
            cx_k, cy_k = k_mat[0, 2], k_mat[1, 2]
            dirs = np.empty((4, 3), dtype=np.float64)
            for c_idx in range(4):
                ray_c = np.array([(img_pts[c_idx, 0] - cx_k) / fx, (img_pts[c_idx, 1] - cy_k) / fy, 1.0])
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
        if not (-0.05 <= p_marker_w[2] <= (self.ceiling_height - 0.25)):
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
        """Upright single-camera IPPE + iterative refinement fallback (with overhead Shoelace seed)."""
        cam = self.cameras[cam_id]
        k_mat = cam['K']
        dist = cam['dist']
        r_w_c = cam['R_w_c']
        p_cam_w = cam['p_w']

        try:
            num_sols, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                self.obj_pts, img_pts, k_mat, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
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
            if not (0.35 < tz < 4.2):
                continue
            r_c_m, _ = cv2.Rodrigues(rvec_k)
            r_w_b = r_w_c @ r_c_m
            if r_w_b[2, 2] <= 0.78:
                continue
            p_marker_w = p_cam_w + r_w_c @ tvec_k.flatten()
            p_cand = p_marker_w - r_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
            yaw_cand = math.atan2(r_w_b[1, 0], r_w_b[0, 0])
            tilt_pen = 1.5 * abs(1.0 - r_w_b[2, 2])
            dist_pen = 0.20 * float(np.linalg.norm(p_cand - prev_pos)) if prev_pos is not None else 0.0
            score = tilt_pen + dist_pen
            if score < best_score:
                best_score = score
                best_cand = (rvec_k.copy(), tvec_k.copy(), p_cand, yaw_cand, float(r_w_b[2, 2]))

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
                if r_w_b[2, 2] > 0.90 and 0.35 < tz < 4.2:
                    p_marker_w = p_cam_w + r_w_c @ tvec.flatten()
                    p_raw = p_marker_w - r_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
                    if abs(p_raw[2] - p_ippe[2]) <= 0.06:
                        yaw = math.atan2(r_w_b[1, 0], r_w_b[0, 0])
                        return p_raw, yaw, 1
            if zz_ippe > 0.88:
                return p_ippe, yaw_ippe, 1

        if cam_id != 'overhead':
            return None

        # Overhead analytical Shoelace fallback (immune to planar tilt-depth ambiguity)
        fx, fy = k_mat[0, 0], k_mat[1, 1]
        cx_k, cy_k = k_mat[0, 2], k_mat[1, 2]
        xn = (img_pts[:, 0] - cx_k) / fx
        yn = (img_pts[:, 1] - cy_k) / fy
        area_n = 0.5 * abs(np.dot(xn, np.roll(yn, -1)) - np.dot(yn, np.roll(xn, -1)))
        if area_n < 1e-6:
            return None
        z_cam_seed = (self.marker_size * 0.985) / math.sqrt(area_n)
        cx_n = float(np.mean(xn))
        cy_n = float(np.mean(yn))
        dx_n = 0.5 * (xn[0] + xn[1]) - 0.5 * (xn[2] + xn[3])
        dy_n = 0.5 * (yn[0] + yn[1]) - 0.5 * (yn[2] + yn[3])
        yaw_seed = math.atan2(-dx_n, -dy_n)
        p_raw = np.array([
            -cy_n * z_cam_seed,
            -cx_n * z_cam_seed,
            self.ceiling_height - z_cam_seed - self.marker_z_offset
        ])
        return p_raw, yaw_seed, 1

    def _estimate_marker_pose(self, views, prev_pos):
        if len(views) >= 2:
            res = self._triangulate_marker_3d(views)
            if res is not None:
                return res
        # Single-camera fallback: prefer overhead
        ordered = sorted(views, key=lambda v: 0 if v[0] == 'overhead' else 1)
        for cam_id, img_pts in ordered:
            res = self._solve_single_cam_pnp(cam_id, img_pts, prev_pos)
            if res is not None:
                return res
        return None

    def _check_pending_fusion_cb(self):
        if self.pending_tick is not None and (time.monotonic() - self.pending_tick[2]) >= 0.140:
            pt_sim, pt_stamp, _ = self.pending_tick
            self.pending_tick = None
            self._fuse_and_publish(pt_sim, pt_stamp)

    def _fuse_and_publish(self, t_sim: float, stamp_msg):
        for marker_id in range(self.num_drones):
            views = []
            for cam_id in ('overhead', 'east', 'west'):
                entry = self.cam_detections[cam_id].get(marker_id)
                if entry is not None and abs(t_sim - entry[0]) <= 0.025:
                    views.append((cam_id, entry[1]))
            if not views:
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
            est = self._estimate_marker_pose(views, ref_prev_pos)
            if est is None:
                continue
            p_raw, yaw, num_views = est

            if ref_prev_pos is not None and marker_id in self.prev_tick_times:
                dt_sim = t_sim - self.prev_tick_times[marker_id]
                step_vec = p_raw - ref_prev_pos
                step_norm = float(np.linalg.norm(step_vec))
                if step_norm > 0.35:
                    p_raw = ref_prev_pos + step_vec * (0.35 / step_norm)

                alpha_pos = 0.90 if num_views >= 2 else 0.80
                pos_filt = alpha_pos * p_raw + (1.0 - alpha_pos) * ref_prev_pos
                prev_vel = self.prev_tick_vels.get(marker_id, np.zeros(3))
                if 0.005 < dt_sim < 0.5:
                    raw_vel = (pos_filt - ref_prev_pos) / dt_sim
                    alpha_vel = 0.50 if num_views >= 2 else 0.42
                    vel_filt = alpha_vel * raw_vel + (1.0 - alpha_vel) * prev_vel
                else:
                    vel_filt = prev_vel
            else:
                pos_filt = p_raw
                vel_filt = np.zeros(3)

            self.filtered_poses[marker_id] = pos_filt
            self.filtered_vels[marker_id] = vel_filt
            self.filtered_yaws[marker_id] = yaw
            self.last_sim_times[marker_id] = t_sim
            self.last_fusion_cam_counts[marker_id] = num_views

            odom_msg = Odometry()
            odom_msg.header.stamp = stamp_msg
            odom_msg.header.frame_id = 'world'
            odom_msg.child_frame_id = f'drone_{marker_id}/base_link'
            odom_msg.pose.pose.position = Point(
                x=float(pos_filt[0]),
                y=float(pos_filt[1]),
                z=float(pos_filt[2])
            )
            half_yaw = 0.5 * yaw
            odom_msg.pose.pose.orientation = Quaternion(
                x=0.0,
                y=0.0,
                z=math.sin(half_yaw),
                w=math.cos(half_yaw)
            )
            odom_msg.twist.twist.linear = Vector3(
                x=float(vel_filt[0]),
                y=float(vel_filt[1]),
                z=float(vel_filt[2])
            )
            self.odom_pubs[marker_id].publish(odom_msg)

    def cam_image_cb(self, cam_id: str, msg: Image):
        if msg.width == 0 or msg.height == 0:
            return

        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if cam_id == 'overhead' and self.global_last_sim_time > 1.0 and t_sim < self.global_last_sim_time - 0.5 and not self.reset_in_progress:
            self.get_logger().info('Detected Gazebo World Reset! Resetting ROS 2 Swarm nodes...')
            self._clear_local_filter_state()
            self.reset_pub.publish(Empty())
            self.banner_text = 'GAZEBO RESET DETECTED - RESTARTING MISSION'
            self.banner_flash_until = time.time() + 2.0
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

        if self.use_new_aruco_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        detected_now = {}
        if ids is not None and len(ids) > 0:
            for corner_arr, marker_id_arr in zip(corners, ids):
                marker_id = int(marker_id_arr[0])
                if 0 <= marker_id < self.num_drones:
                    detected_now[marker_id] = corner_arr[0].astype(np.float64)

        self.cam_detections[cam_id] = {
            mid: (t_sim, pts) for mid, pts in detected_now.items()
        }
        now_wall = time.monotonic()
        self.cam_frame_sim_time[cam_id] = t_sim
        self.cam_last_wall_time[cam_id] = now_wall

        if cam_id == 'overhead':
            self.frame_count += 1
            self.latest_corners = detected_now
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
                self._fuse_and_publish(t_sim, msg.header.stamp)
            else:
                self.pending_tick = (t_sim, msg.header.stamp, now_wall)
        else:
            if self.pending_tick is not None:
                pt_sim, pt_stamp, _ = self.pending_tick
                if all(abs(self.cam_frame_sim_time[c] - pt_sim) <= 0.025 for c in active_sides):
                    self.pending_tick = None
                    self._fuse_and_publish(pt_sim, pt_stamp)
            elif abs(self.cam_frame_sim_time['overhead'] - t_sim) <= 0.025:
                self._fuse_and_publish(t_sim, msg.header.stamp)
            elif (now_wall - self.cam_last_wall_time['overhead']) > 0.60:
                self._fuse_and_publish(t_sim, msg.header.stamp)

    def build_hud_image(self) -> np.ndarray:
        cam_h, cam_w = 640, 640
        panel_w = 360
        hud = np.zeros((cam_h, cam_w + panel_w, 3), dtype=np.uint8)
        hud[:, cam_w:] = (24, 26, 32)

        if self.latest_bgr_frame is not None:
            if self.latest_bgr_frame.shape[0] != cam_h or self.latest_bgr_frame.shape[1] != cam_w:
                cam_view = cv2.resize(self.latest_bgr_frame, (cam_w, cam_h))
            else:
                cam_view = self.latest_bgr_frame.copy()
            scale_x = cam_w / float(self.latest_bgr_frame.shape[1])
            scale_y = cam_h / float(self.latest_bgr_frame.shape[0])
        else:
            cam_view = np.full((cam_h, cam_w, 3), 35, dtype=np.uint8)
            cv2.putText(
                cam_view, 'Waiting for 10ft Overhead Camera Feed...',
                (105, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (180, 200, 220), 2, cv2.LINE_AA
            )
            scale_x, scale_y = 1.0, 1.0

        def to_view_px(p_world: np.ndarray):
            uv = self.project_world_to_pixel(p_world)
            if uv is None:
                return None
            return int(round(uv[0] * scale_x)), int(round(uv[1] * scale_y))

        # 1. Target Reference Geometry (Dashed Line OR Dashed Circle based on active task)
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

        # 2. Desired vs Current ArUco Overlays
        for i in range(self.num_drones):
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
                pts_scaled[:, 0] *= scale_x
                pts_scaled[:, 1] *= scale_y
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
        cv2.putText(cam_view, '10ft CAM', (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 245, 255), 1, cv2.LINE_AA)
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

        # Render 108x108 PiP views of East & West side stereo cameras at bottom corners of 640x640 pane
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
            cv2.rectangle(cam_view, (95, 292), (545, 338), (20, 95, 45), -1)
            cv2.rectangle(cam_view, (95, 292), (545, 338), (90, 255, 130), 2)
            cv2.putText(
                cam_view, self.banner_text, (112, 321),
                cv2.FONT_HERSHEY_SIMPLEX, 0.50, (245, 255, 245), 2, cv2.LINE_AA
            )

        hud[:, :cam_w] = cam_view
        cv2.line(hud, (cam_w, 0), (cam_w, cam_h), (70, 80, 95), 2)

        # 3. 5 Interactive GUI Buttons (Row 1: Tasks, Row 2: Sim Reset)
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
        draw_btn(self.btn_restart, 'RESTART SIM (R)', rst_fill, (100, 220, 130))
        draw_btn(self.btn_randomize, 'RANDOM SPAWN (N)', rnd_fill, (245, 175, 95))

        # Status Line below buttons
        px0, pw = cam_w + 14, panel_w - 28
        cv2.putText(
            hud, f'STAGE: {self.swarm_status_text[:40]}', (px0, 82),
            cv2.FONT_HERSHEY_SIMPLEX, 0.39, (180, 225, 255), 1, cv2.LINE_AA
        )

        # 4. Side-Elevation Wave Plot (y = 92..246)
        py0, ph = 92, 154
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (36, 40, 48), -1)
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (75, 85, 105), 1)
        cv2.putText(
            hud, 'SIDE ELEVATION (Y vs Z)', (px0 + 8, py0 + 16),
            cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 215, 235), 1, cv2.LINE_AA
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

        # 5. Per-Drone Telemetry Cards with Live MagisV2 RC [1000..2000] (y = 268..636)
        cv2.putText(
            hud, 'SWARM TELEMETRY (DES vs ARUCO & MAGIS RC)', (px0, 262),
            cv2.FONT_HERSHEY_SIMPLEX, 0.40, (220, 230, 245), 1, cv2.LINE_AA
        )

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
            n_cams = self.last_fusion_cam_counts.get(i, 0)
            cam_tag = f'[{n_cams}C]' if n_cams > 0 else ''
            if i in self.filtered_poses and i in self.gt_poses:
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
        """Publish 1000x640 HUD at 5 Hz for port 8080 Web Dashboard only when subscribed."""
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
            elif key in (ord('r'), ord('R')):
                self.trigger_sim_restart(randomize_spawns=False)
            elif key in (ord('n'), ord('N')):
                self.trigger_sim_restart(randomize_spawns=True)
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
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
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
