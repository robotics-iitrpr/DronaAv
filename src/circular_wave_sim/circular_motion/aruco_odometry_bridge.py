#!/usr/bin/env python3
"""
Multi-Drone ArUco Vision Localizer, Standalone Mock Odometry Bridge & Live HUD.

Supports three operational modes:
  1. Standalone Mock Mode (default: use_mock:=True, use_gazebo_vision:=False)
     Publishes synthetic ground / closed-loop responder odometry on /<ns>/odometry,
     /<ns>/vision/odom, /d<k>_odom, and /<ns>/pose at 30 Hz with diagonal covariances.
  2. Gazebo Overhead ArUco Vision + Live HUD (use_gazebo_vision:=True)
     - 4-Drone Mode (num_drones == 4): Single centered 10 ft (3.048 m) overhead camera
       (/overhead_camera/image at (0.0, 0.0, 3.048)) tracking R=0.60 m circular wave.
     - Scalable Mode (num_drones != 4): Dual overlapping 10 ft overhead cameras
       (/overhead_camera/image & /overhead_camera_2/image at x = +-0.30 m).
     Runs SOLVEPNP_IPPE_SQUARE + Levenberg-Marquardt pose refinement + upright-normal
     anti-flip gating, publishes /<ns>/vision/odom, /d<k>_odom, /<ns>/pose, and lazy
     /overhead_camera/aruco_debug frames, and renders an interactive OpenCV HUD.
  3. Live Physical USB Overhead Camera Mode (use_mock:=False, use_gazebo_vision:=False)
     Supports optional camera_calibration.npz intrinsics matching pluto_localization.
"""

from collections import deque
from functools import partial
import json
import math
import os
import random
import subprocess
import threading
import time
from typing import Dict, List, Optional, Set, Tuple

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, String

try:
    import cv2
    import cv2.aruco as aruco
except ImportError:
    cv2 = None
    aruco = None


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """Convert Euler angles (rad) to a geometry_msgs/msg/Quaternion."""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class ArucoOdometryBridge(Node):
    """Mock odometry publisher, single/dual-camera 6-DoF ArUco localizer, and live HUD."""

    POSE_VARIANCE_DIAG = (
        0.010 ** 2,  # x (m^2)
        0.010 ** 2,  # y (m^2)
        0.020 ** 2,  # z (m^2)
        0.030 ** 2,  # roll (rad^2)
        0.030 ** 2,  # pitch (rad^2)
        0.050 ** 2,  # yaw (rad^2)
    )
    TWIST_VARIANCE_DIAG = (
        0.020 ** 2,  # vx (m^2/s^2)
        0.020 ** 2,  # vy (m^2/s^2)
        0.030 ** 2,  # vz (m^2/s^2)
        0.050 ** 2,  # wx (rad^2/s^2)
        0.050 ** 2,  # wy (rad^2/s^2)
        0.050 ** 2,  # wz (rad^2/s^2)
    )

    # Optical frame (X right, Y down, Z forward) -> World frame for pitch=+90 deg, yaw=0
    R_WORLD_OPTICAL = np.array(
        [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],
        dtype=np.float64,
    )
    R_OPTICAL_WORLD = R_WORLD_OPTICAL.T
    FUSION_WINDOW_SEC = 0.15
    MAX_REPROJ_ERR_PX = 3.5

    def __init__(self) -> None:
        super().__init__('aruco_odometry_bridge')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('use_mock', True)
        self.declare_parameter('simulate_motion', True)
        self.declare_parameter('use_gazebo_vision', False)
        self.declare_parameter('show_gui', False)
        self.declare_parameter('world_name', 'swarm_four')
        # Empty placeholder defaults auto-select single camera for N==4, dual cameras for N!=4
        self.declare_parameter('image_topics', [''])
        self.declare_parameter('camera_positions', [0.0])
        self.declare_parameter('camera_hfov_rad', 1.396263)
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('publish_pluto_odom', True)
        self.declare_parameter('marker_size_m', 0.0)
        self.declare_parameter('origin_marker_size_m', 0.100)
        self.declare_parameter('origin_tag_id', 100)
        self.declare_parameter('camera_aspect_ratio', 0.0)
        self.declare_parameter('diagnostics_rate_hz', 5.0)
        self.declare_parameter('marker_to_base_z_m', 0.022478)
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('pixels_per_meter', 200.0)

        self.num_drones: int = int(self.get_parameter('num_drones').value)
        if self.num_drones < 1:
            raise ValueError('Parameter num_drones must be >= 1.')

        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.publish_rate_hz: float = float(self.get_parameter('publish_rate_hz').value)
        if self.publish_rate_hz <= 0.0:
            raise ValueError('Parameter publish_rate_hz must be > 0.')

        self.use_mock: bool = bool(self.get_parameter('use_mock').value)
        self.simulate_motion: bool = bool(self.get_parameter('simulate_motion').value)
        self.use_gazebo_vision: bool = bool(self.get_parameter('use_gazebo_vision').value)
        self.show_gui: bool = bool(self.get_parameter('show_gui').value)
        self.world_name: str = str(self.get_parameter('world_name').value)
        self.camera_hfov_rad: float = float(self.get_parameter('camera_hfov_rad').value)
        self.calibration_file: str = str(self.get_parameter('calibration_file').value).strip()
        self.publish_pluto_odom: bool = bool(self.get_parameter('publish_pluto_odom').value)
        raw_marker_size = float(self.get_parameter('marker_size_m').value)
        self.marker_size_m: float = (
            raw_marker_size
            if raw_marker_size > 0.005
            else (0.095319 if self.use_gazebo_vision else 0.070)
        )
        self.origin_marker_size_m: float = max(
            0.010, float(self.get_parameter('origin_marker_size_m').value)
        )
        self.origin_tag_id: int = int(self.get_parameter('origin_tag_id').value)
        raw_aspect = float(self.get_parameter('camera_aspect_ratio').value)
        self.camera_aspect_ratio: float = (
            raw_aspect
            if raw_aspect > 0.2
            else (4.0 / 3.0 if self.use_gazebo_vision else 16.0 / 9.0)
        )
        self.diagnostics_rate_hz: float = max(
            1.0, float(self.get_parameter('diagnostics_rate_hz').value)
        )
        self.marker_to_base_z_m: float = float(self.get_parameter('marker_to_base_z_m').value)
        self.pixels_per_meter: float = float(self.get_parameter('pixels_per_meter').value)
        self.dt: float = 1.0 / self.publish_rate_hz

        self.drone_map: Dict[int, str] = {
            i: f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)
        }
        self.drone_id_map: Dict[str, int] = {
            f'{self.drone_prefix}{i + 1}': i + 1 for i in range(self.num_drones)
        }

        self.pose_cov = [0.0] * 36
        self.twist_cov = [0.0] * 36
        for idx, var in enumerate(self.POSE_VARIANCE_DIAG):
            self.pose_cov[idx * 7] = float(var)
        for idx, var in enumerate(self.TWIST_VARIANCE_DIAG):
            self.twist_cov[idx * 7] = float(var)

        # Publishers & subscribers per drone
        self.odom_publishers = {}
        self.vision_odom_publishers = {}
        self.pluto_odom_publishers = {}
        self.pose_publishers = {}
        self.target_subs = {}
        self.gt_subs = {}

        spawn_radius = (
            0.80
            if self.num_drones == 4
            else max(0.80, (self.num_drones * 0.65) / (2.0 * math.pi))
        )
        self.spawn_radius: float = spawn_radius
        self.mock_states: Dict[str, Dict[str, np.ndarray]] = {}
        self.mock_fault_modes: Dict[str, str] = {}
        self.mock_tumble_vanished: Set[str] = set()
        self.mock_ignore_kill_drones: Set[str] = set()
        self.mock_landed_drones: Set[str] = set()
        self.mock_confirmed_grounded: Set[str] = set()
        self.evicted_drones: Set[str] = set()
        self.target_setpoints: Dict[str, np.ndarray] = {}
        self.gt_poses: Dict[str, np.ndarray] = {}
        self.vision_filtered: Dict[str, Dict[str, object]] = {}
        self.lost_frames: Dict[str, int] = {
            ns: 0 for ns in self.drone_map.values()
        }
        self.z_histories: Dict[str, deque] = {
            ns: deque(maxlen=120) for ns in self.drone_map.values()
        }

        for marker_id, ns in self.drone_map.items():
            angle = (2.0 * math.pi * marker_id) / float(self.num_drones)
            init_pos = np.array(
                [spawn_radius * math.cos(angle), spawn_radius * math.sin(angle), 0.05],
                dtype=float,
            )
            self.mock_states[ns] = {
                'pos': init_pos.copy(),
                'vel': np.zeros(3, dtype=float),
            }

            if not self.use_gazebo_vision:
                self.odom_publishers[ns] = self.create_publisher(
                    Odometry, f'/{ns}/odometry', 10
                )
            else:
                self.gt_subs[ns] = self.create_subscription(
                    Odometry,
                    f'/{ns}/odometry',
                    partial(self._gt_odom_callback, drone_ns=ns),
                    10,
                )

            self.vision_odom_publishers[ns] = self.create_publisher(
                Odometry, f'/{ns}/vision/odom', 10
            )
            if self.publish_pluto_odom:
                drone_id = self.drone_id_map[ns]
                self.pluto_odom_publishers[ns] = self.create_publisher(
                    Odometry, f'/d{drone_id}_odom', 10
                )
            self.pose_publishers[ns] = self.create_publisher(
                PoseStamped, f'/{ns}/pose', 10
            )
            self.target_subs[ns] = self.create_subscription(
                PoseStamped,
                f'/{ns}/target_pose',
                partial(self._target_pose_callback, drone_ns=ns),
                10,
            )

        self.fsm_state_str: str = 'WAITING_ODOM'
        self.estop_active: bool = False
        self.create_subscription(String, '/swarm/state', self._state_callback, 10)
        self.create_subscription(String, '/swarm/command', self._command_callback, 10)
        self.create_subscription(
            Empty, '/swarm/emergency_stop', self._estop_sub_callback, 10
        )
        self.create_subscription(
            String, '/swarm/mock_fault', self._mock_fault_callback, 10
        )
        self.create_subscription(
            Empty, '/swarm/reset', self._reset_sub_callback, 10
        )
        self.create_subscription(
            String, '/swarm/preflight_ack', self._preflight_ack_callback, 10
        )
        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)
        self.land_pub = self.create_publisher(Empty, '/swarm/land', 10)
        self.aruco_debug_pub = self.create_publisher(Image, '/overhead_camera/aruco_debug', 5)
        self.aruco_diag_pub = self.create_publisher(String, '/aruco/diagnostics', 10)
        self.origin_locked_pub = self.create_publisher(Bool, '/aruco/origin_locked', 10)

        # Rolling overhead camera & per-marker diagnostics state
        self._diag_frame_times: deque = deque(maxlen=90)
        self._diag_origin_samples: deque = deque(maxlen=90)
        self._diag_last_frame_mono: float = time.monotonic()
        self._diag_frame_w: int = 1280
        self._diag_frame_h: int = 960 if self.use_gazebo_vision else 720
        self._diag_exposure_mean: float = 126.0
        self._diag_glare_clipped_pct: float = 0.0
        self._diag_laplacian_sharpness: float = 285.0
        self._diag_frozen_frame: Optional[bool] = None
        self._diag_prev_gray_small: Optional[np.ndarray] = None
        self._diag_identical_frames: int = 0
        self._diag_duplicate_id_count: int = 0
        self._diag_origin_locked: bool = True if (self.use_mock or self.use_gazebo_vision) else False
        self._last_cam_rpy_deg: Dict[int, Tuple[float, float, float]] = {}
        self._prev_corners_2d: Dict[int, np.ndarray] = {}
        self._marker_diag: Dict[int, Dict[str, object]] = {}
        self.diag_timer = self.create_timer(
            1.0 / self.diagnostics_rate_hz, self._publish_aruco_diagnostics
        )

        self.cap = None
        self.detector = None
        self.aruco_dict = None
        self.detector_params = None

        # Camera intrinsics & Gazebo vision/HUD state
        self.cameras = []
        self.camera_intrinsics: Dict[int, np.ndarray] = {}
        self.calibrated_K: Optional[np.ndarray] = None
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        self._load_optional_calibration()

        self.cam_estimates: Dict[int, Dict[int, Tuple[float, np.ndarray, float, float]]] = {}
        self.cam_frames: Dict[int, Tuple[np.ndarray, Dict[int, np.ndarray]]] = {}
        self.frame_lock = threading.Lock()
        self.global_last_sim_time: float = 0.0
        self.reset_in_progress: bool = False
        self.banner_text: str = ''
        self.banner_until: float = 0.0
        self.gui_window_name = 'Overhead ArUco Vision & Circular Wave HUD'
        self.gui_initialized = False

        # HUD button rectangles (x1, y1, x2, y2)
        self.btn_restart = (660, 595, 815, 640)
        self.btn_randomize = (830, 595, 1015, 640)
        self.btn_land = (1030, 595, 1155, 640)

        half_m = self.marker_size_m * 0.5
        self.object_points = np.array(
            [
                [-half_m, half_m, 0.0],
                [half_m, half_m, 0.0],
                [half_m, -half_m, 0.0],
                [-half_m, -half_m, 0.0],
            ],
            dtype=np.float64,
        )

        if self.use_gazebo_vision:
            self._init_aruco_detector()
            topics, flat_pos = self._resolve_camera_config()
            for idx, topic in enumerate(topics):
                cam_pos = np.array(flat_pos[3 * idx : 3 * idx + 3], dtype=np.float64)
                self.cameras.append({'topic': topic, 'pos': cam_pos})
                self.create_subscription(
                    Image,
                    topic,
                    partial(self._gazebo_image_callback, cam_idx=idx),
                    5,
                )
            if self.show_gui and cv2 is not None:
                self.gui_timer = self.create_timer(1.0 / 25.0, self._render_hud)
            cam_mode_label = 'Single-Camera' if len(self.cameras) == 1 else f'{len(self.cameras)}-Camera'
            self.get_logger().info(
                f'Running {cam_mode_label} Gazebo ArUco Vision Localizer for '
                f'{list(self.drone_map.values())} on {topics} (HUD={"ON" if self.show_gui else "OFF"}).'
            )
        elif not self.use_mock:
            self._init_usb_camera_tracker()
            self.timer = self.create_timer(self.dt, self._update_and_publish)
        else:
            self.get_logger().info(
                f'Running ArucoOdometryBridge in MOCK mode for {list(self.drone_map.values())} '
                f'at {self.publish_rate_hz:.1f} Hz (R_spawn={spawn_radius:.2f}m, '
                f'simulate_motion={self.simulate_motion}).'
            )
            self.timer = self.create_timer(self.dt, self._update_and_publish)

    def _resolve_camera_config(self) -> Tuple[List[str], List[float]]:
        """Select single centered camera for N==4, or dual cameras for N!=4 unless overridden."""
        raw_topics = [str(t).strip() for t in self.get_parameter('image_topics').value if str(t).strip()]
        raw_pos = [float(v) for v in self.get_parameter('camera_positions').value]

        if not raw_topics:
            if self.num_drones == 4:
                return ['/overhead_camera/image'], [0.0, 0.0, 3.048]
            return (
                ['/overhead_camera/image', '/overhead_camera_2/image'],
                [-0.30, 0.0, 3.048, 0.30, 0.0, 3.048],
            )

        if len(raw_pos) == 1 and raw_pos[0] == 0.0:
            if len(raw_topics) == 1:
                raw_pos = [0.0, 0.0, 3.048]
            elif len(raw_topics) == 2:
                raw_pos = [-0.30, 0.0, 3.048, 0.30, 0.0, 3.048]

        if len(raw_pos) != 3 * len(raw_topics):
            raise ValueError('camera_positions requires 3 floats (x, y, z) per image_topic.')
        return raw_topics, raw_pos

    def _load_optional_calibration(self) -> None:
        """Load camera_matrix and dist_coeffs from .npz when calibration_file is configured."""
        if not self.calibration_file:
            return
        calib_path = os.path.expanduser(self.calibration_file)
        try:
            calib = np.load(calib_path)
            self.calibrated_K = calib['camera_matrix'].astype(np.float64)
            self.dist_coeffs = calib['dist_coeffs'].astype(np.float64)
            self.get_logger().info(f'Loaded camera calibration from {calib_path}.')
        except (OSError, KeyError, ValueError) as exc:
            self.get_logger().warn(
                f'Could not load calibration_file "{calib_path}" ({exc}); falling back to pinhole HFOV.'
            )

    def _init_aruco_detector(self) -> None:
        """Configure sub-pixel OpenCV DICT_4X4_50 ArUco detector across OpenCV 4.6 and 4.7+."""
        if cv2 is None or aruco is None:
            raise RuntimeError('OpenCV with cv2.aruco is required for Gazebo vision mode.')

        if hasattr(aruco, 'ArucoDetector'):
            self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
            params = aruco.DetectorParameters()
        else:
            self.aruco_dict = (
                aruco.Dictionary_get(aruco.DICT_4X4_50)
                if hasattr(aruco, 'Dictionary_get')
                else aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
            )
            params = aruco.DetectorParameters_create()

        params.adaptiveThreshWinSizeMin = 3
        params.adaptiveThreshWinSizeMax = 31
        params.adaptiveThreshWinSizeStep = 4
        params.minMarkerPerimeterRate = 0.012
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        self.detector_params = params

        if hasattr(aruco, 'ArucoDetector'):
            self.detector = aruco.ArucoDetector(self.aruco_dict, self.detector_params)
        else:
            self.detector = None

    def _init_usb_camera_tracker(self) -> None:
        """Initialize physical USB camera ArUco tracker with mock fallback."""
        if cv2 is None or aruco is None:
            self.get_logger().warn('OpenCV/aruco unavailable; falling back to mock odometry mode.')
            self.use_mock = True
            return
        self._init_aruco_detector()
        cam_idx = int(self.get_parameter('camera_index').value)
        backend = cv2.CAP_V4L2 if os.name == 'posix' else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(cam_idx, backend)
        if not self.cap.isOpened():
            self.get_logger().warn(
                f'Cannot open camera index {cam_idx}; falling back to mock odometry mode.'
            )
            self.use_mock = True

    def _state_callback(self, msg: String) -> None:
        raw = msg.data.strip()
        if raw.startswith('{'):
            try:
                payload = json.loads(raw)
                if isinstance(payload, dict):
                    self.fsm_state_str = str(
                        payload.get('fsm_state', 'WAITING_ODOM')
                    )
                    if payload.get('estop_active') is True:
                        self.estop_active = True
                    elif (
                        self.fsm_state_str == 'WAITING_ODOM'
                        and payload.get('estop_active') is False
                    ):
                        self.estop_active = False
                    evicted = payload.get('evicted_drones', [])
                    if isinstance(evicted, list):
                        self.evicted_drones = {
                            str(item.get('drone_id'))
                            for item in evicted
                            if isinstance(item, dict) and item.get('drone_id')
                        }
                    raw_landed = payload.get('landed_drones', [])
                    if isinstance(raw_landed, list):
                        self.mock_landed_drones = {
                            str(x).strip() for x in raw_landed if str(x).strip()
                        }
                    raw_grounded = payload.get('confirmed_grounded_drones', [])
                    if isinstance(raw_grounded, list):
                        self.mock_confirmed_grounded = {
                            str(x).strip() for x in raw_grounded if str(x).strip()
                        }
                    return
            except (TypeError, ValueError):
                pass
        self.fsm_state_str = raw

    def _estop_sub_callback(self, _msg: Empty) -> None:
        self.estop_active = True
        self.target_setpoints.clear()

    def _command_callback(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        action = str(payload.get('action', '')).strip().upper()
        if action == 'ESTOP':
            self._estop_sub_callback(Empty())
        elif action == 'KILL_DRONE':
            did = str(payload.get('drone_id', '')).strip()
            if did in self.mock_states:
                self.evicted_drones.add(did)
                if did not in self.mock_ignore_kill_drones:
                    self.target_setpoints.pop(did, None)
        elif action == 'CONFIRM_FLOOR_CLEAR':
            did = str(payload.get('drone_id', '')).strip()
            if did in self.mock_states:
                self.mock_confirmed_grounded.add(did)
        elif action == 'RESET_SESSION':
            self._reset_sub_callback(Empty())

    def _mock_fault_callback(self, msg: String) -> None:
        """Inject or clear offline mock faults: drop_odom | freeze_pose | tumble_kill | ignore_kill | recover."""
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError) as exc:
            self.get_logger().warn(f'Invalid /swarm/mock_fault JSON: {exc}')
            return
        if not isinstance(payload, dict):
            return
        drone_id = str(payload.get('drone_id', '')).strip()
        mode = str(payload.get('mode', '')).strip().lower()
        if drone_id not in self.mock_states:
            self.get_logger().warn(
                f'Ignoring /swarm/mock_fault for unknown drone_id="{drone_id}".'
            )
            return
        if mode == 'recover':
            self.mock_fault_modes.pop(drone_id, None)
            self.mock_tumble_vanished.discard(drone_id)
            self.mock_ignore_kill_drones.discard(drone_id)
            self.evicted_drones.discard(drone_id)
            self.get_logger().info(
                f'[Mock Fault] Cleared fault on {drone_id} -> resumed tracking.'
            )
        elif mode in ('drop_odom', 'freeze_pose', 'tumble_kill', 'ignore_kill'):
            self.mock_fault_modes[drone_id] = mode
            self.mock_tumble_vanished.discard(drone_id)
            if mode == 'ignore_kill':
                self.mock_ignore_kill_drones.add(drone_id)
                if float(self.mock_states[drone_id]['pos'][2]) < 0.50:
                    self.mock_states[drone_id]['pos'][2] = 1.30
            else:
                self.mock_ignore_kill_drones.discard(drone_id)
            if mode == 'freeze_pose':
                offset_xyz = payload.get('offset_xyz')
                if isinstance(offset_xyz, (list, tuple)) and len(offset_xyz) == 3:
                    self.mock_states[drone_id]['pos'] = (
                        self.mock_states[drone_id]['pos']
                        + np.array([float(offset_xyz[0]), float(offset_xyz[1]), float(offset_xyz[2])], dtype=float)
                    )
                elif 'LINE' in self.fsm_state_str.upper():
                    # In stationary-XY Line Wave (A=0.25m < 0.40m tracking threshold),
                    # displace frozen pose +0.52m laterally so tracking_error > 0.40m
                    # persists continuously across the full 3s+3s wave cycle.
                    self.mock_states[drone_id]['pos'][1] += 0.52
            self.get_logger().warn(
                f'[Mock Fault] Injected mode="{mode}" on {drone_id}.'
            )
        else:
            self.get_logger().warn(
                f'Unsupported /swarm/mock_fault mode="{mode}" (expected drop_odom|freeze_pose|tumble_kill|ignore_kill|recover).'
            )

    def _update_marker_size(self, new_size_m: float) -> None:
        """Update active ArUco marker size (m) and 3D object corner coordinates at runtime."""
        clamped = max(0.015, min(0.500, float(new_size_m)))
        self.marker_size_m = clamped
        half_m = clamped * 0.5
        self.object_points = np.array(
            [
                [-half_m, half_m, 0.0],
                [half_m, half_m, 0.0],
                [half_m, -half_m, 0.0],
                [-half_m, -half_m, 0.0],
            ],
            dtype=np.float64,
        )

    def _preflight_ack_callback(self, msg: String) -> None:
        """Listen for live SET_TAG_SIZE updates from GCS / Pre-Flight Validator."""
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return
        action = str(payload.get('action', '')).strip().upper()
        if action == 'SET_TAG_SIZE':
            val = payload.get('drone_tag_size_m', payload.get('marker_size_m'))
            if val is not None:
                try:
                    self._update_marker_size(float(val))
                except (TypeError, ValueError):
                    pass
            orig_val = payload.get('origin_tag_size_m')
            if orig_val is not None:
                try:
                    self.origin_marker_size_m = max(0.015, min(0.500, float(orig_val)))
                except (TypeError, ValueError):
                    pass

    def _record_frame_optics(
        self,
        gray: np.ndarray,
        ids_flat: Optional[np.ndarray],
        corners_list: object,
        is_hardware_usb: bool,
    ) -> None:
        """Compute lightweight optical quality, origin lock, and per-tag bounding metrics."""
        now_mono = time.monotonic()
        self._diag_last_frame_mono = now_mono
        self._diag_frame_times.append(now_mono)
        h, w = gray.shape[:2]
        self._diag_frame_w = int(w)
        self._diag_frame_h = int(h)
        if w > 0 and h > 0:
            self.camera_aspect_ratio = float(w) / float(h)

        # Subsample by 4x for < 0.2 ms optical statistics
        sub = gray[::4, ::4]
        self._diag_exposure_mean = round(float(np.mean(sub)), 1)
        self._diag_glare_clipped_pct = round(
            float(np.mean(sub >= 250) * 100.0), 2
        )
        if cv2 is not None:
            lap = cv2.Laplacian(sub, cv2.CV_64F)
            self._diag_laplacian_sharpness = round(float(lap.var()), 1)

        if is_hardware_usb:
            small = sub.astype(np.int16)
            if (
                self._diag_prev_gray_small is not None
                and self._diag_prev_gray_small.shape == small.shape
            ):
                mad = float(np.mean(np.abs(small - self._diag_prev_gray_small)))
                if mad < 0.05:
                    self._diag_identical_frames += 1
                else:
                    self._diag_identical_frames = 0
                self._diag_frozen_frame = self._diag_identical_frames >= 20
            else:
                self._diag_frozen_frame = False
            self._diag_prev_gray_small = small
        else:
            self._diag_frozen_frame = None

        seen_ids: List[int] = (
            [int(x) for x in ids_flat.tolist()] if ids_flat is not None else []
        )
        unique_ids = set(seen_ids)
        self._diag_duplicate_id_count = max(0, len(seen_ids) - len(unique_ids))

        if self.origin_tag_id in unique_ids:
            origin_ok = True
        elif self.use_gazebo_vision:
            # Fixed calibrated world camera mount in Gazebo simulation
            origin_ok = True
        else:
            origin_ok = False
        self._diag_origin_locked = origin_ok
        self._diag_origin_samples.append((now_mono, 1 if origin_ok else 0))

        seen_drone_tags: Set[int] = set()
        if ids_flat is not None and corners_list is not None:
            for c_arr, raw_id in zip(corners_list, seen_ids):
                mid = int(raw_id)
                if mid not in self.drone_map:
                    continue
                seen_drone_tags.add(mid)
                pts = np.asarray(c_arr, dtype=np.float64).reshape((4, 2))
                prev_pts = self._prev_corners_2d.get(mid)
                jitter_px = (
                    float(np.mean(np.linalg.norm(pts - prev_pts, axis=1)))
                    if prev_pts is not None
                    else 0.0
                )
                self._prev_corners_2d[mid] = pts.copy()

                x_min = float(np.min(pts[:, 0]))
                y_min = float(np.min(pts[:, 1]))
                x_max = float(np.max(pts[:, 0]))
                y_max = float(np.max(pts[:, 1]))
                in_inner_80 = bool(
                    x_min >= 0.10 * w
                    and x_max <= 0.90 * w
                    and y_min >= 0.10 * h
                    and y_max <= 0.90 * h
                )
                rpy = self._last_cam_rpy_deg.get(mid, (0.0, 0.0, 0.0))
                self._marker_diag[mid] = {
                    'detected': True,
                    'last_seen_mono': now_mono,
                    'pixel_bbox': [
                        round(x_min, 1),
                        round(y_min, 1),
                        round(x_max, 1),
                        round(y_max, 1),
                    ],
                    'in_inner_80_fov': in_inner_80,
                    'corner_jitter_px': round(jitter_px, 2),
                    'cam_roll_deg': round(rpy[0], 2),
                    'cam_pitch_deg': round(rpy[1], 2),
                    'cam_yaw_deg': round(rpy[2], 2),
                }

        for mid in self.drone_map:
            if mid not in seen_drone_tags and mid in self._marker_diag:
                if (now_mono - float(self._marker_diag[mid].get('last_seen_mono', 0.0))) > 0.30:
                    self._marker_diag[mid]['detected'] = False

    def _publish_aruco_diagnostics(self) -> None:
        """Publish /aruco/diagnostics JSON and /aruco/origin_locked Bool at 5 Hz."""
        now_mono = time.monotonic()
        cutoff = now_mono - 2.0
        while self._diag_frame_times and self._diag_frame_times[0] < cutoff:
            self._diag_frame_times.popleft()
        while self._diag_origin_samples and self._diag_origin_samples[0][0] < cutoff:
            self._diag_origin_samples.popleft()

        if self.use_mock:
            source_mode = 'mock'
            fps = round(float(self.publish_rate_hz), 1)
            frame_age_ms = round(self.dt * 500.0, 1)
            origin_locked = not self.estop_active
            origin_lock_pct = 100.0 if origin_locked else 0.0
            frozen_frame: Optional[bool] = None
        else:
            source_mode = 'gazebo_vision' if self.use_gazebo_vision else 'usb_camera'
            if len(self._diag_frame_times) >= 2:
                span = max(1e-3, self._diag_frame_times[-1] - self._diag_frame_times[0])
                fps = round((len(self._diag_frame_times) - 1) / span, 1)
            else:
                fps = 0.0
            frame_age_ms = round(
                max(0.0, (now_mono - self._diag_last_frame_mono) * 1000.0), 1
            )
            origin_locked = bool(self._diag_origin_locked and frame_age_ms < 500.0)
            origin_lock_pct = (
                round(
                    100.0
                    * sum(s[1] for s in self._diag_origin_samples)
                    / len(self._diag_origin_samples),
                    1,
                )
                if self._diag_origin_samples
                else (100.0 if origin_locked else 0.0)
            )
            frozen_frame = self._diag_frozen_frame

        detections: List[Dict[str, object]] = []
        for mid, ns in sorted(self.drone_map.items()):
            drone_id = self.drone_id_map[ns]
            if self.use_mock:
                dropped = self.mock_fault_modes.get(ns) == 'drop_odom'
                pos = self.mock_states[ns]['pos']
                cx = 640.0 + float(pos[0]) * 300.0
                cy = 480.0 - float(pos[1]) * 300.0
                in_80 = (
                    0.10 * self._diag_frame_w <= cx <= 0.90 * self._diag_frame_w
                    and 0.10 * self._diag_frame_h <= cy <= 0.90 * self._diag_frame_h
                )
                detections.append({
                    'tag_id': mid,
                    'drone_id': drone_id,
                    'namespace': ns,
                    'detected': not dropped,
                    'cam_roll_deg': 0.0,
                    'cam_pitch_deg': 0.0,
                    'cam_yaw_deg': 0.0,
                    'pixel_bbox': [
                        round(cx - 18.0, 1),
                        round(cy - 18.0, 1),
                        round(cx + 18.0, 1),
                        round(cy + 18.0, 1),
                    ],
                    'in_inner_80_fov': bool(in_80 and not dropped),
                    'corner_jitter_px': 0.15,
                })
            else:
                entry = self._marker_diag.get(mid, {})
                last_seen = float(entry.get('last_seen_mono', 0.0))
                det_fresh = bool(entry.get('detected', False)) and (now_mono - last_seen) <= 0.35
                detections.append({
                    'tag_id': mid,
                    'drone_id': drone_id,
                    'namespace': ns,
                    'detected': det_fresh,
                    'cam_roll_deg': float(entry.get('cam_roll_deg', 0.0)),
                    'cam_pitch_deg': float(entry.get('cam_pitch_deg', 0.0)),
                    'cam_yaw_deg': float(entry.get('cam_yaw_deg', 0.0)),
                    'pixel_bbox': list(entry.get('pixel_bbox', [0.0, 0.0, 0.0, 0.0])),
                    'in_inner_80_fov': bool(entry.get('in_inner_80_fov', False)) if det_fresh else False,
                    'corner_jitter_px': float(entry.get('corner_jitter_px', 0.0)),
                })

        diag_payload = {
            'timestamp': time.time(),
            'source_mode': source_mode,
            'fps': fps,
            'frame_age_ms': frame_age_ms,
            'frame_width': self._diag_frame_w,
            'frame_height': self._diag_frame_h,
            'marker_size_m': round(self.marker_size_m, 6),
            'origin_marker_size_m': round(self.origin_marker_size_m, 6),
            'camera_hfov_deg': round(math.degrees(self.camera_hfov_rad), 2),
            'aspect_ratio': round(self.camera_aspect_ratio, 4),
            'origin_tag_id': self.origin_tag_id,
            'origin_locked': origin_locked,
            'origin_lock_pct': origin_lock_pct,
            'duplicate_id_count': int(self._diag_duplicate_id_count),
            'exposure_mean': self._diag_exposure_mean,
            'glare_clipped_pct': self._diag_glare_clipped_pct,
            'laplacian_sharpness': self._diag_laplacian_sharpness,
            'frozen_frame': frozen_frame,
            'detections': detections,
        }
        diag_msg = String()
        diag_msg.data = json.dumps(diag_payload)
        self.aruco_diag_pub.publish(diag_msg)

        lock_msg = Bool()
        lock_msg.data = bool(origin_locked)
        self.origin_locked_pub.publish(lock_msg)

    def _reset_sub_callback(self, _msg: Empty) -> None:
        """Reset mock fault states and restore initial floor ring positions."""
        self.estop_active = False
        self.mock_fault_modes.clear()
        self.mock_tumble_vanished.clear()
        self.mock_ignore_kill_drones.clear()
        self.mock_landed_drones.clear()
        self.mock_confirmed_grounded.clear()
        self.evicted_drones.clear()
        self.target_setpoints.clear()
        for marker_id, ns in self.drone_map.items():
            angle = (2.0 * math.pi * marker_id) / float(self.num_drones)
            self.mock_states[ns] = {
                'pos': np.array(
                    [
                        self.spawn_radius * math.cos(angle),
                        self.spawn_radius * math.sin(angle),
                        0.05,
                    ],
                    dtype=float,
                ),
                'vel': np.zeros(3, dtype=float),
            }

    def _target_pose_callback(self, msg: PoseStamped, drone_ns: str) -> None:
        if self.estop_active or drone_ns in self.evicted_drones:
            return
        p = msg.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z):
            self.target_setpoints[drone_ns] = np.array([p.x, p.y, p.z], dtype=float)

    def _gt_odom_callback(self, msg: Odometry, drone_ns: str) -> None:
        p = msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z):
            pos = np.array([p.x, p.y, p.z], dtype=float)
            self.gt_poses[drone_ns] = pos
            self.z_histories[drone_ns].append(float(p.z))

    def _get_camera_matrix(self, cam_idx: int, width: int, height: int) -> np.ndarray:
        """Return calibrated K if loaded, otherwise compute pinhole K from horizontal FOV."""
        if self.calibrated_K is not None and not self.use_gazebo_vision:
            return self.calibrated_K
        cached = self.camera_intrinsics.get(cam_idx)
        if cached is not None and int(cached[0, 2] * 2) == width and int(cached[1, 2] * 2) == height:
            return cached
        fx = float(width) / (2.0 * math.tan(self.camera_hfov_rad * 0.5))
        K = np.array(
            [[fx, 0.0, width * 0.5], [0.0, fx, height * 0.5], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        self.camera_intrinsics[cam_idx] = K
        return K

    def _fuse_multi_camera(
        self, marker_id: int, cam_idx: int, pos_w: np.ndarray, yaw_w: float, weight: float
    ) -> Tuple[np.ndarray, float]:
        """Weighted fusion of fresh ArUco pose estimates across active overhead camera(s)."""
        if len(self.cameras) <= 1:
            return pos_w, yaw_w
        now = time.monotonic()
        per_cam = self.cam_estimates.setdefault(marker_id, {})
        per_cam[cam_idx] = (now, pos_w, yaw_w, weight)
        fresh = [e for e in per_cam.values() if (now - e[0]) <= self.FUSION_WINDOW_SEC]
        total_w = sum(e[3] for e in fresh)
        fused_pos = sum(e[3] * e[1] for e in fresh) / total_w
        fused_yaw = math.atan2(
            sum(e[3] * math.sin(e[2]) for e in fresh),
            sum(e[3] * math.cos(e[2]) for e in fresh),
        )
        return fused_pos, fused_yaw

    def _solve_upright_pose(
        self,
        pts_2d: np.ndarray,
        K: np.ndarray,
        cam_world: np.ndarray,
        prev_pos: Optional[np.ndarray],
        allow_reacquire: bool,
        marker_id: Optional[int] = None,
    ) -> Tuple[bool, Optional[np.ndarray], float]:
        """Solve planar ArUco pose via solvePnPGeneric + LM refinement + upright-normal gating."""
        dist = np.zeros((5, 1), dtype=np.float64) if self.use_gazebo_vision else self.dist_coeffs
        if hasattr(cv2, 'solvePnPGeneric'):
            num_sols, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                self.object_points,
                pts_2d,
                K,
                dist,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if num_sols == 0:
                return False, None, 0.0
        else:
            ok, rvec_s, tvec_s = cv2.solvePnP(
                self.object_points,
                pts_2d,
                K,
                dist,
                flags=cv2.SOLVEPNP_IPPE_SQUARE,
            )
            if not ok:
                return False, None, 0.0
            rvecs, tvecs = [rvec_s], [tvec_s]

        best_score = float('inf')
        best_rvec: Optional[np.ndarray] = None
        best_tvec: Optional[np.ndarray] = None
        best_jump: float = 0.0

        for rvec, tvec in zip(rvecs, tvecs):
            if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
                continue

            R_cam_marker, _ = cv2.Rodrigues(rvec)
            R_world_drone = self.R_WORLD_OPTICAL @ R_cam_marker
            marker_world = cam_world + self.R_WORLD_OPTICAL @ tvec.reshape(3)
            cand_base = marker_world - R_world_drone @ np.array(
                [0.0, 0.0, self.marker_to_base_z_m], dtype=np.float64
            )
            cand_yaw = math.atan2(R_world_drone[1, 0], R_world_drone[0, 0])

            if not np.all(np.isfinite(cand_base)) or not math.isfinite(cand_yaw):
                continue
            if not (-0.25 <= float(cand_base[2]) <= float(cam_world[2])):
                continue

            jump = (
                float(np.linalg.norm(cand_base - prev_pos))
                if prev_pos is not None
                else 0.0
            )
            # Upright top-mounted marker has +Z_marker facing the overhead camera (R_cam[2,2] < 0).
            flip_penalty = 2.0 if float(R_cam_marker[2, 2]) > 0.0 else 0.0
            score = jump + flip_penalty

            if score < best_score:
                best_score = score
                best_rvec = rvec.copy()
                best_tvec = tvec.copy()
                best_jump = jump

        if best_rvec is None or best_tvec is None:
            return False, None, 0.0

        if prev_pos is not None and best_jump > 0.50 and not allow_reacquire:
            return False, None, 0.0

        # Levenberg-Marquardt refinement + reprojection error gate (matching pluto_localization)
        if hasattr(cv2, 'solvePnPRefineLM'):
            try:
                best_rvec, best_tvec = cv2.solvePnPRefineLM(
                    self.object_points, pts_2d, K, dist, best_rvec, best_tvec
                )
            except cv2.error:
                pass

        proj, _ = cv2.projectPoints(self.object_points, best_rvec, best_tvec, K, dist)
        reproj_rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - pts_2d) ** 2, axis=1))))
        if reproj_rms > self.MAX_REPROJ_ERR_PX:
            return False, None, 0.0

        R_cam_marker, _ = cv2.Rodrigues(best_rvec)
        R_world_drone = self.R_WORLD_OPTICAL @ R_cam_marker
        marker_world = cam_world + self.R_WORLD_OPTICAL @ best_tvec.reshape(3)
        best_base_world = marker_world - R_world_drone @ np.array(
            [0.0, 0.0, self.marker_to_base_z_m], dtype=np.float64
        )
        best_yaw_w = math.atan2(R_world_drone[1, 0], R_world_drone[0, 0])
        if marker_id is not None:
            cam_roll = math.degrees(
                math.atan2(float(R_world_drone[2, 1]), float(R_world_drone[2, 2]))
            )
            cam_pitch = math.degrees(
                math.asin(max(-1.0, min(1.0, -float(R_world_drone[2, 0]))))
            )
            cam_yaw = math.degrees(best_yaw_w)
            self._last_cam_rpy_deg[int(marker_id)] = (cam_roll, cam_pitch, cam_yaw)
        best_base_world[2] = max(0.0, float(best_base_world[2]))
        return True, best_base_world, best_yaw_w

    def _draw_camera_annotations(
        self, cam_idx: int, raw_bgr: np.ndarray, boxes: Dict[int, np.ndarray]
    ) -> np.ndarray:
        """Render ArUco bounding boxes, target bullseyes, and drift vectors onto a camera frame."""
        palette = [
            (255, 190, 50),
            (90, 230, 120),
            (90, 140, 255),
            (50, 220, 255),
            (220, 120, 255),
            (120, 255, 220),
        ]
        src_h, src_w = raw_bgr.shape[:2]
        overlay = raw_bgr.copy()

        for mid, pts in boxes.items():
            col = palette[mid % len(palette)]
            pts_i = pts.astype(np.int32).reshape((-1, 1, 2))
            cv2.polylines(overlay, [pts_i], True, col, 3, cv2.LINE_AA)
            cx, cy = pts.mean(axis=0).astype(int)
            cv2.putText(
                overlay,
                f'{self.drone_map[mid]} (ID {mid})',
                (cx + 10, cy - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                col,
                2,
                cv2.LINE_AA,
            )

        for mid, ns in self.drone_map.items():
            if ns in self.target_setpoints:
                col = palette[mid % len(palette)]
                uv_des = self._project_world_point(
                    cam_idx, self.target_setpoints[ns], src_w, src_h
                )
                if uv_des is not None:
                    cv2.circle(overlay, uv_des, 14, col, 2, cv2.LINE_AA)
                    cv2.circle(overlay, uv_des, 3, (255, 255, 255), -1, cv2.LINE_AA)
                    act_p = self.gt_poses.get(ns)
                    if act_p is None and ns in self.vision_filtered:
                        act_p = self.vision_filtered[ns]['pos']
                    if act_p is not None:
                        uv_act = self._project_world_point(cam_idx, act_p, src_w, src_h)
                        if uv_act is not None:
                            cv2.arrowedLine(
                                overlay, uv_act, uv_des, (0, 255, 180), 2, tipLength=0.25
                            )
        return overlay

    def _publish_debug_image(self, overlay_bgr: np.ndarray, stamp_msg) -> None:
        """Publish annotated /overhead_camera/aruco_debug frame lazily when subscribed."""
        if self.aruco_debug_pub.get_subscription_count() == 0:
            return
        h, w = overlay_bgr.shape[:2]
        dbg = Image()
        dbg.header.stamp = stamp_msg
        dbg.header.frame_id = 'overhead_camera'
        dbg.height = int(h)
        dbg.width = int(w)
        dbg.encoding = 'bgr8'
        dbg.is_bigendian = 0
        dbg.step = int(w * 3)
        dbg.data = overlay_bgr.tobytes()
        self.aruco_debug_pub.publish(dbg)

    def _gazebo_image_callback(self, msg: Image, cam_idx: int) -> None:
        """Process Gazebo overhead camera image, run anti-flip solvePnPGeneric, and publish /vision/odom."""
        if msg.width == 0 or msg.height == 0:
            return

        t_sim = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if (
            self.global_last_sim_time > 1.0
            and t_sim > 0.0
            and t_sim < self.global_last_sim_time - 0.5
            and not self.reset_in_progress
        ):
            self.get_logger().info('Detected Gazebo "|<<" world reset; broadcasting /swarm/reset.')
            self._clear_vision_state()
            self.reset_pub.publish(Empty())
            self.banner_text = 'GAZEBO RESET DETECTED - RESTARTING SWARM'
            self.banner_until = time.monotonic() + 2.2
        if t_sim > 0.0:
            self.global_last_sim_time = t_sim

        channels = 3 if msg.encoding.lower() in ('rgb8', 'bgr8') else 4 if msg.encoding.lower() in ('rgba8', 'bgra8') else 0
        row_bytes = msg.width * channels
        if channels == 0 or len(msg.data) < msg.height * msg.step:
            return

        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.step))
        img = rows[:, :row_bytes].reshape((msg.height, msg.width, channels))
        enc = msg.encoding.lower()
        if enc == 'rgb8':
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif enc == 'rgba8':
            bgr = cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
        elif enc == 'bgra8':
            bgr = cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
        else:
            bgr = img.copy()

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.detector_params
            )

        K = self._get_camera_matrix(cam_idx, msg.width, msg.height)
        cam_world = self.cameras[cam_idx]['pos']
        detected_boxes: Dict[int, np.ndarray] = {}
        seen_namespaces = set()
        stamp = msg.header.stamp if t_sim > 0.0 else self.get_clock().now().to_msg()

        if ids is not None and not self.reset_in_progress:
            for marker_corners, raw_id in zip(corners, ids.flatten()):
                marker_id = int(raw_id)
                if marker_id not in self.drone_map:
                    continue
                ns = self.drone_map[marker_id]
                pts_2d = marker_corners.reshape((4, 2)).astype(np.float64)
                detected_boxes[marker_id] = pts_2d

                filt = self.vision_filtered.get(ns)
                prev_pos = filt['pos'] if filt is not None else None
                reacquire = (filt is None) or (self.lost_frames.get(ns, 0) > 15)

                ok, base_world, yaw_w = self._solve_upright_pose(
                    pts_2d=pts_2d,
                    K=K,
                    cam_world=cam_world,
                    prev_pos=prev_pos,
                    allow_reacquire=reacquire,
                    marker_id=marker_id,
                )
                if not ok or base_world is None:
                    continue

                seen_namespaces.add(ns)

                # Confidence weight inversely proportional to radial lens distance
                cx, cy = pts_2d.mean(axis=0)
                d2 = ((cx - msg.width * 0.5) / (msg.width * 0.5)) ** 2 + (
                    (cy - msg.height * 0.5) / (msg.height * 0.5)
                ) ** 2
                fused_pos, fused_yaw = self._fuse_multi_camera(
                    marker_id, cam_idx, base_world, yaw_w, 1.0 / (0.20 + d2)
                )

                now_mono = time.monotonic()
                if filt is None or (now_mono - filt['t']) > 0.40 or reacquire:
                    est_pos = fused_pos
                    est_vel = np.zeros(3, dtype=np.float64)
                    est_yaw = fused_yaw
                else:
                    dt_v = max(1e-3, now_mono - filt['t'])
                    raw_vel = np.clip((fused_pos - filt['pos']) / dt_v, -3.0, 3.0)
                    est_pos = 0.72 * fused_pos + 0.28 * filt['pos']
                    est_vel = 0.25 * raw_vel + 0.75 * filt['vel']
                    prev_yaw = float(filt['yaw'])
                    yaw_diff = math.atan2(
                        math.sin(fused_yaw - prev_yaw),
                        math.cos(fused_yaw - prev_yaw),
                    )
                    est_yaw = (
                        math.atan2(
                            math.sin(prev_yaw + 0.35 * yaw_diff),
                            math.cos(prev_yaw + 0.35 * yaw_diff),
                        )
                        if abs(yaw_diff) < 0.45
                        else prev_yaw
                    )

                self.vision_filtered[ns] = {
                    'pos': est_pos,
                    'vel': est_vel,
                    'yaw': est_yaw,
                    't': now_mono,
                }
                self.lost_frames[ns] = 0
                if ns not in self.gt_poses:
                    self.z_histories[ns].append(float(est_pos[2]))

                self._emit_state(
                    drone_ns=ns,
                    stamp_msg=stamp,
                    pos=(float(est_pos[0]), float(est_pos[1]), float(est_pos[2])),
                    vel=(float(est_vel[0]), float(est_vel[1]), float(est_vel[2])),
                    yaw=est_yaw,
                    vision_only=True,
                )

        for ns in self.drone_map.values():
            if ns not in seen_namespaces:
                self.lost_frames[ns] = self.lost_frames.get(ns, 0) + 1

        if cam_idx == 0:
            self._record_frame_optics(
                gray=gray,
                ids_flat=ids.flatten() if ids is not None else None,
                corners_list=corners if ids is not None else None,
                is_hardware_usb=False,
            )

        if cam_idx == 0 and self.aruco_debug_pub.get_subscription_count() > 0:
            annotated = self._draw_camera_annotations(cam_idx, bgr, detected_boxes)
            self._publish_debug_image(annotated, stamp)

        if self.show_gui:
            with self.frame_lock:
                self.cam_frames[cam_idx] = (bgr, detected_boxes)

    def _clear_vision_state(self) -> None:
        self.cam_estimates.clear()
        self.vision_filtered.clear()
        self.target_setpoints.clear()
        for ns in self.lost_frames:
            self.lost_frames[ns] = 0
        for hist in self.z_histories.values():
            hist.clear()

    def trigger_sim_restart(self, randomize_spawns: bool = False) -> None:
        """Reset Gazebo world, optionally scatter drones on the floor, and reset ROS FSM."""
        if self.reset_in_progress:
            return
        self.reset_in_progress = True
        self.banner_text = (
            'RANDOMIZING SPAWNS & RESTARTING...'
            if randomize_spawns
            else 'RESTARTING SIMULATION...'
        )
        self.banner_until = time.monotonic() + 2.4
        self._clear_vision_state()
        self.reset_pub.publish(Empty())

        def _worker() -> None:
            try:
                subprocess.run(
                    [
                        'gz', 'service', '-s', f'/world/{self.world_name}/control',
                        '--reqtype', 'gz.msgs.WorldControl',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '2000',
                        '--req', 'reset: {all: true}, pause: false',
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )

                if randomize_spawns:
                    # Keep 4-drone scattered spawns inside the single centered camera footprint
                    xy_bound = 0.62 if self.num_drones == 4 else 0.95
                    min_sep = 0.55 if self.num_drones == 4 else 0.65
                    fallback_r = 0.58 if self.num_drones == 4 else 0.75
                    pts = []
                    for _ in range(self.num_drones):
                        for _ in range(80):
                            rx = round(random.uniform(-xy_bound, xy_bound), 2)
                            ry = round(random.uniform(-xy_bound, xy_bound), 2)
                            if all(math.hypot(rx - px, ry - py) >= min_sep for px, py in pts):
                                pts.append((rx, ry))
                                break
                        else:
                            ang = (2.0 * math.pi * len(pts)) / float(self.num_drones)
                            pts.append(
                                (round(fallback_r * math.cos(ang), 2), round(fallback_r * math.sin(ang), 2))
                            )

                    for idx, (rx, ry) in enumerate(pts):
                        ns = self.drone_map[idx]
                        yaw_r = round(random.uniform(-0.30, 0.30), 3)
                        qz = math.sin(0.5 * yaw_r)
                        qw = math.cos(0.5 * yaw_r)
                        req = (
                            f'name: "{ns}", '
                            f'position: {{x: {rx}, y: {ry}, z: 0.08}}, '
                            f'orientation: {{x: 0.0, y: 0.0, z: {qz:.4f}, w: {qw:.4f}}}'
                        )
                        subprocess.run(
                            [
                                'gz', 'service', '-s', f'/world/{self.world_name}/set_pose',
                                '--reqtype', 'gz.msgs.Pose',
                                '--reptype', 'gz.msgs.Boolean',
                                '--timeout', '1500',
                                '--req', req,
                            ],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            check=False,
                        )

                subprocess.run(
                    [
                        'gz', 'service', '-s', f'/world/{self.world_name}/control',
                        '--reqtype', 'gz.msgs.WorldControl',
                        '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '1500',
                        '--req', 'pause: false',
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    check=False,
                )
                time.sleep(0.15)
                self._clear_vision_state()
                self.global_last_sim_time = 0.0
                self.reset_pub.publish(Empty())
            finally:
                self.reset_in_progress = False

        threading.Thread(target=_worker, daemon=True).start()

    def _on_hud_mouse(self, event: int, x: int, y: int, _flags: int, _param) -> None:
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if self.btn_restart[0] <= x <= self.btn_restart[2] and self.btn_restart[1] <= y <= self.btn_restart[3]:
            self.trigger_sim_restart(randomize_spawns=False)
        elif self.btn_randomize[0] <= x <= self.btn_randomize[2] and self.btn_randomize[1] <= y <= self.btn_randomize[3]:
            self.trigger_sim_restart(randomize_spawns=True)
        elif self.btn_land[0] <= x <= self.btn_land[2] and self.btn_land[1] <= y <= self.btn_land[3]:
            self.banner_text = 'SMOOTH LANDING SEQUENCE INITIATED'
            self.banner_until = time.monotonic() + 2.2
            self.land_pub.publish(Empty())

    def _project_world_point(
        self, cam_idx: int, p_world: np.ndarray, width: int, height: int
    ) -> Optional[Tuple[int, int]]:
        K = self._get_camera_matrix(cam_idx, width, height)
        cam_w = self.cameras[cam_idx]['pos']
        p_opt = self.R_OPTICAL_WORLD @ (p_world - cam_w)
        if p_opt[2] <= 0.10:
            return None
        u = int(round(K[0, 0] * (p_opt[0] / p_opt[2]) + K[0, 2]))
        v = int(round(K[1, 1] * (p_opt[1] / p_opt[2]) + K[1, 2]))
        if 0 <= u < width and 0 <= v < height:
            return u, v
        return None

    def _render_hud(self) -> None:
        """Render interactive 1180x660 Overhead Camera & Circular Wave Telemetry HUD."""
        if cv2 is None:
            return
        canvas = np.full((660, 1180, 3), (22, 24, 29), dtype=np.uint8)
        palette = [
            (255, 190, 50),
            (90, 230, 120),
            (90, 140, 255),
            (50, 220, 255),
            (220, 120, 255),
            (120, 255, 220),
        ]

        with self.frame_lock:
            frames_snapshot = dict(self.cam_frames)

        # Left Pane: Single 4:3 centered feed for N==4, or stacked dual feeds for N!=4
        num_cams = max(1, len(self.cameras))
        pane_w = 620
        if num_cams == 1:
            cam_h = 465  # Exact 4:3 aspect ratio (620 x 465) without geometric distortion
            entry = frames_snapshot.get(0)
            if entry is None:
                view = np.full((cam_h, pane_w, 3), (36, 40, 48), dtype=np.uint8)
                cv2.putText(
                    view,
                    'Single Overhead Camera: awaiting feed...',
                    (30, cam_h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (180, 185, 195),
                    2,
                    cv2.LINE_AA,
                )
            else:
                raw_bgr, boxes = entry
                overlay = self._draw_camera_annotations(0, raw_bgr, boxes)
                view = cv2.resize(overlay, (pane_w, cam_h), interpolation=cv2.INTER_AREA)

            cam_pos = self.cameras[0]['pos'] if self.cameras else np.zeros(3)
            cv2.rectangle(view, (0, 0), (pane_w - 1, cam_h - 1), (85, 95, 110), 1)
            cv2.putText(
                view,
                f'Single Centered 10ft Cam ({cam_pos[0]:+.2f}, {cam_pos[1]:+.2f}, {cam_pos[2]:.2f}m)',
                (12, 26),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.56,
                (235, 240, 245),
                1,
                cv2.LINE_AA,
            )
            canvas[15 : 15 + cam_h, 15 : 15 + pane_w] = view

            # Single-camera mode summary strip below 4:3 viewport
            strip_y1, strip_y2 = 492, 640
            cv2.rectangle(canvas, (15, strip_y1), (15 + pane_w, strip_y2), (30, 34, 42), -1)
            cv2.rectangle(canvas, (15, strip_y1), (15 + pane_w, strip_y2), (75, 85, 100), 1)
            locked_cnt = sum(
                1
                for ns in self.drone_map.values()
                if ns in self.vision_filtered
                and (time.monotonic() - self.vision_filtered[ns]['t']) < 0.45
            )
            cv2.putText(
                canvas,
                f'4-Drone Single-Camera Arena Mode | ArUco Locks: {locked_cnt}/{self.num_drones}',
                (28, strip_y1 + 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (90, 230, 140) if locked_cnt == self.num_drones else (80, 195, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                canvas,
                'Reduced Orbit R = 0.60 m | Full-Crest Single-Lens Frustum Margin OK',
                (28, strip_y1 + 66),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (205, 212, 224),
                1,
                cv2.LINE_AA,
            )
            cv2.putText(
                canvas,
                'Topic: /overhead_camera/image -> /X3_i/vision/odom & /d1..d4_odom',
                (28, strip_y1 + 98),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (165, 175, 190),
                1,
                cv2.LINE_AA,
            )
        else:
            cam_h = 305
            for c_idx in range(min(2, num_cams)):
                y_top = 15 + c_idx * 315
                entry = frames_snapshot.get(c_idx)
                if entry is None:
                    view = np.full((cam_h, pane_w, 3), (36, 40, 48), dtype=np.uint8)
                    cv2.putText(
                        view,
                        f'Overhead Camera {c_idx + 1}: awaiting feed...',
                        (30, cam_h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (180, 185, 195),
                        2,
                        cv2.LINE_AA,
                    )
                else:
                    raw_bgr, boxes = entry
                    overlay = self._draw_camera_annotations(c_idx, raw_bgr, boxes)
                    view = cv2.resize(overlay, (pane_w, cam_h), interpolation=cv2.INTER_AREA)

                cam_pos = self.cameras[c_idx]['pos'] if c_idx < len(self.cameras) else np.zeros(3)
                cv2.rectangle(view, (0, 0), (pane_w - 1, cam_h - 1), (85, 95, 110), 1)
                cv2.putText(
                    view,
                    f'10ft Cam {c_idx + 1} ({cam_pos[0]:+.2f}, {cam_pos[1]:+.2f}, {cam_pos[2]:.2f}m)',
                    (12, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (235, 240, 245),
                    1,
                    cv2.LINE_AA,
                )
                canvas[y_top : y_top + cam_h, 15 : 15 + pane_w] = view

        # Right Pane (x = 650 .. 1165): Mission Header, Live Z-Wave Plot, Drone Cards, Buttons
        cv2.putText(
            canvas,
            'CIRCULAR ROTATING WAVE MONITOR',
            (655, 36),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.72,
            (245, 248, 255),
            2,
            cv2.LINE_AA,
        )
        state_col = (80, 225, 130) if self.fsm_state_str == 'CIRCULAR_WAVE' else (80, 195, 255)
        cv2.putText(
            canvas,
            f'FSM Stage: {self.fsm_state_str}',
            (655, 66),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            state_col,
            2,
            cv2.LINE_AA,
        )

        # Live Z-Wave Elevation History Graph
        gx1, gy1, gx2, gy2 = 655, 82, 1160, 235
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (34, 38, 46), -1)
        cv2.rectangle(canvas, (gx1, gy1), (gx2, gy2), (75, 85, 100), 1)
        cv2.putText(
            canvas,
            'Live Altitude Wave Profile Z(t) [0.0m - 2.0m]',
            (gx1 + 10, gy1 + 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (190, 198, 210),
            1,
            cv2.LINE_AA,
        )
        for mid, ns in self.drone_map.items():
            hist = list(self.z_histories[ns])
            if len(hist) >= 2:
                col = palette[mid % len(palette)]
                pts_z = []
                for k, zv in enumerate(hist):
                    px = gx1 + 8 + int((gx2 - gx1 - 16) * (k / max(1, 119)))
                    py = gy2 - 10 - int((gy2 - gy1 - 36) * np.clip(zv / 2.0, 0.0, 1.0))
                    pts_z.append([px, py])
                cv2.polylines(
                    canvas, [np.array(pts_z, dtype=np.int32)], False, col, 2, cv2.LINE_AA
                )

        # Per-drone telemetry cards
        card_y = 250
        card_h = max(56, min(78, 325 // max(1, self.num_drones)))
        for mid, ns in list(self.drone_map.items())[:5]:
            col = palette[mid % len(palette)]
            cy1 = card_y + mid * (card_h + 6)
            cy2 = cy1 + card_h
            cv2.rectangle(canvas, (655, cy1), (1160, cy2), (32, 36, 44), -1)
            cv2.rectangle(canvas, (655, cy1), (661, cy2), col, -1)

            vis_ok = (
                ns in self.vision_filtered
                and (time.monotonic() - self.vision_filtered[ns]['t']) < 0.45
            )
            p_act = (
                self.vision_filtered[ns]['pos']
                if vis_ok
                else self.gt_poses.get(ns, np.zeros(3))
            )
            p_des = self.target_setpoints.get(ns)
            err_str = (
                f'Err={np.linalg.norm(p_des - p_act):.3f}m'
                if p_des is not None
                else 'Err=--'
            )
            tag = 'AR-LOCK' if vis_ok else 'SIM-GT'
            cv2.putText(
                canvas,
                f'{ns} [{tag}]  Pos=({p_act[0]:+.2f}, {p_act[1]:+.2f}, {p_act[2]:.2f})m  {err_str}',
                (672, cy1 + card_h // 2 + 5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.47,
                (230, 235, 242),
                1,
                cv2.LINE_AA,
            )

        # Interactive Buttons: [RESTART (R)], [RANDOMIZE (N)], [LAND (L)]
        for rect, label, bg in (
            (self.btn_restart, 'RESTART (R)', (50, 125, 210)),
            (self.btn_randomize, 'RANDOMIZE (N)', (150, 95, 45)),
            (self.btn_land, 'LAND (L)', (55, 60, 175)),
        ):
            cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]), bg, -1)
            cv2.rectangle(canvas, (rect[0], rect[1]), (rect[2], rect[3]), (210, 215, 225), 1)
            cv2.putText(
                canvas,
                label,
                (rect[0] + 12, rect[1] + 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        if time.monotonic() < self.banner_until and self.banner_text:
            cv2.rectangle(canvas, (180, 295), (1000, 355), (25, 95, 195), -1)
            cv2.rectangle(canvas, (180, 295), (1000, 355), (255, 255, 255), 2)
            cv2.putText(
                canvas,
                self.banner_text,
                (215, 333),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.72,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )

        try:
            if not self.gui_initialized:
                cv2.namedWindow(self.gui_window_name, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(self.gui_window_name, 1180, 660)
                cv2.setMouseCallback(self.gui_window_name, self._on_hud_mouse)
                self.gui_initialized = True
            cv2.imshow(self.gui_window_name, canvas)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('r'), ord('R')):
                self.trigger_sim_restart(randomize_spawns=False)
            elif key in (ord('n'), ord('N')):
                self.trigger_sim_restart(randomize_spawns=True)
            elif key in (ord('l'), ord('L')):
                self.banner_text = 'SMOOTH LANDING SEQUENCE INITIATED'
                self.banner_until = time.monotonic() + 2.2
                self.land_pub.publish(Empty())
        except cv2.error:
            self.show_gui = False

    def _update_and_publish(self) -> None:
        stamp_msg = self.get_clock().now().to_msg()
        if self.use_mock:
            self._publish_mock_step(stamp_msg)
        else:
            self._process_usb_camera_frame(stamp_msg)

    def _publish_mock_step(self, stamp_msg) -> None:
        """Publish synthetic ground, fault-injected, or closed-loop responder odometry."""
        tau_resp = 0.06
        alpha = min(1.0, self.dt / tau_resp)

        for ns, state in self.mock_states.items():
            fault_mode = self.mock_fault_modes.get(ns)
            if fault_mode == 'drop_odom' or ns in self.mock_tumble_vanished:
                continue

            prev_pos = state['pos'].copy()
            if self.estop_active:
                new_z = max(0.05, float(prev_pos[2]) - 1.5 * self.dt)
                vz = (new_z - float(prev_pos[2])) / self.dt
                state['pos'][2] = new_z
                state['vel'] = np.array([0.0, 0.0, vz], dtype=float)
            elif fault_mode == 'ignore_kill' or ns in self.mock_ignore_kill_drones:
                if ns in self.mock_confirmed_grounded:
                    new_z = max(0.05, float(prev_pos[2]) - 1.5 * self.dt)
                    vz = (new_z - float(prev_pos[2])) / self.dt
                    state['pos'][2] = new_z
                    state['vel'] = np.array([0.0, 0.0, vz], dtype=float)
                else:
                    # Ignore kill/target updates; hold mid-air so Branch C -> OBSTACLE_HOLD triggers
                    if float(prev_pos[2]) < 0.50:
                        state['pos'][2] = 1.30
                    state['vel'] = np.zeros(3, dtype=float)
            elif ns in self.evicted_drones and fault_mode == 'tumble_kill':
                # Tumble kill: fall at vz=-1.2 m/s until z <= 0.90 m, then lose overhead ArUco lock
                new_z = float(prev_pos[2]) - 1.2 * self.dt
                state['pos'][2] = max(0.05, new_z)
                state['vel'] = np.array([0.0, 0.0, -1.2], dtype=float)
                if new_z <= 0.90:
                    self.mock_tumble_vanished.add(ns)
            elif ns in self.evicted_drones:
                new_z = max(0.05, float(prev_pos[2]) - 1.5 * self.dt)
                vz = (new_z - float(prev_pos[2])) / self.dt
                state['pos'][2] = new_z
                state['vel'] = np.array([0.0, 0.0, vz], dtype=float)
            elif ns in self.mock_landed_drones:
                state['vel'] = np.zeros(3, dtype=float)
            elif fault_mode == 'freeze_pose':
                state['vel'] = np.zeros(3, dtype=float)
            elif self.simulate_motion and ns in self.target_setpoints:
                goal = self.target_setpoints[ns]
                new_pos = prev_pos + alpha * (goal - prev_pos)
                vel = (new_pos - prev_pos) / self.dt
                state['pos'] = new_pos
                state['vel'] = vel
            else:
                state['vel'] = np.zeros(3, dtype=float)

            pos = state['pos']
            vel = state['vel']
            self._emit_state(
                drone_ns=ns,
                stamp_msg=stamp_msg,
                pos=(float(pos[0]), float(pos[1]), float(pos[2])),
                vel=(float(vel[0]), float(vel[1]), float(vel[2])),
                yaw=0.0,
                vision_only=False,
            )

    def _process_usb_camera_frame(self, stamp_msg) -> None:
        """Detect ArUco markers from a physical USB camera and emit odometry."""
        if self.cap is None:
            return
        ret, frame = self.cap.read()
        if not ret:
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if len(frame.shape) == 3 else frame
        if self.detector is not None:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.detector_params
            )

        ids_flat_opt = ids.flatten() if ids is not None else None
        if ids is None:
            self._record_frame_optics(
                gray=gray,
                ids_flat=None,
                corners_list=None,
                is_hardware_usb=True,
            )
            return

        h, w = frame.shape[:2]
        origin_x, origin_y = float(w) * 0.5, float(h) * 0.5
        ids_flat = ids_flat_opt

        if self.origin_tag_id in ids_flat:
            idx_100 = int(np.where(ids_flat == self.origin_tag_id)[0][0])
            pts_100 = corners[idx_100][0]
            origin_x = float(pts_100[:, 0].mean())
            origin_y = float(pts_100[:, 1].mean())

        for idx, marker_id in enumerate(ids_flat):
            mid = int(marker_id)
            if mid not in self.drone_map:
                continue
            ns = self.drone_map[mid]
            pts = corners[idx][0].astype(np.float64)

            if self.calibrated_K is not None:
                cam_z = np.array([0.0, 0.0, 3.048], dtype=np.float64)
                ok, base_w, yaw_w = self._solve_upright_pose(
                    pts_2d=pts,
                    K=self.calibrated_K,
                    cam_world=cam_z,
                    prev_pos=None,
                    allow_reacquire=True,
                    marker_id=mid,
                )
                if ok and base_w is not None:
                    self._emit_state(
                        drone_ns=ns,
                        stamp_msg=stamp_msg,
                        pos=(float(base_w[0]), float(base_w[1]), float(base_w[2])),
                        vel=(0.0, 0.0, 0.0),
                        yaw=yaw_w,
                        vision_only=False,
                    )
                    continue

            cx = float(pts[:, 0].mean()) - origin_x
            cy = float(pts[:, 1].mean()) - origin_y

            metric_x = cx / self.pixels_per_meter
            metric_y = -cy / self.pixels_per_meter
            dx = float(pts[1, 0] - pts[0, 0])
            dy = float(pts[1, 1] - pts[0, 1])
            yaw = math.atan2(-dy, dx)
            self._last_cam_rpy_deg[mid] = (0.0, 0.0, math.degrees(yaw))

            self._emit_state(
                drone_ns=ns,
                stamp_msg=stamp_msg,
                pos=(metric_x, metric_y, 0.0),
                vel=(0.0, 0.0, 0.0),
                yaw=yaw,
                vision_only=False,
            )

        self._record_frame_optics(
            gray=gray,
            ids_flat=ids_flat,
            corners_list=corners,
            is_hardware_usb=True,
        )

    def _emit_state(
        self,
        drone_ns: str,
        stamp_msg,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        yaw: float,
        vision_only: bool = False,
    ) -> None:
        """Publish time-stamped Odometry (vision, optional sim, and /dN_odom) and PoseStamped."""
        q = euler_to_quaternion(0.0, 0.0, yaw)

        odom_msg = Odometry()
        odom_msg.header.stamp = stamp_msg
        odom_msg.header.frame_id = 'world'
        odom_msg.child_frame_id = f'{drone_ns}/base_link'

        odom_msg.pose.pose.position.x = pos[0]
        odom_msg.pose.pose.position.y = pos[1]
        odom_msg.pose.pose.position.z = pos[2]
        odom_msg.pose.pose.orientation = q
        odom_msg.pose.covariance = list(self.pose_cov)

        odom_msg.twist.twist.linear.x = vel[0]
        odom_msg.twist.twist.linear.y = vel[1]
        odom_msg.twist.twist.linear.z = vel[2]
        odom_msg.twist.covariance = list(self.twist_cov)

        if not vision_only and drone_ns in self.odom_publishers:
            self.odom_publishers[drone_ns].publish(odom_msg)
        self.vision_odom_publishers[drone_ns].publish(odom_msg)
        if drone_ns in self.pluto_odom_publishers:
            self.pluto_odom_publishers[drone_ns].publish(odom_msg)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp_msg
        pose_msg.header.frame_id = 'world'
        pose_msg.pose = odom_msg.pose.pose
        self.pose_publishers[drone_ns].publish(pose_msg)

    def destroy_node(self) -> None:
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        if self.gui_initialized and cv2 is not None:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        super().destroy_node()


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = ArucoOdometryBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
