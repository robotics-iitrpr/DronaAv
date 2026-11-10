#!/usr/bin/env python3
"""
Overhead Ceiling Camera (10 ft / 3.048m) ArUco Vision Localizer, Live HUD & GUI Reset Controller.
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.

Features:
1. 10ft Ceiling Camera ArUco 6-DoF 3D Pose + Velocity Estimation (`/aruco/drone_{i}/odometry`).
2. Live 1000x640 OpenCV Monitor Window showing:
   - Left Pane:  10ft Camera Feed + Desired Target Bullseyes + Current ArUco Boxes + Drift Arrows.
   - Right Pane: Interactive [RESTART (R)] & [RANDOMIZE (N)] GUI Buttons,
                 Live Side-Elevation Z-Wave Plot, and Per-Drone Telemetry Cards.
3. Also detects Gazebo's built-in '|<<' Reset button (simulation clock rollback) and resets
   the entire ROS 2 swarm control pipeline automatically without restarting the terminal!
"""

import math
import time
import random
import threading
import subprocess
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Vector3, Quaternion


class ArucoVisionLocalizer(Node):
    def __init__(self):
        super().__init__('aruco_vision_localizer')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('ceiling_height_m', 3.048)   # 10 feet = 3.048 meters
        self.declare_parameter('marker_size_m', 0.330)      # 33 cm black ArUco border on X3 top plate
        self.declare_parameter('marker_z_offset_m', 0.065)  # 6.5 cm above X3/base_link origin
        self.declare_parameter('show_gui', True)

        self.num_drones = self.get_parameter('num_drones').value
        self.ceiling_height = self.get_parameter('ceiling_height_m').value
        self.marker_size = self.get_parameter('marker_size_m').value
        self.marker_z_offset = self.get_parameter('marker_z_offset_m').value
        self.show_gui = self.get_parameter('show_gui').value

        half_l = self.marker_size / 2.0
        self.obj_pts = np.array([
            [ half_l,  half_l, 0.0],
            [ half_l, -half_l, 0.0],
            [-half_l, -half_l, 0.0],
            [-half_l,  half_l, 0.0],
        ], dtype=np.float64)

        self.p_cam_w = np.array([0.0, 0.0, self.ceiling_height], dtype=np.float64)
        self.R_w_c = np.array([
            [ 0.0, -1.0,  0.0],
            [-1.0,  0.0,  0.0],
            [ 0.0,  0.0, -1.0],
        ], dtype=np.float64)
        self.R_c_w = self.R_w_c.T

        w_def, h_def, fov_def = 640.0, 640.0, 2.05
        fx_def = (w_def / 2.0) / math.tan(fov_def / 2.0)
        self.K = np.array([
            [fx_def,    0.0, w_def / 2.0],
            [   0.0, fx_def, h_def / 2.0],
            [   0.0,    0.0,         1.0],
        ], dtype=np.float64)
        self.dist_coeffs = np.zeros(5, dtype=np.float64)

        self.use_new_aruco_api = hasattr(cv2.aruco, 'ArucoDetector')
        if self.use_new_aruco_api:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters()
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.aruco_params = cv2.aruco.DetectorParameters_create()
            self.aruco_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX

        self.create_subscription(CameraInfo, '/overhead_camera/camera_info', self.camera_info_cb, 10)
        self.create_subscription(Image, '/overhead_camera/image_raw', self.image_cb, 10)
        self.reset_pub = self.create_publisher(Empty, '/swarm/reset', 10)

        self.desired_poses = {}
        self.gt_poses = {}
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
            self.odom_pubs[i] = self.create_publisher(Odometry, f'/aruco/drone_{i}/odometry', 10)

        self.debug_img_pub = self.create_publisher(Image, '/overhead_camera/aruco_debug', 5)

        self.filtered_poses = {}
        self.filtered_vels = {}
        self.latest_corners = {}
        self.last_sim_times = {}
        self.global_last_sim_time = 0.0
        self.latest_bgr_frame = None
        self.reset_in_progress = False
        self.banner_flash_until = 0.0
        self.banner_text = ''

        # Button rectangles (x1, y1, x2, y2) in 1000x640 HUD coordinates
        self.btn_restart = (656, 10, 816, 44)
        self.btn_randomize = (824, 10, 984, 44)
        self.mouse_callback_registered = False

        self.gui_available = bool(self.show_gui)
        self.window_name = 'Drona Swarm Monitor | 10ft Overhead Camera & Desired vs Current Overlay'

        self.frame_count = 0
        self.log_timer = self.create_timer(1.5, self.log_status_cb)
        if self.gui_available:
            self.gui_timer = self.create_timer(0.05, self.gui_render_cb)

        self.get_logger().info(
            'ArUco Overhead Vision Localizer & Interactive Reset GUI active! '
            'Click [RESTART (R)] or [RANDOMIZE (N)] in the monitor window anytime.'
        )

    def _clear_local_filter_state(self):
        self.filtered_poses.clear()
        self.filtered_vels.clear()
        self.latest_corners.clear()
        self.last_sim_times.clear()
        self.desired_poses.clear()

    def trigger_sim_restart(self, randomize_spawns: bool = False):
        """Non-blocking GUI restart (resets Gazebo physics + optionally randomizes drone spawns + resets ROS nodes)."""
        if self.reset_in_progress:
            return
        self.reset_in_progress = True
        self.banner_text = 'RANDOMIZING SPAWNS & RESTARTING...' if randomize_spawns else 'RESTARTING SIMULATION...'
        self.banner_flash_until = time.time() + 2.2

        # Immediately notify controller & trajectory generator to idle motors & clear state
        self._clear_local_filter_state()
        self.reset_pub.publish(Empty())

        def _worker():
            try:
                # 1. Reset Gazebo world (zeroes all velocities, rotor speeds, and resets models)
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

                # 2. If Randomize requested, sample 4 well-separated scattered ground positions inside 10ft camera FOV
                if randomize_spawns:
                    pts = []
                    for _ in range(self.num_drones):
                        for _attempt in range(80):
                            rx = round(random.uniform(-1.35, 1.35), 2)
                            ry = round(random.uniform(-1.95, 1.95), 2)
                            if all(math.hypot(rx - px, ry - py) >= 0.90 for px, py in pts):
                                pts.append((rx, ry))
                                break
                        else:
                            pts.append((-1.2 + 0.8 * len(pts), -1.5 + 1.0 * len(pts)))

                    for idx, (rx, ry) in enumerate(pts):
                        yaw_rand = round(random.uniform(-0.35, 0.35), 3)
                        qz = math.sin(0.5 * yaw_rand)
                        qw = math.cos(0.5 * yaw_rand)
                        req_str = (
                            f'name: "drone_{idx}", '
                            f'position: {{x: {rx}, y: {ry}, z: 0.10}}, '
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

                # 3. Ensure Gazebo physics is unpaused and broadcast fresh ROS swarm reset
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
                self.reset_pub.publish(Empty())
                self.get_logger().info(
                    '>>> Simulation restarted via GUI!' + (' (New random ground positions)' if randomize_spawns else '')
                )
            finally:
                self.reset_in_progress = False

        threading.Thread(target=_worker, daemon=True).start()

    def on_mouse_click(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        x1, y1, x2, y2 = self.btn_restart
        if x1 <= x <= x2 and y1 <= y <= y2:
            self.trigger_sim_restart(randomize_spawns=False)
            return
        rx1, ry1, rx2, ry2 = self.btn_randomize
        if rx1 <= x <= rx2 and ry1 <= y <= ry2:
            self.trigger_sim_restart(randomize_spawns=True)

    def camera_info_cb(self, msg: CameraInfo):
        if len(msg.k) == 9 and msg.k[0] > 0:
            self.K = np.array(msg.k, dtype=np.float64).reshape((3, 3))
        if len(msg.d) > 0:
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)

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

    def image_cb(self, msg: Image):
        if msg.width == 0 or msg.height == 0:
            return

        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        # Detect if user clicked Gazebo's native '|<<' Reset button (simulation clock rolled back)
        if self.global_last_sim_time > 1.0 and t_sim < self.global_last_sim_time - 0.5 and not self.reset_in_progress:
            self.get_logger().info('Detected Gazebo World Reset! Resetting ROS 2 Swarm nodes...')
            self._clear_local_filter_state()
            self.reset_pub.publish(Empty())
            self.banner_text = 'GAZEBO RESET DETECTED - RESTARTING MISSION'
            self.banner_flash_until = time.time() + 2.0
            # Ensure Gazebo unpauses if Gazebo's reset button paused physics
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

        self.global_last_sim_time = t_sim

        channels = max(1, len(msg.data) // (msg.width * msg.height))
        frame = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, channels))

        if channels == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
            self.latest_bgr_frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        else:
            gray = frame[:, :, 0]
            self.latest_bgr_frame = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

        if self.reset_in_progress:
            return

        if self.use_new_aruco_api:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        self.frame_count += 1
        detected_now = {}

        if ids is not None and len(ids) > 0:
            fx, fy = self.K[0, 0], self.K[1, 1]
            cx_k, cy_k = self.K[0, 2], self.K[1, 2]

            for corner_arr, marker_id_arr in zip(corners, ids):
                marker_id = int(marker_id_arr[0])
                if marker_id < 0 or marker_id >= self.num_drones:
                    continue

                img_pts = corner_arr[0].astype(np.float64)
                detected_now[marker_id] = img_pts

                xn = (img_pts[:, 0] - cx_k) / fx
                yn = (img_pts[:, 1] - cy_k) / fy
                area_n = 0.5 * abs(np.dot(xn, np.roll(yn, -1)) - np.dot(yn, np.roll(xn, -1)))
                if area_n < 1e-6:
                    continue

                z_cam_seed = (self.marker_size * 0.985) / math.sqrt(area_n)
                cx_n = float(np.mean(xn))
                cy_n = float(np.mean(yn))

                dx_n = 0.5 * (xn[0] + xn[1]) - 0.5 * (xn[2] + xn[3])
                dy_n = 0.5 * (yn[0] + yn[1]) - 0.5 * (yn[2] + yn[3])
                yaw_seed = math.atan2(-dx_n, -dy_n)

                c_y, s_y = math.cos(yaw_seed), math.sin(yaw_seed)
                R_w_b_seed = np.array([[c_y, -s_y, 0.0], [s_y, c_y, 0.0], [0.0, 0.0, 1.0]])
                R_c_m_seed = self.R_c_w @ R_w_b_seed
                rvec_seed, _ = cv2.Rodrigues(R_c_m_seed)
                tvec_seed = np.array([[cx_n * z_cam_seed], [cy_n * z_cam_seed], [z_cam_seed]], dtype=np.float64)

                ok, rvec, tvec = cv2.solvePnP(
                    self.obj_pts,
                    img_pts,
                    self.K,
                    self.dist_coeffs,
                    rvec=rvec_seed.copy(),
                    tvec=tvec_seed.copy(),
                    useExtrinsicGuess=True,
                    flags=cv2.SOLVEPNP_ITERATIVE
                )

                if ok and abs(float(tvec[2, 0]) - z_cam_seed) < 0.12:
                    R_c_m, _ = cv2.Rodrigues(rvec)
                    R_w_b = self.R_w_c @ R_c_m
                    p_marker_w = self.p_cam_w + self.R_w_c @ tvec.flatten()
                    p_raw = p_marker_w - R_w_b @ np.array([0.0, 0.0, self.marker_z_offset])
                    yaw = math.atan2(R_w_b[1, 0], R_w_b[0, 0])
                else:
                    p_raw = np.array([
                        -cy_n * z_cam_seed,
                        -cx_n * z_cam_seed,
                        self.ceiling_height - z_cam_seed - self.marker_z_offset
                    ])
                    yaw = yaw_seed

                if marker_id in self.filtered_poses and marker_id in self.last_sim_times:
                    dt_sim = t_sim - self.last_sim_times[marker_id]
                    prev_pos = self.filtered_poses[marker_id]
                    step_vec = p_raw - prev_pos
                    step_norm = np.linalg.norm(step_vec)
                    if step_norm > 0.25:
                        p_raw = prev_pos + step_vec * (0.25 / step_norm)

                    pos_filt = 0.72 * p_raw + 0.28 * prev_pos
                    if 0.005 < dt_sim < 0.5:
                        raw_vel = (pos_filt - prev_pos) / dt_sim
                        vel_filt = 0.35 * raw_vel + 0.65 * self.filtered_vels[marker_id]
                    else:
                        vel_filt = self.filtered_vels[marker_id]
                else:
                    pos_filt = p_raw
                    vel_filt = np.zeros(3)

                self.filtered_poses[marker_id] = pos_filt
                self.filtered_vels[marker_id] = vel_filt
                self.last_sim_times[marker_id] = t_sim

                odom_msg = Odometry()
                odom_msg.header.stamp = msg.header.stamp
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

        self.latest_corners = detected_now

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
        else:
            cam_view = np.full((cam_h, cam_w, 3), 35, dtype=np.uint8)
            cv2.putText(
                cam_view, 'Waiting for 10ft Overhead Camera Feed...',
                (105, 320), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (180, 200, 220), 2, cv2.LINE_AA
            )

        # 1. Target Line Reference (X = 0.0, Y in [-1.75, +1.75] at hover height 1.0m)
        p_line_a = self.project_world_to_pixel(np.array([0.0, -1.75, 1.0 + self.marker_z_offset]))
        p_line_b = self.project_world_to_pixel(np.array([0.0,  1.75, 1.0 + self.marker_z_offset]))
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
                p_des_plate = self.desired_poses[i] + np.array([0.0, 0.0, self.marker_z_offset])
                uv_des = self.project_world_to_pixel(p_des_plate)

            if i in self.filtered_poses:
                p_cur_plate = self.filtered_poses[i] + np.array([0.0, 0.0, self.marker_z_offset])
                uv_cur = self.project_world_to_pixel(p_cur_plate)

            if uv_cur is not None and uv_des is not None:
                dist_px = math.hypot(uv_des[0] - uv_cur[0], uv_des[1] - uv_cur[1])
                if dist_px > 3.0:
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
                pts_i = self.latest_corners[i].astype(np.int32)
                cv2.polylines(cam_view, [pts_i], True, (60, 255, 80), 2, cv2.LINE_AA)

            if uv_cur is not None:
                cx, cy = uv_cur
                cv2.circle(cam_view, (cx, cy), 5, (40, 255, 60), -1, cv2.LINE_AA)
                cv2.circle(cam_view, (cx, cy), 7, (10, 80, 10), 1, cv2.LINE_AA)
                cv2.putText(
                    cam_view, f'Cur D{i}', (cx + 12, cy + 16),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (80, 255, 100), 1, cv2.LINE_AA
                )

        # Top Legend Bar on Camera View
        overlay_bar = cam_view.copy()
        cv2.rectangle(overlay_bar, (8, 8), (632, 42), (18, 20, 26), -1)
        cam_view = cv2.addWeighted(overlay_bar, 0.72, cam_view, 0.28, 0)
        cv2.putText(
            cam_view, '10ft CEILING CAMERA', (18, 30),
            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (240, 245, 255), 1, cv2.LINE_AA
        )
        cv2.circle(cam_view, (245, 25), 7, (255, 225, 0), 2, cv2.LINE_AA)
        cv2.putText(cam_view, 'Desired Pos', (258, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 235, 80), 1, cv2.LINE_AA)
        cv2.circle(cam_view, (375, 25), 5, (60, 255, 80), -1, cv2.LINE_AA)
        cv2.putText(cam_view, 'Current (ArUco)', (388, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 255, 100), 1, cv2.LINE_AA)
        cv2.line(cam_view, (522, 25), (542, 25), (0, 140, 255), 2, cv2.LINE_AA)
        cv2.putText(cam_view, 'Drift Vec', (548, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 180, 255), 1, cv2.LINE_AA)

        # Status Toast Banner when Restarting
        if time.time() < self.banner_flash_until and self.banner_text:
            cv2.rectangle(cam_view, (110, 292), (530, 338), (20, 95, 45), -1)
            cv2.rectangle(cam_view, (110, 292), (530, 338), (90, 255, 130), 2)
            cv2.putText(
                cam_view, self.banner_text, (130, 321),
                cv2.FONT_HERSHEY_SIMPLEX, 0.54, (245, 255, 245), 2, cv2.LINE_AA
            )

        hud[:, :cam_w] = cam_view
        cv2.line(hud, (cam_w, 0), (cam_w, cam_h), (70, 80, 95), 2)

        # 3. Interactive GUI Buttons at Top of Right Panel
        bx1, by1, bx2, by2 = self.btn_restart
        rx1, ry1, rx2, ry2 = self.btn_randomize
        btn1_col = (45, 125, 65) if not self.reset_in_progress else (60, 65, 70)
        btn2_col = (135, 85, 40) if not self.reset_in_progress else (60, 65, 70)

        cv2.rectangle(hud, (bx1, by1), (bx2, by2), btn1_col, -1)
        cv2.rectangle(hud, (bx1, by1), (bx2, by2), (100, 220, 130), 1)
        cv2.putText(
            hud, 'RESTART SIM (R)', (bx1 + 14, by1 + 22),
            cv2.FONT_HERSHEY_SIMPLEX, 0.46, (245, 255, 245), 1, cv2.LINE_AA
        )

        cv2.rectangle(hud, (rx1, ry1), (rx2, ry2), btn2_col, -1)
        cv2.rectangle(hud, (rx1, ry1), (rx2, ry2), (245, 175, 95), 1)
        cv2.putText(
            hud, 'RANDOMIZE (N)', (rx1 + 18, ry1 + 22),
            cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 245, 235), 1, cv2.LINE_AA
        )

        # 4. Side-Elevation Wave Plot (y = 70..240)
        px0, py0, pw, ph = cam_w + 16, 70, panel_w - 32, 170
        cv2.putText(
            hud, 'SIDE ELEVATION: Z-WAVE (Y vs Z)', (px0, 62),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 230, 245), 1, cv2.LINE_AA
        )
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (36, 40, 48), -1)
        cv2.rectangle(hud, (px0, py0), (px0 + pw, py0 + ph), (75, 85, 105), 1)

        def yz_to_plot(y_val: float, z_val: float):
            u_p = px0 + 18 + int(((y_val + 2.4) / 4.8) * (pw - 36))
            v_p = py0 + ph - 14 - int((min(1.65, max(-0.05, z_val)) / 1.6) * (ph - 26))
            return u_p, v_p

        _, vh = yz_to_plot(0.0, 1.0)
        _, vg = yz_to_plot(0.0, 0.0)
        cv2.line(hud, (px0 + 8, vg), (px0 + pw - 8, vg), (90, 95, 110), 1)
        cv2.line(hud, (px0 + 8, vh), (px0 + pw - 8, vh), (80, 100, 120), 1)
        cv2.putText(hud, '1.0m', (px0 + 4, vh - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (140, 165, 190), 1, cv2.LINE_AA)
        cv2.putText(hud, '0.0m', (px0 + 4, vg - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (130, 135, 150), 1, cv2.LINE_AA)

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
                cv2.circle(hud, (ud, vd), 8, (255, 225, 0), 2, cv2.LINE_AA)
            if i in self.filtered_poses:
                cp = self.filtered_poses[i]
                uc, vc = yz_to_plot(cp[1], cp[2])
                if i in self.desired_poses:
                    dp = self.desired_poses[i]
                    ud, vd = yz_to_plot(dp[1], dp[2])
                    cv2.line(hud, (uc, vc), (ud, vd), (0, 140, 255), 1, cv2.LINE_AA)
                cv2.circle(hud, (uc, vc), 5, (60, 255, 80), -1, cv2.LINE_AA)
                cv2.putText(
                    hud, f'D{i}', (uc - 8, vc - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.36, (180, 255, 190), 1, cv2.LINE_AA
                )

        # 5. Per-Drone Telemetry Cards (y = 268..628)
        cv2.putText(
            hud, 'SWARM TELEMETRY (DESIRED vs ARUCO)', (px0, 260),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 230, 245), 1, cv2.LINE_AA
        )

        card_y0 = 270
        card_h = 84
        for i in range(self.num_drones):
            cy_top = card_y0 + i * (card_h + 5)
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
                    err_str = f'Err: {err_3d:4.1f} cm'
                    if err_3d < 10.0:
                        err_col = (80, 255, 110)
                    elif err_3d < 30.0:
                        err_col = (60, 220, 255)
                    else:
                        err_col = (60, 140, 255)

            vis_acc_str = ''
            if i in self.filtered_poses and i in self.gt_poses:
                vacc = np.linalg.norm(self.filtered_poses[i] - self.gt_poses[i]) * 100.0
                vis_acc_str = f'ArUco err: {vacc:.1f}cm'

            cv2.putText(
                hud, f'DRONE {i} (ArUco ID {i})', (px0 + 10, cy_top + 19),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 245, 255), 1, cv2.LINE_AA
            )
            cv2.putText(
                hud, err_str, (px0 + pw - 108, cy_top + 19),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, err_col, 1, cv2.LINE_AA
            )
            cv2.putText(
                hud, des_str, (px0 + 10, cy_top + 42),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 230, 90), 1, cv2.LINE_AA
            )
            cv2.putText(
                hud, cur_str, (px0 + 10, cy_top + 63),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (100, 255, 120), 1, cv2.LINE_AA
            )
            if vis_acc_str:
                cv2.putText(
                    hud, vis_acc_str, (px0 + pw - 118, cy_top + 77),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, (155, 170, 190), 1, cv2.LINE_AA
                )

        return hud

    def gui_render_cb(self):
        if not self.gui_available:
            return
        try:
            hud = self.build_hud_image()
            cv2.imshow(self.window_name, hud)
            if not self.mouse_callback_registered:
                cv2.setMouseCallback(self.window_name, self.on_mouse_click)
                self.mouse_callback_registered = True

            key = cv2.waitKey(1) & 0xFF
            if key in (ord('r'), ord('R')):
                self.trigger_sim_restart(randomize_spawns=False)
            elif key in (ord('n'), ord('N')):
                self.trigger_sim_restart(randomize_spawns=True)

            if self.debug_img_pub.get_subscription_count() > 0:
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
        except Exception as exc:
            self.get_logger().warn(f'Disabling OpenCV GUI window ({exc})')
            self.gui_available = False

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
                if i in self.gt_poses:
                    err_cm = np.linalg.norm(est - self.gt_poses[i]) * 100.0
                    items.append(f'D{i}:({est[0]:.2f},{est[1]:.2f},{est[2]:.2f}m | err={err_cm:.1f}cm)')
                else:
                    items.append(f'D{i}:({est[0]:.2f},{est[1]:.2f},{est[2]:.2f}m)')
            else:
                items.append(f'D{i}:LOST')

        self.get_logger().info(f'[10ft Overhead ArUco Vision]: {" | ".join(items)}')

    def destroy_node(self):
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
