import sys
import time
import argparse
import numpy as np
import cv2
from collections import deque
import mujoco

# ==========================================
# SHARED SWARM, CAMERA & HARDWARE CONSTANTS
# ==========================================
NUM_DRONES = 4
CAM_HEIGHT = 2.7432        # Overhead ceiling camera height (m) [9 ft]
CAM_FOVY = 42            # Camera vertical FOV (deg)
IMG_WIDTH = 1920           # 1080p resolves 7.0cm markers cleanly from 2.743m height
IMG_HEIGHT = 1080

TEX_SIZE_PX = 256          # Total ArUco texture size (px)
BORDER_PX = 16             # Crisp white quiet-zone border (px)
PLATE_FULL_SIZE = 0.04    # Realistic 7.0cm x 7.0cm plate on Pluto 1.2 (m)
PLATE_HALF_SIZE = PLATE_FULL_SIZE / 2.0
MARKER_INNER_SIZE = PLATE_FULL_SIZE * ((TEX_SIZE_PX - 2 * BORDER_PX) / TEX_SIZE_PX)

DRONE_MASS = 0.058         # Pluto 1.2 (56g) + lightweight 7cm ArUco card (~2g)
GRAVITY = 9.81
ARM_XY = 0.045             # Motor X/Y distance from center of mass (m)
MAX_MOTOR_THRUST = 0.24    # ~24.5g max thrust per brushed motor
MOTOR_TAU = 0.025          # 25 ms brushed coreless motor spool-up time constant (s)
YAW_TORQUE_COEFF = 0.015   # Propeller drag-to-lift torque ratio (m)
PROP_RADIUS = 0.0275        # Propeller radius (m), used for ground effect

ORBIT_RADIUS = 0.50        # Circle radius (m)
ORBIT_OMEGA = 0.70         # Angular velocity (rad/s)
ORBIT_Z_CENTER = 0.8       # Circle nominal altitude (m)
ORBIT_Z_AMP = 0.14         # Vertical sine wave amplitude (m)
WAVES_PER_LAP = 5          # Vertical oscillations per 360 deg lap
RAMP_TIME = 4.0            # Takeoff / formation blend time (s)
METRICS_START = 6.0        # Start logging tracking error after this time (s)

# Toggle real-world hardware disturbances (voltage sag, ground effect, IMU + camera noise)
ENABLE_REAL_DISTURBANCES = True

# 4 Drones spawned directly on the circle perimeter (0, 90, 180, 270 deg)
DRONE_CONFIGS = [
    {"id": 0, "name": "pluto_0", "rgba": "0.1 0.6 1.0 1.0", "spawn": ( ORBIT_RADIUS,  0.00,         0.015), "phase": 0.0},
    {"id": 1, "name": "pluto_1", "rgba": "0.1 0.9 0.3 1.0", "spawn": ( 0.00,          ORBIT_RADIUS, 0.015), "phase": 0.5 * np.pi},
    {"id": 2, "name": "pluto_2", "rgba": "1.0 0.5 0.1 1.0", "spawn": (-ORBIT_RADIUS,  0.00,         0.015), "phase": np.pi},
    {"id": 3, "name": "pluto_3", "rgba": "0.8 0.2 0.9 1.0", "spawn": ( 0.00,         -ORBIT_RADIUS, 0.015), "phase": 1.5 * np.pi},
]


# ==========================================
# 1. GENERATE ARUCO TAG TEXTURES (IDs 0..3)
# ==========================================
def create_aruco_texture(aruco_id, size_px=TEX_SIZE_PX, border_px=BORDER_PX):
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    inner_px = size_px - 2 * border_px
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, aruco_id, inner_px)
    bordered = cv2.copyMakeBorder(
        marker_img, border_px, border_px, border_px, border_px,
        cv2.BORDER_CONSTANT, value=255
    )
    return cv2.cvtColor(bordered, cv2.COLOR_GRAY2RGB)


# ==========================================
# 2. BUILD 4-DRONE SWARM MJCF MODEL (PERIMETER SPAWN)
# ==========================================
def build_swarm_mjcf():
    textures_xml = ""
    materials_xml = ""
    bodies_xml = ""

    for cfg in DRONE_CONFIGS:
        did = cfg["id"]
        sx, sy, sz = cfg["spawn"]
        rgba = cfg["rgba"]

        textures_xml += f'    <texture type="2d" name="aruco_tex_{did}" builtin="flat" width="{TEX_SIZE_PX}" height="{TEX_SIZE_PX}"/>\n'
        materials_xml += f'    <material name="aruco_mat_{did}" texture="aruco_tex_{did}" specular="0.0" shininess="0.0" emission="0.35"/>\n'

        bodies_xml += f"""
    <body name="pluto_{did}" pos="{sx} {sy} {sz}">
      <freejoint name="root_{did}"/>
      <inertial pos="0 0 0" mass="{DRONE_MASS}" diaginertia="6.50e-5 6.21e-5 1.18e-4"/>

      <geom name="hub_{did}" type="box" size="0.022 0.018 0.010" rgba="0.15 0.15 0.18 1"/>
      <geom name="nose_{did}" type="cylinder" fromto="0.04 0 0.005 0.065 0 0.005" size="0.0035" rgba="1 0.2 0.2 1"/>

      <geom name="aruco_plate_{did}" type="box" pos="0 0 0.015" size="{PLATE_HALF_SIZE} {PLATE_HALF_SIZE} 0.001"
            material="aruco_mat_{did}" contype="0" conaffinity="0"/>

      <geom type="cylinder" fromto="0 0 0  {ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0  {ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0 -{ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0 -{ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>

      <geom type="cylinder" pos=" {ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="{rgba}"/>
      <geom type="cylinder" pos=" {ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="{rgba}"/>
      <geom type="cylinder" pos="-{ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="0.85 0.85 0.85 1.0"/>
      <geom type="cylinder" pos="-{ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="0.85 0.85 0.85 1.0"/>
    </body>
"""

    return f"""
<mujoco model="pluto_4drone_perimeter_swarm_vil">
  <option timestep="0.002" gravity="0 0 -{GRAVITY}" density="1.225" viscosity="1.8e-5"/>

  <visual>
    <headlight diffuse="0.9 0.9 0.9" ambient="0.6 0.6 0.6" specular="0.0 0.0 0.0"/>
    <global offwidth="{IMG_WIDTH}" offheight="{IMG_HEIGHT}" azimuth="135" elevation="-28"/>
  </visual>

  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge"
             rgb1="0.22 0.25 0.30" rgb2="0.16 0.18 0.22" markrgb="0.4 0.45 0.5"
             width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.05"/>
{textures_xml}{materials_xml}  </asset>

  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="3 3 0.05" type="plane" material="groundplane"/>

    <camera name="overhead_cam" pos="0 0 {CAM_HEIGHT}" xyaxes="1 0 0 0 1 0" fovy="{CAM_FOVY}"/>

    <!-- World Origin Axes (+X Red, +Y Green) -->
    <geom type="cylinder" fromto="0 0 0.002 0.25 0 0.002" size="0.004" rgba="1 0 0 0.7" contype="0" conaffinity="0"/>
    <geom type="cylinder" fromto="0 0 0.002 0 0.25 0.002" size="0.004" rgba="0 1 0 0.7" contype="0" conaffinity="0"/>
{bodies_xml}  </worldbody>
</mujoco>
"""


# ==========================================
# 3. 4-MOTOR X-FRAME MIXER & ACTUATOR DYNAMICS
# ==========================================
class PlutoQuadMotorPlant:
    def __init__(self, arm_xy=ARM_XY, max_thrust=MAX_MOTOR_THRUST,
                 tau_motor=MOTOR_TAU, c_yaw=YAW_TORQUE_COEFF):
        self.l = arm_xy
        self.f_max = max_thrust
        self.tau = tau_motor
        self.c_yaw = c_yaw

        self.B = np.array([
            [1.0,         1.0,         1.0,         1.0],
            [self.l,     -self.l,      self.l,     -self.l],
            [-self.l,    -self.l,      self.l,      self.l],
            [-self.c_yaw, self.c_yaw,  self.c_yaw, -self.c_yaw]
        ], dtype=np.float64)

        self.B_inv = np.linalg.inv(self.B)
        self.motor_forces = np.zeros(4, dtype=np.float64)

    def step(self, thrust_cmd, tau_cmd, dt, voltage_factor=1.0):
        tx = float(tau_cmd.item(0))
        ty = float(tau_cmd.item(1))
        tz = float(tau_cmd.item(2))

        wrench_cmd = np.array([float(thrust_cmd), tx, ty, tz], dtype=np.float64)
        f_cmd = self.B_inv @ wrench_cmd
        eff_max = self.f_max * voltage_factor
        f_cmd_sat = np.clip(f_cmd, 0.0, eff_max)

        alpha = dt / (self.tau + dt)
        self.motor_forces += alpha * (f_cmd_sat - self.motor_forces)

        actual_wrench = self.B @ self.motor_forces
        actual_thrust = float(actual_wrench.item(0))
        actual_tau = actual_wrench[1:4]
        return actual_thrust, actual_tau


# ==========================================
# 4. MULTI-DRONE VISION LOCALIZATION NODE (SUBPIX + ANTI-FLIP IPPE)
# ==========================================
class SwarmVisionNode:
    def __init__(self, width=IMG_WIDTH, height=IMG_HEIGHT, fovy_deg=CAM_FOVY,
                 cam_height=CAM_HEIGHT, marker_size=MARKER_INNER_SIZE,
                 add_noise=ENABLE_REAL_DISTURBANCES, seed=1):
        self.W = width
        self.H = height
        self.cam_z = cam_height
        self.add_noise = add_noise

        fy = (height / 2.0) / np.tan(np.radians(fovy_deg) / 2.0)
        fx = fy
        cx, cy = width / 2.0, height / 2.0
        self.K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)
        self.dist = np.zeros(5, dtype=np.float64)

        half = marker_size / 2.0
        self.obj_pts = np.array([
            [-half,  half, 0.0],
            [ half,  half, 0.0],
            [ half, -half, 0.0],
            [-half, -half, 0.0]
        ], dtype=np.float64)

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params = cv2.aruco.DetectorParameters()
        params.minMarkerPerimeterRate = 0.004
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.cornerRefinementWinSize = 5
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        self.last_valid_poses = {}
        for cfg in DRONE_CONFIGS:
            sx, sy, sz = cfg["spawn"]
            self.last_valid_poses[cfg["id"]] = np.array([sx, sy, sz, 0.0], dtype=np.float64)

        self.yaw_offsets = {cfg["id"]: None for cfg in DRONE_CONFIGS}
        self.lost_frames = {cfg["id"]: 0 for cfg in DRONE_CONFIGS}

        # Small pool of pre-generated sensor-noise frames (cheap to reuse at 1080p)
        self.rng = np.random.default_rng(seed)
        self.noise_pool = [
            self.rng.normal(0.0, 2.5, (height, width)).astype(np.float32) for _ in range(4)
        ]

    def _solve_upright_pose(self, img_pts, prev_pos, allow_reacquire=False):
        num_sols, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            self.obj_pts, img_pts, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if num_sols == 0:
            return False, None, None, None, None

        best_score = 1e9
        best_res = None
        best_jump = 1e9

        for k in range(num_sols):
            rvec = rvecs[k]
            tvec = tvecs[k]
            if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
                continue

            R_cam, _ = cv2.Rodrigues(rvec)
            tx, ty, tz = tvec.flatten()
            cand_pos = np.array(
                [float(tx), float(-ty), float(self.cam_z - tz - 0.015)], dtype=np.float64
            )
            jump = float(np.linalg.norm(cand_pos - prev_pos))
            score = jump

            # Upright marker: its normal (R[:,2]) points toward the camera (z_cam < 0).
            # Penalize the flipped IPPE twin.
            if R_cam[2, 2] > 0.0:
                score += 1.0

            if score < best_score:
                best_score = score
                best_jump = jump
                best_res = (rvec, tvec, cand_pos, R_cam)

        if best_res is None:
            return False, None, None, None, None

        # Gate against wild jumps, but allow re-acquisition after a long dropout.
        if best_jump > 0.40 and not allow_reacquire:
            return False, None, None, None, None

        rvec_best, tvec_best, cand_pos_best, R_cam_best = best_res
        return True, rvec_best, tvec_best, cand_pos_best, R_cam_best

    def _prepare_gray(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        if self.add_noise:
            noise = self.noise_pool[int(self.rng.integers(len(self.noise_pool)))]
            gray = np.clip(gray.astype(np.float32) + noise, 0, 255).astype(np.uint8)
        return gray

    def detect_swarm(self, rgb_img):
        bgr = cv2.cvtColor(rgb_img, cv2.COLOR_RGB2BGR)
        gray = self._prepare_gray(bgr)

        corners, ids, _ = self.detector.detectMarkers(gray)
        detected_flags = {cfg["id"]: False for cfg in DRONE_CONFIGS}

        if ids is not None:
            flat_ids = ids.flatten().tolist()
            for idx, marker_id in enumerate(flat_ids):
                if marker_id not in self.last_valid_poses:
                    continue

                img_pts = corners[idx].reshape(4, 2).astype(np.float64)
                prev_pose = self.last_valid_poses[marker_id]
                reacquire = self.lost_frames[marker_id] > 15

                ok, rvec, tvec, cand_pos, R_cam = self._solve_upright_pose(
                    img_pts, prev_pose[:3], allow_reacquire=reacquire
                )
                if not ok:
                    continue

                x_world, y_world, z_world = cand_pos.tolist()
                raw_yaw = float(np.arctan2(-R_cam.item(1, 0), R_cam.item(0, 0)))

                if self.yaw_offsets[marker_id] is None:
                    self.yaw_offsets[marker_id] = raw_yaw

                yaw_candidate = float(np.arctan2(
                    np.sin(raw_yaw - self.yaw_offsets[marker_id]),
                    np.cos(raw_yaw - self.yaw_offsets[marker_id])
                ))

                prev_yaw = float(prev_pose.item(3))
                yaw_diff = float(np.arctan2(
                    np.sin(yaw_candidate - prev_yaw),
                    np.cos(yaw_candidate - prev_yaw)
                ))
                if abs(yaw_diff) < 0.35 or reacquire:
                    gain = 1.0 if reacquire else 0.25
                    yaw_world = float(np.arctan2(
                        np.sin(prev_yaw + gain * yaw_diff),
                        np.cos(prev_yaw + gain * yaw_diff)
                    ))
                else:
                    yaw_world = prev_yaw

                if -0.25 <= z_world <= self.cam_z:
                    detected_flags[marker_id] = True
                    z_world = max(0.0, z_world)
                    self.last_valid_poses[marker_id] = np.array(
                        [x_world, y_world, z_world, yaw_world]
                    )

                    cv2.aruco.drawDetectedMarkers(bgr, [corners[idx]], ids[idx:idx + 1])
                    cv2.drawFrameAxes(bgr, self.K, self.dist, rvec, tvec, 0.04)

                    c_px = img_pts.mean(axis=0).astype(int)
                    cv2.putText(
                        bgr, f"D{marker_id} ({z_world:.2f}m)",
                        (int(c_px.item(0)) - 28, int(c_px.item(1)) - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1
                    )

        for mid, ok_flag in detected_flags.items():
            self.lost_frames[mid] = 0 if ok_flag else self.lost_frames[mid] + 1

        locked_count = sum(detected_flags.values())
        header_col = (0, 255, 0) if locked_count == NUM_DRONES else (0, 165, 255)
        cv2.putText(
            bgr, f"SWARM LOCKED: {locked_count}/{NUM_DRONES} DRONES",
            (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.9, header_col, 2
        )
        return self.last_valid_poses, detected_flags, bgr


# ==========================================
# 5. SWARM FORMATION NODE & CONTROLLER
# ==========================================
class SwarmFormationNode:
    def __init__(self, radius=ORBIT_RADIUS, omega=ORBIT_OMEGA, z_center=ORBIT_Z_CENTER,
                 z_amp=ORBIT_Z_AMP, waves_per_lap=WAVES_PER_LAP, ramp_time=RAMP_TIME):
        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap
        self.t_lift = 2.5         # Stage 1: pure vertical climb straight up (s)
        self.t_hold = 0.5         # Stage 2: hover stabilization at circle altitude (s)
        self.t_orbit_ramp = 1.0   # Stage 3: smooth cosine entry onto the 3D cyan sine wave (s)

    def get_setpoint(self, drone_id, t):
        cfg = DRONE_CONFIGS[drone_id]
        sx, sy, sz = cfg["spawn"]
        phase = cfg["phase"]

        if t <= self.t_lift:
            # STAGE 1: Pure Vertical Lift at fixed perimeter spawn (sx, sy)
            u = t / self.t_lift
            s = 0.5 * (1.0 - np.cos(np.pi * u))
            ds = 0.5 * (np.pi / self.t_lift) * np.sin(np.pi * u)

            xd, yd = sx, sy
            zd = sz + s * (self.z0 - sz)
            vxd, vyd = 0.0, 0.0
            vzd = ds * (self.z0 - sz)

        elif t <= (self.t_lift + self.t_hold):
            # STAGE 2: Hold steady at circle height z0 before starting orbital motion
            xd, yd, zd = sx, sy, self.z0
            vxd, vyd, vzd = 0.0, 0.0, 0.0

        else:
            # STAGE 3: Smooth cosine acceleration onto the shared 3D cyan sine wave
            tau = t - (self.t_lift + self.t_hold)
            if tau < self.t_orbit_ramp:
                u = tau / self.t_orbit_ramp
                w_eff = self.w * 0.5 * (1.0 - np.cos(np.pi * u))
                d_theta = self.w * 0.5 * (tau - (self.t_orbit_ramp / np.pi) * np.sin(np.pi * u))
                az_scale = 0.5 * (1.0 - np.cos(np.pi * u))
                daz_dt = self.Az * 0.5 * (np.pi / self.t_orbit_ramp) * np.sin(np.pi * u)
            else:
                w_eff = self.w
                d_theta = self.w * (tau - 0.5 * self.t_orbit_ramp)
                az_scale = 1.0
                daz_dt = 0.0

            theta = phase + d_theta
            A_eff = self.Az * az_scale

            xd = self.R * np.cos(theta)
            yd = self.R * np.sin(theta)
            zd = self.z0 + A_eff * np.sin(self.N * theta)

            vxd = -self.R * w_eff * np.sin(theta)
            vyd =  self.R * w_eff * np.cos(theta)
            vzd =  daz_dt * np.sin(self.N * theta) + A_eff * (self.N * w_eff) * np.cos(self.N * theta)

        return np.array([xd, yd, zd]), np.array([vxd, vyd, vzd])

class YourTrajectoryController:
    def __init__(self, dt=0.02, alpha=0.15):
        self.dt = dt
        self.m = DRONE_MASS
        self.g = GRAVITY
        self.alpha = alpha

        self.kp_pos = np.array([2.0, 2.0, 3.2])
        self.ki_pos = np.array([0.08, 0.08, 0.15])

        self.kp_vel = np.array([3.2, 3.2, 4.5])
        self.ki_vel = np.array([0.3, 0.3, 0.6])
        self.kd_vel = np.array([0.02, 0.02, 0.04])

        self.int_pos = np.zeros(3)
        self.int_vel = np.zeros(3)
        self.prev_err_vel = np.zeros(3)
        self.prev_pos = None
        self.vel_filt = np.zeros(3)

    def estimate_velocity(self, pos_meas):
        if self.prev_pos is None:
            self.prev_pos = pos_meas.copy()
            return np.zeros(3)

        vel_raw = (pos_meas - self.prev_pos) / self.dt
        self.prev_pos = pos_meas.copy()
        self.vel_filt = self.alpha * vel_raw + (1.0 - self.alpha) * self.vel_filt
        return self.vel_filt

    def compute(self, pos_meas, yaw_meas, pos_d, vel_d):
        vel_est = self.estimate_velocity(pos_meas)

        err_pos = pos_d - pos_meas
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -0.6, 0.6)
        v_cmd = vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos

        err_vel = v_cmd - vel_est
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -1.2, 1.2)
        der_vel = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel

        ax, ay, az = (
            self.kp_vel * err_vel
            + self.ki_vel * self.int_vel
            + self.kd_vel * der_vel
        )

        az_eff = max(float(az), -0.8 * self.g)
        a_fwd = ax * np.cos(yaw_meas) + ay * np.sin(yaw_meas)
        a_left = -ax * np.sin(yaw_meas) + ay * np.cos(yaw_meas)

        D = max(float(np.sqrt(a_fwd**2 + a_left**2 + (az_eff + self.g)**2)), 1e-6)
        theta_d = float(np.arcsin(np.clip(a_fwd / D, -1.0, 1.0)))
        phi_d = float(np.arctan2(-a_left, az_eff + self.g))
        thrust_d = float(self.m * D)

        return phi_d, theta_d, thrust_d


# ==========================================
# 6. HELPERS & 3D SWARM VISUALIZATION
# ==========================================
def quat_to_euler(q):
    w, x, y, z = q
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
    return roll, pitch, yaw


def add_capsule(scene, p1, p2, radius, rgba):
    if scene.ngeom >= scene.maxgeom:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.eye(3, dtype=np.float64).flatten(),
        np.array(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(
        geom,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        float(radius),
        np.asarray(p1, dtype=np.float64),
        np.asarray(p2, dtype=np.float64),
    )
    scene.ngeom += 1

def draw_swarm_guides(scene, form_node, target_positions, trails, drone_positions):
    scene.ngeom = 0

    # 1. Flat Reference Circle at z = z0 (24 segments, crisp white/grey)
    n_flat = 24
    flat_angles = np.linspace(0, 2 * np.pi, n_flat + 1)
    for i in range(n_flat):
        p1 = [form_node.R * np.cos(flat_angles[i]), form_node.R * np.sin(flat_angles[i]), form_node.z0]
        p2 = [form_node.R * np.cos(flat_angles[i + 1]), form_node.R * np.sin(flat_angles[i + 1]), form_node.z0]
        add_capsule(scene, p1, p2, 0.0025, [0.85, 0.85, 0.85, 0.45])

    # 2. 3D Sine-Wave Trajectory Track (36 segments, bright cyan)
    n_wave = 36
    wave_angles = np.linspace(0, 2 * np.pi, n_wave + 1)
    for i in range(n_wave):
        p1 = [
            form_node.R * np.cos(wave_angles[i]),
            form_node.R * np.sin(wave_angles[i]),
            form_node.z0 + form_node.Az * np.sin(form_node.N * wave_angles[i]),
        ]
        p2 = [
            form_node.R * np.cos(wave_angles[i + 1]),
            form_node.R * np.sin(wave_angles[i + 1]),
            form_node.z0 + form_node.Az * np.sin(form_node.N * wave_angles[i + 1]),
        ]
        add_capsule(scene, p1, p2, 0.003, [0.0, 0.9, 1.0, 0.75])

    # 3. Formation Perimeter Links Connecting the 4 Drones (4 segments, yellow)
    for i in range(NUM_DRONES):
        j = (i + 1) % NUM_DRONES
        add_capsule(scene, drone_positions[i], drone_positions[j], 0.002, [0.95, 0.85, 0.2, 0.45])

    # 4. Target Spheres & Short Flight Trails per Drone (4 spheres + 4*7=28 trail segments)
    # Total geoms = 24 + 36 + 4 + 4 + 28 = 96 (< 100 maxgeom limit)
    trail_colors = [
        [0.1, 0.6, 1.0, 0.90],
        [0.1, 0.9, 0.3, 0.90],
        [1.0, 0.5, 0.1, 0.90],
        [0.8, 0.2, 0.9, 0.90],
    ]
    for i in range(NUM_DRONES):
        if scene.ngeom < scene.maxgeom:
            mujoco.mjv_initGeom(
                scene.geoms[scene.ngeom],
                mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([0.020, 0.0, 0.0], dtype=np.float64),
                np.asarray(target_positions[i], dtype=np.float64),
                np.eye(3, dtype=np.float64).flatten(),
                np.array(trail_colors[i], dtype=np.float32),
            )
            scene.ngeom += 1

        pts = list(trails[i])[-8:]
        for k in range(len(pts) - 1):
            add_capsule(scene, pts[k], pts[k + 1], 0.0025, trail_colors[i])



# ==========================================
# 7. REAL-WORLD DISTURBANCE MODELS
# ==========================================
def voltage_factor(t, drone_idx):
    """Battery sag: thrust ceiling slowly drops over the flight, slightly different per drone."""
    sag_rate = 0.0030 + 0.0004 * drone_idx
    return float(max(0.85, 1.0 - sag_rate * t))


def ground_effect_gain(z):
    """In-ground-effect thrust boost (Cheeseman-Bennett), capped for stability."""
    z = max(z, 0.03)
    denom = 1.0 - (PROP_RADIUS / (4.0 * z)) ** 2
    return float(min(1.0 / max(denom, 0.5), 1.25))


# ==========================================
# 8. MAIN 4-DRONE SWARM VIL SIMULATION
# ==========================================
def run(headless=False, duration=None, save_frame=None, seed=0):
    rng = np.random.default_rng(seed)

    model = mujoco.MjModel.from_xml_string(build_swarm_mjcf())

    for cfg in DRONE_CONFIGS:
        did = cfg["id"]
        tex_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, f"aruco_tex_{did}")
        aruco_rgb = create_aruco_texture(aruco_id=did)
        model.tex_data[model.tex_adr[tex_id]:model.tex_adr[tex_id] + aruco_rgb.size] = aruco_rgb.flatten()

    data = mujoco.MjData(model)
    body_ids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, cfg["name"])
        for cfg in DRONE_CONFIGS
    ]
    qvel_adrs = [
        model.jnt_dofadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"root_{cfg['id']}")
        ]
        for cfg in DRONE_CONFIGS
    ]

    renderer = mujoco.Renderer(model, height=IMG_HEIGHT, width=IMG_WIDTH)
    vision_node = SwarmVisionNode()
    form_node = SwarmFormationNode()

    dt_inner = model.opt.timestep
    dt_outer = 0.02
    substeps = int(round(dt_outer / dt_inner))

    kp_att = np.array([0.030, 0.030, 0.020])
    kd_att = np.array([0.0035, 0.0035, 0.0025])
    hover_cmd = (0.0, 0.0, DRONE_MASS * GRAVITY)
    gentle_descend_cmd = (0.0, 0.0, 0.92 * DRONE_MASS * GRAVITY)

    controllers = [YourTrajectoryController(dt=dt_outer, alpha=0.15) for _ in range(NUM_DRONES)]
    motor_plants = [PlutoQuadMotorPlant() for _ in range(NUM_DRONES)]
    wifi_buffers = [deque([hover_cmd, hover_cmd]) for _ in range(NUM_DRONES)]
    trails = [deque(maxlen=80) for _ in range(NUM_DRONES)]
    lost_frames = [0] * NUM_DRONES

    # Per-drone IMU gyro bias (rad/s)
    gyro_bias = rng.normal(0.0, 0.004, (NUM_DRONES, 3)) if ENABLE_REAL_DISTURBANCES else np.zeros((NUM_DRONES, 3))

    swarm_track_err_cm = [[] for _ in range(NUM_DRONES)]
    swarm_vision_err_cm = [[] for _ in range(NUM_DRONES)]
    min_inter_drone_dist = 999.0
    sim_time = 0.0
    frames_saved = False

    viewer_ctx = None
    viewer = None
    if not headless:
        from mujoco import viewer as mj_viewer
        viewer_ctx = mj_viewer.launch_passive(model, data)
        viewer = viewer_ctx.__enter__()

    print("\nLaunching 4-Drone Swarm Single-Camera Vision-in-the-Loop Simulation...")
    print(f"  Real-world disturbances: {'ON' if ENABLE_REAL_DISTURBANCES else 'OFF'}"
          f"  |  Mode: {'headless' if headless else 'viewer'}")

    try:
        while True:
            if viewer is not None and not viewer.is_running():
                break
            if duration is not None and sim_time >= duration:
                break

            step_start = time.time()

            renderer.update_scene(data, camera="overhead_cam")
            cam_rgb = renderer.render()
            poses_est, flags_ok, cam_bgr = vision_node.detect_swarm(cam_rgb)

            target_positions = []
            active_cmds = []

            for i in range(NUM_DRONES):
                pos_d, vel_d = form_node.get_setpoint(i, sim_time)
                target_positions.append(pos_d)

                pos_meas = poses_est[i][:3]
                yaw_meas = float(poses_est[i].item(3))

                if flags_ok[i]:
                    lost_frames[i] = 0
                    new_cmd = controllers[i].compute(pos_meas, yaw_meas, pos_d, vel_d)
                else:
                    lost_frames[i] += 1
                    # Hover through brief dropouts; only descend after a sustained loss.
                    new_cmd = gentle_descend_cmd if (sim_time > 1.0 and lost_frames[i] > 10) else hover_cmd

                phi_d, theta_d, thrust_d = wifi_buffers[i].popleft()
                wifi_buffers[i].append(new_cmd)

                phi_d = np.clip(phi_d, -0.35, 0.35)
                theta_d = np.clip(theta_d, -0.35, 0.35)
                thrust_d = np.clip(thrust_d, 0.0, 4.0 * MAX_MOTOR_THRUST)
                active_cmds.append((phi_d, theta_d, thrust_d))

            for _ in range(substeps):
                for i in range(NUM_DRONES):
                    bid = body_ids[i]
                    dof = qvel_adrs[i]
                    phi_d, theta_d, thrust_d = active_cmds[i]

                    phi, theta, psi = quat_to_euler(data.xquat[bid])
                    p, q, r = data.qvel[dof + 3:dof + 6]
                    gyro = np.array([p, q, r], dtype=np.float64)

                    v_factor = 1.0
                    ge_gain = 1.0
                    if ENABLE_REAL_DISTURBANCES:
                        # Noisy / biased IMU measurements
                        phi += rng.normal(0.0, 0.002)
                        theta += rng.normal(0.0, 0.002)
                        psi += rng.normal(0.0, 0.003)
                        gyro = gyro + gyro_bias[i] + rng.normal(0.0, 0.01, 3)
                        v_factor = voltage_factor(sim_time, i)
                        ge_gain = ground_effect_gain(float(data.xpos[bid][2]))

                    att_err = np.array([phi_d - phi, theta_d - theta, 0.0 - psi])
                    tau_cmd = kp_att * att_err - kd_att * gyro

                    actual_thrust, actual_tau = motor_plants[i].step(
                        thrust_d, tau_cmd, dt_inner, voltage_factor=v_factor
                    )
                    actual_thrust *= ge_gain

                    rot_mat = data.xmat[bid].reshape(3, 3)
                    force_world = rot_mat @ np.array([0.0, 0.0, actual_thrust])
                    torque_world = rot_mat @ actual_tau
                    drag_world = -0.02 * data.qvel[dof:dof + 3]

                    data.xfrc_applied[bid, 0:3] = force_world + drag_world
                    data.xfrc_applied[bid, 3:6] = torque_world

                # Step physics ONCE after all four drones have had their forces applied.
                mujoco.mj_step(model, data)

            sim_time += dt_outer
            true_positions = [data.xpos[bid].copy() for bid in body_ids]

            for i in range(NUM_DRONES):
                trails[i].append(true_positions[i])
                if sim_time >= METRICS_START:
                    swarm_track_err_cm[i].append(np.linalg.norm(target_positions[i] - true_positions[i]) * 100.0)
                    swarm_vision_err_cm[i].append(np.linalg.norm(poses_est[i][:3] - true_positions[i]) * 100.0)
                for j in range(i + 1, NUM_DRONES):
                    d_ij = float(np.linalg.norm(true_positions[i] - true_positions[j]))
                    if d_ij < min_inter_drone_dist:
                        min_inter_drone_dist = d_ij

            sep_txt = f"t={sim_time:5.1f}s  Min Inter-Drone Separation: {min_inter_drone_dist:.2f} m"
            cv2.putText(cam_bgr, sep_txt, (16, IMG_HEIGHT - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

            if save_frame and not frames_saved and sim_time >= 8.0:
                cv2.imwrite(save_frame, cam_bgr)
                frames_saved = True

            if not headless:
                cv2.namedWindow("Single Overhead Camera - 4-Drone Swarm VIL", cv2.WINDOW_NORMAL)
                cv2.imshow("Single Overhead Camera - 4-Drone Swarm VIL", cam_bgr)

                if cv2.waitKey(1) & 0xFF == 27:
                    break

                draw_swarm_guides(viewer.user_scn, form_node, target_positions, trails, true_positions)
                viewer.sync()

                elapsed = time.time() - step_start
                if elapsed < dt_outer:
                    time.sleep(dt_outer - elapsed)
            elif int(round(sim_time / dt_outer)) % 100 == 0:
                locked = sum(flags_ok.values())
                zs = ", ".join(f"{p[2]:.2f}" for p in true_positions)
                print(f"  t={sim_time:5.1f}s  locked={locked}/{NUM_DRONES}  z=[{zs}]")
    finally:
        if viewer_ctx is not None:
            viewer_ctx.__exit__(None, None, None)
        if not headless:
            cv2.destroyAllWindows()
        renderer.close()

    if swarm_track_err_cm[0]:
        print(f"\n--- 4-DRONE SWARM VISION-IN-THE-LOOP RESULTS (t >= {METRICS_START:.1f}s) ---")
        for i in range(NUM_DRONES):
            trk = np.sqrt(np.mean(np.square(swarm_track_err_cm[i])))
            vis = np.sqrt(np.mean(np.square(swarm_vision_err_cm[i])))
            print(f"Drone {i} (ArUco ID {i}) | 3D trajectory RMSE: {trk:5.2f} cm | vision RMSE: {vis:5.2f} cm")
        print(f"Minimum Inter-Drone Separation Distance : {min_inter_drone_dist:.2f} m")
    else:
        print("\nRun ended before metrics window; no results to report.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true", help="no viewer/window; run for --duration seconds")
    ap.add_argument("--duration", type=float, default=None, help="sim seconds to run (default: until closed)")
    ap.add_argument("--save-frame", type=str, default=None, help="save an annotated camera frame (png)")
    args = ap.parse_args()

    if args.headless and args.duration is None:
        args.duration = 20.0
    run(headless=args.headless, duration=args.duration, save_frame=args.save_frame)