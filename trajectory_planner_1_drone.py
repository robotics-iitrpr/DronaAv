import time
import numpy as np
import cv2
from collections import deque
import mujoco
import mujoco.viewer

# ==========================================
# SHARED SIMULATION, CAMERA & HARDWARE CONSTANTS
# ==========================================
CAM_HEIGHT = 2.743         # Overhead ceiling camera height (m) [9 ft]
CAM_FOVY = 75.0            # Camera vertical FOV (deg)
IMG_WIDTH = 1920           # 1080p resolves 7.0cm marker cleanly from 2.743m height
IMG_HEIGHT = 1080

TEX_SIZE_PX = 256          # Total ArUco texture size (px)
BORDER_PX = 16             # Crisp white quiet-zone border (px)
PLATE_FULL_SIZE = 0.070    # Realistic 7.0cm x 7.0cm plate on Pluto 1.2 (m)
PLATE_HALF_SIZE = PLATE_FULL_SIZE / 2.0
MARKER_INNER_SIZE = PLATE_FULL_SIZE * ((TEX_SIZE_PX - 2 * BORDER_PX) / TEX_SIZE_PX)

DRONE_MASS = 0.058         # Pluto 1.2 (56g) + lightweight 7cm ArUco card (~2g)
GRAVITY = 9.81
ARM_XY = 0.046             # Motor X/Y distance from center of mass (m)
MAX_MOTOR_THRUST = 0.24    # ~24.5g max thrust per brushed motor
MOTOR_TAU = 0.025          # 25 ms brushed coreless motor spool-up time constant (s)
YAW_TORQUE_COEFF = 0.015   # Propeller drag-to-lift torque ratio (m)

ORBIT_RADIUS = 0.45        # Circle radius (m)
ORBIT_OMEGA = 0.75         # Angular velocity (rad/s)
ORBIT_Z_CENTER = 1.40      # Circle nominal altitude (m)
ORBIT_Z_AMP = 0.14         # Vertical sine wave amplitude (m)
WAVES_PER_LAP = 3          # Vertical oscillations per 360 deg lap

# Toggle real-world hardware disturbances (voltage sag, ground effect, IMU + camera noise)
ENABLE_REAL_DISTURBANCES = True


# ==========================================
# 1. GENERATE ARUCO TAG TEXTURE FOR MUJOCO
# ==========================================
def create_aruco_texture(aruco_id=0, size_px=TEX_SIZE_PX, border_px=BORDER_PX):
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    inner_px = size_px - 2 * border_px
    marker_img = cv2.aruco.generateImageMarker(aruco_dict, aruco_id, inner_px)
    bordered = cv2.copyMakeBorder(
        marker_img, border_px, border_px, border_px, border_px,
        cv2.BORDER_CONSTANT, value=255
    )
    return cv2.cvtColor(bordered, cv2.COLOR_GRAY2RGB)


# ==========================================
# 2. PLUTO 1.2 MJCF MODEL (SPAWNED ON CIRCLE PERIMETER)
# ==========================================
PLUTO_PERIMETER_MJCF = f"""
<mujoco model="pluto_perimeter_start_vil">
  <option timestep="0.002" gravity="0 0 -{GRAVITY}" density="1.225" viscosity="1.8e-5"/>

  <visual>
    <headlight diffuse="0.9 0.9 0.9" ambient="0.6 0.6 0.6" specular="0.0 0.0 0.0"/>
    <global offwidth="{IMG_WIDTH}" offheight="{IMG_HEIGHT}" azimuth="135" elevation="-25"/>
  </visual>

  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge"
             rgb1="0.22 0.25 0.30" rgb2="0.16 0.18 0.22" markrgb="0.4 0.45 0.5"
             width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.05"/>

    <texture type="2d" name="aruco_tex" builtin="flat" width="{TEX_SIZE_PX}" height="{TEX_SIZE_PX}"/>
    <material name="aruco_mat" texture="aruco_tex" specular="0.0" shininess="0.0" emission="0.35"/>
  </asset>

  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="3 3 0.05" type="plane" material="groundplane"/>

    <camera name="overhead_cam" pos="0 0 {CAM_HEIGHT}" xyaxes="1 0 0 0 1 0" fovy="{CAM_FOVY}"/>

    <!-- World Origin Axes (+X Red, +Y Green) -->
    <geom type="cylinder" fromto="0 0 0.002 0.25 0 0.002" size="0.004" rgba="1 0 0 0.7" contype="0" conaffinity="0"/>
    <geom type="cylinder" fromto="0 0 0.002 0 0.25 0.002" size="0.004" rgba="0 1 0 0.7" contype="0" conaffinity="0"/>

    <!-- Spawn Pluto 1.2 directly on the circle perimeter at (ORBIT_RADIUS, 0, 0.015) -->
    <body name="pluto" pos="{ORBIT_RADIUS} 0 0.015">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{DRONE_MASS}" diaginertia="6.50e-5 6.21e-5 1.18e-4"/>

      <geom name="hub" type="box" size="0.022 0.018 0.010" rgba="0.15 0.15 0.18 1"/>
      <geom name="nose" type="cylinder" fromto="0.04 0 0.005 0.065 0 0.005" size="0.0035" rgba="1 0.2 0.2 1"/>

      <geom name="aruco_plate" type="box" pos="0 0 0.015" size="{PLATE_HALF_SIZE} {PLATE_HALF_SIZE} 0.001"
            material="aruco_mat" contype="0" conaffinity="0"/>

      <geom type="cylinder" fromto="0 0 0  {ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0  {ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0 -{ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom type="cylinder" fromto="0 0 0 -{ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>

      <geom type="cylinder" pos=" {ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 1.0"/>
      <geom type="cylinder" pos=" {ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 1.0"/>
      <geom type="cylinder" pos="-{ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="0.85 0.85 0.85 1.0"/>
      <geom type="cylinder" pos="-{ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="0.85 0.85 0.85 1.0"/>
    </body>
  </worldbody>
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

    def step(self, thrust_cmd, tau_cmd, dt):
        tx = float(tau_cmd.item(0))
        ty = float(tau_cmd.item(1))
        tz = float(tau_cmd.item(2))

        wrench_cmd = np.array([float(thrust_cmd), tx, ty, tz], dtype=np.float64)
        f_cmd = self.B_inv @ wrench_cmd
        f_cmd_sat = np.clip(f_cmd, 0.0, self.f_max)

        alpha = dt / (self.tau + dt)
        self.motor_forces += alpha * (f_cmd_sat - self.motor_forces)

        actual_wrench = self.B @ self.motor_forces
        actual_thrust = float(actual_wrench.item(0))
        actual_tau = actual_wrench[1:4]
        return actual_thrust, actual_tau, self.motor_forces.copy()


# ==========================================
# 4. VISION LOCALIZATION NODE (SUBPIX + ANTI-FLIP IPPE)
# ==========================================
class VisionLocalizationNode:
    def __init__(self, width=IMG_WIDTH, height=IMG_HEIGHT, fovy_deg=CAM_FOVY,
                 cam_height=CAM_HEIGHT, marker_size=MARKER_INNER_SIZE,
                 init_pos=(ORBIT_RADIUS, 0.0, 0.015)):
        self.W = width
        self.H = height
        self.cam_z = cam_height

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

        self.last_valid_pose = np.array([init_pos[0], init_pos[1], init_pos[2], 0.0], dtype=np.float64)
        self.yaw_offset = None
        self.lost_frames = 0

    def _solve_upright_pose(self, img_pts, prev_pos, allow_reacquire=False):
        num_sols, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            self.obj_pts, img_pts, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        if num_sols == 0:
            return False, None, None, None, None

        best_score = 1e9
        best_res = None

        for k in range(num_sols):
            rvec = rvecs[k]
            tvec = tvecs[k]
            if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
                continue

            R_cam, _ = cv2.Rodrigues(rvec)
            tx, ty, tz = tvec.flatten()
            cand_pos = np.array([float(tx), float(-ty), float(self.cam_z - tz - 0.015)], dtype=np.float64)
            dist_jump = float(np.linalg.norm(cand_pos - prev_pos))

            if dist_jump < best_score:
                best_score = dist_jump
                best_res = (rvec, tvec, cand_pos, R_cam)

        if best_res is None or (not allow_reacquire and best_score > 0.40):
            return False, None, None, None, None

        rvec_best, tvec_best, cand_pos_best, R_cam_best = best_res
        return True, rvec_best, tvec_best, cand_pos_best, R_cam_best

    def detect_pose(self, rgb_img):
        bgr = cv2.cvtColor(rgb_img, cv2.COLOR_RGB2BGR)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray)
        detected = False

        if ids is not None and 0 in ids:
            idx = list(ids.flatten()).index(0)
            img_pts = corners[idx].reshape(4, 2).astype(np.float64)

            reacquire = self.lost_frames > 15
            ok, rvec, tvec, cand_pos, R_cam = self._solve_upright_pose(

                img_pts, self.last_valid_pose[:3], allow_reacquire=reacquire
            )

            if ok:
                x_world, y_world, z_world = cand_pos.tolist()
                raw_yaw = float(np.arctan2(-R_cam.item(1, 0), R_cam.item(0, 0)))

                if self.yaw_offset is None:
                    self.yaw_offset = raw_yaw

                yaw_candidate = float(np.arctan2(
                    np.sin(raw_yaw - self.yaw_offset),
                    np.cos(raw_yaw - self.yaw_offset)
                ))

                prev_yaw = float(self.last_valid_pose.item(3))
                yaw_diff = float(np.arctan2(
                    np.sin(yaw_candidate - prev_yaw),
                    np.cos(yaw_candidate - prev_yaw)
                ))
                yaw_world = float(np.arctan2(
                    np.sin(prev_yaw + 0.25 * yaw_diff),
                    np.cos(prev_yaw + 0.25 * yaw_diff)
                )) if abs(yaw_diff) < 0.35 else prev_yaw

                if -0.25 <= z_world <= self.cam_z:
                    detected = True
                    z_world = max(0.0, z_world)
                    self.last_valid_pose = np.array([x_world, y_world, z_world, yaw_world])
                    cv2.aruco.drawDetectedMarkers(bgr, [corners[idx]], ids[idx:idx + 1])
                    cv2.drawFrameAxes(bgr, self.K, self.dist, rvec, tvec, 0.04)

        self.lost_frames = 0 if detected else (self.lost_frames + 1)

        pos_est = self.last_valid_pose[:3].copy()
        yaw_est = float(self.last_valid_pose.item(3))
        px, py, pz = pos_est.tolist()

        status_txt = (
            f"LOCKED | X:{px:+.2f} Y:{py:+.2f} Z:{pz:.2f}m Yaw:{np.degrees(yaw_est):+.1f}d"
            if detected else "TAG LOST!"
        )
        color = (0, 255, 0) if detected else (0, 0, 255)
        cv2.putText(bgr, status_txt, (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.75, color, 2)

        return pos_est, yaw_est, detected, bgr


# ==========================================
# 5. TWO-STAGE TRAJECTORY NODE: VERTICAL LIFT -> ORBIT
# ==========================================
class PerimeterTakeoffSineWaveNode:
    """
    Stage 1 (0 <= t <= t_lift):
    Holds fixed horizontal position (R, 0) on the circle perimeter while
    lifting straight up to z_center using a smooth cosine S-curve.
    Stage 2 (t > t_lift):
    Smoothly ramps orbital angular speed from 0 to omega over t_orbit_ramp
    and tracks the 3D circular sine-wave trajectory.
    """
    def __init__(self, radius=ORBIT_RADIUS, omega=ORBIT_OMEGA, z_center=ORBIT_Z_CENTER,
                 z_amp=ORBIT_Z_AMP, waves_per_lap=WAVES_PER_LAP,
                 t_lift=2.5, t_orbit_ramp=1.5):
        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap
        self.t_lift = t_lift
        self.t_orbit_ramp = t_orbit_ramp
        self.z_floor = 0.015

    def get_setpoint(self, t):
        if t <= self.t_lift:
            # --- STAGE 1: Pure Vertical Climb at Perimeter (R, 0) ---
            u = t / self.t_lift
            s = 0.5 * (1.0 - np.cos(np.pi * u))
            ds_dt = 0.5 * (np.pi / self.t_lift) * np.sin(np.pi * u)

            xd = self.R
            yd = 0.0
            zd = self.z_floor + s * (self.z0 - self.z_floor)

            vxd = 0.0
            vyd = 0.0
            vzd = ds_dt * (self.z0 - self.z_floor)
            phase_label = "STAGE 1: VERTICAL LIFT"
        else:
            # --- STAGE 2: Smooth Orbit Start + 3D Sine Wave ---
            tau = t - self.t_lift
            if tau < self.t_orbit_ramp:
                # Smooth cosine speed-up so angular rate starts at 0 and reaches w cleanly
                u = tau / self.t_orbit_ramp
                w_eff = self.w * 0.5 * (1.0 - np.cos(np.pi * u))
                theta = self.w * 0.5 * (tau - (self.t_orbit_ramp / np.pi) * np.sin(np.pi * u))
            else:
                w_eff = self.w
                theta = self.w * (tau - 0.5 * self.t_orbit_ramp)

            xd = self.R * np.cos(theta)
            yd = self.R * np.sin(theta)
            zd = self.z0 + self.Az * np.sin(self.N * theta)

            vxd = -self.R * w_eff * np.sin(theta)
            vyd = self.R * w_eff * np.cos(theta)
            vzd = self.Az * (self.N * w_eff) * np.cos(self.N * theta)
            phase_label = "STAGE 2: 3D SINE ORBIT"

        return np.array([xd, yd, zd]), np.array([vxd, vyd, vzd]), phase_label


# ==========================================
# 6. CASCADED POSITION-VELOCITY CONTROLLER
# ==========================================
class YourTrajectoryController:
    def __init__(self, dt=0.02, alpha=0.25):
        self.dt = dt
        self.m = DRONE_MASS
        self.g = GRAVITY
        self.alpha = alpha

        self.kp_pos = np.array([2.6, 2.6, 4.2])
        self.ki_pos = np.array([0.10, 0.10, 0.20])

        self.kp_vel = np.array([3.8, 3.8, 5.5])
        self.ki_vel = np.array([0.35, 0.35, 0.85])
        self.kd_vel = np.array([0.06, 0.06, 0.10])

        self.int_pos = np.zeros(3)
        self.int_vel = np.zeros(3)
        self.prev_err_vel = np.zeros(3)
        self.prev_pos = None
        self.vel_filt = np.zeros(3)

    def estimate_velocity(self, pos_meas):
        if self.prev_pos is None:
            self.prev_pos = pos_meas.copy()
            return np.zeros(3)

        vel_raw = np.clip((pos_meas - self.prev_pos) / self.dt, -3.0, 3.0)
        self.prev_pos = pos_meas.copy()
        self.vel_filt = self.alpha * vel_raw + (1.0 - self.alpha) * self.vel_filt
        return self.vel_filt

    def compute(self, pos_meas, yaw_meas, pos_d, vel_d):
        vel_est = self.estimate_velocity(pos_meas)

        # 1. Outer Position PI + Velocity Feedforward
        err_pos = pos_d - pos_meas
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -0.6, 0.6)
        v_cmd = np.clip(
            vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos,
            -1.5, 1.5
        )

        # 2. Inner Velocity PID -> Global Acceleration
        err_vel = v_cmd - vel_est
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -1.2, 1.2)
        der_vel = np.clip((err_vel - self.prev_err_vel) / self.dt, -10.0, 10.0)
        self.prev_err_vel = err_vel

        ax, ay, az = (
            self.kp_vel * err_vel
            + self.ki_vel * self.int_vel
            + self.kd_vel * der_vel
        )

        ax = float(np.clip(ax, -4.5, 4.5))
        ay = float(np.clip(ay, -4.5, 4.5))
        az_eff = float(np.clip(az, -0.75 * self.g, 6.0))

        # 3. Rotate horizontal acceleration into Yaw-Aligned Frame
        a_fwd = ax * np.cos(yaw_meas) + ay * np.sin(yaw_meas)
        a_left = -ax * np.sin(yaw_meas) + ay * np.cos(yaw_meas)

        # 4. Nonlinear 3D Thrust-Vectoring Inversion
        D = max(float(np.sqrt(a_fwd**2 + a_left**2 + (az_eff + self.g)**2)), 1e-6)
        theta_d = float(np.arcsin(np.clip(a_fwd / D, -1.0, 1.0)))
        phi_d = float(np.arctan2(-a_left, az_eff + self.g))
        thrust_d = float(self.m * D)

        return phi_d, theta_d, thrust_d

    def to_magis_rc(self, phi_d, theta_d, thrust_d, yaw_meas=0.0,
                    max_angle_deg=25.0, rc_hover=1500, k_thrust=550.0, kp_yaw=4.0):
        if not np.all(np.isfinite([phi_d, theta_d, thrust_d, yaw_meas])):
            return 1500, 1500, rc_hover, 1500

        rc_per_deg = 500.0 / max_angle_deg
        rc_roll = int(np.clip(round(1500 - np.degrees(phi_d) * rc_per_deg), 1000, 2000))
        rc_pitch = int(np.clip(round(1500 + np.degrees(theta_d) * rc_per_deg), 1000, 2000))
        rc_throttle = int(np.clip(
            round(rc_hover + k_thrust * (thrust_d - self.m * self.g)), 1000, 2000
        ))
        rc_yaw = int(np.clip(
            round(1500 - kp_yaw * (0.0 - np.degrees(yaw_meas))), 1000, 2000
        ))
        return rc_roll, rc_pitch, rc_throttle, rc_yaw


# ==========================================
# 7. HELPERS & 3D VISUALIZATION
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


def draw_visual_guides(scene, traj_node, target_pos, trail_pts):
    scene.ngeom = 0

    # 1. Draw the full 3D Sine-Wave Target Track in grey
    n_seg = 72
    angles = np.linspace(0, 2 * np.pi, n_seg + 1)
    for i in range(n_seg):
        p1 = [
            traj_node.R * np.cos(angles[i]),
            traj_node.R * np.sin(angles[i]),
            traj_node.z0 + traj_node.Az * np.sin(traj_node.N * angles[i]),
        ]
        p2 = [
            traj_node.R * np.cos(angles[i + 1]),
            traj_node.R * np.sin(angles[i + 1]),
            traj_node.z0 + traj_node.Az * np.sin(traj_node.N * angles[i + 1]),
        ]
        add_capsule(scene, p1, p2, 0.003, [0.65, 0.65, 0.65, 0.45])

    # 2. Draw vertical takeoff guide line from floor spawn (R, 0, 0.015) to (R, 0, z0)
    add_capsule(
        scene, [traj_node.R, 0.0, 0.015], [traj_node.R, 0.0, traj_node.z0],
        0.002, [0.2, 0.9, 0.4, 0.45]
    )

    # 3. Red Target Sphere
    if scene.ngeom < scene.maxgeom:
        mujoco.mjv_initGeom(
            scene.geoms[scene.ngeom],
            mujoco.mjtGeom.mjGEOM_SPHERE,
            np.array([0.024, 0.0, 0.0], dtype=np.float64),
            np.asarray(target_pos, dtype=np.float64),
            np.eye(3, dtype=np.float64).flatten(),
            np.array([1.0, 0.15, 0.15, 0.9], dtype=np.float32),
        )
        scene.ngeom += 1

    # 4. Drone Blue Trail
    pts = list(trail_pts)
    for i in range(len(pts) - 1):
        add_capsule(scene, pts[i], pts[i + 1], 0.003, [0.1, 0.6, 1.0, 0.85])


# ==========================================
# 8. MAIN SIMULATION LOOP
# ==========================================
if __name__ == "__main__":
    model = mujoco.MjModel.from_xml_string(PLUTO_PERIMETER_MJCF)

    tex_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, "aruco_tex")
    aruco_rgb = create_aruco_texture(aruco_id=0)
    model.tex_data[model.tex_adr[tex_id]:model.tex_adr[tex_id] + aruco_rgb.size] = aruco_rgb.flatten()

    data = mujoco.MjData(model)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pluto")
    renderer = mujoco.Renderer(model, height=IMG_HEIGHT, width=IMG_WIDTH)

    vision_node = VisionLocalizationNode(init_pos=(ORBIT_RADIUS, 0.0, 0.015))
    motor_plant = PlutoQuadMotorPlant()
    ctrl = YourTrajectoryController(dt=0.02, alpha=0.25)
    traj_node = PerimeterTakeoffSineWaveNode(
        radius=ORBIT_RADIUS,
        omega=ORBIT_OMEGA,
        z_center=ORBIT_Z_CENTER,
        z_amp=ORBIT_Z_AMP,
        waves_per_lap=WAVES_PER_LAP,
        t_lift=2.5,
        t_orbit_ramp=1.5,
    )

    dt_inner = model.opt.timestep
    dt_outer = 0.02
    substeps = int(dt_outer / dt_inner)

    kp_att = np.array([0.030, 0.030, 0.020])
    kd_att = np.array([0.0035, 0.0035, 0.0025])

    hover_cmd = (0.0, 0.0, DRONE_MASS * GRAVITY)
    gentle_descend_cmd = (0.0, 0.0, 0.92 * DRONE_MASS * GRAVITY)
    wifi_buffer = deque([hover_cmd, hover_cmd])

    trail_pts = deque(maxlen=180)
    vision_err_cm, track_err_cm = [], []
    sim_time = 0.0

    print("\nLaunching Single-Drone Perimeter-Start Vision-in-the-Loop Simulation...")
    print(
        f"Spawn: ({ORBIT_RADIUS:.2f}, 0.00, 0.015)m -> "
        f"Vertical Lift to Z={ORBIT_Z_CENTER:.2f}m -> 3D Sine Orbit\n"
    )

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()

            # 1. Render Overhead Camera & Detect ArUco Tag
            renderer.update_scene(data, camera="overhead_cam")
            cam_rgb = renderer.render()
            pos_aruco, yaw_aruco, tag_ok, cam_bgr = vision_node.detect_pose(cam_rgb)

            # 2. Compute Stage-Aware Setpoint & Controller Output
            pos_d, vel_d, stage_txt = traj_node.get_setpoint(sim_time)
            if tag_ok:
                new_cmd = ctrl.compute(pos_aruco, yaw_aruco, pos_d, vel_d)
            else:
                new_cmd = gentle_descend_cmd if sim_time > 1.0 else hover_cmd

            # Telemetry Overlay
            cur_phi, cur_theta, _ = quat_to_euler(data.xquat[body_id])
            m_pct = (motor_plant.motor_forces / MAX_MOTOR_THRUST) * 100.0
            rc_r, rc_p, rc_t, rc_y = ctrl.to_magis_rc(*new_cmd, yaw_meas=yaw_aruco)

            cv2.putText(cam_bgr, stage_txt, (16, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.70, (0, 255, 255), 2)
            tilt_txt = (
                f"Tilt (deg) | Roll:{np.degrees(cur_phi):+5.1f} Pitch:{np.degrees(cur_theta):+5.1f}"
            )
            motor_txt = (
                f"Motors (%) | FL:{m_pct.item(0):4.0f} FR:{m_pct.item(1):4.0f} "
                f"BL:{m_pct.item(2):4.0f} BR:{m_pct.item(3):4.0f} | RC T:{rc_t}"
            )
            cv2.putText(cam_bgr, tilt_txt, (16, IMG_HEIGHT - 46), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
            cv2.putText(cam_bgr, motor_txt, (16, IMG_HEIGHT - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 220, 0), 2)

            disp_bgr = cv2.resize(cam_bgr, (800, 450))
            cv2.imshow("Overhead Camera - Single Drone Perimeter Lift & Orbit", disp_bgr)
            if cv2.waitKey(1) & 0xFF == 27:
                break

            # 3. 40ms Wi-Fi Latency Buffer
            phi_d, theta_d, thrust_d = wifi_buffer.popleft()
            wifi_buffer.append(new_cmd)

            phi_d = np.clip(phi_d, -0.35, 0.35)
            theta_d = np.clip(theta_d, -0.35, 0.35)
            thrust_d = np.clip(thrust_d, 0.0, 4.0 * MAX_MOTOR_THRUST)

            # 4. 500 Hz Inner Attitude + 4-Motor Mixer Physics
            for _ in range(substeps):
                phi, theta, psi = quat_to_euler(data.xquat[body_id])
                p, q, r = data.qvel[3:6]

                att_err = np.array([phi_d - phi, theta_d - theta, 0.0 - psi])
                tau_cmd = kp_att * att_err - kd_att * np.array([p, q, r])

                actual_thrust, actual_tau, _ = motor_plant.step(thrust_d, tau_cmd, dt_inner)

                rot_mat = data.xmat[body_id].reshape(3, 3)
                force_world = rot_mat @ np.array([0.0, 0.0, actual_thrust])
                torque_world = rot_mat @ actual_tau
                drag_world = -0.02 * data.qvel[0:3]

                data.xfrc_applied[body_id, 0:3] = force_world + drag_world
                data.xfrc_applied[body_id, 3:6] = torque_world

                mujoco.mj_step(model, data)

            # 5. Update 3D Viewer & Log Steady-State Orbit Errors (after lift + orbit ramp)
            true_pos = data.xpos[body_id].copy()
            sim_time += dt_outer
            trail_pts.append(true_pos.copy())

            if sim_time >= 4.0:
                vision_err_cm.append(np.linalg.norm(pos_aruco - true_pos) * 100.0)
                track_err_cm.append(np.linalg.norm(pos_d - true_pos) * 100.0)

            draw_visual_guides(viewer.user_scn, traj_node, pos_d, trail_pts)
            viewer.sync()

            elapsed = time.time() - step_start
            if elapsed < dt_outer:
                time.sleep(dt_outer - elapsed)

    cv2.destroyAllWindows()
    renderer.close()

    if track_err_cm:
        print("\n--- SINGLE-DRONE PERIMETER-START RESULTS (t >= 4.0s) ---")
        print(f"OpenCV ArUco Pose Estimation RMSE : {np.sqrt(np.mean(np.square(vision_err_cm))):.2f} cm")
        print(f"Closed-Loop 3D Trajectory RMSE    : {np.sqrt(np.mean(np.square(track_err_cm))):.2f} cm")
