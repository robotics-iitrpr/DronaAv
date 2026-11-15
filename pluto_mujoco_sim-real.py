import time
import numpy as np
import cv2
from collections import deque
import mujoco
import mujoco.viewer

# ==========================================
# SHARED SIMULATION & CAMERA CONSTANTS
# ==========================================
CAM_HEIGHT = 2.15         # Overhead ceiling camera height (m) -> ~23px marker on floor
CAM_FOVY = 58.0           # Camera vertical field of view (deg)
IMG_WIDTH = 640
IMG_HEIGHT = 480

TEX_SIZE_PX = 256         # Total ArUco texture size (px)
BORDER_PX = 22            # Crisp white quiet-zone border (px)
PLATE_FULL_SIZE = 0.14    # Outer 14cm x 14cm plate (m)
PLATE_HALF_SIZE = PLATE_FULL_SIZE / 2.0
MARKER_INNER_SIZE = PLATE_FULL_SIZE * ((TEX_SIZE_PX - 2 * BORDER_PX) / TEX_SIZE_PX)

DRONE_MASS = 0.056        # Pluto 1.2 mass (kg)
GRAVITY = 9.81
ARM_XY = 0.046            # Motor X/Y distance from center of mass (m)
MAX_MOTOR_THRUST = 0.24   # ~24.5g max thrust per brushed motor (~98g total for 4 motors)
MOTOR_TAU = 0.025         # 25 ms brushed coreless motor spool-up time constant (s)
YAW_TORQUE_COEFF = 0.015  # Propeller drag-to-lift torque ratio (m)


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
# 2. PLUTO 1.2 MJCF MODEL WITH ARUCO TAG & OVERHEAD CAMERA
# ==========================================
PLUTO_ARUCO_MJCF = f"""
<mujoco model="pluto_4motor_vil">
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
    <material name="aruco_mat" texture="aruco_tex" specular="0.0" shininess="0.0" emission="0.3"/>
  </asset>

  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="3 3 0.05" type="plane" material="groundplane"/>

    <camera name="overhead_cam" pos="0 0 {CAM_HEIGHT}" xyaxes="1 0 0 0 1 0" fovy="{CAM_FOVY}"/>

    <!-- World Origin Axes (+X Red, +Y Green) -->
    <geom type="cylinder" fromto="0 0 0.002 0.25 0 0.002" size="0.004" rgba="1 0 0 0.7" contype="0" conaffinity="0"/>
    <geom type="cylinder" fromto="0 0 0.002 0 0.25 0.002" size="0.004" rgba="0 1 0 0.7" contype="0" conaffinity="0"/>

    <body name="pluto" pos="0 0 0.015">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="{DRONE_MASS}" diaginertia="6.50e-5 6.21e-5 1.18e-4"/>

      <geom name="hub" type="box" size="0.022 0.018 0.010" rgba="0.15 0.15 0.18 1"/>
      <geom name="nose" type="cylinder" fromto="0.04 0 0.005 0.065 0 0.005" size="0.0035" rgba="1 0.2 0.2 1"/>

      <geom name="aruco_plate" type="box" pos="0 0 0.015" size="{PLATE_HALF_SIZE} {PLATE_HALF_SIZE} 0.001"
            material="aruco_mat" contype="0" conaffinity="0"/>

      <geom name="arm_fl" type="cylinder" fromto="0 0 0  {ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_fr" type="cylinder" fromto="0 0 0  {ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_bl" type="cylinder" fromto="0 0 0 -{ARM_XY}  {ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_br" type="cylinder" fromto="0 0 0 -{ARM_XY} -{ARM_XY} 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>

      <geom name="prop_fl" type="cylinder" pos=" {ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 1.0"/>
      <geom name="prop_fr" type="cylinder" pos=" {ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 1.0"/>
      <geom name="prop_bl" type="cylinder" pos="-{ARM_XY}  {ARM_XY} 0.008" size="0.027 0.001" rgba="0.8 0.8 0.8 1.0"/>
      <geom name="prop_br" type="cylinder" pos="-{ARM_XY} -{ARM_XY} 0.008" size="0.027 0.001" rgba="0.8 0.8 0.8 1.0"/>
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
# 4. VISION LOCALIZATION NODE (OPENCV ARUCO)
# ==========================================
class VisionLocalizationNode:
    def __init__(self, width=IMG_WIDTH, height=IMG_HEIGHT, fovy_deg=CAM_FOVY,
                 cam_height=CAM_HEIGHT, marker_size=MARKER_INNER_SIZE):
        self.W = width
        self.H = height
        self.cam_z = cam_height
        self.marker_size = marker_size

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
        params.minMarkerPerimeterRate = 0.01
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        self.last_valid_pose = np.array([0.0, 0.0, 0.015, 0.0])
        self.yaw_offset = None

    def detect_pose(self, rgb_img):
        bgr = cv2.cvtColor(rgb_img, cv2.COLOR_RGB2BGR)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        corners, ids, _ = self.detector.detectMarkers(gray)
        detected = False

        if ids is not None and 0 in ids:
            idx = list(ids.flatten()).index(0)
            img_pts = corners[idx].reshape(4, 2).astype(np.float64)

            success, rvec, tvec = cv2.solvePnP(
                self.obj_pts, img_pts, self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if success and np.all(np.isfinite(tvec)) and np.all(np.isfinite(rvec)):
                tx, ty, tz = tvec.flatten()
                x_world = float(tx)
                y_world = float(-ty)
                z_world = float(self.cam_z - tz - 0.015)

                R_cam, _ = cv2.Rodrigues(rvec)
                raw_yaw = float(np.arctan2(-R_cam.item(1, 0), R_cam.item(0, 0)))

                if self.yaw_offset is None:
                    self.yaw_offset = raw_yaw

                yaw_world = float(np.arctan2(
                    np.sin(raw_yaw - self.yaw_offset),
                    np.cos(raw_yaw - self.yaw_offset)
                ))

                if np.all(np.isfinite([x_world, y_world, z_world, yaw_world])) and (-0.25 <= z_world <= self.cam_z):
                    detected = True
                    z_world = max(0.0, z_world)
                    self.last_valid_pose = np.array([x_world, y_world, z_world, yaw_world])
                    cv2.aruco.drawDetectedMarkers(bgr, [corners[idx]], ids[idx:idx + 1])
                    cv2.drawFrameAxes(bgr, self.K, self.dist, rvec, tvec, 0.05)

        pos_est = self.last_valid_pose[:3].copy()
        yaw_est = float(self.last_valid_pose.item(3))
        px, py, pz = pos_est.tolist()

        status_txt = (
            f"LOCKED | X:{px:+.2f} Y:{py:+.2f} Z:{pz:.2f}m Yaw:{np.degrees(yaw_est):+.1f}d"
            if detected else "TAG LOST!"
        )
        color = (0, 255, 0) if detected else (0, 0, 255)
        cv2.putText(bgr, status_txt, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 2)

        return pos_est, yaw_est, detected, bgr


# ==========================================
# 5. TRAJECTORY NODE & CASCADED CONTROLLER
# ==========================================
class CircularSineWaveNode:
    def __init__(self, radius=0.45, omega=1.0, z_center=0.85, z_amp=0.15, waves_per_lap=3):


        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap

    def get_setpoint(self, t):
        ramp = min(1.0, t / 2.5)
        smooth_ramp = 0.5 * (1.0 - np.cos(np.pi * ramp))

        xd = smooth_ramp * self.R * np.cos(self.w * t)
        yd = smooth_ramp * self.R * np.sin(self.w * t)
        zd = (
            0.015
            + smooth_ramp * (self.z0 - 0.015)
            + (smooth_ramp * self.Az) * np.sin(self.N * self.w * t)
        )

        vxd = -smooth_ramp * self.R * self.w * np.sin(self.w * t)
        vyd = smooth_ramp * self.R * self.w * np.cos(self.w * t)
        vzd = (smooth_ramp * self.Az) * (self.N * self.w) * np.cos(self.N * self.w * t)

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

        D = max(
            float(np.sqrt(a_fwd**2 + a_left**2 + (az_eff + self.g)**2)),
            1e-6
        )
        theta_d = float(np.arcsin(np.clip(a_fwd / D, -1.0, 1.0)))
        phi_d = float(np.arctan2(-a_left, az_eff + self.g))
        thrust_d = float(self.m * D)

        return phi_d, theta_d, thrust_d

    def to_magis_rc(
        self,
        phi_d,
        theta_d,
        thrust_d,
        yaw_meas=0.0,
        max_angle_deg=25.0,
        rc_hover=1500,
        k_thrust=550.0,
        kp_yaw=4.0
    ):
        if not np.all(np.isfinite([phi_d, theta_d, thrust_d, yaw_meas])):
            return 1500, 1500, rc_hover, 1500

        rc_per_deg = 500.0 / max_angle_deg
        rc_roll = int(np.clip(round(1500 - np.degrees(phi_d) * rc_per_deg), 1000, 2000))
        rc_pitch = int(np.clip(round(1500 + np.degrees(theta_d) * rc_per_deg), 1000, 2000))
        rc_throttle = int(
            np.clip(
                round(rc_hover + k_thrust * (thrust_d - self.m * self.g)),
                1000,
                2000
            )
        )
        rc_yaw = int(
            np.clip(
                round(1500 - kp_yaw * (0.0 - np.degrees(yaw_meas))),
                1000,
                2000
            )
        )

        return rc_roll, rc_pitch, rc_throttle, rc_yaw


# ==========================================
# 6. HELPERS & 3D VISUALIZATION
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
    n_seg = 36
    angles = np.linspace(0, 2 * np.pi, n_seg + 1)

    for i in range(n_seg):
        p1 = [
            traj_node.R * np.cos(angles[i]),
            traj_node.R * np.sin(angles[i]),
            traj_node.z0
        ]
        p2 = [
            traj_node.R * np.cos(angles[i + 1]),
            traj_node.R * np.sin(angles[i + 1]),
            traj_node.z0
        ]
        add_capsule(scene, p1, p2, 0.003, [0.6, 0.6, 0.6, 0.45])

    if scene.ngeom < scene.maxgeom:
        mujoco.mjv_initGeom(
            scene.geoms[scene.ngeom],
            mujoco.mjtGeom.mjGEOM_SPHERE,
            np.array([0.025, 0.0, 0.0], dtype=np.float64),
            np.asarray(target_pos, dtype=np.float64),
            np.eye(3, dtype=np.float64).flatten(),
            np.array([1.0, 0.15, 0.15, 0.9], dtype=np.float32),
        )
        scene.ngeom += 1

    pts = list(trail_pts)
    for i in range(len(pts) - 1):
        add_capsule(scene, pts[i], pts[i + 1], 0.003, [0.1, 0.6, 1.0, 0.85])


# ==========================================
# 7. MAIN 4-MOTOR VISION-IN-THE-LOOP SIMULATION
# ==========================================
if __name__ == "__main__":
    model = mujoco.MjModel.from_xml_string(PLUTO_ARUCO_MJCF)

    tex_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, "aruco_tex")
    aruco_rgb = create_aruco_texture(aruco_id=0)
    model.tex_data[model.tex_adr[tex_id]:model.tex_adr[tex_id] + aruco_rgb.size] = aruco_rgb.flatten()

    data = mujoco.MjData(model)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pluto")
    renderer = mujoco.Renderer(model, height=IMG_HEIGHT, width=IMG_WIDTH)

    vision_node = VisionLocalizationNode()
    motor_plant = PlutoQuadMotorPlant()

    dt_inner = model.opt.timestep  # 500 Hz MagisV2 inner attitude + motor mixer loop
    dt_outer = 0.02                # 50 Hz Camera & Offboard controller loop
    substeps = int(dt_outer / dt_inner)

    kp_att = np.array([0.030, 0.030, 0.020])
    kd_att = np.array([0.0035, 0.0035, 0.0025])

    hover_cmd = (0.0, 0.0, DRONE_MASS * GRAVITY)
    wifi_buffer = deque([hover_cmd, hover_cmd])  # 40 ms 2.4 GHz Wi-Fi delay

    ctrl = YourTrajectoryController(dt=dt_outer, alpha=0.15)
    traj_node = CircularSineWaveNode(
        radius=0.45,
        omega=1.0,
        z_center=0.85,
        z_amp=0.15,
        waves_per_lap=3
    )

    trail_pts = deque(maxlen=150)
    vision_err_cm, track_err_cm = [], []
    sim_time = 0.0

    print("\nLaunching 4-Motor Telemetry + Vision-in-the-Loop MuJoCo Simulation...")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()

            # 1. Overhead Camera + OpenCV ArUco Pose Detection
            renderer.update_scene(data, camera="overhead_cam")
            cam_rgb = renderer.render()
            pos_aruco, yaw_aruco, tag_ok, cam_bgr = vision_node.detect_pose(cam_rgb)

            # 2. Outer Cascaded Position-Velocity Controller
            pos_d, vel_d = traj_node.get_setpoint(sim_time)
            if tag_ok:
                new_cmd = ctrl.compute(pos_aruco, yaw_aruco, pos_d, vel_d)
            else:
                new_cmd = hover_cmd

            # Read current body roll & pitch + individual motor percentages
            cur_phi, cur_theta, _ = quat_to_euler(data.xquat[body_id])
            m_pct = (motor_plant.motor_forces / MAX_MOTOR_THRUST) * 100.0
            rc_r, rc_p, rc_t, rc_y = ctrl.to_magis_rc(*new_cmd, yaw_meas=yaw_aruco)
            cmd_phi, cmd_theta, _ = new_cmd

            tilt_txt = (
                f"Tilt (deg) | Roll:{np.degrees(cur_phi):+5.1f} (cmd {np.degrees(cmd_phi):+5.1f}) "
                f"Pitch:{np.degrees(cur_theta):+5.1f} (cmd {np.degrees(cmd_theta):+5.1f})"
            )
            motor_txt = (
                f"Motors (%) | FL:{m_pct.item(0):4.0f} FR:{m_pct.item(1):4.0f} "
                f"BL:{m_pct.item(2):4.0f} BR:{m_pct.item(3):4.0f} | RC T:{rc_t}"
            )

            cv2.putText(
                cam_bgr, tilt_txt, (12, IMG_HEIGHT - 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, (0, 255, 255), 1
            )
            cv2.putText(
                cam_bgr, motor_txt, (12, IMG_HEIGHT - 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 220, 0), 1
            )

            cv2.imshow("Overhead Ceiling Camera (4-Motor Pluto 1.2 Telemetry)", cam_bgr)
            if cv2.waitKey(1) & 0xFF == 27:
                break

            # 3. 40ms 2.4 GHz Wi-Fi Latency Buffer
            phi_d, theta_d, thrust_d = wifi_buffer.popleft()
            wifi_buffer.append(new_cmd)

            phi_d = np.clip(phi_d, -0.436, 0.436)
            theta_d = np.clip(theta_d, -0.436, 0.436)
            thrust_d = np.clip(thrust_d, 0.0, 4.0 * MAX_MOTOR_THRUST)

            # 4. 500 Hz MagisV2 Inner Attitude + 4-Motor Mixer & Spool-Up Physics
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

            # 5. Update 3D Viewer & Log Errors
            true_pos = data.xpos[body_id].copy()
            sim_time += dt_outer
            trail_pts.append(true_pos.copy())

            if sim_time >= 3.0:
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
        print("\n--- 4-MOTOR VISION-IN-THE-LOOP RESULTS (t >= 3.0s) ---")
        print(f"OpenCV ArUco Pose Estimation RMSE : {np.sqrt(np.mean(np.square(vision_err_cm))):.2f} cm")
        print(f"Closed-Loop 3D Trajectory RMSE    : {np.sqrt(np.mean(np.square(track_err_cm))):.2f} cm")
