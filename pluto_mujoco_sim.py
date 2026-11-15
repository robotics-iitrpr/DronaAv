import time
import numpy as np
from collections import deque
import mujoco
import mujoco.viewer

# ==========================================
# 1. PLUTO 1.2 MJCF 3D MODEL
# ==========================================
PLUTO_MJCF = """
<mujoco model="pluto_1_2">
  <option timestep="0.002" gravity="0 0 -9.81" density="1.225" viscosity="1.8e-5"/>

  <visual>
    <headlight diffuse="0.7 0.7 0.7" ambient="0.3 0.3 0.3" specular="0.1 0.1 0.1"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="135" elevation="-25"/>
  </visual>

  <asset>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge"
             rgb1="0.22 0.25 0.30" rgb2="0.16 0.18 0.22" markrgb="0.4 0.45 0.5"
             width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.1"/>
  </asset>

  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="3 3 0.05" type="plane" material="groundplane"/>

    <!-- World Origin Axes (X=Red, Y=Green) -->
    <geom type="cylinder" fromto="0 0 0.002 0.25 0 0.002" size="0.004" rgba="1 0 0 0.7" contype="0" conaffinity="0"/>
    <geom type="cylinder" fromto="0 0 0.002 0 0.25 0.002" size="0.004" rgba="0 1 0 0.7" contype="0" conaffinity="0"/>

    <!-- Pluto 1.2 Quadcopter Body (Resting cleanly at z = 0.015 m) -->
    <body name="pluto" pos="0 0 0.015">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="0.056" diaginertia="6.50e-5 6.21e-5 1.18e-4"/>

      <!-- Central Hub & Red Nose Pointer (+X forward) -->
      <geom name="hub" type="box" size="0.022 0.018 0.010" rgba="0.15 0.15 0.18 1"/>
      <geom name="nose" type="cylinder" fromto="0.018 0 0.005 0.045 0 0.005" size="0.0035" rgba="1 0.2 0.2 1"/>

      <!-- X-Frame Arms -->
      <geom name="arm_fl" type="cylinder" fromto="0 0 0  0.046  0.046 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_fr" type="cylinder" fromto="0 0 0  0.046 -0.046 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_bl" type="cylinder" fromto="0 0 0 -0.046  0.046 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>
      <geom name="arm_br" type="cylinder" fromto="0 0 0 -0.046 -0.046 0" size="0.0025" rgba="0.3 0.3 0.35 1"/>

      <!-- 4 Propeller Discs -->
      <geom name="prop_fl" type="cylinder" pos=" 0.046  0.046 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 0.5"/>
      <geom name="prop_fr" type="cylinder" pos=" 0.046 -0.046 0.008" size="0.027 0.001" rgba="0.1 0.6 1.0 0.5"/>
      <geom name="prop_bl" type="cylinder" pos="-0.046  0.046 0.008" size="0.027 0.001" rgba="0.9 0.9 0.9 0.5"/>
      <geom name="prop_br" type="cylinder" pos="-0.046 -0.046 0.008" size="0.027 0.001" rgba="0.9 0.9 0.9 0.5"/>
    </body>
  </worldbody>
</mujoco>
"""


# ==========================================
# 2. TRAJECTORY GENERATOR NODE (WITH SMOOTH TAKEOFF RAMP)
# ==========================================
class CircularSineWaveNode:
    def __init__(self, radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3):
        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap

    def get_setpoint(self, t):
        # Smooth 2.5s ramp from floor (0.015m) to circle orbit so takeoff never overshoots
        ramp = min(1.0, t / 2.5)
        smooth_ramp = 0.5 * (1.0 - np.cos(np.pi * ramp))  # Cosine S-curve (0 -> 1)

        xd = smooth_ramp * self.R * np.cos(self.w * t)
        yd = smooth_ramp * self.R * np.sin(self.w * t)
        zd = 0.015 + smooth_ramp * (self.z0 - 0.015) + (smooth_ramp * self.Az) * np.sin(self.N * self.w * t)

        # Feedforward velocity (active once takeoff ramp completes)
        vxd = -smooth_ramp * self.R * self.w * np.sin(self.w * t)
        vyd =  smooth_ramp * self.R * self.w * np.cos(self.w * t)
        vzd =  (smooth_ramp * self.Az) * (self.N * self.w) * np.cos(self.N * self.w * t)

        return np.array([xd, yd, zd]), np.array([vxd, vyd, vzd])


# ==========================================
# 3. YOUR SMOOTHED CASCADED CONTROLLER
# ==========================================
class YourTrajectoryController:
    def __init__(self, dt=0.02, alpha=0.15):
        self.dt = dt
        self.m = 0.056
        self.g = 9.81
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

    def compute(self, pos_meas, pos_d, vel_d):
        vel_est = self.estimate_velocity(pos_meas)

        err_pos = pos_d - pos_meas
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -0.6, 0.6)
        v_cmd = vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos

        err_vel = v_cmd - vel_est
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -1.2, 1.2)
        der_vel = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel

        ax, ay, az = self.kp_vel * err_vel + self.ki_vel * self.int_vel + self.kd_vel * der_vel

        # Page 4 Nonlinear Thrust Vectoring
        D = np.sqrt(ax**2 + ay**2 + (az + self.g)**2)
        theta_d = np.arcsin(np.clip(ax / D, -1.0, 1.0))
        phi_d = np.arctan2(-ay, az + self.g)
        thrust_d = self.m * D

        return phi_d, theta_d, thrust_d


# ==========================================
# 4. HELPER: QUATERNION TO EULER & 3D MARKERS
# ==========================================
def quat_to_euler(q):
    w, x, y, z = q
    roll  = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0))
    yaw   = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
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
    # 1. Gray Reference Circle (36 segments at z = 1.0 m)
    n_seg = 36
    angles = np.linspace(0, 2 * np.pi, n_seg + 1)
    for i in range(n_seg):
        p1 = [traj_node.R * np.cos(angles[i]), traj_node.R * np.sin(angles[i]), traj_node.z0]
        p2 = [traj_node.R * np.cos(angles[i + 1]), traj_node.R * np.sin(angles[i + 1]), traj_node.z0]
        add_capsule(scene, p1, p2, 0.003, [0.6, 0.6, 0.6, 0.45])

    # 2. Glowing Red Sphere = Target Waypoint (pos_d)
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

    # 3. Blue Trail of Recent Drone Positions
    pts = list(trail_pts)
    for i in range(len(pts) - 1):
        add_capsule(scene, pts[i], pts[i + 1], 0.003, [0.1, 0.6, 1.0, 0.85])


# ==========================================
# 5. MAIN INTERACTIVE MUJOCO SIMULATION LOOP
# ==========================================
if __name__ == "__main__":
    model = mujoco.MjModel.from_xml_string(PLUTO_MJCF)
    data = mujoco.MjData(model)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "pluto")

    dt_inner = model.opt.timestep  # 0.002s (500 Hz MagisV2 inner loop)
    dt_outer = 0.02                # 0.020s (50 Hz Camera & Python loop)
    substeps = int(dt_outer / dt_inner)

    # Stiff, well-damped MagisV2 Inner Attitude PD Gains
    kp_att = np.array([0.030, 0.030, 0.020])
    kd_att = np.array([0.0035, 0.0035, 0.0025])

    # 40ms 2.4 GHz Wi-Fi Delay Buffer
    wifi_buffer = deque([(0.0, 0.0, 0.056 * 9.81), (0.0, 0.0, 0.056 * 9.81)])

    ctrl = YourTrajectoryController(dt=dt_outer, alpha=0.15)
    traj_node = CircularSineWaveNode(radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3)

    trail_pts = deque(maxlen=150)
    err_history = []
    sim_time = 0.0

    print("\nLaunching MuJoCo 3D Simulation...")
    print("Red Ball = Target Waypoint | Blue Trail = Pluto 1.2 Actual Path\n")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.time()

            # 1. Read Ground-Truth Position + 4mm Simulated ArUco Camera Noise
            true_pos = data.xpos[body_id].copy()
            pos_cam = true_pos + np.random.normal(0, 0.004, 3)

            # 2. Compute Outer Controller & Trajectory Setpoint (50 Hz)
            pos_d, vel_d = traj_node.get_setpoint(sim_time)
            new_cmd = ctrl.compute(pos_cam, pos_d, vel_d)

            # 3. Apply 40ms 2.4 GHz Wi-Fi Latency Buffer
            phi_d, theta_d, thrust_d = wifi_buffer.popleft()
            wifi_buffer.append(new_cmd)

            phi_d = np.clip(phi_d, -0.436, 0.436)
            theta_d = np.clip(theta_d, -0.436, 0.436)
            thrust_d = np.clip(thrust_d, 0.0, 1.5)
            # 4. Run 500 Hz MagisV2 Attitude Stabilization & Rigid-Body Physics
            for _ in range(substeps):
                phi, theta, psi = quat_to_euler(data.xquat[body_id])
                p, q, r = data.qvel[3:6]
                att_err = np.array([phi_d - phi, theta_d - theta, 0.0 - psi])
                tau_body = kp_att * att_err - kd_att * np.array([p, q, r])
                rot_mat = data.xmat[body_id].reshape(3, 3)
                force_world = rot_mat @ np.array([0.0, 0.0, thrust_d])
                torque_world = rot_mat @ tau_body
                lin_vel = data.qvel[0:3]
                drag_world = -0.02 * lin_vel
                data.xfrc_applied[body_id, 0:3] = force_world + drag_world
                data.xfrc_applied[body_id, 3:6] = torque_world
                mujoco.mj_step(model, data)
            # 5. Update 3D Visuals & Log Steady-State Error
            sim_time += dt_outer
            trail_pts.append(true_pos.copy())
            if sim_time >= 3.0:
                err_history.append(np.linalg.norm(pos_d - true_pos) * 100.0)
            draw_visual_guides(viewer.user_scn, traj_node, pos_d, trail_pts)
            viewer.sync()
            elapsed = time.time() - step_start
            if elapsed < dt_outer:
                time.sleep(dt_outer - elapsed)
            if err_history:
                print(f"MuJoCo Steady-State 3D RMSE (t >= 3.0s): {np.sqrt(np.mean(np.square(err_history))):.2f} cm")