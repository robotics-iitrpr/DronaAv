import numpy as np
import matplotlib.pyplot as plt
from collections import deque

# ==========================================
# 1. TRAJECTORY GENERATOR NODE
# ==========================================
class CircularSineWaveNode:
    def __init__(self, radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3):
        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap

    def get_setpoint(self, t):
        ramp = min(1.0, t / 2.0)
        xd = self.R * np.cos(self.w * t)
        yd = self.R * np.sin(self.w * t)
        zd = self.z0 + (ramp * self.Az) * np.sin(self.N * self.w * t)

        vxd = -self.R * self.w * np.sin(self.w * t)
        vyd =  self.R * self.w * np.cos(self.w * t)
        vzd =  (ramp * self.Az) * (self.N * self.w) * np.cos(self.N * self.w * t)

        return np.array([xd, yd, zd]), np.array([vxd, vyd, vzd])


# ==========================================
# 2. FULL 6-DOF PLUTO 1.2 + MAGIS-V2 SIMULATOR
# ==========================================
class Pluto12Full6DOFSim:
    def __init__(self, dt_inner=0.002):
        self.dt = dt_inner  # 500 Hz MagisV2 inner loop

        # Exact Pluto 1.2 Parameters (Table 1 of IFAC Paper)
        self.m = 0.056
        self.g = 9.81
        self.L = 0.065
        self.k = 2.83e-8
        self.b = 1.55e-10
        self.Ix = 6.50e-5
        self.Iy = 6.21e-5
        self.Iz = 1.18e-4
        self.I = np.diag([self.Ix, self.Iy, self.Iz])
        self.I_inv = np.diag([1.0 / self.Ix, 1.0 / self.Iy, 1.0 / self.Iz])

        self.drag = 0.02
        self.omega_max = 30000.0 * (2.0 * np.pi / 60.0)

        # MagisV2 Inner Attitude PD Gains
        self.kp_att = np.array([0.015, 0.015, 0.010])
        self.kd_att = np.array([0.0012, 0.0012, 0.0015])

        self.state = np.zeros(12)

    def _motor_mixing_and_saturation(self, thrust_d, tau_d):
        tx, ty, tz = tau_d
        c_T = thrust_d / (4.0 * self.k)
        c_x = tx / (2.0 * self.L * self.k)
        c_y = ty / (2.0 * self.L * self.k)
        c_z = tz / (4.0 * self.b)

        w_sq = np.array([
            c_T - c_x - c_y - c_z,
            c_T - c_x + c_y + c_z,
            c_T + c_x + c_y - c_z,
            c_T + c_x - c_y + c_z
        ])
        w0, w1, w2, w3 = np.clip(w_sq, 0.0, self.omega_max**2)

        T_actual = self.k * (w0 + w1 + w2 + w3)
        tx_actual = self.L * self.k * (-w0 - w1 + w2 + w3)
        ty_actual = self.L * self.k * (-w0 + w1 + w2 - w3)
        tz_actual = self.b * (-w0 + w1 - w2 + w3)

        return T_actual, np.array([tx_actual, ty_actual, tz_actual])

    def step_inner(self, phi_d, theta_d, thrust_d, psi_d=0.0):
        x, y, z, vx, vy, vz, phi, theta, psi, p, q, r = self.state

        phi_d = np.clip(phi_d, -0.436, 0.436)
        theta_d = np.clip(theta_d, -0.436, 0.436)

        att_err = np.array([phi_d - phi, theta_d - theta, psi_d - psi])
        rates = np.array([p, q, r])
        tau_d = self.kp_att * att_err - self.kd_att * rates

        T_act, tau_act = self._motor_mixing_and_saturation(thrust_d, tau_d)

        ox, oy, oz = self.I_inv @ (tau_act - np.cross(rates, self.I @ rates))
        p += ox * self.dt
        q += oy * self.dt
        r += oz * self.dt

        c_phi, s_phi = np.cos(phi), np.sin(phi)
        c_th, t_th = max(np.cos(theta), 1e-3), np.tan(theta)

        phi += (p + q * s_phi * t_th + r * c_phi * t_th) * self.dt
        theta += (q * c_phi - r * s_phi) * self.dt
        psi += ((q * s_phi + r * c_phi) / c_th) * self.dt

        c_psi, s_psi = np.cos(psi), np.sin(psi)
        R02 = c_psi * np.sin(theta) * c_phi + s_psi * s_phi
        R12 = s_psi * np.sin(theta) * c_phi - c_psi * s_phi
        R22 = np.cos(theta) * c_phi

        ax = (T_act * R02 - self.drag * vx) / self.m
        ay = (T_act * R12 - self.drag * vy) / self.m
        az = (T_act * R22 - self.m * self.g - self.drag * vz) / self.m

        vx += ax * self.dt
        vy += ay * self.dt
        vz += az * self.dt
        x += vx * self.dt
        y += vy * self.dt
        z = max(0.0, z + vz * self.dt)

        self.state = np.array([x, y, z, vx, vy, vz, phi, theta, psi, p, q, r])


# ==========================================
# 3. CONTROLLER WITH ALPHA FILTER & ANTI-WINDUP
# ==========================================
class YourTrajectoryController:
    def __init__(self, dt=0.02, alpha=0.35):
        self.dt = dt
        self.m = 0.056
        self.g = 9.81
        self.alpha = alpha

        self.kp_pos = np.array([1.8, 1.8, 3.0])
        self.ki_pos = np.array([0.08, 0.08, 0.15])

        self.kp_vel = np.array([3.0, 3.0, 4.5])
        self.ki_vel = np.array([0.3, 0.3, 0.6])
        self.kd_vel = np.array([0.10, 0.10, 0.15])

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
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -0.8, 0.8)
        v_cmd = vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos

        err_vel = v_cmd - vel_est
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -1.5, 1.5)
        der_vel = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel

        ax, ay, az = self.kp_vel * err_vel + self.ki_vel * self.int_vel + self.kd_vel * der_vel

        D = np.sqrt(ax**2 + ay**2 + (az + self.g)**2)
        theta_d = np.arcsin(np.clip(ax / D, -1.0, 1.0))
        phi_d = np.arctan2(-ay, az + self.g)
        thrust_d = self.m * D

        return phi_d, theta_d, thrust_d


# ==========================================
# 4. RUN SIMULATION & PLOT GRAPHS + ERRORS
# ==========================================
if __name__ == "__main__":
    dt_outer = 0.02
    dt_inner = 0.002
    substeps = int(dt_outer / dt_inner)

    # 2-frame FIFO queue simulating 40ms 2.4 GHz Wi-Fi MSP latency
    wifi_buffer = deque([(0.0, 0.0, 0.056 * 9.81), (0.0, 0.0, 0.056 * 9.81)])

    sim = Pluto12Full6DOFSim(dt_inner=dt_inner)
    ctrl = YourTrajectoryController(dt=dt_outer, alpha=0.35)
    traj_node = CircularSineWaveNode(radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3)

    t_steps = np.arange(0, 15.0, dt_outer)
    actual_traj, target_traj, actual_angles, cmd_angles = [], [], [], []

    for t in t_steps:
        pos_cam = sim.state[:3] + np.random.normal(0, 0.004, 3)

        pos_d, vel_d = traj_node.get_setpoint(t)
        new_cmd = ctrl.compute(pos_cam, pos_d, vel_d)

        phi_d, theta_d, thrust_d = wifi_buffer.popleft()
        wifi_buffer.append(new_cmd)

        for _ in range(substeps):
            sim.step_inner(phi_d, theta_d, thrust_d, psi_d=0.0)

        actual_traj.append(sim.state[:3].copy())
        target_traj.append(pos_d.copy())
        actual_angles.append(np.degrees(sim.state[6:8]).copy())
        cmd_angles.append(np.degrees([phi_d, theta_d]).copy())

    actual_traj = np.array(actual_traj)
    target_traj = np.array(target_traj)
    actual_angles = np.array(actual_angles)
    cmd_angles = np.array(cmd_angles)

    # --- CALCULATE TRACKING ERRORS (IN CENTIMETERS) ---
    errors_cm = (target_traj - actual_traj) * 100.0  # [err_x, err_y, err_z] in cm
    total_err_cm = np.linalg.norm(errors_cm, axis=1)

    # Steady-state RMSE (ignoring the first 2.5s takeoff climb)
    steady_idx = t_steps >= 2.5
    rmse_x = np.sqrt(np.mean(errors_cm[steady_idx, 0]**2))
    rmse_y = np.sqrt(np.mean(errors_cm[steady_idx, 1]**2))
    rmse_z = np.sqrt(np.mean(errors_cm[steady_idx, 2]**2))
    rmse_3d = np.sqrt(np.mean(total_err_cm[steady_idx]**2))

    print("\n==================================================")
    print("  STEADY-STATE TRACKING ERROR SUMMARY (t >= 2.5s)")
    print("==================================================")
    print(f"  X-Axis RMSE     : {rmse_x:.2f} cm")
    print(f"  Y-Axis RMSE     : {rmse_y:.2f} cm")
    print(f"  Z-Axis RMSE     : {rmse_z:.2f} cm")
    print(f"  Total 3D RMSE   : {rmse_3d:.2f} cm")
    print("==================================================\n")

    # --- 4-PANEL DASHBOARD (GRAPHS + ERRORS) ---
    fig = plt.figure(figsize=(14, 9))

    # Panel 1: 3D Trajectory Around Reference Circle
    ax1 = fig.add_subplot(221, projection='3d')
    theta_ring = np.linspace(0, 2 * np.pi, 200)
    ax1.plot(traj_node.R * np.cos(theta_ring), traj_node.R * np.sin(theta_ring),
             np.full_like(theta_ring, traj_node.z0), color='gray', linestyle=':', label='Base Circle (1.0m)')
    ax1.plot(target_traj[:, 0], target_traj[:, 1], target_traj[:, 2], 'r--', label='Target Wave')
    ax1.plot(actual_traj[:, 0], actual_traj[:, 1], actual_traj[:, 2], 'b-', linewidth=2, label='6-DOF + WiFi Lag')
    ax1.scatter(0.0, 0.0, 0.0, color='green', s=40, label='Takeoff')
    ax1.set_title(f'6-DOF 3D Trajectory (3D RMSE: {rmse_3d:.1f} cm)')
    ax1.set_xlabel('X (m)'); ax1.set_ylabel('Y (m)'); ax1.set_zlabel('Z (m)')
    ax1.legend(loc='upper left', fontsize=8)

    # Panel 2: Position Tracking Errors (cm)
    ax2 = fig.add_subplot(222)
    ax2.axhline(0, color='black', linewidth=0.8)
    ax2.plot(t_steps, errors_cm[:, 0], 'r-', label=f'Error X (RMSE: {rmse_x:.1f} cm)')
    ax2.plot(t_steps, errors_cm[:, 1], 'g-', label=f'Error Y (RMSE: {rmse_y:.1f} cm)')
    ax2.plot(t_steps, errors_cm[:, 2], 'b-', label=f'Error Z (RMSE: {rmse_z:.1f} cm)')
    ax2.set_ylim(-25, 25)
    ax2.set_title('Position Tracking Errors (Target - Actual)')
    ax2.set_xlabel('Time (s)'); ax2.set_ylabel('Error (cm)')
    ax2.grid(True, alpha=0.3); ax2.legend(fontsize=8)
    # Panel 3: Altitude Sine Wave Tracking
    ax3 = fig.add_subplot(223)
    ax3.axhline(traj_node.z0, color='gray', linestyle=':', label='Base Altitude (1.0m)')
    ax3.plot(t_steps, target_traj[:, 2], 'r--', label='Target Z')
    ax3.plot(t_steps, actual_traj[:, 2], 'b-', label='Actual Z')
    ax3.set_title('Altitude Sine Wave Tracking')
    ax3.set_xlabel('Time (s)'); ax3.set_ylabel('Z (m)')
    ax3.grid(True, alpha=0.3); ax3.legend(fontsize=8)
    # Panel 4: Live Roll & Pitch Tilt Angles
    ax4 = fig.add_subplot(224)
    ax4.plot(t_steps, cmd_angles[:, 0], 'c--', alpha=0.7, label='Cmd Roll (φ_d)')
    ax4.plot(t_steps, actual_angles[:, 0], 'b-', label='Actual Roll (φ)')
    ax4.plot(t_steps, cmd_angles[:, 1], 'm--', alpha=0.7, label='Cmd Pitch (θ_d)')
    ax4.plot(t_steps, actual_angles[:, 1], 'r-', label='Actual Pitch (θ)')
    ax4.set_title('Drone Tilt Angles (Roll & Pitch)')
    ax4.set_xlabel('Time (s)'); ax4.set_ylabel('Angle (degrees)')
    ax4.grid(True, alpha=0.3); ax4.legend(fontsize=8)
    plt.tight_layout()
    plt.show()