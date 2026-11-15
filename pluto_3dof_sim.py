import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# 1. TRAJECTORY GENERATOR NODE
# ==========================================
class CircularSineWaveNode:
    def __init__(self, radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3):
        """
        Generates a 3D trajectory: horizontal circle + vertical sine wave.
        waves_per_lap (N): number of sine wave peaks per full 360-deg circle.
        """
        self.R = radius
        self.w = omega
        self.z0 = z_center
        self.Az = z_amp
        self.N = waves_per_lap

    def get_setpoint(self, t):
        # Smooth ramp-in over the first 2 seconds so takeoff isn't jerky
        ramp = min(1.0, t / 2.0)

        # Position Setpoint [xd, yd, zd]
        xd = self.R * np.cos(self.w * t)
        yd = self.R * np.sin(self.w * t)
        zd = self.z0 + (ramp * self.Az) * np.sin(self.N * self.w * t)

        # Feedforward Velocity Setpoint [vxd, vyd, vzd]
        vxd = -self.R * self.w * np.sin(self.w * t)
        vyd =  self.R * self.w * np.cos(self.w * t)
        vzd =  (ramp * self.Az) * (self.N * self.w) * np.cos(self.N * self.w * t)

        return np.array([xd, yd, zd]), np.array([vxd, vyd, vzd])


# ==========================================
# 2. PLUTO 1.2 PHYSICS & MAGIS-V2 SIMULATOR
# ==========================================
class Pluto12Sim:
    def __init__(self, dt=0.02):
        self.dt = dt
        self.m = 0.056       # Mass (kg) from Table 1 of your paper
        self.g = 9.81        # Gravity (m/s^2)
        self.drag = 0.02     # Linear aerodynamic drag coefficient
        self.tau_att = 0.06  # MagisV2 inner attitude time constant (~60ms)

        # State: [x, y, z, vx, vy, vz, phi, theta, psi]
        self.state = np.zeros(9)

    def step(self, phi_cmd, theta_cmd, thrust_cmd):
        x, y, z, vx, vy, vz, phi, theta, psi = self.state

        # Clamp commands to Pluto 1.2 physical limits
        phi_cmd = np.clip(phi_cmd, -0.45, 0.45)
        theta_cmd = np.clip(theta_cmd, -0.45, 0.45)
        thrust_cmd = np.clip(thrust_cmd, 0.0, 1.5)

        # Inner Loop (MagisV2 Attitude Stabilization dynamics)
        phi += (phi_cmd - phi) * (self.dt / self.tau_att)
        theta += (theta_cmd - theta) * (self.dt / self.tau_att)

        # Translational Accelerations (Global Frame, psi = 0)
        ax = (thrust_cmd * np.sin(theta) - self.drag * vx) / self.m
        ay = (-thrust_cmd * np.sin(phi) * np.cos(theta) - self.drag * vy) / self.m
        az = (thrust_cmd * np.cos(phi) * np.cos(theta) - self.m * self.g - self.drag * vz) / self.m

        # Integrate velocity and position
        vx += ax * self.dt
        vy += ay * self.dt
        vz += az * self.dt
        x += vx * self.dt
        y += vy * self.dt
        z = max(0.0, z + vz * self.dt)

        self.state = np.array([x, y, z, vx, vy, vz, phi, theta, psi])


# ==========================================
# 3. YOUR CASCADED CONTROLLER (PAGE 2 & 4)
# ==========================================
class YourTrajectoryController:
    def __init__(self, dt=0.02):
        self.dt = dt
        self.m = 0.056
        self.g = 9.81

        # Outer Position PID Gains
        self.kp_pos = np.array([2.2, 2.2, 3.5])
        self.ki_pos = np.array([0.1, 0.1, 0.2])

        # Inner Velocity PID Gains
        self.kp_vel = np.array([3.5, 3.5, 5.0])
        self.ki_vel = np.array([0.4, 0.4, 0.8])
        self.kd_vel = np.array([0.15, 0.15, 0.2])

        self.int_pos = np.zeros(3)
        self.int_vel = np.zeros(3)
        self.prev_err_vel = np.zeros(3)

    def compute(self, pos, vel, pos_d, vel_d):
        # --- PAGE 2: Outer Position Loop ---
        err_pos = pos_d - pos
        self.int_pos = np.clip(self.int_pos + err_pos * self.dt, -1.0, 1.0)
        v_cmd = vel_d + self.kp_pos * err_pos + self.ki_pos * self.int_pos

        # --- PAGE 2: Inner Velocity Loop ---
        err_vel = v_cmd - vel
        self.int_vel = np.clip(self.int_vel + err_vel * self.dt, -2.0, 2.0)
        der_vel = (err_vel - self.prev_err_vel) / self.dt
        self.prev_err_vel = err_vel

        a_cmd = self.kp_vel * err_vel + self.ki_vel * self.int_vel + self.kd_vel * der_vel
        ax, ay, az = a_cmd

        # --- PAGE 4: Your Nonlinear Thrust Vectoring Equations ---
        D = np.sqrt(ax**2 + ay**2 + (az + self.g)**2)
        theta_d = np.arcsin(np.clip(ax / D, -1.0, 1.0))
        phi_d = np.arctan2(-ay, az + self.g)
        thrust_d = self.m * D

        return phi_d, theta_d, thrust_d


# ==========================================
# 4. RUN SIMULATION & PLOT WITH BASE CIRCLE
# ==========================================
if __name__ == "__main__":
    dt = 0.02  # 50 Hz control loop
    sim = Pluto12Sim(dt=dt)
    ctrl = YourTrajectoryController(dt=dt)
    traj_node = CircularSineWaveNode(radius=0.6, omega=0.6, z_center=1.0, z_amp=0.25, waves_per_lap=3)

    t_steps = np.arange(0, 15.0, dt)
    actual_traj, target_traj = [], []

    for t in t_steps:
        pos_d, vel_d = traj_node.get_setpoint(t)
        phi_d, theta_d, thrust_d = ctrl.compute(sim.state[:3], sim.state[3:6], pos_d, vel_d)
        sim.step(phi_d, theta_d, thrust_d)

        actual_traj.append(sim.state[:3].copy())
        target_traj.append(pos_d.copy())

    actual_traj = np.array(actual_traj)
    target_traj = np.array(target_traj)

    # --- ENHANCED 3D VISUALIZATION ---
    fig = plt.figure(figsize=(12, 5.5))
    ax1 = fig.add_subplot(121, projection='3d')

    # 1. Flat Reference Circle at z = z0
    theta_ring = np.linspace(0, 2 * np.pi, 200)
    ref_x = traj_node.R * np.cos(theta_ring)
    ref_y = traj_node.R * np.sin(theta_ring)
    ref_z = np.full_like(theta_ring, traj_node.z0)
    ax1.plot(ref_x, ref_y, ref_z, color='gray', linestyle=':', linewidth=1.8, label='Base Circle (z = 1.0m)')

    # 2. Target 3D Wave & Actual Drone Trajectory
    ax1.plot(target_traj[:, 0], target_traj[:, 1], target_traj[:, 2], 'r--', linewidth=1.5, label='Target 3D Wave')
    ax1.plot(actual_traj[:, 0], actual_traj[:, 1], actual_traj[:, 2], 'b-', linewidth=2.0, label='Pluto 1.2 Actual')

    # 3. Vertical drop-lines to show height relative to the base circle
    for i in range(0, len(actual_traj), 15):
        ax1.plot(
            [actual_traj[i, 0], actual_traj[i, 0]],
            [actual_traj[i, 1], actual_traj[i, 1]],
            [traj_node.z0, actual_traj[i, 2]],
            color='cornflowerblue', alpha=0.45, linewidth=0.9
        )

    # Mark Takeoff Point
    ax1.scatter([0.0], [0.0], [0.0], color='green', s=50, label='Takeoff (0,0,0)')

    ax1.set_title('3D Trajectory Around Reference Circle')
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_zlabel('Z (m)')
    ax1.set_zlim(0, 1.5)
    ax1.legend(loc='upper left', fontsize=8)

    # Right Subplot: Altitude Sine Wave vs Base Circle Altitude
    ax2 = fig.add_subplot(122)
    ax2.axhline(traj_node.z0, color='gray', linestyle=':', linewidth=1.5, label='Base Circle Altitude (1.0m)')
    ax2.plot(t_steps, target_traj[:, 2], 'r--', label='Target Z (Sine Wave)')
    ax2.plot(t_steps, actual_traj[:, 2], 'b-', label='Actual Z')
    ax2.set_title('Vertical Sine Wave About Reference Circle')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Altitude Z (m)')
    ax2.grid(True, alpha=0.3)
    ax2.legend()

    plt.tight_layout()
    plt.show()
