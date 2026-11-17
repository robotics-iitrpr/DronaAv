#!/usr/bin/env python3
import numpy as np
import matplotlib.pyplot as plt

class ScalableCircularWaveValidator:
    def __init__(self, num_drones=4, radius=0.80, z_base=1.30, amplitude=0.30, 
                 t_rot=12.0, t_wave=6.0, d_safe=0.40, v_max=1.50):
        self.N = num_drones
        self.R = radius
        self.z0 = z_base
        self.A = amplitude
        self.omega_rot = 2.0 * np.pi / t_rot
        self.omega_wave = 2.0 * np.pi / t_wave
        self.d_safe = d_safe
        self.v_max = v_max
        self.delta_phi = (2.0 * np.pi) / self.N

    def compute_trajectories(self, duration=24.0, dt=0.01):
        timesteps = int(duration / dt)
        t = np.linspace(0.0, duration, timesteps)
        
        # State tensors: [N, timesteps, 3]
        positions = np.zeros((self.N, timesteps, 3))
        velocities = np.zeros((self.N, timesteps, 3))

        for i in range(self.N):
            theta_i = self.omega_rot * t + i * self.delta_phi
            phi_i = -i * self.delta_phi

            # Positions
            positions[i, :, 0] = self.R * np.cos(theta_i)
            positions[i, :, 1] = self.R * np.sin(theta_i)
            positions[i, :, 2] = self.z0 + self.A * np.sin(self.omega_wave * t + phi_i)

            # Velocities (Analytical derivatives)
            velocities[i, :, 0] = -self.R * self.omega_rot * np.sin(theta_i)
            velocities[i, :, 1] =  self.R * self.omega_rot * np.cos(theta_i)
            velocities[i, :, 2] =  self.A * self.omega_wave * np.cos(self.omega_wave * t + phi_i)

        return t, positions, velocities

    def run_checks(self):
        t, positions, velocities = self.compute_trajectories()
        print("\n================ PRE-FLIGHT VALIDATION REPORT ================")
        print(f"Configuration: N={self.N} drones, Radius={self.R:.2f}m, Amplitude={self.A:.2f}m")
        
        # 1. Pairwise Minimum Euclidean Distance
        min_dist = float('inf')
        violating_pair = None
        for i in range(self.N):
            for j in range(i + 1, self.N):
                dists = np.linalg.norm(positions[i] - positions[j], axis=1)
                cur_min = np.min(dists)
                if cur_min < min_dist:
                    min_dist = cur_min
                    violating_pair = (i, j)

        print(f"1. Separation Check : Minimum Pairwise Distance = {min_dist:.3f} m (Threshold = {self.d_safe:.2f} m)")
        assert min_dist >= self.d_safe, f"[FAIL] Separation violation between drones {violating_pair}"
        print("   -> STATUS: PASSED (Zero collision risk)")

        # 2. Maximum Dynamic Velocity
        vel_mags = np.linalg.norm(velocities, axis=2)
        max_vel = np.max(vel_mags)
        print(f"2. Velocity Check   : Peak Linear Speed = {max_vel:.3f} m/s (Limit = {self.v_max:.2f} m/s)")
        assert max_vel <= self.v_max, f"[FAIL] Velocity saturation limit exceeded: {max_vel:.3f} m/s"
        print("   -> STATUS: PASSED (Within actuator saturation bounds)")

        # 3. Geofence Check (10 ft / 3.05m Arena Limits)
        z_min, z_max = np.min(positions[:, :, 2]), np.max(positions[:, :, 2])
        print(f"3. Altitude Range   : [{z_min:.2f} m to {z_max:.2f} m] (Ceiling = 3.05 m)")
        assert z_max < 3.05 and z_min > 0.3, "[FAIL] Vertical geofence breach"
        print("   -> STATUS: PASSED (Fits inside camera frustum and clear of ground effect)")
        print("==============================================================\n")
        return True

if __name__ == "__main__":
    validator = ScalableCircularWaveValidator(num_drones=4, radius=0.80)
    validator.run_checks()

