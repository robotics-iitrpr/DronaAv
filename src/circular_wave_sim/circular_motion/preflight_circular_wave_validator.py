#!/usr/bin/env python3
"""
Offline Pre-Flight Validator for Scalable Multi-UAV Circular Rotating Wave.

Simulates the N-drone circular rotating wave trajectory analytically using NumPy,
asserts minimum 3D pairwise separation (>= 0.40 m), velocity, acceleration, and
10 ft (3.05 m) ceiling camera frustum limits (strict single-camera 4:3 frustum
at R=0.60 m for N=4; dual-camera frustum at R>=0.80 m for N!=4), prints a
structured pass/fail report, and saves circular_wave_validation.png.
"""

import argparse
import math
from pathlib import Path
from typing import Tuple

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


class ScalableCircularWaveValidator:
    """Offline kinematic, collision, and arena frustum validator."""

    def __init__(
        self,
        num_drones: int = 4,
        radius: float = 0.0,
        z_base: float = 1.30,
        amplitude: float = 0.30,
        t_rot: float = 12.0,
        t_wave: float = 6.0,
        d_safe: float = 0.40,
        v_max: float = 1.50,
        a_max: float = 2.00,
        ceiling_height: float = 3.05,
        camera_hfov_deg: float = 70.0,
        camera_offset_x: float = 0.30,
    ) -> None:
        self.num_drones = num_drones
        if radius <= 0.0:
            self.radius = (
                0.60
                if num_drones == 4
                else max(0.80, (num_drones * 0.45) / (2.0 * math.pi))
            )
        else:
            self.radius = radius
        self.z_base = z_base
        self.amplitude = amplitude
        self.t_rot = t_rot
        self.t_wave = t_wave
        self.omega_rot = (2.0 * math.pi) / t_rot
        self.omega_wave = (2.0 * math.pi) / t_wave
        self.d_safe = d_safe
        self.v_max = v_max
        self.a_max = a_max
        self.ceiling_height = ceiling_height
        self.camera_hfov_deg = camera_hfov_deg
        self.camera_offset_x = 0.0 if num_drones == 4 else abs(camera_offset_x)
        self.delta_phi = (2.0 * math.pi) / float(num_drones)

    def compute_trajectories(
        self, duration: float = 24.0, dt: float = 0.02
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Compute [N, T, 3] tensors for position, velocity, and acceleration."""
        timesteps = int(round(duration / dt)) + 1
        t = np.linspace(0.0, duration, timesteps)

        positions = np.zeros((self.num_drones, timesteps, 3), dtype=float)
        velocities = np.zeros((self.num_drones, timesteps, 3), dtype=float)
        accelerations = np.zeros((self.num_drones, timesteps, 3), dtype=float)

        for i in range(self.num_drones):
            phase_offset = float(i) * self.delta_phi
            theta_i = self.omega_rot * t + phase_offset
            wave_arg = self.omega_wave * t - phase_offset

            # 3D Positions
            positions[i, :, 0] = self.radius * np.cos(theta_i)
            positions[i, :, 1] = self.radius * np.sin(theta_i)
            positions[i, :, 2] = self.z_base + self.amplitude * np.sin(wave_arg)

            # Analytical 3D Velocities
            velocities[i, :, 0] = -self.radius * self.omega_rot * np.sin(theta_i)
            velocities[i, :, 1] = self.radius * self.omega_rot * np.cos(theta_i)
            velocities[i, :, 2] = self.amplitude * self.omega_wave * np.cos(wave_arg)

            # Analytical 3D Accelerations
            accelerations[i, :, 0] = -self.radius * (self.omega_rot ** 2) * np.cos(theta_i)
            accelerations[i, :, 1] = -self.radius * (self.omega_rot ** 2) * np.sin(theta_i)
            accelerations[i, :, 2] = -self.amplitude * (self.omega_wave ** 2) * np.sin(wave_arg)

        return t, positions, velocities, accelerations

    def save_validation_plot(
        self,
        t: np.ndarray,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray,
        min_pair_curve: np.ndarray,
        output_path: Path,
    ) -> Path:
        """Render 3D trajectory, pairwise separation, and dynamic bounds figure."""
        fig = plt.figure(figsize=(14, 6), dpi=150)

        # Panel 1: 3D Circular Rotating Wave Trajectory + Instantaneous Snapshot
        ax3d = fig.add_subplot(1, 2, 1, projection='3d')
        colors = plt.cm.tab10(np.linspace(0.0, 0.8, self.num_drones))
        snap_idx = len(t) // 8

        for i in range(self.num_drones):
            ax3d.plot(
                positions[i, :, 0],
                positions[i, :, 1],
                positions[i, :, 2],
                color=colors[i],
                linewidth=1.6,
                alpha=0.75,
                label=f'X3_{i + 1}',
            )
            ax3d.scatter(
                positions[i, snap_idx, 0],
                positions[i, snap_idx, 1],
                positions[i, snap_idx, 2],
                color=colors[i],
                s=65,
                edgecolors='black',
                zorder=5,
            )

        cam_tag = 'Single-Cam' if self.num_drones == 4 else 'Dual-Cam'
        ax3d.set_title(
            f'{self.num_drones}-Drone Circular Wave ({cam_tag}, R={self.radius:.2f}m, A={self.amplitude:.2f}m)'
        )
        ax3d.set_xlabel('X [m]')
        ax3d.set_ylabel('Y [m]')
        ax3d.set_zlabel('Z [m]')
        ax3d.set_zlim(0.0, self.ceiling_height)
        ax3d.legend(loc='upper right', fontsize=8)

        # Panel 2: Pairwise Separation, Speed, and Acceleration Time Histories
        ax_metrics = fig.add_subplot(1, 2, 2)
        speed_max_curve = np.max(np.linalg.norm(velocities, axis=2), axis=0)
        acc_max_curve = np.max(np.linalg.norm(accelerations, axis=2), axis=0)

        ax_metrics.plot(t, min_pair_curve, color='#1f77b4', linewidth=2.0, label='Min 3D Separation [m]')
        ax_metrics.axhline(
            self.d_safe,
            color='#d62728',
            linestyle='--',
            linewidth=1.4,
            label=f'd_safe Threshold ({self.d_safe:.2f} m)',
        )
        ax_metrics.plot(t, speed_max_curve, color='#2ca02c', linewidth=1.6, label='Peak Speed [m/s]')
        ax_metrics.plot(t, acc_max_curve, color='#ff7f0e', linewidth=1.6, label='Peak Accel [m/s^2]')

        ax_metrics.set_title('Safety & Dynamic Feasibility Verification')
        ax_metrics.set_xlabel('Time [s]')
        ax_metrics.set_ylabel('Magnitude')
        ax_metrics.grid(True, linestyle=':', alpha=0.6)
        ax_metrics.legend(loc='upper right', fontsize=8)

        fig.tight_layout()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path)
        plt.close(fig)
        return output_path

    def run_checks(self, output_path: Path) -> bool:
        """Execute all pre-flight safety assertions and save validation figure."""
        t, positions, velocities, accelerations = self.compute_trajectories()

        # 1. Pairwise Minimum 3D Euclidean Separation
        if self.num_drones >= 2:
            pair_curves = []
            min_dist = float('inf')
            closest_pair = (1, 2)
            for i in range(self.num_drones):
                for j in range(i + 1, self.num_drones):
                    dists = np.linalg.norm(positions[i] - positions[j], axis=1)
                    pair_curves.append(dists)
                    cur_min = float(np.min(dists))
                    if cur_min < min_dist:
                        min_dist = cur_min
                        closest_pair = (i + 1, j + 1)
            min_pair_curve = np.min(np.vstack(pair_curves), axis=0)
        else:
            min_dist = float('inf')
            closest_pair = (1, 1)
            min_pair_curve = np.full_like(t, self.d_safe * 2.0)

        # 2. Velocity & Acceleration Bounds
        vel_mags = np.linalg.norm(velocities, axis=2)
        acc_mags = np.linalg.norm(accelerations, axis=2)
        max_vel = float(np.max(vel_mags))
        max_acc = float(np.max(acc_mags))

        # 3. Vertical Geofence & 10 ft Ceiling Camera Frustum Check
        z_min = float(np.min(positions[:, :, 2]))
        z_max = float(np.max(positions[:, :, 2]))
        half_fov_rad = math.radians(self.camera_hfov_deg * 0.5)
        clearance = self.ceiling_height - z_max
        wide_half_span = clearance * math.tan(half_fov_rad)
        narrow_half_span = clearance * (0.75 * math.tan(half_fov_rad)) + self.camera_offset_x
        frustum_radius = min(wide_half_span, narrow_half_span)
        cam_mode = 'Single-Camera' if self.num_drones == 4 else 'Dual-Camera'

        print('\n================ PRE-FLIGHT VALIDATION REPORT ================')
        print(
            f'Configuration : N={self.num_drones} drones ({cam_mode}) | R={self.radius:.2f} m | '
            f'z_base={self.z_base:.2f} m | A={self.amplitude:.2f} m | '
            f'T_rot={self.t_rot:.1f} s | T_wave={self.t_wave:.1f} s'
        )

        sep_ok = min_dist >= self.d_safe
        print(
            f'1. 3D Separation Check : min d_ij = {min_dist:.3f} m between (X3_{closest_pair[0]}, X3_{closest_pair[1]}) '
            f'[Limit >= {self.d_safe:.2f} m] -> {"PASSED" if sep_ok else "FAILED"}'
        )
        assert sep_ok, f'Separation violation: {min_dist:.3f} m < {self.d_safe:.2f} m'

        vel_ok = max_vel <= self.v_max
        print(
            f'2. Velocity Limit      : peak |v| = {max_vel:.3f} m/s '
            f'[Limit <= {self.v_max:.2f} m/s] -> {"PASSED" if vel_ok else "FAILED"}'
        )
        assert vel_ok, f'Velocity limit exceeded: {max_vel:.3f} m/s > {self.v_max:.2f} m/s'

        acc_ok = max_acc <= self.a_max
        print(
            f'3. Acceleration Limit  : peak |a| = {max_acc:.3f} m/s^2 '
            f'[Limit <= {self.a_max:.2f} m/s^2] -> {"PASSED" if acc_ok else "FAILED"}'
        )
        assert acc_ok, f'Acceleration limit exceeded: {max_acc:.3f} m/s^2 > {self.a_max:.2f} m/s^2'

        arena_ok = (0.30 < z_min) and (z_max < self.ceiling_height) and (self.radius <= frustum_radius)
        print(
            f'4. Arena & FOV Check   : Z in [{z_min:.2f}, {z_max:.2f}] m (Ceiling={self.ceiling_height:.2f} m), '
            f'{cam_mode} Frustum R_max={frustum_radius:.2f} m -> {"PASSED" if arena_ok else "FAILED"}'
        )
        assert arena_ok, 'Vertical geofence or overhead camera frustum violation'

        saved_path = self.save_validation_plot(
            t, positions, velocities, accelerations, min_pair_curve, output_path
        )
        print(f'5. Trajectory Plot     : Saved to {saved_path}')
        print('OVERALL RESULT         : ALL PRE-FLIGHT CHECKS PASSED')
        print('==============================================================\n')
        return True


def _default_output_plot() -> Path:
    script_path = Path(__file__).resolve()
    if script_path.parent.name == 'circular_motion':
        return script_path.parent / 'circular_wave_validation.png'
    for parent in script_path.parents:
        for pkg in ('circular_wave_sim', 'drone_sim'):
            if (parent / 'src' / pkg / 'CMakeLists.txt').is_file():
                return parent / 'src' / pkg / 'circular_motion' / 'circular_wave_validation.png'
    return script_path.parent / 'circular_wave_validation.png'


def main() -> None:
    default_plot = _default_output_plot()
    parser = argparse.ArgumentParser(description='Validate N-drone circular rotating wave kinematics.')
    parser.add_argument('--num-drones', type=int, default=4)
    parser.add_argument('--radius', type=float, default=0.0)
    parser.add_argument('--z-base', type=float, default=1.30)
    parser.add_argument('--amplitude', type=float, default=0.30)
    parser.add_argument('--t-rot', type=float, default=12.0)
    parser.add_argument('--t-wave', type=float, default=6.0)
    parser.add_argument('--output', type=Path, default=default_plot)
    args = parser.parse_args()

    validator = ScalableCircularWaveValidator(
        num_drones=args.num_drones,
        radius=args.radius,
        z_base=args.z_base,
        amplitude=args.amplitude,
        t_rot=args.t_rot,
        t_wave=args.t_wave,
    )
    validator.run_checks(args.output)


if __name__ == '__main__':
    main()
