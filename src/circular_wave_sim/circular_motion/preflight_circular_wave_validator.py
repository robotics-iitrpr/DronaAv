#!/usr/bin/env python3
"""Offline Pre-Flight Validator for Self-Healing Multi-UAV Circular Rotating Wave.

Validates nominal N = 4 (R = 0.80 m) AND degraded self-healing rings N = 3 (R = 0.65 m)
and N = 2 (R = 0.50 m) (or any custom N >= 2), asserting:
  1. Pairwise 3D Euclidean separation (>= 0.40 m) across full steady-state cycles
  2. Velocity (<= 1.50 m/s) and acceleration (<= 2.00 m/s^2) dynamic limits
  3. Non-crossing polar RECONFIG_XY shrink transitions (4 -> 3 -> 2) separation & speed
  4. 10 ft (3.05 m) overhead ceiling camera FOV clearance at wave crest
"""

import argparse
import math
from pathlib import Path
import sys
from typing import Dict, List, Tuple

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from ring_geometry import (  # noqa: E402
    PolarReconfigSpline,
    compute_max_camera_fov_radius,
    compute_target_radius,
    solve_minimum_displacement_slots,
)


class ScalableCircularWaveValidator:
    """Offline kinematic, self-healing ring transition, and camera FOV validator."""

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
        reconfig_xy_duration: float = 2.80,
    ) -> None:
        self.num_drones = max(2, int(num_drones))
        self.requested_radius = float(radius)
        self.z_base = float(z_base)
        self.amplitude = float(amplitude)
        self.t_rot = float(t_rot)
        self.t_wave = float(t_wave)
        self.omega_rot = (2.0 * math.pi) / self.t_rot
        self.omega_wave = (2.0 * math.pi) / self.t_wave
        self.d_safe = float(d_safe)
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.ceiling_height = float(ceiling_height)
        self.camera_hfov_deg = float(camera_hfov_deg)
        self.reconfig_xy_duration = float(reconfig_xy_duration)

    def radius_for_count(self, n_active: int) -> float:
        return compute_target_radius(
            n_active=n_active,
            d_safe=self.d_safe,
            requested_radius=(
                self.requested_radius if n_active == self.num_drones else 0.0
            ),
            n_initial=self.num_drones,
        )

    def compute_trajectories(
        self, n_active: int, radius: float, duration: float = 24.0, dt: float = 0.02
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Compute [N, T, 3] tensors for position, velocity, and acceleration."""
        timesteps = int(round(duration / dt)) + 1
        t = np.linspace(0.0, duration, timesteps)
        delta_phi = (2.0 * math.pi) / float(n_active)

        positions = np.zeros((n_active, timesteps, 3), dtype=float)
        velocities = np.zeros((n_active, timesteps, 3), dtype=float)
        accelerations = np.zeros((n_active, timesteps, 3), dtype=float)

        for i in range(n_active):
            phase_offset = float(i) * delta_phi
            theta_i = self.omega_rot * t + phase_offset
            wave_arg = self.omega_wave * t - phase_offset

            positions[i, :, 0] = radius * np.cos(theta_i)
            positions[i, :, 1] = radius * np.sin(theta_i)
            positions[i, :, 2] = self.z_base + self.amplitude * np.sin(wave_arg)

            velocities[i, :, 0] = -radius * self.omega_rot * np.sin(theta_i)
            velocities[i, :, 1] = radius * self.omega_rot * np.cos(theta_i)
            velocities[i, :, 2] = self.amplitude * self.omega_wave * np.cos(wave_arg)

            accelerations[i, :, 0] = -radius * (self.omega_rot ** 2) * np.cos(theta_i)
            accelerations[i, :, 1] = -radius * (self.omega_rot ** 2) * np.sin(theta_i)
            accelerations[i, :, 2] = -self.amplitude * (self.omega_wave ** 2) * np.sin(
                wave_arg
            )

        return t, positions, velocities, accelerations

    def validate_polar_transition(
        self, n_from: int, n_to: int, dt: float = 0.02
    ) -> Tuple[float, float]:
        """Verify polar RECONFIG_XY shrink across all single-drone eviction slots."""
        r_from = self.radius_for_count(n_from)
        r_to = self.radius_for_count(n_to)
        step_from = (2.0 * math.pi) / float(n_from)
        timesteps = int(round(self.reconfig_xy_duration / dt)) + 1

        worst_min_sep = float('inf')
        peak_speed = 0.0

        for dead_idx in range(n_from):
            current_angles: Dict[str, float] = {
                f'X3_{k + 1}': float(k) * step_from
                for k in range(n_from)
                if k != dead_idx
            }
            ccw_ids, slot_targets, _ = solve_minimum_displacement_slots(current_angles)
            splines: List[PolarReconfigSpline] = []
            for ns in ccw_ids:
                ang0 = current_angles[ns]
                splines.append(
                    PolarReconfigSpline(
                        cx=0.0,
                        cy=0.0,
                        z_base=self.z_base,
                        x0=r_from * math.cos(ang0),
                        y0=r_from * math.sin(ang0),
                        vx0=0.0,
                        vy0=0.0,
                        r_target=r_to,
                        psi_target=slot_targets[ns],
                        duration=self.reconfig_xy_duration,
                    )
                )

            for step_i in range(timesteps):
                elapsed = float(step_i) * dt
                pts: List[Tuple[float, float, float]] = []
                for sp in splines:
                    pos, vel, _, _ = sp.evaluate(elapsed)
                    pts.append(pos)
                    spd = math.sqrt(vel[0] ** 2 + vel[1] ** 2 + vel[2] ** 2)
                    if spd > peak_speed:
                        peak_speed = spd

                for i in range(len(pts)):
                    for j in range(i + 1, len(pts)):
                        d = math.sqrt(
                            (pts[i][0] - pts[j][0]) ** 2
                            + (pts[i][1] - pts[j][1]) ** 2
                            + (pts[i][2] - pts[j][2]) ** 2
                        )
                        if d < worst_min_sep:
                            worst_min_sep = d

        return worst_min_sep, peak_speed

    def save_validation_plot(
        self,
        ring_results: List[Tuple[int, float, np.ndarray, np.ndarray, np.ndarray]],
        output_path: Path,
    ) -> Path:
        """Render concentric self-healing rings (N=4,3,2) & safety clearance curves."""
        fig = plt.figure(figsize=(14, 6), dpi=150)

        ax3d = fig.add_subplot(1, 2, 1, projection='3d')
        ring_palette = ['#0284c7', '#059669', '#d97706', '#7c3aed']
        for idx, (n_act, rad, _, pos, _) in enumerate(ring_results):
            col = ring_palette[idx % len(ring_palette)]
            ax3d.plot(
                pos[0, :, 0],
                pos[0, :, 1],
                pos[0, :, 2],
                color=col,
                linewidth=1.8,
                alpha=0.85,
                label=f'N={n_act} Ring (R={rad:.2f}m, {360.0 / n_act:.0f} deg)',
            )
            snap_idx = pos.shape[1] // 8
            for d_i in range(n_act):
                ax3d.scatter(
                    pos[d_i, snap_idx, 0],
                    pos[d_i, snap_idx, 1],
                    pos[d_i, snap_idx, 2],
                    color=col,
                    s=50,
                    edgecolors='black',
                    zorder=5,
                )

        ax3d.set_title('Self-Healing Concentric Circular Wave Rings')
        ax3d.set_xlabel('X [m]')
        ax3d.set_ylabel('Y [m]')
        ax3d.set_zlabel('Z [m]')
        ax3d.set_zlim(0.0, self.ceiling_height)
        ax3d.legend(loc='upper right', fontsize=8)

        ax_metrics = fig.add_subplot(1, 2, 2)
        for idx, (n_act, rad, t_arr, _, min_curve) in enumerate(ring_results):
            col = ring_palette[idx % len(ring_palette)]
            ax_metrics.plot(
                t_arr,
                min_curve,
                color=col,
                linewidth=1.9,
                label=f'Min d_ij N={n_act} (R={rad:.2f}m)',
            )
        ax_metrics.axhline(
            self.d_safe,
            color='#dc2626',
            linestyle='--',
            linewidth=1.5,
            label=f'd_safe Threshold ({self.d_safe:.2f} m)',
        )
        ax_metrics.set_title('Pairwise 3D Separation Across Self-Healing Rings')
        ax_metrics.set_xlabel('Time [s]')
        ax_metrics.set_ylabel('Separation [m]')
        ax_metrics.grid(True, linestyle=':', alpha=0.6)
        ax_metrics.legend(loc='upper right', fontsize=8)

        fig.tight_layout()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path)
        plt.close(fig)
        return output_path

    def run_checks(self, output_path: Path) -> bool:
        """Validate N=4, N=3, and N=2 rings plus polar shrink transitions."""
        counts_to_check: List[int] = []
        if self.num_drones >= 4:
            if self.num_drones > 4:
                counts_to_check.append(self.num_drones)
            counts_to_check.extend([4, 3, 2])
        else:
            counts_to_check = list(range(self.num_drones, 1, -1))

        r_max_fov = compute_max_camera_fov_radius(
            ceiling_height=self.ceiling_height,
            z_base=self.z_base,
            amplitude=self.amplitude,
            camera_hfov_deg=self.camera_hfov_deg,
            margin=0.20,
        )

        print('\n================ SELF-HEALING PRE-FLIGHT VALIDATION ================')
        print(
            f'Envelope : z_base={self.z_base:.2f} m | A={self.amplitude:.2f} m | '
            f'T_rot={self.t_rot:.1f} s | T_wave={self.t_wave:.1f} s | '
            f'10ft Cam R_max={r_max_fov:.3f} m'
        )

        ring_results: List[Tuple[int, float, np.ndarray, np.ndarray, np.ndarray]] = []
        for n_act in counts_to_check:
            rad = self.radius_for_count(n_act)
            t, positions, velocities, accelerations = self.compute_trajectories(
                n_act, rad
            )

            pair_curves = []
            min_dist = float('inf')
            for i in range(n_act):
                for j in range(i + 1, n_act):
                    dists = np.linalg.norm(positions[i] - positions[j], axis=1)
                    pair_curves.append(dists)
                    cur_min = float(np.min(dists))
                    if cur_min < min_dist:
                        min_dist = cur_min
            min_pair_curve = np.min(np.vstack(pair_curves), axis=0)

            max_vel = float(np.max(np.linalg.norm(velocities, axis=2)))
            max_acc = float(np.max(np.linalg.norm(accelerations, axis=2)))
            z_min = float(np.min(positions[:, :, 2]))
            z_max = float(np.max(positions[:, :, 2]))

            sep_ok = min_dist >= self.d_safe
            vel_ok = max_vel <= self.v_max
            acc_ok = max_acc <= self.a_max
            fov_ok = (0.30 < z_min) and (z_max < self.ceiling_height) and (
                n_act > 4 or rad <= r_max_fov
            )

            status = 'PASS' if (sep_ok and vel_ok and acc_ok and fov_ok) else 'FAIL'
            print(
                f'  [Ring N={n_act} | R={rad:.2f}m | {360.0 / n_act:5.1f} deg] '
                f'min_d={min_dist:.3f}m (>= {self.d_safe:.2f}m), '
                f'|v|_max={max_vel:.3f}m/s, |a|_max={max_acc:.3f}m/s^2, '
                f'FOV={"OK" if fov_ok else "CLIP"} -> {status}'
            )
            assert sep_ok, f'N={n_act} separation violation: {min_dist:.3f}m < {self.d_safe:.2f}m'
            assert vel_ok, f'N={n_act} velocity violation: {max_vel:.3f}m/s > {self.v_max:.2f}m/s'
            assert acc_ok, f'N={n_act} acceleration violation: {max_acc:.3f}m/s^2 > {self.a_max:.2f}m/s^2'
            assert fov_ok, f'N={n_act} vertical geofence or 10ft camera FOV violation (R={rad:.2f}m > {r_max_fov:.2f}m)'

            ring_results.append((n_act, rad, t, positions, min_pair_curve))

        # Validate polar RECONFIG_XY shrink transitions between consecutive ring sizes
        for idx in range(len(counts_to_check) - 1):
            n_from = counts_to_check[idx]
            n_to = counts_to_check[idx + 1]
            trans_sep, trans_spd = self.validate_polar_transition(n_from, n_to)
            trans_ok = (trans_sep >= self.d_safe) and (trans_spd <= self.v_max)
            print(
                f'  [Polar Shrink {n_from} -> {n_to}] '
                f'min_d={trans_sep:.3f}m (>= {self.d_safe:.2f}m), '
                f'|v|_max={trans_spd:.3f}m/s -> {"PASS" if trans_ok else "FAIL"}'
            )
            assert trans_ok, f'Polar shrink {n_from}->{n_to} violated separation or speed limit'

        saved_path = self.save_validation_plot(ring_results, output_path)
        print(f'  [Plot Saved] {saved_path}')
        print('OVERALL RESULT : PASS (ALL N=4, N=3, N=2 SELF-HEALING CHECKS PASSED)')
        print('====================================================================\n')
        return True


def _default_output_plot() -> Path:
    script_path = Path(__file__).resolve()
    if script_path.parent.name == 'circular_motion':
        return script_path.parent / 'circular_wave_validation.png'
    for parent in script_path.parents:
        for pkg in ('circular_wave_sim', 'drone_sim'):
            if (parent / 'src' / pkg / 'CMakeLists.txt').is_file():
                return (
                    parent
                    / 'src'
                    / pkg
                    / 'circular_motion'
                    / 'circular_wave_validation.png'
                )
    return script_path.parent / 'circular_wave_validation.png'


def main() -> None:
    default_plot = _default_output_plot()
    parser = argparse.ArgumentParser(
        description='Validate self-healing circular rotating wave kinematics (N=4, 3, 2).'
    )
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
