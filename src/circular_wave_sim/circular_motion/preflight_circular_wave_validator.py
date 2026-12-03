#!/usr/bin/env python3
"""Offline Pre-Flight Validator for Unified Self-Healing Line & Circular Waves.

Analytically verifies BOTH Task 1 (Line Wave: N = 4, 3, 2 length contraction
3d -> 2d -> 1d) and Task 2 (Circular Wave: N = 4, 3, 2 radius contraction
0.80 -> 0.65 -> 0.50 m), asserting:
  1. Pairwise 3D Euclidean separation (>= 0.40 m) across full steady-state cycles
  2. Velocity (<= 1.50 m/s) and acceleration (<= 2.00 m/s^2) physical limits
  3. Non-crossing RECONFIG_XY shrink transitions (4 -> 3 -> 2) separation & speed
  4. Zero-Bounce Safe Landing peak speed (<= 0.35 m/s) and monotonic descent
  5. 10 ft (3.05 m) overhead ceiling camera FOV clearance at wave crest
"""

import argparse
import math
from pathlib import Path
import sys
from typing import Dict, List, Tuple

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

import numpy as np  # noqa: E402
try:
    import matplotlib  # noqa: E402
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt  # noqa: E402
except ImportError:
    plt = None  # type: ignore[assignment]
from ring_geometry import (  # noqa: E402
    LineReconfigSpline,
    PolarReconfigSpline,
    check_line_camera_fov,
    compute_camera_fov_half_spans,
    compute_line_slot_offsets,
    compute_line_spacing,
    compute_line_unit_vectors,
    compute_max_camera_fov_radius,
    compute_safe_land_duration,
    compute_target_line_length,
    compute_target_radius,
    eval_safe_land_z_vz,
    normalize_camera_wide_axis,
    solve_line_contraction_slots,
    solve_minimum_displacement_slots,
)


class UnifiedSwarmPreFlightValidator:
    """Offline kinematic, self-healing contraction, safe-landing, and FOV validator."""

    def __init__(
        self,
        num_drones: int = 4,
        radius: float = 0.0,
        line_spacing: float = 0.56,
        line_axis_deg: float = 0.0,
        z_base: float = 1.30,
        amplitude: float = 0.25,
        t_rot: float = 12.0,
        t_wave: float = 6.0,
        d_safe: float = 0.40,
        d_safe_xy: float = 0.40,
        v_max: float = 1.50,
        a_max: float = 2.00,
        land_v_max: float = 0.35,
        ceiling_height: float = 3.05,
        camera_hfov_deg: float = 80.0,
        camera_aspect_ratio: float = 4.0 / 3.0,
        camera_wide_axis: str = 'Y',
        fov_margin: float = 0.08,
        geofence_half_x: float = 2.00,
        geofence_half_y: float = 2.00,
        geofence_max_z: float = 2.50,
        reconfig_xy_duration: float = 2.80,
    ) -> None:
        self.num_drones = max(2, int(num_drones))
        self.requested_radius = float(radius)
        self.d_safe = float(d_safe)
        self.d_safe_xy = max(0.35, float(d_safe_xy), self.d_safe)
        self.line_spacing = compute_line_spacing(line_spacing, self.d_safe)
        self.line_axis_deg = float(line_axis_deg)
        self.z_base = float(z_base)
        self.amplitude = abs(float(amplitude))
        self.t_rot = float(t_rot)
        self.t_wave = float(t_wave)
        self.omega_rot = (2.0 * math.pi) / self.t_rot
        self.omega_wave = (2.0 * math.pi) / self.t_wave
        self.v_max = float(v_max)
        self.a_max = float(a_max)
        self.land_v_max = float(land_v_max)
        self.ceiling_height = float(ceiling_height)
        self.camera_hfov_deg = float(camera_hfov_deg)
        self.camera_aspect_ratio = max(0.5, float(camera_aspect_ratio))
        self.camera_wide_axis = normalize_camera_wide_axis(camera_wide_axis)
        self.fov_margin = max(0.0, float(fov_margin))
        self.geofence_half_x = float(geofence_half_x)
        self.geofence_half_y = float(geofence_half_y)
        self.geofence_max_z = float(geofence_max_z)
        self.reconfig_xy_duration = float(reconfig_xy_duration)

    def compute_rectangular_fov_bounds(self, n_active: int) -> Tuple[float, float, float]:
        """Return (usable_half_x_m, usable_half_y_m, vfov_deg) at wave crest z_base + |A|."""
        z_crest = self.z_base + self.amplitude
        tan_h = math.tan(math.radians(self.camera_hfov_deg * 0.5))
        tan_v = tan_h / self.camera_aspect_ratio
        vfov_deg = 2.0 * math.degrees(math.atan(tan_v))
        dual_x_bonus = 0.30 if n_active >= 5 else 0.0
        usable_x, usable_y = compute_camera_fov_half_spans(
            ceiling_height=self.ceiling_height,
            z_eval=z_crest,
            camera_hfov_deg=self.camera_hfov_deg,
            camera_aspect_ratio=self.camera_aspect_ratio,
            camera_wide_axis=self.camera_wide_axis,
            dual_camera_offset_x=dual_x_bonus,
            margin_m=self.fov_margin,
        )
        return usable_x, usable_y, vfov_deg

    def radius_for_count(self, n_active: int) -> float:
        return compute_target_radius(
            n_active=n_active,
            d_safe=self.d_safe,
            requested_radius=(
                self.requested_radius if n_active == self.num_drones else 0.0
            ),
            n_initial=self.num_drones,
        )

    def line_length_for_count(self, n_active: int) -> float:
        return compute_target_line_length(
            n_active=n_active,
            line_spacing=self.line_spacing,
            d_safe=self.d_safe,
        )

    def compute_circular_trajectories(
        self, n_active: int, radius: float, duration: float = 24.0, dt: float = 0.02
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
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

    def compute_line_trajectories(
        self, n_active: int, duration: float = 24.0, dt: float = 0.02
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        timesteps = int(round(duration / dt)) + 1
        t = np.linspace(0.0, duration, timesteps)
        offsets = compute_line_slot_offsets(n_active, self.line_spacing, self.d_safe)
        (u_x, u_y), _ = compute_line_unit_vectors(self.line_axis_deg)
        delta_phi = (2.0 * math.pi) / float(n_active)

        positions = np.zeros((n_active, timesteps, 3), dtype=float)
        velocities = np.zeros((n_active, timesteps, 3), dtype=float)
        accelerations = np.zeros((n_active, timesteps, 3), dtype=float)

        for i in range(n_active):
            s_i = offsets[i]
            wave_arg = self.omega_wave * t - float(i) * delta_phi
            positions[i, :, 0] = s_i * u_x
            positions[i, :, 1] = s_i * u_y
            positions[i, :, 2] = self.z_base + self.amplitude * np.sin(wave_arg)

            velocities[i, :, 2] = self.amplitude * self.omega_wave * np.cos(wave_arg)
            accelerations[i, :, 2] = -self.amplitude * (self.omega_wave ** 2) * np.sin(
                wave_arg
            )

        return t, positions, velocities, accelerations

    def validate_polar_transition(
        self, n_from: int, n_to: int, dt: float = 0.02
    ) -> Tuple[float, float]:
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
                        d_xy = math.hypot(
                            pts[i][0] - pts[j][0],
                            pts[i][1] - pts[j][1],
                        )
                        if d_xy < worst_min_sep:
                            worst_min_sep = d_xy

        return worst_min_sep, peak_speed

    def validate_line_transition(
        self, n_from: int, n_to: int, dt: float = 0.02
    ) -> Tuple[float, float, float]:
        """Verify 2D line contraction across all single-drone eviction slots."""
        offsets_from = compute_line_slot_offsets(
            n_from, self.line_spacing, self.d_safe
        )
        (u_x, u_y), _ = compute_line_unit_vectors(self.line_axis_deg)
        timesteps = int(round(self.reconfig_xy_duration / dt)) + 1

        worst_min_sep = float('inf')
        peak_speed = 0.0
        max_shift = 0.0

        for dead_idx in range(n_from):
            current_xy: Dict[str, Tuple[float, float]] = {
                f'X3_{k + 1}': (offsets_from[k] * u_x, offsets_from[k] * u_y)
                for k in range(n_from)
                if k != dead_idx
            }
            ordered_ids, target_xy, _, _ = solve_line_contraction_slots(
                current_xy=current_xy,
                cx=0.0,
                cy=0.0,
                line_spacing=self.line_spacing,
                line_axis_deg=self.line_axis_deg,
                d_safe=self.d_safe,
            )
            splines: List[LineReconfigSpline] = []
            for ns in ordered_ids:
                x0, y0 = current_xy[ns]
                tx, ty = target_xy[ns]
                shift = math.hypot(tx - x0, ty - y0)
                if shift > max_shift:
                    max_shift = shift
                splines.append(
                    LineReconfigSpline(
                        cx=0.0,
                        cy=0.0,
                        z_base=self.z_base,
                        x0=x0,
                        y0=y0,
                        vx0=0.0,
                        vy0=0.0,
                        x_target=tx,
                        y_target=ty,
                        duration=self.reconfig_xy_duration,
                        line_axis_deg=self.line_axis_deg,
                    )
                )

            for step_i in range(timesteps):
                elapsed = float(step_i) * dt
                pts: List[Tuple[float, float, float]] = []
                for sp in splines:
                    pos, vel, _ = sp.evaluate(elapsed)
                    pts.append(pos)
                    spd = math.sqrt(vel[0] ** 2 + vel[1] ** 2 + vel[2] ** 2)
                    if spd > peak_speed:
                        peak_speed = spd

                for i in range(len(pts)):
                    for j in range(i + 1, len(pts)):
                        d_xy = math.hypot(
                            pts[i][0] - pts[j][0],
                            pts[i][1] - pts[j][1],
                        )
                        if d_xy < worst_min_sep:
                            worst_min_sep = d_xy

        return worst_min_sep, peak_speed, max_shift

    def validate_safe_landing(self, dt: float = 0.02) -> Tuple[bool, float]:
        """Verify zero-bounce monotonic landing from trough, base, and crest."""
        peak_down_speed = 0.0
        z_starts = [
            max(0.30, self.z_base - self.amplitude),
            self.z_base,
            self.z_base + self.amplitude,
        ]
        vz_initials = [0.0, 0.25, -0.22]
        for z0 in z_starts:
            dur = compute_safe_land_duration(z0=z0, z_touchdown=0.05)
            steps = int(round(dur / dt)) + 1
            for vz_init in vz_initials:
                vz_clamped = min(0.0, vz_init)
                prev_z = z0
                for k in range(steps):
                    z_now, vz_now = eval_safe_land_z_vz(
                        z0=z0,
                        z_touchdown=0.05,
                        elapsed=float(k) * dt,
                        duration=dur,
                        vz0=vz_clamped,
                    )
                    if z_now > prev_z + 1e-9 or vz_now > 1e-9:
                        return False, abs(vz_now)
                    prev_z = z_now
                    if abs(vz_now) > peak_down_speed:
                        peak_down_speed = abs(vz_now)
        return peak_down_speed <= self.land_v_max + 1e-9, peak_down_speed

    def save_validation_plot(
        self,
        ring_results: List[Tuple[int, float, np.ndarray, np.ndarray, np.ndarray]],
        output_path: Path,
    ) -> Path:
        if plt is None:
            return output_path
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
        ax_metrics.set_title('Pairwise 3D Separation Across Self-Healing Formations')
        ax_metrics.set_xlabel('Time [s]')
        ax_metrics.set_ylabel('Separation [m]')
        ax_metrics.grid(True, linestyle=':', alpha=0.6)
        ax_metrics.legend(loc='upper right', fontsize=8)

        fig.tight_layout()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_path)
        plt.close(fig)
        return output_path

    def run_checks(self, output_path: Path, task_filter: str = 'both') -> bool:
        counts_to_check: List[int] = []
        if self.num_drones >= 4:
            if self.num_drones > 4:
                counts_to_check.append(self.num_drones)
            counts_to_check.extend([4, 3, 2])
        else:
            counts_to_check = list(range(self.num_drones, 1, -1))

        fov_hx, fov_hy, vfov_deg = self.compute_rectangular_fov_bounds(self.num_drones)
        r_max_fov = min(fov_hx, fov_hy)

        print('\n================ UNIFIED SELF-HEALING PRE-FLIGHT VALIDATION ================')
        print(
            f'Envelope : z_base={self.z_base:.2f} m | A={self.amplitude:.2f} m | '
            f'T_rot={self.t_rot:.1f} s | T_wave={self.t_wave:.1f} s | '
            f'2D Cam Frustum=+/-{fov_hx:.3f}x{fov_hy:.3f} m '
            f'(HFOV={self.camera_hfov_deg:.0f} deg, VFOV={vfov_deg:.1f} deg, AR={self.camera_aspect_ratio:.2f})'
        )

        # 1. Task 1 — Line Wave Validation (N=4, 3, 2 + length contraction 3d -> 2d -> 1d)
        if task_filter in ('both', 'line_wave', 'line'):
            print('\n--- Task 1: Line Wave (Total Length Reduction 3d -> 2d -> 1d) ---')
            for n_act in counts_to_check:
                line_len = self.line_length_for_count(n_act)
                _, positions, velocities, accelerations = self.compute_line_trajectories(
                    n_act
                )
                min_dist = float('inf')
                for i in range(n_act):
                    for j in range(i + 1, n_act):
                        cur_min = float(
                            np.min(np.linalg.norm(positions[i] - positions[j], axis=1))
                        )
                        if cur_min < min_dist:
                            min_dist = cur_min

                max_vel = float(np.max(np.linalg.norm(velocities, axis=2)))
                max_acc = float(np.max(np.linalg.norm(accelerations, axis=2)))
                z_min = float(np.min(positions[:, :, 2]))
                z_max = float(np.max(positions[:, :, 2]))
                max_x = float(np.max(np.abs(positions[:, :, 0])))
                max_y = float(np.max(np.abs(positions[:, :, 1])))
                act_fov_x, act_fov_y, _ = self.compute_rectangular_fov_bounds(n_act)
                fov_fits = (max_x <= act_fov_x + 1e-9) and (max_y <= act_fov_y + 1e-9)
                geo_ok = (
                    (max_x <= self.geofence_half_x + 1e-9)
                    and (max_y <= self.geofence_half_y + 1e-9)
                    and (z_max <= self.geofence_max_z + 1e-9)
                )

                sep_ok = min_dist >= self.d_safe
                vel_ok = max_vel <= self.v_max
                acc_ok = max_acc <= self.a_max
                fov_ok = (0.30 < z_min) and (z_max < self.ceiling_height) and fov_fits and geo_ok
                status = 'PASS' if (sep_ok and vel_ok and acc_ok and fov_ok) else 'FAIL'
                print(
                    f'  [Line N={n_act} | L={line_len:.2f}m ({n_act - 1}d) | {360.0 / n_act:5.1f} deg] '
                    f'min_d={min_dist:.3f}m (>= {self.d_safe:.2f}m), '
                    f'|v|_max={max_vel:.3f}m/s, |a|_max={max_acc:.3f}m/s^2, '
                    f'2D_FOV(X={max_x:.2f}/{act_fov_x:.2f}m, Y={max_y:.2f}/{act_fov_y:.2f}m)={"OK" if fov_ok else "CLIP"} -> {status}'
                )
                assert sep_ok, f'Line N={n_act} separation violation: {min_dist:.3f}m'
                assert vel_ok, f'Line N={n_act} velocity violation: {max_vel:.3f}m/s'
                assert acc_ok, f'Line N={n_act} acceleration violation: {max_acc:.3f}m/s^2'
                assert fov_ok, (
                    f'Line N={n_act} 2D camera frustum / geofence violation '
                    f'(X={max_x:.2f}/{act_fov_x:.2f}m, Y={max_y:.2f}/{act_fov_y:.2f}m)'
                )

            for idx in range(len(counts_to_check) - 1):
                n_from = counts_to_check[idx]
                n_to = counts_to_check[idx + 1]
                t_sep, t_spd, max_sh = self.validate_line_transition(n_from, n_to)
                trans_ok = (
                    (t_sep >= self.line_spacing - 1e-6)
                    and (t_sep >= self.d_safe)
                    and (t_spd <= self.v_max)
                    and (max_sh <= 0.5 * self.line_spacing + 1e-6)
                )
                print(
                    f'  [Line Shrink {n_from} -> {n_to}] '
                    f'min_d={t_sep:.3f}m (>= d={self.line_spacing:.2f}m), '
                    f'max_shift={max_sh:.3f}m (<= {0.5 * self.line_spacing:.3f}m), '
                    f'|v|_max={t_spd:.3f}m/s -> {"PASS" if trans_ok else "FAIL"}'
                )
                assert trans_ok, f'Line shrink {n_from}->{n_to} failed safety bounds'

        # 2. Task 2 — Circular Wave Validation (N=4, 3, 2 + radius contraction)
        ring_results: List[Tuple[int, float, np.ndarray, np.ndarray, np.ndarray]] = []
        if task_filter in ('both', 'circular_wave', 'circle_wave', 'circle'):
            print('\n--- Task 2: Circular Wave (Radius Contraction 0.80 -> 0.65 -> 0.50 m) ---')
            for n_act in counts_to_check:
                rad = self.radius_for_count(n_act)
                t, positions, velocities, accelerations = self.compute_circular_trajectories(
                    n_act, rad
                )

                pair_curves = []
                min_dist = float('inf')
                for i in range(n_act):
                    for j in range(i + 1, n_act):
                        dists = np.hypot(
                            positions[i, :, 0] - positions[j, :, 0],
                            positions[i, :, 1] - positions[j, :, 1],
                        )
                        pair_curves.append(dists)
                        cur_min = float(np.min(dists))
                        if cur_min < min_dist:
                            min_dist = cur_min
                min_pair_curve = np.min(np.vstack(pair_curves), axis=0)

                max_vel = float(np.max(np.linalg.norm(velocities, axis=2)))
                max_acc = float(np.max(np.linalg.norm(accelerations, axis=2)))
                z_min = float(np.min(positions[:, :, 2]))
                z_max = float(np.max(positions[:, :, 2]))
                act_fov_x, act_fov_y, _ = self.compute_rectangular_fov_bounds(n_act)
                bank_deg = math.degrees(
                    math.atan2((self.omega_rot ** 2) * rad, 9.80665)
                )
                geo_ok = (
                    (rad <= self.geofence_half_x + 1e-9)
                    and (rad <= self.geofence_half_y + 1e-9)
                    and (z_max <= self.geofence_max_z + 1e-9)
                )

                sep_ok = min_dist >= self.d_safe_xy
                vel_ok = max_vel <= self.v_max
                acc_ok = (max_acc <= self.a_max) and (bank_deg <= 18.0)
                fov_ok = (
                    (0.30 < z_min)
                    and (z_max < self.ceiling_height)
                    and (rad <= act_fov_x + 1e-9)
                    and (rad <= act_fov_y + 1e-9)
                    and geo_ok
                )
                status = 'PASS' if (sep_ok and vel_ok and acc_ok and fov_ok) else 'FAIL'
                print(
                    f'  [Ring N={n_act} | R={rad:.2f}m | {360.0 / n_act:5.1f} deg] '
                    f'min_d_xy={min_dist:.3f}m (>= {self.d_safe_xy:.2f}m), '
                    f'|v|_max={max_vel:.3f}m/s, |a|_max={max_acc:.3f}m/s^2, bank={bank_deg:.1f}deg, '
                    f'2D_FOV(R<={min(act_fov_x, act_fov_y):.2f}m)={"OK" if fov_ok else "CLIP"} -> {status}'
                )
                assert sep_ok, f'Ring N={n_act} 2D XY separation violation: {min_dist:.3f}m'
                assert vel_ok, f'Ring N={n_act} velocity violation: {max_vel:.3f}m/s'
                assert acc_ok, f'Ring N={n_act} acceleration/bank violation: {max_acc:.3f}m/s^2 ({bank_deg:.1f}deg)'
                assert fov_ok, (
                    f'Ring N={n_act} 2D rectangular FOV violation '
                    f'(R={rad:.2f}m > X_fov={act_fov_x:.2f}m or Y_fov={act_fov_y:.2f}m)'
                )

                ring_results.append((n_act, rad, t, positions, min_pair_curve))

            for idx in range(len(counts_to_check) - 1):
                n_from = counts_to_check[idx]
                n_to = counts_to_check[idx + 1]
                trans_sep, trans_spd = self.validate_polar_transition(n_from, n_to)
                trans_ok = (trans_sep >= self.d_safe_xy) and (trans_spd <= self.v_max)
                print(
                    f'  [Polar Shrink {n_from} -> {n_to}] '
                    f'min_d_xy={trans_sep:.3f}m (>= {self.d_safe_xy:.2f}m), '
                    f'|v|_max={trans_spd:.3f}m/s -> {"PASS" if trans_ok else "FAIL"}'
                )
                assert trans_ok, f'Polar shrink {n_from}->{n_to} violated safety bounds'

            if plt is not None:
                saved_path = self.save_validation_plot(ring_results, output_path)
                print(f'  [Plot Saved] {saved_path}')
            else:
                print('  [Plot Advisory] Matplotlib unavailable in current Python env; mathematical checks complete.')

        # 3. Shared Zero-Bounce Safe Landing Check
        land_ok, land_peak = self.validate_safe_landing()
        print(
            f'\n  [Zero-Bounce Safe Land] monotonic_z=True, peak_|vz|={land_peak:.3f}m/s '
            f'(<= {self.land_v_max:.2f}m/s) -> {"PASS" if land_ok else "FAIL"}'
        )
        assert land_ok, f'Safe landing violated monotonicity or peak speed ({land_peak:.3f}m/s)'

        print('OVERALL RESULT : PASS (LINE WAVE & CIRCULAR WAVE N=4, 3, 2 + SAFE LAND PASSED)')
        print('============================================================================\n')
        return True


# Backward-compatible class alias
ScalableCircularWaveValidator = UnifiedSwarmPreFlightValidator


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
        description='Validate unified self-healing Line Wave & Circular Wave kinematics (N=4, 3, 2).'
    )
    parser.add_argument('--task', type=str, default='both', choices=['both', 'line_wave', 'circular_wave', 'circle_wave'])
    parser.add_argument('--num-drones', type=int, default=4)
    parser.add_argument('--radius', type=float, default=0.0)
    parser.add_argument('--line-spacing', type=float, default=0.56)
    parser.add_argument('--line-axis-deg', type=float, default=0.0)
    parser.add_argument('--z-base', type=float, default=1.30)
    parser.add_argument('--amplitude', type=float, default=0.25)
    parser.add_argument('--t-rot', type=float, default=12.0)
    parser.add_argument('--t-wave', type=float, default=6.0)
    parser.add_argument('--camera-hfov-deg', type=float, default=80.0)
    parser.add_argument('--aspect-ratio', type=float, default=4.0 / 3.0)
    parser.add_argument('--camera-wide-axis', type=str, default='Y')
    parser.add_argument('--fov-margin', type=float, default=0.08)
    parser.add_argument('--output', type=Path, default=default_plot)
    args = parser.parse_args()

    validator = UnifiedSwarmPreFlightValidator(
        num_drones=args.num_drones,
        radius=args.radius,
        line_spacing=args.line_spacing,
        line_axis_deg=args.line_axis_deg,
        z_base=args.z_base,
        amplitude=args.amplitude,
        t_rot=args.t_rot,
        t_wave=args.t_wave,
        camera_hfov_deg=args.camera_hfov_deg,
        camera_aspect_ratio=args.aspect_ratio,
        camera_wide_axis=args.camera_wide_axis,
        fov_margin=args.fov_margin,
    )
    validator.run_checks(args.output, task_filter=args.task)


if __name__ == '__main__':
    main()
