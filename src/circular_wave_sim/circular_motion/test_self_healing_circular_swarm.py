#!/usr/bin/env python3
"""Comprehensive unit test suite for the self-healing circular rotating wave stack.

Run with either:
  pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
  python3 -m unittest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
"""

import math
from pathlib import Path
import sys
from typing import Dict, List, Tuple
import unittest

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

from fault_monitor import DroneHealthStatus, SwarmFaultMonitor  # noqa: E402
from ring_geometry import (  # noqa: E402
    LevelZSpline,
    LineReconfigSpline,
    PolarReconfigSpline,
    _segments_cross_2d,
    check_line_camera_fov,
    compute_line_slot_offsets,
    compute_line_spacing,
    compute_max_camera_fov_radius,
    compute_polar_start,
    compute_safe_land_duration,
    compute_target_line_length,
    compute_target_radius,
    eval_polar_pose_vel,
    eval_safe_land_z_vz,
    eval_wave_z_vz,
    hermite_eval,
    quintic_profile,
    solve_initial_line_assignment,
    solve_line_contraction_slots,
    solve_minimum_displacement_slots,
    wrap_angle_pi,
)


class TestSelfHealingCircularSwarm(unittest.TestCase):
    """Exhaustive offline unit tests for geometry, splines, and fault FSM logic."""

    # ------------------------------------------------------------------
    # 1. Dynamic Radius Scaling & Chord Safety Clearance (4->3->2->1 & N>=5)
    # ------------------------------------------------------------------
    def test_dynamic_radius_scaling_and_chord_clearance(self) -> None:
        d_safe = 0.40
        r4 = compute_target_radius(4, d_safe, 0.0, 4)
        r3 = compute_target_radius(3, d_safe, 0.0, 4)
        r2 = compute_target_radius(2, d_safe, 0.0, 4)
        r1 = compute_target_radius(1, d_safe, 0.0, 4)

        self.assertAlmostEqual(r4, 0.80, places=6)
        self.assertAlmostEqual(r3, 0.65, places=6)
        self.assertAlmostEqual(r2, 0.50, places=6)
        self.assertAlmostEqual(r1, 0.00, places=6)

        # Adjacent chord checks for N = 2..12
        for n in range(2, 13):
            rad = compute_target_radius(n, d_safe, 0.0, max(4, n))
            chord = 2.0 * rad * math.sin(math.pi / float(n))
            self.assertGreaterEqual(
                chord,
                d_safe * 1.15 - 1e-9,
                msg=f'Chord clearance failed for N={n}: chord={chord:.4f}',
            )
            if n >= 5:
                self.assertGreaterEqual(rad, 0.80 - 1e-9)

        # Unsafe requested_radius on initial formation must clamp above 1.15 * d_safe chord
        clamped = compute_target_radius(4, d_safe, 0.15, 4)
        self.assertGreaterEqual(2.0 * clamped * math.sin(math.pi / 4.0), d_safe * 1.15 - 1e-9)

        # 10 ft camera FOV radius check at crest
        r_fov = compute_max_camera_fov_radius(
            ceiling_height=3.05,
            z_base=1.30,
            amplitude=0.25,
            camera_hfov_deg=70.0,
            margin=0.20,
        )
        self.assertGreaterEqual(r_fov, 0.80)

    # ------------------------------------------------------------------
    # 2. Minimum-Displacement CCW Slot Assignment, Branch Cut & Near-Origin
    # ------------------------------------------------------------------
    def test_minimum_displacement_slots_branch_cut_and_near_origin(self) -> None:
        # 350 deg -> 10 deg branch-cut wrap must be +20 deg, NEVER -340 deg
        delta = wrap_angle_pi(math.radians(10.0) - math.radians(350.0))
        self.assertAlmostEqual(math.degrees(delta), 20.0, places=7)

        # Exact invariant: (0, 90, 180, 270 deg) with 90 deg evicted ->
        # 270 deg stays anchored (0 deg delta), 0 -> +30 deg, 180 -> 150 deg (-30 deg)
        current_angles: Dict[str, float] = {
            'X3_1': math.radians(0.0),
            'X3_3': math.radians(180.0),
            'X3_4': math.radians(270.0),
        }
        ccw_ids, targets, phases = solve_minimum_displacement_slots(current_angles)
        self.assertEqual(ccw_ids, ['X3_1', 'X3_3', 'X3_4'])
        self.assertAlmostEqual(math.degrees(targets['X3_1']), 30.0, places=6)
        self.assertAlmostEqual(math.degrees(targets['X3_3']), 150.0, places=6)
        self.assertAlmostEqual(math.degrees(targets['X3_4']), 270.0, places=6)
        self.assertAlmostEqual(
            math.degrees(targets['X3_4'] - current_angles['X3_4']), 0.0, places=6
        )

        # Sequential CCW wave phases: 0, -120, -240 deg
        self.assertAlmostEqual(math.degrees(phases['X3_1']), 0.0, places=6)
        self.assertAlmostEqual(math.degrees(phases['X3_3']), -120.0, places=6)
        self.assertAlmostEqual(math.degrees(phases['X3_4']), -240.0, places=6)

        # Verify zero path crossings across s in [0, 1] including across 350 -> 10 deg seam
        seam_angles: Dict[str, float] = {
            'X3_1': math.radians(350.0),
            'X3_3': math.radians(80.0),
            'X3_4': math.radians(200.0),
        }
        ids_s, tgt_s, _ = solve_minimum_displacement_slots(seam_angles)
        for step_i in range(0, 101):
            s = float(step_i) / 100.0
            pts: List[Tuple[float, float]] = []
            for ns in ids_s:
                ang = seam_angles[ns] + s * (tgt_s[ns] - seam_angles[ns])
                r_now = 0.80 + s * (0.65 - 0.80)
                pts.append((r_now * math.cos(ang), r_now * math.sin(ang)))
            for i in range(len(pts)):
                for j in range(i + 1, len(pts)):
                    dist = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
                    self.assertGreater(dist, 0.70)

        # Near-origin r_start < 0.05 m non-degenerate radial exit (zero spinning)
        target_psi = math.radians(135.0)
        r0, psi0 = compute_polar_start(0.01, -0.01, 0.0, 0.0, fallback_psi=target_psi)
        self.assertLess(r0, 0.05)
        self.assertAlmostEqual(psi0, target_psi, places=9)
        sp_origin = PolarReconfigSpline(
            cx=0.0,
            cy=0.0,
            z_base=1.30,
            x0=0.01,
            y0=-0.01,
            vx0=0.0,
            vy0=0.0,
            r_target=0.65,
            psi_target=target_psi,
            duration=2.8,
        )
        for k in range(1, 28):
            _, _, _, psi_mid = sp_origin.evaluate(float(k) * 0.1)
            self.assertAlmostEqual(psi_mid, target_psi, places=7)

    # ------------------------------------------------------------------
    # 3. Analytical Feedforward vs Central Finite Differences (< 1e-4 m/s)
    # ------------------------------------------------------------------
    def test_polar_and_wave_feedforward_match_finite_differences(self) -> None:
        eps = 1e-5
        sp = PolarReconfigSpline(
            cx=0.15,
            cy=-0.10,
            z_base=1.30,
            x0=0.15 + 0.80 * math.cos(0.0),
            y0=-0.10 + 0.80 * math.sin(0.0),
            vx0=0.0,
            vy0=0.0,
            r_target=0.65,
            psi_target=math.radians(30.0),
            duration=2.80,
        )
        for sample_i in range(1, 27):
            t = float(sample_i) * 0.10
            _, vel, _, _ = sp.evaluate(t)
            pos_minus, _, _, _ = sp.evaluate(t - eps)
            pos_plus, _, _, _ = sp.evaluate(t + eps)
            fd_vx = (pos_plus[0] - pos_minus[0]) / (2.0 * eps)
            fd_vy = (pos_plus[1] - pos_minus[1]) / (2.0 * eps)
            fd_vz = (pos_plus[2] - pos_minus[2]) / (2.0 * eps)
            self.assertLess(abs(vel[0] - fd_vx), 1e-4)
            self.assertLess(abs(vel[1] - fd_vy), 1e-4)
            self.assertLess(abs(vel[2] - fd_vz), 1e-4)

        # Decoupled wave ramp-in (product rule with non-zero dalpha_dt)
        ramp_dur = 2.0
        omega_rot = (2.0 * math.pi) / 12.0
        omega_wave = (2.0 * math.pi) / 6.0
        phi_k = -2.0 * math.pi / 3.0

        def wave_state_at(t_val: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
            # Integrate quintic velocity finely or use exact antiderivative of quintic s(u):
            # int_0^t s(u/T) du = T * (2.5 u^4 - 3.0 u^5 + 1.0 u^6)
            u = t_val / ramp_dur
            s, ds_dt = quintic_profile(u, ramp_dur)
            int_s = ramp_dur * (2.5 * (u ** 4) - 3.0 * (u ** 5) + 1.0 * (u ** 6))
            psi_t = 0.4 + omega_rot * int_s
            w_phase = omega_wave * int_s
            z_v, vz_v = eval_wave_z_vz(
                1.30, 0.25, w_phase, phi_k, s, ds_dt, s * omega_wave
            )
            return eval_polar_pose_vel(
                0.0, 0.0, z_v, vz_v, 0.65, 0.0, psi_t, s * omega_rot
            )

        for sample_i in range(1, 19):
            t = float(sample_i) * 0.10
            _, vel = wave_state_at(t)
            p_m, _ = wave_state_at(t - eps)
            p_p, _ = wave_state_at(t + eps)
            for axis in range(3):
                fd_v = (p_p[axis] - p_m[axis]) / (2.0 * eps)
                self.assertLess(abs(vel[axis] - fd_v), 1e-4)

        # FAULT_HOVER_WAIT smooth braking (alpha held constant = 1.0, beta & gamma -> 0)
        brake_dur = 0.70

        def brake_state_at(t_val: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
            u = t_val / brake_dur
            s, _ = quintic_profile(u, brake_dur)
            gain = 1.0 - s
            int_gain = t_val - brake_dur * (
                2.5 * (u ** 4) - 3.0 * (u ** 5) + 1.0 * (u ** 6)
            )
            psi_t = 1.1 + omega_rot * int_gain
            w_phase = 0.8 + omega_wave * int_gain
            z_v, vz_v = eval_wave_z_vz(
                1.30, 0.25, w_phase, phi_k, 1.0, 0.0, gain * omega_wave
            )
            return eval_polar_pose_vel(
                0.0, 0.0, z_v, vz_v, 0.80, 0.0, psi_t, gain * omega_rot
            )

        for sample_i in range(1, 13):
            t = float(sample_i) * 0.05
            _, vel = brake_state_at(t)
            p_m, _ = brake_state_at(t - eps)
            p_p, _ = brake_state_at(t + eps)
            for axis in range(3):
                fd_v = (p_p[axis] - p_m[axis]) / (2.0 * eps)
                self.assertLess(abs(vel[axis] - fd_v), 1e-4)

    # ------------------------------------------------------------------
    # 4. Exact 3.0s Fly-Grace + 3.0s Hover-Wait AND <0.45m Rear-End Guard
    # ------------------------------------------------------------------
    def test_3s_plus_3s_sequence_and_rear_end_collision_guard(self) -> None:
        ids = ['X3_1', 'X3_2', 'X3_3', 'X3_4']
        mon = SwarmFaultMonitor(drone_ids=ids)
        dt = 0.02
        now = 0.0

        # Initialize healthy 4-drone ring at R = 0.80 m
        for idx, ns in enumerate(ids):
            ang = idx * (0.5 * math.pi)
            x = 0.80 * math.cos(ang)
            y = 0.80 * math.sin(ang)
            mon.update_target_pose(ns, x, y, 1.30)
            mon.update_odometry(ns, x, y, 1.30, now=now, vz=0.0)

        # Case A: Drop odom on X3_2 with stationary far teammates -> full 3.0s + 3.0s = 6.0s
        fault_detected_t = None
        hover_entered_t = None
        kill_entered_t = None
        stage = 'CIRCULAR_WAVE'
        hover_start_t = 0.0

        for _ in range(400):  # up to 8.0s
            now = round(now + dt, 6)
            for idx, ns in enumerate(ids):
                if ns == 'X3_2':
                    continue  # odom dropped at t=0.0
                ang = idx * (0.5 * math.pi)
                x = 0.80 * math.cos(ang)
                y = 0.80 * math.sin(ang)
                mon.update_target_pose(ns, x, y, 1.30)
                mon.update_odometry(ns, x, y, 1.30, now=now, vz=0.0)

            suspects = mon.step(now=now, dt=dt, formation_airborne=True, z_base=1.30)
            if stage == 'CIRCULAR_WAVE' and 'X3_2' in suspects:
                fault_detected_t = mon.records['X3_2'].fault_start_t
                stage = 'FAULT_FLY_GRACE'
            if stage == 'FAULT_FLY_GRACE':
                self.assertFalse(
                    mon.check_rear_end_proximity('X3_2', ids, 0.45, now=now)
                )
                f_el = now - (fault_detected_t or now)
                if f_el >= 3.0 - 1e-9:
                    stage = 'FAULT_HOVER_WAIT'
                    hover_entered_t = now
                    hover_start_t = now
            elif stage == 'FAULT_HOVER_WAIT':
                if (now - hover_start_t) >= 3.0 - 1e-9:
                    kill_entered_t = now
                    mon.evict_drone('X3_2', now, 'odom_timeout_6s')
                    stage = 'KILL_AND_CLEAR'
                    break

        self.assertIsNotNone(fault_detected_t)
        self.assertIsNotNone(hover_entered_t)
        self.assertIsNotNone(kill_entered_t)
        assert fault_detected_t is not None
        assert hover_entered_t is not None
        assert kill_entered_t is not None
        self.assertAlmostEqual(hover_entered_t - fault_detected_t, 3.0, delta=0.025)
        self.assertAlmostEqual(kill_entered_t - fault_detected_t, 6.0, delta=0.025)

        # Case B: Freeze X3_2 on orbiting ring (T_rot = 12s -> 30 deg/s); trailing X3_1
        # approaches < 0.45m at ~1.91s (< 3.0s) and cuts FAULT_FLY_GRACE short early!
        mon2 = SwarmFaultMonitor(drone_ids=ids)
        now = 0.0
        omega_rot = (2.0 * math.pi) / 12.0
        frozen_x = 0.0
        frozen_y = 0.80
        early_cut_elapsed = None

        for step_k in range(200):
            now = round(step_k * dt, 6)
            for idx, ns in enumerate(ids):
                ang = idx * (0.5 * math.pi) + omega_rot * now
                tx = 0.80 * math.cos(ang)
                ty = 0.80 * math.sin(ang)
                mon2.update_target_pose(ns, tx, ty, 1.30)
                if ns == 'X3_2':
                    mon2.update_odometry(ns, frozen_x, frozen_y, 1.30, now=now, vz=0.0)
                else:
                    mon2.update_odometry(ns, tx, ty, 1.30, now=now, vz=0.0)

            suspects2 = mon2.step(now=now, dt=dt, formation_airborne=True, z_base=1.30)
            if 'X3_2' in suspects2 and mon2.check_rear_end_proximity(
                'X3_2', ids, 0.45, now=now
            ):
                f0 = mon2.records['X3_2'].fault_start_t or 0.0
                early_cut_elapsed = now - f0
                break

        self.assertIsNotNone(early_cut_elapsed)
        assert early_cut_elapsed is not None
        self.assertLess(early_cut_elapsed, 2.5)
        self.assertGreater(early_cut_elapsed, 0.5)

    # ------------------------------------------------------------------
    # 5. Recovery Hysteresis (0.50s required; 0.20s flicker rejected)
    # ------------------------------------------------------------------
    def test_recovery_hysteresis_rejects_brief_flicker_and_accepts_sustained(self) -> None:
        mon = SwarmFaultMonitor(drone_ids=['X3_1', 'X3_2'])
        dt = 0.02
        now = 0.0
        mon.update_target_pose('X3_1', 0.50, 0.0, 1.30)
        mon.update_target_pose('X3_2', -0.50, 0.0, 1.30)
        mon.update_odometry('X3_1', 0.50, 0.0, 1.30, now=now)
        # Inject > 0.40 m tracking error on X3_2
        mon.update_odometry('X3_2', -0.50, 0.55, 1.30, now=now)
        suspects = mon.step(now=now, dt=dt, formation_airborne=True)
        self.assertIn('X3_2', suspects)
        original_fault_t = mon.records['X3_2'].fault_start_t

        # Brief 0.20 s (10 ticks) healthy flicker (< 0.25 m error) -> MUST NOT clear!
        for _ in range(10):
            now = round(now + dt, 6)
            mon.update_odometry('X3_1', 0.50, 0.0, 1.30, now=now)
            mon.update_odometry('X3_2', -0.50, 0.05, 1.30, now=now)
            suspects = mon.step(now=now, dt=dt, formation_airborne=True)
        self.assertIn('X3_2', suspects)
        self.assertEqual(mon.records['X3_2'].fault_start_t, original_fault_t)

        # Relapse for 2 ticks -> resets healthy_streak_sec without resetting fault_start_t
        for _ in range(2):
            now = round(now + dt, 6)
            mon.update_odometry('X3_1', 0.50, 0.0, 1.30, now=now)
            mon.update_odometry('X3_2', -0.50, 0.50, 1.30, now=now)
            suspects = mon.step(now=now, dt=dt, formation_airborne=True)
        self.assertEqual(mon.records['X3_2'].healthy_streak_sec, 0.0)
        self.assertEqual(mon.records['X3_2'].fault_start_t, original_fault_t)

        # Sustained 0.55 s (28 ticks) healthy tracking -> MUST clear cleanly!
        for _ in range(28):
            now = round(now + dt, 6)
            mon.update_odometry('X3_1', 0.50, 0.0, 1.30, now=now)
            mon.update_odometry('X3_2', -0.50, 0.04, 1.30, now=now)
            suspects = mon.step(now=now, dt=dt, formation_airborne=True)
        self.assertNotIn('X3_2', suspects)
        self.assertEqual(mon.records['X3_2'].status, DroneHealthStatus.ACTIVE)

    # ------------------------------------------------------------------
    # 6. ArUco Z-Noise Persistence Filter (2-tick spike vs 0.35s grounded)
    # ------------------------------------------------------------------
    def test_aruco_z_noise_persistence_filter(self) -> None:
        mon = SwarmFaultMonitor(drone_ids=['X3_1'])
        dt = 0.02
        now = 0.0
        # Omit target_pose so we isolate grounded_floor trigger purely from tracking_error
        mon.update_odometry('X3_1', 0.80, 0.0, 1.30, now=now, vz=0.0)
        self.assertEqual(mon.step(now=now, dt=dt, formation_airborne=True), [])

        # 2-tick monocular solvePnP Z-spike to z = 0.10 m -> MUST NOT flag suspect!
        for _ in range(2):
            now = round(now + dt, 6)
            mon.update_odometry('X3_1', 0.80, 0.0, 0.10, now=now, vz=0.0)
            suspects = mon.step(now=now, dt=dt, formation_airborne=True, z_base=1.30)
            self.assertEqual(suspects, [])

        # Return to normal z = 1.30 m
        now = round(now + dt, 6)
        mon.update_odometry('X3_1', 0.80, 0.0, 1.30, now=now, vz=0.0)
        self.assertEqual(mon.step(now=now, dt=dt, formation_airborne=True), [])

        # Sustained 0.35 s (18 ticks) grounded reading (z = 0.10 m, |vz| = 0.05 < 0.20) -> MUST flag!
        suspects_final: List[str] = []
        for _ in range(18):
            now = round(now + dt, 6)
            mon.update_odometry('X3_1', 0.80, 0.0, 0.10, now=now, vz=-0.05)
            suspects_final = mon.step(now=now, dt=dt, formation_airborne=True, z_base=1.30)
        self.assertIn('X3_1', suspects_final)
        self.assertEqual(mon.records['X3_1'].fault_reason, 'grounded_floor')

    # ------------------------------------------------------------------
    # 7. Correlated 2-Drone Drop Within Rolling 1.50 s -> GLOBAL_FAILSAFE
    # ------------------------------------------------------------------
    def test_correlated_two_drone_drop_triggers_infra_failsafe(self) -> None:
        ids = ['X3_1', 'X3_2', 'X3_3', 'X3_4']
        mon = SwarmFaultMonitor(drone_ids=ids, correlated_fault_window_sec=1.50)
        dt = 0.02
        now = 0.0
        for ns in ids:
            mon.update_odometry(ns, 0.8, 0.0, 1.3, now=now, vz=0.0)

        # Manual kills must NOT trigger correlated_infra_fault
        mon.request_manual_kill('X3_1', now=0.10, reason='manual_disarm')
        mon.evict_drone('X3_1', now=0.10, reason='manual_disarm')
        self.assertFalse(mon.correlated_infra_fault)

        # Drop X3_2 at t=0.20, then X3_3 at t=0.90 (within 1.50 s rolling window)
        for _ in range(70):  # 1.40 s
            now = round(now + dt, 6)
            mon.update_odometry('X3_4', 0.8, 0.0, 1.3, now=now, vz=0.0)
            if now < 0.20:
                mon.update_odometry('X3_2', 0.8, 0.0, 1.3, now=now, vz=0.0)
            if now < 0.90:
                mon.update_odometry('X3_3', 0.8, 0.0, 1.3, now=now, vz=0.0)
            mon.step(now=now, dt=dt, formation_airborne=True, z_base=1.30)

        self.assertTrue(mon.correlated_infra_fault)

    # ------------------------------------------------------------------
    # 8. Velocity-Continuous Hermite Re-Seeding Mid-LEVEL_Z & Mid-RECONFIG_XY
    # ------------------------------------------------------------------
    def test_hermite_velocity_continuity_mid_level_z_and_mid_reconfig_xy(self) -> None:
        # Mid-LEVEL_Z re-seed check
        lvl_1 = LevelZSpline(
            fixed_x=0.80, fixed_y=0.0, z0=1.55, vz0=0.0, z_target=1.30, duration=1.80
        )
        pos_mid, vel_mid = lvl_1.evaluate(0.85)
        self.assertGreater(abs(vel_mid[2]), 0.05)

        lvl_reseeded = LevelZSpline(
            fixed_x=pos_mid[0],
            fixed_y=pos_mid[1],
            z0=pos_mid[2],
            vz0=vel_mid[2],
            z_target=1.30,
            duration=1.80,
        )
        self.assertTrue(lvl_reseeded.use_hermite)
        pos_0, vel_0 = lvl_reseeded.evaluate(0.0)
        self.assertAlmostEqual(pos_0[2], pos_mid[2], places=9)
        self.assertAlmostEqual(vel_0[2], vel_mid[2], places=9)
        pos_end, vel_end = lvl_reseeded.evaluate(1.80)
        self.assertAlmostEqual(pos_end[2], 1.30, places=9)
        self.assertAlmostEqual(vel_end[2], 0.0, places=9)

        # Mid-RECONFIG_XY 3 -> 2 eviction & Hermite re-seed check
        init_3 = {
            'X3_1': math.radians(0.0),
            'X3_3': math.radians(180.0),
            'X3_4': math.radians(270.0),
        }
        ids_3, tgt_3, _ = solve_minimum_displacement_slots(init_3)
        splines_3 = {
            ns: PolarReconfigSpline(
                cx=0.0,
                cy=0.0,
                z_base=1.30,
                x0=0.80 * math.cos(init_3[ns]),
                y0=0.80 * math.sin(init_3[ns]),
                vx0=0.0,
                vy0=0.0,
                r_target=0.65,
                psi_target=tgt_3[ns],
                duration=2.80,
            )
            for ns in ids_3
        }

        # Advance 1.25 s into RECONFIG_XY, then kill X3_4 and re-seed 3 -> 2 (X3_1, X3_3 -> R=0.50m, 180 deg)
        mid_t = 1.25
        mid_states: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float], float]] = {}
        for ns in ('X3_1', 'X3_3'):
            p_m, v_m, _, psi_m = splines_3[ns].evaluate(mid_t)
            mid_states[ns] = (p_m, v_m, psi_m)

        angles_2 = {ns: mid_states[ns][2] for ns in ('X3_1', 'X3_3')}
        ids_2, tgt_2, _ = solve_minimum_displacement_slots(angles_2)
        r_target_2 = compute_target_radius(2, 0.40, 0.0, 4)
        self.assertAlmostEqual(r_target_2, 0.50, places=6)

        for ns in ids_2:
            p0, v0, _ = mid_states[ns]
            sp_2 = PolarReconfigSpline(
                cx=0.0,
                cy=0.0,
                z_base=1.30,
                x0=p0[0],
                y0=p0[1],
                vx0=v0[0],
                vy0=v0[1],
                r_target=r_target_2,
                psi_target=tgt_2[ns],
                duration=2.80,
            )
            self.assertTrue(sp_2.use_hermite)
            p_start, v_start, _, _ = sp_2.evaluate(0.0)
            self.assertLess(math.hypot(p_start[0] - p0[0], p_start[1] - p0[1]), 1e-6)
            self.assertLess(math.hypot(v_start[0] - v0[0], v_start[1] - v0[1]), 1e-6)

            p_final, v_final, r_final, _ = sp_2.evaluate(2.80)
            self.assertAlmostEqual(r_final, 0.50, places=6)
            self.assertLess(math.hypot(v_final[0], v_final[1]), 1e-6)
            self.assertAlmostEqual(math.hypot(p_final[0], p_final[1]), 0.50, places=6)

    # ------------------------------------------------------------------
    # 9. Smooth Velocity-Limited Monotonic Safe Landing (Trough & Crest, Both Amplitudes)
    # ------------------------------------------------------------------
    def test_safe_landing_monotonic_velocity_limited_quintic(self) -> None:
        z_touchdown = 0.05
        # Test across circular (A=0.25m -> trough 1.05m, crest 1.55m) and wide line (A=0.35m -> trough 1.15m, crest 1.85m)
        # including climbing trough drones (vz0 > 0, which must clamp to 0 with ZERO upward bounce)
        # and descending drones (vz0 < 0, which must preserve C1 downward velocity seamlessly)
        cases = [
            (0.40, 0.0),
            (1.05, +0.27),   # Circular wave climbing from trough -> zero upward jump
            (1.30, +0.26),   # Mid-crossing upward -> zero upward jump
            (1.55, 0.0),     # Circular wave crest
            (1.30, -0.24),   # Active downward wave velocity -> C1 Hermite descent
            (1.15, +0.37),   # Wide Line Wave (A=0.35m) climbing -> zero upward jump
            (1.85, -0.28),   # Wide Line Wave (A=0.35m, z_base=1.50m) crest/descending
        ]
        for z0, vz0 in cases:
            dur = compute_safe_land_duration(z0, z_touchdown=z_touchdown)
            self.assertGreaterEqual(dur, max(2.5, z0 / 0.30) - 1e-9)

            z_start, vz_start = eval_safe_land_z_vz(
                z0, z_touchdown, 0.0, dur, vz0=vz0, max_peak_speed=0.32
            )
            self.assertAlmostEqual(z_start, z0, places=9)
            if vz0 >= 0.0:
                self.assertAlmostEqual(vz_start, 0.0, places=9)
            else:
                self.assertAlmostEqual(vz_start, vz0, places=6)

            prev_z = z_start
            peak_down_speed = 0.0
            steps = 240
            for k in range(1, steps + 1):
                t = (dur * k) / float(steps)
                z_cur, vz_cur = eval_safe_land_z_vz(
                    z0, z_touchdown, t, dur, vz0=vz0, max_peak_speed=0.32
                )
                # Strict monotonicity: NEVER rebounds upward by even 1e-12 m
                self.assertLessEqual(z_cur, prev_z + 1e-12)
                self.assertLessEqual(vz_cur, 1e-12)
                peak_down_speed = max(peak_down_speed, abs(vz_cur))
                prev_z = z_cur

            self.assertLessEqual(peak_down_speed, 0.32 + 1e-6)
            z_end, vz_end = eval_safe_land_z_vz(
                z0, z_touchdown, dur, dur, vz0=vz0, max_peak_speed=0.32
            )
            self.assertAlmostEqual(z_end, z_touchdown, places=9)
            self.assertAlmostEqual(vz_end, 0.0, places=9)

        # Verify LAND fault-monitor exemption pattern: when formation_airborne=False
        # (or fault_monitor.step skipped during LAND), floor touch at z < 0.25m across all 4 drones
        # NEVER triggers correlated_infra_fault!
        mon = SwarmFaultMonitor(drone_ids=['X3_1', 'X3_2', 'X3_3', 'X3_4'])
        for step_i in range(30):
            now = float(step_i) * 0.02
            for ns in ('X3_1', 'X3_2', 'X3_3', 'X3_4'):
                mon.update_odometry(ns, 0.5, 0.0, 0.08, now=now, vz=-0.05)
            mon.step(now=now, dt=0.02, formation_airborne=False, z_base=0.05)
        self.assertFalse(mon.correlated_infra_fault)

    # ------------------------------------------------------------------
    # 10. Task 1 Line Wave Contraction (4 -> 3 -> 2 -> 1), <= 0.5d Shift & Spacing >= d
    # ------------------------------------------------------------------
    def test_line_wave_contraction_outer_and_inner_kills_and_fov(self) -> None:
        d = compute_line_spacing(0.70, d_safe=0.40)
        self.assertAlmostEqual(d, 0.70, places=6)
        # Unsafe small spacing must clamp >= max(0.46, 1.15 * d_safe)
        self.assertGreaterEqual(compute_line_spacing(0.20, d_safe=0.40), 0.46 - 1e-9)

        # Total line length L(N) = (N - 1) * d: 3d -> 2d -> 1d -> 0
        self.assertAlmostEqual(compute_target_line_length(4, d, 0.40), 3.0 * d, places=6)
        self.assertAlmostEqual(compute_target_line_length(3, d, 0.40), 2.0 * d, places=6)
        self.assertAlmostEqual(compute_target_line_length(2, d, 0.40), 1.0 * d, places=6)
        self.assertAlmostEqual(compute_target_line_length(1, d, 0.40), 0.0, places=6)

        # Centered slot offsets for N=4: [-1.5d, -0.5d, +0.5d, +1.5d]
        slots_4 = compute_line_slot_offsets(4, d, 0.40)
        self.assertEqual(len(slots_4), 4)
        for got, exp in zip(slots_4, [-1.5 * d, -0.5 * d, +0.5 * d, +1.5 * d]):
            self.assertAlmostEqual(got, exp, places=7)

        # 10 ft (3.05 m) single-camera FOV check: PASS for d=0.70, z=1.30, A=0.25, HFOV=80 deg
        fits_nom, half_nom, max_half_nom = check_line_camera_fov(
            n_active=4,
            line_spacing=0.70,
            ceiling_height=3.05,
            z_base=1.30,
            amplitude=0.25,
            camera_hfov_deg=80.0,
        )
        self.assertTrue(fits_nom)
        self.assertLessEqual(half_nom, max_half_nom)

        # Wide Gazebo override (d=1.00, z=1.50, A=0.35) flags single-camera advisory cleanly
        fits_wide, _, _ = check_line_camera_fov(
            n_active=4,
            line_spacing=1.00,
            ceiling_height=3.05,
            z_base=1.50,
            amplitude=0.35,
            camera_hfov_deg=80.0,
        )
        self.assertFalse(fits_wide)

        cx, cy = 0.20, -0.15  # Permanently locked non-zero formation centroid
        settled_4: Dict[str, Tuple[float, float]] = {
            'X3_1': (cx - 1.5 * d, cy),
            'X3_2': (cx - 0.5 * d, cy),
            'X3_3': (cx + 0.5 * d, cy),
            'X3_4': (cx + 1.5 * d, cy),
        }

        # Verify BOTH outer kill (X3_1, X3_4) AND inner kill (X3_2, X3_3) from settled N=4:
        #   - Ascending order strictly preserved
        #   - Max shift per drone <= 0.5 * d (0.35 m)
        #   - Pairwise spacing >= d (0.70 m) at EVERY instant tau in [0, 1]
        #   - Wave phase step transitions 90 deg -> 120 deg
        for killed_ns in ('X3_1', 'X3_2', 'X3_3', 'X3_4'):
            surv_3 = {k: v for k, v in settled_4.items() if k != killed_ns}
            ids_3, tgt_3, off_3, phi_3 = solve_line_contraction_slots(
                surv_3, cx=cx, cy=cy, line_spacing=d, line_axis_deg=0.0, d_safe=0.40
            )
            self.assertEqual(len(ids_3), 3)
            # Ascending order preserved
            expected_order = [ns for ns in ('X3_1', 'X3_2', 'X3_3', 'X3_4') if ns != killed_ns]
            self.assertEqual(ids_3, expected_order)
            for exp_off, ns in zip([-1.0 * d, 0.0, +1.0 * d], ids_3):
                self.assertAlmostEqual(off_3[ns], exp_off, places=7)
                shift = math.hypot(tgt_3[ns][0] - surv_3[ns][0], tgt_3[ns][1] - surv_3[ns][1])
                self.assertLessEqual(shift, 0.5 * d + 1e-9)

            # 120 deg phase spacing: 0, -120, -240 deg
            self.assertAlmostEqual(math.degrees(phi_3[ids_3[0]]), 0.0, places=6)
            self.assertAlmostEqual(math.degrees(phi_3[ids_3[1]]), -120.0, places=6)
            self.assertAlmostEqual(math.degrees(phi_3[ids_3[2]]), -240.0, places=6)

            splines_3 = {
                ns: LineReconfigSpline(
                    cx=cx,
                    cy=cy,
                    z_base=1.30,
                    x0=surv_3[ns][0],
                    y0=surv_3[ns][1],
                    vx0=0.0,
                    vy0=0.0,
                    x_target=tgt_3[ns][0],
                    y_target=tgt_3[ns][1],
                    duration=2.80,
                )
                for ns in ids_3
            }
            for step_i in range(0, 101):
                t_eval = 2.80 * (float(step_i) / 100.0)
                pts = [splines_3[ns].evaluate(t_eval)[0] for ns in ids_3]
                # Strictly ascending X (zero crossings) and >= d spacing throughout!
                self.assertLess(pts[0][0], pts[1][0])
                self.assertLess(pts[1][0], pts[2][0])
                self.assertGreaterEqual(pts[1][0] - pts[0][0], d - 1e-9)
                self.assertGreaterEqual(pts[2][0] - pts[1][0], d - 1e-9)

        # Continue contraction 3 -> 2 -> 1 (from settled 3-drone line, kill middle X3_3 -> N=2, then kill X3_4 -> N=1)
        settled_3 = {
            'X3_1': (cx - 1.0 * d, cy),
            'X3_3': (cx, cy),
            'X3_4': (cx + 1.0 * d, cy),
        }
        surv_2 = {'X3_1': settled_3['X3_1'], 'X3_4': settled_3['X3_4']}
        ids_2, tgt_2, off_2, phi_2 = solve_line_contraction_slots(
            surv_2, cx=cx, cy=cy, line_spacing=d, line_axis_deg=0.0, d_safe=0.40
        )
        self.assertEqual(ids_2, ['X3_1', 'X3_4'])
        self.assertAlmostEqual(off_2['X3_1'], -0.5 * d, places=7)
        self.assertAlmostEqual(off_2['X3_4'], +0.5 * d, places=7)
        self.assertAlmostEqual(math.degrees(phi_2['X3_1']), 0.0, places=6)
        self.assertAlmostEqual(math.degrees(phi_2['X3_4']), -180.0, places=6)
        for ns in ids_2:
            shift = abs(tgt_2[ns][0] - surv_2[ns][0])
            self.assertLessEqual(shift, 0.5 * d + 1e-9)

        # 2 -> 1: single survivor converges to permanent centroid (cx, cy)
        ids_1, tgt_1, off_1, phi_1 = solve_line_contraction_slots(
            {'X3_4': tgt_2['X3_4']}, cx=cx, cy=cy, line_spacing=d
        )
        self.assertEqual(ids_1, ['X3_4'])
        self.assertAlmostEqual(tgt_1['X3_4'][0], cx, places=7)
        self.assertAlmostEqual(tgt_1['X3_4'][1], cy, places=7)
        self.assertAlmostEqual(off_1['X3_4'], 0.0, places=7)
        self.assertAlmostEqual(phi_1['X3_4'], 0.0, places=7)

    # ------------------------------------------------------------------
    # 11. Line Wave 2x2 Square Spawn Non-Crossing Alignment, Feedforward & Mid-Reconfig Hermite
    # ------------------------------------------------------------------
    def test_line_wave_square_spawn_feedforward_and_hermite_reseed(self) -> None:
        d = 0.70
        # 2x2 square spawn where two pairs share identical X coordinates (-0.50 and +0.50)
        square_spawn: Dict[str, Tuple[float, float]] = {
            'X3_1': (-0.50, -0.50),
            'X3_2': (0.50, -0.50),
            'X3_3': (0.50, 0.50),
            'X3_4': (-0.50, 0.50),
        }
        ordered_ids, target_xy, _, _ = solve_initial_line_assignment(
            square_spawn, cx=0.0, cy=0.0, line_spacing=d, line_axis_deg=0.0, d_safe=0.40
        )
        self.assertEqual(len(set(ordered_ids)), 4)

        align_splines = {
            ns: LineReconfigSpline(
                cx=0.0,
                cy=0.0,
                z_base=1.30,
                x0=square_spawn[ns][0],
                y0=square_spawn[ns][1],
                vx0=0.0,
                vy0=0.0,
                x_target=target_xy[ns][0],
                y_target=target_xy[ns][1],
                duration=2.80,
            )
            for ns in ordered_ids
        }

        eps = 1e-5
        min_pair_dist = float('inf')
        for step_i in range(1, 56):
            t_val = float(step_i) * 0.05
            pts_now: List[Tuple[float, float, float]] = []
            for ns in ordered_ids:
                pos, vel, _ = align_splines[ns].evaluate(t_val)
                pts_now.append(pos)
                # Central finite difference check (< 1e-4 m/s)
                p_m, _, _ = align_splines[ns].evaluate(t_val - eps)
                p_p, _, _ = align_splines[ns].evaluate(t_val + eps)
                for ax in range(3):
                    fd_v = (p_p[ax] - p_m[ax]) / (2.0 * eps)
                    self.assertLess(abs(vel[ax] - fd_v), 1e-4)
            for i in range(len(pts_now)):
                for j in range(i + 1, len(pts_now)):
                    dist = math.hypot(
                        pts_now[i][0] - pts_now[j][0],
                        pts_now[i][1] - pts_now[j][1],
                    )
                    min_pair_dist = min(min_pair_dist, dist)

        # Explicitly assert zero 2D segment crossings across all 6 drone pairs
        for i in range(len(ordered_ids)):
            ns_i = ordered_ids[i]
            for j in range(i + 1, len(ordered_ids)):
                ns_j = ordered_ids[j]
                self.assertFalse(
                    _segments_cross_2d(
                        square_spawn[ns_i],
                        target_xy[ns_i],
                        square_spawn[ns_j],
                        target_xy[ns_j],
                    )
                )

        # Analytical minimum 2D separation from 1.0x1.0m square to d=0.70m line is
        # 0.70 / sqrt(0.70^2 + 1.0^2) = 0.5735 m (>> d_safe = 0.40 m)
        self.assertGreater(min_pair_dist, 0.55)
        # At t = duration, all 4 drones have converged strictly onto y = 0.0
        for ns in ordered_ids:
            pos_end, vel_end, _ = align_splines[ns].evaluate(2.80)
            self.assertAlmostEqual(pos_end[1], 0.0, places=7)
            self.assertLess(math.hypot(vel_end[0], vel_end[1]), 1e-7)

        # Mid-RECONFIG_XY second kill (e.g., killed mid-ALIGN_LINE with non-zero lateral y & velocity!)
        mid_t = 1.20
        mid_pos_vel = {
            ns: align_splines[ns].evaluate(mid_t)[:2]
            for ns in ordered_ids
            if ns != ordered_ids[1]
        }
        surv_xy = {ns: (pv[0][0], pv[0][1]) for ns, pv in mid_pos_vel.items()}
        ids_reseed, tgt_reseed, _, _ = solve_line_contraction_slots(
            surv_xy, cx=0.0, cy=0.0, line_spacing=d, line_axis_deg=0.0, d_safe=0.40
        )
        for ns in ids_reseed:
            p0, v0 = mid_pos_vel[ns]
            sp_h = LineReconfigSpline(
                cx=0.0,
                cy=0.0,
                z_base=1.30,
                x0=p0[0],
                y0=p0[1],
                vx0=v0[0],
                vy0=v0[1],
                x_target=tgt_reseed[ns][0],
                y_target=tgt_reseed[ns][1],
                duration=2.80,
            )
            self.assertTrue(sp_h.use_hermite)
            p_start, v_start, _ = sp_h.evaluate(0.0)
            self.assertLess(math.hypot(p_start[0] - p0[0], p_start[1] - p0[1]), 1e-7)
            self.assertLess(math.hypot(v_start[0] - v0[0], v_start[1] - v0[1]), 1e-7)
            p_final, v_final, _ = sp_h.evaluate(2.80)
            self.assertAlmostEqual(p_final[0], tgt_reseed[ns][0], places=7)
            self.assertAlmostEqual(p_final[1], 0.0, places=7)
            self.assertLess(math.hypot(v_final[0], v_final[1]), 1e-7)

        # Line Wave lateral drift proximity early-hold guard (< 0.45 m)
        mon_line = SwarmFaultMonitor(drone_ids=['X3_1', 'X3_2', 'X3_3', 'X3_4'])
        mon_line.update_target_pose('X3_1', -1.05, 0.0, 1.30)
        mon_line.update_target_pose('X3_2', -0.35, 0.0, 1.30)
        mon_line.update_odometry('X3_1', -1.05, 0.0, 1.30, now=1.0, vz=0.0)
        # X3_2 drifts sideways/toward X3_1 (>0.40m error AND within 0.35m of X3_1)
        mon_line.update_odometry('X3_2', -0.75, 0.10, 1.30, now=1.0, vz=0.0)
        suspects_line = mon_line.step(now=1.0, dt=0.02, formation_airborne=True, z_base=1.30)
        self.assertIn('X3_2', suspects_line)
        self.assertTrue(
            mon_line.check_early_proximity_hold(
                'X3_2', ['X3_1', 'X3_2', 'X3_3', 'X3_4'], 0.45, now=1.0
            )
        )

    def test_line_in_place_holds_arming_xy_and_skips_align(self) -> None:
        from types import SimpleNamespace
        from unified_healing_swarm import SwarmState, UnifiedHealingSwarmNode

        transitions = []
        hold_xy = {'d1': (-0.65, 0.12), 'd2': (0.55, -0.18), 'd3': (-0.10, 0.05)}
        stub = SimpleNamespace(
            task_mode='line_wave',
            is_line_mode=True,
            is_hover_mode=False,
            is_move_x_mode=False,
            line_in_place=True,
            line_spacing=0.70,
            line_axis_deg=0.0,
            center_x=0.0,
            center_y=0.0,
            active_drones=['d1', 'd2', 'd3'],
            in_place_anchors_xy={},
            drone_phi={},
            drone_line_offset={'d1': -0.7, 'd2': 0.0, 'd3': 0.7},
            hover_frozen=False,
            landing_requested=False,
            align_duration=4.8,
            _current_cmd_or_odom_pos=lambda ns: (hold_xy[ns][0], hold_xy[ns][1], 0.40),
            _refresh_target_geometry=lambda n: None,
            _active_wave_state=lambda: SwarmState.LINE_WAVE,
            _record_event=lambda *args, **kwargs: None,
            _transition_to=lambda st, now, detail='': transitions.append((st, detail)),
            target_radius=0.0,
            target_line_length=1.4,
            formation_type='LINE_WAVE',
        )
        UnifiedHealingSwarmNode._enter_active_wave_fresh = (
            UnifiedHealingSwarmNode._enter_active_wave_fresh
        )
        stub._enter_active_wave_fresh = UnifiedHealingSwarmNode._enter_active_wave_fresh.__get__(stub)
        stub._enter_line_in_place_wave = UnifiedHealingSwarmNode._enter_line_in_place_wave.__get__(stub)
        stub._line_slot_world_xy = UnifiedHealingSwarmNode._line_slot_world_xy.__get__(stub)

        UnifiedHealingSwarmNode._dispatch_active_task_transition(stub, 10.0, initial=True)

        self.assertEqual(transitions[-1][0], SwarmState.LINE_WAVE)
        for ns, xy in hold_xy.items():
            self.assertEqual(stub._line_slot_world_xy(ns), xy)
        # Wave phase ordered along +X: d1 (-0.65) -> d3 (-0.10) -> d2 (+0.55)
        self.assertAlmostEqual(stub.drone_phi['d1'], 0.0, places=6)
        self.assertAlmostEqual(stub.drone_phi['d3'], -2.0 * math.pi / 3.0, places=6)
        self.assertAlmostEqual(stub.drone_phi['d2'], -4.0 * math.pi / 3.0, places=6)


if __name__ == '__main__':
    unittest.main()
