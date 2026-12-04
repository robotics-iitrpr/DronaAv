#!/usr/bin/env python3
"""Comprehensive unit test suite for the self-healing circular rotating wave stack.

Run with either:
  pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
  python3 -m unittest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
"""

import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple
import unittest

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

from fault_monitor import DroneHealthStatus, SwarmFaultMonitor  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import rclpy  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from ring_geometry import (  # noqa: E402
    LevelZSpline,
    LineReconfigSpline,
    PolarReconfigSpline,
    _segments_cross_2d,
    check_line_camera_fov,
    compute_fov_clamped_line_spacing,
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
    normalize_camera_wide_axis,
    quintic_profile,
    solve_initial_line_assignment,
    solve_line_contraction_slots,
    solve_minimum_displacement_slots,
    wrap_angle_pi,
)
from std_msgs.msg import Bool, String  # noqa: E402
from unified_healing_swarm import SwarmState, UnifiedHealingSwarmNode  # noqa: E402
from preflight_circular_wave_validator import UnifiedSwarmPreFlightValidator  # noqa: E402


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
        # Default N=4 Gazebo X-axis line spacing is 0.56 m (fits 4:3 X-VFOV & > 0.55 m APF)
        d_def = compute_line_spacing(0.0, d_safe=0.40)
        self.assertAlmostEqual(d_def, 0.56, places=6)
        d = compute_line_spacing(0.56, d_safe=0.40)
        self.assertAlmostEqual(d, 0.56, places=6)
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

        # 10 ft (3.05 m) Gazebo single-camera directional X-VFOV check (4:3, wide_axis='Y'):
        # Also verify normalize_camera_wide_axis handles string aliases and YAML 1.1 coerced bools
        self.assertEqual(normalize_camera_wide_axis('Y_AXIS'), 'Y')
        self.assertEqual(normalize_camera_wide_axis('X_AXIS'), 'X')
        self.assertEqual(normalize_camera_wide_axis('Y'), 'Y')
        self.assertEqual(normalize_camera_wide_axis('X'), 'X')
        self.assertEqual(normalize_camera_wide_axis(True), 'Y')
        self.assertEqual(normalize_camera_wide_axis(False), 'X')

        # d=0.56 m along X (L/2=0.840 m <= usable_x=0.864 m) MUST PASS
        fits_nom, half_nom, max_half_nom = check_line_camera_fov(
            n_active=4,
            line_spacing=0.56,
            ceiling_height=3.05,
            z_base=1.30,
            amplitude=0.25,
            camera_hfov_deg=80.0,
            margin=0.08,
            line_axis_deg=0.0,
            camera_aspect_ratio=4.0 / 3.0,
            camera_wide_axis='Y',
        )
        self.assertTrue(fits_nom)
        self.assertLessEqual(half_nom, max_half_nom)

        # Old d=0.70 m along X (L/2=1.050 m > 0.864 m) MUST FAIL directional X-VFOV check!
        fits_old_x, half_old_x, max_old_x = check_line_camera_fov(
            n_active=4,
            line_spacing=0.70,
            ceiling_height=3.05,
            z_base=1.30,
            amplitude=0.25,
            camera_hfov_deg=80.0,
            margin=0.08,
            line_axis_deg=0.0,
            camera_aspect_ratio=4.0 / 3.0,
            camera_wide_axis='Y',
        )
        self.assertFalse(fits_old_x)
        self.assertGreater(half_old_x, max_old_x)

        # Directional FOV clamping shrinks d=0.70 m safely inside X-VFOV while keeping >= 0.46 m
        d_clamped = compute_fov_clamped_line_spacing(
            n_active=4,
            requested_spacing=0.70,
            d_safe=0.40,
            line_axis_deg=0.0,
            ceiling_height=3.05,
            z_base=1.30,
            amplitude=0.25,
            camera_hfov_deg=80.0,
            camera_aspect_ratio=4.0 / 3.0,
            camera_wide_axis='Y',
            margin_m=0.08,
        )
        self.assertLessEqual(d_clamped, 0.58)
        self.assertGreaterEqual(d_clamped, 0.46)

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


class TestUnifiedSwarmNodeEdgeCases(unittest.TestCase):
    """Deterministic unit tests covering Wave 1 planner hardening features."""

    @classmethod
    def setUpClass(cls) -> None:
        cls._owns_rclpy = False
        if not rclpy.ok():
            rclpy.init(args=[])
            cls._owns_rclpy = True

    @classmethod
    def tearDownClass(cls) -> None:
        if cls._owns_rclpy and rclpy.ok():
            rclpy.shutdown()

    def _make_node(
        self,
        task: str = 'circle_wave',
        wait_for_start_cmd: bool = False,
        localization_source: str = 'sim',
        extra_overrides: Optional[Dict[str, Any]] = None,
    ) -> Tuple[UnifiedHealingSwarmNode, List[float]]:
        clock = [1.0]
        overrides: Dict[str, Any] = {
            'task': task,
            'wait_for_start_cmd': wait_for_start_cmd,
            'localization_source': localization_source,
            'num_drones': 4,
            'radius': 0.80,
            'z_base': 1.30,
            'amplitude': 0.25,
            't_rot': 12.0,
            't_wave': 6.0,
        }
        if extra_overrides:
            overrides.update(extra_overrides)
        node = UnifiedHealingSwarmNode(
            default_task=task,
            node_name=f'test_uhs_{id(clock)}',
            cli_overrides=overrides,
        )
        node.timer.cancel()
        node._now_sec = lambda: clock[0]  # type: ignore[method-assign]
        self.addCleanup(node.destroy_node)
        return node, clock

    @staticmethod
    def _feed_odom(
        node: UnifiedHealingSwarmNode,
        ns: str,
        x: float,
        y: float,
        z: float,
        vx: float = 0.0,
        vy: float = 0.0,
        vz: float = 0.0,
    ) -> None:
        msg = Odometry()
        t = node._now_sec()
        sec = int(t)
        nsec = int((t - sec) * 1e9)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nsec
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(z)
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.linear.z = float(vz)
        node._odom_callback(msg, ns)

    @staticmethod
    def _send_cmd(node: UnifiedHealingSwarmNode, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        node._swarm_command_callback(msg)

    def _boot_to_active_wave(
        self,
        node: UnifiedHealingSwarmNode,
        clock: List[float],
        dt: float = 0.02,
    ) -> None:
        """Feed grounded odom -> airborne ideal tracking through TAKEOFF and ALIGN to WAVE."""
        n = len(node.drone_namespaces)
        if node.is_line_mode:
            offsets = compute_line_slot_offsets(n, node.line_spacing, node.d_safe)
            init_xy = [(offsets[i], 0.0) for i in range(n)]
        else:
            r = 0.80
            init_xy = [
                (
                    r * math.cos((2.0 * math.pi * i) / float(n)),
                    r * math.sin((2.0 * math.pi * i) / float(n)),
                )
                for i in range(n)
            ]

        for idx, ns in enumerate(node.drone_namespaces):
            self._feed_odom(node, ns, init_xy[idx][0], init_xy[idx][1], 0.05)

        if node.wait_for_start_cmd:
            node._control_loop()
            self.assertEqual(node.state, SwarmState.READY_TO_START)
            self._send_cmd(node, {'cmd_id': 'boot-1', 'action': 'START_SWARM'})

        for _ in range(700):  # up to 14 s
            clock[0] = round(clock[0] + dt, 6)
            for idx, ns in enumerate(node.active_drones):
                p = node.last_commanded_poses.get(
                    ns, (init_xy[idx][0], init_xy[idx][1], 0.05)
                )
                v = node.last_commanded_vels.get(ns, (0.0, 0.0, 0.0))
                self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
            node._control_loop()
            if node.state in (SwarmState.CIRCULAR_WAVE, SwarmState.LINE_WAVE):
                # Warm up wave ramp completely (2.0 s)
                for _ in range(110):
                    clock[0] = round(clock[0] + dt, 6)
                    for ns in node.active_drones:
                        p = node.last_commanded_poses[ns]
                        v = node.last_commanded_vels[ns]
                        self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
                    node._control_loop()
                return
        self.fail(f'Failed to reach active wave; stuck in {node.state}')

    # ------------------------------------------------------------------
    # Group 1: Mid-Wave SET_SPEED Smooth Ramp, Clamping & Param Callback
    # ------------------------------------------------------------------
    def test_mid_wave_set_speed_ramp_clamping_and_fd_accuracy(self) -> None:
        node, clock = self._make_node(task='circle_wave')
        self._boot_to_active_wave(node, clock, dt=0.02)
        self.assertEqual(node.state, SwarmState.CIRCULAR_WAVE)

        # Clamping checks via SET_SPEED (accepts BOTH 'speed_scale' and legacy 'scale')
        self._send_cmd(node, {'cmd_id': 's-low', 'action': 'SET_SPEED', 'speed_scale': 0.05})
        self.assertAlmostEqual(node.speed_scale_target, 0.25, places=6)
        self.assertTrue(node.last_cmd_ack is not None and node.last_cmd_ack['ok'])

        self._send_cmd(node, {'cmd_id': 's-alias', 'action': 'SET_SPEED', 'scale': 0.75})
        self.assertAlmostEqual(node.speed_scale_target, 0.75, places=6)
        self.assertTrue(node.last_cmd_ack is not None and node.last_cmd_ack['ok'])

        self._send_cmd(node, {'cmd_id': 's-high', 'action': 'SET_SPEED', 'speed_scale': 4.00})
        self.assertAlmostEqual(node.speed_scale_target, 1.50, places=6)

        # Pre-wave READY_TO_START speed preset ramps cleanly without waiting for active wave
        node_pre, clock_pre = self._make_node(task='line_wave', wait_for_start_cmd=True)
        for idx, ns in enumerate(node_pre.drone_namespaces):
            self._feed_odom(node_pre, ns, (idx - 1.5) * 0.56, 0.0, 0.05)
        node_pre._control_loop()
        self.assertEqual(node_pre.state, SwarmState.READY_TO_START)
        self._send_cmd(node_pre, {'cmd_id': 's-pre', 'action': 'SET_SPEED', 'speed_scale': 0.50})
        self.assertTrue(node_pre.last_cmd_ack is not None and node_pre.last_cmd_ack['ok'])
        for _ in range(35):
            clock_pre[0] = round(clock_pre[0] + 0.02, 6)
            for idx, ns in enumerate(node_pre.active_drones):
                rec = node_pre.fault_monitor.records[ns]
                self._feed_odom(node_pre, ns, rec.x, rec.y, 0.05)
            node_pre._control_loop()
        self.assertAlmostEqual(node_pre.speed_scale_current, 0.50, places=3)

        # Also verify ramp advances while hover_frozen == True during wave
        node.hover_frozen = True
        self._send_cmd(node, {'cmd_id': 's-frozen', 'action': 'SET_SPEED', 'speed_scale': 0.50})
        for _ in range(35):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            node._control_loop()
        self.assertAlmostEqual(node.speed_scale_current, 0.50, places=3)
        node.hover_frozen = False

        # Reset cleanly back to 1.0x
        node._begin_speed_ramp(1.0, 1.0, 1.0)
        for _ in range(40):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            node._control_loop()
        self.assertAlmostEqual(node.speed_scale_current, 1.0, places=6)

        # Parameter callback rejects invalid values & accepts valid update
        bad_res = node._on_parameters_set([Parameter('speed_scale', Parameter.Type.DOUBLE, 0.10)])
        self.assertFalse(bad_res.successful)
        bad_tw = node._on_parameters_set([Parameter('t_wave', Parameter.Type.DOUBLE, 1.0)])
        self.assertFalse(bad_tw.successful)
        good_res = node._on_parameters_set([Parameter('t_wave', Parameter.Type.DOUBLE, 6.0)])
        self.assertTrue(good_res.successful)

        # Verify zero-jump smooth 1.0x -> 0.5x -> 1.25x and central FD < 1e-4 m/s
        dt_fine = 0.002
        self._send_cmd(node, {'cmd_id': 's-1', 'action': 'SET_SPEED', 'speed_scale': 0.50})
        pos_hist: List[Tuple[float, float, float]] = []
        vel_hist: List[Tuple[float, float, float]] = []
        for k in range(700):  # 1.40 s fine sweep through 0.60 s ramp + settle
            if k == 400:
                self._send_cmd(node, {'cmd_id': 's-2', 'action': 'SET_SPEED', 'speed_scale': 1.25})
            clock[0] = round(clock[0] + dt_fine, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                v = node.last_commanded_vels[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
            node._control_loop()
            pos_hist.append(node.last_commanded_poses['X3_1'])
            vel_hist.append(node.last_commanded_vels['X3_1'])

        self.assertAlmostEqual(node.speed_scale_current, 1.25, places=3)
        state_payload = node.build_swarm_state_dict(clock[0])
        self.assertAlmostEqual(state_payload['formation']['speed_scale_current'], 1.25, places=3)
        self.assertAlmostEqual(state_payload['formation']['effective_t_wave'], 4.8, places=2)

        for idx in range(2, len(pos_hist) - 2):
            step_jump = math.sqrt(
                sum((pos_hist[idx][ax] - pos_hist[idx - 1][ax]) ** 2 for ax in range(3))
            )
            self.assertLess(step_jump, 0.01)
            for ax in range(3):
                fd = (pos_hist[idx + 1][ax] - pos_hist[idx - 1][ax]) / (2.0 * dt_fine)
                self.assertLess(abs(vel_hist[idx][ax] - fd), 1e-4)

    # ------------------------------------------------------------------
    # Group 2: KILL_AND_CLEAR Branch A (Floor z Threshold & Persistence)
    # ------------------------------------------------------------------
    def test_kill_and_clear_branch_a_floor_threshold_and_reconfig(self) -> None:
        node_hw, _ = self._make_node(localization_source='pluto')
        self.assertAlmostEqual(node_hw.floor_z_threshold, 0.15, places=6)
        self.assertAlmostEqual(node_hw.floor_vz_threshold, 0.10, places=6)
        self.assertAlmostEqual(node_hw.floor_confirm_sec, 0.30, places=6)

        node, clock = self._make_node(task='circle_wave', localization_source='sim')
        self.assertAlmostEqual(node.floor_z_threshold, 0.12, places=6)
        self.assertAlmostEqual(node.floor_confirm_sec, 0.25, places=6)
        self._boot_to_active_wave(node, clock, dt=0.02)

        self._send_cmd(node, {'cmd_id': 'k-a', 'action': 'KILL_DRONE', 'drone_id': 'X3_2'})
        self.assertEqual(node.state, SwarmState.KILL_AND_CLEAR)
        self.assertNotIn('X3_2', node.confirmed_grounded_drones)

        # Hold X3_2 at z = 0.20 m (> 0.12 m) for 1.0 s -> MUST NOT clear!
        for _ in range(50):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.20, vz=0.0)
            node._control_loop()
            self.assertEqual(node.state, SwarmState.KILL_AND_CLEAR)

        # Drop X3_2 to z = 0.10 m (<= 0.12 m, |vz| <= 0.08 m/s) for 0.30 s -> MUST clear 4 -> 3!
        for _ in range(15):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.10, vz=0.0)
            node._control_loop()

        self.assertIn('X3_2', node.confirmed_grounded_drones)
        self.assertEqual(node.state, SwarmState.LEVEL_Z)
        self.assertEqual(len(node.active_drones), 3)

    # ------------------------------------------------------------------
    # Group 3: KILL_AND_CLEAR Branch B (Tumble Kill + 1.5s Ballistic Wait)
    # ------------------------------------------------------------------
    def test_kill_and_clear_branch_b_tumble_kill_ballistic_wait(self) -> None:
        node, clock = self._make_node(task='circle_wave', localization_source='sim')
        self._boot_to_active_wave(node, clock, dt=0.02)

        self._send_cmd(node, {'cmd_id': 'k-b', 'action': 'KILL_DRONE', 'drone_id': 'X3_3'})
        self.assertEqual(node.state, SwarmState.KILL_AND_CLEAR)

        # 3 downward pre-vanish samples (vz = -1.2 m/s) then odom disappears!
        z_fall = 1.25
        for _ in range(4):
            clock[0] = round(clock[0] + 0.02, 6)
            z_fall -= 0.04
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_3', -0.80, 0.0, z_fall, vz=-1.2)
            node._control_loop()

        # Vanish odom until 1.40 s after kill -> still in KILL_AND_CLEAR waiting ballistic time!
        for _ in range(64):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            node._control_loop()
        self.assertEqual(node.state, SwarmState.KILL_AND_CLEAR)
        self.assertNotIn('X3_3', node.confirmed_grounded_drones)

        # Cross 1.50 s ballistic wait -> MUST confirm grounded & transition to LEVEL_Z (4->3)
        for _ in range(10):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            node._control_loop()
        self.assertIn('X3_3', node.confirmed_grounded_drones)
        self.assertEqual(node.state, SwarmState.LEVEL_Z)
        self.assertEqual(len(node.active_drones), 3)

    # ------------------------------------------------------------------
    # Group 4: KILL_AND_CLEAR Branch C (OBSTACLE_HOLD + CONFIRM_FLOOR_CLEAR)
    # ------------------------------------------------------------------
    def test_kill_and_clear_branch_c_obstacle_hold_and_confirm_clear(self) -> None:
        node, clock = self._make_node(task='circle_wave', localization_source='sim')
        self._boot_to_active_wave(node, clock, dt=0.02)

        # Position surviving X3_1 close in XY during check after OBSTACLE_HOLD
        self._send_cmd(node, {'cmd_id': 'k-c', 'action': 'KILL_DRONE', 'drone_id': 'X3_2'})
        self.assertEqual(node.state, SwarmState.KILL_AND_CLEAR)

        # X3_2 ignores kill and keeps fresh odom hovering at z = 1.30 m past 2.00 s
        for _ in range(105):  # 2.10 s
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 1.30, vz=0.0)
            node._control_loop()

        self.assertEqual(node.state, SwarmState.OBSTACLE_HOLD)
        self.assertIn('X3_2', node.obstacle_hold_drones)
        self.assertNotIn('X3_2', node.confirmed_grounded_drones)
        self.assertAlmostEqual(node.current_radius, 0.80, places=2)  # ring NEVER shrunk

        # Check X3_2 remains inside 2D XY proximity check while in OBSTACLE_HOLD
        self._feed_odom(node, 'X3_1', 0.0, 0.80, 1.50, vz=0.0)
        min_xy, pa, pb = node._min_airborne_separation_xy()
        self.assertLess(min_xy, 0.10)
        self.assertEqual({pa, pb}, {'X3_1', 'X3_2'})

        # Operator sends CONFIRM_FLOOR_CLEAR -> clears OBSTACLE_HOLD and enters LEVEL_Z!
        self._send_cmd(
            node,
            {
                'cmd_id': 'clr-1',
                'action': 'CONFIRM_FLOOR_CLEAR',
                'drone_id': 'X3_2',
                'reason': 'visual_confirm',
            },
        )
        self.assertEqual(node.obstacle_hold_drones, [])
        self.assertIn('X3_2', node.confirmed_grounded_drones)
        self.assertEqual(node.state, SwarmState.LEVEL_Z)

    # ------------------------------------------------------------------
    # Group 5: SINGLE_LAND_HOLD (Circle Wave + Line Wave)
    # ------------------------------------------------------------------
    def test_single_land_hold_circle_and_line_wave(self) -> None:
        for mode in ('circle_wave', 'line_wave'):
            node, clock = self._make_node(task=mode, localization_source='sim')
            self._boot_to_active_wave(node, clock, dt=0.02)
            target = 'X3_2'
            survivors = [ns for ns in node.active_drones if ns != target]

            self._send_cmd(
                node,
                {
                    'cmd_id': f'land-{mode}',
                    'action': 'LAND_DRONE',
                    'drone_id': target,
                    'reason': 'operator_land',
                },
            )
            self.assertEqual(node.state, SwarmState.SINGLE_LAND_HOLD)
            self.assertEqual(node.landing_drone, target)

            # Complete ~0.70 s brake phase
            for _ in range(40):
                clock[0] = round(clock[0] + 0.02, 6)
                for ns in node.active_drones:
                    p = node.last_commanded_poses[ns]
                    v = node.last_commanded_vels[ns]
                    self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
                node._control_loop()

            self.assertEqual(node.state, SwarmState.SINGLE_LAND_HOLD)
            frozen_poses = {ns: node.last_commanded_poses[ns] for ns in survivors}

            # Step solo descent until target reaches touchdown z <= 0.12 m and confirms floor
            landed_ok = False
            for _ in range(350):  # up to 7.0 s
                clock[0] = round(clock[0] + 0.02, 6)
                for ns in survivors:
                    p = node.last_commanded_poses[ns]
                    # Verify survivors stay strictly frozen in (X,Y,Z) while descending
                    for ax in range(3):
                        self.assertAlmostEqual(p[ax], frozen_poses[ns][ax], places=6)
                    self.assertEqual(node.last_commanded_vels[ns], (0.0, 0.0, 0.0))
                    self._feed_odom(node, ns, p[0], p[1], p[2])
                tp = node.last_commanded_poses[target]
                tv = node.last_commanded_vels[target]
                self._feed_odom(node, target, tp[0], tp[1], tp[2], tv[0], tv[1], tv[2])
                node._control_loop()
                if node.state == SwarmState.LEVEL_Z:
                    landed_ok = True
                    break

            self.assertTrue(landed_ok, f'{mode} single land did not transition to LEVEL_Z')
            self.assertIn(target, node.landed_drones)
            self.assertIn(target, node.confirmed_grounded_drones)
            self.assertIsNone(node.landing_drone)

            # Advance through LEVEL_Z -> RECONFIG_XY -> N-1 active wave
            reached_wave = False
            for _ in range(350):
                clock[0] = round(clock[0] + 0.02, 6)
                for ns in node.active_drones:
                    p = node.last_commanded_poses[ns]
                    v = node.last_commanded_vels[ns]
                    self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
                node._control_loop()
                if node.state in (SwarmState.CIRCULAR_WAVE, SwarmState.LINE_WAVE):
                    reached_wave = True
                    break
            self.assertTrue(reached_wave)
            self.assertEqual(len(node.active_drones), 3)

    # ------------------------------------------------------------------
    # Group 6: READY_TO_START Gate & Missing-Odom Rejection
    # ------------------------------------------------------------------
    def test_ready_to_start_gate_and_missing_odom_rejection(self) -> None:
        node, clock = self._make_node(task='circle_wave', wait_for_start_cmd=True)
        # Only feed 2 of 4 odoms
        self._feed_odom(node, 'X3_1', 0.80, 0.0, 0.05)
        self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.05)
        node._control_loop()
        self.assertEqual(node.state, SwarmState.WAITING_ODOM)
        self.assertEqual(node.missing_odom_drones, ['X3_3', 'X3_4'])

        # Rejects START_SWARM during WAITING_ODOM with missing drone list
        self._send_cmd(node, {'cmd_id': 'st-1', 'action': 'START_SWARM'})
        self.assertEqual(node.state, SwarmState.WAITING_ODOM)
        assert node.last_cmd_ack is not None
        self.assertFalse(node.last_cmd_ack['ok'])
        self.assertIn('X3_3', node.last_cmd_ack['message'])
        self.assertEqual(node.last_commanded_poses, {})

        # Supply remaining 2 odoms -> transitions to READY_TO_START and stays grounded!
        self._feed_odom(node, 'X3_3', -0.80, 0.0, 0.05)
        self._feed_odom(node, 'X3_4', 0.0, -0.80, 0.05)
        node._control_loop()
        self.assertEqual(node.state, SwarmState.READY_TO_START)
        for _ in range(20):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                rec = node.fault_monitor.records[ns]
                self._feed_odom(node, ns, rec.x, rec.y, 0.05)
            node._control_loop()
            self.assertEqual(node.state, SwarmState.READY_TO_START)

        # START_SWARM cleanly enters TAKEOFF
        self._send_cmd(node, {'cmd_id': 'st-2', 'action': 'START_SWARM'})
        self.assertEqual(node.state, SwarmState.TAKEOFF)
        assert node.last_cmd_ack is not None
        self.assertTrue(node.last_cmd_ack['ok'])

    # ------------------------------------------------------------------
    # Group 7: Circular-Only 2D XY Guard (3-Tick Debounce) vs Line 3D
    # ------------------------------------------------------------------
    def test_circular_2d_xy_debounce_vs_line_3d_euclidean(self) -> None:
        # Circular Wave: identical (x, y) with delta_z = 0.60 m -> d_xy=0.0, d_3d=0.60
        node_c, clock_c = self._make_node(task='circle_wave')
        self._boot_to_active_wave(node_c, clock_c, dt=0.02)

        p1 = node_c.last_commanded_poses['X3_1']
        for tick in range(1, 5):
            clock_c[0] = round(clock_c[0] + 0.02, 6)
            for ns in node_c.active_drones:
                if ns == 'X3_2':
                    # Same XY as X3_1, separated vertically by 0.60 m (zero tracking fault by moving target off or setting odom)
                    self._feed_odom(node_c, ns, p1[0], p1[1], p1[2] + 0.60)
                else:
                    p = node_c.last_commanded_poses[ns]
                    self._feed_odom(node_c, ns, p[0], p[1], p[2])
            node_c.fault_monitor.update_target_pose('X3_2', p1[0], p1[1], p1[2] + 0.60)
            node_c._control_loop()
            if tick < 3:
                self.assertFalse(node_c._collision_frozen, f'Must debounce ticks 1-2 (tick={tick})')
            else:
                self.assertTrue(node_c._collision_frozen, 'MUST trigger 2D XY freeze at tick 3 (60 ms)')

        # Validator 2D XY check catches XY violation (d_xy=1.131m < 1.20m) even when
        # vertical amplitude (A=0.50m) makes 3D distance 1.334m > 1.20m.
        import tempfile
        val = UnifiedSwarmPreFlightValidator(
            num_drones=4, radius=0.80, amplitude=0.50, d_safe=0.40, d_safe_xy=1.20
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            with self.assertRaises(AssertionError) as ctx:
                val.run_checks(Path(tmpdir) / 'val.png', task_filter='circle_wave')
            self.assertIn('2D XY separation violation', str(ctx.exception))

        # Nominal N=4 Circular + Line Wave validator passes cleanly
        val_ok = UnifiedSwarmPreFlightValidator(num_drones=4, d_safe=0.40, d_safe_xy=0.40)
        with tempfile.TemporaryDirectory() as tmpdir:
            self.assertTrue(val_ok.run_checks(Path(tmpdir) / 'ok.png', task_filter='both'))

        # Line Wave: delta_xy = 0.30 m, delta_z = 0.50 m -> d_3d = 0.583 m >= 0.40 m -> MUST NOT freeze!
        node_l, clock_l = self._make_node(task='line_wave')
        self.assertAlmostEqual(node_l.line_axis_deg, 0.0, places=6)
        self.assertAlmostEqual(node_l.line_spacing, 0.56, places=6)
        node_clamp, _ = self._make_node(task='line_wave', extra_overrides={'line_spacing': 0.70})
        self.assertAlmostEqual(node_clamp.line_axis_deg, 0.0, places=6)
        self.assertLessEqual(node_clamp.line_spacing, 0.58)
        self.assertGreaterEqual(node_clamp.line_spacing, 0.46)
        self._boot_to_active_wave(node_l, clock_l, dt=0.02)
        pa = node_l.last_commanded_poses['X3_1']
        for _ in range(5):
            clock_l[0] = round(clock_l[0] + 0.02, 6)
            for ns in node_l.active_drones:
                if ns == 'X3_2':
                    self._feed_odom(node_l, ns, pa[0] + 0.30, pa[1], pa[2] + 0.50)
                    node_l.fault_monitor.update_target_pose(ns, pa[0] + 0.30, pa[1], pa[2] + 0.50)
                else:
                    p = node_l.last_commanded_poses[ns]
                    self._feed_odom(node_l, ns, p[0], p[1], p[2])
            node_l._control_loop()
            self.assertFalse(node_l._collision_frozen)

    # ------------------------------------------------------------------
    # Group 8: Grounded Pillar Off-Switch
    # ------------------------------------------------------------------
    def test_confirmed_grounded_pillar_off_switch(self) -> None:
        node, clock = self._make_node(task='circle_wave')
        self._boot_to_active_wave(node, clock, dt=0.02)

        # Evict X3_2 and confirm Branch A grounded at (0.0, 0.80, 0.08)
        self._send_cmd(node, {'cmd_id': 'k-off', 'action': 'KILL_DRONE', 'drone_id': 'X3_2'})
        for _ in range(40):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.08, vz=0.0)
            node._control_loop()
        self.assertIn('X3_2', node.confirmed_grounded_drones)

        # Finish LEVEL_Z -> RECONFIG_XY -> 3-drone CIRCULAR_WAVE
        for _ in range(300):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                p = node.last_commanded_poses[ns]
                v = node.last_commanded_vels[ns]
                self._feed_odom(node, ns, p[0], p[1], p[2], v[0], v[1], v[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.08, vz=0.0)
            node._control_loop()
            if node.state == SwarmState.CIRCULAR_WAVE:
                break
        self.assertEqual(node.state, SwarmState.CIRCULAR_WAVE)

        # Fly X3_1 directly overhead at (x_dead=0.0, y_dead=0.80, 1.30) -> MUST NOT freeze swarm!
        for _ in range(6):
            clock[0] = round(clock[0] + 0.02, 6)
            for ns in node.active_drones:
                if ns == 'X3_1':
                    self._feed_odom(node, ns, 0.0, 0.80, 1.30)
                    node.fault_monitor.update_target_pose(ns, 0.0, 0.80, 1.30)
                else:
                    p = node.last_commanded_poses[ns]
                    self._feed_odom(node, ns, p[0], p[1], p[2])
            self._feed_odom(node, 'X3_2', 0.0, 0.80, 0.08, vz=0.0)
            node._control_loop()
            self.assertFalse(node._collision_frozen)


if __name__ == '__main__':
    unittest.main()
