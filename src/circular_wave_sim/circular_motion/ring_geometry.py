#!/usr/bin/env python3
"""Pure-Python ring & line geometry, non-crossing slot assignment, and kinematics.

Strictly ROS-independent (zero rclpy imports) and Python 3.10 syntax-compatible
so every geometric, contraction, safe-landing, and analytical feedforward invariant
across BOTH Task 1 (Line Wave) and Task 2 (Circular Wave) can be unit-tested offline.
"""

import itertools
import math
from typing import Any, Dict, List, Optional, Tuple


DEFAULT_FOUR_DRONE_LINE_SPACING = 0.56


def compute_target_radius(
    n_active: int,
    d_safe: float = 0.40,
    requested_radius: float = 0.0,
    n_initial: int = 4,
) -> float:
    """Compute collision-safe ring radius R(N_active) for initial or shrunk rings.

    Scaling schedule:
      - N == 4: 0.80 m (90.0 deg spacing, 1.131 m adjacent chord)
      - N == 3: 0.65 m (120.0 deg spacing, 1.126 m adjacent chord)
      - N == 2: 0.50 m (180.0 deg spacing, 1.000 m adjacent chord)
      - N == 1: 0.00 m (centroid hover at permanent (x_c, y_c, z_base))
      - N >= 5: max(0.80, N*(d_safe + 0.05)/(2*pi), (1.15*d_safe)/(2*sin(pi/N)))

    On initial formation (n_active == n_initial), positive requested_radius is
    respected while clamping N >= 2 strictly above collision-safe chord clearance
    (2 * R * sin(pi / N) >= 1.15 * d_safe). On shrink (n_active < n_initial),
    scales down cleanly using the schedule above.
    """
    if n_active <= 1:
        return 0.0

    safe_d = max(0.05, float(d_safe))
    sin_half = math.sin(math.pi / float(n_active))
    min_chord_r = (safe_d * 1.15) / max(1e-9, 2.0 * sin_half)
    min_arc_r = (float(n_active) * (safe_d + 0.05)) / (2.0 * math.pi)

    if n_active == 2:
        table_r = 0.50
    elif n_active == 3:
        table_r = 0.65
    elif n_active == 4:
        table_r = 0.80
    else:
        table_r = max(0.80, min_arc_r, min_chord_r)

    if n_active == n_initial and float(requested_radius) > 0.0:
        if n_active >= 5:
            return max(float(requested_radius), min_arc_r, min_chord_r)
        return max(float(requested_radius), min_chord_r)

    return max(table_r, min_chord_r)


def compute_max_camera_fov_radius(
    ceiling_height: float = 3.05,
    z_base: float = 1.30,
    amplitude: float = 0.25,
    camera_hfov_deg: float = 70.0,
    margin: float = 0.20,
) -> float:
    """Compute max orbit radius inside a single overhead camera frustum at wave crest."""
    z_crest = float(z_base) + abs(float(amplitude))
    vertical_clearance = float(ceiling_height) - z_crest
    hfov = float(camera_hfov_deg)
    if vertical_clearance <= 0.0 or hfov <= 0.0 or hfov >= 179.0:
        return 0.0
    half_fov_rad = math.radians(hfov * 0.5)
    raw_radius = vertical_clearance * math.tan(half_fov_rad)
    return max(0.0, raw_radius - max(0.0, float(margin)))


def wrap_angle_pi(delta: float) -> float:
    """Wrap angular difference strictly into (-pi, pi] without branch-cut jumps."""
    wrapped = math.atan2(math.sin(float(delta)), math.cos(float(delta)))
    if wrapped <= -math.pi + 1e-15:
        return math.pi
    return wrapped


def _is_strictly_non_crossing(
    mod_angles: List[float], deltas: List[float]
) -> bool:
    """Verify affine angular interpolation preserves strict cyclic CCW order."""
    n = len(mod_angles)
    if n <= 1:
        return True
    two_pi = 2.0 * math.pi
    moved = [mod_angles[k] + deltas[k] for k in range(n)]
    for k in range(n - 1):
        if moved[k + 1] - moved[k] <= 1e-7:
            return False
    if (moved[0] + two_pi) - moved[-1] <= 1e-7:
        return False
    return True


def solve_minimum_displacement_slots(
    current_angles: Dict[str, float],
) -> Tuple[List[str], Dict[str, float], Dict[str, float]]:
    """Assign surviving drones to equidistant CCW ring slots with zero path crossings.

    Returns:
      (ccw_ordered_ids, target_slot_angles, wave_phase_offsets)

    Invariants for N_new >= 2:
      1. Surviving drones are sorted in strict CCW cyclic order by psi[ns] mod (2*pi).
      2. Optimal global anchor theta_anchor is computed via the circular mean
         atan2(sum(sin(r_k)), sum(cos(r_k))) where r_k = psi_k - k * (2*pi/N_new).
      3. Unwrapped target slot angles psi_target[ns] = psi[ns] +
         wrap_angle_pi(theta_anchor + k*(2*pi/N_new) - psi[ns]) never cross.
      4. Sequential CCW wave phase lags are phi[ns] = -k * (2*pi/N_new).
    """
    n_new = len(current_angles)
    if n_new == 0:
        return [], {}, {}

    if n_new == 1:
        only_id = next(iter(current_angles.keys()))
        psi_val = float(current_angles[only_id])
        return [only_id], {only_id: psi_val}, {only_id: 0.0}

    two_pi = 2.0 * math.pi
    canonical_items: List[Tuple[float, str, float]] = []
    for ns, raw_psi in current_angles.items():
        psi_f = float(raw_psi)
        psi_mod = psi_f % two_pi
        if psi_mod >= two_pi - 1e-12:
            psi_mod = 0.0
        canonical_items.append((psi_mod, ns, psi_f))

    canonical_items.sort(key=lambda item: (item[0], item[1]))
    ccw_ids = [item[1] for item in canonical_items]
    mod_angles = [item[0] for item in canonical_items]
    raw_angles = [item[2] for item in canonical_items]

    step = two_pi / float(n_new)
    residuals = [raw_angles[k] - float(k) * step for k in range(n_new)]
    sin_sum = sum(math.sin(r) for r in residuals)
    cos_sum = sum(math.cos(r) for r in residuals)

    use_fallback = math.hypot(sin_sum, cos_sum) < 1e-9
    deltas: List[float] = []
    if not use_fallback:
        theta_anchor = math.atan2(sin_sum, cos_sum)
        deltas = [
            wrap_angle_pi(theta_anchor + float(k) * step - raw_angles[k])
            for k in range(n_new)
        ]
        if not _is_strictly_non_crossing(mod_angles, deltas):
            use_fallback = True

    if use_fallback:
        # Universal-cover fallback for degenerate identical-angle clusters:
        # guaranteed strictly non-crossing for all s in (0, 1].
        best_cost = float('inf')
        best_shift = 0
        best_deltas: List[float] = [0.0] * n_new
        for shift in range(n_new):
            lifted = [
                mod_angles[(shift + j) % n_new]
                + (two_pi if (shift + j) >= n_new else 0.0)
                for j in range(n_new)
            ]
            anchor = sum(lifted[j] - float(j) * step for j in range(n_new)) / float(
                n_new
            )
            cand_deltas = [0.0] * n_new
            cost = 0.0
            for j in range(n_new):
                orig_idx = (shift + j) % n_new
                d = (anchor + float(j) * step) - lifted[j]
                cand_deltas[orig_idx] = d
                cost += d * d
            if cost < best_cost:
                best_cost = cost
                best_shift = shift
                best_deltas = cand_deltas

        if best_shift != 0:
            ccw_ids = [
                ccw_ids[(best_shift + j) % n_new] for j in range(n_new)
            ]
            raw_angles = [
                raw_angles[(best_shift + j) % n_new] for j in range(n_new)
            ]
            deltas = [
                best_deltas[(best_shift + j) % n_new] for j in range(n_new)
            ]
        else:
            deltas = best_deltas

    target_slot_angles: Dict[str, float] = {}
    wave_phase_offsets: Dict[str, float] = {}
    for k, ns in enumerate(ccw_ids):
        target_slot_angles[ns] = raw_angles[k] + deltas[k]
        wave_phase_offsets[ns] = -float(k) * step

    return ccw_ids, target_slot_angles, wave_phase_offsets


def compute_polar_start(
    x: float,
    y: float,
    cx: float,
    cy: float,
    fallback_psi: float,
    near_origin_thresh: float = 0.05,
) -> Tuple[float, float]:
    """Compute per-drone polar coordinates (r_start, psi_start) around (cx, cy).

    If r_start < near_origin_thresh (0.05 m), returns fallback_psi (typically
    psi_target) so a drone near the centroid glides radially outward without
    spinning through an ill-conditioned atan2 angle.
    """
    dx = float(x) - float(cx)
    dy = float(y) - float(cy)
    r_start = math.hypot(dx, dy)
    if r_start < float(near_origin_thresh):
        return r_start, float(fallback_psi)
    raw_theta = math.atan2(dy, dx)
    # Unwrap near fallback_psi so representation stays on the same 2*pi sheet
    psi_start = float(fallback_psi) + wrap_angle_pi(
        raw_theta - float(fallback_psi)
    )
    return r_start, psi_start


def quintic_profile(tau: float, duration: float) -> Tuple[float, float]:
    """Minimum-jerk 5th-order polynomial profile with zero endpoint vel/acc.

    Args:
      tau: Normalized progress in [0, 1] (clamped internally).
      duration: Total segment duration T in seconds (> 0).

    Returns:
      (s, ds_dt) where s in [0, 1] and ds_dt = ds/d(t).
    """
    dur = max(1e-6, float(duration))
    u = max(0.0, min(1.0, float(tau)))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    if float(tau) <= 0.0 or float(tau) >= 1.0:
        ds_dt = 0.0
    else:
        ds_dt = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / dur
    return s, ds_dt


def hermite_eval(
    p0: float,
    v0: float,
    p1: float,
    v1: float,
    tau: float,
    duration: float,
) -> Tuple[float, float]:
    """Velocity-continuous cubic Hermite spline for C1 mid-motion re-seeding.

    Args:
      p0, v0: Initial position and velocity at tau = 0.
      p1, v1: Target position and velocity at tau = 1.
      tau: Normalized progress t / duration (clamped to [0, 1]).
      duration: Total segment duration T in seconds (> 0).

    Returns:
      (pos, vel) guaranteeing exact C1 continuity (pos(0)=p0, vel(0)=v0,
      pos(1)=p1, vel(1)=v1).
    """
    dur = max(1e-6, float(duration))
    if float(tau) <= 0.0:
        return float(p0), float(v0)
    if float(tau) >= 1.0:
        return float(p1), float(v1)

    u = float(tau)
    u2 = u * u
    u3 = u2 * u

    h00 = 2.0 * u3 - 3.0 * u2 + 1.0
    h10 = u3 - 2.0 * u2 + u
    h01 = -2.0 * u3 + 3.0 * u2
    h11 = u3 - u2

    m0 = dur * float(v0)
    m1 = dur * float(v1)
    pos = h00 * float(p0) + h10 * m0 + h01 * float(p1) + h11 * m1

    dh00 = 6.0 * u2 - 6.0 * u
    dh10 = 3.0 * u2 - 4.0 * u + 1.0
    dh01 = -6.0 * u2 + 6.0 * u
    dh11 = 3.0 * u2 - 2.0 * u
    vel = (dh00 * float(p0) + dh10 * m0 + dh01 * float(p1) + dh11 * m1) / dur
    return pos, vel


def eval_polar_pose_vel(
    cx: float,
    cy: float,
    z_val: float,
    vz_val: float,
    r: float,
    dr_dt: float,
    theta: float,
    dtheta_dt: float,
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Exact analytical Cartesian pose and feedforward velocity from polar motion."""
    cos_t = math.cos(float(theta))
    sin_t = math.sin(float(theta))
    rf = float(r)
    dr = float(dr_dt)
    dth = float(dtheta_dt)

    x = float(cx) + rf * cos_t
    y = float(cy) + rf * sin_t
    z = float(z_val)

    vx = dr * cos_t - rf * dth * sin_t
    vy = dr * sin_t + rf * dth * cos_t
    vz = float(vz_val)
    return (x, y, z), (vx, vy, vz)


def eval_wave_z_vz(
    z_base: float,
    amplitude: float,
    wave_phase: float,
    phi_k: float,
    alpha: float,
    dalpha_dt: float,
    eff_omega_wave: float,
) -> Tuple[float, float]:
    """Exact vertical wave position and product-rule feedforward velocity."""
    arg = float(wave_phase) + float(phi_k)
    sin_arg = math.sin(arg)
    cos_arg = math.cos(arg)
    amp = float(amplitude)
    alp = float(alpha)

    z = float(z_base) + alp * amp * sin_arg
    vz = (
        float(dalpha_dt) * amp * sin_arg
        + alp * amp * float(eff_omega_wave) * cos_arg
    )
    return z, vz


def cartesian_vel_to_polar_rates(
    r: float,
    psi: float,
    vx: float,
    vy: float,
    near_origin_thresh: float = 0.05,
) -> Tuple[float, float]:
    """Invert polar velocity kinematics at (r, psi) to obtain (dr_dt, dpsi_dt)."""
    cos_p = math.cos(float(psi))
    sin_p = math.sin(float(psi))
    vxf = float(vx)
    vyf = float(vy)
    dr_dt = vxf * cos_p + vyf * sin_p
    if float(r) < float(near_origin_thresh):
        return dr_dt, 0.0
    dpsi_dt = (-vxf * sin_p + vyf * cos_p) / float(r)
    return dr_dt, dpsi_dt


class LevelZSpline:
    """1D vertical alignment spline supporting quintic start and C1 Hermite re-seed."""

    def __init__(
        self,
        fixed_x: float,
        fixed_y: float,
        z0: float,
        vz0: float,
        z_target: float,
        duration: float,
    ) -> None:
        self.fixed_x = float(fixed_x)
        self.fixed_y = float(fixed_y)
        self.z0 = float(z0)
        self.vz0 = float(vz0)
        self.z_target = float(z_target)
        self.duration = max(1e-3, float(duration))
        self.use_hermite = abs(self.vz0) > 1e-4

    def evaluate(
        self, elapsed: float
    ) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        tau = max(0.0, min(1.0, float(elapsed) / self.duration))
        if self.use_hermite:
            z_val, vz_val = hermite_eval(
                self.z0, self.vz0, self.z_target, 0.0, tau, self.duration
            )
        else:
            s, ds_dt = quintic_profile(tau, self.duration)
            dz = self.z_target - self.z0
            z_val = self.z0 + dz * s
            vz_val = dz * ds_dt
        return (self.fixed_x, self.fixed_y, z_val), (0.0, 0.0, vz_val)


class PolarReconfigSpline:
    """Flat-plane polar ring spline supporting quintic start and C1 Hermite re-seed."""

    def __init__(
        self,
        cx: float,
        cy: float,
        z_base: float,
        x0: float,
        y0: float,
        vx0: float,
        vy0: float,
        r_target: float,
        psi_target: float,
        duration: float,
        near_origin_thresh: float = 0.05,
    ) -> None:
        self.cx = float(cx)
        self.cy = float(cy)
        self.z_base = float(z_base)
        self.x0 = float(x0)
        self.y0 = float(y0)
        self.vx0 = float(vx0)
        self.vy0 = float(vy0)
        self.r_target = max(0.0, float(r_target))
        self.psi_target = float(psi_target)
        self.duration = max(1e-3, float(duration))

        self.r0, self.psi0 = compute_polar_start(
            self.x0,
            self.y0,
            self.cx,
            self.cy,
            fallback_psi=self.psi_target,
            near_origin_thresh=near_origin_thresh,
        )
        # Enforce branch-cut wrapped shortest angular delta
        self.psi_end = self.psi0 + wrap_angle_pi(self.psi_target - self.psi0)

        speed0 = math.hypot(self.vx0, self.vy0)
        self.use_hermite = speed0 > 1e-4
        self.use_cartesian_near_origin = (
            self.use_hermite and self.r0 < float(near_origin_thresh)
        )
        self.dr0, self.dpsi0 = cartesian_vel_to_polar_rates(
            self.r0,
            self.psi0,
            self.vx0,
            self.vy0,
            near_origin_thresh=near_origin_thresh,
        )

    def evaluate(
        self, elapsed: float
    ) -> Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        float,
        float,
    ]:
        """Return (pos_xyz, vel_xyz, r_now, psi_now) at spline time elapsed."""
        tau = max(0.0, min(1.0, float(elapsed) / self.duration))
        if self.use_cartesian_near_origin:
            x_end = self.cx + self.r_target * math.cos(self.psi_end)
            y_end = self.cy + self.r_target * math.sin(self.psi_end)
            x_val, vx_val = hermite_eval(
                self.x0, self.vx0, x_end, 0.0, tau, self.duration
            )
            y_val, vy_val = hermite_eval(
                self.y0, self.vy0, y_end, 0.0, tau, self.duration
            )
            r_now, psi_now = compute_polar_start(
                x_val, y_val, self.cx, self.cy, fallback_psi=self.psi_end
            )
            return (
                (x_val, y_val, self.z_base),
                (vx_val, vy_val, 0.0),
                r_now,
                psi_now,
            )

        if self.use_hermite:
            r_now, dr_dt = hermite_eval(
                self.r0, self.dr0, self.r_target, 0.0, tau, self.duration
            )
            psi_now, dpsi_dt = hermite_eval(
                self.psi0, self.dpsi0, self.psi_end, 0.0, tau, self.duration
            )
        else:
            s, ds_dt = quintic_profile(tau, self.duration)
            dr = self.r_target - self.r0
            dpsi = self.psi_end - self.psi0
            r_now = self.r0 + dr * s
            dr_dt = dr * ds_dt
            psi_now = self.psi0 + dpsi * s
            dpsi_dt = dpsi * ds_dt

        pos, vel = eval_polar_pose_vel(
            self.cx,
            self.cy,
            self.z_base,
            0.0,
            r_now,
            dr_dt,
            psi_now,
            dpsi_dt,
        )
        return pos, vel, r_now, psi_now


def compute_safe_land_duration(
    z0: float,
    z_touchdown: float = 0.05,
    mean_descent_speed: float = 0.30,
    max_peak_speed: float = 0.32,
    min_duration: float = 2.5,
) -> float:
    """Compute gentle landing duration guaranteeing T >= max(2.5, z0/0.30) and peak |vz| <= 0.35 m/s."""
    z0_f = max(0.0, float(z0))
    dz = max(0.0, z0_f - float(z_touchdown))
    t_mean = z0_f / max(0.05, float(mean_descent_speed))
    # Peak velocity of minimum-jerk quintic s(tau) is (15/8) * dz / T = 1.875 * dz / T
    t_peak = (1.875 * dz) / max(0.05, float(max_peak_speed))
    return max(float(min_duration), t_mean, t_peak)


def eval_safe_land_z_vz(
    z0: float,
    z_touchdown: float,
    elapsed: float,
    duration: float,
    vz0: float = 0.0,
    max_peak_speed: float = 0.32,
) -> Tuple[float, float]:
    """Evaluate monotonic velocity-limited vertical landing pose and feedforward velocity."""
    z0_f = float(z0)
    zt_f = float(z_touchdown)
    if z0_f <= zt_f:
        return z0_f, 0.0
    dur = max(1e-3, float(duration))
    tau = max(0.0, min(1.0, float(elapsed) / dur))
    if tau >= 1.0:
        return zt_f, 0.0
    dz_mag = z0_f - zt_f
    # Preserve existing downward velocity seamlessly (clamped so Hermite stays strictly monotonic <= 0)
    vz0_eff = max(-2.5 * dz_mag / dur, -float(max_peak_speed), min(0.0, float(vz0)))
    if abs(vz0_eff) > 1e-4:
        z_val, vz_val = hermite_eval(z0_f, vz0_eff, zt_f, 0.0, tau, dur)
        return z_val, min(0.0, vz_val)
    s, ds_dt = quintic_profile(tau, dur)
    dz = zt_f - z0_f
    return z0_f + dz * s, dz * ds_dt


# ======================================================================
# Task 1 — Line Wave Geometry, Collision-Free Slot Assignment & Splines
# ======================================================================


def normalize_camera_wide_axis(value: Any = 'Y') -> str:
    """Normalize camera horizontal (HFOV) world axis selector ('X' or 'Y').

    Handles YAML 1.1 bool coercion in ROS 2 Jazzy (e.g. unquoted ``Y`` -> ``True``
    and ``N`` -> ``False``) as well as explicit ``'Y_AXIS'`` / ``'X_AXIS'`` strings.
    """
    if isinstance(value, bool):
        return 'Y' if value else 'X'
    axis = str(value if value is not None else '').strip().upper()
    if axis in ('Y', 'Y_AXIS', 'YES', 'TRUE'):
        return 'Y'
    if axis in ('X', 'X_AXIS', 'NO', 'FALSE'):
        return 'X'
    return 'Y'


def compute_camera_fov_half_spans(
    ceiling_height: float = 3.05,
    z_eval: float = 1.55,
    camera_hfov_deg: float = 80.0,
    camera_aspect_ratio: float = 4.0 / 3.0,
    camera_wide_axis: str = 'Y',
    dual_camera_offset_x: float = 0.0,
    margin_m: float = 0.08,
) -> Tuple[float, float]:
    """Compute usable rectangular (half_x, half_y) FOV bounds at height z_eval.

    In Gazebo's overhead camera (pitch=+90 deg, yaw=0), image width (HFOV) maps to
    World Y and image height (VFOV = atan(tan(HFOV/2)/AR)*2) maps to World X, so
    camera_wide_axis='Y' assigns HFOV to Y and VFOV to X. Dual-camera X offset is
    added to half_x when non-zero.
    """
    clearance = max(0.0, float(ceiling_height) - float(z_eval))
    hfov = float(camera_hfov_deg)
    if clearance <= 0.0 or hfov <= 0.0 or hfov >= 179.0:
        return 0.0, 0.0

    aspect = max(0.5, float(camera_aspect_ratio))
    tan_h = math.tan(math.radians(hfov * 0.5))
    tan_v = tan_h / aspect
    wide = normalize_camera_wide_axis(camera_wide_axis)
    dual_x = abs(float(dual_camera_offset_x))

    if wide == 'X':
        raw_x = clearance * tan_h + dual_x
        raw_y = clearance * tan_v
    else:
        raw_x = clearance * tan_v + dual_x
        raw_y = clearance * tan_h

    margin = max(0.0, float(margin_m))
    return max(0.0, raw_x - margin), max(0.0, raw_y - margin)


def compute_line_spacing(
    requested_spacing: float = DEFAULT_FOUR_DRONE_LINE_SPACING,
    d_safe: float = 0.40,
    *,
    n_active: Optional[int] = None,
    line_axis_deg: float = 0.0,
    ceiling_height: float = 3.05,
    z_base: float = 1.30,
    amplitude: float = 0.25,
    camera_hfov_deg: float = 80.0,
    camera_aspect_ratio: float = 4.0 / 3.0,
    camera_wide_axis: str = 'Y',
    dual_camera_offset_x: float = 0.0,
    margin_m: float = 0.08,
) -> float:
    """Compute safe adjacent inter-drone spacing d for Task 1 Line Wave.

    Defaults to 0.56 m (along World X with Gazebo 4:3 64.37 deg VFOV at z=1.55 m:
    L(4) = 3*0.56 = 1.68 m -> +/-0.84 m fits cleanly inside +/-0.943 m with
    ArUco tag margin and exceeds x3_swarm_gazebo_controller repulsion_radius=0.55 m)
    and clamps >= max(0.46, 1.15*d_safe). When n_active is supplied, also clamps
    downward within the directional crest FOV cap while preserving min_safe.
    """
    wide = normalize_camera_wide_axis(camera_wide_axis)
    min_safe = max(0.46, 1.15 * max(0.05, float(d_safe)))
    req = float(requested_spacing)
    if req <= 0.0:
        req = DEFAULT_FOUR_DRONE_LINE_SPACING
    base = max(min_safe, req)
    if n_active is None:
        return base
    return compute_fov_clamped_line_spacing(
        n_active=int(n_active),
        requested_spacing=base,
        d_safe=d_safe,
        line_axis_deg=line_axis_deg,
        ceiling_height=ceiling_height,
        z_base=z_base,
        amplitude=amplitude,
        camera_hfov_deg=camera_hfov_deg,
        camera_aspect_ratio=camera_aspect_ratio,
        camera_wide_axis=wide,
        dual_camera_offset_x=dual_camera_offset_x,
        margin_m=margin_m,
    )


def compute_line_unit_vectors(
    line_axis_deg: float = 0.0,
) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """Return unit axis u_line=(cos, sin) and left normal n_line=(-sin, cos)."""
    rad = math.radians(float(line_axis_deg))
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    return (cos_a, sin_a), (-sin_a, cos_a)


def compute_target_line_length(
    n_active: int,
    line_spacing: float = DEFAULT_FOUR_DRONE_LINE_SPACING,
    d_safe: float = 0.40,
) -> float:
    """Compute total line length L(N) = (N - 1) * d (0.0 when N <= 1)."""
    if int(n_active) <= 1:
        return 0.0
    d_eff = compute_line_spacing(line_spacing, d_safe)
    return float(int(n_active) - 1) * d_eff


def compute_line_slot_offsets(
    n_active: int,
    line_spacing: float = DEFAULT_FOUR_DRONE_LINE_SPACING,
    d_safe: float = 0.40,
) -> List[float]:
    """Compute centered signed offsets s_k along u_line for k = 0 .. N-1.

    Examples:
      - N == 4: [-1.5d, -0.5d, +0.5d, +1.5d]
      - N == 3: [-1.0d,  0.0,  +1.0d]
      - N == 2: [-0.5d, +0.5d]
      - N == 1: [0.0]
    """
    n = int(n_active)
    if n <= 0:
        return []
    if n == 1:
        return [0.0]
    d_eff = compute_line_spacing(line_spacing, d_safe)
    mid = 0.5 * float(n - 1)
    return [(float(k) - mid) * d_eff for k in range(n)]


def compute_max_camera_fov_line_half_span(
    ceiling_height: float = 3.05,
    z_base: float = 1.30,
    amplitude: float = 0.25,
    camera_hfov_deg: float = 80.0,
    margin: float = 0.08,
    *,
    line_axis_deg: float = 0.0,
    camera_aspect_ratio: float = 4.0 / 3.0,
    camera_wide_axis: str = 'Y',
    dual_camera_offset_x: float = 0.0,
) -> float:
    """Compute usable half-line span at wave crest projected along line_axis_deg."""
    z_crest = float(z_base) + abs(float(amplitude))
    usable_x, usable_y = compute_camera_fov_half_spans(
        ceiling_height=ceiling_height,
        z_eval=z_crest,
        camera_hfov_deg=camera_hfov_deg,
        camera_aspect_ratio=camera_aspect_ratio,
        camera_wide_axis=camera_wide_axis,
        dual_camera_offset_x=dual_camera_offset_x,
        margin_m=margin,
    )
    (u_x, u_y), _ = compute_line_unit_vectors(line_axis_deg)
    abs_x = abs(u_x)
    abs_y = abs(u_y)
    if abs_x > 1e-9 and abs_y > 1e-9:
        return min(usable_x / abs_x, usable_y / abs_y)
    if abs_x >= abs_y:
        return usable_x
    return usable_y


def compute_fov_clamped_line_spacing(
    n_active: int,
    requested_spacing: float = DEFAULT_FOUR_DRONE_LINE_SPACING,
    d_safe: float = 0.40,
    *,
    line_axis_deg: float = 0.0,
    ceiling_height: float = 3.05,
    z_base: float = 1.30,
    amplitude: float = 0.25,
    camera_hfov_deg: float = 80.0,
    camera_aspect_ratio: float = 4.0 / 3.0,
    camera_wide_axis: str = 'Y',
    dual_camera_offset_x: float = 0.0,
    margin_m: float = 0.08,
) -> float:
    """Clamp line spacing inside directional crest FOV without violating 1.15 * d_safe."""
    wide = normalize_camera_wide_axis(camera_wide_axis)
    min_safe = max(0.46, 1.15 * max(0.05, float(d_safe)))
    base = compute_line_spacing(requested_spacing, d_safe)
    n = int(n_active)
    if n <= 1:
        return base
    max_half = compute_max_camera_fov_line_half_span(
        ceiling_height=ceiling_height,
        z_base=z_base,
        amplitude=amplitude,
        camera_hfov_deg=camera_hfov_deg,
        margin=margin_m,
        line_axis_deg=line_axis_deg,
        camera_aspect_ratio=camera_aspect_ratio,
        camera_wide_axis=wide,
        dual_camera_offset_x=dual_camera_offset_x,
    )
    d_fov_cap = (2.0 * max_half) / float(n - 1)
    if base <= d_fov_cap + 1e-9:
        return base
    return max(min_safe, d_fov_cap)


def check_line_camera_fov(
    n_active: int,
    line_spacing: float = DEFAULT_FOUR_DRONE_LINE_SPACING,
    ceiling_height: float = 3.05,
    z_base: float = 1.30,
    amplitude: float = 0.25,
    camera_hfov_deg: float = 80.0,
    margin: float = 0.08,
    d_safe: float = 0.40,
    *,
    line_axis_deg: float = 0.0,
    camera_aspect_ratio: float = 4.0 / 3.0,
    camera_wide_axis: str = 'Y',
    dual_camera_offset_x: float = 0.0,
) -> Tuple[bool, float, float]:
    """Verify directional half-span L(N)/2 <= usable camera crest bound along line_axis_deg.

    Returns:
      (fits_camera, half_line_length_m, max_half_span_m)
    """
    wide = normalize_camera_wide_axis(camera_wide_axis)
    half_len = 0.5 * compute_target_line_length(n_active, line_spacing, d_safe)
    max_half = compute_max_camera_fov_line_half_span(
        ceiling_height=ceiling_height,
        z_base=z_base,
        amplitude=amplitude,
        camera_hfov_deg=camera_hfov_deg,
        margin=margin,
        line_axis_deg=line_axis_deg,
        camera_aspect_ratio=camera_aspect_ratio,
        camera_wide_axis=wide,
        dual_camera_offset_x=dual_camera_offset_x,
    )
    return (half_len <= max_half + 1e-9), half_len, max_half


def _solve_hungarian_min_cost(cost_matrix: List[List[float]]) -> List[int]:
    """Exact O(N^3) Kuhn-Munkres assignment returning column index for each row."""
    n = len(cost_matrix)
    if n == 0:
        return []
    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)
    way = [0] * (n + 1)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float('inf')] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float('inf')
            j1 = 0
            row_i0 = cost_matrix[i0 - 1]
            for j in range(1, n + 1):
                if not used[j]:
                    cur = row_i0[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    perm = [0] * n
    for j in range(1, n + 1):
        if p[j] > 0:
            perm[p[j] - 1] = j - 1
    return perm


def _pair_min_linear_separation_2d(
    p_a: Tuple[float, float],
    q_a: Tuple[float, float],
    p_b: Tuple[float, float],
    q_b: Tuple[float, float],
) -> float:
    """Exact minimum 2D distance over s in [0, 1] for synchronized affine motion."""
    ax = float(p_a[0]) - float(p_b[0])
    ay = float(p_a[1]) - float(p_b[1])
    bx = (float(q_a[0]) - float(q_b[0])) - ax
    by = (float(q_a[1]) - float(q_b[1])) - ay
    b_norm_sq = bx * bx + by * by
    if b_norm_sq <= 1e-12:
        return math.hypot(ax, ay)
    s_star = max(0.0, min(1.0, -(ax * bx + ay * by) / b_norm_sq))
    return math.hypot(ax + s_star * bx, ay + s_star * by)


def _segments_cross_2d(
    p1: Tuple[float, float],
    q1: Tuple[float, float],
    p2: Tuple[float, float],
    q2: Tuple[float, float],
    eps: float = 1e-9,
) -> bool:
    """Return True if 2D segments p1->q1 and p2->q2 intersect or overlap."""
    def _orient(
        a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]
    ) -> float:
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def _on_seg(
        a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]
    ) -> bool:
        return (
            min(a[0], b[0]) - eps <= c[0] <= max(a[0], b[0]) + eps
            and min(a[1], b[1]) - eps <= c[1] <= max(a[1], b[1]) + eps
        )

    o1 = _orient(p1, q1, p2)
    o2 = _orient(p1, q1, q2)
    o3 = _orient(p2, q2, p1)
    o4 = _orient(p2, q2, q1)

    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True
    if abs(o1) <= eps and _on_seg(p1, q1, p2):
        return True
    if abs(o2) <= eps and _on_seg(p1, q1, q2):
        return True
    if abs(o3) <= eps and _on_seg(p2, q2, p1):
        return True
    if abs(o4) <= eps and _on_seg(p2, q2, q1):
        return True
    return False


def solve_initial_line_assignment(
    current_xy: Dict[str, Tuple[float, float]],
    cx: float = 0.0,
    cy: float = 0.0,
    line_spacing: float = 0.70,
    line_axis_deg: float = 0.0,
    d_safe: float = 0.40,
) -> Tuple[
    List[str],
    Dict[str, Tuple[float, float]],
    Dict[str, float],
    Dict[str, float],
]:
    """Assign arbitrary 2D spawn positions (square, circle, scattered) to line slots.

    Guarantees minimum total squared 2D Euclidean distance with zero path crossings
    and deterministic tie-breaking (exact permutation search for N <= 8, Hungarian
    O(N^3) for N > 8).

    Returns:
      (ordered_ids_k0_to_kN, target_xy_by_id, slot_offset_by_id, wave_phase_by_id)
    """
    n = len(current_xy)
    if n == 0:
        return [], {}, {}, {}

    (u_x, u_y), (n_x, n_y) = compute_line_unit_vectors(line_axis_deg)
    offsets = compute_line_slot_offsets(n, line_spacing, d_safe)
    targets: List[Tuple[float, float]] = [
        (float(cx) + s_k * u_x, float(cy) + s_k * u_y) for s_k in offsets
    ]

    if n == 1:
        only_id = next(iter(current_xy.keys()))
        return (
            [only_id],
            {only_id: targets[0]},
            {only_id: 0.0},
            {only_id: 0.0},
        )

    # Sort input drones deterministically by (proj_u, proj_n, drone_id)
    sorted_drones: List[str] = sorted(
        current_xy.keys(),
        key=lambda ns: (
            round((float(current_xy[ns][0]) - float(cx)) * u_x + (float(current_xy[ns][1]) - float(cy)) * u_y, 9),
            round((float(current_xy[ns][0]) - float(cx)) * n_x + (float(current_xy[ns][1]) - float(cy)) * n_y, 9),
            ns,
        ),
    )
    starts: List[Tuple[float, float]] = [
        (float(current_xy[ns][0]), float(current_xy[ns][1]))
        for ns in sorted_drones
    ]

    if n <= 8:
        # Exact permutation search: perm[slot_k] = drone_idx_in_sorted_drones
        best_key: Optional[Tuple[int, float, float, Tuple[int, ...]]] = None
        best_slot_to_drone: Tuple[int, ...] = tuple(range(n))

        for perm in itertools.permutations(range(n)):
            sq_cost = 0.0
            for slot_k, d_idx in enumerate(perm):
                dx = starts[d_idx][0] - targets[slot_k][0]
                dy = starts[d_idx][1] - targets[slot_k][1]
                sq_cost += dx * dx + dy * dy

            crossings = 0
            min_clear = float('inf')
            for a_k in range(n):
                pa = starts[perm[a_k]]
                qa = targets[a_k]
                for b_k in range(a_k + 1, n):
                    pb = starts[perm[b_k]]
                    qb = targets[b_k]
                    if _segments_cross_2d(pa, qa, pb, qb):
                        crossings += 1
                    d_ab = _pair_min_linear_separation_2d(pa, qa, pb, qb)
                    if d_ab < min_clear:
                        min_clear = d_ab

            # Quantize squared distance to 1e-7 so symmetric 2x2 square ties
            # prefer strictly wider path clearance and deterministic order.
            cand_key = (
                crossings,
                round(sq_cost, 7),
                -round(min_clear, 7),
                perm,
            )
            if best_key is None or cand_key < best_key:
                best_key = cand_key
                best_slot_to_drone = perm

        ordered_ids = [sorted_drones[d_idx] for d_idx in best_slot_to_drone]
    else:
        cost_matrix: List[List[float]] = []
        for d_idx in range(n):
            row: List[float] = []
            for slot_k in range(n):
                dx = starts[d_idx][0] - targets[slot_k][0]
                dy = starts[d_idx][1] - targets[slot_k][1]
                # Tiny monotonic tie-breaker breaks symmetric ties deterministically
                tie = 1e-9 * float(abs(d_idx - slot_k))
                row.append(dx * dx + dy * dy + tie)
            cost_matrix.append(row)
        drone_to_slot = _solve_hungarian_min_cost(cost_matrix)
        slot_to_drone = [0] * n
        for d_idx, slot_k in enumerate(drone_to_slot):
            slot_to_drone[slot_k] = d_idx
        ordered_ids = [sorted_drones[d_idx] for d_idx in slot_to_drone]

    step_phi = (2.0 * math.pi) / float(n)
    target_xy: Dict[str, Tuple[float, float]] = {}
    slot_offsets: Dict[str, float] = {}
    wave_phases: Dict[str, float] = {}
    for slot_k, ns in enumerate(ordered_ids):
        target_xy[ns] = targets[slot_k]
        slot_offsets[ns] = offsets[slot_k]
        wave_phases[ns] = -float(slot_k) * step_phi

    return ordered_ids, target_xy, slot_offsets, wave_phases


def solve_line_contraction_slots(
    current_xy: Dict[str, Tuple[float, float]],
    cx: float = 0.0,
    cy: float = 0.0,
    line_spacing: float = 0.70,
    line_axis_deg: float = 0.0,
    d_safe: float = 0.40,
) -> Tuple[
    List[str],
    Dict[str, Tuple[float, float]],
    Dict[str, float],
    Dict[str, float],
]:
    """Assign surviving drones onto contracted L(N_new) = (N_new - 1)*d line slots.

    Projects (x - cx, y - cy) onto u_line, sorts strictly by (proj_u, proj_n, id)
    preserving ascending order along the line (zero crossings, <= 0.5*d shift on
    single settled-slot eviction, and spacing >= d at every instant).
    """
    n_new = len(current_xy)
    if n_new == 0:
        return [], {}, {}, {}

    (u_x, u_y), (n_x, n_y) = compute_line_unit_vectors(line_axis_deg)
    offsets = compute_line_slot_offsets(n_new, line_spacing, d_safe)

    if n_new == 1:
        only_id = next(iter(current_xy.keys()))
        return (
            [only_id],
            {only_id: (float(cx), float(cy))},
            {only_id: 0.0},
            {only_id: 0.0},
        )

    ordered_ids = sorted(
        current_xy.keys(),
        key=lambda ns: (
            round((float(current_xy[ns][0]) - float(cx)) * u_x + (float(current_xy[ns][1]) - float(cy)) * u_y, 9),
            round((float(current_xy[ns][0]) - float(cx)) * n_x + (float(current_xy[ns][1]) - float(cy)) * n_y, 9),
            ns,
        ),
    )

    step_phi = (2.0 * math.pi) / float(n_new)
    target_xy: Dict[str, Tuple[float, float]] = {}
    slot_offsets: Dict[str, float] = {}
    wave_phases: Dict[str, float] = {}
    for k, ns in enumerate(ordered_ids):
        s_k = offsets[k]
        slot_offsets[ns] = s_k
        target_xy[ns] = (float(cx) + s_k * u_x, float(cy) + s_k * u_y)
        wave_phases[ns] = -float(k) * step_phi

    return ordered_ids, target_xy, slot_offsets, wave_phases


class LineReconfigSpline:
    """2D/3D Cartesian line alignment & contraction spline with C1 Hermite re-seeding."""

    def __init__(
        self,
        cx: float,
        cy: float,
        z_base: float,
        x0: float,
        y0: float,
        vx0: float,
        vy0: float,
        x_target: float,
        y_target: float,
        duration: float,
        line_axis_deg: float = 0.0,
        z0: Optional[float] = None,
        vz0: float = 0.0,
    ) -> None:
        self.cx = float(cx)
        self.cy = float(cy)
        self.z_base = float(z_base)
        self.x0 = float(x0)
        self.y0 = float(y0)
        self.z0 = float(z_base) if z0 is None else float(z0)
        self.vx0 = float(vx0)
        self.vy0 = float(vy0)
        self.vz0 = float(vz0)
        self.x_target = float(x_target)
        self.y_target = float(y_target)
        self.duration = max(1e-3, float(duration))
        (self.u_x, self.u_y), _ = compute_line_unit_vectors(line_axis_deg)

        speed0 = math.sqrt(
            self.vx0 * self.vx0 + self.vy0 * self.vy0 + self.vz0 * self.vz0
        )
        self.use_hermite = speed0 > 1e-4

    def evaluate(
        self, elapsed: float
    ) -> Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        float,
    ]:
        """Return (pos_xyz, vel_xyz, proj_u_now) at spline time elapsed."""
        tau = max(0.0, min(1.0, float(elapsed) / self.duration))
        if self.use_hermite:
            x_val, vx_val = hermite_eval(
                self.x0, self.vx0, self.x_target, 0.0, tau, self.duration
            )
            y_val, vy_val = hermite_eval(
                self.y0, self.vy0, self.y_target, 0.0, tau, self.duration
            )
            if abs(self.z0 - self.z_base) > 1e-6 or abs(self.vz0) > 1e-4:
                z_val, vz_val = hermite_eval(
                    self.z0, self.vz0, self.z_base, 0.0, tau, self.duration
                )
            else:
                z_val, vz_val = self.z_base, 0.0
        else:
            s, ds_dt = quintic_profile(tau, self.duration)
            dx = self.x_target - self.x0
            dy = self.y_target - self.y0
            dz = self.z_base - self.z0
            x_val = self.x0 + dx * s
            y_val = self.y0 + dy * s
            z_val = self.z0 + dz * s
            vx_val = dx * ds_dt
            vy_val = dy * ds_dt
            vz_val = dz * ds_dt if abs(dz) > 1e-6 else 0.0

        proj_u = (x_val - self.cx) * self.u_x + (y_val - self.cy) * self.u_y
        return (x_val, y_val, z_val), (vx_val, vy_val, vz_val), proj_u



