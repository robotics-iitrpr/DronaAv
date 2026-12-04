"""Pure-Python & NumPy Pre-Flight Validation Engine (Zero rclpy imports).

Compatible with Python 3.10 (ROS 2 Humble Airlink) and Python 3.12 (ROS 2 Jazzy).
Evaluates:
  1. Unit normalization (MagisV2 512 LSB = 1g vs Gazebo SI)
  2. Rolling 2.0 s sensor statistics, 2.5 s warmup, hysteresis, and arm latch
  3. IMU-primary flat-surface tilt, gravity norm, gyro bias/frozen-bus, camera skew & yaw offset
  4. Pairwise takeoff floor spacing, 1S LiPo voltage hysteresis, and RC neutral trim
  5. 4-Layer ROS 2 Pipeline Health (Topology, Single-Owner, QoS Match, Data-Plane Hz/Age)
  6. Line Wave + Circular Wave (nominal N and self-healing N -> N-1 -> 2) + 16:9 HFOV+VFOV frustum
  7. Primus V5 M5-M8 motor test safety interlocks and tilt/comms clearance invalidation
"""

from collections import deque
from enum import Enum
import itertools
import math
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Set, Tuple

import numpy as np
import yaml


class SwarmVerdict(str, Enum):
    INITIALIZING = 'INITIALIZING'
    FLIGHT_READY = 'FLIGHT_READY'
    CAUTION = 'CAUTION'
    NO_GO = 'NO_GO'
    OFFLINE = 'OFFLINE'


class CheckStatus(str, Enum):
    NOMINAL = 'NOMINAL'
    ADVISORY = 'ADVISORY'
    CRITICAL = 'CRITICAL'
    PENDING = 'PENDING'
    NA = 'N/A'


CHECK_KEYS = ('status', 'value', 'unit', 'limit', 'source', 'reason', 'action')

STATUS_SEVERITY_RANK: Dict[str, int] = {
    CheckStatus.NA.value: 0,
    CheckStatus.NOMINAL.value: 1,
    CheckStatus.PENDING.value: 2,
    CheckStatus.ADVISORY.value: 3,
    CheckStatus.CRITICAL.value: 4,
}


def make_check(
    status: str,
    value: Any,
    unit: str,
    limit: str,
    source: str,
    reason: str,
    action: str = 'None',
) -> Dict[str, Any]:
    """Create a uniform 7-key check dictionary."""
    return {
        'status': str(status),
        'value': value,
        'unit': str(unit),
        'limit': str(limit),
        'source': str(source),
        'reason': str(reason),
        'action': str(action),
    }


def worst_check_status(statuses: Sequence[str]) -> str:
    best = CheckStatus.NOMINAL.value
    best_rank = -1
    for st in statuses:
        rank = STATUS_SEVERITY_RANK.get(st, 1)
        if rank > best_rank:
            best_rank = rank
            best = st
    return best if best_rank >= 0 else CheckStatus.NOMINAL.value


def wrap_deg_180(angle_deg: float) -> float:
    """Wrap angle in degrees strictly into (-180.0, +180.0]."""
    rad = math.radians(float(angle_deg))
    wrapped = math.degrees(math.atan2(math.sin(rad), math.cos(rad)))
    if wrapped <= -180.0 + 1e-12:
        return 180.0
    return wrapped


def circular_mean_and_std_deg(angles_deg: Sequence[float]) -> Tuple[float, float]:
    """Compute wraparound-safe circular mean and wrapped RMS standard deviation (deg)."""
    if not angles_deg:
        return 0.0, 0.0
    rads = [math.radians(float(a)) for a in angles_deg]
    sin_m = sum(math.sin(r) for r in rads) / float(len(rads))
    cos_m = sum(math.cos(r) for r in rads) / float(len(rads))
    mean_deg = math.degrees(math.atan2(sin_m, cos_m))
    if len(angles_deg) == 1:
        return mean_deg, 0.0
    sq_sum = 0.0
    for a in angles_deg:
        diff = wrap_deg_180(float(a) - mean_deg)
        sq_sum += diff * diff
    std_deg = math.sqrt(sq_sum / float(len(angles_deg)))
    return mean_deg, std_deg


def quaternion_to_euler_deg(
    qx: float, qy: float, qz: float, qw: float
) -> Tuple[float, float, float]:
    """Convert quaternion (x, y, z, w) to (roll_deg, pitch_deg, yaw_deg)."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi * 0.5, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def default_config_path() -> Path:
    here = Path(__file__).resolve()
    cand = here.parent.parent / 'config' / 'preflight_config.yaml'
    if cand.is_file():
        return cand
    return cand


def load_preflight_config(config_path: Optional[Path] = None) -> Dict[str, Any]:
    path = config_path if config_path is not None else default_config_path()
    if path.is_file():
        with path.open('r', encoding='utf-8') as handle:
            loaded = yaml.safe_load(handle)
            if isinstance(loaded, dict):
                return loaded
    raise FileNotFoundError(f'Pre-flight configuration YAML not found at {path}')


def build_drone_namespaces(
    profile_cfg: Dict[str, Any], num_drones: int
) -> List[str]:
    count = max(1, min(10, int(num_drones)))
    style = str(profile_cfg.get('drone_id_style', 'prefix_1'))
    prefix = str(profile_cfg.get('drone_prefix', 'X3_'))
    if style == 'd_num':
        return [f'{prefix}{i + 1}' for i in range(count)]
    if style == 'prefix_0':
        return [f'{prefix}{i}' for i in range(count)]
    return [f'{prefix}{i + 1}' for i in range(count)]


class UnitNormalizationAdapter:
    """Normalizes MagisV2 raw LSB / mV telemetry and Gazebo SI telemetry into SI + degrees."""

    def __init__(self, unit_cfg: Dict[str, Any]) -> None:
        self.gravity_mps2: float = float(unit_cfg.get('gravity_mps2', 9.80665))
        magis = unit_cfg.get('magis_v2', {})
        self.acc_1g_lsb: float = max(1.0, float(magis.get('acc_1g_lsb', 512.0)))
        self.gyro_lsb_per_dps: float = max(
            0.01, float(magis.get('gyro_lsb_per_dps', 16.4))
        )
        gz = unit_cfg.get('gazebo_si', {})
        self.gz_acc_scale: float = float(gz.get('acc_scale', 1.0))
        self.gz_gyro_rad_to_deg: bool = bool(gz.get('gyro_rad_to_deg', True))

    def normalize(
        self,
        unit_mode: str,
        raw: Dict[str, Any],
    ) -> Dict[str, Any]:
        """Return normalized SI + degree dict with finite-check flag."""
        numeric_fields = [
            raw.get('acc_x', 0.0),
            raw.get('acc_y', 0.0),
            raw.get('acc_z', 0.0),
            raw.get('gyro_x', 0.0),
            raw.get('gyro_y', 0.0),
            raw.get('gyro_z', 0.0),
        ]
        for key in ('roll_deg', 'pitch_deg', 'yaw_deg', 'battery_v'):
            if raw.get(key) is not None:
                numeric_fields.append(raw[key])

        has_non_finite = False
        for val in numeric_fields:
            try:
                fval = float(val)
                if not math.isfinite(fval):
                    has_non_finite = True
                    break
            except (TypeError, ValueError):
                has_non_finite = True
                break

        if has_non_finite:
            return {'valid_finite': False}

        ax_raw = float(raw.get('acc_x', 0.0))
        ay_raw = float(raw.get('acc_y', 0.0))
        az_raw = float(raw.get('acc_z', 0.0))
        gx_raw = float(raw.get('gyro_x', 0.0))
        gy_raw = float(raw.get('gyro_y', 0.0))
        gz_raw = float(raw.get('gyro_z', 0.0))

        if unit_mode == 'magis_v2':
            scale_a = self.gravity_mps2 / self.acc_1g_lsb
            ax = ax_raw * scale_a
            ay = ay_raw * scale_a
            az = az_raw * scale_a
            gx = gx_raw / self.gyro_lsb_per_dps
            gy = gy_raw / self.gyro_lsb_per_dps
            gz = gz_raw / self.gyro_lsb_per_dps
        else:
            ax = ax_raw * self.gz_acc_scale
            ay = ay_raw * self.gz_acc_scale
            az = az_raw * self.gz_acc_scale
            if self.gz_gyro_rad_to_deg:
                gx = math.degrees(gx_raw)
                gy = math.degrees(gy_raw)
                gz = math.degrees(gz_raw)
            else:
                gx, gy, gz = gx_raw, gy_raw, gz_raw

        if (
            raw.get('roll_deg') is not None
            and raw.get('pitch_deg') is not None
            and raw.get('yaw_deg') is not None
        ):
            roll_deg = float(raw['roll_deg'])
            pitch_deg = float(raw['pitch_deg'])
            yaw_deg = wrap_deg_180(float(raw['yaw_deg']))
        elif all(raw.get(k) is not None for k in ('qx', 'qy', 'qz', 'qw')):
            roll_deg, pitch_deg, yaw_deg = quaternion_to_euler_deg(
                float(raw['qx']),
                float(raw['qy']),
                float(raw['qz']),
                float(raw['qw']),
            )
            yaw_deg = wrap_deg_180(yaw_deg)
        else:
            roll_deg, pitch_deg, yaw_deg = 0.0, 0.0, 0.0

        bat_v: Optional[float] = None
        if raw.get('battery_v') is not None:
            b_val = float(raw['battery_v'])
            if b_val > 20.0:
                b_val = b_val / 1000.0
            bat_v = b_val

        return {
            'valid_finite': True,
            'acc_mps2': (ax, ay, az),
            'acc_norm_mps2': math.sqrt(ax * ax + ay * ay + az * az),
            'gyro_dps': (gx, gy, gz),
            'roll_deg': roll_deg,
            'pitch_deg': pitch_deg,
            'yaw_deg': yaw_deg,
            'battery_v': bat_v,
            'has_raw_imu': bool(raw.get('has_raw_imu', unit_mode == 'magis_v2')),
        }


def _segments_intersect_2d(
    p1: Tuple[float, float],
    q1: Tuple[float, float],
    p2: Tuple[float, float],
    q2: Tuple[float, float],
    eps: float = 1e-8,
) -> bool:
    def _orient(
        a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]
    ) -> float:
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    o1 = _orient(p1, q1, p2)
    o2 = _orient(p1, q1, q2)
    o3 = _orient(p2, q2, p1)
    o4 = _orient(p2, q2, q1)
    return (
        ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps))
        and ((o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps))
    )


def _min_segment_pair_dist_2d(
    p_a: Tuple[float, float],
    q_a: Tuple[float, float],
    p_b: Tuple[float, float],
    q_b: Tuple[float, float],
) -> float:
    ax = p_a[0] - p_b[0]
    ay = p_a[1] - p_b[1]
    bx = (q_a[0] - q_b[0]) - ax
    by = (q_a[1] - q_b[1]) - ay
    denom = bx * bx + by * by
    if denom <= 1e-12:
        return math.hypot(ax, ay)
    s = max(0.0, min(1.0, -(ax * bx + ay * by) / denom))
    return math.hypot(ax + s * bx, ay + s * by)


def compute_recommended_circle_radius(n_active: int, d_safe: float) -> float:
    if n_active <= 1:
        return 0.0
    safe_d = max(0.05, float(d_safe))
    chord_r = (safe_d * 1.15) / max(1e-9, 2.0 * math.sin(math.pi / float(n_active)))
    arc_r = (float(n_active) * (safe_d + 0.05)) / (2.0 * math.pi)
    if n_active == 2:
        return round(max(0.50, chord_r), 3)
    if n_active == 3:
        return round(max(0.65, chord_r), 3)
    if n_active == 4:
        return round(max(0.80, chord_r), 3)
    return round(max(0.80, arc_r, chord_r), 3)


def compute_recommended_line_spacing(d_safe: float) -> float:
    return round(max(0.46, 1.15 * max(0.05, float(d_safe))), 3)


def compute_rectangular_fov_half_spans(
    ceiling_height_m: float,
    z_eval_m: float,
    camera_hfov_deg: float,
    aspect_ratio: float,
    fov_margin_m: float = 0.10,
    num_drones: int = 4,
    dual_cam_min_drones: int = 5,
    dual_cam_half_offset_m: float = 0.30,
) -> Dict[str, float]:
    """Compute 2D rectangular overhead camera frustum (HFOV + VFOV) at z_eval_m."""
    clearance = max(0.0, float(ceiling_height_m) - float(z_eval_m))
    hfov_clamped = max(10.0, min(170.0, float(camera_hfov_deg)))
    aspect = max(0.5, float(aspect_ratio))
    tan_h = math.tan(math.radians(hfov_clamped * 0.5))
    tan_v = tan_h / aspect
    vfov_deg = 2.0 * math.degrees(math.atan(tan_v))

    raw_x = clearance * tan_h
    raw_y = clearance * tan_v
    dual_x_bonus = (
        float(dual_cam_half_offset_m)
        if int(num_drones) >= int(dual_cam_min_drones)
        else 0.0
    )
    usable_x = max(0.0, raw_x + dual_x_bonus - max(0.0, float(fov_margin_m)))
    usable_y = max(0.0, raw_y - max(0.0, float(fov_margin_m)))

    return {
        'clearance_m': round(clearance, 4),
        'hfov_deg': round(hfov_clamped, 2),
        'vfov_deg': round(vfov_deg, 2),
        'aspect_ratio': round(aspect, 4),
        'raw_half_x_m': round(raw_x + dual_x_bonus, 4),
        'raw_half_y_m': round(raw_y, 4),
        'usable_half_x_m': round(usable_x, 4),
        'usable_half_y_m': round(usable_y, 4),
    }


def evaluate_formation_algorithm(
    task_mode: str,
    params: Dict[str, Any],
    algo_thresholds: Dict[str, Any],
    floor_positions_xy: Optional[Dict[str, Tuple[float, float]]] = None,
) -> Dict[str, Any]:
    """Evaluate Hover, Move +X, Line Wave, or Circular Wave across nominal N and degraded N -> N-1 -> 2."""
    task_norm = str(task_mode).strip().lower()
    is_static = task_norm in ('hover', 'move_x')
    is_line = task_norm in ('line_wave', 'line')
    n_nom = max(1, min(10, int(params.get('num_drones', algo_thresholds.get('num_drones', 4)))))
    d_safe = max(0.10, float(params.get('d_safe', algo_thresholds.get('d_safe_m', 0.40))))
    z_base = float(params.get('z_base', algo_thresholds.get('z_base_m', 0.40)))
    amplitude = (
        0.0
        if is_static
        else abs(float(params.get('amplitude', algo_thresholds.get('amplitude_m', 0.25))))
    )
    delta_x = float(params.get('delta_x', algo_thresholds.get('delta_x_m', 0.40)))
    delta_y = float(params.get('delta_y', algo_thresholds.get('delta_y_m', 0.0)))
    t_wave = max(0.5, float(params.get('t_wave', algo_thresholds.get('t_wave_s', 6.0))))
    t_rot = max(1.0, float(params.get('t_rot', algo_thresholds.get('t_rot_s', 12.0))))
    req_radius = float(params.get('circle_radius', params.get('radius', algo_thresholds.get('circle_radius_m', 0.80))))
    line_spacing = float(params.get('line_spacing', algo_thresholds.get('line_spacing_m', 0.70)))
    line_axis_raw = params.get('line_axis', algo_thresholds.get('line_axis', 'X'))
    if isinstance(line_axis_raw, (int, float)):
        axis_rad = math.radians(float(line_axis_raw))
    else:
        axis_rad = math.pi * 0.5 if str(line_axis_raw).strip().upper() == 'Y' else 0.0
    ux, uy = math.cos(axis_rad), math.sin(axis_rad)

    ceiling_h = float(params.get('ceiling_height', algo_thresholds.get('ceiling_height_m', 3.05)))
    hfov_deg = float(params.get('camera_hfov_deg', 80.0))
    aspect_ratio = float(params.get('camera_aspect_ratio', params.get('aspect_ratio', 16.0 / 9.0)))
    fov_margin = float(params.get('fov_margin_m', algo_thresholds.get('fov_margin_m', 0.10)))
    dual_min_n = int(algo_thresholds.get('dual_cam_min_drones', 5))
    dual_offset = float(algo_thresholds.get('dual_cam_half_offset_m', 0.30))

    min_floor_z = float(params.get('min_floor_z', algo_thresholds.get('min_floor_z_m', 0.35)))
    ceil_margin = float(algo_thresholds.get('ceiling_margin_m', 0.50))
    geo_hx = float(params.get('geofence_half_x', algo_thresholds.get('geofence_half_x_m', 2.00)))
    geo_hy = float(params.get('geofence_half_y', algo_thresholds.get('geofence_half_y_m', 2.00)))
    geo_mz = float(params.get('geofence_max_z', algo_thresholds.get('geofence_max_z_m', 2.50)))

    v_h_max = float(algo_thresholds.get('v_horiz_max_mps', 1.50))
    v_v_max = float(algo_thresholds.get('v_vert_max_mps', 1.00))
    a_max = float(algo_thresholds.get('a_max_mps2', 2.00))
    bank_adv_deg = float(algo_thresholds.get('bank_advisory_deg', 12.0))
    bank_crit_deg = float(algo_thresholds.get('bank_critical_deg', 18.0))

    rec_min_r = compute_recommended_circle_radius(n_nom, d_safe)
    rec_min_spacing = compute_recommended_line_spacing(d_safe)

    # Counts audited: nominal N plus degraded self-healing states down to 2
    counts: List[int] = [n_nom] if n_nom <= 2 else list(range(n_nom, 1, -1))
    omega_wave = (2.0 * math.pi) / t_wave
    omega_rot = (2.0 * math.pi) / t_rot
    period = max(t_wave, t_rot if not is_line else t_wave)
    steps = 120
    t_grid = np.linspace(0.0, period, steps)

    worst_sep = float('inf')
    offending_pair = 'None'
    degraded_summary: List[Dict[str, Any]] = []
    max_abs_x = 0.0
    max_abs_y = 0.0

    for n_k in counts:
        if is_line or is_static:
            eff_sp = line_spacing if n_k == n_nom else max(line_spacing, rec_min_spacing)
            offsets = [
                (float(i) - 0.5 * float(n_k - 1)) * eff_sp for i in range(n_k)
            ]
            move_frac = (
                (t_grid / period)
                if (task_norm == 'move_x' and period > 0.0)
                else np.zeros_like(t_grid)
            )
            pos = np.zeros((n_k, steps, 3), dtype=float)
            for i in range(n_k):
                pos[i, :, 0] = offsets[i] * ux + move_frac * delta_x
                pos[i, :, 1] = offsets[i] * uy + move_frac * delta_y
                pos[i, :, 2] = z_base + amplitude * np.sin(
                    omega_wave * t_grid - (2.0 * math.pi * float(i)) / float(n_k)
                )
            formation_param = round(max(0.0, float(n_k - 1) * eff_sp), 3)
        else:
            r_k = (
                req_radius
                if (n_k == n_nom and req_radius > 0.0)
                else compute_recommended_circle_radius(n_k, d_safe)
            )
            pos = np.zeros((n_k, steps, 3), dtype=float)
            for i in range(n_k):
                phi = (2.0 * math.pi * float(i)) / float(n_k)
                theta = omega_rot * t_grid + phi
                pos[i, :, 0] = r_k * np.cos(theta)
                pos[i, :, 1] = r_k * np.sin(theta)
                pos[i, :, 2] = z_base + amplitude * np.sin(omega_wave * t_grid - phi)
            formation_param = round(r_k, 3)

        if n_k == n_nom:
            max_abs_x = float(np.max(np.abs(pos[:, :, 0])))
            max_abs_y = float(np.max(np.abs(pos[:, :, 1])))

        min_k = float('inf')
        pair_k = 'Single'
        if n_k >= 2:
            for i in range(n_k):
                for j in range(i + 1, n_k):
                    d_arr = np.linalg.norm(pos[i] - pos[j], axis=1)
                    d_min_ij = float(np.min(d_arr))
                    if d_min_ij < min_k:
                        min_k = d_min_ij
                        pair_k = f'slot_{i + 1}<->slot_{j + 1}'
                    if d_min_ij < worst_sep:
                        worst_sep = d_min_ij
                        offending_pair = f'N={n_k} ({pair_k})'
        degraded_summary.append({
            'n_active': n_k,
            'span_or_radius_m': formation_param,
            'min_sep_m': round(min_k, 3) if math.isfinite(min_k) else None,
            'safe': (min_k >= d_safe) if n_k >= 2 else True,
        })

    # 1. Pairwise Separation Check
    if n_nom < 2:
        sep_check = make_check(
            CheckStatus.NOMINAL.value,
            round(d_safe * 2.0, 3),
            'm',
            f'>= {d_safe:.2f} m',
            'algo',
            'Single-drone mission has no inter-drone collision pairs.',
            'None',
        )
    elif worst_sep < d_safe:
        fix_hint = (
            f'Set line_spacing >= {rec_min_spacing:.2f} m'
            if is_line
            else f'Set circle_radius >= {rec_min_r:.2f} m'
        )
        sep_check = make_check(
            CheckStatus.CRITICAL.value,
            round(worst_sep, 3),
            'm',
            f'>= {d_safe:.2f} m',
            'algo',
            f'Minimum 3D separation {worst_sep:.3f} m at {offending_pair} breaches d_safe={d_safe:.2f} m.',
            fix_hint,
        )
    elif worst_sep < d_safe * 1.15:
        sep_check = make_check(
            CheckStatus.ADVISORY.value,
            round(worst_sep, 3),
            'm',
            f'>= {d_safe:.2f} m',
            'algo',
            f'Minimum 3D separation {worst_sep:.3f} m ({offending_pair}) is within 15% margin of d_safe.',
            'Consider increasing radius or spacing for wider downwash margin.',
        )
    else:
        sep_check = make_check(
            CheckStatus.NOMINAL.value,
            round(worst_sep, 3),
            'm',
            f'>= {d_safe:.2f} m',
            'algo',
            f'All nominal & self-healing formations (N={counts}) maintain >= {worst_sep:.3f} m clearance.',
            'None',
        )

    # 2. Vertical Envelope & Recommended Max Amplitude
    z_min = z_base - amplitude
    z_max = z_base + amplitude
    upper_z_cap = min(geo_mz, ceiling_h - ceil_margin)
    rec_a_max = max(0.0, min(z_base - min_floor_z, upper_z_cap - z_base))

    if z_min < min_floor_z or z_max > upper_z_cap:
        vert_check = make_check(
            CheckStatus.CRITICAL.value,
            round(z_max if z_max > upper_z_cap else z_min, 3),
            'm',
            f'[{min_floor_z:.2f}, {upper_z_cap:.2f}] m',
            'algo',
            f'Wave vertical envelope [{z_min:.2f}, {z_max:.2f}] m breaches ground-effect or ceiling safety margin.',
            f'Keep amplitude A <= {rec_a_max:.2f} m around z_base={z_base:.2f} m.',
        )
    elif z_min < min_floor_z + 0.08 or z_max > upper_z_cap - 0.10:
        vert_check = make_check(
            CheckStatus.ADVISORY.value,
            round(amplitude, 3),
            'm',
            f'A <= {rec_a_max:.2f} m',
            'algo',
            f'Wave envelope [{z_min:.2f}, {z_max:.2f}] m is within 10 cm of vertical boundary.',
            f'Recommended A <= {max(0.0, rec_a_max - 0.08):.2f} m.',
        )
    else:
        vert_check = make_check(
            CheckStatus.NOMINAL.value,
            round(amplitude, 3),
            'm',
            f'[{min_floor_z:.2f}, {upper_z_cap:.2f}] m',
            'algo',
            f'Vertical wave [{z_min:.2f}, {z_max:.2f}] m clears ground effect and camera ceiling.',
            'None',
        )

    # 3. 2D Rectangular Overhead Camera Frustum (HFOV + VFOV at Wave Crest)
    fov = compute_rectangular_fov_half_spans(
        ceiling_height_m=ceiling_h,
        z_eval_m=z_max,
        camera_hfov_deg=hfov_deg,
        aspect_ratio=aspect_ratio,
        fov_margin_m=fov_margin,
        num_drones=n_nom,
        dual_cam_min_drones=dual_min_n,
        dual_cam_half_offset_m=dual_offset,
    )
    margin_x = fov['usable_half_x_m'] - max_abs_x
    margin_y = fov['usable_half_y_m'] - max_abs_y
    worst_fov_margin = min(margin_x, margin_y)
    clipped_axis = 'Y (VFOV)' if margin_y < margin_x else 'X (HFOV)'

    if z_max >= ceiling_h - 0.15 or worst_fov_margin < 0.0:
        fov_check = make_check(
            CheckStatus.CRITICAL.value,
            round(worst_fov_margin, 3),
            'm',
            f'X<={fov["usable_half_x_m"]:.2f}m, Y<={fov["usable_half_y_m"]:.2f}m',
            'algo',
            (
                f'Crest footprint (+/-{max_abs_x:.2f}x{max_abs_y:.2f} m at z={z_max:.2f} m) clips '
                f'{clipped_axis} of {hfov_deg:.0f} deg/{fov["vfov_deg"]:.1f} deg rectangular frustum!'
            ),
            f'Reduce radius/spacing <= {min(fov["usable_half_x_m"], fov["usable_half_y_m"]):.2f} m or lower z_base+A.',
        )
    elif worst_fov_margin < 0.10:
        fov_check = make_check(
            CheckStatus.ADVISORY.value,
            round(worst_fov_margin, 3),
            'm',
            '>= 0.10 m margin',
            'algo',
            f'Crest footprint leaves only {worst_fov_margin:.2f} m optical margin on {clipped_axis}.',
            'Reduce radius/amplitude slightly to prevent lens-edge corner jitter.',
        )
    else:
        fov_check = make_check(
            CheckStatus.NOMINAL.value,
            round(worst_fov_margin, 3),
            'm',
            f'X<={fov["usable_half_x_m"]:.2f}m, Y<={fov["usable_half_y_m"]:.2f}m',
            'algo',
            f'Fits 2D rectangular frustum (X margin +{margin_x:.2f} m, Y margin +{margin_y:.2f} m).',
            'None',
        )

    # 4. Arena Geofence Clearance
    gx_margin = geo_hx - max_abs_x
    gy_margin = geo_hy - max_abs_y
    gz_margin = geo_mz - z_max
    gf_margin = min(gx_margin, gy_margin, gz_margin)
    gf_axis = 'X' if gx_margin == gf_margin else ('Y' if gy_margin == gf_margin else 'Z')

    if gf_margin < 0.0 or z_min < min_floor_z:
        geo_check = make_check(
            CheckStatus.CRITICAL.value,
            round(gf_margin, 3),
            'm',
            f'[-{geo_hx:.1f},{geo_hx:.1f}]x[-{geo_hy:.1f},{geo_hy:.1f}]x[{min_floor_z:.2f},{geo_mz:.2f}]m',
            'algo',
            f'Planned trajectory breaches arena geofence on {gf_axis}-axis (margin {gf_margin:.2f} m).',
            'Shrink formation span or expand arena geofence bounds if physically clear.',
        )
    elif gf_margin < 0.20:
        geo_check = make_check(
            CheckStatus.ADVISORY.value,
            round(gf_margin, 3),
            'm',
            '>= 0.20 m wall margin',
            'algo',
            f'Closest geofence boundary is {gf_margin:.2f} m on {gf_axis}-axis.',
            'Allow >= 0.20 m buffer for tracking overshoot.',
        )
    else:
        geo_check = make_check(
            CheckStatus.NOMINAL.value,
            round(gf_margin, 3),
            'm',
            '>= 0.20 m wall margin',
            'algo',
            f'All waypoints clear arena geofence walls by >= {gf_margin:.2f} m.',
            'None',
        )

    # 5. Kinematics & Implied Centripetal Bank Angle
    eff_r = 0.0 if (is_line or is_static) else (req_radius if req_radius > 0.0 else rec_min_r)
    peak_vh = 0.0 if (is_line or is_static) else omega_rot * eff_r
    peak_vv = omega_wave * amplitude
    a_cent = 0.0 if (is_line or is_static) else (omega_rot * omega_rot * eff_r)
    a_vert = omega_wave * omega_wave * amplitude
    peak_acc = math.hypot(a_cent, a_vert)
    bank_deg = math.degrees(math.atan2(a_cent, 9.80665))

    if peak_vh > v_h_max or peak_vv > v_v_max or peak_acc > a_max or bank_deg > bank_crit_deg:
        kin_check = make_check(
            CheckStatus.CRITICAL.value,
            round(bank_deg if bank_deg > bank_crit_deg else peak_acc, 2),
            'deg' if bank_deg > bank_crit_deg else 'm/s^2',
            f'v<={v_h_max:.1f}m/s, a<={a_max:.1f}m/s^2, bank<={bank_crit_deg:.0f}deg',
            'algo',
            (
                f'Kinematics exceed Pluto 1.2 envelope (v_xy={peak_vh:.2f} m/s, v_z={peak_vv:.2f} m/s, '
                f'|a|={peak_acc:.2f} m/s^2, bank={bank_deg:.1f} deg).'
            ),
            'Increase T_rot / T_wave or reduce orbit radius / wave amplitude.',
        )
    elif (
        peak_vh > 0.80 * v_h_max
        or peak_vv > 0.80 * v_v_max
        or peak_acc > 0.80 * a_max
        or bank_deg > bank_adv_deg
    ):
        kin_check = make_check(
            CheckStatus.ADVISORY.value,
            round(bank_deg, 2),
            'deg',
            f'bank <= {bank_adv_deg:.0f} deg',
            'algo',
            (
                f'Moderate dynamic load (|a|={peak_acc:.2f} m/s^2, bank={bank_deg:.1f} deg); '
                'steep banking foreshortens top-mounted ArUco tags.'
            ),
            'Increase T_rot for flatter attitude under overhead camera.',
        )
    else:
        kin_check = make_check(
            CheckStatus.NOMINAL.value,
            round(peak_acc, 3),
            'm/s^2',
            f'<= {a_max:.2f} m/s^2, bank <= {bank_adv_deg:.0f} deg',
            'algo',
            f'Smooth dynamics (v_xy={peak_vh:.2f} m/s, v_z={peak_vv:.2f} m/s, bank={bank_deg:.1f} deg).',
            'None',
        )

    # 6. Takeoff-to-Slot Non-Crossing Alignment from Live Floor Positions
    if not floor_positions_xy or len(floor_positions_xy) < 2:
        align_check = make_check(
            CheckStatus.NOMINAL.value if n_nom == 1 else CheckStatus.PENDING.value,
            len(floor_positions_xy) if floor_positions_xy else 0,
            'drones',
            f'{n_nom} floor poses',
            'odom',
            'Awaiting live floor positions to audit takeoff-to-slot corridors.'
            if n_nom >= 2
            else 'Single-drone takeoff slot ready.',
            'Verify overhead camera sees all drones on the floor.' if n_nom >= 2 else 'None',
        )
    else:
        items = sorted(floor_positions_xy.items(), key=lambda kv: kv[0])
        k_live = len(items)
        starts = [kv[1] for kv in items]
        if is_line:
            eff_sp = max(line_spacing, rec_min_spacing)
            targets = [
                (
                    (float(idx) - 0.5 * float(k_live - 1)) * eff_sp * ux,
                    (float(idx) - 0.5 * float(k_live - 1)) * eff_sp * uy,
                )
                for idx in range(k_live)
            ]
            # Optimal non-crossing assignment matching planner
            if k_live <= 7:
                best_perm = min(
                    itertools.permutations(range(k_live)),
                    key=lambda perm: (
                        sum(
                            1
                            for a in range(k_live)
                            for b in range(a + 1, k_live)
                            if _segments_intersect_2d(
                                starts[perm[a]], targets[a], starts[perm[b]], targets[b]
                            )
                        ),
                        sum(
                            (starts[perm[s]][0] - targets[s][0]) ** 2
                            + (starts[perm[s]][1] - targets[s][1]) ** 2
                            for s in range(k_live)
                        ),
                    ),
                )
                assigned_starts = [starts[idx] for idx in best_perm]
            else:
                order = sorted(
                    range(k_live), key=lambda idx: starts[idx][0] * ux + starts[idx][1] * uy
                )
                assigned_starts = [starts[idx] for idx in order]
        else:
            r_init = req_radius if req_radius > 0.0 else rec_min_r
            order = sorted(
                range(k_live),
                key=lambda idx: math.atan2(starts[idx][1], starts[idx][0]) % (2.0 * math.pi),
            )
            assigned_starts = [starts[idx] for idx in order]
            targets = [
                (
                    r_init * math.cos((2.0 * math.pi * float(s)) / float(k_live)),
                    r_init * math.sin((2.0 * math.pi * float(s)) / float(k_live)),
                )
                for s in range(k_live)
            ]

        crossings = 0
        min_corridor = float('inf')
        for a in range(k_live):
            for b in range(a + 1, k_live):
                if _segments_intersect_2d(
                    assigned_starts[a], targets[a], assigned_starts[b], targets[b]
                ):
                    crossings += 1
                d_seg = _min_segment_pair_dist_2d(
                    assigned_starts[a], targets[a], assigned_starts[b], targets[b]
                )
                if d_seg < min_corridor:
                    min_corridor = d_seg

        if crossings > 0 or min_corridor < d_safe * 0.85:
            align_check = make_check(
                CheckStatus.ADVISORY.value,
                round(min_corridor, 3),
                'm',
                f'0 crossings, >= {d_safe:.2f} m',
                'odom',
                f'Floor placement yields {crossings} crossing(s) or tight {min_corridor:.2f} m alignment corridor.',
                'Place drones cleanly in CCW ring / collinear order on floor.',
            )
        else:
            align_check = make_check(
                CheckStatus.NOMINAL.value,
                round(min_corridor, 3),
                'm',
                f'0 crossings, >= {d_safe:.2f} m',
                'odom',
                f'Non-crossing takeoff-to-slot paths verified (min corridor {min_corridor:.2f} m).',
                'None',
            )

    checks = {
        'separation': sep_check,
        'vertical_envelope': vert_check,
        'camera_frustum': fov_check,
        'arena_geofence': geo_check,
        'kinematics_bank': kin_check,
        'slot_alignment': align_check,
    }
    overall = worst_check_status([c['status'] for c in checks.values()])

    return {
        'overall_status': overall,
        'task_mode': 'line_wave' if is_line else (task_norm if is_static else 'circle_wave'),
        'metrics': {
            'num_drones': n_nom,
            'min_separation_m': round(worst_sep, 3) if math.isfinite(worst_sep) else None,
            'offending_pair': offending_pair,
            'recommended_min_radius_m': rec_min_r,
            'recommended_min_spacing_m': rec_min_spacing,
            'recommended_max_amplitude_m': round(rec_a_max, 3),
            'z_min_m': round(z_min, 3),
            'z_max_m': round(z_max, 3),
            'fov_half_x_m': fov['usable_half_x_m'],
            'fov_half_y_m': fov['usable_half_y_m'],
            'fov_margin_x_m': round(margin_x, 3),
            'fov_margin_y_m': round(margin_y, 3),
            'hfov_deg': fov['hfov_deg'],
            'vfov_deg': fov['vfov_deg'],
            'aspect_ratio': fov['aspect_ratio'],
            'geofence_margin_m': round(gf_margin, 3),
            'peak_v_horiz_mps': round(peak_vh, 3),
            'peak_v_vert_mps': round(peak_vv, 3),
            'peak_accel_mps2': round(peak_acc, 3),
            'bank_angle_deg': round(bank_deg, 2),
            'degraded_formations': degraded_summary,
        },
        'checks': checks,
    }


def evaluate_pipeline_edge(
    label: str,
    edge_type: str,
    topic: str,
    publisher_nodes: Sequence[str],
    subscriber_nodes: Sequence[str],
    qos_match: bool,
    qos_summary: str,
    hz: float,
    age_ms: Optional[float],
    single_owner_required: bool = True,
    publishable: bool = True,
    hz_nominal: float = 20.0,
    hz_advisory: float = 10.0,
    age_nominal_ms: float = 150.0,
    age_critical_ms: float = 250.0,
    allow_multiple_publishers: bool = False,
) -> Dict[str, Any]:
    """Audit 4 deterministic ROS 2 pipeline layers (Topology, Single-Owner, QoS, Data-Plane)."""
    pub_list = sorted(set(str(n) for n in publisher_nodes if n))
    sub_list = sorted(set(str(n) for n in subscriber_nodes if n))
    pub_count = len(pub_list)
    sub_count = len(sub_list)

    # Layer 1: Graph Topology
    if pub_count == 0 and edge_type != 'gcs':
        check = make_check(
            CheckStatus.CRITICAL.value,
            0,
            'pubs',
            'pub == 1, sub >= 1',
            'ros_graph',
            f'No publisher active on {topic} (NODE_DOWN / namespace mismatch).',
            f'Start publisher node for {topic}.',
        )
        failure_code = 'NO_PUBLISHER'
    elif sub_count == 0:
        check = make_check(
            CheckStatus.CRITICAL.value,
            0,
            'subs',
            'pub >= 1, sub >= 1',
            'ros_graph',
            f'No subscriber listening on {topic} (BROKEN_PIPE).',
            f'Start downstream subscriber node for {topic}.',
        )
        failure_code = 'BROKEN_PIPE'
    # Layer 2: Single-Owner Lock
    elif single_owner_required and not allow_multiple_publishers and pub_count > 1:
        check = make_check(
            CheckStatus.CRITICAL.value,
            pub_count,
            'pubs',
            'pub == 1 (single owner)',
            'ros_graph',
            f'Split-brain publisher conflict on {topic}: {pub_list}.',
            'Terminate duplicate publisher node so exactly one node owns this topic.',
        )
        failure_code = 'PUB_CONFLICT'
    # Layer 3: QoS Compatibility
    elif not qos_match:
        check = make_check(
            CheckStatus.CRITICAL.value,
            qos_summary,
            'QoS',
            'Compatible Reliability/Durability',
            'ros_graph',
            f'Incompatible pub/sub QoS on {topic} ({qos_summary}) causes silent 0-packet drops.',
            'Align publisher/subscriber Reliability (RELIABLE vs BEST_EFFORT).',
        )
        failure_code = 'QOS_MISMATCH'
    # Layer 4A: Command / Pre-Launch Dormant Edges (NO 0 Hz false alarms!)
    elif edge_type in ('command', 'dormant', 'gcs'):
        if not publishable:
            check = make_check(
                CheckStatus.CRITICAL.value,
                'LOCKED',
                'acl',
                'publishable: true',
                'ros_graph',
                f'Command topic {topic} is not allowlisted for publishing.',
                f'Add {topic} to websocket_server publish_allowlist.',
            )
            failure_code = 'NOT_ALLOWLISTED'
        else:
            check = make_check(
                CheckStatus.NOMINAL.value,
                'READY',
                'cmd',
                'Topology + QoS + Allowlist OK',
                'ros_graph',
                f'Command/dormant edge {topic} wired ({pub_count} pub -> {sub_count} sub, QoS OK).',
                'None',
            )
            failure_code = 'NONE'
    # Layer 4B: Continuous Streaming Edges (Hz + Age)
    else:
        if age_ms is None or age_ms < 0.0 or age_ms > age_critical_ms:
            meas_age = round(age_ms, 1) if age_ms is not None and age_ms >= 0.0 else -1.0
            check = make_check(
                CheckStatus.CRITICAL.value,
                meas_age,
                'ms',
                f'< {age_critical_ms:.0f} ms, >= {hz_nominal:.0f} Hz',
                'data_plane',
                f'Stream {topic} stale (age={meas_age} ms > {age_critical_ms:.0f} ms).',
                f'Verify {pub_list[0] if pub_list else "publisher"} is actively streaming.',
            )
            failure_code = 'STALE_DATA'
        elif hz < hz_advisory:
            check = make_check(
                CheckStatus.CRITICAL.value,
                round(hz, 1),
                'Hz',
                f'>= {hz_nominal:.0f} Hz',
                'data_plane',
                f'Stream {topic} rate {hz:.1f} Hz critically below {hz_advisory:.0f} Hz.',
                'Check CPU load, USB camera bandwidth, or Wi-Fi packet loss.',
            )
            failure_code = 'LOW_RATE'
        elif hz < hz_nominal or age_ms > age_nominal_ms:
            check = make_check(
                CheckStatus.ADVISORY.value,
                round(hz, 1),
                'Hz',
                f'>= {hz_nominal:.0f} Hz, < {age_nominal_ms:.0f} ms',
                'data_plane',
                f'Stream {topic} degraded ({hz:.1f} Hz, age {age_ms:.0f} ms).',
                'Monitor link rate before takeoff.',
            )
            failure_code = 'DEGRADED_RATE'
        else:
            check = make_check(
                CheckStatus.NOMINAL.value,
                round(hz, 1),
                'Hz',
                f'>= {hz_nominal:.0f} Hz, < {age_nominal_ms:.0f} ms',
                'data_plane',
                f'{topic} streaming cleanly at {hz:.1f} Hz (age {age_ms:.0f} ms).',
                'None',
            )
            failure_code = 'NONE'

    return {
        'label': label,
        'edge_type': edge_type,
        'status': check['status'],
        'topic': topic,
        'publisher_nodes': pub_list,
        'subscriber_nodes': sub_list,
        'pub_count': pub_count,
        'sub_count': sub_count,
        'qos_match': bool(qos_match),
        'qos_summary': qos_summary,
        'publishable': bool(publishable),
        'hz': round(float(hz), 1),
        'age_ms': round(float(age_ms), 1) if age_ms is not None and age_ms >= 0.0 else None,
        'failure_code': failure_code,
        'check': check,
    }


class _HysteresisLatch:
    """Requires N consecutive ticks of a BETTER status before clearing a worse status."""

    def __init__(self, required_ticks: int = 3) -> None:
        self.required_ticks = max(1, int(required_ticks))
        self._state: Dict[str, Tuple[str, int]] = {}

    def update(self, key: str, raw_status: str) -> str:
        if raw_status in (CheckStatus.NA.value, CheckStatus.PENDING.value):
            self._state[key] = (raw_status, 0)
            return raw_status
        prev = self._state.get(key)
        if prev is None:
            self._state[key] = (raw_status, 0)
            return raw_status
        cur_status, good_streak = prev
        if cur_status in (CheckStatus.NA.value, CheckStatus.PENDING.value):
            self._state[key] = (raw_status, 0)
            return raw_status

        raw_rank = STATUS_SEVERITY_RANK.get(raw_status, 1)
        cur_rank = STATUS_SEVERITY_RANK.get(cur_status, 1)
        if raw_rank >= cur_rank:
            # Escalate immediately on degradation
            self._state[key] = (raw_status, 0)
            return raw_status

        # De-escalate only after required_ticks consecutive improved samples
        good_streak += 1
        if good_streak >= self.required_ticks:
            self._state[key] = (raw_status, 0)
            return raw_status
        self._state[key] = (cur_status, good_streak)
        return cur_status

    def reset(self) -> None:
        self._state.clear()


class DroneRollingBuffer:
    """Rolling 2.0 s telemetry window per drone."""

    def __init__(self, window_sec: float = 2.0) -> None:
        self.window_sec = max(0.5, float(window_sec))
        self.imu_samples: Deque[Tuple[float, Dict[str, Any]]] = deque(maxlen=400)
        self.odom_samples: Deque[Tuple[float, Dict[str, Any]]] = deque(maxlen=300)
        self.cam_samples: Deque[Tuple[float, Dict[str, Any]]] = deque(maxlen=200)
        self.last_imu_ts: float = 0.0
        self.last_odom_ts: float = 0.0
        self.last_cam_ts: float = 0.0
        self.armed: bool = False
        self.rc_channels: Optional[List[int]] = None
        self.battery_v_latest: Optional[float] = None
        self.battery_status_latched: str = CheckStatus.PENDING.value
        self.has_non_finite: bool = False
        # Extended MagisV2 FC status fields for controller_node comparison (warning-only)
        self.fc_diag_latest: Dict[str, Any] = {}
        self.i2c_history: Deque[Tuple[float, int]] = deque(maxlen=60)

    def prune(self, now_sec: float) -> None:
        cutoff = now_sec - self.window_sec
        while self.imu_samples and self.imu_samples[0][0] < cutoff:
            self.imu_samples.popleft()
        while self.odom_samples and self.odom_samples[0][0] < cutoff:
            self.odom_samples.popleft()
        while self.cam_samples and self.cam_samples[0][0] < cutoff:
            self.cam_samples.popleft()
        while self.i2c_history and self.i2c_history[0][0] < cutoff:
            self.i2c_history.popleft()


class PreFlightValidatorCore:
    """Stateful, ROS-independent Pre-Flight Validation & Motor Clearance Engine."""

    def __init__(
        self,
        config: Optional[Dict[str, Any]] = None,
        profile_id: Optional[str] = None,
        num_drones: Optional[int] = None,
        now_sec: Optional[float] = None,
    ) -> None:
        self.config: Dict[str, Any] = (
            config if config is not None else load_preflight_config()
        )
        default_prof = str(self.config.get('default_profile', 'sim_circular_x3'))
        self.profile_id: str = (
            profile_id
            if profile_id and profile_id in self.config.get('profiles', {})
            else default_prof
        )
        prof = self.profile_cfg
        self.num_drones: int = (
            int(num_drones)
            if num_drones is not None
            else int(prof.get('num_drones', 4))
        )
        self.adapter = UnitNormalizationAdapter(
            self.config.get('unit_normalization', {})
        )
        thresh = self.config.get('thresholds', {})
        self.window_sec: float = float(thresh.get('buffer_window_sec', 2.0))
        self.warmup_sec: float = float(thresh.get('warmup_sec', 2.5))
        self.hysteresis = _HysteresisLatch(int(thresh.get('hysteresis_ticks', 3)))

        self.start_sec: float = float(now_sec) if now_sec is not None else 0.0
        self._clock_initialized: bool = now_sec is not None

        self.configured_tag_size_m: float = float(prof.get('drone_tag_size_m', 0.070))
        self.origin_tag_size_m: float = float(prof.get('origin_tag_size_m', 0.100))
        self.task_mode: str = 'circle_wave'
        self.algo_params: Dict[str, Any] = {
            'num_drones': self.num_drones,
            'd_safe': thresh.get('algo', {}).get('d_safe_m', 0.40),
            'z_base': thresh.get('algo', {}).get('z_base_m', 0.40),
            'amplitude': thresh.get('algo', {}).get('amplitude_m', 0.25),
            't_wave': thresh.get('algo', {}).get('t_wave_s', 6.0),
            't_rot': thresh.get('algo', {}).get('t_rot_s', 12.0),
            'circle_radius': thresh.get('algo', {}).get('circle_radius_m', 0.80),
            'line_spacing': thresh.get('algo', {}).get('line_spacing_m', 0.70),
            'line_axis': thresh.get('algo', {}).get('line_axis', 'X'),
            'delta_x': thresh.get('algo', {}).get('delta_x_m', 0.40),
            'delta_y': thresh.get('algo', {}).get('delta_y_m', 0.0),
            'ceiling_height': thresh.get('algo', {}).get('ceiling_height_m', 3.05),
            'camera_hfov_deg': float(prof.get('camera_hfov_deg', 80.0)),
            'camera_aspect_ratio': float(prof.get('camera_aspect_ratio', 1.3333)),
            'geofence_half_x': thresh.get('algo', {}).get('geofence_half_x_m', 2.0),
            'geofence_half_y': thresh.get('algo', {}).get('geofence_half_y_m', 2.0),
            'geofence_max_z': thresh.get('algo', {}).get('geofence_max_z_m', 2.5),
            'min_floor_z': thresh.get('algo', {}).get('min_floor_z_m', 0.35),
        }

        self.drone_ids: List[str] = build_drone_namespaces(prof, self.num_drones)
        self.buffers: Dict[str, DroneRollingBuffer] = {
            ns: DroneRollingBuffer(self.window_sec) for ns in self.drone_ids
        }
        self.evicted_drones: Set[str] = set()
        self.fsm_state: str = 'WAITING_ODOM'
        self.camera_diag: Optional[Dict[str, Any]] = None
        self.camera_diag_ts: float = 0.0
        self.origin_locked_bool: Optional[bool] = None
        self.origin_locked_ts: float = 0.0

        # Operator clearances & overrides
        self.physical_checks: Dict[str, bool] = {
            'tags_mounted': False,
            'tag_size_verified': False,
            'tag_nose_orientation': False,
            'arena_clear': False,
        }
        self.motor_clearances: Dict[str, str] = {
            ns: CheckStatus.PENDING.value for ns in self.drone_ids
        }
        self.override_history: List[Dict[str, Any]] = []

        # Flight-latch state (freezes stationary floor checks while armed/airborne)
        self.latched: bool = False
        self._latched_drone_checks: Dict[str, Dict[str, Dict[str, Any]]] = {}
        self._latched_swarm_checks: Dict[str, Dict[str, Any]] = {}
        # Operator toggle to bypass camera/odom checks for single-drone No-Cam bench/in-place arming
        self.bypass_localization: bool = False

    @property
    def profile_cfg(self) -> Dict[str, Any]:
        return dict(self.config.get('profiles', {}).get(self.profile_id, {}))

    def _ensure_clock(self, now_sec: float) -> None:
        if not self._clock_initialized:
            self.start_sec = float(now_sec)
            self._clock_initialized = True

    def set_profile(
        self, profile_id: str, num_drones: Optional[int] = None, now_sec: float = 0.0
    ) -> None:
        if profile_id not in self.config.get('profiles', {}):
            return
        self.profile_id = profile_id
        prof = self.profile_cfg
        if num_drones is not None:
            self.num_drones = max(1, min(10, int(num_drones)))
        else:
            self.num_drones = int(prof.get('num_drones', self.num_drones))
        self.configured_tag_size_m = float(prof.get('drone_tag_size_m', 0.070))
        self.origin_tag_size_m = float(prof.get('origin_tag_size_m', 0.100))
        self.algo_params['num_drones'] = self.num_drones
        self.algo_params['camera_hfov_deg'] = float(prof.get('camera_hfov_deg', 80.0))
        self.algo_params['camera_aspect_ratio'] = float(
            prof.get('camera_aspect_ratio', 1.3333)
        )
        self.drone_ids = build_drone_namespaces(prof, self.num_drones)
        self.reset_for_next_flight(now_sec=now_sec, preserve_physical=False)

    def set_num_drones(self, num_drones: int) -> None:
        clamped = max(1, min(10, int(num_drones)))
        if clamped == self.num_drones:
            return
        self.num_drones = clamped
        self.algo_params['num_drones'] = clamped
        self.drone_ids = build_drone_namespaces(self.profile_cfg, clamped)
        for ns in self.drone_ids:
            if ns not in self.buffers:
                self.buffers[ns] = DroneRollingBuffer(self.window_sec)
            if ns not in self.motor_clearances:
                self.motor_clearances[ns] = CheckStatus.PENDING.value

    def reset_for_next_flight(
        self, now_sec: float, preserve_physical: bool = False
    ) -> None:
        self.start_sec = float(now_sec)
        self._clock_initialized = True
        self.latched = False
        self._latched_drone_checks.clear()
        self._latched_swarm_checks.clear()
        self.hysteresis.reset()
        self.evicted_drones.clear()
        self.buffers = {
            ns: DroneRollingBuffer(self.window_sec) for ns in self.drone_ids
        }
        self.motor_clearances = {
            ns: CheckStatus.PENDING.value for ns in self.drone_ids
        }
        if not preserve_physical:
            for key in self.physical_checks:
                self.physical_checks[key] = False

    def ingest_fc_status(
        self, drone_ns: str, raw: Dict[str, Any], now_sec: float
    ) -> None:
        self._ensure_clock(now_sec)
        buf = self.buffers.get(drone_ns)
        if buf is None:
            return
        unit_mode = str(self.profile_cfg.get('unit_mode', 'magis_v2'))
        norm = self.adapter.normalize(unit_mode, raw)
        if not norm.get('valid_finite', False):
            buf.has_non_finite = True
            buf.last_imu_ts = now_sec
            return

        buf.has_non_finite = False
        connected = bool(raw.get('tcp_connected', raw.get('connected', True)))
        if connected:
            buf.imu_samples.append((now_sec, norm))
            buf.last_imu_ts = now_sec
            if norm.get('battery_v') is not None:
                buf.battery_v_latest = float(norm['battery_v'])
            # Auto-invalidate motor clearance if drone picked up / tilted > 25 deg
            inv_tilt = float(
                self.config.get('motors', {}).get('invalidate_tilt_deg', 25.0)
            )
            tilt_mag = math.hypot(
                float(norm['roll_deg']), float(norm['pitch_deg'])
            )
            if (
                tilt_mag > inv_tilt
                and self.motor_clearances.get(drone_ns) == 'PASS'
                and not self.latched
            ):
                self.motor_clearances[drone_ns] = CheckStatus.PENDING.value

        if raw.get('armed') is not None:
            buf.armed = bool(raw['armed'])
        rc = raw.get('rc_channels')
        if isinstance(rc, list) and len(rc) >= 4:
            buf.rc_channels = [int(v) for v in rc]
        # Capture extended MagisV2 diagnostics when present (for advisory controller_node checks)
        for dkey in (
            'active_modes', 'box_names', 'flight_mode_flags', 'i2c_errors',
            'cycle_time_us', 'sensor_mask', 'sensors', 'trim_roll', 'trim_pitch',
            'battery_soc', 'battery_soc_pct', 'battery_warning', 'current_ma',
            'uid', 'pid_hash', 'variant', 'board_name', 'fc_version',
            'fc_rc_echo', 'msp_motor', 'motors', 'status_rx_time',
        ):
            if dkey in raw and raw[dkey] is not None:
                buf.fc_diag_latest[dkey] = raw[dkey]
        if raw.get('i2c_errors') is not None:
            try:
                buf.i2c_history.append((now_sec, int(raw['i2c_errors'])))
            except (TypeError, ValueError):
                pass
        buf.prune(now_sec)

    def ingest_odometry(
        self, drone_ns: str, odom: Dict[str, Any], now_sec: float
    ) -> None:
        self._ensure_clock(now_sec)
        buf = self.buffers.get(drone_ns)
        if buf is None:
            return
        vals = [odom.get('x', 0.0), odom.get('y', 0.0), odom.get('z', 0.0)]
        for v in vals:
            if not math.isfinite(float(v)):
                buf.has_non_finite = True
                return
        qx = float(odom.get('qx', 0.0))
        qy = float(odom.get('qy', 0.0))
        qz = float(odom.get('qz', 0.0))
        qw = float(odom.get('qw', 1.0))
        r_deg, p_deg, y_deg = quaternion_to_euler_deg(qx, qy, qz, qw)
        entry = {
            'x': float(odom.get('x', 0.0)),
            'y': float(odom.get('y', 0.0)),
            'z': float(odom.get('z', 0.0)),
            'vx': float(odom.get('vx', 0.0)),
            'vy': float(odom.get('vy', 0.0)),
            'vz': float(odom.get('vz', 0.0)),
            'roll_deg': r_deg,
            'pitch_deg': p_deg,
            'yaw_deg': wrap_deg_180(y_deg),
        }
        buf.odom_samples.append((now_sec, entry))
        buf.last_odom_ts = now_sec

        # In Gazebo SI profiles without separate FC status, also feed IMU ring from odom
        has_live_raw_imu = bool(
            buf.imu_samples and buf.imu_samples[-1][1].get('has_raw_imu', False)
        )
        if not bool(self.profile_cfg.get('fc_status_required', False)) and not has_live_raw_imu:
            sim_imu = self.adapter.normalize(
                'gazebo_si',
                {
                    'acc_x': odom.get('acc_x', 0.0),
                    'acc_y': odom.get('acc_y', 0.0),
                    'acc_z': odom.get('acc_z', 9.80665),
                    'gyro_x': odom.get('wx', 0.0),
                    'gyro_y': odom.get('wy', 0.0),
                    'gyro_z': odom.get('wz', 0.0),
                    'roll_deg': r_deg,
                    'pitch_deg': p_deg,
                    'yaw_deg': y_deg,
                    'has_raw_imu': False,
                },
            )
            if sim_imu.get('valid_finite'):
                buf.imu_samples.append((now_sec, sim_imu))
                buf.last_imu_ts = now_sec
                inv_tilt = float(
                    self.config.get('motors', {}).get('invalidate_tilt_deg', 25.0)
                )
                if (
                    math.hypot(r_deg, p_deg) > inv_tilt
                    and self.motor_clearances.get(drone_ns) == 'PASS'
                    and not self.latched
                ):
                    self.motor_clearances[drone_ns] = CheckStatus.PENDING.value
        buf.prune(now_sec)

    def ingest_aruco_diagnostics(
        self, diag: Dict[str, Any], now_sec: float
    ) -> None:
        self._ensure_clock(now_sec)
        self.camera_diag = dict(diag)
        self.camera_diag_ts = now_sec
        if 'origin_locked' in diag:
            self.origin_locked_bool = bool(diag['origin_locked'])
            self.origin_locked_ts = now_sec

        detections = diag.get('detections', [])
        if isinstance(detections, list):
            for det in detections:
                if not isinstance(det, dict):
                    continue
                ns = str(det.get('namespace', ''))
                drone_id = det.get('drone_id')
                if ns not in self.buffers and drone_id is not None:
                    cand = f'd{int(drone_id)}'
                    if cand in self.buffers:
                        ns = cand
                    else:
                        cand_x = f'X3_{int(drone_id)}'
                        if cand_x in self.buffers:
                            ns = cand_x
                buf = self.buffers.get(ns)
                if buf is not None and bool(det.get('detected', False)):
                    buf.cam_samples.append((now_sec, dict(det)))
                    buf.last_cam_ts = now_sec
                    buf.prune(now_sec)

    def ingest_origin_locked(self, locked: bool, now_sec: float) -> None:
        self._ensure_clock(now_sec)
        self.origin_locked_bool = bool(locked)
        self.origin_locked_ts = now_sec

    def ingest_swarm_state(self, snap: Dict[str, Any]) -> None:
        if 'fsm_state' in snap:
            self.fsm_state = str(snap['fsm_state'])
        if snap.get('task_mode') in ('hover', 'move_x', 'line_wave', 'circle_wave'):
            self.task_mode = str(snap['task_mode'])
        ev = snap.get('evicted_drones', [])
        if isinstance(ev, list):
            self.evicted_drones = {
                str(item.get('drone_id'))
                for item in ev
                if isinstance(item, dict) and item.get('drone_id')
            }

    def apply_ack(self, payload: Dict[str, Any], now_sec: float) -> Tuple[bool, str]:
        self._ensure_clock(now_sec)
        action = str(payload.get('action', '')).strip().upper()
        if action in ('RESET_FLIGHT', 'RESET_PREFLIGHT'):
            preserve = bool(payload.get('preserve_physical', False))
            self.reset_for_next_flight(now_sec=now_sec, preserve_physical=preserve)
            return True, 'Pre-flight state unlatched and reset for next flight.'

        if action == 'SET_PHYSICAL_CHECKS':
            checks = payload.get('checks', payload)
            if isinstance(checks, dict):
                for key in list(self.physical_checks.keys()):
                    if key in checks:
                        self.physical_checks[key] = bool(checks[key])
            if payload.get('confirm_all') is True:
                for key in self.physical_checks:
                    self.physical_checks[key] = True
            return True, 'Updated physical pre-flight confirmations.'

        if action == 'SET_MOTOR_CLEARANCE':
            status = str(payload.get('status', 'PASS')).strip().upper()
            if status not in ('PASS', 'FAIL', 'PENDING'):
                return False, f'Invalid motor clearance status: {status}'
            if payload.get('all_drones') is True:
                for ns in self.drone_ids:
                    if ns not in self.evicted_drones:
                        self.motor_clearances[ns] = status
                return True, f'Set motor clearance={status} for all active drones.'
            target_ns = str(payload.get('drone_id', '')).strip()
            if target_ns in self.motor_clearances:
                self.motor_clearances[target_ns] = status
                return True, f'Set motor clearance={status} for {target_ns}.'
            return False, f'Unknown drone_id {target_ns} for motor clearance.'

        if action == 'SET_TAG_SIZE':
            if payload.get('drone_tag_size_m') is not None:
                self.configured_tag_size_m = max(
                    0.015, min(0.500, float(payload['drone_tag_size_m']))
                )
            if payload.get('origin_tag_size_m') is not None:
                self.origin_tag_size_m = max(
                    0.015, min(0.500, float(payload['origin_tag_size_m']))
                )
            return True, f'Configured drone tag size set to {self.configured_tag_size_m * 1000.0:.1f} mm.'

        if action == 'UPDATE_ALGO_PARAMS':
            if payload.get('task_mode') in ('hover', 'move_x', 'line_wave', 'circle_wave'):
                self.task_mode = str(payload['task_mode'])
            params = payload.get('params', {})
            if isinstance(params, dict):
                for k, v in params.items():
                    if k in self.algo_params:
                        self.algo_params[k] = v
                if 'num_drones' in params:
                    self.set_num_drones(int(params['num_drones']))
            return True, 'Updated pre-flight algorithm dry-run parameters.'

        if action == 'SET_BYPASS_LOCALIZATION':
            self.bypass_localization = bool(payload.get('enabled', False))
            mode_txt = (
                'ENABLED (No-Cam Arm Mode — localization checks bypassed)'
                if self.bypass_localization
                else 'DISABLED (Full localization checks active)'
            )
            return True, f'Bypass Localization {mode_txt}.'

        if action == 'RECORD_OVERRIDE':
            rec = {
                'timestamp': now_sec,
                'command': str(payload.get('command', 'ARM')),
                'warnings': payload.get('warnings', []),
                'operator_ack': bool(payload.get('acknowledged', True)),
            }
            self.override_history.append(rec)
            return True, f'Recorded PREFLIGHT_OVERRIDE for {rec["command"]}.'

        return False, f'Unsupported preflight_ack action: {action}'

    def _evaluate_single_drone(
        self, ns: str, now_sec: float
    ) -> Tuple[Dict[str, Dict[str, Any]], Optional[float]]:
        prof = self.profile_cfg
        thresh = self.config.get('thresholds', {})
        imu_t = thresh.get('imu', {})
        bat_t = thresh.get('battery', {})
        rc_t = thresh.get('rc', {})
        min_frozen = int(thresh.get('min_frozen_samples', 50))
        inv_stale_ms = float(
            self.config.get('motors', {}).get('invalidate_stale_ms', 1500.0)
        )

        buf = self.buffers[ns]
        buf.prune(now_sec)

        fc_req = bool(prof.get('fc_status_required', False))
        bat_req = bool(prof.get('battery_required', False))
        rc_req = bool(prof.get('rc_neutral_required', False))

        rc_armed = bool(
            isinstance(buf.rc_channels, list)
            and len(buf.rc_channels) >= 8
            and int(buf.rc_channels[7]) >= 1400
        )
        z_cur = float(buf.odom_samples[-1][1]['z']) if buf.odom_samples else 0.0
        is_in_flight = bool(buf.armed or rc_armed or z_cur > 0.18 or self.latched)

        # 1. Comms Heartbeat
        primary_ts = (
            buf.last_imu_ts
            if (fc_req or (self.bypass_localization and buf.last_imu_ts > 0.0))
            else max(buf.last_odom_ts, buf.last_imu_ts)
        )
        age_ms = (now_sec - primary_ts) * 1000.0 if primary_ts > 0.0 else -1.0
        if age_ms < 0.0 or age_ms > inv_stale_ms:
            if self.motor_clearances.get(ns) == 'PASS' and not is_in_flight and primary_ts > 0.0:
                self.motor_clearances[ns] = CheckStatus.PENDING.value

        if age_ms < 0.0:
            comms_check = make_check(
                CheckStatus.CRITICAL.value,
                'OFFLINE',
                'ms',
                '< 250 ms',
                'fc_status' if fc_req else 'odom',
                f'No telemetry received from {ns}.',
                f'Power on {ns} and verify ROS topic / Wi-Fi link.',
            )
        elif age_ms > 300.0:
            comms_check = make_check(
                CheckStatus.CRITICAL.value,
                round(age_ms, 1),
                'ms',
                '< 300 ms',
                'fc_status' if fc_req else 'odom',
                f'Telemetry stale on {ns} ({age_ms:.0f} ms > 300 ms).',
                'Check Wi-Fi TCP socket or overhead camera tracking.',
            )
        elif age_ms > 150.0:
            comms_check = make_check(
                CheckStatus.ADVISORY.value,
                round(age_ms, 1),
                'ms',
                '< 150 ms',
                'fc_status' if fc_req else 'odom',
                f'Elevated telemetry latency ({age_ms:.0f} ms).',
                'Reduce Wi-Fi contention or verify router RSSI.',
            )
        else:
            comms_check = make_check(
                CheckStatus.NOMINAL.value,
                round(age_ms, 1),
                'ms',
                '< 150 ms',
                'fc_status' if fc_req else 'odom',
                f'Fresh link ({age_ms:.0f} ms).',
                'None',
            )

        if buf.has_non_finite:
            nan_check = make_check(
                CheckStatus.CRITICAL.value,
                'NaN/Inf',
                'err',
                'Finite IEEE-754',
                'imu',
                f'Non-finite NaN/Inf sensor value detected on {ns}!',
                'Reboot flight controller and inspect IMU bus.',
            )
            return {
                'comms_heartbeat': comms_check,
                'imu_level': nan_check,
                'imu_gravity_gyro': nan_check,
                'cam_imu_skew': make_check(CheckStatus.PENDING.value, 'N/A', 'deg', '<= 10 deg', 'cam+imu', 'Blocked by NaN IMU.', 'Fix IMU.'),
                'yaw_stability': nan_check,
                'battery_1s': make_check(CheckStatus.NA.value if not bat_req else CheckStatus.PENDING.value, 'N/A', 'V', '>= 3.90 V', 'fc_status', 'Pending.', 'None'),
                'floor_fov_margin': make_check(CheckStatus.PENDING.value, 'N/A', '%', 'Inner 80%', 'camera', 'Pending.', 'None'),
                'rc_neutral': make_check(CheckStatus.NA.value if not rc_req else CheckStatus.PENDING.value, 'N/A', 'us', '1500+-10', 'rc', 'Pending.', 'None'),
                'fc_modes': make_check(CheckStatus.NA.value, 'N/A', 'mode', 'ANGLE only', 'fc_status', 'Pending.', 'None'),
                'i2c_bus': make_check(CheckStatus.NA.value, 'N/A', 'err', 'Advisory only', 'fc_status', 'Pending.', 'None'),
                'fc_sensors_loop': make_check(CheckStatus.NA.value, 'N/A', 'us', '<= 4500 us', 'fc_status', 'Pending.', 'None'),
                'bms_health': make_check(CheckStatus.NA.value, 'N/A', '%', 'SoC >= 25%', 'fc_status', 'Pending.', 'None'),
                'motors_idle': make_check(CheckStatus.NA.value, 'N/A', 'us', '<= 1050 us', 'fc_status', 'Pending.', 'None'),
                'rc_loopback': make_check(CheckStatus.NA.value, 'N/A', 'us', 'Echo match', 'fc_status', 'Pending.', 'None'),
                'floor_z_zero': make_check(CheckStatus.NA.value, 'N/A', 'm', '|z| <= 0.12 m', 'odom', 'Pending.', 'None'),
            }, None

        imu_list = [s[1] for s in buf.imu_samples]
        cam_list = [s[1] for s in buf.cam_samples]

        # 2. Primary IMU Flat-Surface Check
        if not imu_list:
            level_check = make_check(
                CheckStatus.PENDING.value,
                None,
                'deg',
                f'<= {imu_t.get("tilt_nominal_deg", 3.0):.1f} deg',
                'imu',
                f'Awaiting IMU attitude samples for {ns}.',
                'Place drone flat on arena floor.',
            )
            imu_roll_mean = 0.0
            imu_pitch_mean = 0.0
            imu_tilt_deg = 0.0
        else:
            imu_roll_mean = float(np.mean([x['roll_deg'] for x in imu_list]))
            imu_pitch_mean = float(np.mean([x['pitch_deg'] for x in imu_list]))
            imu_tilt_deg = math.hypot(imu_roll_mean, imu_pitch_mean)
            t_nom = float(imu_t.get('tilt_nominal_deg', 3.0))
            t_adv = float(imu_t.get('tilt_advisory_deg', 7.0))
            if imu_tilt_deg <= t_nom:
                raw_st = CheckStatus.NOMINAL.value
                reason = f'Level on floor (R={imu_roll_mean:+.1f} deg, P={imu_pitch_mean:+.1f} deg).'
                act = 'None'
            elif imu_tilt_deg <= t_adv:
                raw_st = CheckStatus.ADVISORY.value
                reason = f'Moderate floor tilt {imu_tilt_deg:.1f} deg (R={imu_roll_mean:+.1f}, P={imu_pitch_mean:+.1f}).'
                act = 'Check landing pad / battery wire under frame or run Acc Calibration.'
            else:
                raw_st = CheckStatus.CRITICAL.value
                reason = f'Excessive surface tilt {imu_tilt_deg:.1f} deg > {t_adv:.1f} deg!'
                act = 'Place drone on a level surface and recalibrate accelerometer.'
            st = raw_st if is_in_flight else self.hysteresis.update(f'{ns}:imu_level', raw_st)
            level_check = make_check(
                st,
                round(imu_tilt_deg, 2),
                'deg',
                f'<= {t_nom:.1f} deg',
                'imu',
                reason,
                act,
            )

        # 3. IMU Gravity Norm, Gyro Bias/Noise & Frozen-Bus Guard
        if not imu_list:
            grav_check = make_check(
                CheckStatus.PENDING.value,
                None,
                'm/s^2',
                '9.81 +- 0.30 m/s^2',
                'imu',
                'Awaiting IMU accelerometer & gyroscope samples.',
                'Wait for telemetry.',
            )
        else:
            acc_norms = np.array([x['acc_norm_mps2'] for x in imu_list], dtype=float)
            gx_arr = np.array([x['gyro_dps'][0] for x in imu_list], dtype=float)
            gy_arr = np.array([x['gyro_dps'][1] for x in imu_list], dtype=float)
            gz_arr = np.array([x['gyro_dps'][2] for x in imu_list], dtype=float)

            acc_err = abs(float(np.mean(acc_norms)) - self.adapter.gravity_mps2)
            gyro_bias = float(
                max(abs(np.mean(gx_arr)), abs(np.mean(gy_arr)), abs(np.mean(gz_arr)))
            )
            gyro_std = float(
                max(np.std(gx_arr), np.std(gy_arr), np.std(gz_arr))
            )
            has_raw_imu = bool(imu_list[-1].get('has_raw_imu', False))
            frozen_bus = (
                has_raw_imu
                and len(imu_list) >= min_frozen
                and float(np.std(acc_norms)) <= 1e-9
                and gyro_std <= 1e-9
            )

            a_nom = float(imu_t.get('accel_norm_tol_nominal_mps2', 0.30))
            a_adv = float(imu_t.get('accel_norm_tol_advisory_mps2', 0.60))
            gb_nom = float(imu_t.get('gyro_bias_nominal_dps', 1.5))
            gb_adv = float(imu_t.get('gyro_bias_advisory_dps', 5.0))
            gs_nom = float(imu_t.get('gyro_std_nominal_dps', 2.0))
            gs_adv = float(imu_t.get('gyro_std_advisory_dps', 6.0))

            if frozen_bus:
                raw_st = CheckStatus.CRITICAL.value
                reason = f'Frozen IMU register bus detected (std == 0 over {len(imu_list)} frames).'
                act = 'Power-cycle Primus V5 flight controller.'
            elif acc_err > a_adv or gyro_bias > gb_adv or gyro_std > gs_adv:
                raw_st = CheckStatus.CRITICAL.value
                reason = f'IMU out of bounds (|a|-g={acc_err:.2f} m/s^2, gyro_bias={gyro_bias:.2f} dps, std={gyro_std:.2f} dps).'
                act = 'Hold drone completely stationary on floor and recalibrate IMU.'
            elif acc_err > a_nom or gyro_bias > gb_nom or gyro_std > gs_nom:
                raw_st = CheckStatus.ADVISORY.value
                reason = f'Slight IMU vibration/bias (|a|-g={acc_err:.2f} m/s^2, gyro_bias={gyro_bias:.2f} dps).'
                act = 'Ensure floor is vibration-free.'
            else:
                raw_st = CheckStatus.NOMINAL.value
                reason = f'Gravity norm {float(np.mean(acc_norms)):.2f} m/s^2, gyro bias {gyro_bias:.2f} dps.'
                act = 'None'
            st = raw_st if is_in_flight else self.hysteresis.update(f'{ns}:imu_grav', raw_st)
            grav_check = make_check(
                st,
                round(acc_err, 3),
                'm/s^2',
                f'|a-g|<={a_nom:.2f}, gyro<={gb_nom:.1f}dps',
                'imu',
                reason,
                act,
            )

        # 4. Secondary Camera-vs-IMU Tilt Skew Check (Advisory Only)
        if not cam_list:
            if buf.odom_samples:
                skew_check = make_check(
                    CheckStatus.ADVISORY.value
                    if self.camera_diag is None
                    else CheckStatus.CRITICAL.value,
                    'Fallback' if self.camera_diag is None else 'Tag Lost',
                    'deg',
                    f'<= {imu_t.get("cam_imu_skew_nominal_deg", 10.0):.0f} deg',
                    'camera',
                    'Using odometry fallback (/aruco/diagnostics not active).'
                    if self.camera_diag is None
                    else f'ArUco tag for {ns} not currently locked by overhead camera.',
                    'Verify marker visibility.' if self.camera_diag is not None else 'None',
                )
            else:
                skew_check = make_check(
                    CheckStatus.PENDING.value,
                    None,
                    'deg',
                    '<= 10.0 deg',
                    'camera',
                    'Awaiting camera tag detection.',
                    'Place tagged drone inside overhead camera view.',
                )
        else:
            cam_r = float(np.mean([float(c.get('cam_roll_deg', 0.0)) for c in cam_list]))
            cam_p = float(np.mean([float(c.get('cam_pitch_deg', 0.0)) for c in cam_list]))
            cam_tilt = math.hypot(cam_r, cam_p)
            skew_deg = abs(cam_tilt - imu_tilt_deg)
            sk_nom = float(imu_t.get('cam_imu_skew_nominal_deg', 10.0))
            sk_adv = float(imu_t.get('cam_imu_skew_advisory_deg', 20.0))
            if skew_deg <= sk_nom:
                skew_check = make_check(
                    CheckStatus.NOMINAL.value,
                    round(skew_deg, 2),
                    'deg',
                    f'<= {sk_nom:.1f} deg',
                    'cam+imu',
                    f'Tag plane agrees with IMU (skew {skew_deg:.1f} deg).',
                    'None',
                )
            else:
                # Never CRITICAL for solvePnP corner jitter — strictly ADVISORY per spec!
                skew_check = make_check(
                    CheckStatus.ADVISORY.value,
                    round(skew_deg, 2),
                    'deg',
                    f'<= {sk_nom:.1f} deg (warn {sk_adv:.0f})',
                    'cam+imu',
                    f'Camera-vs-IMU tilt skew {skew_deg:.1f} deg suggests tilted/peeling sticker or lens edge.',
                    'Press ArUco plate flat onto top frame.',
                )

        # 5. Yaw Stability & Wrapped Camera-IMU Yaw Offset
        yaw_offset_deg: Optional[float] = None
        if not imu_list and not buf.odom_samples:
            yaw_check = make_check(
                CheckStatus.PENDING.value,
                None,
                'deg',
                f'sigma <= {imu_t.get("yaw_sigma_nominal_deg", 2.0):.1f} deg',
                'imu+cam',
                'Awaiting heading samples.',
                'Wait for IMU/Odom stream.',
            )
        else:
            imu_yaws = [x['yaw_deg'] for x in imu_list] if imu_list else [o[1]['yaw_deg'] for o in buf.odom_samples]
            imu_yaw_mean, imu_yaw_std = circular_mean_and_std_deg(imu_yaws)
            cam_yaw_std = 0.0
            if cam_list:
                cam_yaws = [float(c.get('cam_yaw_deg', 0.0)) for c in cam_list]
                cam_yaw_mean, cam_yaw_std = circular_mean_and_std_deg(cam_yaws)
                yaw_offset_deg = round(wrap_deg_180(cam_yaw_mean - imu_yaw_mean), 2)
            elif buf.odom_samples and imu_list:
                odom_yaws = [o[1]['yaw_deg'] for o in buf.odom_samples]
                odom_yaw_mean, cam_yaw_std = circular_mean_and_std_deg(odom_yaws)
                yaw_offset_deg = round(wrap_deg_180(odom_yaw_mean - imu_yaw_mean), 2)

            worst_yaw_std = max(imu_yaw_std, cam_yaw_std)
            ys_nom = float(imu_t.get('yaw_sigma_nominal_deg', 2.0))
            ys_adv = float(imu_t.get('yaw_sigma_advisory_deg', 5.0))
            offset_note = (
                f', offset={yaw_offset_deg:+.1f} deg'
                if yaw_offset_deg is not None
                else ''
            )
            if worst_yaw_std <= ys_nom:
                raw_st = CheckStatus.NOMINAL.value
                reason = f'Heading stable (sigma={worst_yaw_std:.2f} deg{offset_note}).'
                act = 'None'
            elif worst_yaw_std <= ys_adv:
                raw_st = CheckStatus.ADVISORY.value
                reason = f'Moderate heading jitter (sigma={worst_yaw_std:.2f} deg{offset_note}).'
                act = 'Wait for gyro bias settle and check tag glare.'
            else:
                raw_st = CheckStatus.CRITICAL.value
                reason = f'Unstable heading drift (sigma={worst_yaw_std:.2f} deg > {ys_adv:.1f} deg{offset_note}).'
                act = 'Hold drone stationary and inspect yaw gyro / marker lock.'
            st = raw_st if is_in_flight else self.hysteresis.update(f'{ns}:yaw_stab', raw_st)
            yaw_check = make_check(
                st,
                round(worst_yaw_std, 2),
                'deg',
                f'sigma <= {ys_nom:.1f} deg',
                'imu+cam',
                reason,
                act,
            )

        # 6. 1S LiPo Battery Voltage (LIVE in flight with load-sag compensation; 0.03 V hysteresis on ground)
        if not bat_req and buf.battery_v_latest is None:
            bat_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'V',
                'Sim Mode',
                'sim',
                'Simulated vehicle (no physical 1S LiPo required).',
                'None',
            )
        elif buf.battery_v_latest is None:
            bat_check = make_check(
                CheckStatus.CRITICAL.value if age_ms >= 0.0 else CheckStatus.PENDING.value,
                None,
                'V',
                f'>= {bat_t.get("nominal_v", 3.90):.2f} V',
                'fc_status',
                'No battery voltage telemetry received.',
                'Connect charged 1S LiPo (>= 3.90 V).',
            )
        elif is_in_flight:
            v_now = float(buf.battery_v_latest)
            v_nom = float(bat_t.get('in_flight_nominal_v', 3.68))
            v_crit = float(bat_t.get('in_flight_critical_v', 3.52))
            if v_now < v_crit:
                b_st = CheckStatus.CRITICAL.value
                reason = f'CRITICAL IN-FLIGHT LOW BATTERY ({v_now:.2f} V < {v_crit:.2f} V under load)!'
                act = 'Trigger SAFE LAND immediately (/dN_land or Land All) before brownout!'
            elif v_now < v_nom:
                b_st = CheckStatus.ADVISORY.value
                reason = f'In-flight 1S LiPo sag ({v_now:.2f} V < {v_nom:.2f} V under load) — prepare to land.'
                act = 'Finish maneuver and initiate Safe Land soon.'
            else:
                b_st = CheckStatus.NOMINAL.value
                reason = f'In-flight 1S LiPo healthy under load ({v_now:.2f} V).'
                act = 'None'
            bat_check = make_check(
                b_st,
                round(v_now, 2),
                'V',
                f'>= {v_nom:.2f} V (crit < {v_crit:.2f} V)',
                'fc_status',
                reason,
                act,
            )
        else:
            v_now = float(buf.battery_v_latest)
            v_nom = float(bat_t.get('nominal_v', 3.90))
            v_adv = float(bat_t.get('advisory_v', 3.75))
            v_hys = float(bat_t.get('hysteresis_v', 0.03))
            prev_bat = buf.battery_status_latched

            if prev_bat == CheckStatus.CRITICAL.value:
                eff_adv = v_adv + v_hys
                eff_nom = v_nom + v_hys
            elif prev_bat == CheckStatus.ADVISORY.value:
                eff_adv = v_adv
                eff_nom = v_nom + v_hys
            else:
                eff_adv = v_adv
                eff_nom = v_nom

            if v_now < eff_adv:
                b_st = CheckStatus.CRITICAL.value
                reason = f'1S LiPo {v_now:.2f} V critically low (< {v_adv:.2f} V load-sag risk).'
                act = 'Swap in a freshly charged 1S 600 mAh LiPo before flight.'
            elif v_now < eff_nom:
                b_st = CheckStatus.ADVISORY.value
                reason = f'1S LiPo {v_now:.2f} V partially depleted (< {v_nom:.2f} V).'
                act = 'Recommended to charge above 3.95 V for full wave endurance.'
            else:
                b_st = CheckStatus.NOMINAL.value
                reason = f'Healthy 1S LiPo resting voltage ({v_now:.2f} V).'
                act = 'None'
            buf.battery_status_latched = b_st
            bat_check = make_check(
                b_st,
                round(v_now, 2),
                'V',
                f'>= {v_nom:.2f} V',
                'fc_status',
                reason,
                act,
            )

        # 7. Floor Inner-80% FOV Margin
        if cam_list:
            latest_cam = cam_list[-1]
            in_80 = bool(latest_cam.get('in_inner_80_fov', True))
            if in_80:
                fov_m_check = make_check(
                    CheckStatus.NOMINAL.value,
                    'Inner 80%',
                    'fov',
                    'Inside inner 80%',
                    'camera',
                    f'{ns} sits comfortably inside inner 80% camera frame.',
                    'None',
                )
            else:
                fov_m_check = make_check(
                    CheckStatus.ADVISORY.value,
                    'Outer 20%',
                    'fov',
                    'Inside inner 80%',
                    'camera',
                    f'{ns} is near outer 10-20% lens border on floor (climb may clip frame).',
                    'Move drone closer to arena center.',
                )
        elif buf.odom_samples:
            od = buf.odom_samples[-1][1]
            fov_floor = compute_rectangular_fov_half_spans(
                ceiling_height_m=float(self.algo_params['ceiling_height']),
                z_eval_m=max(0.0, float(od['z'])),
                camera_hfov_deg=float(self.algo_params['camera_hfov_deg']),
                aspect_ratio=float(self.algo_params['camera_aspect_ratio']),
                fov_margin_m=0.0,
                num_drones=self.num_drones,
            )
            rx = abs(float(od['x'])) / max(1e-3, fov_floor['raw_half_x_m'])
            ry = abs(float(od['y'])) / max(1e-3, fov_floor['raw_half_y_m'])
            ratio = max(rx, ry)
            if ratio > 1.0:
                fov_m_check = make_check(
                    CheckStatus.CRITICAL.value,
                    round(ratio * 100.0, 1),
                    '%',
                    '<= 80% span',
                    'odom',
                    f'{ns} floor pose exceeds overhead camera frustum ({ratio * 100.0:.0f}%).',
                    'Move drone inside overhead camera footprint.',
                )
            elif ratio > 0.80:
                fov_m_check = make_check(
                    CheckStatus.ADVISORY.value,
                    round(ratio * 100.0, 1),
                    '%',
                    '<= 80% span',
                    'odom',
                    f'{ns} sits in outer 20% border of camera frustum ({ratio * 100.0:.0f}%).',
                    'Center drone closer to origin.',
                )
            else:
                fov_m_check = make_check(
                    CheckStatus.NOMINAL.value,
                    round(ratio * 100.0, 1),
                    '%',
                    '<= 80% span',
                    'odom',
                    f'{ns} inside inner 80% floor FOV ({ratio * 100.0:.0f}%).',
                    'None',
                )
        else:
            fov_m_check = make_check(
                CheckStatus.PENDING.value,
                None,
                '%',
                '<= 80% span',
                'camera',
                'Awaiting floor position.',
                'Verify camera tracking.',
            )

        # 8. RC Neutral Trim & Disarmed Idle Check
        if not rc_req and buf.rc_channels is None:
            rc_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'us',
                'Sim Twist Mode',
                'sim',
                'Gazebo velocity mode (MSP RC neutral check N/A).',
                'None',
            )
        elif buf.rc_channels is None:
            rc_check = make_check(
                CheckStatus.PENDING.value,
                None,
                'us',
                'R/P/Y 1500+-10, T<=1050',
                'rc',
                'Awaiting outbound RC command state.',
                'Start controller/PlutoNode.',
            )
        else:
            r_pwm, p_pwm, t_pwm, y_pwm = buf.rc_channels[:4]
            max_stick_dev = max(abs(r_pwm - 1500), abs(p_pwm - 1500), abs(y_pwm - 1500))
            tol_nom = int(rc_t.get('neutral_tol_nominal', 10))
            tol_adv = int(rc_t.get('neutral_tol_advisory', 25))
            t_idle_max = int(rc_t.get('idle_throttle_max', 1050))
            if t_pwm > t_idle_max or max_stick_dev > tol_adv:
                rc_check = make_check(
                    CheckStatus.CRITICAL.value,
                    t_pwm if t_pwm > t_idle_max else 1500 + max_stick_dev,
                    'us',
                    f'R/P/Y 1500+-{tol_nom}, T<={t_idle_max}',
                    'rc',
                    f'Non-neutral pre-arm RC (R={r_pwm}, P={p_pwm}, Y={y_pwm}, T={t_pwm}) risks flip on arm!',
                    'Reset controller setpoints so throttle <= 1050 and R/P/Y = 1500.',
                )
            elif max_stick_dev > tol_nom:
                rc_check = make_check(
                    CheckStatus.ADVISORY.value,
                    1500 + max_stick_dev,
                    'us',
                    f'1500 +- {tol_nom} us',
                    'rc',
                    f'Slight RC trim offset ({max_stick_dev} us from 1500).',
                    'Verify controller neutral trim.',
                )
            else:
                rc_check = make_check(
                    CheckStatus.NOMINAL.value,
                    1500,
                    'us',
                    f'1500 +- {tol_nom} us, T<={t_idle_max}',
                    'rc',
                    f'RC neutral & idle throttle verified (T={t_pwm} us).',
                    'None',
                )

        # 9-12. Extended MagisV2 / controller_node Requirement Checks (Strictly ADVISORY / Non-Blocking)
        mag_t = thresh.get('fc_magis', {})
        fdiag = buf.fc_diag_latest

        # 9. Controller-Node Flight Mode & AUX Match (ANGLE only; BARO/HEADFREE/MAG OFF)
        forbidden_modes = {
            str(m).upper()
            for m in mag_t.get(
                'forbidden_modes',
                ['BARO', 'HEADFREE', 'MAG', 'DEVMODE', 'GPS HOME', 'GPS HOLD'],
            )
        }
        active_modes = fdiag.get('active_modes')
        has_mode_info = isinstance(active_modes, list) and (
            len(active_modes) > 0 or bool(fdiag.get('box_names'))
        )
        has_aux_info = isinstance(buf.rc_channels, list) and len(buf.rc_channels) >= 8 and fc_req
        if not fc_req and not has_mode_info:
            fc_modes_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'mode',
                'Hardware MagisV2 Only',
                'sim',
                'MagisV2 flight mode & AUX verification N/A in simulation.',
                'None',
            )
        elif not has_mode_info:
            fc_modes_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'mode',
                'ANGLE only (AUX1=2000, AUX2/3=1000)',
                'fc_status',
                'Awaiting MagisV2 active_modes / box_names telemetry.',
                'None',
            )
        else:
            mode_issues: List[str] = []
            modes_upper = [str(m).upper() for m in (active_modes or [])]
            bad_modes = [m for m in modes_upper if m in forbidden_modes]
            if bad_modes:
                mode_issues.append(f'Active modes conflict with controller_node: {", ".join(bad_modes)}')
            if has_aux_info and buf.rc_channels is not None:
                a1, a2, a3 = buf.rc_channels[4], buf.rc_channels[5], buf.rc_channels[6]
                if a1 < int(mag_t.get('expected_aux1_min', 1800)):
                    mode_issues.append(f'AUX1={a1} (<1800 may enable HEADFREE/MAG)')
                if a2 > int(mag_t.get('expected_aux2_max', 1300)):
                    mode_issues.append(f'AUX2={a2} (>1300 may enable DevMode)')
                if a3 > int(mag_t.get('expected_aux3_max', 1300)):
                    mode_issues.append(f'AUX3={a3} (>1300 may enable BARO)')
            mode_summary = ','.join(modes_upper) if modes_upper else 'AUX-OK'
            if mode_issues:
                fc_modes_check = make_check(
                    CheckStatus.ADVISORY.value,
                    mode_summary,
                    'mode',
                    'ANGLE only (BARO/HEADFREE OFF)',
                    'fc_status',
                    f'Controller requirement warning: {"; ".join(mode_issues)}.',
                    'Ensure trajectory_controller sends AUX1=2000, AUX2=1000, AUX3=1000 (advisory — arming allowed).',
                )
            else:
                fc_modes_check = make_check(
                    CheckStatus.NOMINAL.value,
                    mode_summary,
                    'mode',
                    'ANGLE only (BARO/HEADFREE OFF)',
                    'fc_status',
                    f'Flight modes & AUX channels match controller_node requirements ({mode_summary}).',
                    'None',
                )

        # 10. I2C Bus Counter — STRICTLY ADVISORY / WARNING ONLY (never blocks arming!)
        # Primus V5 / Pluto 1.2 commonly reports ~5000 baseline i2c_errors while flying normally.
        if not fc_req and fdiag.get('i2c_errors') is None:
            i2c_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'err',
                'Hardware MagisV2 Only',
                'sim',
                'I2C bus counter N/A in simulation.',
                'None',
            )
        elif fdiag.get('i2c_errors') is None:
            i2c_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'err',
                'Advisory monitor',
                'fc_status',
                'No MSP_STATUS i2c_errors reported yet.',
                'None',
            )
        else:
            i2c_cnt = int(fdiag['i2c_errors'])
            i2c_warn_cnt = int(mag_t.get('i2c_warn_count', 30))
            i2c_warn_rate = float(mag_t.get('i2c_warn_rate_per_sec', 10.0))
            i2c_rate = 0.0
            if len(buf.i2c_history) >= 2:
                t0, c0 = buf.i2c_history[0]
                t1, c1 = buf.i2c_history[-1]
                dt_i2c = max(1e-3, t1 - t0)
                if dt_i2c >= 0.25:
                    i2c_rate = max(0.0, (c1 - c0) / dt_i2c)
            if i2c_rate > i2c_warn_rate:
                i2c_check = make_check(
                    CheckStatus.ADVISORY.value,
                    i2c_cnt,
                    'err',
                    f'Advisory (<= {i2c_warn_cnt}, d/dt <= {i2c_warn_rate:.0f}/s)',
                    'fc_status',
                    f'I2C counter active: {i2c_cnt} ({i2c_rate:.1f}/s) — advisory only (arming not blocked).',
                    'Monitor IMU/baro bus; Primus V5 often flies fine with nonzero i2c_errors unless IMU freezes.',
                )
            elif i2c_cnt > i2c_warn_cnt:
                i2c_check = make_check(
                    CheckStatus.ADVISORY.value,
                    i2c_cnt,
                    'err',
                    f'Advisory (<= {i2c_warn_cnt})',
                    'fc_status',
                    f'Elevated baseline i2c_errors={i2c_cnt} (rate {i2c_rate:.1f}/s). Warning only — Primus V5 commonly reports ~5000 while flying normally.',
                    'No action required if IMU/attitude streams remain responsive.',
                )
            else:
                i2c_check = make_check(
                    CheckStatus.NOMINAL.value,
                    i2c_cnt,
                    'err',
                    f'<= {i2c_warn_cnt}',
                    'fc_status',
                    f'I2C bus clean (i2c_errors={i2c_cnt}, rate {i2c_rate:.1f}/s).',
                    'None',
                )

        # 11. FC Loop Cycle Time, Onboard Sensors & EEPROM Trim (Advisory Only)
        cyc_us = fdiag.get('cycle_time_us')
        sensors_dict = fdiag.get('sensors')
        t_roll = fdiag.get('trim_roll')
        t_pitch = fdiag.get('trim_pitch')
        has_loop_diag = (
            (cyc_us is not None and int(cyc_us) > 0)
            or isinstance(sensors_dict, dict)
            or t_roll is not None
        )
        if not fc_req and not has_loop_diag:
            fc_loop_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'us',
                'Hardware MagisV2 Only',
                'sim',
                'FC cycle time & EEPROM trim check N/A in simulation.',
                'None',
            )
        elif not has_loop_diag:
            fc_loop_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'us',
                '<= 4500 us',
                'fc_status',
                'Awaiting MSP_STATUS / MSP_ACC_TRIM diagnostics.',
                'None',
            )
        else:
            loop_warns: List[str] = []
            cyc_val = int(cyc_us) if cyc_us is not None else 0
            cyc_lim = int(mag_t.get('cycle_time_warn_us', 4500))
            trim_lim = int(mag_t.get('trim_warn_max', 80))
            if cyc_val > cyc_lim:
                loop_warns.append(f'cycle_time={cyc_val} us > {cyc_lim} us')
            if isinstance(sensors_dict, dict) and not sensors_dict.get('ACC', True):
                loop_warns.append('ACC sensor bit absent')
            if t_roll is not None and t_pitch is not None:
                if max(abs(int(t_roll)), abs(int(t_pitch))) > trim_lim:
                    loop_warns.append(f'EEPROM trim ({t_roll}, {t_pitch}) > +-{trim_lim}')
            if loop_warns:
                fc_loop_check = make_check(
                    CheckStatus.ADVISORY.value,
                    cyc_val if cyc_val > 0 else 'WARN',
                    'us',
                    f'<= {cyc_lim} us, trim <= {trim_lim}',
                    'fc_status',
                    f'FC diagnostics warning: {"; ".join(loop_warns)}.',
                    'Check board load or run disarmed ACC calibration (/dN_calibrate_acc).',
                )
            else:
                trim_txt = f', trim=({t_roll},{t_pitch})' if t_roll is not None else ''
                fc_loop_check = make_check(
                    CheckStatus.NOMINAL.value,
                    cyc_val if cyc_val > 0 else 'OK',
                    'us',
                    f'<= {cyc_lim} us',
                    'fc_status',
                    f'FC loop healthy ({cyc_val} us{trim_txt}).',
                    'None',
                )

        # 12. MagisV2 BMS SoC, Firmware Battery Warning & Disarmed Idle Current (Advisory Only)
        b_soc = fdiag.get('battery_soc_pct', fdiag.get('battery_soc'))
        b_warn = fdiag.get('battery_warning')
        curr_ma = fdiag.get('current_ma')
        has_bms = fc_req and (b_soc is not None or b_warn is not None or curr_ma is not None)
        if not has_bms:
            bms_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                '%',
                'Hardware BMS Only',
                'sim' if not fc_req else 'fc_status',
                'MagisV2 BMS extended telemetry N/A.',
                'None',
            )
        else:
            bms_warns: List[str] = []
            soc_lim = int(mag_t.get('bms_soc_warn_pct', 25))
            curr_lim = int(mag_t.get('bms_idle_current_warn_ma', 450))
            if b_soc is not None and int(b_soc) > 0 and int(b_soc) < soc_lim:
                bms_warns.append(f'BMS SoC {int(b_soc)}% < {soc_lim}%')
            if b_warn is not None and int(b_warn) > 0:
                bms_warns.append(f'FC battery_warning={int(b_warn)}')
            if curr_ma is not None and not buf.armed and int(curr_ma) > curr_lim:
                bms_warns.append(f'Disarmed draw {int(curr_ma)} mA > {curr_lim} mA')
            val_disp = int(b_soc) if b_soc is not None else (int(curr_ma) if curr_ma is not None else 0)
            unit_disp = '%' if b_soc is not None else 'mA'
            if bms_warns:
                bms_check = make_check(
                    CheckStatus.ADVISORY.value,
                    val_disp,
                    unit_disp,
                    f'SoC >= {soc_lim}%, warn=0',
                    'fc_status',
                    f'BMS warning: {"; ".join(bms_warns)}.',
                    'Inspect 1S pack charge or motor draw (advisory only).',
                )
            else:
                bms_check = make_check(
                    CheckStatus.NOMINAL.value,
                    val_disp,
                    unit_disp,
                    f'SoC >= {soc_lim}%, warn=0',
                    'fc_status',
                    f'BMS nominal (SoC={b_soc}%, warn={b_warn}, current={curr_ma} mA).',
                    'None',
                )

        # 13. FC_09 Disarmed Motors Idle Check (MSP_MOTOR <= 1050 us; Advisory Only)
        raw_motors = fdiag.get('msp_motor') or fdiag.get('motors')
        if not fc_req or not isinstance(raw_motors, list) or len(raw_motors) == 0:
            motors_idle_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'us',
                '<= 1050 us',
                'fc_status',
                'MSP_MOTOR readback N/A.',
                'None',
            )
        else:
            max_m = max(int(v) for v in raw_motors)
            if not buf.armed and max_m > 1050:
                motors_idle_check = make_check(
                    CheckStatus.ADVISORY.value,
                    max_m,
                    'us',
                    '<= 1050 us',
                    'fc_status',
                    f'Disarmed motor slot reporting {max_m} us (> 1050 us).',
                    'Ensure motor bench test is stopped and AUX4 < 1400.',
                )
            else:
                motors_idle_check = make_check(
                    CheckStatus.NOMINAL.value,
                    max_m,
                    'us',
                    '<= 1050 us',
                    'fc_status',
                    f'Disarmed motors idle ({max_m} us).',
                    'None',
                )

        # 14. FC_10 RC Echo Loopback Check (fc_rc_echo vs rc_channels; Advisory Only)
        rc_echo = fdiag.get('fc_rc_echo')
        if (
            not fc_req
            or not isinstance(rc_echo, list)
            or len(rc_echo) < 4
            or not isinstance(buf.rc_channels, list)
            or len(buf.rc_channels) < 4
        ):
            rc_loop_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'us',
                '<= 35 us delta',
                'fc_status',
                'MSP_RC loopback echo N/A.',
                'None',
            )
        else:
            echo_diff = max(abs(int(rc_echo[i]) - int(buf.rc_channels[i])) for i in range(4))
            if echo_diff > 35:
                rc_loop_check = make_check(
                    CheckStatus.ADVISORY.value,
                    echo_diff,
                    'us',
                    '<= 35 us delta',
                    'fc_status',
                    f'MSP_RC echo differs from outbound command by {echo_diff} us.',
                    'Verify Rx_ESP mode is enabled on MagisV2 and no external app is driving RC.',
                )
            else:
                rc_loop_check = make_check(
                    CheckStatus.NOMINAL.value,
                    echo_diff,
                    'us',
                    '<= 35 us delta',
                    'fc_status',
                    f'MSP_RC loopback verified (max delta {echo_diff} us).',
                    'None',
                )

        # 15. LOC_03 Floor Z Calibration Zero Check (|z| <= 0.12 m on floor; Advisory Only)
        if not fc_req or not buf.odom_samples or buf.armed:
            floor_z_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'm',
                '|z| <= 0.12 m',
                'odom',
                'Floor Z zero check active on disarmed physical Pluto with odom.',
                'None',
            )
        else:
            z_fl = float(buf.odom_samples[-1][1]['z'])
            if abs(z_fl) > 0.12:
                floor_z_check = make_check(
                    CheckStatus.ADVISORY.value,
                    round(z_fl, 3),
                    'm',
                    '|z| <= 0.12 m',
                    'odom',
                    f'Disarmed floor altitude z={z_fl:+.3f} m deviates > 12 cm from floor plane.',
                    'Re-sample floor plane calibration (press P at 6+ floor spots) or verify tag size.',
                )
            else:
                floor_z_check = make_check(
                    CheckStatus.NOMINAL.value,
                    round(z_fl, 3),
                    'm',
                    '|z| <= 0.12 m',
                    'odom',
                    f'Floor Z calibration accurate (z={z_fl:+.3f} m).',
                    'None',
                )

        checks = {
            'comms_heartbeat': comms_check,
            'imu_level': level_check,
            'imu_gravity_gyro': grav_check,
            'cam_imu_skew': skew_check,
            'yaw_stability': yaw_check,
            'battery_1s': bat_check,
            'floor_fov_margin': fov_m_check,
            'rc_neutral': rc_check,
            'fc_modes': fc_modes_check,
            'i2c_bus': i2c_check,
            'fc_sensors_loop': fc_loop_check,
            'bms_health': bms_check,
            'motors_idle': motors_idle_check,
            'rc_loopback': rc_loop_check,
            'floor_z_zero': floor_z_check,
        }

        # Bypass Localization Mode: mask camera/odom checks so single-drone No-Cam arm is clear
        if self.bypass_localization:
            bypass_c = make_check(
                CheckStatus.NA.value,
                'BYPASSED',
                'mode',
                'No-Cam Arm Mode',
                'operator',
                'Localization bypassed via GCS switch for in-place arming.',
                'None',
            )
            checks['cam_imu_skew'] = bypass_c
            checks['floor_fov_margin'] = bypass_c
            checks['floor_z_zero'] = bypass_c

        # Mid-Flight Ground-Check Latching: freeze/mask ground-only checks while armed/airborne
        # (comms_heartbeat, battery_1s, bms_health, fc_modes, i2c_bus, fc_sensors_loop stay LIVE!)
        if is_in_flight:
            prev_latched = self._latched_drone_checks.get(ns, {})
            for gkey in (
                'imu_level',
                'imu_gravity_gyro',
                'cam_imu_skew',
                'yaw_stability',
                'floor_fov_margin',
                'rc_neutral',
                'motors_idle',
                'floor_z_zero',
            ):
                cur_c = checks[gkey]
                if cur_c['status'] == CheckStatus.NA.value:
                    continue
                prev_c = prev_latched.get(gkey)
                if prev_c is not None and prev_c.get('status') == CheckStatus.NOMINAL.value:
                    latched_c = dict(prev_c)
                    prev_reason = str(latched_c.get('reason', ''))
                    if not prev_reason.startswith('[Latched'):
                        latched_c['reason'] = f'[Latched pre-arm] {prev_reason}'
                    latched_c['action'] = 'None'
                    checks[gkey] = latched_c
                else:
                    checks[gkey] = make_check(
                        CheckStatus.NOMINAL.value,
                        'In-Flight',
                        cur_c['unit'],
                        'Latched while armed',
                        'flight_latch',
                        'Ground-only pre-flight check masked while drone is armed/airborne.',
                        'None',
                    )
            return checks, None

        return checks, yaw_offset_deg

    def _evaluate_camera_checks(self, now_sec: float) -> Dict[str, Dict[str, Any]]:
        if self.bypass_localization:
            byp = make_check(
                CheckStatus.NA.value,
                'BYPASSED',
                'mode',
                'No-Cam Arm Mode',
                'operator',
                'Overhead camera localization bypassed via GCS switch.',
                'None',
            )
            return {
                'stream_fps_age': byp,
                'optics_exposure_sharpness': byp,
                'origin_lock': byp,
                'tag_size_sync': byp,
                'frozen_frame': byp,
            }

        cam_t = self.config.get('thresholds', {}).get('camera', {})
        frozen_enabled = bool(
            self.profile_cfg.get('frozen_frame_check_enabled', False)
        )

        # Graceful fallback when running pluto_localization without /aruco/diagnostics
        any_fresh_odom = any(
            (now_sec - self.buffers[ns].last_odom_ts) <= 0.30
            for ns in self.drone_ids
            if ns not in self.evicted_drones and self.buffers[ns].last_odom_ts > 0.0
        )

        if self.camera_diag is None:
            if any_fresh_odom:
                fb = make_check(
                    CheckStatus.ADVISORY.value,
                    'Odom Fallback',
                    'mode',
                    '/aruco/diagnostics optional',
                    'odom_fallback',
                    'Active odometry stream healthy; optical sub-diagnostics unavailable (external localizer).',
                    'Optional: run aruco_odometry_bridge for full optical diagnostics.',
                )
                origin_st = (
                    CheckStatus.NOMINAL.value
                    if self.origin_locked_bool is not False
                    else CheckStatus.ADVISORY.value
                )
                return {
                    'stream_fps_age': fb,
                    'optics_exposure_sharpness': fb,
                    'origin_lock': make_check(
                        origin_st,
                        100.0 if self.origin_locked_bool else 'Fallback',
                        '%',
                        '>= 90%',
                        'origin_topic',
                        'Origin frame inferred from active odometry stream.',
                        'None',
                    ),
                    'tag_size_sync': make_check(
                        CheckStatus.ADVISORY.value,
                        round(self.configured_tag_size_m * 1000.0, 1),
                        'mm',
                        'Verify localizer marker_size',
                        'config',
                        f'Confirm external localizer matches configured {self.configured_tag_size_m * 1000.0:.1f} mm tags.',
                        'Verify marker_size_cm parameter on aruco_localization.',
                    ),
                    'frozen_frame': make_check(
                        CheckStatus.NA.value,
                        'N/A',
                        'bool',
                        'N/A',
                        'camera',
                        'Pixel-diff frozen check N/A without raw camera diagnostics.',
                        'None',
                    ),
                }

            pend = make_check(
                CheckStatus.CRITICAL.value,
                'OFFLINE',
                'fps',
                '>= 25 FPS',
                'camera',
                'Neither /aruco/diagnostics nor drone odometry is streaming.',
                'Launch overhead camera localizer or Gazebo simulation.',
            )
            return {
                'stream_fps_age': pend,
                'optics_exposure_sharpness': pend,
                'origin_lock': pend,
                'tag_size_sync': make_check(
                    CheckStatus.PENDING.value,
                    round(self.configured_tag_size_m * 1000.0, 1),
                    'mm',
                    'Match localizer',
                    'camera',
                    'Awaiting camera diagnostics.',
                    'Start localizer.',
                ),
                'frozen_frame': make_check(
                    CheckStatus.NA.value if not frozen_enabled else CheckStatus.PENDING.value,
                    'N/A',
                    'bool',
                    'False',
                    'camera',
                    'Awaiting camera feed.' if frozen_enabled else 'N/A in simulation.',
                    'None',
                ),
            }

        diag = self.camera_diag
        diag_age_ms = max(
            float(diag.get('frame_age_ms', 0.0)),
            (now_sec - self.camera_diag_ts) * 1000.0,
        )
        fps = float(diag.get('fps', 0.0))
        fps_nom = float(cam_t.get('fps_nominal', 25.0))
        fps_adv = float(cam_t.get('fps_advisory', 15.0))
        age_nom = float(cam_t.get('frame_age_nominal_ms', 100.0))
        age_crit = float(cam_t.get('frame_age_critical_ms', 250.0))

        if diag_age_ms > age_crit or fps < fps_adv:
            fps_check = make_check(
                CheckStatus.CRITICAL.value,
                round(fps, 1),
                'FPS',
                f'>= {fps_nom:.0f} FPS, < {age_crit:.0f} ms',
                'camera',
                f'Camera stream degraded/stale ({fps:.1f} FPS, age {diag_age_ms:.0f} ms).',
                'Check USB 3.0 camera cable and MJPG format.',
            )
        elif fps < fps_nom or diag_age_ms > age_nom:
            fps_check = make_check(
                CheckStatus.ADVISORY.value,
                round(fps, 1),
                'FPS',
                f'>= {fps_nom:.0f} FPS',
                'camera',
                f'Camera running at {fps:.1f} FPS (age {diag_age_ms:.0f} ms).',
                'Prefer >= 25 FPS for 50 Hz offboard tracking.',
            )
        else:
            fps_check = make_check(
                CheckStatus.NOMINAL.value,
                round(fps, 1),
                'FPS',
                f'>= {fps_nom:.0f} FPS',
                'camera',
                f'Camera streaming at {fps:.1f} FPS (age {diag_age_ms:.0f} ms).',
                'None',
            )

        exp = float(diag.get('exposure_mean', 120.0))
        glare = float(diag.get('glare_clipped_pct', 0.0))
        sharp = float(diag.get('laplacian_sharpness', 200.0))
        sh_nom = float(cam_t.get('sharpness_nominal', 80.0))
        sh_adv = float(cam_t.get('sharpness_advisory', 35.0))
        exp_min = float(cam_t.get('exposure_min', 40.0))
        exp_max = float(cam_t.get('exposure_max', 215.0))
        gl_adv = float(cam_t.get('glare_advisory_pct', 5.0))

        if sharp < sh_adv or exp < 15.0 or exp > 245.0:
            opt_check = make_check(
                CheckStatus.CRITICAL.value,
                round(sharp, 1),
                'var',
                f'sharp>={sh_nom:.0f}, exp [{exp_min:.0f},{exp_max:.0f}]',
                'camera',
                f'Severe camera blur or blank exposure (sharpness={sharp:.0f}, mean={exp:.0f}).',
                'Clean/focus overhead lens and verify arena lighting.',
            )
        elif sharp < sh_nom or exp < exp_min or exp > exp_max or glare > gl_adv:
            opt_check = make_check(
                CheckStatus.ADVISORY.value,
                round(sharp, 1),
                'var',
                f'sharp>={sh_nom:.0f}, glare<={gl_adv:.0f}%',
                'camera',
                f'Soft focus or overhead glare (sharpness={sharp:.0f}, exp={exp:.0f}, glare={glare:.1f}%).',
                'Reduce specular overhead spotlight glare on matte ArUco tags.',
            )
        else:
            opt_check = make_check(
                CheckStatus.NOMINAL.value,
                round(sharp, 1),
                'var',
                f'>= {sh_nom:.0f}',
                'camera',
                f'Crisp optics (sharpness={sharp:.0f}, exposure={exp:.0f}, glare={glare:.1f}%).',
                'None',
            )

        orig_pct = float(diag.get('origin_lock_pct', 100.0 if diag.get('origin_locked') else 0.0))
        dup_cnt = int(diag.get('duplicate_id_count', 0))
        if dup_cnt > 0:
            orig_check = make_check(
                CheckStatus.CRITICAL.value,
                dup_cnt,
                'dups',
                '0 duplicate IDs',
                'camera',
                f'Detected {dup_cnt} duplicate ArUco marker ID(s) in arena!',
                'Ensure every drone carries a unique ArUco ID (0..N-1) and Origin is ID 100.',
            )
        elif orig_pct < float(cam_t.get('origin_lock_advisory_pct', 60.0)):
            orig_check = make_check(
                CheckStatus.CRITICAL.value,
                round(orig_pct, 1),
                '%',
                f'>= {cam_t.get("origin_lock_nominal_pct", 90.0):.0f}%',
                'camera',
                f'Origin Tag ID {diag.get("origin_tag_id", 100)} unlocked ({orig_pct:.0f}%).',
                'Place flat Origin Tag ID 100 clearly at arena center (0, 0, 0).',
            )
        elif orig_pct < float(cam_t.get('origin_lock_nominal_pct', 90.0)):
            orig_check = make_check(
                CheckStatus.ADVISORY.value,
                round(orig_pct, 1),
                '%',
                '>= 90%',
                'camera',
                f'Intermittent Origin Tag lock ({orig_pct:.0f}%).',
                'Check glare/occlusion on Origin Tag ID 100.',
            )
        else:
            orig_check = make_check(
                CheckStatus.NOMINAL.value,
                round(orig_pct, 1),
                '%',
                '>= 90%',
                'camera',
                f'Origin reference locked ({orig_pct:.0f}%, 0 duplicate IDs).',
                'None',
            )

        rep_tag = diag.get('marker_size_m')
        tol_m = float(cam_t.get('tag_size_mismatch_tol_m', 0.004))
        if rep_tag is not None and abs(float(rep_tag) - self.configured_tag_size_m) > tol_m:
            tag_sync_check = make_check(
                CheckStatus.ADVISORY.value,
                round(float(rep_tag) * 1000.0, 1),
                'mm',
                f'{self.configured_tag_size_m * 1000.0:.1f} mm +- {tol_m * 1000.0:.0f} mm',
                'camera',
                (
                    f'Localizer marker_size_m ({float(rep_tag) * 1000.0:.1f} mm) differs from '
                    f'configured {self.configured_tag_size_m * 1000.0:.1f} mm (causes Z altitude scale error)!'
                ),
                'Sync tag size in Tag Verification card so solvePnP Z matches physical tag.',
            )
        else:
            tag_sync_check = make_check(
                CheckStatus.NOMINAL.value,
                round(self.configured_tag_size_m * 1000.0, 1),
                'mm',
                'Synced with localizer',
                'camera',
                f'Active tag size {self.configured_tag_size_m * 1000.0:.1f} mm matches localizer.',
                'None',
            )

        frozen_val = diag.get('frozen_frame')
        if not frozen_enabled or frozen_val is None:
            frozen_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'bool',
                'Hardware USB Only',
                'camera',
                'Static-scene pixel-diff check disabled in simulation.',
                'None',
            )
        elif bool(frozen_val):
            frozen_check = make_check(
                CheckStatus.CRITICAL.value,
                True,
                'bool',
                'False',
                'camera',
                'USB camera returning bit-identical frozen frames!',
                'Reconnect USB camera or restart localizer node.',
            )
        else:
            frozen_check = make_check(
                CheckStatus.NOMINAL.value,
                False,
                'bool',
                'False',
                'camera',
                'Live camera sensor noise confirmed (not frozen).',
                'None',
            )

        return {
            'stream_fps_age': fps_check,
            'optics_exposure_sharpness': opt_check,
            'origin_lock': orig_check,
            'tag_size_sync': tag_sync_check,
            'frozen_frame': frozen_check,
        }

    def evaluate(
        self,
        now_sec: float,
        pipeline_hops: Optional[Dict[str, Dict[str, Any]]] = None,
        motor_active_pulse: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Run complete Pre-Flight evaluation and return schema v2.0 snapshot."""
        self._ensure_clock(now_sec)
        elapsed = max(0.0, float(now_sec) - self.start_sec)
        warmup_pct = round(min(100.0, (elapsed / max(0.1, self.warmup_sec)) * 100.0), 1)
        in_warmup = elapsed < self.warmup_sec

        active_ids = [ns for ns in self.drone_ids if ns not in self.evicted_drones]
        evicted_ids = [ns for ns in self.drone_ids if ns in self.evicted_drones]

        # Update arm/flight latch state (works immediately even if armed during warmup)
        any_armed_or_flying = False
        all_grounded_disarmed = True
        for ns in active_ids:
            b = self.buffers[ns]
            rc_armed = bool(
                isinstance(b.rc_channels, list)
                and len(b.rc_channels) >= 8
                and int(b.rc_channels[7]) >= 1400
            )
            z_cur = b.odom_samples[-1][1]['z'] if b.odom_samples else 0.0
            if b.armed or rc_armed or z_cur > 0.18 or self.fsm_state not in ('WAITING_ODOM', 'COMPLETED', 'IDLE'):
                any_armed_or_flying = True
            if b.armed or rc_armed or z_cur > 0.15:
                all_grounded_disarmed = False

        if not self.latched and any_armed_or_flying:
            self.latched = True
        elif self.latched and all_grounded_disarmed and self.fsm_state in ('WAITING_ODOM', 'COMPLETED', 'IDLE'):
            self.latched = False
            self._latched_drone_checks.clear()
            self._latched_swarm_checks.clear()

        drones_out: Dict[str, Dict[str, Any]] = {}
        floor_xy: Dict[str, Tuple[float, float]] = {}
        bat_values: List[float] = []

        for ns in self.drone_ids:
            if ns in self.evicted_drones:
                na_c = make_check(
                    CheckStatus.NA.value,
                    'EVICTED',
                    '',
                    'Excluded',
                    'swarm_state',
                    f'{ns} was evicted by self-healing monitor; masked from active readiness.',
                    'None',
                )
                drones_out[ns] = {
                    'drone_id': ns,
                    'evicted': True,
                    'armed': False,
                    'verdict': SwarmVerdict.FLIGHT_READY.value,
                    'yaw_offset_deg': None,
                    'motor_clearance': CheckStatus.NA.value,
                    'checks': {
                        'comms_heartbeat': na_c,
                        'imu_level': na_c,
                        'imu_gravity_gyro': na_c,
                        'cam_imu_skew': na_c,
                        'yaw_stability': na_c,
                        'battery_1s': na_c,
                        'floor_fov_margin': na_c,
                        'rc_neutral': na_c,
                        'fc_modes': na_c,
                        'i2c_bus': na_c,
                        'fc_sensors_loop': na_c,
                        'bms_health': na_c,
                        'motors_idle': na_c,
                        'rc_loopback': na_c,
                        'floor_z_zero': na_c,
                    },
                }
                continue

            d_checks, yaw_off = self._evaluate_single_drone(ns, now_sec)
            if not self.latched:
                self._latched_drone_checks[ns] = dict(d_checks)

            buf = self.buffers[ns]
            if buf.odom_samples:
                od = buf.odom_samples[-1][1]
                floor_xy[ns] = (float(od['x']), float(od['y']))
            if buf.battery_v_latest is not None:
                bat_values.append(float(buf.battery_v_latest))

            d_worst = worst_check_status([c['status'] for c in d_checks.values()])
            if d_checks['comms_heartbeat']['status'] == CheckStatus.CRITICAL.value and buf.last_imu_ts == 0.0 and buf.last_odom_ts == 0.0:
                d_verdict = SwarmVerdict.OFFLINE.value
            elif d_worst == CheckStatus.CRITICAL.value:
                d_verdict = SwarmVerdict.NO_GO.value
            elif d_worst in (CheckStatus.ADVISORY.value, CheckStatus.PENDING.value):
                d_verdict = SwarmVerdict.CAUTION.value
            else:
                d_verdict = SwarmVerdict.FLIGHT_READY.value

            drones_out[ns] = {
                'drone_id': ns,
                'evicted': False,
                'armed': buf.armed,
                'verdict': d_verdict,
                'yaw_offset_deg': yaw_off,
                'motor_clearance': self.motor_clearances.get(ns, CheckStatus.PENDING.value),
                'checks': d_checks,
            }

        # Swarm-level checks: Pairwise Floor Spacing + Battery Spread + Active Fleet Readiness
        sp_t = self.config.get('thresholds', {}).get('spacing', {})
        sp_nom = float(sp_t.get('floor_nominal_m', 0.50))
        sp_adv = float(sp_t.get('floor_advisory_m', 0.40))

        if self.bypass_localization:
            floor_sp_check = make_check(
                CheckStatus.NA.value,
                'BYPASSED',
                'm',
                'No-Cam Arm Mode',
                'operator',
                'Pairwise floor spacing check bypassed in No-Cam Arm Mode.',
                'None',
            )
        elif self.latched:
            prev_sp = self._latched_swarm_checks.get('floor_spacing')
            if prev_sp is not None and prev_sp.get('status') == CheckStatus.NOMINAL.value:
                floor_sp_check = prev_sp
            else:
                floor_sp_check = make_check(
                    CheckStatus.NOMINAL.value,
                    'In-Flight',
                    'm',
                    'Latched while armed',
                    'flight_latch',
                    'Takeoff floor spacing check masked during active flight.',
                    'None',
                )
        elif len(active_ids) <= 1:
            floor_sp_check = make_check(
                CheckStatus.NOMINAL.value,
                round(sp_nom * 2.0, 2),
                'm',
                f'>= {sp_nom:.2f} m',
                'odom',
                'Single active drone on floor.',
                'None',
            )
        elif len(floor_xy) < len(active_ids):
            floor_sp_check = make_check(
                CheckStatus.PENDING.value,
                f'{len(floor_xy)}/{len(active_ids)}',
                'poses',
                f'>= {sp_nom:.2f} m',
                'odom',
                f'Only {len(floor_xy)}/{len(active_ids)} active drones have floor positions.',
                'Ensure all drones are visible under overhead camera.',
            )
        else:
            best_d = float('inf')
            best_pair = ''
            keys = sorted(floor_xy.keys())
            for i in range(len(keys)):
                for j in range(i + 1, len(keys)):
                    pa = floor_xy[keys[i]]
                    pb = floor_xy[keys[j]]
                    dist = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                    if dist < best_d:
                        best_d = dist
                        best_pair = f'{keys[i]} <-> {keys[j]}'
            if best_d < sp_adv:
                floor_sp_check = make_check(
                    CheckStatus.CRITICAL.value,
                    round(best_d, 3),
                    'm',
                    f'>= {sp_nom:.2f} m (crit < {sp_adv:.2f} m)',
                    'odom',
                    f'Takeoff floor spacing too close ({best_pair}: {best_d:.2f} m < {sp_adv:.2f} m)!',
                    f'Separate {best_pair} to >= {sp_nom:.2f} m on floor to prevent prop-wash collision.',
                )
            elif best_d < sp_nom:
                floor_sp_check = make_check(
                    CheckStatus.ADVISORY.value,
                    round(best_d, 3),
                    'm',
                    f'>= {sp_nom:.2f} m',
                    'odom',
                    f'Tight floor spacing on {best_pair} ({best_d:.2f} m).',
                    f'Widen {best_pair} to >= {sp_nom:.2f} m if arena space permits.',
                )
            else:
                floor_sp_check = make_check(
                    CheckStatus.NOMINAL.value,
                    round(best_d, 3),
                    'm',
                    f'>= {sp_nom:.2f} m',
                    'odom',
                    f'Floor spacing healthy (closest {best_pair}: {best_d:.2f} m).',
                    'None',
                )
            if not self.latched:
                self._latched_swarm_checks['floor_spacing'] = floor_sp_check

        if not bool(self.profile_cfg.get('battery_required', False)) and len(bat_values) < 2:
            bat_spread_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'V',
                'Sim Mode',
                'sim',
                'Battery cell spread check N/A in simulation.',
                'None',
            )
        elif len(bat_values) < 2:
            bat_spread_check = make_check(
                CheckStatus.NOMINAL.value if len(active_ids) <= 1 else CheckStatus.PENDING.value,
                0.0,
                'V',
                '<= 0.15 V',
                'fc_status',
                'Single battery or awaiting fleet battery telemetry.',
                'None',
            )
        else:
            spread = max(bat_values) - min(bat_values)
            bat_cfg = self.config.get('thresholds', {}).get('battery', {})
            sp_v_nom = float(bat_cfg.get('spread_nominal_v', 0.15))
            sp_v_adv = float(bat_cfg.get('spread_advisory_v', 0.25))
            if spread > sp_v_adv:
                bat_spread_check = make_check(
                    CheckStatus.ADVISORY.value,
                    round(spread, 2),
                    'V',
                    f'<= {sp_v_nom:.2f} V',
                    'fc_status',
                    f'Uneven fleet battery charge spread ({spread:.2f} V across drones).',
                    'Match cell voltages across swarm for uniform thrust authority.',
                )
            else:
                bat_spread_check = make_check(
                    CheckStatus.NOMINAL.value,
                    round(spread, 2),
                    'V',
                    f'<= {sp_v_nom:.2f} V',
                    'fc_status',
                    f'Balanced fleet cell voltages (spread {spread:.2f} V).',
                    'None',
                )

        ready_cnt = sum(
            1 for ns in active_ids if drones_out[ns]['verdict'] == SwarmVerdict.FLIGHT_READY.value
        )
        fleet_check = make_check(
            CheckStatus.NOMINAL.value
            if ready_cnt == len(active_ids)
            else CheckStatus.ADVISORY.value,
            f'{ready_cnt}/{len(active_ids)}',
            'drones',
            f'{len(active_ids)}/{len(active_ids)} ready',
            'validator',
            f'{ready_cnt} of {len(active_ids)} active drones nominal ({len(evicted_ids)} evicted).',
            'Review flagged drone cards.' if ready_cnt < len(active_ids) else 'None',
        )

        # Swarm Hardware Identity & Firmware/PID Parity (Advisory Only)
        uids_by_ns: Dict[str, str] = {}
        pids_by_ns: Dict[str, str] = {}
        for ns in active_ids:
            fd = self.buffers[ns].fc_diag_latest
            if fd.get('uid'):
                uids_by_ns[ns] = str(fd['uid'])
            if fd.get('pid_hash'):
                pids_by_ns[ns] = str(fd['pid_hash'])

        if len(uids_by_ns) < 2 and len(pids_by_ns) < 2:
            uid_parity_check = make_check(
                CheckStatus.NA.value,
                'N/A',
                'ids',
                'Multi-drone hardware only',
                'fc_status',
                'STM32 UID & firmware PID parity requires >= 2 physical drones reporting MSP_UID/MSP_PID.',
                'None',
            )
        else:
            parity_warns: List[str] = []
            if len(uids_by_ns) >= 2 and len(set(uids_by_ns.values())) < len(uids_by_ns):
                parity_warns.append(f'Duplicate STM32 UID detected across drones ({uids_by_ns})')
            if len(pids_by_ns) >= 2 and len(set(pids_by_ns.values())) > 1:
                parity_warns.append(f'Firmware PID hashes differ across drones ({pids_by_ns})')
            if parity_warns:
                uid_parity_check = make_check(
                    CheckStatus.ADVISORY.value,
                    'MISMATCH',
                    'ids',
                    'Unique UIDs & matching PID hash',
                    'fc_status',
                    f'Fleet parity warning: {"; ".join(parity_warns)}.',
                    'Verify drone IP mapping and MagisV2 firmware PID parity (advisory only).',
                )
            else:
                uid_parity_check = make_check(
                    CheckStatus.NOMINAL.value,
                    f'{len(set(uids_by_ns.values()))} UIDs',
                    'ids',
                    'Unique UIDs & matching PID hash',
                    'fc_status',
                    'All reporting drones have unique STM32 UIDs and matching firmware PID hash.',
                    'None',
                )

        swarm_checks = {
            'floor_spacing': floor_sp_check,
            'battery_spread': bat_spread_check,
            'fleet_readiness': fleet_check,
            'board_uid_parity': uid_parity_check,
        }

        # Camera checks
        camera_checks = self._evaluate_camera_checks(now_sec)

        # Algorithm validation
        algo_params_eval = dict(self.algo_params)
        algo_params_eval['num_drones'] = max(1, len(active_ids))
        algo_validation = evaluate_formation_algorithm(
            task_mode=self.task_mode,
            params=algo_params_eval,
            algo_thresholds=self.config.get('thresholds', {}).get('algo', {}),
            floor_positions_xy=floor_xy,
        )

        # Pipeline Health
        hops = pipeline_hops if pipeline_hops is not None else {}
        pipe_statuses = [h['status'] for h in hops.values() if 'status' in h]
        pipe_overall = (
            worst_check_status(pipe_statuses)
            if pipe_statuses
            else CheckStatus.NOMINAL.value
        )
        pipeline_health = {
            'overall_status': pipe_overall,
            'hops': hops,
        }

        # Operator Physical & Motor Checks
        def _phys_check(key: str, label_desc: str, hint: str, loc_only: bool = False) -> Dict[str, Any]:
            done = bool(self.physical_checks.get(key, False))
            if not done and loc_only and self.bypass_localization:
                return make_check(
                    CheckStatus.NA.value,
                    'BYPASSED',
                    'ack',
                    'No-Cam Arm Mode',
                    'operator',
                    f'{label_desc} bypassed in No-Cam Arm Mode.',
                    'None',
                )
            if not done and self.latched:
                return make_check(
                    CheckStatus.NA.value,
                    'In-Flight',
                    'ack',
                    'Latched while armed',
                    'flight_latch',
                    f'{label_desc} masked during active flight.',
                    'None',
                )
            return make_check(
                CheckStatus.NOMINAL.value if done else CheckStatus.PENDING.value,
                done,
                'ack',
                'Confirmed',
                'operator',
                f'{label_desc} confirmed by operator.' if done else f'{label_desc} awaiting operator confirmation.',
                'None' if done else hint,
            )

        motor_sts = [self.motor_clearances.get(ns, 'PENDING') for ns in active_ids]
        if any(s == 'FAIL' for s in motor_sts):
            failed_m = [ns for ns in active_ids if self.motor_clearances.get(ns) == 'FAIL']
            motor_op_check = make_check(
                CheckStatus.CRITICAL.value,
                'FAIL',
                'ack',
                'All PASS',
                'operator',
                f'Motor bench test marked FAIL on {failed_m}!',
                'Inspect brushed motor/propeller on failed drone before flight.',
            )
        elif all(s == 'PASS' for s in motor_sts) and len(active_ids) > 0:
            motor_op_check = make_check(
                CheckStatus.NOMINAL.value,
                f'{len(active_ids)}/{len(active_ids)} PASS',
                'ack',
                'All PASS',
                'operator',
                'All active drone motors verified.',
                'None',
            )
        elif self.latched:
            motor_op_check = make_check(
                CheckStatus.NA.value,
                'In-Flight',
                'ack',
                'Latched while armed',
                'flight_latch',
                'Disarmed motor bench check masked during active flight.',
                'None',
            )
        else:
            pass_cnt = sum(1 for s in motor_sts if s == 'PASS')
            motor_op_check = make_check(
                CheckStatus.PENDING.value,
                f'{pass_cnt}/{len(active_ids)} PASS',
                'ack',
                'All PASS',
                'operator',
                f'Motor spin verification pending ({pass_cnt}/{len(active_ids)} verified).',
                'Run M5-M8 spin check in Motor Test Workbench or mark verified.',
            )

        operator_checks = {
            'tags_mounted': _phys_check(
                'tags_mounted',
                'All drones physically tagged',
                'Confirm ArUco plates are flat and secure on every drone.',
                loc_only=True,
            ),
            'tag_size_verified': _phys_check(
                'tag_size_verified',
                f'Physical tag size ({self.configured_tag_size_m * 1000.0:.1f} mm) match',
                'Confirm physical ArUco square edge matches configured tag size.',
                loc_only=True,
            ),
            'tag_nose_orientation': _phys_check(
                'tag_nose_orientation',
                'Tag top-edge aligned to drone nose',
                'Confirm tag top stripe faces forward nose arrow.',
                loc_only=True,
            ),
            'arena_clear': _phys_check(
                'arena_clear',
                'Origin tag flat, props tight & arena clear',
                'Confirm Origin ID 100 flat and arena clear of personnel/cables.',
            ),
            'motors_verified': motor_op_check,
        }

        # Aggregate warnings list
        warnings: List[Dict[str, Any]] = []

        def _collect(scope: str, group: Dict[str, Dict[str, Any]]) -> None:
            for cid, cobj in group.items():
                st = cobj['status']
                if st in (
                    CheckStatus.CRITICAL.value,
                    CheckStatus.ADVISORY.value,
                    CheckStatus.PENDING.value,
                ):
                    warnings.append({
                        'scope': scope,
                        'check_id': cid,
                        'status': st,
                        'value': cobj['value'],
                        'unit': cobj['unit'],
                        'limit': cobj['limit'],
                        'reason': cobj['reason'],
                        'action': cobj['action'],
                    })

        for hid, hop in hops.items():
            if 'check' in hop:
                _collect(f'pipeline:{hid}', {hid: hop['check']})
        _collect('camera', camera_checks)
        _collect('swarm', swarm_checks)
        _collect('algo', algo_validation['checks'])
        for ns in active_ids:
            _collect(f'drone:{ns}', drones_out[ns]['checks'])
        _collect('operator', operator_checks)

        # Compute overall SwarmVerdict
        all_offline = len(active_ids) > 0 and all(
            drones_out[ns]['verdict'] == SwarmVerdict.OFFLINE.value for ns in active_ids
        )
        all_statuses = [w['status'] for w in warnings]
        worst_all = worst_check_status(all_statuses) if all_statuses else CheckStatus.NOMINAL.value

        if in_warmup and not self.latched:
            verdict = SwarmVerdict.INITIALIZING.value
        elif all_offline and self.camera_diag is None and not self.bypass_localization:
            verdict = SwarmVerdict.OFFLINE.value
        elif worst_all == CheckStatus.CRITICAL.value:
            verdict = SwarmVerdict.NO_GO.value
        elif worst_all in (CheckStatus.ADVISORY.value, CheckStatus.PENDING.value):
            verdict = SwarmVerdict.CAUTION.value
        else:
            verdict = SwarmVerdict.FLIGHT_READY.value

        rep_tag_m = (
            float(self.camera_diag['marker_size_m'])
            if self.camera_diag and self.camera_diag.get('marker_size_m') is not None
            else None
        )

        return {
            'schema_version': '2.0',
            'timestamp': round(float(now_sec), 3),
            'profile_id': self.profile_id,
            'task_mode': self.task_mode,
            'swarm_verdict': verdict,
            'recommended_go': verdict == SwarmVerdict.FLIGHT_READY.value,
            'latched': self.latched,
            'bypass_localization': self.bypass_localization,
            'warmup_pct': warmup_pct,
            'active_drone_ids': active_ids,
            'evicted_drone_ids': evicted_ids,
            'configured_tag_size_m': round(self.configured_tag_size_m, 6),
            'origin_tag_size_m': round(self.origin_tag_size_m, 6),
            'reported_tag_size_m': rep_tag_m,
            'warnings': warnings,
            'pipeline_health': pipeline_health,
            'algo_validation': algo_validation,
            'camera_checks': camera_checks,
            'swarm_checks': swarm_checks,
            'operator_checks': operator_checks,
            'operator_state': {
                'physical_checks': dict(self.physical_checks),
                'motor_clearances': {
                    ns: self.motor_clearances.get(ns, 'PENDING') for ns in self.drone_ids
                },
                'motor_active_pulse': motor_active_pulse,
                'override_count': len(self.override_history),
                'bypass_localization': self.bypass_localization,
            },
            'drones': drones_out,
        }
