#!/usr/bin/env python3
"""Unified Fault-Tolerant, Self-Healing Multi-UAV Line & Circular Wave Node.

ROS 2 Jazzy / Humble (strictly Python 3.10 syntax-compatible) 50 Hz trajectory
generator executing unified fault detection (3.0s fly-grace + 3.0s hover-wait ->
eviction), self-healing formation contraction (4 -> 3 -> 2 -> 1, scalable to any
initial N >= 2), Remote E-Stop (/swarm/emergency_stop -> latched GLOBAL_FAILSAFE),
and Zero-Bounce Safe Land (/swarm/land -> monotonic <= 0.32 m/s descent) across:

  - Task 1 (task:=line_wave):
      WAITING_ODOM -> TAKEOFF -> ALIGN_LINE -> LINE_WAVE
      Total line length contracts L(N) = (N - 1) * d (3d -> 2d -> 1d -> 0) around
      the permanently locked initial centroid (x_c, y_c) with zero crossings.
  - Task 2 (task:=circular_wave):
      WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE
      Ring radius contracts R(N): 0.80 -> 0.65 -> 0.50 -> 0.00 m around (x_c, y_c)
      via non-crossing CCW minimum-displacement polar splines.
"""

import argparse
from collections import deque
from enum import Enum
from functools import partial
import json
import math
from pathlib import Path
import sys
from typing import Any, Deque, Dict, List, Optional, Set, Tuple

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

from fault_monitor import DroneHealthStatus, SwarmFaultMonitor  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from ring_geometry import (  # noqa: E402
    DEFAULT_FOUR_DRONE_LINE_SPACING,
    LevelZSpline,
    LineReconfigSpline,
    PolarReconfigSpline,
    check_line_camera_fov,
    compute_camera_fov_half_spans,
    compute_fov_clamped_line_spacing,
    compute_line_spacing,
    compute_line_unit_vectors,
    compute_max_camera_fov_radius,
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
from std_msgs.msg import Bool, Empty, String  # noqa: E402


class SwarmState(str, Enum):
    """Deterministic FSM states shared across Line Wave and Circular Wave."""

    WAITING_ODOM = 'WAITING_ODOM'
    READY_TO_START = 'READY_TO_START'
    TAKEOFF = 'TAKEOFF'
    ALIGN_CIRCLE = 'ALIGN_CIRCLE'
    CIRCULAR_WAVE = 'CIRCULAR_WAVE'
    ALIGN_LINE = 'ALIGN_LINE'
    LINE_WAVE = 'LINE_WAVE'
    FAULT_FLY_GRACE = 'FAULT_FLY_GRACE'
    FAULT_HOVER_WAIT = 'FAULT_HOVER_WAIT'
    KILL_AND_CLEAR = 'KILL_AND_CLEAR'
    OBSTACLE_HOLD = 'OBSTACLE_HOLD'
    SINGLE_LAND_HOLD = 'SINGLE_LAND_HOLD'
    LEVEL_Z = 'LEVEL_Z'
    RECONFIG_XY = 'RECONFIG_XY'
    DEGRADED_HOVER = 'DEGRADED_HOVER'
    GLOBAL_FAILSAFE = 'GLOBAL_FAILSAFE'
    LAND = 'LAND'
    COMPLETED = 'COMPLETED'


def normalize_task_name(raw_value: str, fallback: str = 'circle_wave') -> str:
    """Normalize CLI / ROS task name into 'line_wave' or 'circle_wave'."""
    cleaned = str(raw_value or '').strip().lower()
    if cleaned in ('line_wave', 'line', 'task1'):
        return 'line_wave'
    if cleaned in ('circular_wave', 'circle_wave', 'circle', 'task2'):
        return 'circle_wave'
    fb = str(fallback or '').strip().lower()
    return 'line_wave' if fb in ('line_wave', 'line', 'task1') else 'circle_wave'


def _yaw_to_quat_zw(yaw_rad: float) -> Tuple[float, float]:
    half = 0.5 * float(yaw_rad)
    return math.sin(half), math.cos(half)


class UnifiedHealingSwarmNode(Node):
    """Unified 50 Hz self-healing Line Wave & Circular Wave trajectory generator."""

    ALLOWED_SPEED_STATES = (
        SwarmState.READY_TO_START,
        SwarmState.TAKEOFF,
        SwarmState.ALIGN_CIRCLE,
        SwarmState.ALIGN_LINE,
        SwarmState.CIRCULAR_WAVE,
        SwarmState.LINE_WAVE,
        SwarmState.FAULT_FLY_GRACE,
        SwarmState.FAULT_HOVER_WAIT,
        SwarmState.DEGRADED_HOVER,
    )

    def __init__(
        self,
        default_task: str = 'circular_wave',
        node_name: str = 'unified_healing_swarm',
        cli_overrides: Optional[Dict[str, Any]] = None,
    ) -> None:
        super().__init__(node_name)
        overrides = dict(cli_overrides) if cli_overrides else {}

        # 1. Core formation & timing parameters
        self.declare_parameter('num_drones', int(overrides.get('num_drones', 4)))
        self.declare_parameter('drone_prefix', str(overrides.get('drone_prefix', 'X3_')))
        self.declare_parameter(
            'localization_source', str(overrides.get('localization_source', 'sim'))
        )
        self.declare_parameter('task', str(overrides.get('task', '')))
        self.declare_parameter('task_mode', str(overrides.get('task_mode', '')))
        self.declare_parameter('enable_line_wave', True)

        self.declare_parameter('radius', float(overrides.get('radius', 0.0)))
        self.declare_parameter(
            'line_spacing',
            float(overrides.get('line_spacing', DEFAULT_FOUR_DRONE_LINE_SPACING)),
        )
        self.declare_parameter(
            'line_axis_deg', float(overrides.get('line_axis_deg', 0.0))
        )
        self.declare_parameter('line_axis', str(overrides.get('line_axis', '')))

        self.declare_parameter('z_base', float(overrides.get('z_base', 1.30)))
        self.declare_parameter('amplitude', float(overrides.get('amplitude', 0.25)))
        self.declare_parameter('t_rot', float(overrides.get('t_rot', 12.0)))
        self.declare_parameter('t_wave', float(overrides.get('t_wave', 6.0)))
        self.declare_parameter('rate_hz', float(overrides.get('rate_hz', 50.0)))
        self.declare_parameter('d_safe', float(overrides.get('d_safe', 0.40)))
        self.declare_parameter(
            'd_safe_xy', float(overrides.get('d_safe_xy', 0.40))
        )
        self.declare_parameter(
            'wait_for_start_cmd', bool(overrides.get('wait_for_start_cmd', False))
        )
        self.declare_parameter(
            'speed_scale', float(overrides.get('speed_scale', 1.0))
        )
        self.declare_parameter(
            'speed_ramp_sec', float(overrides.get('speed_ramp_sec', 0.60))
        )
        self.declare_parameter(
            'min_t_wave_sec', float(overrides.get('min_t_wave_sec', 3.0))
        )
        self.declare_parameter(
            'min_t_rot_sec', float(overrides.get('min_t_rot_sec', 6.0))
        )

        self.declare_parameter('takeoff_duration', 4.0)
        self.declare_parameter('align_duration', 4.8)
        self.declare_parameter('wave_ramp_duration', 2.0)
        self.declare_parameter(
            'max_wave_duration', float(overrides.get('max_wave_duration', 0.0))
        )
        self.declare_parameter('wave_cycles', int(overrides.get('wave_cycles', 0)))

        self.declare_parameter('land_duration', 4.0)
        self.declare_parameter('z_touchdown', 0.05)
        self.declare_parameter('land_descent_speed', 0.30)
        self.declare_parameter('land_max_peak_speed', 0.32)
        self.declare_parameter('settle_tolerance', 0.08)
        self.declare_parameter('watchdog_timeout', 0.25)

        self.declare_parameter('ceiling_height', 3.05)
        self.declare_parameter('camera_hfov_deg', 80.0)
        self.declare_parameter(
            'camera_aspect_ratio', float(overrides.get('camera_aspect_ratio', 0.0))
        )
        self.declare_parameter(
            'camera_wide_axis',
            overrides.get('camera_wide_axis', 'Y_AXIS'),
            ParameterDescriptor(dynamic_typing=True),
        )
        self.declare_parameter(
            'camera_offset_x', float(overrides.get('camera_offset_x', 0.30))
        )

        # 2. Self-healing & safety parameters (shared across Line & Circle)
        self.declare_parameter('enable_self_healing', True)
        self.declare_parameter('publish_cmd_vel', True)
        self.declare_parameter('fly_grace_sec', 3.0)
        self.declare_parameter('hover_wait_sec', 3.0)
        self.declare_parameter('brake_ramp_sec', 0.70)
        self.declare_parameter('tracking_error_threshold', 0.40)
        self.declare_parameter('recovery_error_threshold', 0.25)
        self.declare_parameter('recovery_hysteresis_sec', 0.50)
        self.declare_parameter('proximity_early_hold_dist', 0.45)
        self.declare_parameter('clearance_min_sec', 1.20)
        self.declare_parameter('clearance_max_sec', 5.00)
        self.declare_parameter(
            'kill_ballistic_wait_sec',
            float(overrides.get('kill_ballistic_wait_sec', 1.50)),
        )
        self.declare_parameter(
            'kill_airborne_timeout_sec',
            float(overrides.get('kill_airborne_timeout_sec', 2.00)),
        )
        # Negative sentinels resolve mode-aware defaults (sim: 0.12/0.08/0.25, hw: 0.15/0.10/0.30)
        self.declare_parameter(
            'floor_z_threshold', float(overrides.get('floor_z_threshold', -1.0))
        )
        self.declare_parameter(
            'floor_vz_threshold', float(overrides.get('floor_vz_threshold', -1.0))
        )
        self.declare_parameter(
            'floor_persist_sec', float(overrides.get('floor_persist_sec', -1.0))
        )
        self.declare_parameter(
            'floor_confirm_sec', float(overrides.get('floor_confirm_sec', -1.0))
        )
        self.declare_parameter('level_z_duration', 1.80)
        self.declare_parameter('reconfig_xy_duration', 2.80)
        self.declare_parameter('correlated_fault_window_sec', 1.50)
        self.declare_parameter('auto_land_on_single_drone', False)
        self.declare_parameter('tangent_yaw', False)

        # 3. Read & validate parameters
        self.num_drones: int = int(self.get_parameter('num_drones').value)
        if self.num_drones < 1:
            raise ValueError('Parameter num_drones must be >= 1.')

        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = (
            str(self.get_parameter('localization_source').value).strip().lower()
        )
        self.drone_namespaces: List[str] = [
            f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)
        ]

        self.enable_line_wave: bool = bool(
            self.get_parameter('enable_line_wave').value
        )
        param_task = str(self.get_parameter('task').value).strip()
        param_task_mode = str(self.get_parameter('task_mode').value).strip()
        chosen_raw = param_task if param_task else param_task_mode
        resolved_mode = normalize_task_name(chosen_raw, fallback=default_task)
        if resolved_mode == 'line_wave' and not self.enable_line_wave:
            resolved_mode = 'circle_wave'
        self.task_mode: str = resolved_mode

        self.d_safe: float = max(0.05, float(self.get_parameter('d_safe').value))
        self.d_safe_xy: float = max(
            0.35, float(self.get_parameter('d_safe_xy').value)
        )
        self.wait_for_start_cmd: bool = bool(
            self.get_parameter('wait_for_start_cmd').value
        )
        self.speed_ramp_sec: float = max(
            0.05, float(self.get_parameter('speed_ramp_sec').value)
        )
        self.min_t_wave_sec: float = max(
            0.5, float(self.get_parameter('min_t_wave_sec').value)
        )
        self.min_t_rot_sec: float = max(
            0.5, float(self.get_parameter('min_t_rot_sec').value)
        )
        self.requested_radius: float = float(self.get_parameter('radius').value)
        raw_spacing: float = float(self.get_parameter('line_spacing').value)
        self.line_spacing: float = compute_line_spacing(raw_spacing, self.d_safe)

        raw_axis_deg = float(self.get_parameter('line_axis_deg').value)
        legacy_axis = str(self.get_parameter('line_axis').value).strip().upper()
        if legacy_axis == 'Y' and abs(raw_axis_deg) < 1e-9:
            self.line_axis_deg: float = 90.0
        elif legacy_axis == 'X' and abs(raw_axis_deg) < 1e-9:
            self.line_axis_deg = 0.0
        else:
            self.line_axis_deg = raw_axis_deg

        self.z_base: float = float(self.get_parameter('z_base').value)
        self.amplitude: float = abs(float(self.get_parameter('amplitude').value))
        self.t_rot: float = float(self.get_parameter('t_rot').value)
        self.t_wave: float = float(self.get_parameter('t_wave').value)
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        if self.rate_hz <= 0.0:
            raise ValueError('Parameter rate_hz must be > 0.')

        self.takeoff_duration: float = max(
            0.2, float(self.get_parameter('takeoff_duration').value)
        )
        self.align_duration: float = max(
            0.2, float(self.get_parameter('align_duration').value)
        )
        self.wave_ramp_duration: float = max(
            0.2, float(self.get_parameter('wave_ramp_duration').value)
        )
        self.max_wave_duration: float = max(
            0.0, float(self.get_parameter('max_wave_duration').value)
        )
        self.wave_cycles: int = max(
            0, int(self.get_parameter('wave_cycles').value)
        )

        self.land_duration: float = max(
            0.2, float(self.get_parameter('land_duration').value)
        )
        self.z_touchdown: float = max(
            0.02, float(self.get_parameter('z_touchdown').value)
        )
        self.land_descent_speed: float = max(
            0.05, float(self.get_parameter('land_descent_speed').value)
        )
        self.land_max_peak_speed: float = max(
            0.05, float(self.get_parameter('land_max_peak_speed').value)
        )
        self.settle_tolerance: float = max(
            0.01, float(self.get_parameter('settle_tolerance').value)
        )
        self.watchdog_timeout: float = max(
            0.05, float(self.get_parameter('watchdog_timeout').value)
        )
        self.ceiling_height: float = float(
            self.get_parameter('ceiling_height').value
        )
        self.camera_hfov_deg: float = float(
            self.get_parameter('camera_hfov_deg').value
        )
        raw_aspect = float(self.get_parameter('camera_aspect_ratio').value)
        raw_wide_val = self.get_parameter('camera_wide_axis').value
        is_hw_pluto = self.localization_source in ('pluto', 'hardware')
        self.camera_aspect_ratio: float = (
            max(0.5, raw_aspect)
            if raw_aspect > 0.2
            else (16.0 / 9.0 if is_hw_pluto else 4.0 / 3.0)
        )
        if raw_wide_val is None or (
            isinstance(raw_wide_val, str) and not raw_wide_val.strip()
        ):
            self.camera_wide_axis = 'X' if is_hw_pluto else 'Y'
        else:
            self.camera_wide_axis = normalize_camera_wide_axis(raw_wide_val)
        self.camera_offset_x: float = abs(
            float(self.get_parameter('camera_offset_x').value)
        )
        self.dual_camera_offset_x: float = (
            self.camera_offset_x if self.num_drones >= 5 else 0.0
        )

        self.enable_self_healing: bool = bool(
            self.get_parameter('enable_self_healing').value
        )
        self.publish_cmd_vel: bool = bool(
            self.get_parameter('publish_cmd_vel').value
        )
        self.fly_grace_sec: float = max(
            0.1, float(self.get_parameter('fly_grace_sec').value)
        )
        self.hover_wait_sec: float = max(
            0.1, float(self.get_parameter('hover_wait_sec').value)
        )
        self.brake_ramp_sec: float = max(
            0.05,
            min(
                self.hover_wait_sec,
                float(self.get_parameter('brake_ramp_sec').value),
            ),
        )
        self.tracking_error_threshold: float = max(
            0.05, float(self.get_parameter('tracking_error_threshold').value)
        )
        self.recovery_error_threshold: float = max(
            0.02, float(self.get_parameter('recovery_error_threshold').value)
        )
        self.recovery_hysteresis_sec: float = max(
            0.05, float(self.get_parameter('recovery_hysteresis_sec').value)
        )
        self.proximity_early_hold_dist: float = max(
            0.10, float(self.get_parameter('proximity_early_hold_dist').value)
        )
        self.clearance_min_sec: float = max(
            0.10, float(self.get_parameter('clearance_min_sec').value)
        )
        self.clearance_max_sec: float = max(
            self.clearance_min_sec,
            float(self.get_parameter('clearance_max_sec').value),
        )
        self.kill_ballistic_wait_sec: float = max(
            0.20, float(self.get_parameter('kill_ballistic_wait_sec').value)
        )
        self.kill_airborne_timeout_sec: float = max(
            0.25, float(self.get_parameter('kill_airborne_timeout_sec').value)
        )
        is_hw_loc = self.localization_source in ('pluto', 'hardware')
        default_fz = 0.15 if is_hw_loc else 0.12
        default_fvz = 0.10 if is_hw_loc else 0.08
        default_fconf = 0.30 if is_hw_loc else 0.25
        raw_fz = float(self.get_parameter('floor_z_threshold').value)
        raw_fvz = float(self.get_parameter('floor_vz_threshold').value)
        raw_fpers = float(self.get_parameter('floor_persist_sec').value)
        raw_fconf = float(self.get_parameter('floor_confirm_sec').value)
        self.floor_z_threshold: float = max(
            0.02, raw_fz if raw_fz > 0.0 else default_fz
        )
        self.floor_vz_threshold: float = max(
            0.02, raw_fvz if raw_fvz > 0.0 else default_fvz
        )
        chosen_confirm = (
            raw_fconf
            if raw_fconf > 0.0
            else (raw_fpers if raw_fpers > 0.0 else default_fconf)
        )
        self.floor_confirm_sec: float = max(0.05, chosen_confirm)
        self.floor_persist_sec: float = self.floor_confirm_sec
        self.level_z_duration: float = max(
            0.20, float(self.get_parameter('level_z_duration').value)
        )
        self.reconfig_xy_duration: float = max(
            0.20, float(self.get_parameter('reconfig_xy_duration').value)
        )
        self.correlated_fault_window_sec: float = max(
            0.10, float(self.get_parameter('correlated_fault_window_sec').value)
        )
        self.auto_land_on_single_drone: bool = bool(
            self.get_parameter('auto_land_on_single_drone').value
        )
        self.tangent_yaw: bool = bool(
            self.get_parameter('tangent_yaw').value
        )

        max_safe_amp = max(0.0, self.z_base - 0.20)
        if self.amplitude > max_safe_amp:
            self.get_logger().warn(
                f'Amplitude {self.amplitude:.2f}m reduced to {max_safe_amp:.2f}m for floor safety.'
            )
            self.amplitude = max_safe_amp

        clamped_line_sp = compute_fov_clamped_line_spacing(
            n_active=self.num_drones,
            requested_spacing=self.line_spacing,
            d_safe=self.d_safe,
            line_axis_deg=self.line_axis_deg,
            ceiling_height=self.ceiling_height,
            z_base=self.z_base,
            amplitude=self.amplitude,
            camera_hfov_deg=self.camera_hfov_deg,
            camera_aspect_ratio=self.camera_aspect_ratio,
            camera_wide_axis=self.camera_wide_axis,
            dual_camera_offset_x=self.dual_camera_offset_x,
            margin_m=0.08,
        )
        if clamped_line_sp < self.line_spacing - 1e-6:
            min_safe_sp = max(0.46, 1.15 * max(0.05, float(self.d_safe)))
            self.get_logger().warn(
                f'Line Wave spacing {self.line_spacing:.2f}m exceeds directional crest FOV '
                f'(axis={self.line_axis_deg:.1f}deg, wide_axis={self.camera_wide_axis}, '
                f'AR={self.camera_aspect_ratio:.2f}) -> clamped to {clamped_line_sp:.2f}m '
                f'(d_safe floor={min_safe_sp:.2f}m).'
            )
            self.line_spacing = clamped_line_sp

        self._refresh_target_geometry(self.num_drones)
        self.current_radius: float = self.target_radius
        self.current_line_length: float = self.target_line_length
        self._validate_camera_fov()

        self.omega_rot: float = (
            (2.0 * math.pi) / self.t_rot if self.t_rot > 0.0 else 0.0
        )
        self.omega_wave: float = (
            (2.0 * math.pi) / self.t_wave if self.t_wave > 0.0 else 0.0
        )
        self._base_t_rot: float = self.t_rot
        self._base_t_wave: float = self.t_wave
        self._base_omega_rot: float = self.omega_rot
        self._base_omega_wave: float = self.omega_wave
        init_speed = max(
            0.25, min(1.50, float(self.get_parameter('speed_scale').value))
        )
        self.speed_scale_current: float = init_speed
        self.speed_scale_target: float = init_speed
        self._wave_speed_cur: float = init_speed
        self._wave_speed_start: float = init_speed
        self._wave_speed_target: float = init_speed
        self._rot_speed_cur: float = init_speed
        self._rot_speed_start: float = init_speed
        self._rot_speed_target: float = init_speed
        self._speed_ramp_start: float = init_speed
        self._speed_ramp_elapsed: float = 0.0
        self._speed_ramp_active: bool = False
        self._prev_eff_omega_rot: Optional[float] = None
        self._prev_eff_omega_wave: Optional[float] = None

        self.dt: float = 1.0 / self.rate_hz

        # 4. Shared 50 Hz fault monitor & state containers
        self.fault_monitor = SwarmFaultMonitor(
            drone_ids=self.drone_namespaces,
            watchdog_timeout=self.watchdog_timeout,
            tracking_error_threshold=self.tracking_error_threshold,
            recovery_error_threshold=self.recovery_error_threshold,
            recovery_hysteresis_sec=self.recovery_hysteresis_sec,
            floor_z_threshold=self.floor_z_threshold,
            floor_vz_threshold=self.floor_vz_threshold,
            floor_persist_sec=self.floor_persist_sec,
            grounded_exempt_z=self.floor_z_threshold,
            correlated_fault_window_sec=self.correlated_fault_window_sec,
            proximity_early_hold_dist=self.proximity_early_hold_dist,
        )

        self.active_drones: List[str] = list(self.drone_namespaces)
        self.evicted_drones: List[Dict[str, Any]] = []
        self.missing_odom_drones: List[str] = list(self.drone_namespaces)
        self.landing_drone: Optional[str] = None
        self.landed_drones: List[str] = []
        self.confirmed_grounded_drones: List[str] = []
        self.obstacle_hold_drones: List[str] = []
        self.recent_events: Deque[Dict[str, Any]] = deque(maxlen=20)
        self.last_cmd_ack: Optional[Dict[str, Any]] = None

        # Permanent formation center (locked once in WAITING_ODOM)
        self.center_x: float = 0.0
        self.center_y: float = 0.0
        self.center_locked: bool = False

        # Explicit per-drone decoupled geometry & phase state
        self.drone_psi: Dict[str, float] = {
            ns: (2.0 * math.pi * i) / float(max(1, self.num_drones))
            for i, ns in enumerate(self.drone_namespaces)
        }
        self.drone_line_offset: Dict[str, float] = {
            ns: (float(i) - 0.5 * float(max(1, self.num_drones) - 1)) * self.line_spacing
            for i, ns in enumerate(self.drone_namespaces)
        }
        self.drone_phi: Dict[str, float] = {
            ns: -(2.0 * math.pi * i) / float(max(1, self.num_drones))
            for i, ns in enumerate(self.drone_namespaces)
        }

        # Three decoupled wave/orbit scalar envelopes
        self.wave_amp_gain: float = 0.0
        self.orbit_gain: float = 0.0
        self.wave_vel_gain: float = 0.0
        self._wave_ramp_elapsed: float = 0.0
        self._wave_resuming_from_hover: bool = False
        self._resume_elapsed: float = 0.0
        self._resume_beta_start: float = 0.0
        self._resume_gamma_start: float = 0.0
        self._brake_alpha_start: float = 0.0
        self._brake_beta_start: float = 0.0
        self._brake_gamma_start: float = 0.0

        self.wave_phase: float = 0.0
        self.wave_elapsed_active: float = 0.0
        self.reconfig_progress: float = 0.0

        # Active fault, 3-branch kill classification, single-land & eviction tracking
        self.suspect_drone: Optional[str] = None
        self.early_proximity_triggered: bool = False
        self.clearing_drone_id: Optional[str] = None
        self.pending_manual_kills: Deque[Tuple[str, str]] = deque()
        self.latest_armed: Dict[str, Optional[bool]] = {
            ns: None for ns in self.drone_namespaces
        }
        self.odom_vz_history: Dict[str, Deque[Tuple[float, float, float]]] = {
            ns: deque(maxlen=5) for ns in self.drone_namespaces
        }
        self.last_valid_odom_time: Dict[str, float] = {}
        self.kill_issued_time: Dict[str, float] = {}
        self._kill_floor_streak_sec: Dict[str, float] = {}
        self._kill_initial_z: Dict[str, float] = {}
        self._xy_breach_streak: int = 0
        self._single_land_phase: str = 'NONE'
        self._single_land_brake_mode: str = 'wave_gain'
        self._single_land_brake_elapsed: float = 0.0
        self._single_land_descent_elapsed: float = 0.0
        self._single_land_touchdown_streak: float = 0.0
        self._single_land_stall_streak: float = 0.0
        self._single_land_start_pose: Optional[Tuple[float, float, float]] = None
        self._single_land_vz0: float = 0.0
        self._single_land_duration: float = 2.5
        self._single_land_hold_poses: Dict[str, Tuple[float, float, float]] = {}

        # Spline state containers
        self.takeoff_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.land_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.land_start_vz: Dict[str, float] = {}
        self.land_durations: Dict[str, float] = {}
        self.level_z_splines: Dict[str, LevelZSpline] = {}
        self.polar_splines: Dict[str, PolarReconfigSpline] = {}
        self.line_splines: Dict[str, LineReconfigSpline] = {}
        self.brake_splines: Dict[
            str,
            Tuple[
                Tuple[float, float, float],
                Tuple[float, float, float],
                Tuple[float, float, float],
            ],
        ] = {}
        self._reconfig_spline_elapsed: float = 0.0
        self._reconfig_separation_paused: bool = False
        self._reconfig_pause_started_t: Optional[float] = None

        self.last_commanded_poses: Dict[str, Tuple[float, float, float]] = {}
        self.last_commanded_vels: Dict[str, Tuple[float, float, float]] = {}
        self.last_commanded_yaw: Dict[str, float] = {}
        self.last_msg_sim_time: Dict[str, float] = {}
        self.ignore_odom_until_sec: float = -1.0
        self._last_loop_sec: Optional[float] = None
        self._last_state_pub_sec: float = -10.0

        self.state: SwarmState = SwarmState.WAITING_ODOM
        self.state_start_time: Optional[float] = None
        self.landing_requested: bool = False
        self.hover_frozen: bool = False
        self.emergency_stopped: bool = False
        self.swarm_disarmed: bool = False
        self._watchdog_frozen: bool = False
        self._collision_frozen: bool = False

        # 5. Per-drone ROS 2 subscriptions & publishers
        self.odom_subs: Dict[str, Any] = {}
        self.pose_pubs: Dict[str, Any] = {}
        self.vel_pubs: Dict[str, Any] = {}
        self.pluto_setpoint_pubs: Dict[str, Any] = {}

        for idx, ns in enumerate(self.drone_namespaces):
            drone_num = idx + 1
            if self.localization_source == 'vision':
                odom_topic = f'/{ns}/vision/odom'
            elif self.localization_source in ('pluto', 'hardware'):
                odom_topic = f'/d{drone_num}_odom'
            elif self.localization_source == 'aruco':
                odom_topic = f'/aruco/drone_{idx}/odometry'
            else:
                odom_topic = f'/{ns}/odometry'

            self.odom_subs[ns] = self.create_subscription(
                Odometry,
                odom_topic,
                partial(self._odom_callback, drone_ns=ns),
                10,
            )
            self.pose_pubs[ns] = self.create_publisher(
                PoseStamped,
                f'/{ns}/target_pose',
                10,
            )
            self.vel_pubs[ns] = self.create_publisher(
                Twist,
                f'/{ns}/cmd_vel',
                10,
            )
            self.pluto_setpoint_pubs[ns] = self.create_publisher(
                Odometry,
                f'/d{drone_num}_trajectory_setpoint',
                10,
            )
            self.create_subscription(
                Bool,
                f'/{ns}/arm',
                partial(self._per_drone_arm_callback, drone_ns=ns),
                10,
            )
            self.create_subscription(
                Bool,
                f'/d{drone_num}_arm',
                partial(self._per_drone_arm_callback, drone_ns=ns),
                10,
            )
            self.create_subscription(
                Bool,
                f'/d{drone_num}_armed',
                partial(self._per_drone_armed_status_callback, drone_ns=ns),
                10,
            )
            self.create_subscription(
                Bool,
                f'/{ns}/armed',
                partial(self._per_drone_armed_status_callback, drone_ns=ns),
                10,
            )

        # Dynamic ROS parameter updates (speed_scale, t_wave, t_rot)
        self.add_on_set_parameters_callback(self._on_parameters_set)

        # 6. Fleet & GCS command/state topics
        self.command_sub = self.create_subscription(
            String, '/swarm/command', self._swarm_command_callback, 10
        )
        self.reset_sub = self.create_subscription(
            Empty, '/swarm/reset', self._reset_callback, 10
        )
        self.set_task_sub = self.create_subscription(
            String, '/swarm/set_task', self._set_task_callback, 10
        )
        self.start_wave_sub = self.create_subscription(
            Empty, '/swarm/start_wave', self._start_wave_callback, 10
        )
        self.takeoff_sub = self.create_subscription(
            Empty, '/swarm/takeoff', self._start_wave_callback, 10
        )
        self.align_sub = self.create_subscription(
            Empty, '/swarm/align', self._align_command_callback, 10
        )
        self.land_sub = self.create_subscription(
            Empty, '/swarm/land', self._land_command_callback, 10
        )
        self.freeze_sub = self.create_subscription(
            Bool, '/swarm/hover_freeze', self._hover_freeze_callback, 10
        )
        self.estop_sub = self.create_subscription(
            Empty, '/swarm/emergency_stop', self._emergency_stop_callback, 10
        )
        self.arm_sub = self.create_subscription(
            Bool, '/swarm/arm', self._arm_command_callback, 10
        )

        self.state_pub = self.create_publisher(String, '/swarm/state', 10)
        self.timer = self.create_timer(self.dt, self._control_loop)

        geom_desc = (
            f'L_init={self.target_line_length:.2f}m (d={self.line_spacing:.2f}m, axis={self.line_axis_deg:.1f}deg)'
            if self.is_line_mode
            else f'R_init={self.target_radius:.2f}m, T_rot={self.t_rot:.1f}s'
        )
        self.get_logger().info(
            f'Initialized UnifiedHealingSwarmNode | formation={self.formation_type} | '
            f'self_healing={self.enable_self_healing} | N={self.num_drones} '
            f'{self.drone_namespaces} | source={self.localization_source} | '
            f'{geom_desc}, z_base={self.z_base:.2f}m, A={self.amplitude:.2f}m, '
            f'T_wave={self.t_wave:.1f}s, cycles={self.wave_cycles}, rate={self.rate_hz:.1f}Hz'
        )

    @property
    def is_line_mode(self) -> bool:
        return self.task_mode == 'line_wave'

    @property
    def formation_type(self) -> str:
        return 'LINE_WAVE' if self.is_line_mode else 'CIRCULAR_WAVE'

    def _active_wave_state(self) -> SwarmState:
        return SwarmState.LINE_WAVE if self.is_line_mode else SwarmState.CIRCULAR_WAVE

    def _active_align_state(self) -> SwarmState:
        return SwarmState.ALIGN_LINE if self.is_line_mode else SwarmState.ALIGN_CIRCLE

    def _effective_max_wave_duration(self) -> float:
        cycle_dur = (
            float(self.wave_cycles) * self.t_wave
            if self.wave_cycles > 0 and self.t_wave > 0.0
            else 0.0
        )
        if self.max_wave_duration > 0.0 and cycle_dur > 0.0:
            return min(self.max_wave_duration, cycle_dur)
        return self.max_wave_duration if self.max_wave_duration > 0.0 else cycle_dur

    def _refresh_target_geometry(self, n_active: int) -> None:
        if self.is_line_mode:
            self.target_radius = 0.0
            self.target_line_length = compute_target_line_length(
                n_active=n_active,
                line_spacing=self.line_spacing,
                d_safe=self.d_safe,
            )
        else:
            self.target_radius = compute_target_radius(
                n_active=n_active,
                d_safe=self.d_safe,
                requested_radius=self.requested_radius,
                n_initial=self.num_drones,
            )
            self.target_line_length = 0.0

    def _now_sec(self) -> float:
        """Return strictly ROS clock time in seconds."""
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _validate_camera_fov(self) -> None:
        crest_z = self.z_base + self.amplitude
        if self.is_line_mode:
            fits, half_len, max_half = check_line_camera_fov(
                n_active=self.num_drones,
                line_spacing=self.line_spacing,
                ceiling_height=self.ceiling_height,
                z_base=self.z_base,
                amplitude=self.amplitude,
                camera_hfov_deg=self.camera_hfov_deg,
                margin=0.08,
                d_safe=self.d_safe,
                line_axis_deg=self.line_axis_deg,
                camera_aspect_ratio=self.camera_aspect_ratio,
                camera_wide_axis=self.camera_wide_axis,
                dual_camera_offset_x=self.dual_camera_offset_x,
            )
            if not fits:
                self.get_logger().warn(
                    f'Overhead FOV advisory (Line Wave): half-span L/2={half_len:.2f}m exceeds '
                    f'crest camera limit {max_half:.2f}m at crest z={crest_z:.2f}m '
                    f'(axis={self.line_axis_deg:.1f}deg, wide_axis={self.camera_wide_axis}, AR={self.camera_aspect_ratio:.2f}).'
                )
            else:
                self.get_logger().info(
                    f'Overhead FOV check passed (Line Wave): L/2={half_len:.2f}m <= '
                    f'{max_half:.2f}m at crest z={crest_z:.2f}m.'
                )
        else:
            usable_x, usable_y = compute_camera_fov_half_spans(
                ceiling_height=self.ceiling_height,
                z_eval=crest_z,
                camera_hfov_deg=self.camera_hfov_deg,
                camera_aspect_ratio=self.camera_aspect_ratio,
                camera_wide_axis=self.camera_wide_axis,
                dual_camera_offset_x=self.dual_camera_offset_x,
                margin_m=0.08,
            )
            r_max = min(usable_x, usable_y)
            if self.target_radius > r_max:
                self.get_logger().warn(
                    f'Overhead FOV warning (Circular Wave): R={self.target_radius:.2f}m exceeds '
                    f'10ft camera margin R_max={r_max:.2f}m at crest z={crest_z:.2f}m.'
                )
            else:
                self.get_logger().info(
                    f'Overhead FOV check passed (Circular Wave): R={self.target_radius:.2f}m <= '
                    f'R_max={r_max:.2f}m at crest z={crest_z:.2f}m.'
                )

    def _record_event(
        self, now_sec: float, ev_type: str, drone_id: Optional[str], detail: str
    ) -> None:
        self.recent_events.append(
            {
                'ts': round(max(0.0, float(now_sec)), 3),
                'type': ev_type,
                'drone_id': drone_id,
                'detail': detail,
            }
        )

    def _set_cmd_ack(
        self,
        cmd_id: str,
        action: str,
        ok: bool,
        message: str,
        now_sec: Optional[float] = None,
        publish: bool = True,
    ) -> None:
        ts = (
            float(now_sec)
            if (now_sec is not None and now_sec >= 0.0)
            else max(0.0, self._now_sec())
        )
        self.last_cmd_ack = {
            'cmd_id': str(cmd_id),
            'action': str(action),
            'ok': bool(ok),
            'message': str(message),
            'timestamp': round(ts, 3),
        }
        if publish:
            self._publish_swarm_state(ts, force=True)

    def _begin_speed_ramp(
        self,
        wave_target: float,
        rot_target: float,
        speed_display: float,
    ) -> None:
        self._wave_speed_start = self._wave_speed_cur
        self._rot_speed_start = self._rot_speed_cur
        self._speed_ramp_start = self.speed_scale_current
        self._wave_speed_target = float(wave_target)
        self._rot_speed_target = float(rot_target)
        self.speed_scale_target = float(speed_display)
        self._speed_ramp_elapsed = 0.0
        self._speed_ramp_active = True

    def _advance_speed_ramp(self, dt_step: float) -> None:
        if not self._speed_ramp_active:
            return
        self._speed_ramp_elapsed = min(
            self.speed_ramp_sec, self._speed_ramp_elapsed + dt_step
        )
        tau = min(1.0, max(0.0, self._speed_ramp_elapsed / self.speed_ramp_sec))
        s, _ = quintic_profile(tau, self.speed_ramp_sec)
        self.speed_scale_current = (
            self._speed_ramp_start
            + (self.speed_scale_target - self._speed_ramp_start) * s
        )
        self._wave_speed_cur = (
            self._wave_speed_start
            + (self._wave_speed_target - self._wave_speed_start) * s
        )
        self._rot_speed_cur = (
            self._rot_speed_start
            + (self._rot_speed_target - self._rot_speed_start) * s
        )
        if tau >= 1.0 - 1e-12:
            self.speed_scale_current = self.speed_scale_target
            self._wave_speed_cur = self._wave_speed_target
            self._rot_speed_cur = self._rot_speed_target
            self._speed_ramp_active = False

    def _on_parameters_set(self, params: List[Any]) -> SetParametersResult:
        """Validate dynamic speed_scale / t_wave / t_rot parameter updates."""
        pending_wave: Optional[float] = None
        pending_rot: Optional[float] = None
        pending_speed: Optional[float] = None

        for p in params:
            name = str(p.name)
            val = p.value
            if name not in ('speed_scale', 't_wave', 't_rot'):
                continue
            if (
                isinstance(val, bool)
                or not isinstance(val, (int, float))
                or not math.isfinite(float(val))
            ):
                return SetParametersResult(
                    successful=False,
                    reason=f'Parameter {name} must be a finite positive number',
                )
            fval = float(val)
            if name == 'speed_scale':
                if fval < 0.25 or fval > 1.50:
                    return SetParametersResult(
                        successful=False,
                        reason='speed_scale must be within [0.25, 1.50]',
                    )
                pending_speed = fval
                pending_wave = fval
                pending_rot = fval
            elif name == 't_wave':
                if fval <= 0.0 or fval < self.min_t_wave_sec:
                    return SetParametersResult(
                        successful=False,
                        reason=f't_wave must be >= min_t_wave_sec ({self.min_t_wave_sec:.2f}s)',
                    )
                if self._base_t_wave > 0.0:
                    pending_wave = self._base_t_wave / fval
                    if pending_speed is None:
                        pending_speed = pending_wave
            elif name == 't_rot':
                if fval <= 0.0 or fval < self.min_t_rot_sec:
                    return SetParametersResult(
                        successful=False,
                        reason=f't_rot must be >= min_t_rot_sec ({self.min_t_rot_sec:.2f}s)',
                    )
                if self._base_t_rot > 0.0:
                    pending_rot = self._base_t_rot / fval
                    if pending_speed is None:
                        pending_speed = pending_rot

        if (
            pending_wave is not None
            or pending_rot is not None
            or pending_speed is not None
        ):
            w_tgt = pending_wave if pending_wave is not None else self._wave_speed_target
            r_tgt = pending_rot if pending_rot is not None else self._rot_speed_target
            s_tgt = pending_speed if pending_speed is not None else self.speed_scale_target
            self._begin_speed_ramp(w_tgt, r_tgt, s_tgt)
        return SetParametersResult(successful=True, reason='Accepted parameter update')

    def _transition_to(
        self,
        next_state: SwarmState,
        now_sec: float,
        detail: Optional[str] = None,
    ) -> None:
        prev_state = self.state
        self.state = next_state
        self.state_start_time = now_sec
        if prev_state != next_state:
            msg_detail = (
                detail
                if detail is not None
                else f'{prev_state.value} -> {next_state.value}'
            )
            self._record_event(now_sec, 'STATE_CHANGE', self.suspect_drone, msg_detail)
            self.get_logger().info(f'[FSM] {msg_detail}')
        self._publish_swarm_state(max(0.0, now_sec), force=True)

    def _current_cmd_or_odom_pos(self, ns: str) -> Tuple[float, float, float]:
        if ns in self.last_commanded_poses:
            return self.last_commanded_poses[ns]
        rec = self.fault_monitor.records.get(ns)
        if rec is not None and rec.has_odom:
            return (rec.x, rec.y, rec.z)
        return (self.center_x, self.center_y, self.z_base)

    def _current_cmd_vel(self, ns: str) -> Tuple[float, float, float]:
        return self.last_commanded_vels.get(ns, (0.0, 0.0, 0.0))

    def _line_slot_world_xy(self, ns: str) -> Tuple[float, float]:
        (u_x, u_y), _ = compute_line_unit_vectors(self.line_axis_deg)
        s_k = self.drone_line_offset.get(ns, 0.0)
        return self.center_x + s_k * u_x, self.center_y + s_k * u_y

    def _is_formation_airborne(self) -> bool:
        return self.state in (
            SwarmState.ALIGN_CIRCLE,
            SwarmState.CIRCULAR_WAVE,
            SwarmState.ALIGN_LINE,
            SwarmState.LINE_WAVE,
            SwarmState.FAULT_FLY_GRACE,
            SwarmState.FAULT_HOVER_WAIT,
            SwarmState.KILL_AND_CLEAR,
            SwarmState.OBSTACLE_HOLD,
            SwarmState.SINGLE_LAND_HOLD,
            SwarmState.LEVEL_Z,
            SwarmState.RECONFIG_XY,
            SwarmState.DEGRADED_HOVER,
        )

    def _missing_odom_list(self, now_sec: float) -> List[str]:
        return [
            ns
            for ns in self.active_drones
            if not (
                self.fault_monitor.records[ns].has_odom
                and self.fault_monitor.odom_age_sec(ns, now_sec)
                <= self.watchdog_timeout * 2.0
            )
        ]

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _odom_callback(self, msg: Odometry, drone_ns: str) -> None:
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            now_sec = (
                float(msg.header.stamp.sec)
                + float(msg.header.stamp.nanosec) * 1e-9
            )
        if self.ignore_odom_until_sec > 0.0 and now_sec < self.ignore_odom_until_sec:
            return

        t_msg = (
            float(msg.header.stamp.sec)
            + float(msg.header.stamp.nanosec) * 1e-9
        )
        prev_t = self.last_msg_sim_time.get(drone_ns)
        if prev_t is not None and t_msg > 0.0 and t_msg < prev_t - 0.5:
            self.get_logger().warn(
                'Detected simulation clock rollback; resetting trajectory generator.'
            )
            self._reset_internal(now_sec=t_msg)
            return
        if t_msg > 0.0:
            self.last_msg_sim_time[drone_ns] = t_msg

        pos = msg.pose.pose.position
        lin = msg.twist.twist.linear
        vz_opt: Optional[float] = (
            float(lin.z) if math.isfinite(lin.z) else None
        )
        rec = self.fault_monitor.records.get(drone_ns)
        if (
            vz_opt is not None
            and abs(vz_opt) < 1e-6
            and rec is not None
            and rec.has_odom
            and abs(float(pos.z) - rec.z) > 0.005
        ):
            vz_opt = None

        self.fault_monitor.update_odometry(
            drone_id=drone_ns,
            x=float(pos.x),
            y=float(pos.y),
            z=float(pos.z),
            now=now_sec,
            vz=vz_opt,
        )
        self.last_valid_odom_time[drone_ns] = float(now_sec)
        rec_after = self.fault_monitor.records.get(drone_ns)
        if rec_after is not None and drone_ns in self.odom_vz_history:
            self.odom_vz_history[drone_ns].append(
                (float(now_sec), float(rec_after.z), float(rec_after.vz))
            )

    def _swarm_command_callback(self, msg: String) -> None:
        """Process structured JSON commands on /swarm/command."""
        now_sec = self._now_sec()
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError) as exc:
            self._set_cmd_ack('unknown', 'INVALID_JSON', False, f'Bad JSON: {exc}', now_sec)
            return

        if not isinstance(payload, dict):
            self._set_cmd_ack(
                'unknown', 'INVALID_PAYLOAD', False, 'Expected JSON object', now_sec
            )
            return

        cmd_id = str(payload.get('cmd_id', '0'))
        action = str(payload.get('action', '')).strip().upper()
        drone_id = str(payload.get('drone_id', '')).strip()
        reason = str(payload.get('reason', 'manual_disarm')).strip() or 'manual_disarm'

        if action == 'ESTOP':
            self._execute_remote_estop(now_sec)
            self._set_cmd_ack(
                cmd_id, action, True, 'Executed latched remote emergency stop', now_sec
            )
            return

        if action == 'RESET_SESSION':
            self._reset_internal(now_sec=max(0.0, now_sec))
            self._set_cmd_ack(
                cmd_id, action, True, 'Reset swarm session to WAITING_ODOM', now_sec
            )
            return

        if action == 'START_SWARM':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    'Cannot start while Remote E-Stop is latched; reset session first',
                    now_sec,
                )
                return
            if self.state == SwarmState.READY_TO_START:
                missing = self._missing_odom_list(now_sec)
                self.missing_odom_drones = missing
                if missing:
                    self._transition_to(
                        SwarmState.WAITING_ODOM,
                        now_sec,
                        f'READY_TO_START -> WAITING_ODOM (lost odom on {missing})',
                    )
                    self._set_cmd_ack(
                        cmd_id,
                        action,
                        False,
                        f'Blocked: missing odometry from {missing}',
                        now_sec,
                    )
                    return
                self._record_event(
                    max(0.0, now_sec),
                    'START_SWARM',
                    None,
                    'Operator issued START_SWARM; entering TAKEOFF',
                )
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    True,
                    'Entering TAKEOFF',
                    now_sec,
                    publish=False,
                )
                self._begin_takeoff_from_ready(now_sec)
                return
            if self.state == SwarmState.WAITING_ODOM:
                missing = self._missing_odom_list(now_sec)
                self.missing_odom_drones = missing
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    f'Blocked: missing odometry from {missing}',
                    now_sec,
                )
                return
            if self.state in (SwarmState.GLOBAL_FAILSAFE, SwarmState.COMPLETED):
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    f'Swarm halted in {self.state.value}',
                    now_sec,
                )
                return
            self._set_cmd_ack(
                cmd_id,
                action,
                False,
                f'Swarm already active in {self.state.value}',
                now_sec,
            )
            return

        if action == 'SET_SPEED':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id, action, False, 'Cannot adjust speed while Remote E-Stop is latched', now_sec
                )
                return
            if self.state not in self.ALLOWED_SPEED_STATES:
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    f'SET_SPEED rejected in state {self.state.value}',
                    now_sec,
                )
                return
            raw_scale = (
                payload.get('speed_scale')
                if 'speed_scale' in payload
                else payload.get('scale')
            )
            raw_tw = payload.get('t_wave')
            raw_tr = payload.get('t_rot')

            w_tgt = self._wave_speed_target
            r_tgt = self._rot_speed_target
            disp_tgt = self.speed_scale_target

            if raw_scale is not None:
                if (
                    isinstance(raw_scale, bool)
                    or not isinstance(raw_scale, (int, float))
                    or not math.isfinite(float(raw_scale))
                    or float(raw_scale) <= 0.0
                ):
                    self._set_cmd_ack(
                        cmd_id, action, False, 'Invalid speed_scale (must be > 0)', now_sec
                    )
                    return
                clamped_s = max(0.25, min(1.50, float(raw_scale)))
                w_tgt = clamped_s
                r_tgt = clamped_s
                disp_tgt = clamped_s
                self._begin_speed_ramp(w_tgt, r_tgt, disp_tgt)
                self._record_event(
                    max(0.0, now_sec),
                    'SET_SPEED',
                    None,
                    f'Wave speed target -> {clamped_s:.2f}x (ramp {self.speed_ramp_sec:.2f}s)',
                )
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    True,
                    f'Ramping speed_scale -> {clamped_s:.2f}x',
                    now_sec,
                )
                return

            if raw_tw is not None or raw_tr is not None:
                msg_parts: List[str] = []
                if raw_tw is not None:
                    if (
                        isinstance(raw_tw, bool)
                        or not isinstance(raw_tw, (int, float))
                        or not math.isfinite(float(raw_tw))
                        or float(raw_tw) <= 0.0
                    ):
                        self._set_cmd_ack(cmd_id, action, False, 'Invalid t_wave (must be > 0)', now_sec)
                        return
                    tw_clamped = max(self.min_t_wave_sec, float(raw_tw))
                    if self._base_t_wave > 0.0:
                        w_tgt = self._base_t_wave / tw_clamped
                    msg_parts.append(f'Tw={tw_clamped:.2f}s')
                if raw_tr is not None:
                    if (
                        isinstance(raw_tr, bool)
                        or not isinstance(raw_tr, (int, float))
                        or not math.isfinite(float(raw_tr))
                        or float(raw_tr) <= 0.0
                    ):
                        self._set_cmd_ack(cmd_id, action, False, 'Invalid t_rot (must be > 0)', now_sec)
                        return
                    tr_clamped = max(self.min_t_rot_sec, float(raw_tr))
                    if self._base_t_rot > 0.0:
                        r_tgt = self._base_t_rot / tr_clamped
                    msg_parts.append(f'Tr={tr_clamped:.2f}s')
                disp_tgt = w_tgt if raw_tw is not None else r_tgt
                self._begin_speed_ramp(w_tgt, r_tgt, disp_tgt)
                desc = ', '.join(msg_parts)
                self._record_event(
                    max(0.0, now_sec),
                    'SET_SPEED',
                    None,
                    f'Period override target -> {desc}',
                )
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    True,
                    f'Ramping wave periods ({desc})',
                    now_sec,
                )
                return

            self._set_cmd_ack(
                cmd_id,
                action,
                False,
                'SET_SPEED requires speed_scale or t_wave/t_rot',
                now_sec,
            )
            return

        if action == 'LAND_DRONE':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id, action, False, 'Remote E-Stop already latched', now_sec
                )
                return
            allowed_land_drone_states = (
                SwarmState.CIRCULAR_WAVE,
                SwarmState.LINE_WAVE,
                SwarmState.DEGRADED_HOVER,
                SwarmState.FAULT_FLY_GRACE,
                SwarmState.FAULT_HOVER_WAIT,
                SwarmState.ALIGN_CIRCLE,
                SwarmState.ALIGN_LINE,
            )
            if self.state not in allowed_land_drone_states:
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    f'LAND_DRONE rejected while in {self.state.value}',
                    now_sec,
                )
                return
            if drone_id not in self.drone_namespaces:
                self._set_cmd_ack(
                    cmd_id, action, False, f'Unknown drone_id {drone_id}', now_sec
                )
                return
            if drone_id not in self.active_drones:
                self._set_cmd_ack(
                    cmd_id, action, False, f'{drone_id} is not active', now_sec
                )
                return
            self._set_cmd_ack(
                cmd_id,
                action,
                True,
                f'Landing {drone_id} while survivors hold hover',
                now_sec,
                publish=False,
            )
            self._begin_single_drone_land(drone_id, reason or 'operator_land', now_sec)
            return

        if action == 'CONFIRM_FLOOR_CLEAR':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id, action, False, 'Remote E-Stop already latched', now_sec
                )
                return
            target_id = drone_id
            if not target_id and len(self.obstacle_hold_drones) == 1:
                target_id = self.obstacle_hold_drones[0]
            if not target_id or target_id not in self.obstacle_hold_drones:
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    f'{drone_id or "<none>"} is not awaiting floor confirmation',
                    now_sec,
                )
                return
            self.obstacle_hold_drones = [
                ns for ns in self.obstacle_hold_drones if ns != target_id
            ]
            if target_id not in self.confirmed_grounded_drones:
                self.confirmed_grounded_drones.append(target_id)
            if self.clearing_drone_id == target_id:
                self.clearing_drone_id = None
            self._record_event(
                max(0.0, now_sec),
                'CONFIRM_FLOOR_CLEAR',
                target_id,
                f'Operator confirmed {target_id} floor clear ({reason})',
            )
            self._set_cmd_ack(
                cmd_id,
                action,
                True,
                f'Confirmed floor clear for {target_id}',
                now_sec,
                publish=(len(self.obstacle_hold_drones) > 0 or self.state != SwarmState.OBSTACLE_HOLD),
            )
            if len(self.obstacle_hold_drones) == 0 and self.state == SwarmState.OBSTACLE_HOLD:
                self._resume_reconfig_after_clearance(now_sec, f'OBSTACLE_HOLD -> cleared {target_id}')
            return

        if action == 'LAND_ALL':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id,
                    action,
                    False,
                    'Cannot land while Remote E-Stop is latched; reset session first',
                    now_sec,
                )
                return
            self._land_command_callback(Empty())
            self._set_cmd_ack(cmd_id, action, True, 'Initiated fleet safe landing', now_sec)
            return

        if action == 'KILL_DRONE':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id, action, False, 'Remote E-Stop already latched', now_sec
                )
                return
            if drone_id not in self.drone_namespaces:
                self._set_cmd_ack(
                    cmd_id, action, False, f'Unknown drone_id {drone_id}', now_sec
                )
                return
            if drone_id not in self.active_drones:
                self._set_cmd_ack(
                    cmd_id, action, True, f'{drone_id} already evicted', now_sec
                )
                return
            self.fault_monitor.request_manual_kill(drone_id, max(0.0, now_sec), reason)
            self.pending_manual_kills.append((drone_id, reason))
            if now_sec > 0.0:
                self._process_pending_manual_kills(now_sec)
            self._set_cmd_ack(
                cmd_id, action, True, f'Evicting {drone_id} ({reason})', now_sec
            )
            return

        if action == 'CANCEL_FAULT':
            if self.emergency_stopped:
                self._set_cmd_ack(
                    cmd_id, action, False, 'Cannot cancel Remote E-Stop without reset', now_sec
                )
                return
            target_opt = drone_id if drone_id else None
            cleared = self.fault_monitor.cancel_fault(target_opt)
            if self.suspect_drone and (
                target_opt is None or target_opt == self.suspect_drone
            ):
                self._record_event(
                    max(0.0, now_sec),
                    'FAULT_CANCELLED',
                    self.suspect_drone,
                    f'Operator cancelled fault on {self.suspect_drone}',
                )
                self._recover_from_fault_to_wave(max(0.0, now_sec))
            self._set_cmd_ack(
                cmd_id,
                action,
                True,
                f'Cleared fault state for {cleared}'
                if cleared
                else 'No active suspect fault',
                now_sec,
            )
            return

        self._set_cmd_ack(
            cmd_id, action or 'UNKNOWN', False, f'Unsupported action "{action}"', now_sec
        )

    def _per_drone_arm_callback(self, msg: Bool, drone_ns: str) -> None:
        desired = bool(msg.data)
        now_sec = self._now_sec()
        self.latest_armed[drone_ns] = desired
        self.fault_monitor.update_armed(drone_ns, desired)
        if (
            not desired
            and drone_ns in self.active_drones
            and not self.emergency_stopped
            and self.state
            not in (
                SwarmState.WAITING_ODOM,
                SwarmState.READY_TO_START,
                SwarmState.LAND,
                SwarmState.COMPLETED,
                SwarmState.GLOBAL_FAILSAFE,
            )
        ):
            if self.enable_self_healing and self.state not in (
                SwarmState.SINGLE_LAND_HOLD,
                SwarmState.KILL_AND_CLEAR,
                SwarmState.OBSTACLE_HOLD,
            ):
                self.fault_monitor.request_manual_kill(
                    drone_ns, max(0.0, now_sec), 'manual_disarm'
                )
                self.pending_manual_kills.append((drone_ns, 'manual_disarm'))
                if now_sec > 0.0:
                    self._process_pending_manual_kills(now_sec)
            elif self.publish_cmd_vel:
                self.vel_pubs[drone_ns].publish(Twist())

    def _per_drone_armed_status_callback(self, msg: Bool, drone_ns: str) -> None:
        """Observe controller-reported armed state feedback (used by Branch B kill verification)."""
        desired = bool(msg.data)
        self.latest_armed[drone_ns] = desired
        if self.state in (SwarmState.WAITING_ODOM, SwarmState.READY_TO_START):
            return
        now_sec = self._now_sec()
        # Ignore buffered idle-on-pad armed=False messages during the initial TAKEOFF controller handoff
        if (
            not desired
            and self.state == SwarmState.TAKEOFF
            and self.state_start_time is not None
            and (now_sec - self.state_start_time) < 0.75
        ):
            return
        self.fault_monitor.update_armed(drone_ns, desired)

    def _set_task_callback(self, msg: String) -> None:
        req = msg.data.strip().lower()
        if req == 'land':
            self._land_command_callback(Empty())
            return
        if req not in ('line_wave', 'circle_wave', 'circular_wave'):
            self.get_logger().warn(f'Ignoring unsupported task_mode "{msg.data}".')
            return
        norm_req = normalize_task_name(req, fallback=self.task_mode)
        if norm_req == 'line_wave' and not self.enable_line_wave:
            self.get_logger().warn(
                'line_wave requested, but enable_line_wave:=False; staying in circle_wave.'
            )
            return

        prev_mode = self.task_mode
        self.task_mode = norm_req
        self._xy_breach_streak = 0
        self._refresh_target_geometry(len(self.active_drones))
        now_sec = self._now_sec()
        self._record_event(
            max(0.0, now_sec), 'MODE_SWITCH', None, f'Task mode -> {self.formation_type}'
        )

        if (
            self.emergency_stopped
            or self.swarm_disarmed
            or self.state in (SwarmState.WAITING_ODOM, SwarmState.READY_TO_START)
        ):
            self.current_radius = self.target_radius
            self.current_line_length = self.target_line_length
            self._publish_swarm_state(max(0.0, now_sec), force=True)
            return

        if self.state == SwarmState.COMPLETED:
            self._reset_internal(now_sec=now_sec)
            return

        if prev_mode != norm_req or self.state in (
            SwarmState.CIRCULAR_WAVE,
            SwarmState.LINE_WAVE,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.ALIGN_LINE,
        ):
            self.hover_frozen = False
            self.landing_requested = False
            if self.is_line_mode:
                self._seed_align_line_splines(now_sec, self.align_duration, initial=True)
                self._transition_to(SwarmState.ALIGN_LINE, now_sec)
            else:
                self._seed_polar_circle_splines(now_sec, self.align_duration)
                self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

    def _reset_internal(self, now_sec: float = 0.0) -> None:
        if self.publish_cmd_vel:
            zero_twist = Twist()
            for ns in self.drone_namespaces:
                self.vel_pubs[ns].publish(zero_twist)

        self.fault_monitor.reset(self.drone_namespaces)
        self.active_drones = list(self.drone_namespaces)
        self.evicted_drones.clear()
        self.missing_odom_drones = list(self.drone_namespaces)
        self.landing_drone = None
        self.landed_drones.clear()
        self.confirmed_grounded_drones.clear()
        self.obstacle_hold_drones.clear()
        self.pending_manual_kills.clear()
        self.suspect_drone = None
        self.early_proximity_triggered = False
        self.clearing_drone_id = None
        self.latest_armed = {ns: None for ns in self.drone_namespaces}
        self.odom_vz_history = {ns: deque(maxlen=5) for ns in self.drone_namespaces}
        self.last_valid_odom_time.clear()
        self.kill_issued_time.clear()
        self._kill_floor_streak_sec.clear()
        self._kill_initial_z.clear()
        self._xy_breach_streak = 0
        self._single_land_phase = 'NONE'
        self._single_land_brake_mode = 'wave_gain'
        self._single_land_brake_elapsed = 0.0
        self._single_land_descent_elapsed = 0.0
        self._single_land_touchdown_streak = 0.0
        self._single_land_stall_streak = 0.0
        self._single_land_start_pose = None
        self._single_land_vz0 = 0.0
        self._single_land_duration = 2.5
        self._single_land_hold_poses.clear()

        self.center_locked = False
        self.center_x = 0.0
        self.center_y = 0.0
        self._refresh_target_geometry(len(self.active_drones))
        self.current_radius = self.target_radius
        self.current_line_length = self.target_line_length
        self.reconfig_progress = 0.0

        init_speed = max(
            0.25, min(1.50, float(self.get_parameter('speed_scale').value))
        )
        self.speed_scale_current = init_speed
        self.speed_scale_target = init_speed
        self._wave_speed_cur = init_speed
        self._wave_speed_start = init_speed
        self._wave_speed_target = init_speed
        self._rot_speed_cur = init_speed
        self._rot_speed_start = init_speed
        self._rot_speed_target = init_speed
        self._speed_ramp_start = init_speed
        self._speed_ramp_elapsed = 0.0
        self._speed_ramp_active = False
        self._prev_eff_omega_rot = None
        self._prev_eff_omega_wave = None

        self.wave_amp_gain = 0.0
        self.orbit_gain = 0.0
        self.wave_vel_gain = 0.0
        self._wave_ramp_elapsed = 0.0
        self._wave_resuming_from_hover = False
        self.wave_phase = 0.0
        self.wave_elapsed_active = 0.0

        self.takeoff_start_poses.clear()
        self.land_start_poses.clear()
        self.land_start_vz.clear()
        self.land_durations.clear()
        self.level_z_splines.clear()
        self.polar_splines.clear()
        self.line_splines.clear()
        self.brake_splines.clear()
        self.last_commanded_poses.clear()
        self.last_commanded_vels.clear()
        self.last_commanded_yaw.clear()
        self.last_msg_sim_time.clear()

        self.landing_requested = False
        self.hover_frozen = False
        self.emergency_stopped = False
        self.swarm_disarmed = False
        self._watchdog_frozen = False
        self._collision_frozen = False
        self._reconfig_separation_paused = False
        self._reconfig_pause_started_t = None

        if now_sec > 0.0:
            self.ignore_odom_until_sec = now_sec + 0.25
        else:
            self.ignore_odom_until_sec = -1.0

        self.state = SwarmState.WAITING_ODOM
        self.state_start_time = None
        self._record_event(
            max(0.0, now_sec), 'SWARM_RESET', None, 'Swarm reset to WAITING_ODOM'
        )
        self._publish_swarm_state(max(0.0, now_sec), force=True)

    def _reset_callback(self, _msg: Empty) -> None:
        self._reset_internal(now_sec=self._now_sec())

    def _begin_takeoff_from_ready(self, now_sec: float) -> None:
        """Snapshot grounded poses and launch TAKEOFF from READY_TO_START."""
        for ns in self.active_drones:
            rec = self.fault_monitor.records[ns]
            self.takeoff_start_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_vels[ns] = (0.0, 0.0, 0.0)
            self.fault_monitor.update_armed(ns, True)
        self._transition_to(
            SwarmState.TAKEOFF,
            now_sec,
            f'READY_TO_START -> TAKEOFF (center=({self.center_x:.2f}, {self.center_y:.2f}))',
        )

    def _start_wave_callback(self, _msg: Empty) -> None:
        # Remote E-Stop is strictly latched until explicit /swarm/reset or RESET_SESSION
        if self.emergency_stopped:
            return
        now_sec = self._now_sec()
        if self.state == SwarmState.READY_TO_START:
            missing = self._missing_odom_list(now_sec)
            self.missing_odom_drones = missing
            if missing:
                self._transition_to(
                    SwarmState.WAITING_ODOM,
                    now_sec,
                    f'READY_TO_START -> WAITING_ODOM (missing odom {missing})',
                )
                return
            self._record_event(
                max(0.0, now_sec),
                'START_SWARM',
                None,
                'Operator triggered /swarm/takeoff or /swarm/start_wave; entering TAKEOFF',
            )
            self._begin_takeoff_from_ready(now_sec)
            return
        if self.hover_frozen:
            self.hover_frozen = False
            return
        if (
            self.swarm_disarmed
            or self.state in (SwarmState.COMPLETED, SwarmState.GLOBAL_FAILSAFE)
            or len(self.evicted_drones) > 0
        ):
            self._reset_internal(now_sec=now_sec)

    def _align_command_callback(self, _msg: Empty) -> None:
        if self.emergency_stopped or self.swarm_disarmed:
            return
        if self.hover_frozen:
            self.hover_frozen = False
        now_sec = self._now_sec()
        if now_sec > 0.0 and self.state in (
            SwarmState.CIRCULAR_WAVE,
            SwarmState.LINE_WAVE,
        ):
            if self.is_line_mode:
                self._seed_align_line_splines(now_sec, self.align_duration, initial=False)
                self._transition_to(SwarmState.ALIGN_LINE, now_sec)
            else:
                self._seed_polar_circle_splines(now_sec, self.align_duration)
                self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

    def _hover_freeze_callback(self, msg: Bool) -> None:
        if self.emergency_stopped:
            return
        next_freeze = bool(msg.data)
        if next_freeze != self.hover_frozen:
            self.hover_frozen = next_freeze
            now_sec = self._now_sec()
            self._record_event(
                max(0.0, now_sec),
                'HOVER_FREEZE',
                None,
                'Hover freeze enabled' if next_freeze else 'Hover freeze released',
            )
            self._publish_swarm_state(max(0.0, now_sec), force=True)

    def _execute_remote_estop(self, now_sec: float) -> None:
        """Latch GLOBAL_FAILSAFE immediately, halt all setpoints, and broadcast state."""
        ts = max(0.0, float(now_sec))
        self.emergency_stopped = True
        self.swarm_disarmed = True
        self.hover_frozen = False
        self.landing_requested = False
        self.landing_drone = None
        self._single_land_phase = 'NONE'
        self._single_land_hold_poses.clear()
        self.suspect_drone = None
        self.early_proximity_triggered = False

        if self.publish_cmd_vel:
            zero_twist = Twist()
            for ns in self.active_drones:
                self.vel_pubs[ns].publish(zero_twist)

        for ns in self.drone_namespaces:
            self.fault_monitor.update_armed(ns, False)

        self.last_commanded_poses.clear()
        self.last_commanded_vels.clear()

        self._record_event(
            ts,
            'REMOTE_ESTOP',
            None,
            'Remote E-Stop latched; active trajectory setpoints halted across all drones',
        )
        prev = self.state
        self.state = SwarmState.GLOBAL_FAILSAFE
        self.state_start_time = ts
        if prev != SwarmState.GLOBAL_FAILSAFE:
            self._record_event(
                ts, 'STATE_CHANGE', None, f'{prev.value} -> GLOBAL_FAILSAFE (REMOTE_ESTOP)'
            )
        self.get_logger().error(
            f'[REMOTE E-STOP] Latched GLOBAL_FAILSAFE from {prev.value}; setpoints halted.'
        )
        self._publish_swarm_state(ts, force=True)

    def _emergency_stop_callback(self, _msg: Empty) -> None:
        self._execute_remote_estop(self._now_sec())

    def _arm_command_callback(self, msg: Bool) -> None:
        now_sec = self._now_sec()
        if bool(msg.data):
            if (
                self.emergency_stopped
                or self.swarm_disarmed
                or self.state in (SwarmState.COMPLETED, SwarmState.GLOBAL_FAILSAFE)
                or len(self.evicted_drones) > 0
            ):
                self._reset_internal(now_sec=now_sec)
        else:
            self.swarm_disarmed = True
            self.hover_frozen = False
            if self.publish_cmd_vel:
                zero_twist = Twist()
                for ns in self.active_drones:
                    self.vel_pubs[ns].publish(zero_twist)
            for ns in self.active_drones:
                self.fault_monitor.update_armed(ns, False)
            self._transition_to(
                SwarmState.COMPLETED,
                max(0.0, now_sec),
                'GLOBAL_DISARM -> COMPLETED',
            )

    def _land_command_callback(self, _msg: Empty) -> None:
        if self.emergency_stopped or self.swarm_disarmed:
            return
        if self.state in (
            SwarmState.LAND,
            SwarmState.COMPLETED,
            SwarmState.WAITING_ODOM,
            SwarmState.READY_TO_START,
            SwarmState.GLOBAL_FAILSAFE,
        ):
            return
        self.hover_frozen = False
        now_sec = self._now_sec()
        if now_sec > 0.0:
            self._begin_landing(now_sec)
        else:
            self.landing_requested = True

    # ------------------------------------------------------------------
    # Spline & Formation Seeding Helpers (Line Wave + Circular Wave)
    # ------------------------------------------------------------------
    def _seed_align_line_splines(
        self, now_sec: float, duration: float, initial: bool = True
    ) -> None:
        """Compute non-crossing 2D line slot assignment and seed LineReconfigSplines."""
        n_act = len(self.active_drones)
        self._refresh_target_geometry(n_act)

        current_xy: Dict[str, Tuple[float, float]] = {}
        for ns in self.active_drones:
            px, py, _ = self._current_cmd_or_odom_pos(ns)
            current_xy[ns] = (px, py)

        if initial:
            ordered_ids, target_xy, slot_offsets, wave_phases = (
                solve_initial_line_assignment(
                    current_xy=current_xy,
                    cx=self.center_x,
                    cy=self.center_y,
                    line_spacing=self.line_spacing,
                    line_axis_deg=self.line_axis_deg,
                    d_safe=self.d_safe,
                )
            )
        else:
            ordered_ids, target_xy, slot_offsets, wave_phases = (
                solve_line_contraction_slots(
                    current_xy=current_xy,
                    cx=self.center_x,
                    cy=self.center_y,
                    line_spacing=self.line_spacing,
                    line_axis_deg=self.line_axis_deg,
                    d_safe=self.d_safe,
                )
            )

        self.active_drones = list(ordered_ids)
        self.line_splines.clear()
        for ns in self.active_drones:
            px, py, pz = self._current_cmd_or_odom_pos(ns)
            vx, vy, vz = self._current_cmd_vel(ns)
            tx, ty = target_xy[ns]
            self.drone_line_offset[ns] = slot_offsets[ns]
            self.drone_phi[ns] = wave_phases[ns]
            self.line_splines[ns] = LineReconfigSpline(
                cx=self.center_x,
                cy=self.center_y,
                z_base=self.z_base,
                x0=px,
                y0=py,
                vx0=vx,
                vy0=vy,
                x_target=tx,
                y_target=ty,
                duration=duration,
                line_axis_deg=self.line_axis_deg,
                z0=pz,
                vz0=vz,
            )

        self._reconfig_spline_elapsed = 0.0
        self._reconfig_separation_paused = False
        self._reconfig_pause_started_t = None
        self.reconfig_progress = 0.0
        self.state_start_time = now_sec

    def _seed_polar_circle_splines(self, now_sec: float, duration: float) -> None:
        """Compute R_target & CCW minimum-displacement slots and seed polar splines."""
        n_act = len(self.active_drones)
        self._refresh_target_geometry(n_act)

        current_angles: Dict[str, float] = {}
        for idx, ns in enumerate(self.active_drones):
            px, py, _ = self._current_cmd_or_odom_pos(ns)
            dx = px - self.center_x
            dy = py - self.center_y
            if math.hypot(dx, dy) >= 0.05:
                raw_ang = math.atan2(dy, dx)
                prev_psi = self.drone_psi.get(ns, raw_ang)
                current_angles[ns] = prev_psi + wrap_angle_pi(raw_ang - prev_psi)
            else:
                current_angles[ns] = self.drone_psi.get(
                    ns, (2.0 * math.pi * idx) / float(max(1, n_act))
                )

        if n_act >= 2:
            ccw_ids, slot_targets, phase_offsets = solve_minimum_displacement_slots(
                current_angles
            )
            self.active_drones = list(ccw_ids)
        elif n_act == 1:
            only = self.active_drones[0]
            slot_targets = {only: current_angles[only]}
            phase_offsets = {only: 0.0}
        else:
            slot_targets = {}
            phase_offsets = {}

        self.polar_splines.clear()
        for ns in self.active_drones:
            px, py, _ = self._current_cmd_or_odom_pos(ns)
            vx, vy, _ = self._current_cmd_vel(ns)
            self.drone_phi[ns] = phase_offsets[ns]
            self.polar_splines[ns] = PolarReconfigSpline(
                cx=self.center_x,
                cy=self.center_y,
                z_base=self.z_base,
                x0=px,
                y0=py,
                vx0=vx,
                vy0=vy,
                r_target=self.target_radius,
                psi_target=slot_targets[ns],
                duration=duration,
            )

        self._reconfig_spline_elapsed = 0.0
        self._reconfig_separation_paused = False
        self._reconfig_pause_started_t = None
        self.reconfig_progress = 0.0
        self.state_start_time = now_sec

    def _seed_reconfig_splines_for_active_task(
        self, now_sec: float, duration: float
    ) -> None:
        if self.is_line_mode:
            self._seed_align_line_splines(now_sec, duration, initial=False)
        else:
            self._seed_polar_circle_splines(now_sec, duration)

    def _seed_level_z_splines(self, now_sec: float) -> None:
        """Seed 1D vertical splines to z_base with C1 Hermite continuity if moving."""
        self.level_z_splines.clear()
        for ns in self.active_drones:
            px, py, pz = self._current_cmd_or_odom_pos(ns)
            _, _, vz = self._current_cmd_vel(ns)
            self.level_z_splines[ns] = LevelZSpline(
                fixed_x=px,
                fixed_y=py,
                z0=pz,
                vz0=vz,
                z_target=self.z_base,
                duration=self.level_z_duration,
            )
        self.reconfig_progress = 0.0
        self.state_start_time = now_sec

    def _seed_brake_to_hold(self, duration: float) -> None:
        """Seed smooth C1 Hermite deceleration from current (pos, vel) to zero vel."""
        self.brake_splines.clear()
        for ns in self.active_drones:
            p0 = self._current_cmd_or_odom_pos(ns)
            v0 = self._current_cmd_vel(ns)
            speed = math.sqrt(v0[0] ** 2 + v0[1] ** 2 + v0[2] ** 2)
            if speed > 1e-4:
                p_stop = (
                    p0[0] + 0.5 * duration * v0[0],
                    p0[1] + 0.5 * duration * v0[1],
                    max(0.05, p0[2] + 0.5 * duration * v0[2]),
                )
            else:
                p_stop = p0
                v0 = (0.0, 0.0, 0.0)
            self.brake_splines[ns] = (p0, v0, p_stop)

    def _evaluate_brake_splines(self, elapsed: float, duration: float) -> None:
        tau = max(0.0, min(1.0, elapsed / max(1e-3, duration)))
        for ns in self.active_drones:
            entry = self.brake_splines.get(ns)
            if entry is None:
                p_hold = self._current_cmd_or_odom_pos(ns)
                self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))
                continue
            p0, v0, p_stop = entry
            speed = math.sqrt(v0[0] ** 2 + v0[1] ** 2 + v0[2] ** 2)
            if speed <= 1e-4 or tau >= 1.0:
                self._publish_drone_command(ns, p_stop, (0.0, 0.0, 0.0))
            else:
                x_v, vx_v = hermite_eval(p0[0], v0[0], p_stop[0], 0.0, tau, duration)
                y_v, vy_v = hermite_eval(p0[1], v0[1], p_stop[1], 0.0, tau, duration)
                z_v, vz_v = hermite_eval(p0[2], v0[2], p_stop[2], 0.0, tau, duration)
                self._publish_drone_command(ns, (x_v, y_v, z_v), (vx_v, vy_v, vz_v))

    def _begin_landing(self, now_sec: float) -> None:
        """Snapshot live (x0, y0, z0, downward vz0) per active drone and enter zero-bounce LAND."""
        self.land_start_poses.clear()
        self.land_start_vz.clear()
        self.land_durations.clear()

        for ns in self.active_drones:
            rec = self.fault_monitor.records.get(ns)
            if (
                rec is not None
                and rec.has_odom
                and self.fault_monitor.odom_age_sec(ns, now_sec) <= self.watchdog_timeout
            ):
                x0, y0, z0 = (float(rec.x), float(rec.y), float(rec.z))
                # Clamp upward vz > 0 to 0.0 (zero upward rebound); preserve smooth downward vz <= 0
                vz0 = min(0.0, float(rec.vz))
            else:
                x0, y0, z0 = self._current_cmd_or_odom_pos(ns)
                vz0 = min(0.0, float(self._current_cmd_vel(ns)[2]))
            self.land_start_poses[ns] = (x0, y0, z0)
            self.land_start_vz[ns] = vz0
            self.land_durations[ns] = compute_safe_land_duration(
                z0=z0,
                z_touchdown=self.z_touchdown,
                mean_descent_speed=self.land_descent_speed,
                max_peak_speed=self.land_max_peak_speed,
                min_duration=2.5,
            )

        self.landing_requested = False
        self.hover_frozen = False
        self.landing_drone = None
        self._single_land_phase = 'NONE'
        self._single_land_hold_poses.clear()
        self.suspect_drone = None
        self.early_proximity_triggered = False
        self.wave_amp_gain = 0.0
        self.orbit_gain = 0.0
        self.wave_vel_gain = 0.0
        self._prev_eff_omega_rot = None
        self._prev_eff_omega_wave = None
        self.fault_monitor.cancel_fault()

        max_dur = max(self.land_durations.values()) if self.land_durations else 2.5
        self._transition_to(
            SwarmState.LAND,
            now_sec,
            f'{self.state.value} -> LAND (T_max={max_dur:.2f}s, z_touchdown={self.z_touchdown:.2f}m)',
        )

    def _begin_single_drone_land(
        self, drone_id: str, reason: str, now_sec: float
    ) -> None:
        """Initiate SINGLE_LAND_HOLD: brake smoothly, hold N-1 frozen until target lands."""
        if drone_id == self.suspect_drone:
            self.suspect_drone = None
            self.early_proximity_triggered = False
        self.fault_monitor.cancel_fault(drone_id)
        self.hover_frozen = False

        self.landing_drone = drone_id
        self._single_land_phase = 'BRAKE'
        self._single_land_brake_elapsed = 0.0
        self._single_land_descent_elapsed = 0.0
        self._single_land_touchdown_streak = 0.0
        self._single_land_stall_streak = 0.0
        self._single_land_start_pose = None
        self._single_land_vz0 = 0.0
        self._single_land_duration = 2.5
        self._single_land_hold_poses.clear()

        if self.state in (
            SwarmState.CIRCULAR_WAVE,
            SwarmState.LINE_WAVE,
            SwarmState.FAULT_FLY_GRACE,
            SwarmState.FAULT_HOVER_WAIT,
        ):
            self._single_land_brake_mode = 'wave_gain'
            self._brake_alpha_start = self.wave_amp_gain
            self._brake_beta_start = 0.0 if self.is_line_mode else self.orbit_gain
            self._brake_gamma_start = self.wave_vel_gain
        else:
            self._single_land_brake_mode = 'hermite'
            self._seed_brake_to_hold(self.brake_ramp_sec)

        self._record_event(
            max(0.0, now_sec),
            'LAND_DRONE',
            drone_id,
            f'Single-drone soft land requested for {drone_id} ({reason})',
        )
        self._transition_to(
            SwarmState.SINGLE_LAND_HOLD,
            now_sec,
            f'{self.state.value} -> SINGLE_LAND_HOLD (target={drone_id})',
        )

    def _resume_reconfig_after_clearance(self, now_sec: float, detail: str) -> None:
        """Reset envelopes cleanly and transition from clearance/obstacle hold to LEVEL_Z or COMPLETED."""
        self.wave_amp_gain = 0.0
        self.orbit_gain = 0.0
        self.wave_vel_gain = 0.0
        self._prev_eff_omega_rot = None
        self._prev_eff_omega_wave = None
        self._xy_breach_streak = 0
        if len(self.active_drones) == 0:
            self._refresh_target_geometry(0)
            self.current_radius = 0.0
            self.current_line_length = 0.0
            self._transition_to(
                SwarmState.COMPLETED,
                now_sec,
                f'{detail} -> COMPLETED (no active survivors)',
            )
            return
        self._seed_level_z_splines(now_sec)
        self._transition_to(
            SwarmState.LEVEL_Z,
            now_sec,
            f'{detail} -> LEVEL_Z ({len(self.active_drones)} active drones)',
        )

    def _enter_active_wave_fresh(self, now_sec: float, detail: str) -> None:
        self._refresh_target_geometry(len(self.active_drones))
        self.current_radius = self.target_radius
        self.current_line_length = self.target_line_length
        self.wave_phase = 0.0
        self.wave_amp_gain = 0.0
        self.orbit_gain = 0.0
        self.wave_vel_gain = 0.0
        self._wave_ramp_elapsed = 0.0
        self._wave_resuming_from_hover = False
        self._prev_eff_omega_rot = None
        self._prev_eff_omega_wave = None
        self._xy_breach_streak = 0
        self.reconfig_progress = 1.0
        self.suspect_drone = None
        self.early_proximity_triggered = False

        geom_str = (
            f'L={self.current_line_length:.2f}m (d={self.line_spacing:.2f}m)'
            if self.is_line_mode
            else f'R={self.current_radius:.2f}m'
        )
        self._record_event(
            now_sec,
            'WAVE_RESYNC',
            None,
            f'Synchronized {len(self.active_drones)}-drone {self.formation_type} at {geom_str}',
        )
        self._transition_to(self._active_wave_state(), now_sec, detail)

    def _recover_from_fault_to_wave(self, now_sec: float) -> None:
        recovered_id = self.suspect_drone
        self.suspect_drone = None
        self.early_proximity_triggered = False
        if self.state == SwarmState.FAULT_HOVER_WAIT:
            self._wave_resuming_from_hover = True
            self._resume_elapsed = 0.0
            self._resume_beta_start = 0.0 if self.is_line_mode else self.orbit_gain
            self._resume_gamma_start = self.wave_vel_gain
        target_wave = self._active_wave_state()
        self._record_event(
            now_sec,
            'FAULT_RECOVERED',
            recovered_id,
            f'{recovered_id or "Suspect"} satisfied {self.recovery_hysteresis_sec:.2f}s recovery hysteresis',
        )
        self._transition_to(
            target_wave,
            now_sec,
            f'{self.state.value} -> {target_wave.value} (fault cleared)',
        )

    def _evict_and_enter_kill_and_clear(
        self, drone_id: str, reason: str, now_sec: float
    ) -> None:
        """Evict drone_id, cease its setpoints immediately, and handle phase transition."""
        rec_before = self.fault_monitor.records.get(drone_id)
        if drone_id in self.active_drones:
            self.active_drones = [ns for ns in self.active_drones if ns != drone_id]
        self.fault_monitor.evict_drone(drone_id, now_sec, reason)
        self.evicted_drones.append(
            {
                'drone_id': drone_id,
                'reason': reason,
                'evicted_at': round(float(now_sec), 3),
            }
        )
        if self.publish_cmd_vel and drone_id in self.vel_pubs:
            self.vel_pubs[drone_id].publish(Twist())

        self.kill_issued_time[drone_id] = max(0.0, float(now_sec))
        self._kill_floor_streak_sec[drone_id] = 0.0
        if rec_before is not None and rec_before.has_odom:
            self._kill_initial_z[drone_id] = float(rec_before.z)
        else:
            self._kill_initial_z.pop(drone_id, None)

        if self.landing_drone == drone_id:
            self.landing_drone = None
            self._single_land_phase = 'NONE'
            self._single_land_hold_poses.clear()

        self.last_commanded_poses.pop(drone_id, None)
        self.last_commanded_vels.pop(drone_id, None)
        self.last_commanded_yaw.pop(drone_id, None)
        self.drone_psi.pop(drone_id, None)
        self.drone_line_offset.pop(drone_id, None)
        self.drone_phi.pop(drone_id, None)
        self._prev_eff_omega_rot = None
        self._prev_eff_omega_wave = None

        self.clearing_drone_id = drone_id
        self.suspect_drone = None
        self.early_proximity_triggered = False

        self._record_event(
            now_sec,
            'DRONE_KILLED',
            drone_id,
            f'Evicted {drone_id} ({reason}); {len(self.active_drones)} active remaining',
        )
        self.get_logger().warn(
            f'[EVICTION] Evicted {drone_id} (reason={reason}); '
            f'active_drones={self.active_drones}'
        )

        if self.state in (SwarmState.WAITING_ODOM, SwarmState.READY_TO_START):
            if drone_id not in self.confirmed_grounded_drones:
                self.confirmed_grounded_drones.append(drone_id)
            self._refresh_target_geometry(len(self.active_drones))
            self.current_radius = self.target_radius
            self.current_line_length = self.target_line_length
            self._publish_swarm_state(now_sec, force=True)
            return

        if len(self.active_drones) == 0:
            self._refresh_target_geometry(0)
            self.current_radius = 0.0
            self.current_line_length = 0.0
            self._transition_to(
                SwarmState.COMPLETED,
                now_sec,
                f'Evicted last drone {drone_id} -> COMPLETED',
            )
            return

        if self.state == SwarmState.TAKEOFF:
            self.takeoff_start_poses.pop(drone_id, None)
            self._refresh_target_geometry(len(self.active_drones))
            self._publish_swarm_state(now_sec, force=True)
            return

        if self.state in (SwarmState.ALIGN_CIRCLE, SwarmState.ALIGN_LINE):
            # Re-seed C1 Hermite splines in-place with zero velocity jump
            if self.is_line_mode:
                self._seed_align_line_splines(now_sec, self.align_duration, initial=True)
            else:
                self._seed_polar_circle_splines(now_sec, self.align_duration)
            self._publish_swarm_state(now_sec, force=True)
            return

        # Airborne wave / level_z / reconfig / hover -> KILL_AND_CLEAR clearance hold
        # (seeded with C1 Hermite brake splines for zero velocity jump)
        self._seed_brake_to_hold(self.brake_ramp_sec)
        self._transition_to(
            SwarmState.KILL_AND_CLEAR,
            now_sec,
            f'{self.state.value} -> KILL_AND_CLEAR (evicted {drone_id})',
        )

    def _process_pending_manual_kills(self, now_sec: float) -> bool:
        handled = False
        while self.pending_manual_kills:
            drone_id, reason = self.pending_manual_kills.popleft()
            if drone_id in self.active_drones:
                self._evict_and_enter_kill_and_clear(drone_id, reason, now_sec)
                handled = True
        return handled

    def _min_active_separation(self, now_sec: float) -> Tuple[float, str, str]:
        """Compute minimum 3D Euclidean distance across airborne Line Wave drones."""
        min_d = float('inf')
        pair_a = ''
        pair_b = ''
        grounded_set = set(self.confirmed_grounded_drones)
        airborne_ids = [
            ns
            for ns in self.drone_namespaces
            if ns not in grounded_set
            and (
                self.fault_monitor.records[ns].has_odom
                or self.fault_monitor.records[ns].last_valid_pose is not None
            )
            and (
                ns not in self.active_drones
                or self.fault_monitor.odom_age_sec(ns, now_sec) <= self.watchdog_timeout
            )
        ]
        n = len(airborne_ids)
        for i in range(n):
            ra = self.fault_monitor.records[airborne_ids[i]]
            pa = (ra.x, ra.y, ra.z) if ra.has_odom else ra.last_valid_pose
            if pa is None:
                continue
            for j in range(i + 1, n):
                rb = self.fault_monitor.records[airborne_ids[j]]
                pb = (rb.x, rb.y, rb.z) if rb.has_odom else rb.last_valid_pose
                if pb is None:
                    continue
                dist = math.sqrt(
                    (pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2 + (pa[2] - pb[2]) ** 2
                )
                if dist < min_d:
                    min_d = dist
                    pair_a = airborne_ids[i]
                    pair_b = airborne_ids[j]
        return min_d, pair_a, pair_b

    def _min_airborne_separation_xy(self) -> Tuple[float, str, str]:
        """Circular-Wave-only 2D XY planar separation across all ungrounded drones."""
        min_d = float('inf')
        pair_a = ''
        pair_b = ''
        grounded_set = set(self.confirmed_grounded_drones)
        airborne_ids = [
            ns
            for ns in self.drone_namespaces
            if ns not in grounded_set
            and (
                self.fault_monitor.records[ns].has_odom
                or self.fault_monitor.records[ns].last_valid_pose is not None
            )
        ]
        n = len(airborne_ids)
        for i in range(n):
            ra = self.fault_monitor.records[airborne_ids[i]]
            pa = (ra.x, ra.y, ra.z) if ra.has_odom else ra.last_valid_pose
            if pa is None:
                continue
            for j in range(i + 1, n):
                rb = self.fault_monitor.records[airborne_ids[j]]
                pb = (rb.x, rb.y, rb.z) if rb.has_odom else rb.last_valid_pose
                if pb is None:
                    continue
                dist = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
                if dist < min_d:
                    min_d = dist
                    pair_a = airborne_ids[i]
                    pair_b = airborne_ids[j]
        return min_d, pair_a, pair_b

    # ------------------------------------------------------------------
    # 50 Hz Deterministic Control Loop
    # ------------------------------------------------------------------
    def _control_loop(self) -> None:
        now_sec = self._now_sec()
        if now_sec <= 0.0:
            return

        if self._last_loop_sec is None or now_sec < self._last_loop_sec:
            dt_step = self.dt
        else:
            dt_step = min(0.10, max(1e-4, now_sec - self._last_loop_sec))
        self._last_loop_sec = now_sec

        # Latched Remote E-Stop / global disarm: publish zero setpoints, only /swarm/state
        if self.emergency_stopped or self.swarm_disarmed:
            self._maybe_publish_periodic_state(now_sec)
            return

        # 1. Immediate Safe Land trigger from any airborne state
        if self.landing_requested and self.state not in (
            SwarmState.WAITING_ODOM,
            SwarmState.READY_TO_START,
            SwarmState.LAND,
            SwarmState.COMPLETED,
        ):
            self._begin_landing(now_sec)

        # 2. Execute any immediate manual KILL_DRONE commands
        if self.pending_manual_kills:
            self._process_pending_manual_kills(now_sec)
            if self.state == SwarmState.COMPLETED:
                return

        # 3. Legacy conservative 250 ms freeze mode when enable_self_healing == False
        if not self.enable_self_healing and self.state not in (
            SwarmState.WAITING_ODOM,
            SwarmState.READY_TO_START,
            SwarmState.LAND,
            SwarmState.COMPLETED,
        ):
            stale = [
                ns
                for ns in self.active_drones
                if ns != self.landing_drone
                and self.fault_monitor.odom_age_sec(ns, now_sec)
                > self.watchdog_timeout
            ]
            if stale:
                if not self._watchdog_frozen:
                    self.get_logger().error(
                        f'[LEGACY WATCHDOG] Odom stale on {stale}; holding last poses.'
                    )
                    self._watchdog_frozen = True
                for ns in self.active_drones:
                    p_hold = self._current_cmd_or_odom_pos(ns)
                    self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))
                self._maybe_publish_periodic_state(now_sec)
                return
            self._watchdog_frozen = False

        # 4. Step 50 Hz fault monitor (strictly exempt grounded/terminal/emergency states)
        suspect_list: List[str] = []
        if (
            self.enable_self_healing
            and self.state
            not in (
                SwarmState.WAITING_ODOM,
                SwarmState.READY_TO_START,
                SwarmState.LAND,
                SwarmState.COMPLETED,
                SwarmState.GLOBAL_FAILSAFE,
            )
        ):
            exempt_ids: Optional[Set[str]] = (
                {self.landing_drone}
                if (
                    self.state == SwarmState.SINGLE_LAND_HOLD
                    and self.landing_drone is not None
                )
                else None
            )
            suspect_list = self.fault_monitor.step(
                now=now_sec,
                dt=dt_step,
                formation_airborne=self._is_formation_airborne(),
                z_base=self.z_base,
                exempt_ids=exempt_ids,
            )
            if (
                self.fault_monitor.correlated_infra_fault
                and self.state != SwarmState.GLOBAL_FAILSAFE
                and len(self.active_drones) >= 2
            ):
                self._seed_brake_to_hold(self.brake_ramp_sec)
                self._record_event(
                    now_sec,
                    'CORRELATED_FAULT',
                    None,
                    'Correlated multi-drone fault within 1.50s -> GLOBAL_FAILSAFE',
                )
                self._transition_to(
                    SwarmState.GLOBAL_FAILSAFE,
                    now_sec,
                    f'{self.state.value} -> GLOBAL_FAILSAFE (correlated fault)',
                )

        # Advance mid-wave speed scale ramp once per tick in all allowed states (even if frozen)
        if self.state in self.ALLOWED_SPEED_STATES:
            self._advance_speed_ramp(dt_step)

        # 5. Dispatch active FSM state
        if self.state == SwarmState.WAITING_ODOM:
            self._step_waiting_odom(now_sec)
        elif self.state == SwarmState.READY_TO_START:
            self._step_ready_to_start(now_sec)
        elif self.state == SwarmState.TAKEOFF:
            self._step_takeoff(now_sec, suspect_list)
        elif self.state == SwarmState.ALIGN_CIRCLE:
            self._step_align_circle(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.ALIGN_LINE:
            self._step_align_line(now_sec, dt_step, suspect_list)
        elif self.state in (SwarmState.CIRCULAR_WAVE, SwarmState.LINE_WAVE):
            self._step_active_wave(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.FAULT_FLY_GRACE:
            self._step_fault_fly_grace(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.FAULT_HOVER_WAIT:
            self._step_fault_hover_wait(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.KILL_AND_CLEAR:
            self._step_kill_and_clear(now_sec, dt_step)
        elif self.state == SwarmState.OBSTACLE_HOLD:
            self._step_obstacle_hold(now_sec, dt_step)
        elif self.state == SwarmState.SINGLE_LAND_HOLD:
            self._step_single_land_hold(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.LEVEL_Z:
            self._step_level_z(now_sec, suspect_list)
        elif self.state == SwarmState.RECONFIG_XY:
            self._step_reconfig_xy(now_sec, dt_step, suspect_list)
        elif self.state == SwarmState.DEGRADED_HOVER:
            self._step_degraded_hover(now_sec)
        elif self.state == SwarmState.GLOBAL_FAILSAFE:
            self._step_global_failsafe(now_sec)
        elif self.state == SwarmState.LAND:
            self._step_land(now_sec)
        elif self.state == SwarmState.COMPLETED:
            for ns in self.active_drones:
                x0, y0, z0 = self.land_start_poses.get(
                    ns, self._current_cmd_or_odom_pos(ns)
                )
                z_rest = min(z0, self.z_touchdown)
                self._publish_drone_command(ns, (x0, y0, z_rest), (0.0, 0.0, 0.0))

        self._maybe_publish_periodic_state(now_sec)

    # ------------------------------------------------------------------
    # Individual State Handlers
    # ------------------------------------------------------------------
    def _step_waiting_odom(self, now_sec: float) -> None:
        if len(self.active_drones) == 0:
            self._transition_to(SwarmState.COMPLETED, now_sec)
            return

        missing = self._missing_odom_list(now_sec)
        self.missing_odom_drones = missing
        if missing:
            return

        if not self.center_locked:
            self.center_x = sum(
                self.fault_monitor.records[ns].x for ns in self.active_drones
            ) / float(len(self.active_drones))
            self.center_y = sum(
                self.fault_monitor.records[ns].y for ns in self.active_drones
            ) / float(len(self.active_drones))
            self.center_locked = True

        for ns in self.active_drones:
            rec = self.fault_monitor.records[ns]
            self.takeoff_start_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_vels[ns] = (0.0, 0.0, 0.0)

        if self.wait_for_start_cmd:
            self._transition_to(
                SwarmState.READY_TO_START,
                now_sec,
                f'WAITING_ODOM -> READY_TO_START (locked center=({self.center_x:.2f}, {self.center_y:.2f}); awaiting START_SWARM)',
            )
            return

        self._transition_to(
            SwarmState.TAKEOFF,
            now_sec,
            f'WAITING_ODOM -> TAKEOFF (locked center=({self.center_x:.2f}, {self.center_y:.2f}))',
        )

    def _step_ready_to_start(self, now_sec: float) -> None:
        """Hold grounded idle state while awaiting explicit START_SWARM or /swarm/takeoff."""
        missing = self._missing_odom_list(now_sec)
        self.missing_odom_drones = missing
        if missing:
            self._transition_to(
                SwarmState.WAITING_ODOM,
                now_sec,
                f'READY_TO_START -> WAITING_ODOM (odom lost on {missing})',
            )
            return
        if self.publish_cmd_vel:
            zero_twist = Twist()
            for ns in self.active_drones:
                self.vel_pubs[ns].publish(zero_twist)

    def _check_six_sec_fault_during_setup(
        self, now_sec: float, suspect_list: List[str]
    ) -> bool:
        """Evict any drone exceeding 6.0 s continuous fault during TAKEOFF/ALIGN/LEVEL_Z/RECONFIG."""
        if not self.enable_self_healing or not suspect_list:
            return False
        total_timeout = self.fly_grace_sec + self.hover_wait_sec
        for ns in suspect_list:
            rec = self.fault_monitor.records[ns]
            if (
                rec.fault_start_t is not None
                and (now_sec - rec.fault_start_t) >= total_timeout
            ):
                reason = rec.fault_reason or 'timeout_6s'
                self._evict_and_enter_kill_and_clear(ns, f'{reason}_6s', now_sec)
                return True
        return False

    def _step_takeoff(self, now_sec: float, suspect_list: List[str]) -> None:
        if self._check_six_sec_fault_during_setup(now_sec, suspect_list):
            return

        assert self.state_start_time is not None
        elapsed = now_sec - self.state_start_time
        tau = min(1.0, max(0.0, elapsed / self.takeoff_duration))
        s, ds_dt = quintic_profile(tau, self.takeoff_duration)

        all_settled = tau >= 1.0
        for ns in self.active_drones:
            x0, y0, z0 = self.takeoff_start_poses.get(
                ns, self._current_cmd_or_odom_pos(ns)
            )
            dz = self.z_base - z0
            pos = (x0, y0, z0 + dz * s)
            vel = (0.0, 0.0, dz * ds_dt)
            self._publish_drone_command(ns, pos, vel)

            rec = self.fault_monitor.records[ns]
            if ns not in suspect_list and abs(rec.z - self.z_base) > self.settle_tolerance:
                all_settled = False

        if all_settled or elapsed >= (self.takeoff_duration + 1.5):
            if len(self.active_drones) == 1:
                self._seed_reconfig_splines_for_active_task(
                    now_sec, self.reconfig_xy_duration
                )
                self._transition_to(SwarmState.RECONFIG_XY, now_sec)
            elif self.is_line_mode:
                self._seed_align_line_splines(now_sec, self.align_duration, initial=True)
                self._transition_to(SwarmState.ALIGN_LINE, now_sec)
            else:
                self._seed_polar_circle_splines(now_sec, self.align_duration)
                self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

    def _step_align_circle(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if self._check_six_sec_fault_during_setup(now_sec, suspect_list):
            return

        self._reconfig_spline_elapsed += dt_step
        elapsed = self._reconfig_spline_elapsed
        tau = min(1.0, max(0.0, elapsed / self.align_duration))
        self.reconfig_progress = tau

        all_settled = tau >= 1.0
        radii_now: List[float] = []
        for ns in self.active_drones:
            spline = self.polar_splines.get(ns)
            if spline is None:
                continue
            pos, vel, r_now, psi_now = spline.evaluate(elapsed)
            self.drone_psi[ns] = psi_now
            radii_now.append(r_now)
            yaw_tan = (
                wrap_angle_pi(psi_now + 0.5 * math.pi)
                if self.tangent_yaw
                else 0.0
            )
            self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)

            rec = self.fault_monitor.records[ns]
            err = math.sqrt(
                (rec.x - pos[0]) ** 2
                + (rec.y - pos[1]) ** 2
                + (rec.z - pos[2]) ** 2
            )
            if ns not in suspect_list and err > self.settle_tolerance:
                all_settled = False

        if radii_now:
            self.current_radius = sum(radii_now) / float(len(radii_now))

        if all_settled or elapsed >= (self.align_duration + 1.5):
            for ns in self.active_drones:
                sp = self.polar_splines.get(ns)
                if sp is not None:
                    self.drone_psi[ns] = sp.psi_end
            if len(self.active_drones) == 1:
                if self.auto_land_on_single_drone:
                    self._begin_landing(now_sec)
                else:
                    self.current_radius = 0.0
                    self._transition_to(SwarmState.DEGRADED_HOVER, now_sec)
            else:
                self._enter_active_wave_fresh(
                    now_sec, 'ALIGN_CIRCLE -> CIRCULAR_WAVE'
                )

    def _step_align_line(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if self._check_six_sec_fault_during_setup(now_sec, suspect_list):
            return

        self._reconfig_spline_elapsed += dt_step
        elapsed = self._reconfig_spline_elapsed
        tau = min(1.0, max(0.0, elapsed / self.align_duration))
        self.reconfig_progress = tau

        all_settled = tau >= 1.0
        proj_vals: List[float] = []
        for ns in self.active_drones:
            sp = self.line_splines.get(ns)
            if sp is None:
                continue
            pos, vel, proj_u = sp.evaluate(elapsed)
            proj_vals.append(proj_u)
            self._publish_drone_command(ns, pos, vel, yaw_rad=0.0)

            rec = self.fault_monitor.records[ns]
            err = math.sqrt(
                (rec.x - pos[0]) ** 2
                + (rec.y - pos[1]) ** 2
                + (rec.z - pos[2]) ** 2
            )
            if ns not in suspect_list and err > self.settle_tolerance:
                all_settled = False

        if len(proj_vals) >= 2:
            self.current_line_length = max(proj_vals) - min(proj_vals)
        else:
            self.current_line_length = 0.0

        if all_settled or elapsed >= (self.align_duration + 1.5):
            if len(self.active_drones) == 1:
                self.current_line_length = 0.0
                self.target_line_length = 0.0
                if self.auto_land_on_single_drone:
                    self._begin_landing(now_sec)
                else:
                    self._transition_to(SwarmState.DEGRADED_HOVER, now_sec)
            else:
                self._enter_active_wave_fresh(
                    now_sec, 'ALIGN_LINE -> LINE_WAVE'
                )

    def _compute_wave_envelopes_and_step(
        self, now_sec: float, dt_step: float, count_mission_time: bool
    ) -> None:
        """Advance decoupled wave/orbit envelopes, phases, and commands for active task."""
        if self.landing_requested:
            self._begin_landing(now_sec)
            return

        dalpha_dt = 0.0
        if self._wave_resuming_from_hover:
            self._resume_elapsed += 0.0 if self.hover_frozen else dt_step
            tau_res = min(1.0, max(0.0, self._resume_elapsed / self.brake_ramp_sec))
            s_res, _ = quintic_profile(tau_res, self.brake_ramp_sec)
            if self.is_line_mode:
                self.orbit_gain = 0.0
            else:
                self.orbit_gain = self._resume_beta_start + (
                    1.0 - self._resume_beta_start
                ) * s_res
            self.wave_vel_gain = self._resume_gamma_start + (
                1.0 - self._resume_gamma_start
            ) * s_res
            dalpha_dt = 0.0
            if tau_res >= 1.0:
                self._wave_resuming_from_hover = False
                if self.wave_amp_gain >= 0.999:
                    self.wave_amp_gain = 1.0
                    self._wave_ramp_elapsed = self.wave_ramp_duration
        else:
            if self._wave_ramp_elapsed < self.wave_ramp_duration:
                if not self.hover_frozen:
                    self._wave_ramp_elapsed = min(
                        self.wave_ramp_duration,
                        self._wave_ramp_elapsed + dt_step,
                    )
                tau_in = self._wave_ramp_elapsed / self.wave_ramp_duration
                s_in, ds_in = quintic_profile(tau_in, self.wave_ramp_duration)
                self.wave_amp_gain = s_in
                dalpha_dt = 0.0 if self.hover_frozen else ds_in
                self.orbit_gain = 0.0 if self.is_line_mode else s_in
                self.wave_vel_gain = s_in
            else:
                self.wave_amp_gain = 1.0
                self.orbit_gain = 0.0 if self.is_line_mode else 1.0
                self.wave_vel_gain = 1.0
                dalpha_dt = 0.0

        if self.hover_frozen:
            eff_omega_rot = 0.0
            eff_omega_wave = 0.0
            dalpha_dt = 0.0
            self._prev_eff_omega_rot = None
            self._prev_eff_omega_wave = None
        else:
            eff_omega_rot = (
                0.0
                if self.is_line_mode
                else (self.orbit_gain * self._rot_speed_cur * self._base_omega_rot)
            )
            eff_omega_wave = (
                self.wave_vel_gain * self._wave_speed_cur * self._base_omega_wave
            )
            w_wave_avg = (
                eff_omega_wave
                if self._prev_eff_omega_wave is None
                else 0.5 * (self._prev_eff_omega_wave + eff_omega_wave)
            )
            self.wave_phase = wrap_angle_pi(
                self.wave_phase + w_wave_avg * dt_step
            )
            self._prev_eff_omega_wave = eff_omega_wave
            if not self.is_line_mode:
                w_rot_avg = (
                    eff_omega_rot
                    if self._prev_eff_omega_rot is None
                    else 0.5 * (self._prev_eff_omega_rot + eff_omega_rot)
                )
                for ns in self.active_drones:
                    self.drone_psi[ns] = self.drone_psi[ns] + w_rot_avg * dt_step
                self._prev_eff_omega_rot = eff_omega_rot
            if count_mission_time:
                self.wave_elapsed_active += dt_step

        for ns in self.active_drones:
            phi_k = self.drone_phi.get(ns, 0.0)
            z_val, vz_val = eval_wave_z_vz(
                z_base=self.z_base,
                amplitude=self.amplitude,
                wave_phase=self.wave_phase,
                phi_k=phi_k,
                alpha=self.wave_amp_gain,
                dalpha_dt=dalpha_dt,
                eff_omega_wave=eff_omega_wave,
            )
            if self.is_line_mode:
                lx, ly = self._line_slot_world_xy(ns)
                self._publish_drone_command(
                    ns, (lx, ly, z_val), (0.0, 0.0, vz_val), yaw_rad=0.0
                )
            else:
                psi_k = self.drone_psi[ns]
                pos, vel = eval_polar_pose_vel(
                    cx=self.center_x,
                    cy=self.center_y,
                    z_val=z_val,
                    vz_val=vz_val,
                    r=self.current_radius,
                    dr_dt=0.0,
                    theta=psi_k,
                    dtheta_dt=eff_omega_rot,
                )
                yaw_tan = (
                    wrap_angle_pi(psi_k + 0.5 * math.pi)
                    if self.tangent_yaw
                    else 0.0
                )
                self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)

    def _step_active_wave(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if not self.is_line_mode:
            # Circular Wave: 2D XY planar cylindrical proximity guard (3-tick debounce + hysteresis)
            min_xy, pa, pb = self._min_airborne_separation_xy()
            if min_xy < self.d_safe_xy:
                self._xy_breach_streak += 1
            else:
                self._xy_breach_streak = 0

            if not self._collision_frozen and self._xy_breach_streak >= 3:
                self._collision_frozen = True
                self._prev_eff_omega_rot = None
                self._prev_eff_omega_wave = None
                self._record_event(
                    now_sec,
                    'PROXIMITY_2D_XY_BREACH',
                    pa,
                    f'2D XY separation {pa}<->{pb} d_xy={min_xy:.3f}m < {self.d_safe_xy:.2f}m (3 ticks); freezing phase',
                )
                self.get_logger().error(
                    f'[COLLISION GUARD 2D-XY] {pa}<->{pb} d_xy={min_xy:.3f}m < {self.d_safe_xy:.2f}m (3 ticks); freezing phase.'
                )
            elif self._collision_frozen and min_xy >= (self.d_safe_xy + 0.05):
                self._collision_frozen = False
                self._xy_breach_streak = 0

            if self._collision_frozen:
                for ns in self.active_drones:
                    p_hold = self._current_cmd_or_odom_pos(ns)
                    self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))
                return
        else:
            # Line Wave: preserve existing 3D Euclidean separation check unchanged
            min_d, pa, pb = self._min_active_separation(now_sec)
            if min_d < self.d_safe:
                if not self._collision_frozen:
                    self._collision_frozen = True
                    self._prev_eff_omega_rot = None
                    self._prev_eff_omega_wave = None
                    self.get_logger().error(
                        f'[COLLISION GUARD] {pa}<->{pb} d={min_d:.3f}m < {self.d_safe:.2f}m; freezing phase.'
                    )
                for ns in self.active_drones:
                    p_hold = self._current_cmd_or_odom_pos(ns)
                    self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))
                return
            self._collision_frozen = False

        if self.enable_self_healing and suspect_list:
            self.suspect_drone = suspect_list[0]
            self.early_proximity_triggered = False
            rec = self.fault_monitor.records[self.suspect_drone]
            wave_name = self.state.value
            self._record_event(
                now_sec,
                'FAULT_DETECTED',
                self.suspect_drone,
                f'{self.suspect_drone} entered FAULT_FLY_GRACE from {wave_name} ({rec.fault_reason})',
            )
            self._transition_to(
                SwarmState.FAULT_FLY_GRACE,
                now_sec,
                f'{wave_name} -> FAULT_FLY_GRACE (suspect={self.suspect_drone}, reason={rec.fault_reason})',
            )
            self._step_fault_fly_grace(now_sec, dt_step, suspect_list)
            return

        eff_max_dur = self._effective_max_wave_duration()
        if self.landing_requested or (
            eff_max_dur > 0.0 and self.wave_elapsed_active >= eff_max_dur
        ):
            self._begin_landing(now_sec)
            return

        self._compute_wave_envelopes_and_step(
            now_sec, dt_step, count_mission_time=True
        )

    def _enter_fault_hover_wait(self, now_sec: float, detail: str) -> None:
        self._brake_alpha_start = self.wave_amp_gain
        self._brake_beta_start = 0.0 if self.is_line_mode else self.orbit_gain
        self._brake_gamma_start = self.wave_vel_gain
        self._transition_to(SwarmState.FAULT_HOVER_WAIT, now_sec, detail)

    def _step_fault_fly_grace(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if self.suspect_drone is None or self.suspect_drone not in suspect_list:
            if not suspect_list:
                self._recover_from_fault_to_wave(now_sec)
                self._compute_wave_envelopes_and_step(
                    now_sec, dt_step, count_mission_time=True
                )
                return
            self.suspect_drone = suspect_list[0]

        rec = self.fault_monitor.records[self.suspect_drone]
        fault_elapsed = (
            (now_sec - rec.fault_start_t)
            if rec.fault_start_t is not None
            else (now_sec - (self.state_start_time or now_sec))
        )

        # 50 Hz proximity early-hold guard: 2D XY (Circular Wave) vs 3D Euclidean (Line Wave)
        eff_early_dist = (
            max(self.proximity_early_hold_dist, self.d_safe_xy + 0.05)
            if not self.is_line_mode
            else self.proximity_early_hold_dist
        )
        if self.fault_monitor.check_rear_end_proximity(
            suspect_id=self.suspect_drone,
            active_ids=list(self.drone_namespaces),
            proximity_early_hold_dist=eff_early_dist,
            now=now_sec,
            planar_xy=(not self.is_line_mode),
            confirmed_grounded=set(self.confirmed_grounded_drones),
        ):
            self.early_proximity_triggered = True
            self._record_event(
                now_sec,
                'EARLY_PROXIMITY_HOLD',
                self.suspect_drone,
                f'Neighbor < {eff_early_dist:.2f}m of {self.suspect_drone}; cutting fly-grace short',
            )
            self._enter_fault_hover_wait(
                now_sec,
                f'FAULT_FLY_GRACE -> FAULT_HOVER_WAIT (early proximity guard @ {fault_elapsed:.2f}s)',
            )
            self._step_fault_hover_wait(now_sec, dt_step, suspect_list)
            return

        if fault_elapsed >= self.fly_grace_sec - 1e-9:
            self._enter_fault_hover_wait(
                now_sec,
                f'FAULT_FLY_GRACE -> FAULT_HOVER_WAIT ({self.fly_grace_sec:.1f}s grace elapsed)',
            )
            self._step_fault_hover_wait(now_sec, dt_step, suspect_list)
            return

        self._compute_wave_envelopes_and_step(
            now_sec, dt_step, count_mission_time=False
        )

    def _step_fault_hover_wait(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if self.suspect_drone is None or self.suspect_drone not in suspect_list:
            if not suspect_list:
                self._recover_from_fault_to_wave(now_sec)
                self._compute_wave_envelopes_and_step(
                    now_sec, dt_step, count_mission_time=True
                )
                return
            self.suspect_drone = suspect_list[0]

        assert self.state_start_time is not None
        hover_elapsed = now_sec - self.state_start_time

        if hover_elapsed >= self.hover_wait_sec - 1e-9:
            rec = self.fault_monitor.records[self.suspect_drone]
            base_reason = rec.fault_reason or 'timeout'
            self._evict_and_enter_kill_and_clear(
                self.suspect_drone, f'{base_reason}_6s', now_sec
            )
            return

        # Constant-alpha smooth deceleration over brake_ramp_sec (zero altitude snap!)
        if hover_elapsed < self.brake_ramp_sec:
            tau_b = max(0.0, min(1.0, hover_elapsed / self.brake_ramp_sec))
            s_b, _ = quintic_profile(tau_b, self.brake_ramp_sec)
            self.wave_amp_gain = self._brake_alpha_start
            self.orbit_gain = (
                0.0
                if self.is_line_mode
                else (self._brake_beta_start * (1.0 - s_b))
            )
            self.wave_vel_gain = self._brake_gamma_start * (1.0 - s_b)
        else:
            self.wave_amp_gain = self._brake_alpha_start
            self.orbit_gain = 0.0
            self.wave_vel_gain = 0.0

        eff_omega_rot = (
            0.0
            if self.is_line_mode
            else (self.orbit_gain * self._rot_speed_cur * self._base_omega_rot)
        )
        eff_omega_wave = (
            self.wave_vel_gain * self._wave_speed_cur * self._base_omega_wave
        )
        w_wave_avg = (
            eff_omega_wave
            if self._prev_eff_omega_wave is None
            else 0.5 * (self._prev_eff_omega_wave + eff_omega_wave)
        )
        self.wave_phase = wrap_angle_pi(self.wave_phase + w_wave_avg * dt_step)
        self._prev_eff_omega_wave = eff_omega_wave

        w_rot_avg = (
            eff_omega_rot
            if self._prev_eff_omega_rot is None
            else 0.5 * (self._prev_eff_omega_rot + eff_omega_rot)
        )
        self._prev_eff_omega_rot = None if self.is_line_mode else eff_omega_rot

        for ns in self.active_drones:
            phi_k = self.drone_phi.get(ns, 0.0)
            z_val, vz_val = eval_wave_z_vz(
                z_base=self.z_base,
                amplitude=self.amplitude,
                wave_phase=self.wave_phase,
                phi_k=phi_k,
                alpha=self.wave_amp_gain,
                dalpha_dt=0.0,
                eff_omega_wave=eff_omega_wave,
            )
            if self.is_line_mode:
                lx, ly = self._line_slot_world_xy(ns)
                self._publish_drone_command(
                    ns, (lx, ly, z_val), (0.0, 0.0, vz_val), yaw_rad=0.0
                )
            else:
                self.drone_psi[ns] = self.drone_psi[ns] + w_rot_avg * dt_step
                psi_k = self.drone_psi[ns]
                pos, vel = eval_polar_pose_vel(
                    cx=self.center_x,
                    cy=self.center_y,
                    z_val=z_val,
                    vz_val=vz_val,
                    r=self.current_radius,
                    dr_dt=0.0,
                    theta=psi_k,
                    dtheta_dt=eff_omega_rot,
                )
                yaw_tan = (
                    wrap_angle_pi(psi_k + 0.5 * math.pi)
                    if self.tangent_yaw
                    else 0.0
                )
                self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)

    def _is_branch_b_tumble_corroborated(
        self, drone_id: str, t_kill: float, now_sec: float
    ) -> bool:
        """Return True when odom vanished after kill with disarm or downward-fall evidence."""
        last_t = self.last_valid_odom_time.get(drone_id)
        if last_t is None:
            return False
        odom_age = now_sec - last_t
        if odom_age <= 0.35:
            return False

        disarmed = self.latest_armed.get(drone_id) is False
        # Vanished BEFORE kill without explicit controller disarm cannot confirm Branch B
        if last_t < (t_kill - 0.10):
            return disarmed

        if disarmed:
            return True

        history = list(self.odom_vz_history.get(drone_id, ()))
        post_kill = [s for s in history if s[0] >= (t_kill - 0.10)]
        recent_3 = post_kill[-3:]
        if not recent_3:
            return False
        if any(sample_vz < -0.50 for (_, _, sample_vz) in recent_3):
            return True
        if len(recent_3) >= 2 and all(
            recent_3[i + 1][1] <= recent_3[i][1] + 1e-4
            for i in range(len(recent_3) - 1)
        ):
            span_drop = recent_3[0][1] - recent_3[-1][1]
            init_drop = (
                (self._kill_initial_z[drone_id] - recent_3[-1][1])
                if drone_id in self._kill_initial_z
                else 0.0
            )
            if max(span_drop, init_drop) >= 0.12 - 1e-9:
                return True
        return False

    def _step_kill_and_clear(self, now_sec: float, dt_step: float) -> None:
        assert self.state_start_time is not None
        elapsed = max(0.0, now_sec - self.state_start_time)
        self._evaluate_brake_splines(elapsed, self.brake_ramp_sec)

        if len(self.active_drones) == 0:
            self._transition_to(SwarmState.COMPLETED, now_sec)
            return

        drone_id = self.clearing_drone_id
        if drone_id is None:
            if elapsed >= self.brake_ramp_sec:
                self._resume_reconfig_after_clearance(now_sec, 'KILL_AND_CLEAR')
            return

        t_kill = self.kill_issued_time.get(drone_id, self.state_start_time)
        elapsed_since_kill = max(0.0, now_sec - t_kill)
        rec = self.fault_monitor.records[drone_id]
        last_t = self.last_valid_odom_time.get(drone_id)
        odom_age = (now_sec - last_t) if last_t is not None else float('inf')

        # Branch A: Fresh floor confirmation <= floor_z_threshold for floor_confirm_sec
        if (
            rec.has_odom
            and odom_age <= 0.30
            and rec.z <= self.floor_z_threshold
            and abs(rec.vz) <= self.floor_vz_threshold
        ):
            self._kill_floor_streak_sec[drone_id] = (
                self._kill_floor_streak_sec.get(drone_id, 0.0) + dt_step
            )
        else:
            self._kill_floor_streak_sec[drone_id] = 0.0

        survivors_braked = (elapsed >= self.brake_ramp_sec - 1e-9) or all(
            math.hypot(self._current_cmd_vel(ns)[0], self._current_cmd_vel(ns)[1]) <= 1e-3
            for ns in self.active_drones
        )

        if (
            self._kill_floor_streak_sec.get(drone_id, 0.0)
            >= self.floor_confirm_sec - 1e-9
            and survivors_braked
        ):
            if drone_id not in self.confirmed_grounded_drones:
                self.confirmed_grounded_drones.append(drone_id)
            self.obstacle_hold_drones = [
                ns for ns in self.obstacle_hold_drones if ns != drone_id
            ]
            self.clearing_drone_id = None
            self._record_event(
                now_sec,
                'KILL_BRANCH_A',
                drone_id,
                f'{drone_id} confirmed grounded <= {self.floor_z_threshold:.2f}m for {self.floor_confirm_sec:.2f}s',
            )
            self._resume_reconfig_after_clearance(
                now_sec, f'KILL_AND_CLEAR Branch A ({drone_id} grounded)'
            )
            return

        # Branch B: Killed & tumbled mid-air (post-kill odom loss + corroboration + 1.50 s wait)
        if self._is_branch_b_tumble_corroborated(drone_id, t_kill, now_sec):
            if (
                elapsed_since_kill >= self.kill_ballistic_wait_sec - 1e-9
                and survivors_braked
            ):
                if drone_id not in self.confirmed_grounded_drones:
                    self.confirmed_grounded_drones.append(drone_id)
                self.obstacle_hold_drones = [
                    ns for ns in self.obstacle_hold_drones if ns != drone_id
                ]
                self.clearing_drone_id = None
                self._record_event(
                    now_sec,
                    'KILL_BRANCH_B',
                    drone_id,
                    f'{drone_id} verified tumble kill after {elapsed_since_kill:.2f}s ballistic wait',
                )
                self._resume_reconfig_after_clearance(
                    now_sec, f'KILL_AND_CLEAR Branch B ({drone_id} tumbled)'
                )
            return

        # Branch C: Ignored kill or unverified airborne past kill_airborne_timeout_sec (2.00 s) -> OBSTACLE_HOLD
        if elapsed_since_kill >= self.kill_airborne_timeout_sec - 1e-9:
            if drone_id not in self.obstacle_hold_drones:
                self.obstacle_hold_drones.append(drone_id)
            # Keep drone_id OUT of confirmed_grounded_drones so its proximity pillar stays active
            self._seed_brake_to_hold(self.brake_ramp_sec)
            self._record_event(
                now_sec,
                'OBSTACLE_HOLD',
                drone_id,
                f'AIRSPACE NOT CLEAR — {drone_id} did not confirm floor clearance within {self.kill_airborne_timeout_sec:.2f}s',
            )
            self._transition_to(
                SwarmState.OBSTACLE_HOLD,
                now_sec,
                f'KILL_AND_CLEAR Branch C -> OBSTACLE_HOLD ({drone_id} unverified airborne)',
            )

    def _step_obstacle_hold(self, now_sec: float, dt_step: float) -> None:
        """Hold surviving drones stationary indefinitely until floor confirmed clear or landed."""
        if self.landing_requested:
            self._begin_landing(now_sec)
            return

        for ns in self.active_drones:
            p_hold = self._current_cmd_or_odom_pos(ns)
            self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))

        # Keep polling Branch A naturally in case unverified drone drops to floor later
        newly_grounded: List[str] = []
        for obs_id in list(self.obstacle_hold_drones):
            rec = self.fault_monitor.records.get(obs_id)
            if rec is None:
                continue
            last_t = self.last_valid_odom_time.get(obs_id)
            odom_age = (now_sec - last_t) if last_t is not None else float('inf')
            if (
                rec.has_odom
                and odom_age <= 0.30
                and rec.z <= self.floor_z_threshold
                and abs(rec.vz) <= self.floor_vz_threshold
            ):
                self._kill_floor_streak_sec[obs_id] = (
                    self._kill_floor_streak_sec.get(obs_id, 0.0) + dt_step
                )
                if (
                    self._kill_floor_streak_sec[obs_id]
                    >= self.floor_confirm_sec - 1e-9
                ):
                    newly_grounded.append(obs_id)
            else:
                self._kill_floor_streak_sec[obs_id] = 0.0

        if newly_grounded:
            for obs_id in newly_grounded:
                self.obstacle_hold_drones = [
                    ns for ns in self.obstacle_hold_drones if ns != obs_id
                ]
                if obs_id not in self.confirmed_grounded_drones:
                    self.confirmed_grounded_drones.append(obs_id)
                if self.clearing_drone_id == obs_id:
                    self.clearing_drone_id = None
                self._record_event(
                    now_sec,
                    'KILL_BRANCH_A',
                    obs_id,
                    f'{obs_id} dropped to floor <= {self.floor_z_threshold:.2f}m; auto-clearing OBSTACLE_HOLD',
                )
            if len(self.obstacle_hold_drones) == 0:
                self._resume_reconfig_after_clearance(
                    now_sec, f'OBSTACLE_HOLD -> natural floor clearance ({newly_grounded})'
                )

    def _step_single_land_hold(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        """Hold survivors frozen in (X,Y,Z) while landing_drone executes zero-bounce solo descent."""
        target = self.landing_drone
        if target is None or target not in self.active_drones:
            self.landing_drone = None
            self._single_land_phase = 'NONE'
            self._single_land_hold_poses.clear()
            self._resume_reconfig_after_clearance(
                now_sec, 'SINGLE_LAND_HOLD (no landing target)'
            )
            return

        # Step 1: Smooth deceleration (~0.70 s) with zero braking snap
        if self._single_land_phase == 'BRAKE':
            self._single_land_brake_elapsed += dt_step
            self._advance_speed_ramp(dt_step)
            if self._single_land_brake_mode == 'wave_gain':
                already_still = (
                    abs(self._brake_beta_start) <= 1e-5
                    and abs(self._brake_gamma_start) <= 1e-5
                )
                tau_b = (
                    1.0
                    if already_still
                    else max(
                        0.0,
                        min(1.0, self._single_land_brake_elapsed / self.brake_ramp_sec),
                    )
                )
                s_b, _ = quintic_profile(tau_b, self.brake_ramp_sec)
                self.wave_amp_gain = self._brake_alpha_start
                self.orbit_gain = (
                    0.0
                    if self.is_line_mode
                    else (self._brake_beta_start * (1.0 - s_b))
                )
                self.wave_vel_gain = self._brake_gamma_start * (1.0 - s_b)
                eff_omega_rot = (
                    0.0
                    if self.is_line_mode
                    else (self.orbit_gain * self._rot_speed_cur * self._base_omega_rot)
                )
                eff_omega_wave = (
                    self.wave_vel_gain * self._wave_speed_cur * self._base_omega_wave
                )
                w_wave_avg = (
                    eff_omega_wave
                    if self._prev_eff_omega_wave is None
                    else 0.5 * (self._prev_eff_omega_wave + eff_omega_wave)
                )
                self.wave_phase = wrap_angle_pi(
                    self.wave_phase + w_wave_avg * dt_step
                )
                self._prev_eff_omega_wave = eff_omega_wave
                w_rot_avg = (
                    eff_omega_rot
                    if self._prev_eff_omega_rot is None
                    else 0.5 * (self._prev_eff_omega_rot + eff_omega_rot)
                )
                self._prev_eff_omega_rot = None if self.is_line_mode else eff_omega_rot
                for ns in self.active_drones:
                    phi_k = self.drone_phi.get(ns, 0.0)
                    z_val, vz_val = eval_wave_z_vz(
                        z_base=self.z_base,
                        amplitude=self.amplitude,
                        wave_phase=self.wave_phase,
                        phi_k=phi_k,
                        alpha=self.wave_amp_gain,
                        dalpha_dt=0.0,
                        eff_omega_wave=eff_omega_wave,
                    )
                    if self.is_line_mode:
                        lx, ly = self._line_slot_world_xy(ns)
                        self._publish_drone_command(
                            ns, (lx, ly, z_val), (0.0, 0.0, vz_val), yaw_rad=0.0
                        )
                    else:
                        self.drone_psi[ns] = self.drone_psi[ns] + w_rot_avg * dt_step
                        psi_k = self.drone_psi[ns]
                        pos, vel = eval_polar_pose_vel(
                            cx=self.center_x,
                            cy=self.center_y,
                            z_val=z_val,
                            vz_val=vz_val,
                            r=self.current_radius,
                            dr_dt=0.0,
                            theta=psi_k,
                            dtheta_dt=eff_omega_rot,
                        )
                        yaw_tan = (
                            wrap_angle_pi(psi_k + 0.5 * math.pi)
                            if self.tangent_yaw
                            else 0.0
                        )
                        self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)
                brake_done = already_still or tau_b >= 1.0 - 1e-9
            else:
                max_spd = max(
                    (
                        math.sqrt(
                            self._current_cmd_vel(ns)[0] ** 2
                            + self._current_cmd_vel(ns)[1] ** 2
                            + self._current_cmd_vel(ns)[2] ** 2
                        )
                        for ns in self.active_drones
                    ),
                    default=0.0,
                )
                already_still = max_spd <= 1e-4
                self._evaluate_brake_splines(
                    self.brake_ramp_sec if already_still else self._single_land_brake_elapsed,
                    self.brake_ramp_sec,
                )
                brake_done = (
                    already_still
                    or self._single_land_brake_elapsed >= self.brake_ramp_sec - 1e-9
                )

            if not brake_done:
                return

            # Freeze surviving N-1 at exact current (X, Y, Z) & snapshot target solo descent
            self._single_land_hold_poses.clear()
            for ns in self.active_drones:
                if ns != target:
                    self._single_land_hold_poses[ns] = self._current_cmd_or_odom_pos(ns)
                    self._publish_drone_command(
                        ns, self._single_land_hold_poses[ns], (0.0, 0.0, 0.0)
                    )

            rec_t = self.fault_monitor.records.get(target)
            if (
                rec_t is not None
                and rec_t.has_odom
                and self.fault_monitor.odom_age_sec(target, now_sec)
                <= self.watchdog_timeout
            ):
                x0, y0, z0 = float(rec_t.x), float(rec_t.y), float(rec_t.z)
                vz0 = min(0.0, float(rec_t.vz))
            else:
                x0, y0, z0 = self._current_cmd_or_odom_pos(target)
                vz0 = min(0.0, float(self._current_cmd_vel(target)[2]))
            self._single_land_start_pose = (x0, y0, z0)
            self._single_land_vz0 = vz0
            self._single_land_duration = compute_safe_land_duration(
                z0=z0,
                z_touchdown=self.z_touchdown,
                mean_descent_speed=self.land_descent_speed,
                max_peak_speed=self.land_max_peak_speed,
                min_duration=2.5,
            )
            self._single_land_descent_elapsed = 0.0
            self._single_land_touchdown_streak = 0.0
            self._single_land_stall_streak = 0.0
            self._single_land_phase = 'DESCENT'
            self._prev_eff_omega_rot = None
            self._prev_eff_omega_wave = None

        # Step 2: Surviving N-1 hold exact frozen (X,Y,Z); target descends vertically
        self._single_land_descent_elapsed += dt_step
        for ns in self.active_drones:
            if ns == target:
                continue
            p_hold = self._single_land_hold_poses.get(
                ns, self._current_cmd_or_odom_pos(ns)
            )
            self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))

        start_pose = self._single_land_start_pose or self._current_cmd_or_odom_pos(target)
        x0, y0, z0 = start_pose
        t_land = self._single_land_duration
        z_val, vz_val = eval_safe_land_z_vz(
            z0=z0,
            z_touchdown=self.z_touchdown,
            elapsed=self._single_land_descent_elapsed,
            duration=t_land,
            vz0=self._single_land_vz0,
            max_peak_speed=self.land_max_peak_speed,
        )
        self._publish_drone_command(target, (x0, y0, z_val), (0.0, 0.0, vz_val))

        # Step 3: Touchdown Confirmation Gate
        rec_t = self.fault_monitor.records[target]
        last_t = self.last_valid_odom_time.get(target)
        odom_age = (now_sec - last_t) if last_t is not None else self.fault_monitor.odom_age_sec(target, now_sec)
        odom_fresh = rec_t.has_odom and odom_age <= max(0.30, self.watchdog_timeout)

        if (
            odom_fresh
            and rec_t.z <= self.floor_z_threshold
            and abs(rec_t.vz) <= self.floor_vz_threshold
        ):
            self._single_land_touchdown_streak += dt_step
        else:
            self._single_land_touchdown_streak = 0.0

        if (
            self._single_land_descent_elapsed > t_land + 2.5
            and odom_fresh
            and rec_t.z <= (self.floor_z_threshold + 0.12)
            and abs(rec_t.vz) < 0.05
        ):
            self._single_land_stall_streak += dt_step
        else:
            self._single_land_stall_streak = 0.0

        landed_primary = (
            self._single_land_touchdown_streak >= self.floor_confirm_sec - 1e-9
        )
        landed_stall = self._single_land_stall_streak >= 0.50 - 1e-9

        if landed_primary or landed_stall:
            # Step 4: Post-touchdown exclusion
            if self.publish_cmd_vel and target in self.vel_pubs:
                self.vel_pubs[target].publish(Twist())
            self.active_drones = [ns for ns in self.active_drones if ns != target]
            self.fault_monitor.evict_drone(target, now_sec, 'single_landed')
            self.last_commanded_poses.pop(target, None)
            self.last_commanded_vels.pop(target, None)
            self.last_commanded_yaw.pop(target, None)
            self.drone_psi.pop(target, None)
            self.drone_line_offset.pop(target, None)
            self.drone_phi.pop(target, None)
            if target not in self.landed_drones:
                self.landed_drones.append(target)
            if target not in self.confirmed_grounded_drones:
                self.confirmed_grounded_drones.append(target)
            self.landing_drone = None
            self._single_land_phase = 'NONE'
            self._single_land_hold_poses.clear()

            tag = 'primary floor latch' if landed_primary else 'Z-bias stall fallback'
            self._record_event(
                now_sec,
                'DRONE_LANDED',
                target,
                f'{target} confirmed landed ({tag}, z={rec_t.z:.2f}m); {len(self.active_drones)} active remaining',
            )
            # Step 5: Reconfigure surviving N-1 -> LEVEL_Z -> RECONFIG_XY -> wave
            self._resume_reconfig_after_clearance(
                now_sec, f'SINGLE_LAND_HOLD ({target} landed)'
            )
            return

        # Hard safety abort: drone hung mid-air past T_land + 5.0 s -> OBSTACLE_HOLD
        if self._single_land_descent_elapsed > t_land + 5.0 and (
            (odom_fresh and rec_t.z > (self.floor_z_threshold + 0.15))
            or (not odom_fresh)
        ):
            if self.publish_cmd_vel and target in self.vel_pubs:
                self.vel_pubs[target].publish(Twist())
            self.active_drones = [ns for ns in self.active_drones if ns != target]
            self.fault_monitor.evict_drone(target, now_sec, 'single_land_abort')
            self.evicted_drones.append(
                {
                    'drone_id': target,
                    'reason': 'single_land_abort',
                    'evicted_at': round(float(now_sec), 3),
                }
            )
            self.last_commanded_poses.pop(target, None)
            self.last_commanded_vels.pop(target, None)
            self.last_commanded_yaw.pop(target, None)
            self.drone_psi.pop(target, None)
            self.drone_line_offset.pop(target, None)
            self.drone_phi.pop(target, None)
            if target not in self.obstacle_hold_drones:
                self.obstacle_hold_drones.append(target)
            self.clearing_drone_id = target
            self.landing_drone = None
            self._single_land_phase = 'NONE'
            self._single_land_hold_poses.clear()
            self._seed_brake_to_hold(self.brake_ramp_sec)
            self._record_event(
                now_sec,
                'OBSTACLE_HOLD',
                target,
                f'{target} hung during SINGLE_LAND_HOLD past T_land+5.0s; holding survivors',
            )
            self._transition_to(
                SwarmState.OBSTACLE_HOLD,
                now_sec,
                f'SINGLE_LAND_HOLD -> OBSTACLE_HOLD ({target} aborted)',
            )

    def _step_level_z(self, now_sec: float, suspect_list: List[str]) -> None:
        if self.enable_self_healing and suspect_list:
            sus = suspect_list[0]
            rec = self.fault_monitor.records[sus]
            if rec.fault_start_t is not None and (
                now_sec - rec.fault_start_t
            ) >= (self.fly_grace_sec + self.hover_wait_sec):
                self._evict_and_enter_kill_and_clear(
                    sus, f'{rec.fault_reason or "timeout"}_6s', now_sec
                )
                return

        assert self.state_start_time is not None
        elapsed = now_sec - self.state_start_time
        tau = max(0.0, min(1.0, elapsed / self.level_z_duration))
        self.reconfig_progress = tau

        all_settled = tau >= 1.0
        for ns in self.active_drones:
            sp = self.level_z_splines.get(ns)
            if sp is None:
                continue
            pos, vel = sp.evaluate(elapsed)
            yaw_tan = (
                wrap_angle_pi(self.drone_psi.get(ns, 0.0) + 0.5 * math.pi)
                if (not self.is_line_mode and self.tangent_yaw)
                else 0.0
            )
            self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)

            rec = self.fault_monitor.records[ns]
            if ns not in suspect_list and abs(rec.z - self.z_base) > self.settle_tolerance:
                all_settled = False

        if all_settled or elapsed >= (self.level_z_duration + 1.0):
            self.wave_amp_gain = 0.0
            self.orbit_gain = 0.0
            self.wave_vel_gain = 0.0

            if len(self.active_drones) == 1:
                only = self.active_drones[0]
                px, py, _ = self._current_cmd_or_odom_pos(only)
                if math.hypot(px - self.center_x, py - self.center_y) <= self.settle_tolerance:
                    self._refresh_target_geometry(1)
                    self.current_radius = 0.0
                    self.current_line_length = 0.0
                    if self.auto_land_on_single_drone:
                        self._begin_landing(now_sec)
                    else:
                        self._transition_to(
                            SwarmState.DEGRADED_HOVER,
                            now_sec,
                            'LEVEL_Z -> DEGRADED_HOVER (single survivor at centroid)',
                        )
                    return

            self._seed_reconfig_splines_for_active_task(
                now_sec, self.reconfig_xy_duration
            )
            geom_summary = (
                f'L_target={self.target_line_length:.2f}m'
                if self.is_line_mode
                else f'R_target={self.target_radius:.2f}m'
            )
            self._transition_to(
                SwarmState.RECONFIG_XY,
                now_sec,
                f'LEVEL_Z -> RECONFIG_XY ({geom_summary}, N={len(self.active_drones)})',
            )

    def _step_reconfig_xy(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        if self.enable_self_healing and suspect_list:
            sus = suspect_list[0]
            rec = self.fault_monitor.records[sus]
            if rec.fault_start_t is not None and (
                now_sec - rec.fault_start_t
            ) >= (self.fly_grace_sec + self.hover_wait_sec):
                self._evict_and_enter_kill_and_clear(
                    sus, f'{rec.fault_reason or "timeout"}_6s', now_sec
                )
                return

        # Pairwise separation guard: 2D XY (Circular Wave) vs 3D Euclidean (Line Wave)
        if not self.is_line_mode:
            min_d, pa, pb = self._min_airborne_separation_xy()
            guard_thresh = self.d_safe_xy
        else:
            min_d, pa, pb = self._min_active_separation(now_sec)
            guard_thresh = self.d_safe

        if not self._reconfig_separation_paused and min_d < guard_thresh:
            self._reconfig_separation_paused = True
            self._reconfig_pause_started_t = now_sec
            metric_lbl = 'd_xy' if not self.is_line_mode else 'd'
            self.get_logger().warn(
                f'[RECONFIG GUARD] {pa}<->{pb} {metric_lbl}={min_d:.3f}m < {guard_thresh:.2f}m; pausing contraction spline.'
            )
        elif self._reconfig_separation_paused and min_d >= (guard_thresh + 0.05):
            self._reconfig_separation_paused = False
            self._reconfig_pause_started_t = None

        if self._reconfig_separation_paused:
            if (
                self._reconfig_pause_started_t is not None
                and (now_sec - self._reconfig_pause_started_t) > 5.0
            ):
                self._seed_brake_to_hold(self.brake_ramp_sec)
                self._record_event(
                    now_sec,
                    'SEPARATION_DEADLOCK',
                    None,
                    'RECONFIG_XY separation hold > 5.0s -> GLOBAL_FAILSAFE',
                )
                self._transition_to(
                    SwarmState.GLOBAL_FAILSAFE,
                    now_sec,
                    'RECONFIG_XY -> GLOBAL_FAILSAFE (>5.0s separation deadlock)',
                )
                return
            for ns in self.active_drones:
                p_hold = self._current_cmd_or_odom_pos(ns)
                self._publish_drone_command(ns, p_hold, (0.0, 0.0, 0.0))
            return

        self._reconfig_spline_elapsed += dt_step
        elapsed = self._reconfig_spline_elapsed
        tau = max(0.0, min(1.0, elapsed / self.reconfig_xy_duration))
        self.reconfig_progress = tau

        all_settled = tau >= 1.0
        if self.is_line_mode:
            proj_vals: List[float] = []
            for ns in self.active_drones:
                sp_l = self.line_splines.get(ns)
                if sp_l is None:
                    continue
                pos, vel, proj_u = sp_l.evaluate(elapsed)
                proj_vals.append(proj_u)
                self._publish_drone_command(ns, pos, vel, yaw_rad=0.0)

                rec = self.fault_monitor.records[ns]
                err = math.sqrt(
                    (rec.x - pos[0]) ** 2
                    + (rec.y - pos[1]) ** 2
                    + (rec.z - pos[2]) ** 2
                )
                if ns not in suspect_list and err > self.settle_tolerance:
                    all_settled = False

            if len(proj_vals) >= 2:
                self.current_line_length = max(proj_vals) - min(proj_vals)
            else:
                self.current_line_length = 0.0
        else:
            radii_now: List[float] = []
            for ns in self.active_drones:
                sp_c = self.polar_splines.get(ns)
                if sp_c is None:
                    continue
                pos, vel, r_now, psi_now = sp_c.evaluate(elapsed)
                self.drone_psi[ns] = psi_now
                radii_now.append(r_now)
                yaw_tan = (
                    self.last_commanded_yaw.get(ns, 0.0)
                    if len(self.active_drones) == 1
                    else (
                        wrap_angle_pi(psi_now + 0.5 * math.pi)
                        if self.tangent_yaw
                        else 0.0
                    )
                )
                self._publish_drone_command(ns, pos, vel, yaw_rad=yaw_tan)

                rec = self.fault_monitor.records[ns]
                err = math.sqrt(
                    (rec.x - pos[0]) ** 2
                    + (rec.y - pos[1]) ** 2
                    + (rec.z - pos[2]) ** 2
                )
                if ns not in suspect_list and err > self.settle_tolerance:
                    all_settled = False

            if radii_now:
                self.current_radius = sum(radii_now) / float(len(radii_now))

        if all_settled or elapsed >= (self.reconfig_xy_duration + 1.5):
            if not self.is_line_mode:
                for ns in self.active_drones:
                    sp_c = self.polar_splines.get(ns)
                    if sp_c is not None:
                        self.drone_psi[ns] = sp_c.psi_end

            if len(self.active_drones) == 1:
                self._refresh_target_geometry(1)
                self.current_radius = 0.0
                self.current_line_length = 0.0
                only = self.active_drones[0]
                self.drone_line_offset[only] = 0.0
                self.drone_phi[only] = 0.0
                if self.auto_land_on_single_drone:
                    self._begin_landing(now_sec)
                else:
                    self._transition_to(
                        SwarmState.DEGRADED_HOVER,
                        now_sec,
                        'RECONFIG_XY -> DEGRADED_HOVER (single survivor at centroid)',
                    )
            else:
                step = (2.0 * math.pi) / float(len(self.active_drones))
                for k, ns in enumerate(self.active_drones):
                    self.drone_phi[ns] = -float(k) * step
                wave_st = self._active_wave_state()
                geom_summary = (
                    f'L={self.target_line_length:.2f}m'
                    if self.is_line_mode
                    else f'R={self.target_radius:.2f}m'
                )
                self._enter_active_wave_fresh(
                    now_sec,
                    f'RECONFIG_XY -> {wave_st.value} (N={len(self.active_drones)}, {geom_summary})',
                )

    def _step_degraded_hover(self, now_sec: float) -> None:
        if self.landing_requested:
            self._begin_landing(now_sec)
            return
        for ns in self.active_drones:
            self._publish_drone_command(
                ns,
                (self.center_x, self.center_y, self.z_base),
                (0.0, 0.0, 0.0),
            )

    def _step_global_failsafe(self, now_sec: float) -> None:
        if self.emergency_stopped or self.swarm_disarmed:
            return
        if self.landing_requested:
            self._begin_landing(now_sec)
            return
        elapsed = (
            (now_sec - self.state_start_time)
            if self.state_start_time is not None
            else self.brake_ramp_sec
        )
        self._evaluate_brake_splines(elapsed, self.brake_ramp_sec)

    def _step_land(self, now_sec: float) -> None:
        assert self.state_start_time is not None
        elapsed = max(0.0, now_sec - self.state_start_time)

        all_finished = True
        for ns in self.active_drones:
            x0, y0, z0 = self.land_start_poses.get(
                ns, self._current_cmd_or_odom_pos(ns)
            )
            t_land_ns = self.land_durations.get(
                ns,
                compute_safe_land_duration(
                    z0=z0,
                    z_touchdown=self.z_touchdown,
                    mean_descent_speed=self.land_descent_speed,
                    max_peak_speed=self.land_max_peak_speed,
                    min_duration=2.5,
                ),
            )
            z_val, vz_val = eval_safe_land_z_vz(
                z0=z0,
                z_touchdown=self.z_touchdown,
                elapsed=elapsed,
                duration=t_land_ns,
                vz0=self.land_start_vz.get(ns, 0.0),
                max_peak_speed=self.land_max_peak_speed,
            )
            self._publish_drone_command(ns, (x0, y0, z_val), (0.0, 0.0, vz_val))
            if elapsed < t_land_ns:
                all_finished = False

        if all_finished:
            if self.publish_cmd_vel:
                zero_twist = Twist()
                for ns in self.active_drones:
                    self.vel_pubs[ns].publish(zero_twist)
            self._transition_to(
                SwarmState.COMPLETED,
                now_sec,
                'LAND -> COMPLETED (touchdown reached)',
            )

    # ------------------------------------------------------------------
    # Command & State Publishing
    # ------------------------------------------------------------------
    def _publish_drone_command(
        self,
        ns: str,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        yaw_rad: Optional[float] = None,
    ) -> None:
        """Publish world-frame target pose + feedforward Twist for ACTIVE drones only."""
        if self.emergency_stopped or self.swarm_disarmed or ns not in self.active_drones:
            return

        eff_yaw = (
            float(yaw_rad)
            if yaw_rad is not None
            else self.last_commanded_yaw.get(ns, 0.0)
        )
        self.last_commanded_yaw[ns] = eff_yaw

        stamp = self.get_clock().now().to_msg()
        qz, qw = _yaw_to_quat_zw(eff_yaw)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = float(pos[0])
        pose_msg.pose.position.y = float(pos[1])
        pose_msg.pose.position.z = float(pos[2])
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = qz
        pose_msg.pose.orientation.w = qw
        self.pose_pubs[ns].publish(pose_msg)

        if self.publish_cmd_vel:
            twist_msg = Twist()
            twist_msg.linear.x = float(vel[0])
            twist_msg.linear.y = float(vel[1])
            twist_msg.linear.z = float(vel[2])
            self.vel_pubs[ns].publish(twist_msg)

        sp_msg = Odometry()
        sp_msg.header.stamp = stamp
        sp_msg.header.frame_id = 'world'
        sp_msg.child_frame_id = f'{ns}/base_link'
        sp_msg.pose.pose = pose_msg.pose
        sp_msg.twist.twist.linear.x = float(vel[0])
        sp_msg.twist.twist.linear.y = float(vel[1])
        sp_msg.twist.twist.linear.z = float(vel[2])
        self.pluto_setpoint_pubs[ns].publish(sp_msg)

        self.last_commanded_poses[ns] = (
            float(pos[0]),
            float(pos[1]),
            float(pos[2]),
        )
        self.last_commanded_vels[ns] = (
            float(vel[0]),
            float(vel[1]),
            float(vel[2]),
        )
        self.fault_monitor.update_target_pose(ns, pos[0], pos[1], pos[2])

    def _maybe_publish_periodic_state(self, now_sec: float) -> None:
        if (now_sec - self._last_state_pub_sec) >= 0.10 - 1e-6:
            self._publish_swarm_state(now_sec, force=True)

    def build_swarm_state_dict(self, now_sec: float) -> Dict[str, Any]:
        """Construct unified /swarm/state JSON payload for Line Wave & Circular Wave."""
        n_act = len(self.active_drones)
        spacing_deg = 360.0 / float(n_act) if n_act >= 2 else 0.0

        fault_stage = 'NONE'
        fault_reason: Optional[str] = None
        fault_elapsed = 0.0
        rem_hover = 0.0
        rem_kill = 0.0

        if self.suspect_drone is not None and self.state in (
            SwarmState.FAULT_FLY_GRACE,
            SwarmState.FAULT_HOVER_WAIT,
        ):
            rec = self.fault_monitor.records[self.suspect_drone]
            fault_reason = rec.fault_reason
            fault_elapsed = (
                max(0.0, now_sec - rec.fault_start_t)
                if rec.fault_start_t is not None
                else 0.0
            )
            if self.state == SwarmState.FAULT_FLY_GRACE:
                fault_stage = 'FAULT_FLY_GRACE'
                rem_hover = max(0.0, self.fly_grace_sec - fault_elapsed)
                rem_kill = rem_hover + self.hover_wait_sec
            else:
                fault_stage = 'FAULT_HOVER_WAIT'
                hover_el = (
                    max(0.0, now_sec - self.state_start_time)
                    if self.state_start_time is not None
                    else 0.0
                )
                rem_hover = 0.0
                rem_kill = max(0.0, self.hover_wait_sec - hover_el)

        drones_info: Dict[str, Any] = {}
        obstacle_set = set(self.obstacle_hold_drones)
        landed_set = set(self.landed_drones)
        for ns in self.drone_namespaces:
            rec = self.fault_monitor.records[ns]
            age_s = self.fault_monitor.odom_age_sec(ns, now_sec)
            age_ms: Optional[float] = (
                round(age_s * 1000.0, 1) if math.isfinite(age_s) else None
            )
            if ns in obstacle_set:
                drones_info[ns] = {
                    'status': 'OBSTACLE_HOLD',
                    'slot_angle_deg': None,
                    'slot_line_offset_m': None,
                    'wave_phase_deg': None,
                    'tracking_error_m': None,
                    'odom_age_ms': age_ms,
                }
            elif ns in landed_set:
                drones_info[ns] = {
                    'status': 'LANDED',
                    'slot_angle_deg': None,
                    'slot_line_offset_m': None,
                    'wave_phase_deg': None,
                    'tracking_error_m': None,
                    'odom_age_ms': age_ms,
                }
            elif rec.status == DroneHealthStatus.EVICTED:
                drones_info[ns] = {
                    'status': 'EVICTED',
                    'slot_angle_deg': None,
                    'slot_line_offset_m': None,
                    'wave_phase_deg': None,
                    'tracking_error_m': None,
                    'odom_age_ms': age_ms,
                }
            else:
                slot_deg: Optional[float] = (
                    None
                    if self.is_line_mode
                    else round(math.degrees(self.drone_psi.get(ns, 0.0)) % 360.0, 2)
                )
                slot_off: Optional[float] = (
                    round(float(self.drone_line_offset.get(ns, 0.0)), 4)
                    if self.is_line_mode
                    else None
                )
                phase_deg = math.degrees(self.drone_phi.get(ns, 0.0))
                status_str = (
                    'LANDING'
                    if ns == self.landing_drone
                    else rec.status.value
                )
                drones_info[ns] = {
                    'status': status_str,
                    'slot_angle_deg': slot_deg,
                    'slot_line_offset_m': slot_off,
                    'wave_phase_deg': round(phase_deg, 2),
                    'tracking_error_m': round(rec.tracking_error_m, 4),
                    'odom_age_ms': age_ms,
                }

        eff_t_wave = (
            round(self._base_t_wave / self._wave_speed_cur, 4)
            if (self._base_t_wave > 0.0 and self._wave_speed_cur > 0.0)
            else 0.0
        )
        eff_t_rot = (
            round(self._base_t_rot / self._rot_speed_cur, 4)
            if (self._base_t_rot > 0.0 and self._rot_speed_cur > 0.0)
            else 0.0
        )

        return {
            'timestamp': round(max(0.0, float(now_sec)), 3),
            'fsm_state': self.state.value,
            'estop_active': bool(self.emergency_stopped),
            'task_mode': self.task_mode,
            'hover_frozen': bool(self.hover_frozen),
            'enable_self_healing': bool(self.enable_self_healing),
            'wait_for_start_cmd': bool(self.wait_for_start_cmd),
            'missing_odom_drones': list(self.missing_odom_drones),
            'landing_drone': self.landing_drone,
            'landed_drones': list(self.landed_drones),
            'confirmed_grounded_drones': list(self.confirmed_grounded_drones),
            'obstacle_hold_drones': list(self.obstacle_hold_drones),
            'proximity_mode': '3d_euclidean' if self.is_line_mode else '2d_xy',
            'd_safe_active_m': round(
                self.d_safe if self.is_line_mode else self.d_safe_xy, 4
            ),
            'floor_z_threshold_m': round(self.floor_z_threshold, 4),
            'active_drones': list(self.active_drones),
            'evicted_drones': list(self.evicted_drones),
            'formation': {
                'formation_type': self.formation_type,
                'center_xy': [round(self.center_x, 4), round(self.center_y, 4)],
                'z_base': round(self.z_base, 3),
                'amplitude': round(self.amplitude, 3),
                'current_radius': round(self.current_radius, 4),
                'target_radius': round(self.target_radius, 4),
                'line_spacing_m': round(self.line_spacing, 4),
                'current_line_length_m': round(self.current_line_length, 4),
                'target_line_length_m': round(self.target_line_length, 4),
                'line_axis_deg': round(self.line_axis_deg, 2),
                'angular_spacing_deg': round(spacing_deg, 2),
                'wave_envelope': round(self.wave_amp_gain, 4),
                'orbit_envelope': round(self.orbit_gain, 4),
                'reconfig_progress': round(self.reconfig_progress, 4),
                'speed_scale_current': round(self.speed_scale_current, 4),
                'speed_scale_target': round(self.speed_scale_target, 4),
                'effective_t_wave': eff_t_wave,
                'effective_t_rot': eff_t_rot,
            },
            'fault': {
                'suspect_drone': self.suspect_drone,
                'stage': fault_stage,
                'reason': fault_reason,
                'elapsed_sec': round(fault_elapsed, 3),
                'remaining_to_hover_sec': round(rem_hover, 3),
                'remaining_to_kill_sec': round(rem_kill, 3),
                'early_proximity_triggered': bool(self.early_proximity_triggered),
            },
            'drones': drones_info,
            'last_cmd_ack': self.last_cmd_ack,
            'recent_events': list(self.recent_events),
        }

    def _publish_swarm_state(self, now_sec: float, force: bool = False) -> None:
        if not force and (now_sec - self._last_state_pub_sec) < 0.10 - 1e-6:
            return
        self._last_state_pub_sec = now_sec
        msg = String()
        msg.data = json.dumps(self.build_swarm_state_dict(now_sec))
        self.state_pub.publish(msg)


def run_unified_entry(
    args: Optional[List[str]] = None,
    default_task: str = 'circular_wave',
    node_name: str = 'unified_healing_swarm',
) -> None:
    """Shared CLI + ROS 2 entry point supporting both --ros-args and optional --task flags."""
    raw_argv = list(args) if args is not None else sys.argv[1:]
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--task', type=str, default=None)
    parser.add_argument('--altitude', type=float, default=None)
    parser.add_argument('--spacing', type=float, default=None)
    parser.add_argument('--radius', type=float, default=None)
    parser.add_argument('--wave-amp', type=float, default=None)
    parser.add_argument('--wave-period', type=float, default=None)
    parser.add_argument('--wave-cycles', type=int, default=None)
    parser.add_argument('--num-drones', type=int, default=None)
    parser.add_argument('--min-separation', type=float, default=None)
    parser.add_argument('--localization', type=str, default=None)
    parsed, remaining_ros_args = parser.parse_known_args(raw_argv)

    cli_overrides: Dict[str, Any] = {}
    if parsed.task is not None:
        cli_overrides['task'] = parsed.task
    if parsed.altitude is not None:
        cli_overrides['z_base'] = parsed.altitude
    if parsed.spacing is not None:
        cli_overrides['line_spacing'] = parsed.spacing
    if parsed.radius is not None:
        cli_overrides['radius'] = parsed.radius
    if parsed.wave_amp is not None:
        cli_overrides['amplitude'] = parsed.wave_amp
    if parsed.wave_period is not None:
        cli_overrides['t_wave'] = parsed.wave_period
    if parsed.wave_cycles is not None:
        cli_overrides['wave_cycles'] = parsed.wave_cycles
    if parsed.num_drones is not None:
        cli_overrides['num_drones'] = parsed.num_drones
    if parsed.min_separation is not None:
        cli_overrides['d_safe'] = parsed.min_separation
    if parsed.localization is not None:
        cli_overrides['localization_source'] = parsed.localization

    rclpy.init(args=remaining_ros_args)
    node = UnifiedHealingSwarmNode(
        default_task=default_task,
        node_name=node_name,
        cli_overrides=cli_overrides,
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok() and node.publish_cmd_vel and not node.emergency_stopped:
            zero_twist = Twist()
            for ns in node.active_drones:
                node.vel_pubs[ns].publish(zero_twist)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args: Optional[List[str]] = None) -> None:
    run_unified_entry(
        args=args,
        default_task='circular_wave',
        node_name='unified_healing_swarm',
    )


if __name__ == '__main__':
    main()
