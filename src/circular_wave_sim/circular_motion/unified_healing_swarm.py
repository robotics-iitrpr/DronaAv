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
from typing import Any, Deque, Dict, List, Optional, Tuple

_MODULE_DIR = str(Path(__file__).resolve().parent)
if _MODULE_DIR not in sys.path:
    sys.path.insert(0, _MODULE_DIR)

from fault_monitor import DroneHealthStatus, SwarmFaultMonitor  # noqa: E402
from geometry_msgs.msg import Point, PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from ring_geometry import (  # noqa: E402
    LevelZSpline,
    LineReconfigSpline,
    PolarReconfigSpline,
    check_line_camera_fov,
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
    quintic_profile,
    solve_initial_line_assignment,
    solve_line_contraction_slots,
    solve_minimum_displacement_slots,
    wrap_angle_pi,
)
from std_msgs.msg import Bool, Empty, String  # noqa: E402


class SwarmState(str, Enum):
    """Deterministic FSM states shared across Hover, Move-X, Line Wave, and Circular Wave."""

    WAITING_ODOM = 'WAITING_ODOM'
    TAKEOFF = 'TAKEOFF'
    HOVER = 'HOVER'
    MOVE_X = 'MOVE_X'
    ALIGN_CIRCLE = 'ALIGN_CIRCLE'
    CIRCULAR_WAVE = 'CIRCULAR_WAVE'
    ALIGN_LINE = 'ALIGN_LINE'
    LINE_WAVE = 'LINE_WAVE'
    FAULT_FLY_GRACE = 'FAULT_FLY_GRACE'
    FAULT_HOVER_WAIT = 'FAULT_HOVER_WAIT'
    KILL_AND_CLEAR = 'KILL_AND_CLEAR'
    LEVEL_Z = 'LEVEL_Z'
    RECONFIG_XY = 'RECONFIG_XY'
    DEGRADED_HOVER = 'DEGRADED_HOVER'
    GLOBAL_FAILSAFE = 'GLOBAL_FAILSAFE'
    LAND = 'LAND'
    COMPLETED = 'COMPLETED'


def normalize_task_name(raw_value: str, fallback: str = 'hover') -> str:
    """Normalize CLI / ROS task name into 'hover', 'move_x', 'line_wave', or 'circle_wave'."""
    cleaned = str(raw_value or '').strip().lower()
    if cleaned in ('hover', 'hover_hold'):
        return 'hover'
    if cleaned in ('move_x', 'movex', 'step_x'):
        return 'move_x'
    if cleaned in ('line_wave', 'line', 'task1'):
        return 'line_wave'
    if cleaned in ('circular_wave', 'circle_wave', 'circle', 'task2'):
        return 'circle_wave'
    fb = str(fallback or '').strip().lower()
    if fb in ('hover', 'hover_hold'):
        return 'hover'
    if fb in ('move_x', 'movex', 'step_x'):
        return 'move_x'
    return 'line_wave' if fb in ('line_wave', 'line', 'task1') else 'circle_wave'


def _yaw_to_quat_zw(yaw_rad: float) -> Tuple[float, float]:
    half = 0.5 * float(yaw_rad)
    return math.sin(half), math.cos(half)


class UnifiedHealingSwarmNode(Node):
    """Unified 50 Hz self-healing Line Wave & Circular Wave trajectory generator."""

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
            'line_spacing', float(overrides.get('line_spacing', 0.70))
        )
        self.declare_parameter(
            'line_axis_deg', float(overrides.get('line_axis_deg', 0.0))
        )
        self.declare_parameter('line_axis', str(overrides.get('line_axis', '')))
        self.declare_parameter(
            'line_in_place', bool(overrides.get('line_in_place', False))
        )

        self.declare_parameter('z_base', float(overrides.get('z_base', 0.50)))
        self.declare_parameter('amplitude', float(overrides.get('amplitude', 0.25)))
        self.declare_parameter('t_rot', float(overrides.get('t_rot', 12.0)))
        self.declare_parameter('t_wave', float(overrides.get('t_wave', 8.0)))
        self.declare_parameter('delta_x', float(overrides.get('delta_x', 0.40)))
        self.declare_parameter('delta_y', float(overrides.get('delta_y', 0.0)))
        self.declare_parameter('move_duration', float(overrides.get('move_duration', 2.5)))
        self.declare_parameter('rate_hz', float(overrides.get('rate_hz', 50.0)))
        self.declare_parameter('d_safe', float(overrides.get('d_safe', 0.30)))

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
        self.declare_parameter('watchdog_timeout', 0.35)

        self.declare_parameter('ceiling_height', 3.05)
        self.declare_parameter('camera_hfov_deg', 80.0)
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
        self.declare_parameter('recovery_hysteresis_sec', 0.35)
        self.declare_parameter('proximity_early_hold_dist', 0.45)
        self.declare_parameter('clearance_min_sec', 1.20)
        self.declare_parameter('clearance_max_sec', 5.00)
        self.declare_parameter('floor_z_threshold', 0.25)
        self.declare_parameter('floor_vz_threshold', 0.20)
        self.declare_parameter('floor_persist_sec', 0.30)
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
        default_req_arm = self.localization_source in ('pluto', 'hardware')
        self.declare_parameter(
            'require_arm_for_takeoff',
            bool(overrides.get('require_arm_for_takeoff', default_req_arm)),
        )
        self.require_arm_for_takeoff: bool = bool(
            self.get_parameter('require_arm_for_takeoff').value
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
        self.line_in_place: bool = bool(self.get_parameter('line_in_place').value)

        self.z_base: float = float(self.get_parameter('z_base').value)
        self.amplitude: float = abs(float(self.get_parameter('amplitude').value))
        self.t_rot: float = float(self.get_parameter('t_rot').value)
        self.t_wave: float = float(self.get_parameter('t_wave').value)
        self.delta_x: float = float(self.get_parameter('delta_x').value)
        self.delta_y: float = float(self.get_parameter('delta_y').value)
        self.move_duration: float = max(
            0.5, float(self.get_parameter('move_duration').value)
        )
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
        self.camera_offset_x: float = abs(
            float(self.get_parameter('camera_offset_x').value)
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
        self.floor_z_threshold: float = max(
            0.02, float(self.get_parameter('floor_z_threshold').value)
        )
        self.floor_vz_threshold: float = max(
            0.02, float(self.get_parameter('floor_vz_threshold').value)
        )
        self.floor_persist_sec: float = max(
            0.02, float(self.get_parameter('floor_persist_sec').value)
        )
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
            correlated_fault_window_sec=self.correlated_fault_window_sec,
            proximity_early_hold_dist=self.proximity_early_hold_dist,
        )

        self.active_drones: List[str] = list(self.drone_namespaces)
        self.evicted_drones: List[Dict[str, Any]] = []
        self.recent_events: Deque[Dict[str, Any]] = deque(maxlen=20)
        self.last_cmd_ack: Optional[Dict[str, Any]] = None

        # Permanent formation center (defaults to (0, 0), updated via /swarm/set_center)
        self.requested_center_x: float = 0.0
        self.requested_center_y: float = 0.0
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
        self.in_place_anchors_xy: Dict[str, Tuple[float, float]] = {}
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

        # Active fault & eviction tracking
        self.suspect_drone: Optional[str] = None
        self.early_proximity_triggered: bool = False
        self.clearing_drone_id: Optional[str] = None
        self.pending_manual_kills: Deque[Tuple[str, str]] = deque()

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
        self.point_splines: Dict[
            str,
            Tuple[
                Tuple[float, float, float],
                Tuple[float, float, float],
                Tuple[float, float, float],
            ],
        ] = {}
        self._point_spline_duration: float = self.move_duration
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
        self._arm_received: bool = False
        self._takeoff_requested: bool = False
        self._watchdog_frozen: bool = False
        self._collision_frozen: bool = False
        self.individual_landing_drones: Dict[str, Dict[str, Any]] = {}

        # 5. Per-drone ROS 2 subscriptions & publishers
        self.odom_subs: Dict[str, Any] = {}
        self.pose_pubs: Dict[str, Any] = {}
        self.vel_pubs: Dict[str, Any] = {}
        self.pluto_setpoint_pubs: Dict[str, Any] = {}
        self.pluto_arm_pubs: Dict[str, Any] = {}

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
            self.pluto_arm_pubs[ns] = self.create_publisher(
                Bool,
                f'/d{drone_num}_arm',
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
                Empty,
                f'/{ns}_land',
                partial(self._per_drone_land_callback, drone_ns=ns),
                10,
            )
            if f'/{ns}_land' != f'/d{drone_num}_land':
                self.create_subscription(
                    Empty,
                    f'/d{drone_num}_land',
                    partial(self._per_drone_land_callback, drone_ns=ns),
                    10,
                )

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
        center_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.set_center_sub = self.create_subscription(
            Point, '/swarm/set_center', self._set_center_callback, center_qos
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
    def is_hover_mode(self) -> bool:
        return self.task_mode == 'hover'

    @property
    def is_move_x_mode(self) -> bool:
        return self.task_mode == 'move_x'

    @property
    def formation_type(self) -> str:
        if self.task_mode == 'hover':
            return 'HOVER'
        if self.task_mode == 'move_x':
            return 'MOVE_X'
        return 'LINE_WAVE' if self.is_line_mode else 'CIRCULAR_WAVE'

    def _active_wave_state(self) -> SwarmState:
        if self.task_mode == 'hover':
            return SwarmState.HOVER
        if self.task_mode == 'move_x':
            return SwarmState.MOVE_X
        return SwarmState.LINE_WAVE if self.is_line_mode else SwarmState.CIRCULAR_WAVE

    def _active_align_state(self) -> SwarmState:
        if self.task_mode == 'hover':
            return SwarmState.HOVER
        if self.task_mode == 'move_x':
            return SwarmState.MOVE_X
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
        if self.task_mode in ('hover', 'move_x'):
            self.target_radius = 0.0
            self.target_line_length = 0.0
        elif self.is_line_mode:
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
                margin=0.20,
                d_safe=self.d_safe,
            )
            if not fits:
                self.get_logger().warn(
                    f'Overhead FOV advisory (Line Wave): half-span L/2={half_len:.2f}m exceeds '
                    f'single 10ft camera limit {max_half:.2f}m at crest z={crest_z:.2f}m; '
                    'multi-camera simulation or lower spacing/altitude recommended.'
                )
            else:
                self.get_logger().info(
                    f'Overhead FOV check passed (Line Wave): L/2={half_len:.2f}m <= '
                    f'{max_half:.2f}m at crest z={crest_z:.2f}m.'
                )
        else:
            r_max = compute_max_camera_fov_radius(
                ceiling_height=self.ceiling_height,
                z_base=self.z_base,
                amplitude=self.amplitude,
                camera_hfov_deg=self.camera_hfov_deg,
                margin=0.20,
            )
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
    ) -> None:
        self.last_cmd_ack = {
            'cmd_id': str(cmd_id),
            'action': str(action),
            'ok': bool(ok),
            'message': str(message),
        }
        ts = now_sec if (now_sec is not None and now_sec >= 0.0) else max(0.0, self._now_sec())
        self._publish_swarm_state(ts, force=True)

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
        if self.line_in_place:
            if ns in self.in_place_anchors_xy:
                return self.in_place_anchors_xy[ns]
            px, py, _ = self._current_cmd_or_odom_pos(ns)
            return px, py
        (u_x, u_y), _ = compute_line_unit_vectors(self.line_axis_deg)
        s_k = self.drone_line_offset.get(ns, 0.0)
        return self.center_x + s_k * u_x, self.center_y + s_k * u_y

    def _is_formation_airborne(self) -> bool:
        return self.state in (
            SwarmState.HOVER,
            SwarmState.MOVE_X,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.CIRCULAR_WAVE,
            SwarmState.ALIGN_LINE,
            SwarmState.LINE_WAVE,
            SwarmState.FAULT_FLY_GRACE,
            SwarmState.FAULT_HOVER_WAIT,
            SwarmState.KILL_AND_CLEAR,
            SwarmState.LEVEL_Z,
            SwarmState.RECONFIG_XY,
            SwarmState.DEGRADED_HOVER,
        )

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
        if desired:
            self.individual_landing_drones.pop(drone_ns, None)
            if self.state in (
                SwarmState.LAND,
                SwarmState.COMPLETED,
                SwarmState.GLOBAL_FAILSAFE,
            ) or (
                self.state == SwarmState.WAITING_ODOM
                and len(self.evicted_drones) > 0
            ):
                self._reset_internal(now_sec=now_sec)
        self.fault_monitor.update_armed(drone_ns, desired)
        if desired:
            self._arm_received = True
            self._takeoff_requested = True
            return
        if drone_ns in self.individual_landing_drones:
            return
        if drone_ns in self.active_drones and not self.emergency_stopped:
            if self.enable_self_healing and self.state not in (
                SwarmState.WAITING_ODOM,
                SwarmState.LAND,
                SwarmState.COMPLETED,
            ):
                self.fault_monitor.request_manual_kill(
                    drone_ns, max(0.0, now_sec), 'manual_disarm'
                )
                self.pending_manual_kills.append((drone_ns, 'manual_disarm'))
                if now_sec > 0.0:
                    self._process_pending_manual_kills(now_sec)
            elif self.publish_cmd_vel:
                self.vel_pubs[drone_ns].publish(Twist())

    def _per_drone_land_callback(self, _msg: Empty, drone_ns: str) -> None:
        if (
            self.emergency_stopped
            or self.swarm_disarmed
            or drone_ns not in self.active_drones
            or self.state
            in (
                SwarmState.WAITING_ODOM,
                SwarmState.LAND,
                SwarmState.COMPLETED,
                SwarmState.GLOBAL_FAILSAFE,
            )
        ):
            return
        now_sec = self._now_sec()
        self.hover_frozen = False
        if len(self.active_drones) <= 1:
            if now_sec > 0.0:
                self._begin_landing(now_sec)
            else:
                self.landing_requested = True
            return

        # Multi-drone individual safe land: detach from formation & descend smoothly without faulting
        if drone_ns in self.individual_landing_drones:
            return
        x0, y0, z0 = self._current_cmd_or_odom_pos(drone_ns)
        _, _, vz0 = self._current_cmd_vel(drone_ns)
        dur = compute_safe_land_duration(
            z0=z0,
            z_touchdown=self.z_touchdown,
            mean_descent_speed=self.land_descent_speed,
            max_peak_speed=self.land_max_peak_speed,
            min_duration=2.0,
        )
        self.individual_landing_drones[drone_ns] = {
            'x': x0,
            'y': y0,
            'z0': z0,
            'vz0': vz0,
            't0': max(0.0, now_sec),
            'dur': dur,
        }
        self.fault_monitor.cancel_fault(drone_ns)
        self.active_drones = [ns for ns in self.active_drones if ns != drone_ns]
        self._record_event(
            max(0.0, now_sec),
            'DRONE_LAND',
            drone_ns,
            f'Safe Land initiated for {drone_ns} ({len(self.active_drones)} active remaining)',
        )
        self._publish_swarm_state(max(0.0, now_sec), force=True)

    def _apply_task_param_overrides(self, payload: Dict[str, Any]) -> None:
        """Apply validated runtime parameter updates sent via JSON /swarm/set_task."""
        if 'z_base' in payload and isinstance(payload['z_base'], (int, float)):
            self.z_base = max(0.25, min(self.ceiling_height - 0.25, float(payload['z_base'])))
        if 'amplitude' in payload and isinstance(payload['amplitude'], (int, float)):
            max_amp = max(0.0, self.z_base - 0.20)
            self.amplitude = min(abs(float(payload['amplitude'])), max_amp)
        if 'delta_x' in payload and isinstance(payload['delta_x'], (int, float)):
            self.delta_x = float(payload['delta_x'])
        if 'delta_y' in payload and isinstance(payload['delta_y'], (int, float)):
            self.delta_y = float(payload['delta_y'])
        if 'move_duration' in payload and isinstance(payload['move_duration'], (int, float)):
            self.move_duration = max(0.5, float(payload['move_duration']))
        if 'radius' in payload and isinstance(payload['radius'], (int, float)):
            self.requested_radius = max(0.0, float(payload['radius']))
        if 'line_spacing' in payload and isinstance(payload['line_spacing'], (int, float)):
            self.line_spacing = compute_line_spacing(float(payload['line_spacing']), self.d_safe)
        if 'line_axis_deg' in payload and isinstance(payload['line_axis_deg'], (int, float)):
            self.line_axis_deg = float(payload['line_axis_deg'])
        elif 'line_axis' in payload and isinstance(payload['line_axis'], str):
            ax = payload['line_axis'].strip().upper()
            if ax == 'Y':
                self.line_axis_deg = 90.0
            elif ax == 'X':
                self.line_axis_deg = 0.0
        if 'line_in_place' in payload:
            self.line_in_place = bool(payload['line_in_place'])
        elif 'in_place' in payload:
            self.line_in_place = bool(payload['in_place'])
        if 't_rot' in payload and isinstance(payload['t_rot'], (int, float)):
            self.t_rot = max(2.0, float(payload['t_rot']))
            self.omega_rot = (2.0 * math.pi) / self.t_rot
        if 't_wave' in payload and isinstance(payload['t_wave'], (int, float)):
            self.t_wave = max(1.0, float(payload['t_wave']))
            self.omega_wave = (2.0 * math.pi) / self.t_wave

    def _seed_point_to_point_splines(
        self,
        now_sec: float,
        duration: float,
        dx: float = 0.0,
        dy: float = 0.0,
    ) -> None:
        """Seed C1 quintic transitions from current pose/vel to (px+dx, py+dy, z_base)."""
        self.point_splines.clear()
        for ns in self.active_drones:
            px, py, pz = self._current_cmd_or_odom_pos(ns)
            vx, vy, vz = self._current_cmd_vel(ns)
            self.point_splines[ns] = (
                (px, py, pz),
                (vx, vy, vz),
                (px + dx, py + dy, self.z_base),
            )
        self._point_spline_duration = max(0.5, float(duration))
        self._reconfig_spline_elapsed = 0.0
        self.reconfig_progress = 0.0
        self.state_start_time = now_sec

    def _dispatch_active_task_transition(
        self, now_sec: float, initial: bool = False
    ) -> None:
        """Enter the active trajectory state for self.task_mode from current pose cleanly."""
        self.hover_frozen = False
        self.landing_requested = False
        if self.is_hover_mode:
            self.wave_amp_gain = 0.0
            self.orbit_gain = 0.0
            self.wave_vel_gain = 0.0
            self._seed_point_to_point_splines(
                now_sec, self.level_z_duration, dx=0.0, dy=0.0
            )
            self._transition_to(
                SwarmState.HOVER,
                now_sec,
                f'Switching to HOVER at z={self.z_base:.2f}m',
            )
        elif self.is_move_x_mode:
            self.wave_amp_gain = 0.0
            self.orbit_gain = 0.0
            self.wave_vel_gain = 0.0
            self._seed_point_to_point_splines(
                now_sec, self.move_duration, dx=self.delta_x, dy=self.delta_y
            )
            self._transition_to(
                SwarmState.MOVE_X,
                now_sec,
                f'Switching to MOVE_X (dx={self.delta_x:+.2f}m, dy={self.delta_y:+.2f}m, z={self.z_base:.2f}m)',
            )
        elif len(self.active_drones) == 1 and initial:
            if self.is_line_mode and self.line_in_place:
                self._enter_line_in_place_wave(
                    now_sec,
                    f'LEVEL_Z -> LINE_WAVE (in-place, N={len(self.active_drones)})',
                )
                return

            self._seed_reconfig_splines_for_active_task(
                now_sec, self.reconfig_xy_duration
            )
            self._transition_to(SwarmState.RECONFIG_XY, now_sec)
        elif self.is_line_mode and self.line_in_place:
            self._enter_line_in_place_wave(
                now_sec,
                f'{"TAKEOFF" if initial else self.state.value} -> LINE_WAVE (in-place)',
            )
        elif self.is_line_mode:
            self._seed_align_line_splines(now_sec, self.align_duration, initial=True)
            self._transition_to(SwarmState.ALIGN_LINE, now_sec)
        else:
            self._seed_polar_circle_splines(now_sec, self.align_duration)
            self._transition_to(SwarmState.ALIGN_CIRCLE, now_sec)

    def _set_center_callback(self, msg: Point) -> None:
        if not (math.isfinite(float(msg.x)) and math.isfinite(float(msg.y))):
            return
        self.requested_center_x = float(msg.x)
        self.requested_center_y = float(msg.y)
        self.center_x = self.requested_center_x
        self.center_y = self.requested_center_y
        now_sec = self._now_sec()
        self._record_event(
            max(0.0, now_sec),
            'CENTER_UPDATE',
            None,
            f'Formation center -> ({self.center_x:.2f}, {self.center_y:.2f}) m',
        )
        self.get_logger().info(
            f'Updated formation center -> ({self.center_x:.3f}, {self.center_y:.3f}) m'
        )
        if self.state in (
            SwarmState.ALIGN_CIRCLE,
            SwarmState.CIRCULAR_WAVE,
            SwarmState.ALIGN_LINE,
            SwarmState.LINE_WAVE,
            SwarmState.DEGRADED_HOVER,
        ):
            self._dispatch_active_task_transition(now_sec, initial=False)
        else:
            self._publish_swarm_state(max(0.0, now_sec), force=True)

    def _set_task_callback(self, msg: String) -> None:
        raw = msg.data.strip()
        payload: Dict[str, Any] = {}
        if raw.startswith('{'):
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    payload = parsed
            except (TypeError, ValueError) as exc:
                self.get_logger().warn(f'Ignoring malformed JSON /swarm/set_task "{raw}": {exc}')
                return
            req = str(payload.get('task') or payload.get('task_mode') or self.task_mode).strip().lower()
        else:
            req = raw.lower()

        if req == 'land':
            self._land_command_callback(Empty())
            return
        if req not in ('hover', 'hover_hold', 'move_x', 'movex', 'step_x', 'line_wave', 'line', 'task1', 'circle_wave', 'circular_wave', 'circle', 'task2'):
            self.get_logger().warn(f'Ignoring unsupported task_mode "{msg.data}".')
            return

        if payload:
            self._apply_task_param_overrides(payload)

        norm_req = normalize_task_name(req, fallback=self.task_mode)
        if norm_req == 'line_wave' and not self.enable_line_wave:
            self.get_logger().warn(
                'line_wave requested, but enable_line_wave:=False; keeping current mode.'
            )
            return

        self.task_mode = norm_req
        self._refresh_target_geometry(len(self.active_drones))
        now_sec = self._now_sec()
        self._record_event(
            max(0.0, now_sec), 'MODE_SWITCH', None, f'Task mode -> {self.formation_type}'
        )

        if (
            self.emergency_stopped
            or self.swarm_disarmed
            or self.state == SwarmState.WAITING_ODOM
        ):
            self.current_radius = self.target_radius
            self.current_line_length = self.target_line_length
            self._publish_swarm_state(max(0.0, now_sec), force=True)
            return

        if self.state == SwarmState.COMPLETED:
            self._reset_internal(now_sec=now_sec)
            return

        if self.state in (
            SwarmState.TAKEOFF,
            SwarmState.HOVER,
            SwarmState.MOVE_X,
            SwarmState.CIRCULAR_WAVE,
            SwarmState.LINE_WAVE,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.ALIGN_LINE,
            SwarmState.RECONFIG_XY,
            SwarmState.DEGRADED_HOVER,
        ):
            self._dispatch_active_task_transition(now_sec, initial=False)

    def _reset_internal(self, now_sec: float = 0.0) -> None:
        if self.publish_cmd_vel:
            zero_twist = Twist()
            for ns in self.drone_namespaces:
                self.vel_pubs[ns].publish(zero_twist)

        self.fault_monitor.reset(self.drone_namespaces)
        self.active_drones = list(self.drone_namespaces)
        self.evicted_drones.clear()
        self.pending_manual_kills.clear()
        self.suspect_drone = None
        self.early_proximity_triggered = False
        self.clearing_drone_id = None

        self.center_locked = False
        self.center_x = self.requested_center_x
        self.center_y = self.requested_center_y
        self._refresh_target_geometry(len(self.active_drones))
        self.current_radius = self.target_radius
        self.current_line_length = self.target_line_length
        self.reconfig_progress = 0.0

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
        self.in_place_anchors_xy.clear()
        self.brake_splines.clear()
        self.last_commanded_poses.clear()
        self.last_commanded_vels.clear()
        self.last_commanded_yaw.clear()
        self.last_msg_sim_time.clear()

        self.landing_requested = False
        self.hover_frozen = False
        self.emergency_stopped = False
        self.swarm_disarmed = False
        self._arm_received = False
        self._takeoff_requested = False
        self.individual_landing_drones.clear()
        self.point_splines.clear()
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

    def _start_wave_callback(self, _msg: Empty) -> None:
        # Remote E-Stop is strictly latched until explicit /swarm/reset or RESET_SESSION
        if self.emergency_stopped:
            return
        self._takeoff_requested = True
        if self.hover_frozen:
            self.hover_frozen = False
            return
        if (
            self.swarm_disarmed
            or self.state in (SwarmState.COMPLETED, SwarmState.GLOBAL_FAILSAFE)
            or len(self.evicted_drones) > 0
        ):
            self._reset_internal(now_sec=self._now_sec())
            self._arm_received = True
            self._takeoff_requested = True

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
            if self.is_line_mode and self.line_in_place:
                self._enter_line_in_place_wave(now_sec, 'ALIGN -> LINE_WAVE (in-place)')
            elif self.is_line_mode:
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
            self.individual_landing_drones.clear()
            if (
                self.emergency_stopped
                or self.swarm_disarmed
                or self.state
                in (
                    SwarmState.LAND,
                    SwarmState.COMPLETED,
                    SwarmState.GLOBAL_FAILSAFE,
                )
                or len(self.evicted_drones) > 0
            ):
                self._reset_internal(now_sec=now_sec)
            self._arm_received = True
            self._takeoff_requested = True
            for ns in self.active_drones:
                self.fault_monitor.update_armed(ns, True)
        else:
            self._arm_received = False
            self._takeoff_requested = False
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
        if self.is_hover_mode:
            self._seed_point_to_point_splines(now_sec, duration, dx=0.0, dy=0.0)
        elif self.is_move_x_mode:
            self._seed_point_to_point_splines(now_sec, duration, dx=self.delta_x, dy=self.delta_y)
        elif self.is_line_mode:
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
        for lns in list(self.individual_landing_drones.keys()):
            if lns not in self.active_drones:
                self.active_drones.append(lns)
        self.individual_landing_drones.clear()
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
        self.suspect_drone = None
        self.early_proximity_triggered = False
        self.wave_amp_gain = 0.0
        self.orbit_gain = 0.0
        self.wave_vel_gain = 0.0
        self.fault_monitor.cancel_fault()

        max_dur = max(self.land_durations.values()) if self.land_durations else 2.5
        self._transition_to(
            SwarmState.LAND,
            now_sec,
            f'{self.state.value} -> LAND (T_max={max_dur:.2f}s, z_touchdown={self.z_touchdown:.2f}m)',
        )

    def _enter_line_in_place_wave(self, now_sec: float, detail: str) -> None:
        """Hold each drone's arming/current XY without aligning and start LINE_WAVE."""
        (u_x, u_y), (n_x, n_y) = compute_line_unit_vectors(self.line_axis_deg)
        ordered = sorted(
            self.active_drones,
            key=lambda ns: (
                round(
                    (self._current_cmd_or_odom_pos(ns)[0] - self.center_x) * u_x
                    + (self._current_cmd_or_odom_pos(ns)[1] - self.center_y) * u_y,
                    9,
                ),
                round(
                    (self._current_cmd_or_odom_pos(ns)[0] - self.center_x) * n_x
                    + (self._current_cmd_or_odom_pos(ns)[1] - self.center_y) * n_y,
                    9,
                ),
                ns,
            ),
        )
        n_act = len(ordered)
        self.in_place_anchors_xy.clear()
        for idx, ns in enumerate(ordered):
            px, py, _ = self._current_cmd_or_odom_pos(ns)
            self.in_place_anchors_xy[ns] = (px, py)
            self.drone_phi[ns] = -(2.0 * math.pi * float(idx)) / float(max(1, n_act))
        self._enter_active_wave_fresh(now_sec, detail)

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
        if drone_id in self.active_drones:
            self.active_drones = [ns for ns in self.active_drones if ns != drone_id]
        self.fault_monitor.update_armed(drone_id, False)
        self.fault_monitor.evict_drone(drone_id, now_sec, reason)
        if self.localization_source in ('pluto', 'hardware') and drone_id in self.pluto_arm_pubs:
            self.pluto_arm_pubs[drone_id].publish(Bool(data=False))
        self.evicted_drones.append(
            {
                'drone_id': drone_id,
                'reason': reason,
                'evicted_at': round(float(now_sec), 3),
            }
        )
        self.last_commanded_poses.pop(drone_id, None)
        self.last_commanded_vels.pop(drone_id, None)
        self.last_commanded_yaw.pop(drone_id, None)
        self.drone_psi.pop(drone_id, None)
        self.drone_line_offset.pop(drone_id, None)
        self.drone_phi.pop(drone_id, None)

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

        if self.state == SwarmState.WAITING_ODOM:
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
        """Compute minimum 3D Euclidean distance across healthy ACTIVE drones."""
        min_d = float('inf')
        pair_a = ''
        pair_b = ''
        healthy_ids = [
            ns
            for ns in self.active_drones
            if (
                self.fault_monitor.records[ns].has_odom
                and self.fault_monitor.odom_age_sec(ns, now_sec)
                <= self.watchdog_timeout
            )
        ]
        n = len(healthy_ids)
        for i in range(n):
            ra = self.fault_monitor.records[healthy_ids[i]]
            for j in range(i + 1, n):
                rb = self.fault_monitor.records[healthy_ids[j]]
                dist = math.sqrt(
                    (ra.x - rb.x) ** 2 + (ra.y - rb.y) ** 2 + (ra.z - rb.z) ** 2
                )
                if dist < min_d:
                    min_d = dist
                    pair_a = healthy_ids[i]
                    pair_b = healthy_ids[j]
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
            SwarmState.LAND,
            SwarmState.COMPLETED,
        ):
            stale = [
                ns
                for ns in self.active_drones
                if self.fault_monitor.odom_age_sec(ns, now_sec)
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

        # 4. Step 50 Hz fault monitor (strictly exempt WAITING_ODOM, LAND, COMPLETED, GLOBAL_FAILSAFE)
        suspect_list: List[str] = []
        if (
            self.enable_self_healing
            and self.state
            not in (
                SwarmState.WAITING_ODOM,
                SwarmState.LAND,
                SwarmState.COMPLETED,
                SwarmState.GLOBAL_FAILSAFE,
            )
        ):
            suspect_list = [
                ns
                for ns in self.fault_monitor.step(
                    now=now_sec,
                    dt=dt_step,
                    formation_airborne=self._is_formation_airborne(),
                    z_base=self.z_base,
                )
                if ns not in self.individual_landing_drones
            ]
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

        # 5. Dispatch active FSM state
        if self.state == SwarmState.WAITING_ODOM:
            self._step_waiting_odom(now_sec)
        elif self.state == SwarmState.TAKEOFF:
            self._step_takeoff(now_sec, suspect_list)
        elif self.state in (SwarmState.HOVER, SwarmState.MOVE_X):
            self._step_point_to_point(now_sec, dt_step, suspect_list)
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
            self._step_kill_and_clear(now_sec)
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

        self._step_individual_landings(now_sec)
        self._maybe_publish_periodic_state(now_sec)

    # ------------------------------------------------------------------
    # Individual State Handlers
    # ------------------------------------------------------------------
    def _step_waiting_odom(self, now_sec: float) -> None:
        if len(self.active_drones) == 0:
            self._transition_to(SwarmState.COMPLETED, now_sec)
            return

        ready = [
            ns
            for ns in self.active_drones
            if (
                self.fault_monitor.records[ns].has_odom
                and self.fault_monitor.odom_age_sec(ns, now_sec)
                <= self.watchdog_timeout * 2.0
            )
        ]
        if len(ready) < len(self.active_drones):
            return

        if not self.center_locked:
            # Anchor formation center at world origin (0, 0) or mouse-picked /swarm/set_center
            self.center_x = self.requested_center_x
            self.center_y = self.requested_center_y
            self.center_locked = True

        for ns in self.active_drones:
            rec = self.fault_monitor.records[ns]
            self.takeoff_start_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_poses[ns] = (rec.x, rec.y, rec.z)
            self.last_commanded_vels[ns] = (0.0, 0.0, 0.0)

        if self.require_arm_for_takeoff:
            any_armed = self._arm_received or any(
                self.fault_monitor.records[ns].armed for ns in self.active_drones
            )
            if not (any_armed and self._takeoff_requested):
                for ns in self.active_drones:
                    rec = self.fault_monitor.records[ns]
                    self._publish_drone_command(ns, (rec.x, rec.y, rec.z), (0.0, 0.0, 0.0))
                return

        self._transition_to(
            SwarmState.TAKEOFF,
            now_sec,
            f'WAITING_ODOM -> TAKEOFF (locked center=({self.center_x:.2f}, {self.center_y:.2f}))',
        )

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
            self._dispatch_active_task_transition(now_sec, initial=True)

    def _step_point_to_point(
        self, now_sec: float, dt_step: float, suspect_list: List[str]
    ) -> None:
        """Execute smooth quintic point-to-point motion and steady hold for HOVER / MOVE_X."""
        if self._check_six_sec_fault_during_setup(now_sec, suspect_list):
            return
        if self.landing_requested:
            self._begin_landing(now_sec)
            return

        if not self.hover_frozen:
            self._reconfig_spline_elapsed += dt_step
        dur = max(0.5, self._point_spline_duration)
        elapsed = self._reconfig_spline_elapsed
        tau = max(0.0, min(1.0, elapsed / dur))
        self.reconfig_progress = tau
        s, ds_dt = quintic_profile(tau, dur)

        for ns in self.active_drones:
            entry = self.point_splines.get(ns)
            if entry is None:
                p_hold = self._current_cmd_or_odom_pos(ns)
                self._publish_drone_command(ns, (p_hold[0], p_hold[1], self.z_base), (0.0, 0.0, 0.0))
                continue
            p0, _v0, pt = entry
            if tau >= 1.0 or self.hover_frozen:
                pos = pt if tau >= 1.0 else (
                    p0[0] + (pt[0] - p0[0]) * s,
                    p0[1] + (pt[1] - p0[1]) * s,
                    p0[2] + (pt[2] - p0[2]) * s,
                )
                vel = (0.0, 0.0, 0.0)
            else:
                dx = pt[0] - p0[0]
                dy = pt[1] - p0[1]
                dz = pt[2] - p0[2]
                pos = (p0[0] + dx * s, p0[1] + dy * s, p0[2] + dz * s)
                vel = (dx * ds_dt, dy * ds_dt, dz * ds_dt)
            self._publish_drone_command(ns, pos, vel)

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
        else:
            eff_omega_rot = (
                0.0 if self.is_line_mode else (self.orbit_gain * self.omega_rot)
            )
            eff_omega_wave = self.wave_vel_gain * self.omega_wave
            self.wave_phase = wrap_angle_pi(
                self.wave_phase + eff_omega_wave * dt_step
            )
            if not self.is_line_mode:
                for ns in self.active_drones:
                    self.drone_psi[ns] = self.drone_psi[ns] + eff_omega_rot * dt_step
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
        min_d, pa, pb = self._min_active_separation(now_sec)
        if min_d < self.d_safe:
            if not self._collision_frozen:
                self._collision_frozen = True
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

        # 50 Hz proximity early-hold guard (< 0.45 m): guards circular rear-end AND line lateral drift
        if self.fault_monitor.check_rear_end_proximity(
            suspect_id=self.suspect_drone,
            active_ids=self.active_drones,
            proximity_early_hold_dist=self.proximity_early_hold_dist,
            now=now_sec,
        ):
            self.early_proximity_triggered = True
            self._record_event(
                now_sec,
                'EARLY_PROXIMITY_HOLD',
                self.suspect_drone,
                f'Neighbor < {self.proximity_early_hold_dist:.2f}m of {self.suspect_drone}; cutting fly-grace short',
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

        eff_omega_rot = 0.0 if self.is_line_mode else (self.orbit_gain * self.omega_rot)
        eff_omega_wave = self.wave_vel_gain * self.omega_wave
        self.wave_phase = wrap_angle_pi(
            self.wave_phase + eff_omega_wave * dt_step
        )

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
                self.drone_psi[ns] = self.drone_psi[ns] + eff_omega_rot * dt_step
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

    def _step_kill_and_clear(self, now_sec: float) -> None:
        assert self.state_start_time is not None
        elapsed = now_sec - self.state_start_time
        self._evaluate_brake_splines(elapsed, self.brake_ramp_sec)

        if len(self.active_drones) == 0:
            self._transition_to(SwarmState.COMPLETED, now_sec)
            return

        evicted_clear = (
            True
            if self.clearing_drone_id is None
            else self.fault_monitor.is_evicted_cleared(
                self.clearing_drone_id, now_sec
            )
        )
        if (
            elapsed >= self.clearance_min_sec and evicted_clear
        ) or elapsed >= self.clearance_max_sec:
            self.wave_amp_gain = 0.0
            self.orbit_gain = 0.0
            self.wave_vel_gain = 0.0
            self._seed_level_z_splines(now_sec)
            self._transition_to(
                SwarmState.LEVEL_Z,
                now_sec,
                f'KILL_AND_CLEAR -> LEVEL_Z ({len(self.active_drones)} active drones)',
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
                if (self.task_mode == 'circle_wave' and self.tangent_yaw)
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

            if self.task_mode in ('hover', 'move_x'):
                self.current_radius = 0.0
                self.current_line_length = 0.0
                self.reconfig_progress = 1.0
                self._seed_point_to_point_splines(now_sec, 0.5, dx=0.0, dy=0.0)
                target_st = self._active_wave_state()
                self._transition_to(
                    target_st,
                    now_sec,
                    f'LEVEL_Z -> {target_st.value} (N={len(self.active_drones)}, held in place)',
                )
                return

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

            if self.is_line_mode and self.line_in_place:
                self._enter_line_in_place_wave(
                    now_sec,
                    f'LEVEL_Z -> LINE_WAVE (in-place, N={len(self.active_drones)})',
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

        # Pairwise separation guard with +0.05m hysteresis & 5.0s deadlock cap
        min_d, pa, pb = self._min_active_separation(now_sec)
        if not self._reconfig_separation_paused and min_d < self.d_safe:
            self._reconfig_separation_paused = True
            self._reconfig_pause_started_t = now_sec
            self.get_logger().warn(
                f'[RECONFIG GUARD] {pa}<->{pb} d={min_d:.3f}m < {self.d_safe:.2f}m; pausing contraction spline.'
            )
        elif self._reconfig_separation_paused and min_d >= (self.d_safe + 0.05):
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
    def _emit_setpoint_msgs(
        self,
        ns: str,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        yaw_rad: Optional[float] = None,
    ) -> None:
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

    def _step_individual_landings(self, now_sec: float) -> None:
        if not self.individual_landing_drones or self.emergency_stopped or self.swarm_disarmed:
            return
        for ns, info in list(self.individual_landing_drones.items()):
            elapsed = max(0.0, now_sec - float(info['t0']))
            dur = float(info['dur'])
            if elapsed >= dur:
                self._emit_setpoint_msgs(
                    ns,
                    (float(info['x']), float(info['y']), self.z_touchdown),
                    (0.0, 0.0, 0.0),
                )
                continue
            z_val, vz_val = eval_safe_land_z_vz(
                z0=float(info['z0']),
                z_touchdown=self.z_touchdown,
                elapsed=elapsed,
                duration=dur,
                vz0=float(info['vz0']),
                max_peak_speed=self.land_max_peak_speed,
            )
            self._emit_setpoint_msgs(
                ns,
                (float(info['x']), float(info['y']), z_val),
                (0.0, 0.0, vz_val),
            )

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
        self._emit_setpoint_msgs(ns, pos, vel, yaw_rad=yaw_rad)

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
        for ns in self.drone_namespaces:
            rec = self.fault_monitor.records[ns]
            age_s = self.fault_monitor.odom_age_sec(ns, now_sec)
            age_ms: Optional[float] = (
                round(age_s * 1000.0, 1) if math.isfinite(age_s) else None
            )
            if rec.status == DroneHealthStatus.EVICTED:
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
                drones_info[ns] = {
                    'status': rec.status.value,
                    'slot_angle_deg': slot_deg,
                    'slot_line_offset_m': slot_off,
                    'wave_phase_deg': round(phase_deg, 2),
                    'tracking_error_m': round(rec.tracking_error_m, 4),
                    'odom_age_ms': age_ms,
                }

        return {
            'timestamp': round(max(0.0, float(now_sec)), 3),
            'fsm_state': self.state.value,
            'estop_active': bool(self.emergency_stopped),
            'task_mode': self.task_mode,
            'hover_frozen': bool(self.hover_frozen),
            'enable_self_healing': bool(self.enable_self_healing),
            'active_drones': list(self.active_drones),
            'evicted_drones': list(self.evicted_drones),
            'formation': {
                'formation_type': self.formation_type,
                'center_xy': [round(self.center_x, 4), round(self.center_y, 4)],
                'z_base': round(self.z_base, 3),
                'amplitude': round(self.amplitude, 3),
                'delta_x': round(self.delta_x, 3),
                'delta_y': round(self.delta_y, 3),
                'move_duration': round(self.move_duration, 2),
                'current_radius': round(self.current_radius, 4),
                'target_radius': round(self.target_radius, 4),
                'line_spacing_m': round(self.line_spacing, 4),
                'current_line_length_m': round(self.current_line_length, 4),
                'target_line_length_m': round(self.target_line_length, 4),
                'line_axis_deg': round(self.line_axis_deg, 2),
                'line_in_place': bool(self.line_in_place),
                'angular_spacing_deg': round(spacing_deg, 2),
                'wave_envelope': round(self.wave_amp_gain, 4),
                'orbit_envelope': round(self.orbit_gain, 4),
                'reconfig_progress': round(self.reconfig_progress, 4),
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
        default_task='hover',
        node_name='unified_healing_swarm',
    )


if __name__ == '__main__':
    main()
