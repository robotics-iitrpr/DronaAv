#!/usr/bin/env python3
"""
Scalable Multi-UAV Circular & Collinear Line Wave Trajectory Generator.

ROS 2 Jazzy/Humble node implementing a finite state machine supporting both:
  - Task 1 ('line_wave'): Stationary collinear horizontal formation + vertical traveling sine wave
  - Task 2 ('circle_wave'): Equispaced orbital rotation + decoupled vertical traveling sine wave

Key Integrated Capabilities:
  - Dedicated 4-drone single-camera mode (R=0.60 m, line_spacing=0.50 m default) vs scalable N!=4 mode
  - Live formation switching via /swarm/set_task (std_msgs/msg/String: 'line_wave' | 'circle_wave' | 'land')
  - Selectable localization source ('sim' -> /<ns>/odometry, 'vision' -> /<ns>/vision/odom, 'pluto' -> /d<k>_odom)
  - Dual setpoint output: /<ns>/target_pose + /<ns>/cmd_vel AND /d<k>_trajectory_setpoint (nav_msgs/Odometry)
  - Non-crossing minimum-chord circular slot assignment & Kuhn-Munkres optimal line slot assignment
  - Symmetric zero-jerk quintic minimum-jerk splines & wave ramp-in / ramp-out envelopes
  - Single/dual 10 ft (3.05 m) overhead camera FOV frustum validation at wave crest
  - Continuous 50 Hz 250 ms telemetry watchdog, 3D pairwise collision guard (d_safe = 0.40 m),
    GCS /swarm/hover_freeze phase hold, and /swarm/emergency_stop motor cutoff
"""

from enum import Enum
from functools import partial
import math
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, String


class SwarmState(Enum):
    """Finite state machine phases for Line Wave and Circular Wave execution."""

    WAITING_ODOM = 0
    TAKEOFF = 1
    ALIGN_CIRCLE = 2
    CIRCULAR_WAVE = 3
    ALIGN_LINE = 4
    LINE_WAVE = 5
    LAND = 6
    COMPLETED = 7


def _solve_hungarian(cost_matrix: List[List[float]]) -> List[int]:
    """Exact O(N^3) Kuhn-Munkres assignment returning slot index for each row."""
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


class CircularStructureGenerator(Node):
    """Scalable N-drone circular & collinear line wave trajectory generator node."""

    DEFAULT_FOUR_DRONE_RADIUS = 0.60
    DEFAULT_FOUR_DRONE_LINE_SPACING = 0.50

    def __init__(self) -> None:
        super().__init__('circular_structure_generator')

        # 1. Declare ROS 2 parameters
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')  # 'sim', 'vision', or 'pluto'
        self.declare_parameter('task_mode', 'circle_wave')    # 'circle_wave' or 'line_wave'
        self.declare_parameter('enable_line_wave', True)
        self.declare_parameter('radius', 0.0)
        self.declare_parameter('line_spacing', 0.0)
        self.declare_parameter('line_axis', 'Y')              # 'Y' or 'X'
        self.declare_parameter('z_base', 1.30)
        self.declare_parameter('amplitude', 0.30)
        self.declare_parameter('t_rot', 12.0)
        self.declare_parameter('t_wave', 6.0)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('d_safe', 0.40)
        self.declare_parameter('takeoff_duration', 4.0)
        self.declare_parameter('align_duration', 4.8)
        self.declare_parameter('wave_ramp_duration', 2.0)
        self.declare_parameter('max_wave_duration', 0.0)
        self.declare_parameter('land_duration', 4.0)
        self.declare_parameter('settle_tolerance', 0.08)
        self.declare_parameter('watchdog_timeout', 0.25)
        self.declare_parameter('ceiling_height', 3.05)
        self.declare_parameter('camera_hfov_deg', 70.0)
        self.declare_parameter('camera_offset_x', 0.30)

        # 2. Read and validate parameters
        self.num_drones: int = int(self.get_parameter('num_drones').value)
        if self.num_drones < 1:
            raise ValueError('Parameter num_drones must be >= 1.')

        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(self.get_parameter('localization_source').value).lower()
        self.drone_namespaces: List[str] = [
            f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)
        ]

        raw_task = str(self.get_parameter('task_mode').value).strip().lower()
        self.enable_line_wave: bool = bool(self.get_parameter('enable_line_wave').value)
        if raw_task == 'line_wave' and self.enable_line_wave:
            self.task_mode: str = 'line_wave'
        else:
            self.task_mode = 'circle_wave'

        raw_axis = str(self.get_parameter('line_axis').value).strip().upper()
        self.line_axis: str = 'X' if raw_axis == 'X' else 'Y'

        requested_radius: float = float(self.get_parameter('radius').value)
        requested_spacing: float = float(self.get_parameter('line_spacing').value)
        self.z_base: float = float(self.get_parameter('z_base').value)
        self.amplitude: float = float(self.get_parameter('amplitude').value)
        self.t_rot: float = float(self.get_parameter('t_rot').value)
        self.t_wave: float = float(self.get_parameter('t_wave').value)
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        self.d_safe: float = float(self.get_parameter('d_safe').value)
        self.takeoff_duration: float = float(self.get_parameter('takeoff_duration').value)
        self.align_duration: float = float(self.get_parameter('align_duration').value)
        self.wave_ramp_duration: float = float(self.get_parameter('wave_ramp_duration').value)
        self.max_wave_duration: float = float(self.get_parameter('max_wave_duration').value)
        self.land_duration: float = float(self.get_parameter('land_duration').value)
        self.settle_tolerance: float = float(self.get_parameter('settle_tolerance').value)
        self.watchdog_timeout: float = float(self.get_parameter('watchdog_timeout').value)
        self.ceiling_height: float = float(self.get_parameter('ceiling_height').value)
        self.camera_hfov_deg: float = float(self.get_parameter('camera_hfov_deg').value)
        self.camera_offset_x: float = abs(float(self.get_parameter('camera_offset_x').value))

        if self.rate_hz <= 0.0:
            raise ValueError('Parameter rate_hz must be > 0.')

        max_safe_amp = max(0.0, self.z_base - 0.20)
        if self.amplitude > max_safe_amp:
            self.get_logger().warn(
                f'Amplitude {self.amplitude:.2f}m reduced to {max_safe_amp:.2f}m for floor safety.'
            )
            self.amplitude = max_safe_amp

        # 3. Compute safe circular radius & safe collinear spacing within 10 ft camera frustum
        self.radius: float = self._compute_and_validate_radius(requested_radius)
        self.line_spacing: float = self._compute_and_validate_line_spacing(requested_spacing)

        # 4. Precompute angular rates and phase spacing
        self.omega_rot: float = (2.0 * math.pi) / self.t_rot if self.t_rot > 0.0 else 0.0
        self.omega_wave: float = (2.0 * math.pi) / self.t_wave if self.t_wave > 0.0 else 0.0
        self.delta_phi: float = (2.0 * math.pi) / float(self.num_drones)
        self.dt: float = 1.0 / self.rate_hz

        # 5. Finite State Machine & phase integrators
        self.state: SwarmState = SwarmState.WAITING_ODOM
        self.state_start_time: Optional[float] = None
        self.wave_active_time: float = 0.0
        self.orbital_phase: float = 0.0
        self.wave_phase: float = 0.0
        self.landing_requested: bool = False
        self.ramp_down_start_time: Optional[float] = None
        self.hover_frozen: bool = False
        self.emergency_stopped: bool = False
        self.swarm_disarmed: bool = False
        self.drone_armed: Dict[str, bool] = {
            ns: True for ns in self.drone_namespaces
        }

        self.center_x: float = 0.0
        self.center_y: float = 0.0
        self.slot_assignment: Dict[str, int] = {
            ns: i for i, ns in enumerate(self.drone_namespaces)
        }
        self.odom_cache: Dict[str, Tuple[float, float, float, float]] = {}
        self.takeoff_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.align_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.land_start_poses: Dict[str, Tuple[float, float, float]] = {}
        self.last_commanded_poses: Dict[str, Tuple[float, float, float]] = {}

        self.last_msg_sim_time: Dict[str, float] = {}
        self.ignore_odom_until_wall: float = 0.0
        self._watchdog_frozen: bool = False
        self._collision_frozen: bool = False

        # 6. Create per-drone subscribers and publishers
        self.odom_subs = {}
        self.pose_pubs = {}
        self.vel_pubs = {}
        self.pluto_setpoint_pubs = {}

        for idx, ns in enumerate(self.drone_namespaces):
            drone_id = idx + 1
            if self.localization_source == 'vision':
                odom_topic = f'/{ns}/vision/odom'
            elif self.localization_source in ('pluto', 'hardware'):
                odom_topic = f'/d{drone_id}_odom'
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
                f'/d{drone_id}_trajectory_setpoint',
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
                f'/d{drone_id}_arm',
                partial(self._per_drone_arm_callback, drone_ns=ns),
                10,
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

        cam_mode = 'single-camera' if self.num_drones == 4 else 'dual-camera'
        self.get_logger().info(
            f'Initialized SwarmTrajectoryGenerator | mode={self.task_mode} | '
            f'N={self.num_drones} ({cam_mode}) {self.drone_namespaces} | '
            f'source={self.localization_source} | R={self.radius:.2f}m, '
            f'line_spacing={self.line_spacing:.2f}m ({self.line_axis}), '
            f'z_base={self.z_base:.2f}m, amplitude={self.amplitude:.2f}m, '
            f'T_rot={self.t_rot:.1f}s, T_wave={self.t_wave:.1f}s, rate={self.rate_hz:.1f}Hz'
        )
        self.get_logger().info('State: WAITING_ODOM - Waiting for odometry from all drones...')

    def _compute_and_validate_radius(self, requested_radius: float) -> float:
        """Compute safe radius (0.60 m default for N==4 single-cam, >=0.80 m for N!=4) and check FOV."""
        if self.num_drones == 4:
            auto_scaled_radius = self.DEFAULT_FOUR_DRONE_RADIUS
        else:
            auto_scaled_radius = max(0.80, (self.num_drones * 0.45) / (2.0 * math.pi))

        if self.num_drones > 1:
            chord_safe_radius = (self.d_safe * 1.15) / (2.0 * math.sin(math.pi / self.num_drones))
        else:
            chord_safe_radius = 0.0
        min_safe_radius = max((self.num_drones * 0.45) / (2.0 * math.pi), chord_safe_radius)

        if requested_radius <= 0.0:
            radius = max(auto_scaled_radius, min_safe_radius)
        elif requested_radius < min_safe_radius:
            self.get_logger().warn(
                f'Requested radius {requested_radius:.2f}m is below safe multi-drone bound '
                f'{min_safe_radius:.2f}m for N={self.num_drones}; scaling up to {min_safe_radius:.2f}m.'
            )
            radius = min_safe_radius
        else:
            radius = requested_radius

        crest_z = self.z_base + self.amplitude
        vertical_clearance = self.ceiling_height - crest_z
        if vertical_clearance <= 0.20:
            self.get_logger().error(
                f'Wave crest ({crest_z:.2f}m) violates ceiling clearance '
                f'(ceiling={self.ceiling_height:.2f}m)!'
            )
        else:
            half_fov_rad = math.radians(self.camera_hfov_deg * 0.5)
            wide_half_span = vertical_clearance * math.tan(half_fov_rad)
            eff_offset_x = 0.0 if self.num_drones == 4 else self.camera_offset_x
            narrow_half_span = vertical_clearance * (0.75 * math.tan(half_fov_rad)) + eff_offset_x
            frustum_radius = min(wide_half_span, narrow_half_span)
            cam_label = 'Single-camera' if self.num_drones == 4 else 'Dual-camera'
            if radius > frustum_radius:
                self.get_logger().warn(
                    f'{cam_label} FOV warning: R={radius:.2f}m exceeds 10ft camera frustum '
                    f'({frustum_radius:.2f}m) at wave crest z={crest_z:.2f}m.'
                )
            else:
                self.get_logger().info(
                    f'{cam_label} FOV check passed: R={radius:.2f}m <= frustum={frustum_radius:.2f}m '
                    f'at wave crest z={crest_z:.2f}m (ceiling={self.ceiling_height:.2f}m).'
                )

        return radius

    def _compute_and_validate_line_spacing(self, requested_spacing: float) -> float:
        """Compute safe collinear spacing (>= 1.15 * d_safe, fitting 10 ft camera frustum)."""
        min_safe_spacing = max(0.46, self.d_safe * 1.15)
        if requested_spacing <= 0.0:
            if self.num_drones <= 4:
                spacing = max(self.DEFAULT_FOUR_DRONE_LINE_SPACING, min_safe_spacing)
            else:
                crest_z = self.z_base + self.amplitude
                clearance = max(0.4, self.ceiling_height - crest_z)
                max_span = 1.75 * clearance * math.tan(math.radians(self.camera_hfov_deg * 0.5))
                spacing = max(min_safe_spacing, min(0.55, max_span / max(1, self.num_drones - 1)))
        else:
            spacing = max(min_safe_spacing, requested_spacing)
        return spacing

    def _line_slot_xy(self, slot_idx: int) -> Tuple[float, float]:
        """Return world (x, y) coordinates for collinear slot k in [0..N-1]."""
        offset = (float(slot_idx) - 0.5 * float(self.num_drones - 1)) * self.line_spacing
        if self.line_axis == 'X':
            return self.center_x + offset, self.center_y
        return self.center_x, self.center_y + offset

    def _assign_non_crossing_circle_slots(self) -> None:
        """Assign drones to perimeter slots theta_k = k*(2*pi/N) without crossing paths."""
        if self.num_drones == 1:
            self.slot_assignment = {self.drone_namespaces[0]: 0}
            return

        def polar_angle(ns: str) -> float:
            x0, y0 = self._current_xy_for_assignment(ns)
            ang = math.atan2(y0 - self.center_y, x0 - self.center_x)
            return ang if ang >= 0.0 else ang + 2.0 * math.pi

        ccw_drones = sorted(self.drone_namespaces, key=polar_angle)

        best_shift = 0
        best_cost = float('inf')
        for shift in range(self.num_drones):
            cost = 0.0
            for rank, ns in enumerate(ccw_drones):
                slot = (rank + shift) % self.num_drones
                theta_slot = float(slot) * self.delta_phi
                gx = self.center_x + self.radius * math.cos(theta_slot)
                gy = self.center_y + self.radius * math.sin(theta_slot)
                x0, y0 = self._current_xy_for_assignment(ns)
                cost += (gx - x0) ** 2 + (gy - y0) ** 2
            if cost < best_cost - 1e-9:
                best_cost = cost
                best_shift = shift

        self.slot_assignment = {
            ns: (rank + best_shift) % self.num_drones
            for rank, ns in enumerate(ccw_drones)
        }
        summary = ', '.join(
            f'{ns}->slot {self.slot_assignment[ns]} ({math.degrees(self.slot_assignment[ns] * self.delta_phi):.0f}deg)'
            for ns in self.drone_namespaces
        )
        self.get_logger().info(f'Non-crossing circular slot assignment: {summary}')

    def _assign_non_crossing_line_slots(self) -> None:
        """Assign drones to collinear slots minimizing total squared Euclidean travel (non-crossing)."""
        if self.num_drones == 1:
            self.slot_assignment = {self.drone_namespaces[0]: 0}
            return

        cost_matrix: List[List[float]] = []
        for ns in self.drone_namespaces:
            x0, y0 = self._current_xy_for_assignment(ns)
            row: List[float] = []
            for slot_k in range(self.num_drones):
                gx, gy = self._line_slot_xy(slot_k)
                row.append((gx - x0) ** 2 + (gy - y0) ** 2)
            cost_matrix.append(row)

        perm = _solve_hungarian(cost_matrix)
        self.slot_assignment = {
            ns: perm[idx] for idx, ns in enumerate(self.drone_namespaces)
        }
        summary = ', '.join(
            f'{ns}->slot {self.slot_assignment[ns]}'
            for ns in self.drone_namespaces
        )
        self.get_logger().info(
            f'Non-crossing collinear {self.line_axis}-axis slot assignment: {summary}'
        )

    def _current_xy_for_assignment(self, ns: str) -> Tuple[float, float]:
        if ns in self.last_commanded_poses:
            p = self.last_commanded_poses[ns]
            return p[0], p[1]
        if ns in self.odom_cache:
            p = self.odom_cache[ns]
            return p[0], p[1]
        return 0.0, 0.0

    def _assign_slots_for_active_mode(self) -> None:
        if self.task_mode == 'line_wave':
            self._assign_non_crossing_line_slots()
        else:
            self._assign_non_crossing_circle_slots()

    def _target_align_state(self) -> SwarmState:
        return (
            SwarmState.ALIGN_LINE
            if self.task_mode == 'line_wave'
            else SwarmState.ALIGN_CIRCLE
        )

    def _now_sec(self) -> float:
        """Return current ROS clock time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_task_callback(self, msg: String) -> None:
        """Switch active formation ('line_wave' | 'circle_wave' | 'land') from GCS or CLI."""
        req = msg.data.strip().lower()
        if req == 'land':
            self._land_command_callback(Empty())
            return

        if req not in ('line_wave', 'circle_wave'):
            self.get_logger().warn(f'Ignoring unsupported task_mode "{msg.data}".')
            return

        if req == 'line_wave' and not self.enable_line_wave:
            self.get_logger().warn(
                'Task 1 (line_wave) requested, but enable_line_wave:=False; remaining in circle_wave.'
            )
            return

        prev_mode = self.task_mode
        self.task_mode = req
        self.get_logger().info(f'[SET TASK] Active formation set to: {self.task_mode}')

        # If currently disarmed or in E-Stop, store new mode for upcoming /swarm/reset or /swarm/arm
        if self.emergency_stopped or self.swarm_disarmed or self.state == SwarmState.WAITING_ODOM:
            return

        now_sec = self._now_sec()
        if self.state == SwarmState.COMPLETED:
            self._reset_callback(Empty())
            return

        if prev_mode != req or self.state in (
            SwarmState.CIRCULAR_WAVE,
            SwarmState.LINE_WAVE,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.ALIGN_LINE,
        ):
            self.hover_frozen = False
            self.landing_requested = False
            self.ramp_down_start_time = None
            for ns in self.drone_namespaces:
                self.align_start_poses[ns] = self.last_commanded_poses.get(
                    ns,
                    self.odom_cache.get(ns, (0.0, 0.0, self.z_base))[:3],
                )
            self._assign_slots_for_active_mode()
            self._transition_to(self._target_align_state(), now_sec)

    def _reset_callback(self, _msg: Empty) -> None:
        """Reset FSM, phase accumulators, and pose caches for clean mission restart."""
        zero_twist = Twist()
        for ns in self.drone_namespaces:
            self.vel_pubs[ns].publish(zero_twist)

        self.odom_cache.clear()
        self.takeoff_start_poses.clear()
        self.align_start_poses.clear()
        self.land_start_poses.clear()
        self.last_commanded_poses.clear()

        self.wave_active_time = 0.0
        self.orbital_phase = 0.0
        self.wave_phase = 0.0
        self.landing_requested = False
        self.ramp_down_start_time = None
        self.hover_frozen = False
        self.emergency_stopped = False
        self.swarm_disarmed = False
        for ns in self.drone_namespaces:
            self.drone_armed[ns] = True
        self.last_msg_sim_time.clear()
        self._watchdog_frozen = False
        self._collision_frozen = False
        self.ignore_odom_until_wall = time.monotonic() + 0.35

        self.state = SwarmState.WAITING_ODOM
        self.state_start_time = None
        self.get_logger().info(
            f'[FSM RESET] Swarm reset triggered (mode={self.task_mode}); '
            're-acquiring odometry before takeoff/alignment.'
        )

    def _start_wave_callback(self, _msg: Empty) -> None:
        """Resume from hover freeze or restart mission if previously completed/stopped/disarmed."""
        if self.hover_frozen:
            self.hover_frozen = False
            self.get_logger().info('Resuming wave progression from hover freeze.')
            return
        if (
            self.emergency_stopped
            or self.swarm_disarmed
            or self.state == SwarmState.COMPLETED
            or not all(self.drone_armed.values())
        ):
            self._reset_callback(Empty())

    def _per_drone_arm_callback(self, msg: Bool, drone_ns: str) -> None:
        """Track per-drone arm/disarm overrides from GCS or hardware controllers."""
        self.drone_armed[drone_ns] = bool(msg.data)
        if not msg.data:
            self.vel_pubs[drone_ns].publish(Twist())

    def _align_command_callback(self, _msg: Empty) -> None:
        """Unfreeze or trigger formation alignment when requested from GCS."""
        if self.hover_frozen:
            self.hover_frozen = False
        if (
            not self.emergency_stopped
            and not self.swarm_disarmed
            and self.state in (SwarmState.CIRCULAR_WAVE, SwarmState.LINE_WAVE)
        ):
            now_sec = self._now_sec()
            for ns in self.drone_namespaces:
                self.align_start_poses[ns] = self.last_commanded_poses.get(
                    ns, self.odom_cache[ns][:3]
                )
            self._assign_slots_for_active_mode()
            self._transition_to(self._target_align_state(), now_sec)

    def _hover_freeze_callback(self, msg: Bool) -> None:
        """Soft-safety hold: freeze or resume orbital + vertical wave phase progression."""
        next_freeze = bool(msg.data)
        if next_freeze != self.hover_frozen:
            self.hover_frozen = next_freeze
            self.get_logger().info(
                f'[FSM] Hover freeze {"ENABLED (holding 3D station)" if next_freeze else "RELEASED"}.'
            )

    def _emergency_stop_callback(self, _msg: Empty) -> None:
        """Immediate motor stop latch triggered by /swarm/emergency_stop."""
        self.emergency_stopped = True
        self.swarm_disarmed = True
        self.hover_frozen = False
        for ns in self.drone_namespaces:
            self.drone_armed[ns] = False
        zero_twist = Twist()
        for ns in self.drone_namespaces:
            self.vel_pubs[ns].publish(zero_twist)
        self.state = SwarmState.COMPLETED
        self.get_logger().error('[EMERGENCY STOP] Halted trajectory output and zeroed command velocities.')

    def _arm_command_callback(self, msg: Bool) -> None:
        """Handle global /swarm/arm Bool command from GCS (True=rearm & start, False=immediate disarm)."""
        if bool(msg.data):
            if (
                self.emergency_stopped
                or self.swarm_disarmed
                or self.state == SwarmState.COMPLETED
                or not all(self.drone_armed.values())
            ):
                self._reset_callback(Empty())
        else:
            self.swarm_disarmed = True
            self.hover_frozen = False
            for ns in self.drone_namespaces:
                self.drone_armed[ns] = False
            zero_twist = Twist()
            for ns in self.drone_namespaces:
                self.vel_pubs[ns].publish(zero_twist)
            self.state = SwarmState.COMPLETED
            self.get_logger().warn('[GLOBAL DISARM] Disarmed swarm and halted trajectory setpoints.')

    def _odom_callback(self, msg: Odometry, drone_ns: str) -> None:
        """Cache latest finite 3D position and detect Gazebo clock rollback."""
        if time.monotonic() < self.ignore_odom_until_wall:
            return

        t_msg = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        prev_t = self.last_msg_sim_time.get(drone_ns)
        if prev_t is not None and t_msg > 0.0 and t_msg < prev_t - 0.5:
            self.get_logger().info('Detected simulation clock rollback; auto-resetting trajectory FSM.')
            self._reset_callback(Empty())
            return
        if t_msg > 0.0:
            self.last_msg_sim_time[drone_ns] = t_msg

        pos = msg.pose.pose.position
        if not (math.isfinite(pos.x) and math.isfinite(pos.y) and math.isfinite(pos.z)):
            self.get_logger().warn(
                f'Ignoring non-finite odometry sample on {drone_ns}.',
                throttle_duration_sec=2.0,
            )
            return
        self.odom_cache[drone_ns] = (
            float(pos.x),
            float(pos.y),
            float(pos.z),
            self._now_sec(),
        )

    def _land_command_callback(self, _msg: Empty) -> None:
        """Trigger smooth wave ramp-down and controlled landing on /swarm/land."""
        self.hover_frozen = False
        now_sec = self._now_sec()
        if (
            self.state in (SwarmState.CIRCULAR_WAVE, SwarmState.LINE_WAVE)
            and not self.landing_requested
        ):
            self.landing_requested = True
            self.ramp_down_start_time = self.wave_active_time
            self.get_logger().info('Landing requested: ramping wave smoothly to z_base before descent.')
        elif self.state in (
            SwarmState.TAKEOFF,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.ALIGN_LINE,
        ):
            for ns in self.drone_namespaces:
                self.land_start_poses[ns] = self.last_commanded_poses.get(
                    ns, self.odom_cache[ns][:3]
                )
            self._transition_to(SwarmState.LAND, now_sec)

    @staticmethod
    def _quintic_scaling(tau: float, duration: float) -> Tuple[float, float]:
        """Compute minimum-jerk quintic s(tau) in [0, 1] and time derivative ds/dt."""
        if duration <= 0.0:
            return 1.0, 0.0
        tau_c = max(0.0, min(1.0, tau))
        s = 10.0 * (tau_c ** 3) - 15.0 * (tau_c ** 4) + 6.0 * (tau_c ** 5)
        if tau <= 0.0 or tau >= 1.0:
            ds_dt = 0.0
        else:
            ds_dt = (
                30.0 * (tau_c ** 2) - 60.0 * (tau_c ** 3) + 30.0 * (tau_c ** 4)
            ) / duration
        return s, ds_dt

    @staticmethod
    def _smooth_bell_lane(tau: float, duration: float) -> Tuple[float, float]:
        """Zero-endpoint vertical clearance bell 16*tau^2*(1-tau)^2 and time derivative."""
        if duration <= 0.0 or tau <= 0.0 or tau >= 1.0:
            return 0.0, 0.0
        t = max(0.0, min(1.0, tau))
        val = 16.0 * (t ** 2) * ((1.0 - t) ** 2)
        dval_dt = (32.0 * t * (1.0 - t) * (1.0 - 2.0 * t)) / duration
        return val, dval_dt

    def _check_telemetry_watchdog(self, now_sec: float) -> bool:
        """Ensure every armed drone updated odometry within watchdog_timeout (250 ms)."""
        for ns in self.drone_namespaces:
            if not self.drone_armed.get(ns, True):
                continue
            if ns not in self.odom_cache:
                return False
            _, _, _, last_rx = self.odom_cache[ns]
            age_sec = now_sec - last_rx
            if age_sec > self.watchdog_timeout:
                if not self._watchdog_frozen:
                    self.get_logger().error(
                        f'[Watchdog Timeout] {ns} odometry stale for '
                        f'{age_sec * 1000.0:.1f}ms (> {self.watchdog_timeout * 1000.0:.0f}ms). '
                        'Holding current positions.'
                    )
                    self._watchdog_frozen = True
                return False

        if self._watchdog_frozen:
            self.get_logger().info('Telemetry restored on all drones. Resuming trajectory.')
            self._watchdog_frozen = False
        return True

    def _compute_min_pairwise_separation(self) -> Tuple[float, Optional[Tuple[str, str]]]:
        """Return minimum 3D Euclidean distance and closest pair among armed airborne drones."""
        min_dist = float('inf')
        closest_pair = None
        active = [ns for ns in self.drone_namespaces if self.drone_armed.get(ns, True)]
        for i in range(len(active)):
            ns_i = active[i]
            xi, yi, zi, _ = self.odom_cache[ns_i]
            for j in range(i + 1, len(active)):
                ns_j = active[j]
                xj, yj, zj, _ = self.odom_cache[ns_j]
                dist = math.sqrt((xi - xj) ** 2 + (yi - yj) ** 2 + (zi - zj) ** 2)
                if dist < min_dist:
                    min_dist = dist
                    closest_pair = (ns_i, ns_j)
        return min_dist, closest_pair

    def _check_pairwise_separation(self) -> bool:
        """Assert 3D Euclidean separation d_ij >= d_safe across all drone pairs."""
        min_dist, pair = self._compute_min_pairwise_separation()
        if pair is not None and min_dist < self.d_safe:
            if not self._collision_frozen:
                self.get_logger().error(
                    f'[Collision Guard] Separation violation ({pair[0]}, {pair[1]}): '
                    f'd_ij={min_dist:.3f}m < d_safe={self.d_safe:.2f}m. '
                    'Freezing phase integration and holding position.'
                )
                self._collision_frozen = True
            return False

        if self._collision_frozen:
            self.get_logger().info('Pairwise 3D separation clear. Resuming phase integration.')
            self._collision_frozen = False
        return True

    def _publish_setpoint(
        self,
        drone_ns: str,
        pos: Tuple[float, float, float],
        vel: Tuple[float, float, float],
        stamp_msg,
    ) -> None:
        """Publish time-stamped PoseStamped, feedforward Twist, and Pluto Odometry setpoint."""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp_msg
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = float(pos[0])
        pose_msg.pose.position.y = float(pos[1])
        pose_msg.pose.position.z = float(pos[2])
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = 0.0
        pose_msg.pose.orientation.w = 1.0

        vel_msg = Twist()
        vel_msg.linear.x = float(vel[0])
        vel_msg.linear.y = float(vel[1])
        vel_msg.linear.z = float(vel[2])
        vel_msg.angular.x = 0.0
        vel_msg.angular.y = 0.0
        vel_msg.angular.z = 0.0

        sp_odom = Odometry()
        sp_odom.header.stamp = stamp_msg
        sp_odom.header.frame_id = 'world'
        sp_odom.child_frame_id = f'{drone_ns}/base_link'
        sp_odom.pose.pose = pose_msg.pose
        sp_odom.twist.twist = vel_msg

        self.pose_pubs[drone_ns].publish(pose_msg)
        self.vel_pubs[drone_ns].publish(vel_msg)
        self.pluto_setpoint_pubs[drone_ns].publish(sp_odom)
        self.last_commanded_poses[drone_ns] = pos

    def _publish_state_status(self) -> None:
        """Publish active FSM + formation mode string on /swarm/state."""
        msg = String()
        if self.emergency_stopped:
            msg.data = 'EMERGENCY_STOP'
        elif self.swarm_disarmed:
            msg.data = 'DISARMED'
        elif self.state in (SwarmState.WAITING_ODOM, SwarmState.TAKEOFF, SwarmState.LAND, SwarmState.COMPLETED):
            prefix = 'LINE' if self.task_mode == 'line_wave' else 'CIRCULAR'
            msg.data = f'{prefix}_{self.state.name}'
        else:
            msg.data = self.state.name
        self.state_pub.publish(msg)

    def _transition_to(self, next_state: SwarmState, now_sec: float) -> None:
        """Log state transition and reset state timer."""
        self.get_logger().info(f'[FSM] {self.state.name} -> {next_state.name}')
        self.state = next_state
        self.state_start_time = now_sec

    def _compute_wave_envelope(self) -> Tuple[float, float]:
        """Compute smooth [0, 1] wave ramp-in / ramp-out scalar alpha and derivative dalpha/dt."""
        if (
            not self.landing_requested
            and self.max_wave_duration > 0.0
            and self.wave_active_time >= max(0.0, self.max_wave_duration - self.wave_ramp_duration)
        ):
            self.landing_requested = True
            self.ramp_down_start_time = self.wave_active_time

        if self.landing_requested and self.ramp_down_start_time is not None:
            ramp_down_elapsed = self.wave_active_time - self.ramp_down_start_time
            if self.wave_ramp_duration > 0.0:
                tau_out = ramp_down_elapsed / self.wave_ramp_duration
                s_out, ds_out = self._quintic_scaling(tau_out, self.wave_ramp_duration)
                return 1.0 - s_out, -ds_out
            return 0.0, 0.0

        if self.wave_ramp_duration > 0.0 and self.wave_active_time < self.wave_ramp_duration:
            tau_in = self.wave_active_time / self.wave_ramp_duration
            return self._quintic_scaling(tau_in, self.wave_ramp_duration)

        return 1.0, 0.0

    def _control_loop(self) -> None:
        """50 Hz finite state machine, safety checks, and trajectory publisher."""
        now_sec = self._now_sec()
        stamp_msg = self.get_clock().now().to_msg()
        self._publish_state_status()

        if self.emergency_stopped or self.swarm_disarmed:
            zero_twist = Twist()
            for ns in self.drone_namespaces:
                self.vel_pubs[ns].publish(zero_twist)
            return

        # STATE 0: WAITING_ODOM
        if self.state == SwarmState.WAITING_ODOM:
            if len(self.odom_cache) < self.num_drones:
                return

            # Anchor formation around arena origin (0, 0) if near origin, else mean ground centroid
            raw_cx = sum(
                self.odom_cache[ns][0] for ns in self.drone_namespaces
            ) / float(self.num_drones)
            raw_cy = sum(
                self.odom_cache[ns][1] for ns in self.drone_namespaces
            ) / float(self.num_drones)
            self.center_x = 0.0 if abs(raw_cx) < 0.25 else raw_cx
            self.center_y = 0.0 if abs(raw_cy) < 0.25 else raw_cy

            min_z0 = min(self.odom_cache[ns][2] for ns in self.drone_namespaces)
            for ns in self.drone_namespaces:
                x0, y0, z0, _ = self.odom_cache[ns]
                self.takeoff_start_poses[ns] = (x0, y0, z0)
                self.align_start_poses[ns] = (x0, y0, z0)
                self.last_commanded_poses[ns] = (x0, y0, z0)

            self._assign_slots_for_active_mode()
            self.get_logger().info(
                f'Locked formation centroid (x_c, y_c) = ({self.center_x:.3f}, {self.center_y:.3f}) m'
            )
            # If drones are already airborne (e.g. post mid-air reset), converge directly to slots
            if min_z0 >= 0.45:
                self._transition_to(self._target_align_state(), now_sec)
            else:
                self._transition_to(SwarmState.TAKEOFF, now_sec)
            return

        if self.state == SwarmState.COMPLETED:
            for ns in self.drone_namespaces:
                hold_pos = self.last_commanded_poses.get(ns, (0.0, 0.0, 0.05))
                self._publish_setpoint(ns, hold_pos, (0.0, 0.0, 0.0), stamp_msg)
            return

        # Continuous 50 Hz watchdog & collision checks
        telemetry_ok = self._check_telemetry_watchdog(now_sec)
        separation_ok = self._check_pairwise_separation()

        if not telemetry_ok or not separation_ok or self.hover_frozen:
            if self.hover_frozen and self.state_start_time is not None:
                self.state_start_time += self.dt
            for ns in self.drone_namespaces:
                hold_pos = self.last_commanded_poses.get(ns, self.odom_cache[ns][:3])
                self._publish_setpoint(ns, hold_pos, (0.0, 0.0, 0.0), stamp_msg)
            return

        elapsed = now_sec - (self.state_start_time if self.state_start_time is not None else now_sec)

        # STATE 1: TAKEOFF (Smooth quintic ramp to z_base)
        if self.state == SwarmState.TAKEOFF:
            tau = elapsed / self.takeoff_duration if self.takeoff_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.takeoff_duration)

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.takeoff_start_poses[ns]
                dz = self.z_base - z0
                pos = (x0, y0, z0 + s * dz)
                vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, pos, vel, stamp_msg)

            if elapsed >= self.takeoff_duration:
                for ns in self.drone_namespaces:
                    self.align_start_poses[ns] = self.last_commanded_poses[ns]
                self._assign_slots_for_active_mode()
                self._transition_to(self._target_align_state(), now_sec)

        # STATE 2A: ALIGN_CIRCLE (Quintic minimum-jerk spline to circle perimeter slots)
        elif self.state == SwarmState.ALIGN_CIRCLE:
            tau = elapsed / self.align_duration if self.align_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.align_duration)
            bell, dbell_dt = self._smooth_bell_lane(tau, self.align_duration)

            max_err = 0.0
            for ns in self.drone_namespaces:
                x0, y0, z0 = self.align_start_poses[ns]
                slot_idx = self.slot_assignment[ns]
                theta_init = float(slot_idx) * self.delta_phi
                goal_x = self.center_x + self.radius * math.cos(theta_init)
                goal_y = self.center_y + self.radius * math.sin(theta_init)
                goal_z = self.z_base
                lane_sign = 1.0 if (slot_idx % 2 == 0) else -1.0

                dx = goal_x - x0
                dy = goal_y - y0
                dz = goal_z - z0

                pos = (
                    x0 + s * dx,
                    y0 + s * dy,
                    z0 + s * dz + lane_sign * 0.06 * bell,
                )
                vel = (
                    ds_dt * dx,
                    ds_dt * dy,
                    ds_dt * dz + lane_sign * 0.06 * dbell_dt,
                )
                self._publish_setpoint(ns, pos, vel, stamp_msg)

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((goal_x - mx) ** 2 + (goal_y - my) ** 2 + (goal_z - mz) ** 2)
                if err > max_err:
                    max_err = err

            if elapsed >= self.align_duration and (
                max_err <= self.settle_tolerance or elapsed >= self.align_duration + 1.5
            ):
                self.wave_active_time = 0.0
                self.orbital_phase = 0.0
                self.wave_phase = 0.0
                self.landing_requested = False
                self.ramp_down_start_time = None
                self._transition_to(SwarmState.CIRCULAR_WAVE, now_sec)

        # STATE 2B: ALIGN_LINE (Quintic minimum-jerk spline + vertical clearance lanes to collinear slots)
        elif self.state == SwarmState.ALIGN_LINE:
            tau = elapsed / self.align_duration if self.align_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.align_duration)
            bell, dbell_dt = self._smooth_bell_lane(tau, self.align_duration)

            max_err = 0.0
            for ns in self.drone_namespaces:
                x0, y0, z0 = self.align_start_poses[ns]
                slot_idx = self.slot_assignment[ns]
                goal_x, goal_y = self._line_slot_xy(slot_idx)
                goal_z = self.z_base
                lane_sign = 1.0 if (slot_idx % 2 == 0) else -1.0

                dx = goal_x - x0
                dy = goal_y - y0
                dz = goal_z - z0

                pos = (
                    x0 + s * dx,
                    y0 + s * dy,
                    z0 + s * dz + lane_sign * 0.08 * bell,
                )
                vel = (
                    ds_dt * dx,
                    ds_dt * dy,
                    ds_dt * dz + lane_sign * 0.08 * dbell_dt,
                )
                self._publish_setpoint(ns, pos, vel, stamp_msg)

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((goal_x - mx) ** 2 + (goal_y - my) ** 2 + (goal_z - mz) ** 2)
                if err > max_err:
                    max_err = err

            if elapsed >= self.align_duration and (
                max_err <= self.settle_tolerance or elapsed >= self.align_duration + 1.5
            ):
                self.wave_active_time = 0.0
                self.orbital_phase = 0.0
                self.wave_phase = 0.0
                self.landing_requested = False
                self.ramp_down_start_time = None
                self._transition_to(SwarmState.LINE_WAVE, now_sec)

        # STATE 3A: CIRCULAR_WAVE (Decoupled orbital rotation + vertical traveling sine wave)
        elif self.state == SwarmState.CIRCULAR_WAVE:
            alpha, dalpha_dt = self._compute_wave_envelope()
            eff_omega_rot = alpha * self.omega_rot
            eff_omega_wave = alpha * self.omega_wave

            self.orbital_phase += eff_omega_rot * self.dt
            self.wave_phase += eff_omega_wave * self.dt
            self.wave_active_time += self.dt

            max_err = 0.0
            z_summary = []
            for ns in self.drone_namespaces:
                if not self.drone_armed.get(ns, True):
                    continue
                slot_idx = self.slot_assignment[ns]
                phase_offset = float(slot_idx) * self.delta_phi
                theta_i = self.orbital_phase + phase_offset
                wave_arg = self.wave_phase - phase_offset

                cos_theta = math.cos(theta_i)
                sin_theta = math.sin(theta_i)
                sin_wave = math.sin(wave_arg)
                cos_wave = math.cos(wave_arg)

                x_i = self.center_x + self.radius * cos_theta
                y_i = self.center_y + self.radius * sin_theta
                z_i = self.z_base + alpha * self.amplitude * sin_wave

                vx_i = -self.radius * eff_omega_rot * sin_theta
                vy_i = self.radius * eff_omega_rot * cos_theta
                vz_i = (
                    dalpha_dt * self.amplitude * sin_wave
                    + alpha * self.amplitude * eff_omega_wave * cos_wave
                )

                self._publish_setpoint(ns, (x_i, y_i, z_i), (vx_i, vy_i, vz_i), stamp_msg)
                z_summary.append(f'{z_i:.2f}')

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((x_i - mx) ** 2 + (y_i - my) ** 2 + (z_i - mz) ** 2)
                if err > max_err:
                    max_err = err

            min_sep, _ = self._compute_min_pairwise_separation()
            self.get_logger().info(
                f'[Circular Wave] t={self.wave_active_time:.1f}s | '
                f'Z=[{", ".join(z_summary)}]m | MaxErr={max_err:.3f}m | MinSep={min_sep:.2f}m',
                throttle_duration_sec=1.5,
            )

            if (
                self.landing_requested
                and self.ramp_down_start_time is not None
                and (self.wave_active_time - self.ramp_down_start_time) >= self.wave_ramp_duration
            ):
                for ns in self.drone_namespaces:
                    self.land_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.LAND, now_sec)

        # STATE 3B: LINE_WAVE (Collinear stationary X/Y hold + vertical traveling sine wave)
        elif self.state == SwarmState.LINE_WAVE:
            alpha, dalpha_dt = self._compute_wave_envelope()
            eff_omega_wave = alpha * self.omega_wave

            self.wave_phase += eff_omega_wave * self.dt
            self.wave_active_time += self.dt

            max_err = 0.0
            z_summary = []
            for ns in self.drone_namespaces:
                if not self.drone_armed.get(ns, True):
                    continue
                slot_idx = self.slot_assignment[ns]
                phase_offset = float(slot_idx) * self.delta_phi
                wave_arg = self.wave_phase - phase_offset

                sin_wave = math.sin(wave_arg)
                cos_wave = math.cos(wave_arg)

                x_i, y_i = self._line_slot_xy(slot_idx)
                z_i = self.z_base + alpha * self.amplitude * sin_wave
                vz_i = (
                    dalpha_dt * self.amplitude * sin_wave
                    + alpha * self.amplitude * eff_omega_wave * cos_wave
                )

                self._publish_setpoint(ns, (x_i, y_i, z_i), (0.0, 0.0, vz_i), stamp_msg)
                z_summary.append(f'{z_i:.2f}')

                mx, my, mz, _ = self.odom_cache[ns]
                err = math.sqrt((x_i - mx) ** 2 + (y_i - my) ** 2 + (z_i - mz) ** 2)
                if err > max_err:
                    max_err = err

            min_sep, _ = self._compute_min_pairwise_separation()
            self.get_logger().info(
                f'[Line Wave ({self.line_axis})] t={self.wave_active_time:.1f}s | '
                f'Z=[{", ".join(z_summary)}]m | MaxErr={max_err:.3f}m | MinSep={min_sep:.2f}m',
                throttle_duration_sec=1.5,
            )

            if (
                self.landing_requested
                and self.ramp_down_start_time is not None
                and (self.wave_active_time - self.ramp_down_start_time) >= self.wave_ramp_duration
            ):
                for ns in self.drone_namespaces:
                    self.land_start_poses[ns] = self.last_commanded_poses[ns]
                self._transition_to(SwarmState.LAND, now_sec)

        # STATE 4: LAND (Smooth quintic descent to ground level)
        elif self.state == SwarmState.LAND:
            tau = elapsed / self.land_duration if self.land_duration > 0.0 else 1.0
            s, ds_dt = self._quintic_scaling(tau, self.land_duration)
            ground_z = 0.05

            for ns in self.drone_namespaces:
                x0, y0, z0 = self.land_start_poses[ns]
                dz = ground_z - z0
                pos = (x0, y0, z0 + s * dz)
                vel = (0.0, 0.0, ds_dt * dz)
                self._publish_setpoint(ns, pos, vel, stamp_msg)

            if elapsed >= self.land_duration:
                for ns in self.drone_namespaces:
                    x0, y0, _ = self.land_start_poses[ns]
                    self._publish_setpoint(ns, (x0, y0, ground_z), (0.0, 0.0, 0.0), stamp_msg)
                self._transition_to(SwarmState.COMPLETED, now_sec)
                self.get_logger().info('Swarm landing complete.')

    def stop_all_vehicles(self) -> None:
        """Broadcast multiple zero-velocity Twist bursts for clean motor stop."""
        zero_twist = Twist()
        for _ in range(5):
            for pub in self.vel_pubs.values():
                pub.publish(zero_twist)
            time.sleep(0.02)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CircularStructureGenerator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok():
            node.get_logger().info('Shutting down SwarmTrajectoryGenerator...')
    finally:
        if rclpy.ok():
            node.stop_all_vehicles()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
