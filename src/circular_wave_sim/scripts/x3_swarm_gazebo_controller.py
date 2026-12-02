#!/usr/bin/env python3
"""Closed-Loop Gazebo Swarm Drift-Compensating & True-Kill Controller.

Integrates key control and fault-isolation features across the multi-UAV stack:
  - 3D Closed-Loop PID position tracking + analytical feedforward velocity
  - Yaw-compensated world-to-body velocity transformation
  - Pairwise Artificial Potential Field (APF) repulsion among active drones
  - Self-healing eviction & KILL_DRONE handling (/swarm/state & /swarm/command):
      * Immediately clears cached target_pose & ff_twist upon eviction/kill
      * Cuts Gazebo MulticopterVelocityControl rotors (/enable = False) when bridged,
        OR executes controlled rapid floor descent (vz = -1.5 m/s until z < 0.15 m)
        when driven purely by velocity Twist topics (eliminating mid-air hover lock!)
  - GCS Remote E-Stop (/swarm/emergency_stop), global/per-drone arming, and /swarm/reset
"""

from functools import partial
import json
import math
import subprocess
import threading
import time
from typing import Any, Dict, List, Optional, Set, Tuple

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String


def normalize_angle(angle: float) -> float:
    """Wrap angle into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (rad) from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class SwarmGazeboController(Node):
    """Per-drone 3D PID + feedforward + APF repulsion + true-kill controller."""

    def __init__(self) -> None:
        super().__init__('x3_swarm_gazebo_controller')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('kp_xy', 1.8)
        self.declare_parameter('ki_xy', 0.06)
        self.declare_parameter('kd_xy', 0.28)
        self.declare_parameter('kp_z', 2.0)
        self.declare_parameter('ki_z', 0.10)
        self.declare_parameter('kd_z', 0.28)
        self.declare_parameter('kp_yaw', 1.5)
        self.declare_parameter('repulsion_radius', 0.55)
        self.declare_parameter('repulsion_gain', 0.45)
        self.declare_parameter('max_vel_xy', 1.5)
        self.declare_parameter('max_vel_z', 1.2)
        self.declare_parameter('land_max_down_vel', 0.45)
        self.declare_parameter('touchdown_z_thresh', 0.12)
        self.declare_parameter('touchdown_vz_thresh', 0.08)
        self.declare_parameter('touchdown_persist_sec', 0.25)
        self.declare_parameter('command_timeout_sec', 0.5)
        self.declare_parameter('world_name', 'swarm_four')

        self.num_drones: int = int(self.get_parameter('num_drones').value)
        drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(
            self.get_parameter('localization_source').value
        ).lower()
        self.rate_hz: float = float(self.get_parameter('control_rate_hz').value)
        self.dt: float = 1.0 / self.rate_hz

        self.kp = np.array([
            float(self.get_parameter('kp_xy').value),
            float(self.get_parameter('kp_xy').value),
            float(self.get_parameter('kp_z').value),
        ])
        self.ki = np.array([
            float(self.get_parameter('ki_xy').value),
            float(self.get_parameter('ki_xy').value),
            float(self.get_parameter('ki_z').value),
        ])
        self.kd = np.array([
            float(self.get_parameter('kd_xy').value),
            float(self.get_parameter('kd_xy').value),
            float(self.get_parameter('kd_z').value),
        ])
        self.kp_yaw: float = float(self.get_parameter('kp_yaw').value)
        self.repulsion_radius: float = float(
            self.get_parameter('repulsion_radius').value
        )
        self.repulsion_gain: float = float(
            self.get_parameter('repulsion_gain').value
        )
        self.max_vel_xy: float = float(self.get_parameter('max_vel_xy').value)
        self.max_vel_z: float = float(self.get_parameter('max_vel_z').value)
        self.land_max_down_vel: float = max(
            0.10, float(self.get_parameter('land_max_down_vel').value)
        )
        self.touchdown_z_thresh: float = max(
            0.02, float(self.get_parameter('touchdown_z_thresh').value)
        )
        self.touchdown_vz_thresh: float = max(
            0.02, float(self.get_parameter('touchdown_vz_thresh').value)
        )
        self.touchdown_persist_sec: float = max(
            0.05, float(self.get_parameter('touchdown_persist_sec').value)
        )
        self.cmd_timeout: float = float(
            self.get_parameter('command_timeout_sec').value
        )
        self.world_name: str = str(self.get_parameter('world_name').value)

        self.namespaces: List[str] = [
            f'{drone_prefix}{i + 1}' for i in range(self.num_drones)
        ]

        self.odom_state: Dict[str, Dict[str, Any]] = {}
        self.gt_xy: Dict[str, Tuple[float, float]] = {}
        self.target_pose: Dict[str, Dict[str, Any]] = {}
        self.ff_twist: Dict[str, Dict[str, Any]] = {}
        self.integrals: Dict[str, np.ndarray] = {
            ns: np.zeros(3) for ns in self.namespaces
        }
        self.prev_pos_err: Dict[str, Optional[np.ndarray]] = {
            ns: None for ns in self.namespaces
        }
        self.drone_enabled: Dict[str, bool] = {ns: True for ns in self.namespaces}
        self.evicted_drones: Set[str] = set()
        self.descending_killed: Set[str] = set()
        self.estop_latched: bool = False
        self.has_swarm_state: bool = False
        self.swarm_fsm_state: str = 'WAITING_ODOM'
        self.landing_active: bool = False
        self.landing_drone: Optional[str] = None
        self.landed_drones: Set[str] = set()
        self.swarm_landed_drones: Set[str] = set()
        self.touchdown_accum_sec: Dict[str, float] = {
            ns: 0.0 for ns in self.namespaces
        }
        self.last_sim_time: Dict[str, float] = {}
        self.idle_until_wall: float = 0.0

        self.create_subscription(String, '/swarm/state', self._swarm_state_cb, 10)
        self.create_subscription(
            String, '/swarm/command', self._swarm_command_cb, 10
        )
        self.create_subscription(Empty, '/swarm/land', self._land_notify_cb, 10)
        self.create_subscription(Empty, '/swarm/reset', self._reset_cb, 10)
        self.create_subscription(Empty, '/swarm/start_wave', self._rearm_all_cb, 10)
        self.create_subscription(Empty, '/swarm/takeoff', self._rearm_all_cb, 10)
        self.create_subscription(
            Empty, '/swarm/emergency_stop', self._estop_cb, 10
        )
        self.create_subscription(Bool, '/swarm/arm', self._global_arm_cb, 10)

        self.gz_pubs: Dict[str, Any] = {}
        self.gz_enable_pubs: Dict[str, Any] = {}
        self.arm_state_pubs: Dict[str, Any] = {}
        self.d_armed_pubs: Dict[str, Any] = {}

        for idx, ns in enumerate(self.namespaces):
            drone_id = idx + 1
            if self.localization_source == 'vision':
                odom_topic = f'/{ns}/vision/odom'
            elif self.localization_source in ('pluto', 'hardware'):
                odom_topic = f'/d{drone_id}_odom'
            else:
                odom_topic = f'/{ns}/odometry'

            self.create_subscription(
                Odometry,
                odom_topic,
                partial(self._odom_cb, ns=ns),
                10,
            )
            if odom_topic != f'/{ns}/odometry':
                self.create_subscription(
                    Odometry,
                    f'/{ns}/odometry',
                    partial(self._gt_xy_cb, ns=ns),
                    10,
                )
            self.create_subscription(
                PoseStamped,
                f'/{ns}/target_pose',
                partial(self._target_pose_cb, ns=ns),
                10,
            )
            self.create_subscription(
                Twist,
                f'/{ns}/cmd_vel',
                partial(self._cmd_vel_cb, ns=ns),
                10,
            )
            self.create_subscription(
                Bool,
                f'/{ns}/arm',
                partial(self._drone_arm_cb, ns=ns),
                10,
            )
            self.create_subscription(
                Bool,
                f'/d{drone_id}_arm',
                partial(self._drone_arm_cb, ns=ns),
                10,
            )
            self.gz_pubs[ns] = self.create_publisher(
                Twist,
                f'/{ns}/gazebo/command/twist',
                10,
            )
            self.gz_enable_pubs[ns] = self.create_publisher(
                Bool,
                f'/{ns}/enable',
                10,
            )
            self.arm_state_pubs[ns] = self.create_publisher(
                Bool,
                f'/{ns}/arm',
                10,
            )
            self.d_armed_pubs[ns] = self.create_publisher(
                Bool,
                f'/d{drone_id}_armed',
                10,
            )

        self.timer = self.create_timer(self.dt, self._control_step)
        self.get_logger().info(
            f'SwarmGazeboController active for {self.namespaces} '
            f'(source={self.localization_source}, rate={self.rate_hz:.1f}Hz).'
        )

    def _set_drone_motor_enabled(
        self, ns: str, enabled: bool, publish_arm_topic: bool = False
    ) -> None:
        prev = self.drone_enabled.get(ns, True)
        self.drone_enabled[ns] = bool(enabled)
        enable_msg = Bool(data=bool(enabled))
        self.gz_enable_pubs[ns].publish(enable_msg)
        if not enabled:
            self.target_pose.pop(ns, None)
            self.ff_twist.pop(ns, None)
            self.integrals[ns] = np.zeros(3)
            self.prev_pos_err[ns] = None
        if prev != bool(enabled) or publish_arm_topic:
            self.d_armed_pubs[ns].publish(enable_msg)
        if publish_arm_topic and prev != bool(enabled):
            self.arm_state_pubs[ns].publish(enable_msg)

    def _kill_or_drop_drone(self, ns: str, reason: str) -> None:
        """Execute true Gazebo kill/drop so evicted drone leaves the flight plane."""
        if ns not in self.namespaces:
            return
        already_evicted = ns in self.evicted_drones
        self.evicted_drones.add(ns)
        self.target_pose.pop(ns, None)
        self.ff_twist.pop(ns, None)
        self.integrals[ns] = np.zeros(3)
        self.prev_pos_err[ns] = None

        has_enable_bridge = self.gz_enable_pubs[ns].get_subscription_count() > 0
        if has_enable_bridge:
            self.descending_killed.discard(ns)
            self._set_drone_motor_enabled(ns, False, publish_arm_topic=True)
            if not already_evicted:
                self.get_logger().warn(
                    f'[Gazebo Eviction] Cut rotors (/enable=False) on {ns} ({reason}).'
                )
        else:
            # Pure MulticopterVelocityControl fallback without /enable bridge:
            # command rapid vertical descent until z < 0.15 m, then zero twist.
            self.descending_killed.add(ns)
            self.arm_state_pubs[ns].publish(Bool(data=False))
            if not already_evicted:
                self.get_logger().warn(
                    f'[Gazebo Eviction] Commanding rapid floor drop (vz=-1.5m/s) on {ns} ({reason}).'
                )

    def _clear_landed_latch(self, reenable_motors: bool = True) -> None:
        """Clear LANDED touchdown latches on restart, arm, or new takeoff."""
        self.landing_active = False
        for ns in self.namespaces:
            self.touchdown_accum_sec[ns] = 0.0
        if self.landed_drones:
            previously_landed = list(self.landed_drones)
            self.landed_drones.clear()
            if reenable_motors:
                for ns in previously_landed:
                    if ns not in self.evicted_drones:
                        self._set_drone_motor_enabled(
                            ns, True, publish_arm_topic=False
                        )

    def _land_notify_cb(self, _msg: Empty) -> None:
        """Mark controlled landing active; trajectory generator retains sole setpoint authority."""
        if not self.landing_active:
            for ns in self.namespaces:
                self.integrals[ns][2] = min(0.0, float(self.integrals[ns][2]))
        self.landing_active = True

    def _swarm_state_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        self.has_swarm_state = True
        prev_fsm = self.swarm_fsm_state
        if not raw.startswith('{'):
            fsm_upper = raw.upper()
            self.swarm_fsm_state = fsm_upper
            if fsm_upper == 'LAND':
                self.landing_active = True
            elif fsm_upper in ('WAITING_ODOM', 'READY_TO_START'):
                self.landing_active = False
                self.landing_drone = None
                self.swarm_landed_drones.clear()
                self._clear_landed_latch(reenable_motors=False)
            elif fsm_upper == 'TAKEOFF':
                self._clear_landed_latch(reenable_motors=True)
            else:
                self.landing_active = False
            return
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return

        fsm_str = str(payload.get('fsm_state', '')).strip().upper()
        if payload.get('estop_active') is True:
            if not self.estop_latched:
                self._estop_cb(Empty())
            return

        raw_landing_drone = payload.get('landing_drone')
        self.landing_drone = (
            str(raw_landing_drone).strip()
            if isinstance(raw_landing_drone, str) and raw_landing_drone.strip()
            else None
        )
        raw_landed = payload.get('landed_drones', [])
        if isinstance(raw_landed, list):
            self.swarm_landed_drones = {
                str(x).strip() for x in raw_landed if str(x).strip()
            }
            for ld in self.swarm_landed_drones:
                if ld not in self.landed_drones and ld in self.namespaces:
                    self.landed_drones.add(ld)
                    self._set_drone_motor_enabled(ld, False, publish_arm_topic=False)

        if fsm_str:
            self.swarm_fsm_state = fsm_str
            if fsm_str == 'LAND':
                if not self.landing_active:
                    for ns in self.namespaces:
                        self.integrals[ns][2] = min(
                            0.0, float(self.integrals[ns][2])
                        )
                self.landing_active = True
            elif fsm_str in ('WAITING_ODOM', 'READY_TO_START'):
                self.landing_active = False
                self.landing_drone = None
                self.swarm_landed_drones.clear()
                if fsm_str == 'WAITING_ODOM' and payload.get('estop_active') is False:
                    self.estop_latched = False
                if not self.estop_latched:
                    self._clear_landed_latch(reenable_motors=False)
            elif fsm_str in ('TAKEOFF', 'ALIGN_CIRCLE', 'ALIGN_LINE', 'CIRCULAR_WAVE', 'LINE_WAVE', 'DEGRADED_HOVER'):
                self.landing_active = False
                if not self.estop_latched:
                    if fsm_str == 'TAKEOFF':
                        self._clear_landed_latch(reenable_motors=True)
                    else:
                        for ns in list(self.landed_drones):
                            if ns not in self.swarm_landed_drones and ns not in self.evicted_drones:
                                self.landed_drones.discard(ns)
                                self.touchdown_accum_sec[ns] = 0.0
                                self._set_drone_motor_enabled(ns, True, publish_arm_topic=False)
                    if prev_fsm in ('WAITING_ODOM', 'READY_TO_START') or fsm_str == 'TAKEOFF':
                        for ns in self.namespaces:
                            if ns not in self.evicted_drones and ns not in self.landed_drones and ns not in self.swarm_landed_drones:
                                self._set_drone_motor_enabled(ns, True, publish_arm_topic=False)

        evicted_list = payload.get('evicted_drones', [])
        if isinstance(evicted_list, list):
            if (
                len(evicted_list) == 0
                and self.evicted_drones
                and payload.get('fsm_state') == 'WAITING_ODOM'
            ):
                self.evicted_drones.clear()
                self.descending_killed.clear()
            for entry in evicted_list:
                if isinstance(entry, dict):
                    did = str(entry.get('drone_id', '')).strip()
                    reason = str(entry.get('reason', 'evicted'))
                    if did and did not in self.evicted_drones:
                        self._kill_or_drop_drone(did, reason)

    def _swarm_command_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return

        action = str(payload.get('action', '')).strip().upper()
        if action == 'KILL_DRONE':
            did = str(payload.get('drone_id', '')).strip()
            reason = str(payload.get('reason', 'manual_kill'))
            if did:
                self._kill_or_drop_drone(did, reason)
        elif action == 'LAND_DRONE':
            did = str(payload.get('drone_id', '')).strip()
            if did and not self.estop_latched:
                self.landing_drone = did
                if did in self.integrals:
                    self.integrals[did][2] = min(0.0, float(self.integrals[did][2]))
        elif action == 'LAND_ALL':
            if not self.estop_latched:
                self.landing_active = True
        elif action == 'ESTOP':
            self._estop_cb(Empty())
        elif action == 'RESET_SESSION':
            self._reset_cb(Empty())

    def _drone_arm_cb(self, msg: Bool, ns: str) -> None:
        desired = bool(msg.data)
        if not desired:
            self._kill_or_drop_drone(ns, 'arm_false')
            return
        if self.estop_latched:
            return
        if (
            self.drone_enabled.get(ns, True) == desired
            and ns not in self.evicted_drones
            and ns not in self.landed_drones
        ):
            return
        self.evicted_drones.discard(ns)
        self.descending_killed.discard(ns)
        self.landed_drones.discard(ns)
        self.touchdown_accum_sec[ns] = 0.0
        self._set_drone_motor_enabled(ns, True, publish_arm_topic=False)
        self.get_logger().warn(f'[Gazebo Rotor Control] {ns} ARMED (motors enabled)')

    def _gt_xy_cb(self, msg: Odometry, ns: str) -> None:
        p = msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.gt_xy[ns] = (float(p.x), float(p.y))

    def _upright_drones_in_gazebo(self) -> None:
        world = self.world_name

        def _worker() -> None:
            subprocess.run(
                [
                    'gz',
                    'service',
                    '-s',
                    f'/world/{world}/control',
                    '--reqtype',
                    'gz.msgs.WorldControl',
                    '--reptype',
                    'gz.msgs.Boolean',
                    '--timeout',
                    '1500',
                    '--req',
                    'reset: {all: true}, pause: false',
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )

        threading.Thread(target=_worker, daemon=True).start()

    def _global_arm_cb(self, msg: Bool) -> None:
        desired = bool(msg.data)
        was_any_disarmed = (
            any(not v for v in self.drone_enabled.values())
            or bool(self.evicted_drones)
            or self.estop_latched
        )
        if desired:
            self.estop_latched = False
            self.evicted_drones.clear()
            self.descending_killed.clear()
            self._clear_landed_latch(reenable_motors=False)
            if was_any_disarmed:
                self._upright_drones_in_gazebo()
                self.idle_until_wall = time.monotonic() + 0.45
        else:
            self.landing_active = False
            self.landed_drones.clear()
        for ns in self.namespaces:
            self._set_drone_motor_enabled(ns, desired, publish_arm_topic=True)
        self.get_logger().warn(
            f'[Gazebo Global Arm] All drones {"ARMED" if desired else "DISARMED (rotors cut)"}'
        )

    def _rearm_all_cb(self, _msg: Empty) -> None:
        if self.estop_latched:
            return
        was_any_disarmed = (
            any(not v for v in self.drone_enabled.values())
            or bool(self.evicted_drones)
        )
        self.evicted_drones.clear()
        self.descending_killed.clear()
        self._clear_landed_latch(reenable_motors=False)
        if was_any_disarmed:
            self._upright_drones_in_gazebo()
            self.idle_until_wall = time.monotonic() + 0.45
        for ns in self.namespaces:
            if not self.drone_enabled.get(ns, True):
                self._set_drone_motor_enabled(ns, True, publish_arm_topic=True)

    def _estop_cb(self, _msg: Empty) -> None:
        self.estop_latched = True
        self.landing_active = False
        self.landed_drones.clear()
        self.target_pose.clear()
        self.ff_twist.clear()
        for ns in self.namespaces:
            self.integrals[ns] = np.zeros(3)
            self.prev_pos_err[ns] = None
            if self.gz_enable_pubs[ns].get_subscription_count() > 0:
                self.descending_killed.discard(ns)
                for _ in range(3):
                    self._set_drone_motor_enabled(ns, False, publish_arm_topic=True)
            else:
                self.descending_killed.add(ns)
                self.arm_state_pubs[ns].publish(Bool(data=False))
        self.get_logger().error(
            '[REMOTE E-STOP] Latched fleet-wide E-Stop across all Gazebo drones!'
        )

    def _reset_cb(self, _msg: Empty) -> None:
        was_any_disarmed = (
            any(not v for v in self.drone_enabled.values())
            or bool(self.evicted_drones)
            or self.estop_latched
        )
        self.estop_latched = False
        self.evicted_drones.clear()
        self.descending_killed.clear()
        self._clear_landed_latch(reenable_motors=False)
        if was_any_disarmed:
            self._upright_drones_in_gazebo()
        self.odom_state.clear()
        self.target_pose.clear()
        self.ff_twist.clear()
        self.integrals = {ns: np.zeros(3) for ns in self.namespaces}
        self.prev_pos_err = {ns: None for ns in self.namespaces}
        self.last_sim_time.clear()
        self.idle_until_wall = time.monotonic() + 0.55

        zero = Twist()
        for ns in self.namespaces:
            self._set_drone_motor_enabled(ns, True, publish_arm_topic=True)
            self.gz_pubs[ns].publish(zero)

    def _odom_cb(self, msg: Odometry, ns: str) -> None:
        if time.monotonic() < self.idle_until_wall:
            return
        t_sim = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        prev_t = self.last_sim_time.get(ns)
        if prev_t is not None and t_sim > 0.0 and t_sim < prev_t - 0.5:
            self._reset_cb(Empty())
            return
        if t_sim > 0.0:
            self.last_sim_time[ns] = t_sim

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(val) for val in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return
        q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        if q_norm < 1e-6:
            return
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        now_mono = time.monotonic()
        lin_vz = float(msg.twist.twist.linear.z)
        prev_entry = self.odom_state.get(ns)
        if math.isfinite(lin_vz) and abs(lin_vz) > 1e-5:
            vz_est = lin_vz
        elif prev_entry is not None:
            dt_o = now_mono - float(prev_entry['time'])
            if dt_o > 1e-4:
                raw_vz = (float(p.z) - float(prev_entry['pos'][2])) / dt_o
                vz_est = 0.5 * float(prev_entry.get('vz', 0.0)) + 0.5 * max(
                    -5.0, min(5.0, raw_vz)
                )
            else:
                vz_est = float(prev_entry.get('vz', 0.0))
        else:
            vz_est = 0.0

        self.odom_state[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=float),
            'vz': vz_est,
            'yaw': yaw,
            'time': now_mono,
        }

    def _target_pose_cb(self, msg: PoseStamped, ns: str) -> None:
        if (
            self.estop_latched
            or time.monotonic() < self.idle_until_wall
            or ns in self.evicted_drones
        ):
            return
        p = msg.pose.position
        q = msg.pose.orientation
        if not all(math.isfinite(val) for val in (p.x, p.y, p.z)):
            return
        if (
            ns in self.landed_drones
            and float(p.z) > 0.20
            and self.swarm_fsm_state not in ('LAND', 'COMPLETED')
        ):
            self.landed_drones.discard(ns)
            self.touchdown_accum_sec[ns] = 0.0
            self.landing_active = False
            self._set_drone_motor_enabled(ns, True, publish_arm_topic=False)
        q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w) if q_norm > 1e-6 else 0.0
        self.target_pose[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=float),
            'yaw': yaw,
            'time': time.monotonic(),
        }

    def _cmd_vel_cb(self, msg: Twist, ns: str) -> None:
        if (
            self.estop_latched
            or time.monotonic() < self.idle_until_wall
            or ns in self.evicted_drones
        ):
            return
        self.ff_twist[ns] = {
            'lin': np.array(
                [msg.linear.x, msg.linear.y, msg.linear.z], dtype=float
            ),
            'ang_z': float(msg.angular.z),
            'time': time.monotonic(),
        }

    def _compute_apf_repulsion(self, ns: str, now: float) -> np.ndarray:
        """Compute smooth 3D APF repulsion across healthy active airborne drones only."""
        rep = np.zeros(3, dtype=float)
        pi = self.odom_state[ns]['pos']
        for other in self.namespaces:
            if (
                other == ns
                or other in self.evicted_drones
                or other in self.landed_drones
                or not self.drone_enabled.get(other, True)
                or other not in self.odom_state
            ):
                continue
            if (now - self.odom_state[other]['time']) > self.cmd_timeout:
                continue
            diff = pi - self.odom_state[other]['pos']
            dist = float(np.linalg.norm(diff))
            if 1e-4 < dist < self.repulsion_radius:
                gain = self.repulsion_gain * (self.repulsion_radius - dist) / dist
                rep += gain * diff
        if (
            self.landing_active
            or self.swarm_fsm_state in ('LAND', 'COMPLETED')
            or (self.swarm_fsm_state == 'SINGLE_LAND_HOLD' and ns == self.landing_drone)
        ):
            rep[2] = 0.0
        return rep

    def _control_step(self) -> None:
        now = time.monotonic()
        if now < self.idle_until_wall:
            zero = Twist()
            for pub in self.gz_pubs.values():
                pub.publish(zero)
            return

        if (
            self.has_swarm_state
            and not self.estop_latched
            and self.swarm_fsm_state in ('WAITING_ODOM', 'READY_TO_START')
        ):
            zero = Twist()
            for ns in self.namespaces:
                self.drone_enabled[ns] = False
                self.integrals[ns] = np.zeros(3)
                self.prev_pos_err[ns] = None
                self.gz_pubs[ns].publish(zero)
                self.gz_enable_pubs[ns].publish(Bool(data=False))
                self.d_armed_pubs[ns].publish(Bool(data=False))
            return

        for ns in self.namespaces:
            if ns in self.descending_killed:
                # Velocity-only fallback when /enable is unbridged: drop to z < 0.15 m
                if self.gz_enable_pubs[ns].get_subscription_count() > 0:
                    self.descending_killed.discard(ns)
                    self._set_drone_motor_enabled(ns, False, publish_arm_topic=True)
                    continue
                odom_entry = self.odom_state.get(ns)
                z_cur = (
                    float(odom_entry['pos'][2])
                    if odom_entry is not None
                    else 0.0
                )
                if z_cur >= 0.15:
                    drop_twist = Twist()
                    drop_twist.linear.x = 0.0
                    drop_twist.linear.y = 0.0
                    drop_twist.linear.z = -1.5
                    self.gz_pubs[ns].publish(drop_twist)
                else:
                    self.gz_pubs[ns].publish(Twist())
                    self.descending_killed.discard(ns)
                    self.drone_enabled[ns] = False
                    self.d_armed_pubs[ns].publish(Bool(data=False))
                continue

            if ns in self.landed_drones or ns in self.swarm_landed_drones:
                # Latched LANDED state: zero PID integrators and keep motors cleanly disabled
                self.integrals[ns] = np.zeros(3)
                self.prev_pos_err[ns] = None
                if self.gz_enable_pubs[ns].get_subscription_count() > 0:
                    self.gz_enable_pubs[ns].publish(Bool(data=False))
                else:
                    self.gz_pubs[ns].publish(Twist())
                continue

            if ns in self.evicted_drones or not self.drone_enabled.get(ns, True):
                # Keep MulticopterVelocityControl disabled; do NOT publish Twist
                self.gz_enable_pubs[ns].publish(Bool(data=False))
                continue

            has_pose_cmd = (
                ns in self.target_pose
                and (now - self.target_pose[ns]['time']) <= self.cmd_timeout
            )
            has_vel_cmd = (
                ns in self.ff_twist
                and (now - self.ff_twist[ns]['time']) <= self.cmd_timeout
            )

            if not has_pose_cmd and not has_vel_cmd:
                continue

            if not has_pose_cmd and has_vel_cmd:
                ff = self.ff_twist[ns]
                out = Twist()
                out.linear.x = float(
                    np.clip(ff['lin'][0], -self.max_vel_xy, self.max_vel_xy)
                )
                out.linear.y = float(
                    np.clip(ff['lin'][1], -self.max_vel_xy, self.max_vel_xy)
                )
                out.linear.z = float(
                    np.clip(ff['lin'][2], -self.max_vel_z, self.max_vel_z)
                )
                out.angular.z = float(ff['ang_z'])
                self.gz_pubs[ns].publish(out)
                continue

            if (
                ns not in self.odom_state
                or (now - self.odom_state[ns]['time']) > self.cmd_timeout
            ):
                self.gz_pubs[ns].publish(Twist())
                continue

            odom = self.odom_state[ns]
            target = self.target_pose[ns]
            v_ff = self.ff_twist[ns]['lin'] if has_vel_cmd else np.zeros(3)

            is_landing_phase = (
                self.landing_active
                or self.swarm_fsm_state in ('LAND', 'COMPLETED')
                or (self.swarm_fsm_state == 'SINGLE_LAND_HOLD' and ns == self.landing_drone)
            )
            if is_landing_phase:
                z_meas = float(odom['pos'][2])
                vz_meas = float(odom.get('vz', 0.0))
                z_targ = float(target['pos'][2])
                if (
                    z_targ <= self.touchdown_z_thresh
                    and z_meas <= self.touchdown_z_thresh
                    and abs(vz_meas) < self.touchdown_vz_thresh
                ):
                    self.touchdown_accum_sec[ns] = (
                        self.touchdown_accum_sec.get(ns, 0.0) + self.dt
                    )
                else:
                    self.touchdown_accum_sec[ns] = 0.0

                traj_completed_on_floor = (
                    self.swarm_fsm_state == 'COMPLETED'
                    and z_targ <= self.touchdown_z_thresh
                    and z_meas <= self.touchdown_z_thresh
                    and abs(vz_meas) < 0.12
                )
                if (
                    self.touchdown_accum_sec[ns]
                    >= self.touchdown_persist_sec - 1e-9
                    or traj_completed_on_floor
                ):
                    self.landed_drones.add(ns)
                    self.integrals[ns] = np.zeros(3)
                    self.prev_pos_err[ns] = None
                    self.drone_enabled[ns] = False
                    self.gz_pubs[ns].publish(Twist())
                    if self.gz_enable_pubs[ns].get_subscription_count() > 0:
                        self.gz_enable_pubs[ns].publish(Bool(data=False))
                    self.d_armed_pubs[ns].publish(Bool(data=False))
                    self.get_logger().info(
                        f'[Touchdown Latch] {ns} LANDED cleanly at z={z_meas:.3f}m '
                        f'(vz={vz_meas:.3f}m/s); integrators zeroed & motor thrust disabled.'
                    )
                    continue

            pos_err = target['pos'] - odom['pos']
            if self.prev_pos_err[ns] is not None:
                d_err = (pos_err - self.prev_pos_err[ns]) / self.dt
            else:
                d_err = np.zeros(3)
            self.prev_pos_err[ns] = pos_err.copy()

            self.integrals[ns] = np.clip(
                self.integrals[ns] + pos_err * self.dt,
                -0.25,
                0.25,
            )
            if is_landing_phase:
                # Never accumulate positive upward Z-integral or command upward climb during LAND
                self.integrals[ns][2] = min(0.0, float(self.integrals[ns][2]))

            v_rep = self._compute_apf_repulsion(ns, now)
            v_world = (
                v_ff
                + self.kp * pos_err
                + self.ki * self.integrals[ns]
                + self.kd * d_err
                + v_rep
            )

            yaw = odom['yaw']
            cos_y = math.cos(yaw)
            sin_y = math.sin(yaw)
            vx_body = cos_y * v_world[0] + sin_y * v_world[1]
            vy_body = -sin_y * v_world[0] + cos_y * v_world[1]
            vz_body = v_world[2]

            horiz_speed = math.hypot(vx_body, vy_body)
            if horiz_speed > self.max_vel_xy:
                scale = self.max_vel_xy / horiz_speed
                vx_body *= scale
                vy_body *= scale

            if is_landing_phase:
                vz_body = float(
                    np.clip(vz_body, -self.land_max_down_vel, 0.0)
                )
            else:
                vz_body = float(
                    np.clip(vz_body, -self.max_vel_z, self.max_vel_z)
                )

            yaw_err = normalize_angle(target['yaw'] - yaw)
            wz = float(np.clip(self.kp_yaw * yaw_err, -0.8, 0.8))

            out = Twist()
            out.linear.x = float(vx_body)
            out.linear.y = float(vy_body)
            out.linear.z = float(vz_body)
            out.angular.z = wz
            self.gz_pubs[ns].publish(out)
            self.d_armed_pubs[ns].publish(Bool(data=True))

    def stop_all(self) -> None:
        zero = Twist()
        for _ in range(5):
            for ns, pub in self.gz_pubs.items():
                if ns not in self.evicted_drones and self.drone_enabled.get(ns, True):
                    pub.publish(zero)
            time.sleep(0.02)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = SwarmGazeboController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
