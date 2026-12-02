#!/usr/bin/env python3
"""
Cascaded Position-Velocity Thrust-Vectoring & MagisV2 RC Controller.

Implements a 50 Hz offboard outer-loop controller tailored for 56-59 g nano-quadrotors
running MagisV2 ANGLE-mode firmware (and feeds downstream PX4 attitude bridges),
fully aligned with pluto_trajectory_controller and plutodrone/PlutoNode:
  1. Backward finite-difference + exponential IIR velocity estimator (alpha = 0.20)
  2. Stage 1 Outer Position PI + trajectory velocity feedforward + APF repulsion
  3. Stage 2 Inner Velocity PID + trajectory acceleration feedforward -> global a_cmd
  4. Exact nonlinear 3D Thrust-Vectoring Inversion (World ENU -> Yaw Level C -> Body FLU)
  5. Exact MagisV2 ANGLE-mode RC scaling (5.0 us/deg, +-20 deg -> [1400..1600] us,
     AUX4 arm=1500 / disarm=1200, is_auto_pilot_on=False)

Published Topics per Drone (<ns> in X3_1 .. X3_N, k = 1 .. N):
  - /<ns>/attitude_thrust_sp (geometry_msgs/msg/Vector3Stamped: x=roll_rad, y=pitch_rad, z=thrust_N)
  - /<ns>/magis_rc           (std_msgs/msg/Int32MultiArray: [roll, pitch, throttle, yaw, aux1..aux4])
  - /d<k>_armed              (std_msgs/msg/Bool)
  - /d<k>_drone_command      (custom_msgs/msg/PlutoMsg, auto-enabled per drone if custom_msgs is built)
"""

from functools import partial
import json
import math
import time
from typing import Dict, Optional, Set, Tuple

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, Int32MultiArray, String
from std_srvs.srv import SetBool

try:
    from custom_msgs.msg import PlutoMsg
except ImportError:
    PlutoMsg = None

try:
    from custom_msgs.msg import SensorMsg
except ImportError:
    SensorMsg = None


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract ENU planar yaw (rad) from quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(angle: float) -> float:
    """Wrap angle (rad) into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class CascadedDroneState:
    """Per-drone cascaded PI-PID integrators, filtered velocity, and feedforward history."""

    def __init__(self, dt: float, alpha: float) -> None:
        self.dt = dt
        self.alpha = alpha
        self.reset()

    def reset(self) -> None:
        self.int_pos = np.zeros(3, dtype=np.float64)
        self.int_vel = np.zeros(3, dtype=np.float64)
        self.prev_err_vel: Optional[np.ndarray] = None
        self.prev_pos_meas: Optional[np.ndarray] = None
        self.vel_filt = np.zeros(3, dtype=np.float64)
        self.prev_vel_ff: Optional[np.ndarray] = None
        self.loss_start: Optional[float] = None

    def estimate_velocity(self, pos_meas: np.ndarray) -> np.ndarray:
        """Compute low-pass filtered translational velocity from position measurements."""
        if self.prev_pos_meas is None:
            self.prev_pos_meas = pos_meas.copy()
            return np.zeros(3, dtype=np.float64)
        vel_raw = np.clip((pos_meas - self.prev_pos_meas) / self.dt, -3.0, 3.0)
        self.prev_pos_meas = pos_meas.copy()
        self.vel_filt = self.alpha * vel_raw + (1.0 - self.alpha) * self.vel_filt
        return self.vel_filt

    def estimate_ff_accel(self, vel_ff: np.ndarray) -> np.ndarray:
        """Differentiate smooth analytical velocity feedforward for curve-lag reduction."""
        if self.prev_vel_ff is None:
            self.prev_vel_ff = vel_ff.copy()
            return np.zeros(3, dtype=np.float64)
        acc_ff = np.clip((vel_ff - self.prev_vel_ff) / self.dt, -3.0, 3.0)
        self.prev_vel_ff = vel_ff.copy()
        return acc_ff


class PlutoCascadedRCController(Node):
    """50 Hz Cascaded Position-Velocity Thrust-Vectoring & MagisV2 RC ROS 2 Node."""

    GRAVITY = 9.81

    def __init__(self) -> None:
        super().__init__('pluto_cascaded_rc_controller')

        # Parameters aligned with pluto_trajectory_controller & MagisV2 ANGLE firmware
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')  # 'sim', 'vision', or 'pluto'
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('drone_mass_kg', 0.058)
        self.declare_parameter('vel_filter_alpha', 0.20)
        self.declare_parameter('auto_arm', True)

        self.declare_parameter('kp_pos', [2.0, 2.0, 3.2])
        self.declare_parameter('ki_pos', [0.08, 0.08, 0.15])
        self.declare_parameter('kp_vel', [3.2, 3.2, 4.5])
        self.declare_parameter('ki_vel', [0.30, 0.30, 0.60])
        self.declare_parameter('kd_vel', [0.02, 0.02, 0.04])

        # MagisV2 ANGLE mode: desiredAngle = 2 * rcCommand (deci-deg) => 5.0 us/deg, +-20 deg max
        self.declare_parameter('max_bank_angle_deg', 20.0)
        self.declare_parameter('rc_per_deg', 5.0)
        self.declare_parameter('rc_hover', 1500)
        self.declare_parameter('k_thrust_rc', 550.0)
        self.declare_parameter('kp_yaw_rc', 4.0)
        self.declare_parameter('rc_aux1', 1500)
        self.declare_parameter('rc_aux2', 1500)
        self.declare_parameter('rc_aux3', 1500)
        self.declare_parameter('rc_aux4_arm', 1500)
        self.declare_parameter('rc_aux4_disarm', 1200)

        self.declare_parameter('repulsion_radius', 0.55)
        self.declare_parameter('repulsion_gain', 0.45)
        self.declare_parameter('command_timeout_sec', 0.50)
        self.declare_parameter('fuse_onboard_yaw', False)
        self.declare_parameter('imu_yaw_blend', 0.30)
        self.declare_parameter('floor_z_threshold', -1.0)

        self.num_drones: int = int(self.get_parameter('num_drones').value)
        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(self.get_parameter('localization_source').value).lower()
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        self.dt: float = 1.0 / self.rate_hz
        self.mass: float = float(self.get_parameter('drone_mass_kg').value)
        alpha: float = float(self.get_parameter('vel_filter_alpha').value)
        auto_arm: bool = bool(self.get_parameter('auto_arm').value)

        self.kp_pos = np.array(self.get_parameter('kp_pos').value, dtype=np.float64)
        self.ki_pos = np.array(self.get_parameter('ki_pos').value, dtype=np.float64)
        self.kp_vel = np.array(self.get_parameter('kp_vel').value, dtype=np.float64)
        self.ki_vel = np.array(self.get_parameter('ki_vel').value, dtype=np.float64)
        self.kd_vel = np.array(self.get_parameter('kd_vel').value, dtype=np.float64)

        self.max_bank_deg: float = float(self.get_parameter('max_bank_angle_deg').value)
        self.max_bank_rad: float = math.radians(self.max_bank_deg)
        self.rc_per_deg: float = float(self.get_parameter('rc_per_deg').value)
        self.rc_hover: int = int(self.get_parameter('rc_hover').value)
        self.k_thrust_rc: float = float(self.get_parameter('k_thrust_rc').value)
        self.kp_yaw_rc: float = float(self.get_parameter('kp_yaw_rc').value)
        self.rc_aux1: int = int(self.get_parameter('rc_aux1').value)
        self.rc_aux2: int = int(self.get_parameter('rc_aux2').value)
        self.rc_aux3: int = int(self.get_parameter('rc_aux3').value)
        self.rc_aux4_arm: int = int(self.get_parameter('rc_aux4_arm').value)
        self.rc_aux4_disarm: int = int(self.get_parameter('rc_aux4_disarm').value)

        self.repulsion_radius: float = float(self.get_parameter('repulsion_radius').value)
        self.repulsion_gain: float = float(self.get_parameter('repulsion_gain').value)
        self.cmd_timeout: float = float(self.get_parameter('command_timeout_sec').value)
        self.fuse_onboard_yaw: bool = bool(self.get_parameter('fuse_onboard_yaw').value)
        self.imu_yaw_blend: float = float(self.get_parameter('imu_yaw_blend').value)
        raw_fz = float(self.get_parameter('floor_z_threshold').value)
        default_fz = 0.15 if self.localization_source in ('pluto', 'hardware') else 0.12
        self.floor_z_threshold: float = max(0.02, raw_fz if raw_fz > 0.0 else default_fz)

        self.namespaces = [f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)]
        self.controllers: Dict[str, CascadedDroneState] = {
            ns: CascadedDroneState(self.dt, alpha) for ns in self.namespaces
        }
        self.drone_armed: Dict[str, bool] = {ns: auto_arm for ns in self.namespaces}
        self.evicted_drones: Set[str] = set()
        self.estop_latched: bool = False
        self.landing_active: bool = False
        self.has_swarm_state: bool = False
        self.landing_drone: Optional[str] = None
        self.swarm_fsm_state: str = 'WAITING_ODOM'
        self.landed_drones: Set[str] = set()
        self.swarm_landed_drones: Set[str] = set()
        self.touchdown_accum: Dict[str, float] = {ns: 0.0 for ns in self.namespaces}

        self.odom_cache: Dict[str, dict] = {}
        self.target_cache: Dict[str, dict] = {}
        self.ff_vel_cache: Dict[str, dict] = {}
        self.imu_yaw_cache: Dict[str, float] = {}
        self.imu_yaw_zero: Dict[str, float] = {}
        self.last_sim_time: Dict[str, float] = {}
        self.idle_until_wall: float = 0.0

        self.att_pubs = {}
        self.rc_pubs = {}
        self.armed_pubs = {}
        self.pluto_hw_pubs = {}
        self.arm_srvs = {}

        for idx, ns in enumerate(self.namespaces):
            drone_id = idx + 1
            if self.localization_source == 'vision':
                odom_topic = f'/{ns}/vision/odom'
            elif self.localization_source in ('pluto', 'hardware'):
                odom_topic = f'/d{drone_id}_odom'
            else:
                odom_topic = f'/{ns}/odometry'

            self.create_subscription(
                Odometry, odom_topic, partial(self._odom_cb, ns=ns), 10
            )
            self.create_subscription(
                PoseStamped, f'/{ns}/target_pose', partial(self._target_cb, ns=ns), 10
            )
            self.create_subscription(
                Twist, f'/{ns}/cmd_vel', partial(self._ff_vel_cb, ns=ns), 10
            )
            # Also accept combined Odometry setpoints matching pluto_trajectory_controller
            self.create_subscription(
                Odometry,
                f'/d{drone_id}_trajectory_setpoint',
                partial(self._pluto_setpoint_cb, ns=ns),
                10,
            )
            # Per-drone arming via both /<ns>/arm and /d<id>_arm (topic + SetBool service)
            self.create_subscription(
                Bool, f'/{ns}/arm', partial(self._per_drone_arm_cb, ns=ns), 10
            )
            self.create_subscription(
                Bool, f'/d{drone_id}_arm', partial(self._per_drone_arm_cb, ns=ns), 10
            )
            self.arm_srvs[ns] = self.create_service(
                SetBool, f'/d{drone_id}_arm', partial(self._per_drone_arm_srv, ns=ns)
            )

            self.att_pubs[ns] = self.create_publisher(
                Vector3Stamped, f'/{ns}/attitude_thrust_sp', 10
            )
            self.rc_pubs[ns] = self.create_publisher(
                Int32MultiArray, f'/{ns}/magis_rc', 10
            )
            self.armed_pubs[ns] = self.create_publisher(
                Bool, f'/d{drone_id}_armed', 10
            )
            if PlutoMsg is not None:
                self.pluto_hw_pubs[ns] = self.create_publisher(
                    PlutoMsg, f'/d{drone_id}_drone_command', 10
                )
            if SensorMsg is not None:
                self.create_subscription(
                    SensorMsg,
                    f'/d{drone_id}_sensor_data',
                    partial(self._sensor_data_cb, ns=ns),
                    10,
                )

        self.create_subscription(Empty, '/swarm/reset', self._reset_cb, 10)
        self.create_subscription(Empty, '/swarm/land', self._land_cb, 10)
        self.create_subscription(Empty, '/swarm/start_wave', self._rearm_all_cb, 10)
        self.create_subscription(Empty, '/swarm/takeoff', self._rearm_all_cb, 10)
        self.create_subscription(Bool, '/swarm/arm', self._global_arm_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self._estop_cb, 10)
        self.create_subscription(String, '/swarm/command', self._swarm_cmd_cb, 10)
        self.create_subscription(String, '/swarm/state', self._swarm_state_cb, 10)
        self.timer = self.create_timer(self.dt, self._control_step)

        hw_tag = (
            f'per-drone /d1..d{self.num_drones}_drone_command ENABLED'
            if self.pluto_hw_pubs
            else 'Int32MultiArray RC mode'
        )
        self.get_logger().info(
            f'PlutoCascadedRCController active for {self.namespaces} '
            f'(source={self.localization_source}, auto_arm={auto_arm}, {hw_tag}).'
        )

    def _set_drone_armed(self, ns: str, arm: bool) -> None:
        prev = self.drone_armed.get(ns, False)
        self.drone_armed[ns] = bool(arm)
        if arm:
            self.evicted_drones.discard(ns)
            self.landed_drones.discard(ns)
            self.touchdown_accum[ns] = 0.0
        else:
            self.target_cache.pop(ns, None)
            self.ff_vel_cache.pop(ns, None)
            self.controllers[ns].reset()
        if arm != prev:
            self.controllers[ns].reset()
            self.armed_pubs[ns].publish(Bool(data=bool(arm)))

    def _evict_hardware_drone(self, ns: str) -> None:
        """STRICT HARDWARE SAFETY: disarm immediately to 1500/1500/1000/1500 (NEVER dive-bomb)."""
        if ns not in self.namespaces:
            return
        self.evicted_drones.add(ns)
        self._set_drone_armed(ns, False)
        idx = self.namespaces.index(ns)
        stamp_msg = self.get_clock().now().to_msg()
        self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, self._disarmed_rc())

    def _per_drone_arm_cb(self, msg: Bool, ns: str) -> None:
        if bool(msg.data) and self.estop_latched:
            return
        if not bool(msg.data):
            self._evict_hardware_drone(ns)
        else:
            self._set_drone_armed(ns, True)

    def _per_drone_arm_srv(self, req: SetBool.Request, resp: SetBool.Response, ns: str):
        if bool(req.data) and self.estop_latched:
            resp.success = False
            resp.message = 'Remote E-Stop latched; reset session before arming'
            return resp
        if not bool(req.data):
            self._evict_hardware_drone(ns)
        else:
            self._set_drone_armed(ns, True)
        resp.success = True
        resp.message = f'{ns} {"armed" if self.drone_armed[ns] else "disarmed"}'
        return resp

    def _global_arm_cb(self, msg: Bool) -> None:
        desired = bool(msg.data)
        if desired:
            self.estop_latched = False
            self.evicted_drones.clear()
            self.landing_active = False
        for ns in self.namespaces:
            self._set_drone_armed(ns, desired)

    def _rearm_all_cb(self, _msg: Empty) -> None:
        if self.estop_latched:
            return
        self.evicted_drones.clear()
        self.landing_active = False
        for ns in self.namespaces:
            self._set_drone_armed(ns, True)

    def _land_cb(self, _msg: Empty) -> None:
        if not self.estop_latched:
            self.landing_active = True

    def _estop_cb(self, _msg: Empty) -> None:
        """Immediate fleet-wide hardware disarm: 1500/1500/1000/1500 + AUX4=disarm."""
        self.estop_latched = True
        self.landing_active = False
        self.target_cache.clear()
        self.ff_vel_cache.clear()
        stamp_msg = self.get_clock().now().to_msg()
        disarm_rc = self._disarmed_rc()
        for idx, ns in enumerate(self.namespaces):
            self._set_drone_armed(ns, False)
            self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)

    def _swarm_cmd_cb(self, msg: String) -> None:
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
        if action == 'ESTOP':
            self._estop_cb(Empty())
        elif action == 'KILL_DRONE':
            did = str(payload.get('drone_id', '')).strip()
            if did:
                self._evict_hardware_drone(did)
        elif action == 'LAND_DRONE':
            did = str(payload.get('drone_id', '')).strip()
            if did and not self.estop_latched:
                self.landing_drone = did
        elif action == 'LAND_ALL':
            self._land_cb(Empty())
        elif action == 'RESET_SESSION':
            self._reset_cb(Empty())

    def _swarm_state_cb(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        self.has_swarm_state = True
        prev_fsm = self.swarm_fsm_state
        if not raw.startswith('{'):
            self.swarm_fsm_state = raw.upper()
            self.landing_active = self.swarm_fsm_state == 'LAND'
            return
        try:
            payload = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(payload, dict):
            return

        if payload.get('estop_active') is True:
            if not self.estop_latched:
                self._estop_cb(Empty())
            return

        raw_landing = payload.get('landing_drone')
        self.landing_drone = (
            str(raw_landing).strip()
            if isinstance(raw_landing, str) and raw_landing.strip()
            else None
        )
        raw_landed = payload.get('landed_drones', [])
        if isinstance(raw_landed, list):
            self.swarm_landed_drones = {
                str(x).strip() for x in raw_landed if str(x).strip()
            }
            for ld in self.swarm_landed_drones:
                if ld in self.namespaces and ld not in self.landed_drones:
                    self.landed_drones.add(ld)
                    self._set_drone_armed(ld, False)

        fsm_str = str(payload.get('fsm_state', '')).strip().upper()
        if fsm_str:
            self.swarm_fsm_state = fsm_str
            if fsm_str == 'LAND':
                self.landing_active = True
            elif fsm_str in ('WAITING_ODOM', 'READY_TO_START'):
                self.landing_active = False
                self.landing_drone = None
                self.swarm_landed_drones.clear()
                self.landed_drones.clear()
                if fsm_str == 'WAITING_ODOM' and payload.get('estop_active') is False:
                    self.estop_latched = False
            elif fsm_str in (
                'TAKEOFF',
                'ALIGN_CIRCLE',
                'ALIGN_LINE',
                'CIRCULAR_WAVE',
                'LINE_WAVE',
                'DEGRADED_HOVER',
            ):
                self.landing_active = False
                if (
                    (prev_fsm in ('WAITING_ODOM', 'READY_TO_START') or fsm_str == 'TAKEOFF')
                    and not self.estop_latched
                ):
                    for ns in self.namespaces:
                        if (
                            ns not in self.evicted_drones
                            and ns not in self.landed_drones
                            and ns not in self.swarm_landed_drones
                        ):
                            self._set_drone_armed(ns, True)

        evicted_list = payload.get('evicted_drones', [])
        if isinstance(evicted_list, list):
            for entry in evicted_list:
                if isinstance(entry, dict):
                    did = str(entry.get('drone_id', '')).strip()
                    if did and did not in self.evicted_drones:
                        self._evict_hardware_drone(did)

    def _reset_cb(self, _msg: Empty) -> None:
        self.estop_latched = False
        self.evicted_drones.clear()
        self.landing_active = False
        self.landing_drone = None
        self.swarm_landed_drones.clear()
        self.odom_cache.clear()
        self.target_cache.clear()
        self.ff_vel_cache.clear()
        self.imu_yaw_cache.clear()
        self.imu_yaw_zero.clear()
        self.last_sim_time.clear()
        self.landed_drones.clear()
        for ns, ctrl in self.controllers.items():
            ctrl.reset()
            self.touchdown_accum[ns] = 0.0
            self.drone_armed[ns] = True
        self.idle_until_wall = time.monotonic() + 0.55

    def _sensor_data_cb(self, msg, ns: str) -> None:
        """Cache relative ENU yaw from MagisV2 /dN_sensor_data (deg -> rad)."""
        raw_yaw_rad = wrap_pi(math.radians(float(msg.yaw)))
        if ns not in self.imu_yaw_zero:
            self.imu_yaw_zero[ns] = raw_yaw_rad
        self.imu_yaw_cache[ns] = wrap_pi(raw_yaw_rad - self.imu_yaw_zero[ns])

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
        if math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) < 1e-6:
            return
        self.odom_cache[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=np.float64),
            'yaw': quaternion_to_yaw(q.x, q.y, q.z, q.w),
            'time': time.monotonic(),
        }

    def _target_cb(self, msg: PoseStamped, ns: str) -> None:
        if (
            self.estop_latched
            or ns in self.evicted_drones
            or time.monotonic() < self.idle_until_wall
        ):
            return
        p = msg.pose.position
        q = msg.pose.orientation
        if not all(math.isfinite(val) for val in (p.x, p.y, p.z)):
            return
        q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        yaw_d = quaternion_to_yaw(q.x, q.y, q.z, q.w) if q_norm > 1e-6 else 0.0
        self.target_cache[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=np.float64),
            'yaw': yaw_d,
            'time': time.monotonic(),
        }

    def _pluto_setpoint_cb(self, msg: Odometry, ns: str) -> None:
        """Fallback setpoint listener for /dN_trajectory_setpoint when /<ns>/target_pose is idle."""
        now = time.monotonic()
        if (
            self.estop_latched
            or ns in self.evicted_drones
            or now < self.idle_until_wall
        ):
            return
        if ns in self.target_cache and (now - self.target_cache[ns]['time']) <= 0.15:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        if not all(math.isfinite(val) for val in (p.x, p.y, p.z, v.x, v.y, v.z)):
            return
        q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        yaw_d = quaternion_to_yaw(q.x, q.y, q.z, q.w) if q_norm > 1e-6 else 0.0
        self.target_cache[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=np.float64),
            'yaw': yaw_d,
            'time': now,
        }
        self.ff_vel_cache[ns] = {
            'vel': np.array([v.x, v.y, v.z], dtype=np.float64),
            'time': now,
        }

    def _ff_vel_cb(self, msg: Twist, ns: str) -> None:
        if (
            self.estop_latched
            or ns in self.evicted_drones
            or time.monotonic() < self.idle_until_wall
        ):
            return
        v = msg.linear
        if all(math.isfinite(val) for val in (v.x, v.y, v.z)):
            self.ff_vel_cache[ns] = {
                'vel': np.array([v.x, v.y, v.z], dtype=np.float64),
                'time': time.monotonic(),
            }

    def _compute_apf_repulsion(self, ns: str, now: float) -> np.ndarray:
        rep = np.zeros(3, dtype=np.float64)
        pi = self.odom_cache[ns]['pos']
        for other in self.namespaces:
            if (
                other == ns
                or other in self.evicted_drones
                or other in self.landed_drones
                or not self.drone_armed.get(other, True)
                or other not in self.odom_cache
            ):
                continue
            if (now - self.odom_cache[other]['time']) > self.cmd_timeout:
                continue
            diff = pi - self.odom_cache[other]['pos']
            dist = float(np.linalg.norm(diff))
            if 1e-4 < dist < self.repulsion_radius:
                rep += (self.repulsion_gain * (self.repulsion_radius - dist) / dist) * diff
        if (
            self.landing_active
            or self.swarm_fsm_state in ('LAND', 'COMPLETED')
            or (self.swarm_fsm_state == 'SINGLE_LAND_HOLD' and ns == self.landing_drone)
        ):
            rep[2] = 0.0
        return rep

    def _compute_attitude_and_thrust(
        self,
        ns: str,
        pos_meas: np.ndarray,
        yaw_meas: float,
        pos_d: np.ndarray,
        vel_d: np.ndarray,
        v_rep: np.ndarray,
        is_landing: bool = False,
    ) -> Tuple[float, float, float]:
        """Run cascaded PI-PID + W->C->B nonlinear 3D thrust-vectoring inversion."""
        ctrl = self.controllers[ns]
        vel_est = ctrl.estimate_velocity(pos_meas)
        acc_ff = ctrl.estimate_ff_accel(vel_d)

        # Stage 1: Outer Position PI + Velocity Feedforward + APF Repulsion
        err_pos = pos_d - pos_meas
        ctrl.int_pos = np.clip(ctrl.int_pos + err_pos * self.dt, -0.60, 0.60)
        if is_landing:
            ctrl.int_pos[2] = min(0.0, float(ctrl.int_pos[2]))
        v_cmd = np.clip(
            vel_d + self.kp_pos * err_pos + self.ki_pos * ctrl.int_pos + v_rep,
            -1.50,
            1.50,
        )
        if is_landing:
            v_cmd[2] = float(np.clip(v_cmd[2], -0.45, 0.0))

        # Stage 2: Inner Velocity PID + Feedforward Acceleration -> Global Acceleration
        err_vel = v_cmd - vel_est
        ctrl.int_vel = np.clip(ctrl.int_vel + err_vel * self.dt, -1.20, 1.20)
        if ctrl.prev_err_vel is None:
            der_vel = np.zeros(3, dtype=np.float64)
        else:
            der_vel = np.clip((err_vel - ctrl.prev_err_vel) / self.dt, -10.0, 10.0)
        ctrl.prev_err_vel = err_vel.copy()

        a_world = (
            acc_ff
            + self.kp_vel * err_vel
            + self.ki_vel * ctrl.int_vel
            + self.kd_vel * der_vel
        )
        ax = float(np.clip(a_world[0], -4.5, 4.5))
        ay = float(np.clip(a_world[1], -4.5, 4.5))
        az_eff = float(np.clip(a_world[2], -0.80 * self.GRAVITY, 6.0))

        # Frame W (ENU) -> Frame C (Yaw-Aligned Level)
        a_fwd = ax * math.cos(yaw_meas) + ay * math.sin(yaw_meas)
        a_left = -ax * math.sin(yaw_meas) + ay * math.cos(yaw_meas)

        # Exact 3D Thrust-Vectoring Inversion -> Body FLU (phi_d, theta_d, thrust_d)
        denom = max(math.sqrt(a_fwd ** 2 + a_left ** 2 + (az_eff + self.GRAVITY) ** 2), 1e-6)
        theta_d = float(np.clip(
            math.asin(np.clip(a_fwd / denom, -1.0, 1.0)),
            -self.max_bank_rad,
            self.max_bank_rad,
        ))
        phi_d = float(np.clip(
            math.atan2(-a_left, az_eff + self.GRAVITY),
            -self.max_bank_rad,
            self.max_bank_rad,
        ))
        thrust_d = float(np.clip(self.mass * denom, 0.0, 4.0 * 0.24))
        return phi_d, theta_d, thrust_d

    def _disarmed_rc(self) -> list:
        return [
            1500,
            1500,
            1000,
            1500,
            self.rc_aux1,
            self.rc_aux2,
            self.rc_aux3,
            self.rc_aux4_disarm,
        ]

    def _to_magis_rc(
        self,
        phi_d: float,
        theta_d: float,
        thrust_d: float,
        yaw_meas: float,
        yaw_d: float,
        armed: bool = True,
    ) -> list:
        """Map (phi_d, theta_d, thrust_d, yaw_err) to 8-channel MagisV2 MSP RC [1000..2000]."""
        if not armed or not all(math.isfinite(v) for v in (phi_d, theta_d, thrust_d, yaw_meas)):
            return self._disarmed_rc()

        phi_deg = max(-self.max_bank_deg, min(self.max_bank_deg, math.degrees(phi_d)))
        theta_deg = max(-self.max_bank_deg, min(self.max_bank_deg, math.degrees(theta_d)))

        rc_roll = int(np.clip(round(1500.0 - phi_deg * self.rc_per_deg), 1000, 2000))
        rc_pitch = int(np.clip(round(1500.0 + theta_deg * self.rc_per_deg), 1000, 2000))
        rc_throttle = int(np.clip(
            round(self.rc_hover + self.k_thrust_rc * (thrust_d - self.mass * self.GRAVITY)),
            1000,
            2000,
        ))
        yaw_err_deg = math.degrees(wrap_pi(yaw_d - yaw_meas))
        rc_yaw = int(np.clip(round(1500.0 - self.kp_yaw_rc * yaw_err_deg), 1000, 2000))
        return [
            rc_roll,
            rc_pitch,
            rc_throttle,
            rc_yaw,
            self.rc_aux1,
            self.rc_aux2,
            self.rc_aux3,
            self.rc_aux4_arm,
        ]

    def _publish_outputs(
        self, idx: int, ns: str, stamp_msg, phi_d: float, theta_d: float, thrust_d: float, rc: list
    ) -> None:
        att_msg = Vector3Stamped()
        att_msg.header.stamp = stamp_msg
        att_msg.header.frame_id = f'{ns}/base_link'
        att_msg.vector.x = float(phi_d)
        att_msg.vector.y = float(theta_d)
        att_msg.vector.z = float(thrust_d)
        self.att_pubs[ns].publish(att_msg)

        rc_msg = Int32MultiArray()
        rc_msg.data = rc
        self.rc_pubs[ns].publish(rc_msg)

        if ns in self.pluto_hw_pubs and PlutoMsg is not None:
            hw = PlutoMsg()
            hw.rc_roll = int(rc[0])
            hw.rc_pitch = int(rc[1])
            hw.rc_throttle = int(rc[2])
            hw.rc_yaw = int(rc[3])
            hw.rc_aux1 = int(rc[4])
            hw.rc_aux2 = int(rc[5])
            hw.rc_aux3 = int(rc[6])
            hw.rc_aux4 = int(rc[7])
            hw.pluto_index = int(idx + 1)
            hw.command_type = 0
            hw.trim_roll = 0
            hw.trim_pitch = 0
            # Must be False so plutodrone/PlutoNode sends exact userRC without adding userRCAP
            hw.is_auto_pilot_on = False
            self.pluto_hw_pubs[ns].publish(hw)

    def _control_step(self) -> None:
        now = time.monotonic()
        stamp_msg = self.get_clock().now().to_msg()
        disarm_rc = self._disarmed_rc()

        if now < self.idle_until_wall:
            for idx, ns in enumerate(self.namespaces):
                self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)
            return

        if (
            self.has_swarm_state
            and not self.estop_latched
            and self.swarm_fsm_state in ('WAITING_ODOM', 'READY_TO_START')
        ):
            for idx, ns in enumerate(self.namespaces):
                self.drone_armed[ns] = False
                self.controllers[ns].reset()
                self.armed_pubs[ns].publish(Bool(data=False))
                self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)
            return

        for idx, ns in enumerate(self.namespaces):
            if not self.drone_armed.get(ns, True):
                self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)
                continue

            if ns in self.landed_drones or ns in self.swarm_landed_drones:
                self.controllers[ns].reset()
                self.armed_pubs[ns].publish(Bool(data=False))
                self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)
                continue

            odom_ok = ns in self.odom_cache and (now - self.odom_cache[ns]['time']) <= self.cmd_timeout
            targ_ok = ns in self.target_cache and (now - self.target_cache[ns]['time']) <= self.cmd_timeout

            if not targ_ok:
                continue

            ctrl = self.controllers[ns]
            if not odom_ok:
                # Sensor-loss failsafe matching pluto_trajectory_controller: 0.5 s hover, then gentle descent
                if ctrl.loss_start is None:
                    ctrl.loss_start = now
                loss_dur = now - ctrl.loss_start
                safe_thr = self.rc_hover if loss_dur < 0.5 else max(1000, self.rc_hover - 60)
                rc = [
                    1500, 1500, int(safe_thr), 1500,
                    self.rc_aux1, self.rc_aux2, self.rc_aux3, self.rc_aux4_arm,
                ]
                self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, self.mass * self.GRAVITY, rc)
                continue

            ctrl.loss_start = None
            odom = self.odom_cache[ns]
            yaw_used = odom['yaw']
            if self.fuse_onboard_yaw and ns in self.imu_yaw_cache:
                w_imu = min(1.0, max(0.0, self.imu_yaw_blend))
                yaw_used = math.atan2(
                    (1.0 - w_imu) * math.sin(odom['yaw']) + w_imu * math.sin(self.imu_yaw_cache[ns]),
                    (1.0 - w_imu) * math.cos(odom['yaw']) + w_imu * math.cos(self.imu_yaw_cache[ns]),
                )
            targ = self.target_cache[ns]
            has_ff = ns in self.ff_vel_cache and (now - self.ff_vel_cache[ns]['time']) <= self.cmd_timeout
            vel_d = self.ff_vel_cache[ns]['vel'] if has_ff else np.zeros(3, dtype=np.float64)
            v_rep = self._compute_apf_repulsion(ns, now)

            is_this_landing = (
                self.landing_active
                or self.swarm_fsm_state in ('LAND', 'COMPLETED')
                or (self.swarm_fsm_state == 'SINGLE_LAND_HOLD' and ns == self.landing_drone)
            )
            vz_est = float(ctrl.vel_filt[2])
            if (
                is_this_landing
                and float(targ['pos'][2]) <= self.floor_z_threshold
                and float(odom['pos'][2]) <= self.floor_z_threshold
                and abs(vz_est) < 0.08
                and abs(float(vel_d[2])) < 0.08
            ):
                self.touchdown_accum[ns] = self.touchdown_accum.get(ns, 0.0) + self.dt
                if self.touchdown_accum[ns] >= 0.25 - 1e-9:
                    self.landed_drones.add(ns)
                    self._set_drone_armed(ns, False)
                    ctrl.reset()
                    self._publish_outputs(idx, ns, stamp_msg, 0.0, 0.0, 0.0, disarm_rc)
                    continue
            else:
                self.touchdown_accum[ns] = 0.0

            phi_d, theta_d, thrust_d = self._compute_attitude_and_thrust(
                ns=ns,
                pos_meas=odom['pos'],
                yaw_meas=yaw_used,
                pos_d=targ['pos'],
                vel_d=vel_d,
                v_rep=v_rep,
                is_landing=is_this_landing,
            )
            rc = self._to_magis_rc(
                phi_d=phi_d,
                theta_d=theta_d,
                thrust_d=thrust_d,
                yaw_meas=yaw_used,
                yaw_d=targ['yaw'],
                armed=True,
            )
            self.armed_pubs[ns].publish(Bool(data=True))
            self._publish_outputs(idx, ns, stamp_msg, phi_d, theta_d, thrust_d, rc)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlutoCascadedRCController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
