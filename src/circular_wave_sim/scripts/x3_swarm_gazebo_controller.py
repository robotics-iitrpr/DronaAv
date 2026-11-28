#!/usr/bin/env python3
"""
Closed-Loop Gazebo Swarm Drift-Compensating Trajectory Controller.

Integrates key control features across the multi-UAV stack:
  - 3D Closed-Loop PID position tracking + analytical feedforward velocity
  - Yaw-compensated world-to-body velocity transformation
  - Pairwise Artificial Potential Field (APF) repulsion for smooth collision avoidance
  - Selectable localization feedback ('sim' -> /<ns>/odometry, 'vision' -> /<ns>/vision/odom, 'pluto' -> /d<k>_odom)
  - GCS Remote E-Stop (/swarm/emergency_stop), global/per-drone arming (/swarm/arm, /<ns>/arm), and /swarm/reset
  - Automatic Gazebo clock-rollback ('|<<') & multi-burst zero-velocity motor stop on shutdown
"""

from functools import partial
import math
import subprocess
import threading
import time
from typing import Dict, Optional

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty


def normalize_angle(angle: float) -> float:
    """Wrap angle into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (rad) from a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class SwarmGazeboController(Node):
    """Per-drone 3D PID + feedforward + APF repulsion controller for Gazebo."""

    def __init__(self) -> None:
        super().__init__('x3_swarm_gazebo_controller')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')  # 'sim', 'vision', or 'pluto'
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
        self.declare_parameter('command_timeout_sec', 0.5)
        self.declare_parameter('world_name', 'swarm_four')

        self.num_drones: int = int(self.get_parameter('num_drones').value)
        drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(self.get_parameter('localization_source').value).lower()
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
        self.repulsion_radius: float = float(self.get_parameter('repulsion_radius').value)
        self.repulsion_gain: float = float(self.get_parameter('repulsion_gain').value)
        self.max_vel_xy: float = float(self.get_parameter('max_vel_xy').value)
        self.max_vel_z: float = float(self.get_parameter('max_vel_z').value)
        self.cmd_timeout: float = float(self.get_parameter('command_timeout_sec').value)
        self.world_name: str = str(self.get_parameter('world_name').value)

        self.namespaces = [f'{drone_prefix}{i + 1}' for i in range(self.num_drones)]

        self.odom_state: Dict[str, dict] = {}
        self.gt_xy: Dict[str, tuple] = {}
        self.target_pose: Dict[str, dict] = {}
        self.ff_twist: Dict[str, dict] = {}
        self.integrals: Dict[str, np.ndarray] = {ns: np.zeros(3) for ns in self.namespaces}
        self.prev_pos_err: Dict[str, Optional[np.ndarray]] = {ns: None for ns in self.namespaces}
        self.drone_enabled: Dict[str, bool] = {ns: True for ns in self.namespaces}
        self.last_sim_time: Dict[str, float] = {}
        self.idle_until_wall: float = 0.0

        self.create_subscription(Empty, '/swarm/reset', self._reset_cb, 10)
        self.create_subscription(Empty, '/swarm/start_wave', self._rearm_all_cb, 10)
        self.create_subscription(Empty, '/swarm/takeoff', self._rearm_all_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self._estop_cb, 10)
        self.create_subscription(Bool, '/swarm/arm', self._global_arm_cb, 10)

        self.gz_pubs = {}
        self.gz_enable_pubs = {}
        self.arm_state_pubs = {}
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
            # Bridges to Gazebo MulticopterVelocityControl <enableSubTopic>enable</enableSubTopic>
            # Bool(False) cuts all 4 rotors immediately; Bool(True) re-enables flight control.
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

        self.timer = self.create_timer(self.dt, self._control_step)
        self.get_logger().info(
            f'SwarmGazeboController active for {self.namespaces} '
            f'(source={self.localization_source}, rate={self.rate_hz:.1f}Hz).'
        )

    def _set_drone_motor_enabled(self, ns: str, enabled: bool, publish_arm_topic: bool = False) -> None:
        prev = self.drone_enabled.get(ns, True)
        self.drone_enabled[ns] = bool(enabled)
        # Note: In Gazebo MulticopterVelocityControl, publishing ANY Twist message re-activates
        # controllerActive=True! Therefore, when disarming (enabled=False), publish ONLY
        # Bool(False) to /{ns}/enable and NEVER publish Twist while disarmed.
        enable_msg = Bool(data=bool(enabled))
        self.gz_enable_pubs[ns].publish(enable_msg)
        if not enabled:
            self.integrals[ns] = np.zeros(3)
            self.prev_pos_err[ns] = None
        if publish_arm_topic and prev != bool(enabled):
            self.arm_state_pubs[ns].publish(enable_msg)

    def _drone_arm_cb(self, msg: Bool, ns: str) -> None:
        desired = bool(msg.data)
        if self.drone_enabled.get(ns, True) == desired:
            return
        self._set_drone_motor_enabled(ns, desired, publish_arm_topic=False)
        self.get_logger().warn(
            f'[Gazebo Rotor Control] {ns} {"ARMED (motors enabled)" if desired else "DISARMED (motors cut)"}'
        )

    def _gt_xy_cb(self, msg: Odometry, ns: str) -> None:
        p = msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.gt_xy[ns] = (float(p.x), float(p.y))

    def _upright_drones_in_gazebo(self) -> None:
        """Reset Gazebo world poses upright after an E-Stop/Disarm crash so ArUco tags face up."""
        world = self.world_name

        def _worker() -> None:
            subprocess.run(
                [
                    'gz', 'service', '-s', f'/world/{world}/control',
                    '--reqtype', 'gz.msgs.WorldControl',
                    '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '1500',
                    '--req', 'reset: {all: true}, pause: false',
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )

        threading.Thread(target=_worker, daemon=True).start()

    def _global_arm_cb(self, msg: Bool) -> None:
        desired = bool(msg.data)
        was_any_disarmed = any(not v for v in self.drone_enabled.values())
        if desired and was_any_disarmed:
            self._upright_drones_in_gazebo()
            self.idle_until_wall = time.monotonic() + 0.45
        for ns in self.namespaces:
            self._set_drone_motor_enabled(ns, desired, publish_arm_topic=True)
        self.get_logger().warn(
            f'[Gazebo Global Arm] All drones {"ARMED" if desired else "DISARMED (rotors cut)"}'
        )

    def _rearm_all_cb(self, _msg: Empty) -> None:
        was_any_disarmed = any(not v for v in self.drone_enabled.values())
        if was_any_disarmed:
            self._upright_drones_in_gazebo()
            self.idle_until_wall = time.monotonic() + 0.45
        for ns in self.namespaces:
            if not self.drone_enabled.get(ns, True):
                self._set_drone_motor_enabled(ns, True, publish_arm_topic=True)

    def _estop_cb(self, _msg: Empty) -> None:
        for _ in range(3):
            for ns in self.namespaces:
                self._set_drone_motor_enabled(ns, False, publish_arm_topic=True)
        self.get_logger().error('[REMOTE E-STOP] Cut Gazebo rotors (/enable=False) on all drones!')

    def _reset_cb(self, _msg: Empty) -> None:
        """Zero PID integrals, upright fallen drones if disarmed, and re-enable motors."""
        was_any_disarmed = any(not v for v in self.drone_enabled.values())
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
        self.odom_state[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=float),
            'yaw': yaw,
            'time': time.monotonic(),
        }

    def _target_pose_cb(self, msg: PoseStamped, ns: str) -> None:
        if time.monotonic() < self.idle_until_wall:
            return
        p = msg.pose.position
        q = msg.pose.orientation
        if not all(math.isfinite(val) for val in (p.x, p.y, p.z)):
            return
        q_norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w) if q_norm > 1e-6 else 0.0
        self.target_pose[ns] = {
            'pos': np.array([p.x, p.y, p.z], dtype=float),
            'yaw': yaw,
            'time': time.monotonic(),
        }

    def _cmd_vel_cb(self, msg: Twist, ns: str) -> None:
        if time.monotonic() < self.idle_until_wall:
            return
        self.ff_twist[ns] = {
            'lin': np.array([msg.linear.x, msg.linear.y, msg.linear.z], dtype=float),
            'ang_z': float(msg.angular.z),
            'time': time.monotonic(),
        }

    def _compute_apf_repulsion(self, ns: str, now: float) -> np.ndarray:
        """Compute smooth 3D Artificial Potential Field repulsion when d_ij < repulsion_radius."""
        rep = np.zeros(3, dtype=float)
        pi = self.odom_state[ns]['pos']
        for other in self.namespaces:
            if other == ns or other not in self.odom_state:
                continue
            if (now - self.odom_state[other]['time']) > self.cmd_timeout:
                continue
            diff = pi - self.odom_state[other]['pos']
            dist = float(np.linalg.norm(diff))
            if 1e-4 < dist < self.repulsion_radius:
                gain = self.repulsion_gain * (self.repulsion_radius - dist) / dist
                rep += gain * diff
        return rep

    def _control_step(self) -> None:
        now = time.monotonic()
        if now < self.idle_until_wall:
            zero = Twist()
            for pub in self.gz_pubs.values():
                pub.publish(zero)
            return

        for ns in self.namespaces:
            if not self.drone_enabled.get(ns, True):
                # Keep MulticopterVelocityControl disabled; do NOT publish Twist (which re-enables it)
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
                out.linear.x = float(np.clip(ff['lin'][0], -self.max_vel_xy, self.max_vel_xy))
                out.linear.y = float(np.clip(ff['lin'][1], -self.max_vel_xy, self.max_vel_xy))
                out.linear.z = float(np.clip(ff['lin'][2], -self.max_vel_z, self.max_vel_z))
                out.angular.z = float(ff['ang_z'])
                self.gz_pubs[ns].publish(out)
                continue

            if ns not in self.odom_state or (now - self.odom_state[ns]['time']) > self.cmd_timeout:
                self.gz_pubs[ns].publish(Twist())
                continue

            odom = self.odom_state[ns]
            target = self.target_pose[ns]
            v_ff = self.ff_twist[ns]['lin'] if has_vel_cmd else np.zeros(3)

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
            vz_body = float(np.clip(vz_body, -self.max_vel_z, self.max_vel_z))

            yaw_err = normalize_angle(target['yaw'] - yaw)
            wz = float(np.clip(self.kp_yaw * yaw_err, -1.5, 1.5))

            out = Twist()
            out.linear.x = float(vx_body)
            out.linear.y = float(vy_body)
            out.linear.z = float(vz_body)
            out.angular.z = wz
            self.gz_pubs[ns].publish(out)

    def stop_all(self) -> None:
        zero = Twist()
        for _ in range(5):
            for pub in self.gz_pubs.values():
                pub.publish(zero)
            time.sleep(0.02)


def main(args=None) -> None:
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
