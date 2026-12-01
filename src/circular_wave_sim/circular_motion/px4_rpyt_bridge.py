#!/usr/bin/env python3
"""
ENU/FLU to PX4 NED/FRD Offboard Attitude Setpoint Bridge.

Converts ENU/FLU attitude + thrust setpoints (/<ns>/attitude_thrust_sp from
pluto_cascaded_rc_controller) into PX4 NED/FRD attitude quaternions and normalized
upward body thrust (-Z_FRD), following PX4's uXRCE-DDS Offboard protocol:
  - Continuous >= 20 Hz OffboardControlMode(attitude=True) + VehicleAttitudeSetpoint stream
  - Automatic 1.5 s pre-arm setpoint streaming before DO_SET_MODE(OFFBOARD) + ARM
  - Frame transform:
      phi_FRD   = +phi_FLU
      theta_FRD = -theta_FLU
      psi_NED   = wrap_pi(pi/2 - psi_ENU)
      thrust_body_FRD = [0.0, 0.0, -clip(hover_throttle * T_d / (m * g), 0.0, 1.0)]

Works seamlessly both WITH px4_msgs (publishing native /fmu/in/*_v1 uXRCE-DDS topics)
and WITHOUT px4_msgs installed (publishing standard /<ns>/px4_ned/attitude_setpoint
PoseStamped and /<ns>/px4_ned/thrust_z Float32 topics for inspection and verification).
"""

from functools import partial
import math
from typing import Dict, List, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, Float32

try:
    from px4_msgs.msg import OffboardControlMode, VehicleAttitudeSetpoint, VehicleCommand
    HAS_PX4_MSGS = True
except ImportError:
    OffboardControlMode = None
    VehicleAttitudeSetpoint = None
    VehicleCommand = None
    HAS_PX4_MSGS = False


def wrap_pi(angle: float) -> float:
    """Wrap angle (rad) into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract ENU planar yaw (rad) from quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def euler_ned_to_quat_wxyz(roll_frd: float, pitch_frd: float, yaw_ned: float) -> List[float]:
    """Convert ZYX Euler angles (rad, FRD -> NED) to PX4 [w, x, y, z] quaternion."""
    cr, sr = math.cos(roll_frd * 0.5), math.sin(roll_frd * 0.5)
    cp, sp = math.cos(pitch_frd * 0.5), math.sin(pitch_frd * 0.5)
    cy, sy = math.cos(yaw_ned * 0.5), math.sin(yaw_ned * 0.5)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


class PX4RPYTBridge(Node):
    """Multi-drone / single-drone ENU-to-PX4 NED/FRD Attitude Offboard Bridge."""

    GRAVITY = 9.81

    def __init__(self) -> None:
        super().__init__('px4_rpyt_bridge')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_prefix', 'X3_')
        self.declare_parameter('localization_source', 'sim')
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('drone_mass_kg', 0.058)
        self.declare_parameter('hover_throttle', 0.60)
        self.declare_parameter('auto_arm', True)
        self.declare_parameter('use_px4_namespaces', True)

        self.num_drones: int = int(self.get_parameter('num_drones').value)
        self.drone_prefix: str = str(self.get_parameter('drone_prefix').value)
        self.localization_source: str = str(self.get_parameter('localization_source').value).lower()
        self.rate_hz: float = float(self.get_parameter('rate_hz').value)
        self.dt: float = 1.0 / self.rate_hz
        self.mass: float = float(self.get_parameter('drone_mass_kg').value)
        self.hover_throttle: float = float(self.get_parameter('hover_throttle').value)
        self.auto_arm: bool = bool(self.get_parameter('auto_arm').value)
        self.use_px4_ns: bool = bool(self.get_parameter('use_px4_namespaces').value)

        self.switch_after_cycles: int = max(1, int(round(1.5 * self.rate_hz)))
        self.cycles: int = 0

        self.namespaces = [f'{self.drone_prefix}{i + 1}' for i in range(self.num_drones)]
        self.att_sp_cache: Dict[str, Tuple[float, float, float]] = {}
        self.yaw_enu_cache: Dict[str, float] = {ns: 0.0 for ns in self.namespaces}

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.ned_pose_pubs = {}
        self.ned_thrust_pubs = {}
        self.px4_mode_pubs = {}
        self.px4_att_pubs = {}
        self.px4_cmd_pubs = {}

        for idx, ns in enumerate(self.namespaces):
            odom_topic = (
                f'/{ns}/vision/odom'
                if self.localization_source == 'vision'
                else f'/{ns}/odometry'
            )
            self.create_subscription(
                Odometry, odom_topic, partial(self._odom_cb, ns=ns), 10
            )
            self.create_subscription(
                Vector3Stamped,
                f'/{ns}/attitude_thrust_sp',
                partial(self._att_sp_cb, ns=ns),
                10,
            )

            self.ned_pose_pubs[ns] = self.create_publisher(
                PoseStamped, f'/{ns}/px4_ned/attitude_setpoint', 10
            )
            self.ned_thrust_pubs[ns] = self.create_publisher(
                Float32, f'/{ns}/px4_ned/thrust_z', 10
            )

            if HAS_PX4_MSGS:
                px4_prefix = (
                    f'/px4_{idx + 1}'
                    if (self.use_px4_ns and self.num_drones > 1)
                    else ''
                )
                self.px4_mode_pubs[ns] = self.create_publisher(
                    OffboardControlMode,
                    f'{px4_prefix}/fmu/in/offboard_control_mode',
                    px4_qos,
                )
                self.px4_att_pubs[ns] = self.create_publisher(
                    VehicleAttitudeSetpoint,
                    f'{px4_prefix}/fmu/in/vehicle_attitude_setpoint_v1',
                    px4_qos,
                )
                self.px4_cmd_pubs[ns] = self.create_publisher(
                    VehicleCommand,
                    f'{px4_prefix}/fmu/in/vehicle_command_v1',
                    px4_qos,
                )

        self.create_subscription(Empty, '/swarm/reset', self._reset_cb, 10)
        self.create_subscription(Empty, '/swarm/land', self._land_cb, 10)
        self.create_subscription(Empty, '/swarm/emergency_stop', self._estop_cb, 10)
        self.create_subscription(Bool, '/swarm/arm', self._arm_cb, 10)
        self.disarmed_override: bool = False
        self.timer = self.create_timer(self.dt, self._tick)

        mode_str = 'native px4_msgs + ROS NED mirror' if HAS_PX4_MSGS else 'ROS NED/FRD mirror (px4_msgs not sourced)'
        self.get_logger().info(
            f'PX4RPYTBridge active for {self.namespaces} at {self.rate_hz:.1f}Hz ({mode_str}).'
        )

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds // 1000)

    def _reset_cb(self, _msg: Empty) -> None:
        self.att_sp_cache.clear()
        self.disarmed_override = False
        self.cycles = 0

    def _estop_cb(self, _msg: Empty) -> None:
        self.disarmed_override = True
        if HAS_PX4_MSGS:
            for idx, ns in enumerate(self.namespaces):
                sys_id = idx + 1 if (self.use_px4_ns and self.num_drones > 1) else 1
                # PX4 force-disarm magic param2 = 21196.0
                self._send_px4_cmd(
                    ns, sys_id, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 21196.0
                )

    def _arm_cb(self, msg: Bool) -> None:
        self.disarmed_override = not bool(msg.data)
        if HAS_PX4_MSGS:
            for idx, ns in enumerate(self.namespaces):
                sys_id = idx + 1 if (self.use_px4_ns and self.num_drones > 1) else 1
                self._send_px4_cmd(
                    ns,
                    sys_id,
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    1.0 if msg.data else 0.0,
                    0.0 if msg.data else 21196.0,
                )

    def _land_cb(self, _msg: Empty) -> None:
        if HAS_PX4_MSGS:
            for idx, ns in enumerate(self.namespaces):
                # VEHICLE_CMD_NAV_LAND = 21
                self._send_px4_cmd(ns, idx + 1, 21, 0.0, 0.0)

    def _odom_cb(self, msg: Odometry, ns: str) -> None:
        q = msg.pose.pose.orientation
        if all(math.isfinite(val) for val in (q.x, q.y, q.z, q.w)):
            if math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-6:
                self.yaw_enu_cache[ns] = quaternion_to_yaw(q.x, q.y, q.z, q.w)

    def _att_sp_cb(self, msg: Vector3Stamped, ns: str) -> None:
        v = msg.vector
        if all(math.isfinite(val) for val in (v.x, v.y, v.z)):
            self.att_sp_cache[ns] = (float(v.x), float(v.y), float(v.z))

    def _send_px4_cmd(self, ns: str, sys_id: int, command: int, p1: float = 0.0, p2: float = 0.0) -> None:
        if not HAS_PX4_MSGS or ns not in self.px4_cmd_pubs:
            return
        cmd = VehicleCommand()
        cmd.timestamp = self._now_us()
        cmd.command = int(command)
        cmd.param1 = float(p1)
        cmd.param2 = float(p2)
        cmd.target_system = int(sys_id)
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.px4_cmd_pubs[ns].publish(cmd)

    def _tick(self) -> None:
        ts_us = self._now_us()
        stamp_msg = self.get_clock().now().to_msg()
        hover_weight = max(self.mass * self.GRAVITY, 1e-6)

        for idx, ns in enumerate(self.namespaces):
            phi_flu, theta_flu, thrust_n = self.att_sp_cache.get(ns, (0.0, 0.0, 0.0))
            yaw_enu = self.yaw_enu_cache.get(ns, 0.0)

            # Frame conversion: ENU/FLU -> PX4 NED/FRD
            roll_frd = phi_flu
            pitch_frd = -theta_flu
            yaw_ned = wrap_pi((math.pi * 0.5) - yaw_enu)
            q_wxyz = euler_ned_to_quat_wxyz(roll_frd, pitch_frd, yaw_ned)

            norm_throttle = (
                0.0
                if self.disarmed_override
                else min(1.0, max(0.0, self.hover_throttle * (thrust_n / hover_weight)))
            )
            thrust_z_frd = -norm_throttle  # Body FRD: -Z is upward thrust

            # 1. Always publish standard ROS 2 NED/FRD mirror topics
            ned_pose = PoseStamped()
            ned_pose.header.stamp = stamp_msg
            ned_pose.header.frame_id = 'ned'
            ned_pose.pose.orientation.w = float(q_wxyz[0])
            ned_pose.pose.orientation.x = float(q_wxyz[1])
            ned_pose.pose.orientation.y = float(q_wxyz[2])
            ned_pose.pose.orientation.z = float(q_wxyz[3])
            self.ned_pose_pubs[ns].publish(ned_pose)

            thr_msg = Float32()
            thr_msg.data = float(thrust_z_frd)
            self.ned_thrust_pubs[ns].publish(thr_msg)

            # 2. Publish native PX4 uXRCE-DDS topics when px4_msgs is available
            if HAS_PX4_MSGS:
                mode = OffboardControlMode()
                mode.timestamp = ts_us
                mode.position = False
                mode.velocity = False
                mode.acceleration = False
                mode.attitude = True
                mode.body_rate = False
                self.px4_mode_pubs[ns].publish(mode)

                sp = VehicleAttitudeSetpoint()
                sp.timestamp = ts_us
                sp.q_d = [float(v) for v in q_wxyz]
                sp.thrust_body = [0.0, 0.0, float(thrust_z_frd)]
                self.px4_att_pubs[ns].publish(sp)

        self.cycles += 1
        if self.cycles == self.switch_after_cycles and self.auto_arm and HAS_PX4_MSGS:
            for idx, ns in enumerate(self.namespaces):
                sys_id = idx + 1 if (self.use_px4_ns and self.num_drones > 1) else 1
                self._send_px4_cmd(
                    ns, sys_id, VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
                )
                self._send_px4_cmd(
                    ns, sys_id, VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0
                )
            self.get_logger().info('Sent PX4 Offboard mode + Arm commands after 1.5s pre-stream.')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PX4RPYTBridge()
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
