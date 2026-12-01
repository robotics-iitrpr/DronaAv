#!/usr/bin/env python3
"""
Autonomous +X step trajectory setpoint publisher for PX4 SITL.

Publishes nav_msgs/msg/Odometry setpoints (position + feedforward velocity)
to /{vehicle_name}/trajectory_setpoint:
  Stage 1 (0 .. t_lift)              : Smooth cosine climb to z_hover
  Stage 2 (+ t_hover_before)         : Hover stabilization at (x0, y0, z_hover)
  Stage 3 (+ t_move)                 : Smooth cosine move +delta_x (+0.40 m) in +X
  Stage 4 (after)                    : Hold position at (x0 + delta_x, y0, z_hover)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool


class MoveXPlanner(Node):
    """Generates an autonomous takeoff, hover, +40 cm +X move, and hold trajectory."""

    def __init__(self):
        super().__init__('move_x_planner')

        self.declare_parameter('vehicle_name', 'x500_0')
        self.declare_parameter('odom_topic', '')
        self.declare_parameter('trajectory_setpoint_topic', '')
        self.declare_parameter('arm_topic', '')
        self.declare_parameter('armed_topic', '')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('wait_for_arm', True)
        self.declare_parameter('start_at_current_pos', True)

        self.declare_parameter('z_hover', 0.80)
        self.declare_parameter('floor_z', 0.02)
        self.declare_parameter('delta_x', 0.40)
        self.declare_parameter('delta_y', 0.0)

        self.declare_parameter('arm_warmup_sec', 0.50)
        self.declare_parameter('t_lift', 2.5)
        self.declare_parameter('t_hover_before', 1.5)
        self.declare_parameter('t_move', 2.5)

        self.vehicle_name = str(self.get_parameter('vehicle_name').value).strip('/')
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.wait_for_arm = bool(self.get_parameter('wait_for_arm').value)
        self.start_at_current_pos = bool(self.get_parameter('start_at_current_pos').value)

        self.z_hover = float(self.get_parameter('z_hover').value)
        self.z_floor = float(self.get_parameter('floor_z').value)
        self.dx = float(self.get_parameter('delta_x').value)
        self.dy = float(self.get_parameter('delta_y').value)

        self.arm_warmup_sec = max(0.0, float(self.get_parameter('arm_warmup_sec').value))
        self.t_lift = max(0.5, float(self.get_parameter('t_lift').value))
        self.t_hover_before = max(0.0, float(self.get_parameter('t_hover_before').value))
        self.t_move = max(0.5, float(self.get_parameter('t_move').value))

        self.has_odom = False
        self.spawn_x = 0.0
        self.spawn_y = 0.0
        self.spawn_z = self.z_floor
        self.is_armed = not self.wait_for_arm
        self.arm_time = self._now_sec() if self.is_armed else None
        self.last_stage = None

        prefix = f'/{self.vehicle_name}'
        odom_topic = str(self.get_parameter('odom_topic').value) or f'{prefix}/vision/odom'
        setpoint_topic = (
            str(self.get_parameter('trajectory_setpoint_topic').value)
            or f'{prefix}/trajectory_setpoint'
        )
        arm_topic = str(self.get_parameter('arm_topic').value) or f'{prefix}/arm'
        armed_topic = str(self.get_parameter('armed_topic').value) or f'{prefix}/armed'
        self.sub_odom = self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.sub_arm = self.create_subscription(Bool, arm_topic, self._arm_cb, 10)
        self.sub_armed = self.create_subscription(Bool, armed_topic, self._arm_cb, 10)
        self.pub_setpoint = self.create_publisher(Odometry, setpoint_topic, 10)
        self.pub_path = self.create_publisher(Path, f'{prefix}/trajectory_path', 10)
        self.last_path_pub = 0.0

        self.timer = self.create_timer(self.dt, self._timer_cb)
        self.get_logger().info(
            f'MoveXPlanner ready for {self.vehicle_name} | '
            f'z_hover={self.z_hover:.2f}m, delta_x={self.dx:+.2f}m, delta_y={self.dy:+.2f}m'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry):
        if not self.has_odom:
            p = msg.pose.pose.position
            self.spawn_x = float(p.x)
            self.spawn_y = float(p.y)
            self.spawn_z = float(p.z)
            self.has_odom = True
            self.get_logger().info(
                f'Locked spawn for {self.vehicle_name}: '
                f'({self.spawn_x:.2f}, {self.spawn_y:.2f}, {self.spawn_z:.2f})'
            )

    def _arm_cb(self, msg: Bool):
        if msg.data and not self.is_armed:
            self.is_armed = True
            self.arm_time = self._now_sec()
            self.last_stage = None
            self.get_logger().info(
                f'{self.vehicle_name} armed -> starting +X move sequence after warmup'
            )
        elif not msg.data:
            self.is_armed = False
            self.arm_time = None
            self.last_stage = None

    def _compute_setpoint(self, t: float, log_stage: bool = True):
        x0 = self.spawn_x if self.start_at_current_pos else 0.0
        y0 = self.spawn_y if self.start_at_current_pos else 0.0
        z0 = self.spawn_z if self.start_at_current_pos else self.z_floor

        if t <= self.t_lift:
            stage = 'LIFT'
            u = t / self.t_lift
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds = 0.5 * (math.pi / self.t_lift) * math.sin(math.pi * u)
            pos = (x0, y0, z0 + s * (self.z_hover - z0))
            vel = (0.0, 0.0, ds * (self.z_hover - z0))
        elif t <= self.t_lift + self.t_hover_before:
            stage = 'HOVER_BEFORE_MOVE'
            pos = (x0, y0, self.z_hover)
            vel = (0.0, 0.0, 0.0)
        elif t <= self.t_lift + self.t_hover_before + self.t_move:
            stage = 'MOVE_PLUS_X'
            tau = t - (self.t_lift + self.t_hover_before)
            u = tau / self.t_move
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds = 0.5 * (math.pi / self.t_move) * math.sin(math.pi * u)
            pos = (x0 + s * self.dx, y0 + s * self.dy, self.z_hover)
            vel = (ds * self.dx, ds * self.dy, 0.0)
        else:
            stage = 'HOLD_TARGET'
            pos = (x0 + self.dx, y0 + self.dy, self.z_hover)
            vel = (0.0, 0.0, 0.0)

        if log_stage and stage != self.last_stage:
            self.last_stage = stage
            self.get_logger().info(f'{self.vehicle_name} stage: {stage}')

        return pos, vel

    def _publish_planned_path(self):
        now_msg = self.get_clock().now().to_msg()
        path_msg = Path()
        path_msg.header.stamp = now_msg
        path_msg.header.frame_id = 'world'
        total_t = self.t_lift + self.t_hover_before + self.t_move
        for k in range(61):
            t = total_t * k / 60.0
            (xd, yd, zd), _ = self._compute_setpoint(t, log_stage=False)
            ps = PoseStamped()
            ps.header.stamp = now_msg
            ps.header.frame_id = 'world'
            ps.pose.position.x = float(xd)
            ps.pose.position.y = float(yd)
            ps.pose.position.z = float(zd)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.pub_path.publish(path_msg)

    def _timer_cb(self):
        if self.start_at_current_pos and not self.has_odom:
            return
        now = self._now_sec()
        if now - self.last_path_pub >= 1.0:
            self._publish_planned_path()
            self.last_path_pub = now
        if not self.is_armed or self.arm_time is None:
            return

        t = now - self.arm_time - self.arm_warmup_sec
        if t < 0.0:
            return

        (xd, yd, zd), (vxd, vyd, vzd) = self._compute_setpoint(t)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.pose.position.x = float(xd)
        msg.pose.pose.position.y = float(yd)
        msg.pose.pose.position.z = float(zd)
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(vxd)
        msg.twist.twist.linear.y = float(vyd)
        msg.twist.twist.linear.z = float(vzd)
        self.pub_setpoint.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MoveXPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
