#!/usr/bin/env python3
"""
Single-vehicle 3D circular wave trajectory publisher for PX4 SITL.

Publishes nav_msgs/msg/Odometry setpoints (position + feedforward velocity)
to /{vehicle_name}/trajectory_setpoint:
  Stage 1 (0 .. t_lift)              : Smooth cosine vertical climb to z_center
  Stage 2 (t_lift .. t_lift+t_trans) : Smooth cosine horizontal transit to orbit entry
  Stage 3 (> t_lift + t_trans)       : Cosine-ramped 3D circular sine-wave orbit

By default (center_on_drone:=True) the circle is centred on the drone's own x/y position
at the moment it is armed, so the drone starts at the centre of the circle and the orbit
entry is `radius` metres in +X from it. Set center_on_drone:=False to use the fixed world
centre (center_x, center_y) instead.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool


class CircularWavePlanner(Node):
    """Generates smooth 3D circular wave trajectory setpoints."""

    def __init__(self):
        super().__init__('circular_wave_planner')

        self.declare_parameter('vehicle_name', 'x500_0')
        self.declare_parameter('odom_topic', '')
        self.declare_parameter('trajectory_setpoint_topic', '')
        self.declare_parameter('arm_topic', '')
        self.declare_parameter('armed_topic', '')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('wait_for_arm', True)
        self.declare_parameter('start_at_current_pos', True)

        self.declare_parameter('center_on_drone', True)  # circle centre = drone's x/y at arming
        self.declare_parameter('center_x', 0.0)          # only used if center_on_drone is False
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('z_center', 1.0)
        self.declare_parameter('floor_z', 0.02)

        self.declare_parameter('radius', 0.45)
        self.declare_parameter('omega', 0.65)
        self.declare_parameter('wave_amp', 0.15)
        self.declare_parameter('waves_per_lap', 3)

        self.declare_parameter('t_lift', 2.5)
        self.declare_parameter('t_transit', 2.0)
        self.declare_parameter('t_orbit_ramp', 1.5)
        self.declare_parameter('duration', 0.0)  # 0.0 = continuous

        self.vehicle_name = str(self.get_parameter('vehicle_name').value).strip('/')
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.dt = 1.0 / max(rate_hz, 1.0)
        self.wait_for_arm = bool(self.get_parameter('wait_for_arm').value)
        self.start_at_current_pos = bool(self.get_parameter('start_at_current_pos').value)

        self.center_on_drone = bool(self.get_parameter('center_on_drone').value)
        self.cx = float(self.get_parameter('center_x').value)
        self.cy = float(self.get_parameter('center_y').value)
        self.z0 = float(self.get_parameter('z_center').value)
        self.z_floor = float(self.get_parameter('floor_z').value)

        self.R = float(self.get_parameter('radius').value)
        self.w = float(self.get_parameter('omega').value)
        self.Az = float(self.get_parameter('wave_amp').value)
        self.N = int(self.get_parameter('waves_per_lap').value)

        self.t_lift = max(0.5, float(self.get_parameter('t_lift').value))
        self.t_transit = max(0.0, float(self.get_parameter('t_transit').value))
        self.t_orbit_ramp = max(0.2, float(self.get_parameter('t_orbit_ramp').value))
        self.duration = float(self.get_parameter('duration').value)

        self.has_odom = False
        self.last_x = self.cx
        self.last_y = self.cy
        self.last_z = self.z_floor
        self.spawn_x = self.cx
        self.spawn_y = self.cy
        self.spawn_z = self.z_floor
        self.is_armed = not self.wait_for_arm
        self.start_time = None

        prefix = f'/{self.vehicle_name}'
        odom_topic = str(self.get_parameter('odom_topic').value) or f'{prefix}/vision/odom'
        setpoint_topic = (
            str(self.get_parameter('trajectory_setpoint_topic').value)
            or f'{prefix}/trajectory_setpoint'
        )
        arm_topic = str(self.get_parameter('arm_topic').value) or f'{prefix}/arm'
        armed_topic = str(self.get_parameter('armed_topic').value) or f'{prefix}/armed'
        self.sub_odom = self.create_subscription(
            Odometry, odom_topic, self._odom_cb, 10
        )
        self.sub_arm = self.create_subscription(
            Bool, arm_topic, self._arm_cb, 10
        )
        self.sub_armed = self.create_subscription(
            Bool, armed_topic, self._arm_cb, 10
        )
        self.pub_setpoint = self.create_publisher(
            Odometry, setpoint_topic, 10
        )
        self.pub_path = self.create_publisher(
            Path, f'{prefix}/trajectory_path', 10
        )
        self.last_path_pub = 0.0

        self.timer = self.create_timer(self.dt, self._timer_cb)
        self.get_logger().info(
            f'CircularWavePlanner ready for {self.vehicle_name} | '
            f'R={self.R:.2f}m, z0={self.z0:.2f}m, Az={self.Az:.2f}m, '
            f'center={"drone" if self.center_on_drone else "world"}, '
            f'omega={self.w:.2f}rad/s, wait_for_arm={self.wait_for_arm}'
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.last_x, self.last_y, self.last_z = float(p.x), float(p.y), float(p.z)
        if not self.has_odom:
            self.spawn_x = float(p.x)
            self.spawn_y = float(p.y)
            self.spawn_z = float(p.z)
            self.has_odom = True
            self.get_logger().info(
                f'Locked spawn position for {self.vehicle_name}: '
                f'({self.spawn_x:.2f}, {self.spawn_y:.2f}, {self.spawn_z:.2f})'
            )

    def _arm_cb(self, msg: Bool):
        if msg.data and not self.is_armed:
            self.is_armed = True
            self.start_time = self._now_sec()
            if self.has_odom:
                # re-lock to where the drone is right now, so the circle is centred on it
                # even if it was moved after this node started
                self.spawn_x, self.spawn_y, self.spawn_z = self.last_x, self.last_y, self.last_z
                self.get_logger().info(
                    f'Circle centre locked at drone position '
                    f'({self.spawn_x:.2f}, {self.spawn_y:.2f})'
                    if self.center_on_drone else
                    f'Start position locked at ({self.spawn_x:.2f}, {self.spawn_y:.2f})'
                )
            self.get_logger().info(
                f'{self.vehicle_name} armed -> starting circular wave trajectory'
            )
        elif not msg.data:
            self.is_armed = False
            self.start_time = None

    def _compute_setpoint(self, t: float):
        # centred-on-drone always starts the climb from the drone's own x/y
        from_spawn = self.start_at_current_pos or self.center_on_drone
        x0 = self.spawn_x if from_spawn else self.cx
        y0 = self.spawn_y if from_spawn else self.cy
        z0_start = self.spawn_z if self.start_at_current_pos else self.z_floor

        if self.center_on_drone:
            cx, cy = self.spawn_x, self.spawn_y   # drone sits at the centre of the circle
        else:
            cx, cy = self.cx, self.cy

        entry_x = cx + self.R
        entry_y = cy

        if t <= self.t_lift:
            # Stage 1: Smooth cosine vertical climb at spawn (x0, y0)
            u = t / self.t_lift
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds = 0.5 * (math.pi / self.t_lift) * math.sin(math.pi * u)
            position = (x0, y0, z0_start + s * (self.z0 - z0_start))
            velocity = (0.0, 0.0, ds * (self.z0 - z0_start))
            return position, velocity

        t_after_lift = t - self.t_lift
        if self.t_transit > 0.0 and t_after_lift <= self.t_transit:
            # Stage 2: Smooth cosine transit from (x0, y0) to orbit entry (cx + R, cy)
            u = t_after_lift / self.t_transit
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds = 0.5 * (math.pi / self.t_transit) * math.sin(math.pi * u)
            dx = entry_x - x0
            dy = entry_y - y0
            return (x0 + s * dx, y0 + s * dy, self.z0), (ds * dx, ds * dy, 0.0)

        # Stage 3: Cosine-ramped 3D circular sine-wave orbit
        tau = t_after_lift - self.t_transit
        if self.duration > 0.0 and tau > self.duration:
            theta_end = self.w * (self.duration - 0.5 * min(self.t_orbit_ramp, self.duration))
            return (
                cx + self.R * math.cos(theta_end),
                cy + self.R * math.sin(theta_end),
                self.z0,
            ), (0.0, 0.0, 0.0)

        if tau < self.t_orbit_ramp:
            u = tau / self.t_orbit_ramp
            w_eff = self.w * 0.5 * (1.0 - math.cos(math.pi * u))
            theta = self.w * 0.5 * (
                tau - (self.t_orbit_ramp / math.pi) * math.sin(math.pi * u)
            )
            az_scale = 0.5 * (1.0 - math.cos(math.pi * u))
            daz_dt = (
                self.Az
                * 0.5
                * (math.pi / self.t_orbit_ramp)
                * math.sin(math.pi * u)
            )
        else:
            w_eff = self.w
            theta = self.w * (tau - 0.5 * self.t_orbit_ramp)
            az_scale = 1.0
            daz_dt = 0.0

        a_eff = self.Az * az_scale
        xd = cx + self.R * math.cos(theta)
        yd = cy + self.R * math.sin(theta)
        zd = self.z0 + a_eff * math.sin(self.N * theta)

        vxd = -self.R * w_eff * math.sin(theta)
        vyd = self.R * w_eff * math.cos(theta)
        vzd = (
            daz_dt * math.sin(self.N * theta)
            + a_eff * (self.N * w_eff) * math.cos(self.N * theta)
        )

        return (xd, yd, zd), (vxd, vyd, vzd)

    def _publish_planned_path(self):
        now_msg = self.get_clock().now().to_msg()
        path_msg = Path()
        path_msg.header.stamp = now_msg
        path_msg.header.frame_id = 'world'
        total_t = (
            self.t_lift
            + self.t_transit
            + self.t_orbit_ramp
            + (2.0 * math.pi / max(self.w, 0.1))
        )
        for k in range(121):
            t = total_t * k / 120.0
            (xd, yd, zd), _ = self._compute_setpoint(t)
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
        if not self.is_armed:
            return

        if self.start_time is None:
            self.start_time = now

        t = now - self.start_time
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
    node = CircularWavePlanner()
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
