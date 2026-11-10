#!/usr/bin/env python3
"""
Virtual Structure Swarm Trajectory Generator Node
(Scattered Ground Spawn -> Vertical Takeoff -> Y-Axis Line Formation -> Rope Wave).
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.

Supports live GUI restarts via `/swarm/reset` or Gazebo simulation clock resets!
"""

import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Vector3, Quaternion


def quintic_scaling(tau: float):
    tau = min(1.0, max(0.0, tau))
    s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
    ds = 30.0 * (tau ** 2) - 60.0 * (tau ** 3) + 30.0 * (tau ** 4)
    return s, ds


class VirtualStructureGenerator(Node):
    def __init__(self):
        super().__init__('virtual_structure_generator')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('spacing', 1.0)
        self.declare_parameter('z_hover', 1.0)
        self.declare_parameter('wave_amplitude', 0.28)
        self.declare_parameter('wave_freq', 0.20)
        self.declare_parameter('t_takeoff', 3.0)
        self.declare_parameter('t_formation', 3.5)
        self.declare_parameter('t_settle', 1.5)
        self.declare_parameter('publish_rate', 25.0)

        self.num_drones = self.get_parameter('num_drones').value
        self.spacing = self.get_parameter('spacing').value
        self.z_hover = self.get_parameter('z_hover').value
        self.wave_amplitude = self.get_parameter('wave_amplitude').value
        self.wave_freq = self.get_parameter('wave_freq').value
        self.t_takeoff = self.get_parameter('t_takeoff').value
        self.t_formation = self.get_parameter('t_formation').value
        self.t_settle = self.get_parameter('t_settle').value
        self.publish_rate = self.get_parameter('publish_rate').value

        self.omega = 2.0 * math.pi * self.wave_freq

        y_start = -((self.num_drones - 1) * self.spacing) / 2.0
        self.line_stations_x = [0.0 for _ in range(self.num_drones)]
        self.line_stations_y = [y_start + r * self.spacing for r in range(self.num_drones)]
        self.station_phases = [r * (math.pi / 2.0) for r in range(self.num_drones)]

        self.initial_poses = {}
        self.latest_poses = {}
        self.target_x = {}
        self.target_y = {}
        self.target_phase = {}
        self.initialized_swarm = False
        self.current_stage = None
        self.start_sim_time = None
        self.latest_sim_time = None
        self.latest_stamp_msg = None
        self.ignore_odom_until_wall = 0.0

        self.create_subscription(Empty, '/swarm/reset', self.reset_cb, 10)

        self.odom_subs = {}
        self.publishers_dict = {}
        for i in range(self.num_drones):
            self.odom_subs[i] = self.create_subscription(
                Odometry,
                f'/aruco/drone_{i}/odometry',
                lambda msg, idx=i: self.aruco_odom_cb(idx, msg),
                10
            )
            self.publishers_dict[i] = self.create_publisher(
                Odometry,
                f'/drone_{i}/desired_state',
                10
            )

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)
        self.get_logger().info(
            f'Virtual Structure Node started. Waiting for 10ft Overhead ArUco initial detections of {self.num_drones} scattered drones...'
        )

    def reset_cb(self, _msg: Empty):
        self.initial_poses.clear()
        self.latest_poses.clear()
        self.target_x.clear()
        self.target_y.clear()
        self.target_phase.clear()
        self.initialized_swarm = False
        self.current_stage = None
        self.start_sim_time = None
        self.latest_sim_time = None
        self.ignore_odom_until_wall = time.time() + 0.55
        self.get_logger().info('Swarm Reset received! Waiting 0.5s for ground settle before re-capturing scattered poses...')

    def aruco_odom_cb(self, drone_idx: int, msg: Odometry):
        if time.time() < self.ignore_odom_until_wall:
            return

        p = msg.pose.pose.position
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.latest_sim_time is not None and t_sim < self.latest_sim_time - 0.5:
            self.reset_cb(Empty())
            return

        if t_sim > 0.0:
            self.latest_sim_time = t_sim
            self.latest_stamp_msg = msg.header.stamp

        self.latest_poses[drone_idx] = (p.x, p.y, p.z)

        if drone_idx not in self.initial_poses and p.z < 0.35:
            self.initial_poses[drone_idx] = (p.x, p.y, max(0.08, p.z))
            if len(self.initial_poses) == self.num_drones and not self.initialized_swarm and self.latest_sim_time is not None:
                self._assign_line_stations()

    def _assign_line_stations(self):
        sorted_drones = sorted(range(self.num_drones), key=lambda idx: self.initial_poses[idx][1])
        assignment_summary = []
        for rank, drone_idx in enumerate(sorted_drones):
            self.target_x[drone_idx] = self.line_stations_x[rank]
            self.target_y[drone_idx] = self.line_stations_y[rank]
            self.target_phase[drone_idx] = self.station_phases[rank]
            x0, y0, _ = self.initial_poses[drone_idx]
            assignment_summary.append(
                f'drone_{drone_idx}: start=({x0:.2f}, {y0:.2f}) -> line_station=(0.00, {self.target_y[drone_idx]:.2f})'
            )

        self.start_sim_time = self.latest_sim_time
        self.initialized_swarm = True
        self.get_logger().info(
            'Initial scattered poses locked via 10ft ArUco Vision! Optimal Y-Axis Line Assignment:\n  ' +
            '\n  '.join(assignment_summary)
        )

    def _log_stage_transition(self, stage_name: str, description: str):
        if self.current_stage != stage_name:
            self.current_stage = stage_name
            self.get_logger().info(f'>>> [MISSION STAGE: {stage_name}] {description}')

    def timer_callback(self):
        if not self.initialized_swarm or self.start_sim_time is None or self.latest_sim_time is None:
            return

        t = max(0.0, self.latest_sim_time - self.start_sim_time)

        t1_end = self.t_takeoff
        t2_end = t1_end + self.t_formation
        t3_end = t2_end + self.t_settle

        if t < t1_end:
            self._log_stage_transition(
                '1/4 VERTICAL TAKEOFF',
                f'Rising vertically from scattered ground spots to z_hover={self.z_hover:.2f}m ({self.t_takeoff:.1f}s sim-time)'
            )
        elif t < t2_end:
            self._log_stage_transition(
                '2/4 LINE FORMATION CONVERGENCE',
                f'Converging from scattered spots into collinear Y-axis line X=0.0 ({self.t_formation:.1f}s sim-time)'
            )
        elif t < t3_end:
            self._log_stage_transition(
                '3/4 LINE STABILIZATION HOLD',
                f'Locking & stabilizing 4-drone Y-axis line formation before wave ({self.t_settle:.1f}s sim-time)'
            )
        else:
            self._log_stage_transition(
                '4/4 TRANSVERSE ROPE WAVE',
                f'Executing synchronized particle-on-a-rope wave (Amp={self.wave_amplitude}m, Freq={self.wave_freq}Hz)'
            )

        stamp_out = self.latest_stamp_msg if self.latest_stamp_msg is not None else self.get_clock().now().to_msg()

        for i in range(self.num_drones):
            x0, y0, z0 = self.initial_poses[i]
            x_line = self.target_x[i]
            y_line = self.target_y[i]
            phase_i = self.target_phase[i]

            if t < t1_end:
                tau = t / self.t_takeoff
                s, ds = quintic_scaling(tau)
                x_des = x0
                y_des = y0
                z_des = z0 + (self.z_hover - z0) * s
                vx_des = 0.0
                vy_des = 0.0
                vz_des = (self.z_hover - z0) * (ds / self.t_takeoff)

            elif t < t2_end:
                tau = (t - t1_end) / self.t_formation
                s, ds = quintic_scaling(tau)
                dx = x_line - x0
                dy = y_line - y0

                x_des = x0 + dx * s
                y_des = y0 + dy * s
                z_des = self.z_hover

                vx_des = dx * (ds / self.t_formation)
                vy_des = dy * (ds / self.t_formation)
                vz_des = 0.0

            elif t < t3_end:
                x_des = x_line
                y_des = y_line
                z_des = self.z_hover
                vx_des = 0.0
                vy_des = 0.0
                vz_des = 0.0

            else:
                t_in_wave = t - t3_end
                t_ramp = 2.5
                ramp_scale = min(1.0, t_in_wave / t_ramp)

                x_des = x_line
                y_des = y_line
                vx_des = 0.0
                vy_des = 0.0

                phase = self.omega * t_in_wave - phase_i
                z_des = self.z_hover + ramp_scale * self.wave_amplitude * math.sin(phase)
                vz_des = ramp_scale * self.wave_amplitude * self.omega * math.cos(phase)

            msg = Odometry()
            msg.header.stamp = stamp_out
            msg.header.frame_id = 'world'
            msg.child_frame_id = f'drone_{i}/base_link'

            msg.pose.pose.position = Point(x=float(x_des), y=float(y_des), z=float(z_des))
            msg.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

            msg.twist.twist.linear = Vector3(x=float(vx_des), y=float(vy_des), z=float(vz_des))
            msg.twist.twist.angular = Vector3(x=0.0, y=0.0, z=0.0)

            self.publishers_dict[i].publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualStructureGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
