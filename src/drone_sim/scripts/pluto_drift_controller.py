#!/usr/bin/env python3
"""
Pluto Closed-Loop Drift Compensation Controller Node
(Driven by 10ft Overhead Ceiling Camera ArUco Vision Localization + Instant GUI Reset).
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.
"""

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class PlutoDriftController(Node):
    def __init__(self):
        super().__init__('pluto_drift_controller')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('control_rate', 40.0)
        self.num_drones = self.get_parameter('num_drones').value
        self.control_rate = self.get_parameter('control_rate').value

        self.kp_xy = 2.4
        self.kd_xy = 0.85
        self.ki_xy = 0.10
        self.max_i_xy = 0.3

        self.kp_z = 2.0
        self.kd_z = 0.55
        self.ki_z = 0.15
        self.max_i_z = 0.3

        self.kp_yaw = 1.5

        self.integrals = {i: np.zeros(3) for i in range(self.num_drones)}
        self.desired_states = {}
        self.actual_states = {}
        self.last_sim_time = None
        self.idle_until_wall = 0.0

        self.create_subscription(Empty, '/swarm/reset', self.reset_cb, 10)

        self.cmd_publishers = {}
        for i in range(self.num_drones):
            self.create_subscription(
                Odometry,
                f'/drone_{i}/desired_state',
                lambda msg, idx=i: self.desired_state_cb(idx, msg),
                10
            )

            self.create_subscription(
                Odometry,
                f'/aruco/drone_{i}/odometry',
                lambda msg, idx=i: self.actual_state_cb(idx, msg),
                10
            )

            self.cmd_publishers[i] = self.create_publisher(
                Twist,
                f'/drone_{i}/pluto_cmd',
                10
            )

        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)
        self.log_timer = self.create_timer(1.5, self.status_log_callback)

        self.get_logger().info(
            f'Pluto Swarm Drift Controller initialized ({self.control_rate} Hz, ArUco Vision Feedback) for {self.num_drones} drones.'
        )

    def reset_cb(self, _msg: Empty):
        self.integrals = {i: np.zeros(3) for i in range(self.num_drones)}
        self.desired_states.clear()
        self.actual_states.clear()
        self.last_sim_time = None
        self.idle_until_wall = time.time() + 0.55
        zero_cmd = Twist()
        for i in range(self.num_drones):
            self.cmd_publishers[i].publish(zero_cmd)

    def desired_state_cb(self, drone_idx, msg):
        if time.time() < self.idle_until_wall:
            return
        pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        vel = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])
        self.desired_states[drone_idx] = {'pos': pos, 'vel': vel}

    def actual_state_cb(self, drone_idx, msg):
        if time.time() < self.idle_until_wall:
            return
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_sim_time is not None and t_sim < self.last_sim_time - 0.5:
            self.reset_cb(Empty())
            return
        if t_sim > 0.0:
            self.last_sim_time = t_sim

        pos = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z])
        vel = np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z])

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.actual_states[drone_idx] = {'pos': pos, 'vel': vel, 'yaw': yaw}

    def control_loop(self):
        if time.time() < self.idle_until_wall:
            zero_cmd = Twist()
            for i in range(self.num_drones):
                self.cmd_publishers[i].publish(zero_cmd)
            return

        dt = 1.0 / self.control_rate

        for i in range(self.num_drones):
            if i not in self.desired_states or i not in self.actual_states:
                continue

            des = self.desired_states[i]
            act = self.actual_states[i]

            pos_act = act['pos']
            vel_act = act['vel']
            yaw_act = act['yaw']

            e_world = des['pos'] - pos_act

            cos_psi = math.cos(yaw_act)
            sin_psi = math.sin(yaw_act)

            e_x_b =  cos_psi * e_world[0] + sin_psi * e_world[1]
            e_y_b = -sin_psi * e_world[0] + cos_psi * e_world[1]
            e_z_b =  e_world[2]

            v_x_b =  cos_psi * vel_act[0] + sin_psi * vel_act[1]
            v_y_b = -sin_psi * vel_act[0] + cos_psi * vel_act[1]
            v_z_b =  vel_act[2]

            vx_ff_b =  cos_psi * des['vel'][0] + sin_psi * des['vel'][1]
            vy_ff_b = -sin_psi * des['vel'][0] + cos_psi * des['vel'][1]
            vz_ff   =  des['vel'][2]

            is_airborne = pos_act[2] > 0.16

            if is_airborne:
                self.integrals[i][0] = np.clip(self.integrals[i][0] + e_x_b * dt, -self.max_i_xy, self.max_i_xy)
                self.integrals[i][1] = np.clip(self.integrals[i][1] + e_y_b * dt, -self.max_i_xy, self.max_i_xy)
                self.integrals[i][2] = np.clip(self.integrals[i][2] + e_z_b * dt, -self.max_i_z, self.max_i_z)

                cmd_vx = (
                    vx_ff_b
                    + self.kp_xy * e_x_b
                    + self.kd_xy * (vx_ff_b - v_x_b)
                    + self.ki_xy * self.integrals[i][0]
                )
                cmd_vy = (
                    vy_ff_b
                    + self.kp_xy * e_y_b
                    + self.kd_xy * (vy_ff_b - v_y_b)
                    + self.ki_xy * self.integrals[i][1]
                )
                cmd_yaw_rate = -self.kp_yaw * yaw_act
            else:
                self.integrals[i] = np.zeros(3)
                cmd_vx = 0.0
                cmd_vy = 0.0
                cmd_yaw_rate = 0.0

            cmd_vz = (
                vz_ff
                + self.kp_z * e_z_b
                + self.kd_z * (vz_ff - v_z_b)
                + self.ki_z * self.integrals[i][2]
            )

            cmd_vx = float(np.clip(cmd_vx, -0.90, 0.90))
            cmd_vy = float(np.clip(cmd_vy, -0.90, 0.90))
            cmd_vz = float(np.clip(cmd_vz, -0.90, 0.90))
            cmd_yaw_rate = float(np.clip(cmd_yaw_rate, -0.8, 0.8))

            cmd_msg = Twist()
            cmd_msg.linear.x = cmd_vx
            cmd_msg.linear.y = -cmd_vy
            cmd_msg.linear.z = cmd_vz
            cmd_msg.angular.z = cmd_yaw_rate

            self.cmd_publishers[i].publish(cmd_msg)

    def status_log_callback(self):
        if len(self.actual_states) < self.num_drones or len(self.desired_states) < self.num_drones:
            return

        reports = []
        for i in range(self.num_drones):
            act = self.actual_states[i]['pos']
            des = self.desired_states[i]['pos']
            h_err = math.hypot(des[0] - act[0], des[1] - act[1]) * 100.0
            reports.append(f'D{i}: pos=({act[0]:.2f},{act[1]:.2f},{act[2]:.2f}m) err={h_err:.1f}cm')

        self.get_logger().info(f'Swarm Status: {" | ".join(reports)}')


def main(args=None):
    rclpy.init(args=args)
    node = PlutoDriftController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
