#!/usr/bin/env python3
"""
Pluto-to-Gazebo Command Adapter Node.
Part of Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Solution.

Translates high-level Pluto micro-drone flight commands (Roll, Pitch, Yaw rate, Throttle):
Subscribed on: `/drone_{i}/pluto_cmd` (geometry_msgs/msg/Twist)
- linear.x: Pitch demand (forward tilt / velocity)
- linear.y: Roll demand (lateral tilt / velocity)
- linear.z: Throttle demand (vertical velocity)
- angular.z: Yaw rate demand

Into the Twist format accepted by Gazebo's MulticopterVelocityControl system:
Published on: `/drone_{i}/gazebo/command/twist` (geometry_msgs/msg/Twist)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class PlutoToGazeboAdapter(Node):
    def __init__(self):
        super().__init__('pluto_to_gazebo_adapter')

        self.declare_parameter('num_drones', 4)
        self.num_drones = max(10, int(self.get_parameter('num_drones').value))

        self.gz_publishers = {}
        for i in range(self.num_drones):
            gz_topic = f'/drone_{i}/gazebo/command/twist'
            self.gz_publishers[i] = self.create_publisher(Twist, gz_topic, 10)

            pluto_topic = f'/drone_{i}/pluto_cmd'
            self.create_subscription(
                Twist,
                pluto_topic,
                lambda msg, idx=i: self.pluto_cmd_callback(idx, msg),
                10
            )

        self.get_logger().info(
            f'Pluto-to-Gazebo Command Adapter running for {self.num_drones} drones.'
        )

    def pluto_cmd_callback(self, drone_idx, msg):
        # Convert Pluto attitude variables into Gazebo body velocity
        # Pitch demand maps to forward vx
        # Roll demand maps to lateral vy (inverted)
        # Throttle demand maps to vertical vz
        # Yaw demand maps to yaw rate wz
        vx = msg.linear.x
        vy = -msg.linear.y
        vz = msg.linear.z
        wz = msg.angular.z

        gz_twist = Twist()
        gz_twist.linear.x = float(vx)
        gz_twist.linear.y = float(vy)
        gz_twist.linear.z = float(vz)
        gz_twist.angular.z = float(wz)

        self.gz_publishers[drone_idx].publish(gz_twist)


def main(args=None):
    rclpy.init(args=args)
    node = PlutoToGazeboAdapter()
    ext_exc = getattr(rclpy.executors, 'ExternalShutdownException', KeyboardInterrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ext_exc):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
