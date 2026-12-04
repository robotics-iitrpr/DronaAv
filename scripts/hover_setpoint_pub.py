#!/usr/bin/env python3
"""
Publish hover trajectory setpoints to Pluto drones via ROS 2.

Usage:
    cd /home/speedybyte/DronaAv
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 scripts/hover_setpoint_pub.py

Edit the DRONE_SETPOINTS dict below to change positions:
- Line formation (hover): d1 at (-0.5, 0, 1.0), d2 at (+0.5, 0, 1.0)
- Line motion: update x over time to translate
- Circular trajectory: update x/y in a circle
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, Vector3
from std_msgs.msg import Header
import math
import time


# --- EDIT THESE: {drone_id: (x, y, z)} for hover positions ---
# Line formation (hover): two drones side by side
DRONE_SETPOINTS = {
    1: (-0.5, 0.0, 1.0),   # d1: left side
    2: (+0.5, 0.0, 1.0),   # d2: right side
}

# For line motion, uncomment below and set update=True:
# DRONE_SETPOINTS = {
#     1: (-0.5, 0.0, 1.0),
#     2: (+0.5, 0.0, 1.0),
# }

UPDATE_POSITIONS = False   # Set True to move drones over time
CIRCLE_RADIUS = 0.5        # meters
CIRCLE_SPEED = 0.5         # rad/s


class HoverSetpointPublisher(Node):
    def __init__(self):
        super().__init__('hover_setpoint_pub')

        self.drone_ids = sorted(DRONE_SETPOINTS.keys())
        self.pubs = {}
        for did in self.drone_ids:
            topic = f'/d{did}_trajectory_setpoint'
            self.pubs[did] = self.create_publisher(Odometry, topic, 10)
            self.get_logger().info(f'Publishing setpoints to {topic}')

        self.start_time = time.monotonic()
        self.timer = self.create_timer(0.1, self.publish)  # 10 Hz
        self.get_logger().info('Hover setpoint publisher started (10 Hz)')

    def publish(self):
        now = self.get_clock().now().to_msg()
        elapsed = time.monotonic() - self.start_time

        for did in self.drone_ids:
            x, y, z = DRONE_SETPOINTS[did]

            if UPDATE_POSITIONS:
                # Circular motion around center
                angle = CIRCLE_SPEED * elapsed
                x = CIRCLE_RADIUS * math.cos(angle)
                y = CIRCLE_RADIUS * math.sin(angle)
                z = 1.0

            msg = Odometry()
            msg.header = Header(stamp=now, frame_id='world')
            msg.pose.pose = Pose(
                position=Point(x=x, y=y, z=z),
                orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            )
            msg.twist.twist = Twist(
                linear=Vector3(x=0.0, y=0.0, z=0.0),
                angular=Vector3()
            )
            self.pubs[did].publish(msg)


def main():
    rclpy.init()
    node = HoverSetpointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
