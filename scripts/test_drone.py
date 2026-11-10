import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DroneTest(Node):

    def __init__(self, drone_id):
        super().__init__('drone_test')

        topic = f'/X3_{drone_id}/cmd_vel'

        self.publisher = self.create_publisher(
            Twist, topic, 10
        )

        self.get_logger().info(f'Publishing to {topic}')

    def move(self, velocity, duration):
        msg = Twist()
        msg.linear.x = velocity

        start = time.time()

        while time.time() - start < duration:
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

        self.stop()

    def stop(self):
        msg = Twist()

        for _ in range(20):
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    if len(sys.argv) != 2:
        print("Usage: python3 test_drone.py <drone_id>")
        return

    drone_id = int(sys.argv[1])

    if drone_id not in (1, 2, 3, 4):
        print("Drone ID must be between 1 and 4")
        return

    rclpy.init()

    node = DroneTest(drone_id)

    time.sleep(1)

    node.get_logger().info("Moving forward for 2 seconds")

    node.move(0.15, 2.0)

    node.get_logger().info("Drone stopped")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
