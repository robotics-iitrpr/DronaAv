import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time


class X3VelocityController(Node):

    def __init__(self):
        super().__init__('x3_velocity_controller')

        # Publisher for velocity commands
        self.publisher = self.create_publisher(
            Twist,
            '/X3/cmd_vel',
            10
        )

        # Publish commands at 10 Hz
        self.timer = self.create_timer(0.1, self.control_drone)

        self.start_time = time.monotonic()
        self.phase = 0

        self.get_logger().info("X3 Python controller started!")

    def control_drone(self):

        elapsed = time.monotonic() - self.start_time

        msg = Twist()

        # Phase 1: Move forward for 3 seconds
        if elapsed < 3.0:
            msg.linear.x = 0.3
            msg.linear.y = 0.0
            msg.linear.z = 0.0

            self.get_logger().info(
                "Moving forward",
                throttle_duration_sec=1.0
            )

        # Phase 2: Stop
        else:
            msg.linear.x = 0.0
            msg.linear.y = 0.0
            msg.linear.z = 0.0

            msg.angular.z = 0.0

            if self.phase == 0:
                self.get_logger().info("Stopping drone")
                self.phase = 1

        self.publisher.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = X3VelocityController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        # Send zero velocity before shutting down
        stop_msg = Twist()
        node.publisher.publish(stop_msg)

        time.sleep(0.2)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
