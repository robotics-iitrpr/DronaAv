import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class X3TakeoffTest(Node):

    def __init__(self):
        super().__init__('x3_takeoff_test')

        self.cmd_pub = self.create_publisher(
            Twist,
            '/X3/cmd_vel',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/X3/odom',
            self.odom_callback,
            10
        )

        self.current_z = None
        self.start_time = self.get_clock().now()

        self.timer = self.create_timer(
            0.1,
            self.control
        )

        self.get_logger().info("X3 takeoff test started")

    def odom_callback(self, msg):

        self.current_z = msg.pose.pose.position.z

    def control(self):

        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1e9

        msg = Twist()

        # Initial short vertical movement
        if elapsed < 2.0:

            msg.linear.z = 0.2

            self.get_logger().info(
                f"Ascending | Altitude: {self.current_z}",
                throttle_duration_sec=1.0
            )

        else:

            msg.linear.z = 0.0

            self.cmd_pub.publish(msg)

            self.get_logger().info(
                f"Vertical command stopped | Altitude: {self.current_z}"
            )

            self.timer.cancel()
            return

        self.cmd_pub.publish(msg)


def main():

    rclpy.init()

    node = X3TakeoffTest()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        stop = Twist()
        node.cmd_pub.publish(stop)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
