import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class X3PositionController(Node):

    def __init__(self):
        super().__init__('x3_position_controller')

        self.cmd_pub = self.create_publisher(
            Twist, '/X3/cmd_vel', 10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/X3/odom',
            self.odom_callback,
            10
        )

        # Position information
        self.x = None
        self.y = None
        self.z = None

        self.target_x = None
        self.target_y = None
        self.target_z = None

        # Controller parameters
        self.kp = 0.5
        self.max_speed = 0.15
        self.tolerance = 0.05

        self.start_time = time.monotonic()
        self.last_odom_time = None
        self.finished = False

        self.timer = self.create_timer(
            0.1, self.control_loop
        )

        self.get_logger().info(
            "Waiting for X3 odometry..."
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

        self.last_odom_time = time.monotonic()

        # Capture starting position only once
        if self.target_x is None:

            self.target_x = self.x + 0.30
            self.target_y = self.y
            self.target_z = self.z

            self.get_logger().info(
                f"Starting position: "
                f"X={self.x:.3f}, Y={self.y:.3f}, Z={self.z:.3f}"
            )

            self.get_logger().info(
                f"Target position: "
                f"X={self.target_x:.3f}, "
                f"Y={self.target_y:.3f}, "
                f"Z={self.target_z:.3f}"
            )

    def stop_drone(self):

        msg = Twist()
        self.cmd_pub.publish(msg)

    def control_loop(self):

        if self.finished:
            return

        if self.x is None:
            return

        # Safety: stop if odometry becomes stale
        if time.monotonic() - self.last_odom_time > 0.5:
            self.stop_drone()
            self.get_logger().error(
                "Odometry lost! Stopping."
            )
            self.finish()
            return

        # Safety: movement timeout
        if time.monotonic() - self.start_time > 20.0:
            self.stop_drone()
            self.get_logger().error(
                "Timeout! Stopping."
            )
            self.finish()
            return

        # Calculate position error
        error_x = self.target_x - self.x

        # Check if target is reached
        if abs(error_x) < self.tolerance:

            self.stop_drone()

            self.get_logger().info(
                f"TARGET REACHED! Final X={self.x:.3f}"
            )

            self.finish()
            return

        # Proportional controller
        velocity_x = self.kp * error_x

        # Limit maximum velocity
        velocity_x = max(
            -self.max_speed,
            min(self.max_speed, velocity_x)
        )

        # Publish velocity command
        msg = Twist()
        msg.linear.x = velocity_x

        self.cmd_pub.publish(msg)

        self.get_logger().info(
            f"X={self.x:.3f} | "
            f"Target={self.target_x:.3f} | "
            f"Error={error_x:.3f} | "
            f"Velocity={velocity_x:.3f}",
            throttle_duration_sec=1.0
        )

    def finish(self):
        self.finished = True
        self.stop_drone()
        self.timer.cancel()


def main():

    rclpy.init()

    node = X3PositionController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_drone()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
