import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class X3PositionController(Node):

    def __init__(self):

        super().__init__('x3_3d_position_controller')

        # Publisher
        self.cmd_pub = self.create_publisher(
            Twist,
            '/X3/cmd_vel',
            10
        )

        # Odometry subscriber
        self.odom_sub = self.create_subscription(
            Odometry,
            '/X3/odom',
            self.odom_callback,
            10
        )

        # Actual position
        self.x = None
        self.y = None
        self.z = None

        self.last_odom_time = None

        # Controller parameters
        self.kp = 0.5
        self.max_speed = 0.15
        self.tolerance = 0.05

        # Target will be set after receiving odometry
        self.target_x = None
        self.target_y = None
        self.target_z = None

        self.start_time = time.monotonic()
        self.finished = False

        # Control loop: 10 Hz
        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info(
            "3D Position Controller Started"
        )

    # Receive actual drone position
    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

        self.last_odom_time = time.monotonic()

        # Set target only once
        if self.target_x is None:

            self.target_x = self.x + 0.30
            self.target_y = self.y + 0.20
            self.target_z = self.z + 0.20

            self.get_logger().info(
                f"Starting position: "
                f"X={self.x:.3f}, "
                f"Y={self.y:.3f}, "
                f"Z={self.z:.3f}"
            )

            self.get_logger().info(
                f"Target position: "
                f"X={self.target_x:.3f}, "
                f"Y={self.target_y:.3f}, "
                f"Z={self.target_z:.3f}"
            )

    # Publish stop command
    def stop_drone(self):

        msg = Twist()
        self.cmd_pub.publish(msg)

    # Finish controller
    def finish(self):

        self.finished = True
        self.stop_drone()
        self.timer.cancel()

    # Main control loop
    def control_loop(self):

        if self.finished:
            return

        if self.x is None:
            return

        # Safety 1: odometry timeout
        if time.monotonic() - self.last_odom_time > 0.5:

            self.get_logger().error(
                "Odometry lost! Stopping drone."
            )

            self.finish()
            return

        # Safety 2: movement timeout
        if time.monotonic() - self.start_time > 30.0:

            self.get_logger().error(
                "Movement timeout! Stopping drone."
            )

            self.finish()
            return

        # Calculate position errors
        error_x = self.target_x - self.x
        error_y = self.target_y - self.y
        error_z = self.target_z - self.z

        # Check whether all targets are reached
        if (
            abs(error_x) < self.tolerance
            and abs(error_y) < self.tolerance
            and abs(error_z) < self.tolerance
        ):

            self.get_logger().info(
                "3D TARGET REACHED!"
            )

            self.get_logger().info(
                f"Final position: "
                f"X={self.x:.3f}, "
                f"Y={self.y:.3f}, "
                f"Z={self.z:.3f}"
            )

            self.finish()
            return

        # P controller
        vx = self.kp * error_x
        vy = self.kp * error_y
        vz = self.kp * error_z

        # Limit each velocity
        vx = max(-self.max_speed, min(self.max_speed, vx))
        vy = max(-self.max_speed, min(self.max_speed, vy))
        vz = max(-self.max_speed, min(self.max_speed, vz))

        # Publish velocity
        msg = Twist()

        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz

        self.cmd_pub.publish(msg)

        self.get_logger().info(
            f"Position: ({self.x:.2f}, {self.y:.2f}, {self.z:.2f}) | "
            f"Error: ({error_x:.2f}, {error_y:.2f}, {error_z:.2f}) | "
            f"Velocity: ({vx:.2f}, {vy:.2f}, {vz:.2f})",
            throttle_duration_sec=1.0
        )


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
