import time
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class X3TrajectoryTracker(Node):

    def __init__(self):
        super().__init__('x3_trajectory_tracker')

        # ROS 2 publisher and subscriber
        self.cmd_pub = self.create_publisher(
            Twist, '/X3/cmd_vel', 10
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/X3/odom', self.odom_callback, 10
        )

        # Actual drone position
        self.x = None
        self.y = None
        self.z = None

        self.last_odom_time = None

        # Starting position
        self.x0 = None
        self.y0 = None
        self.z0 = None

        # Trajectory parameters
        self.amplitude = 0.15
        self.omega = 0.5

        # Controller parameters
        self.kp = 0.5
        self.max_speed = 0.15
        self.tolerance = 0.05

        self.start_time = None
        self.duration = 15.0

        self.finished = False

        # Run controller at 10 Hz
        self.timer = self.create_timer(
            0.1, self.control_loop
        )

        self.get_logger().info(
            "Trajectory Tracker Started. Waiting for odometry..."
        )

    def odom_callback(self, msg):

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.z = msg.pose.pose.position.z

        self.last_odom_time = time.monotonic()

        # Save initial position only once
        if self.x0 is None:

            self.x0 = self.x
            self.y0 = self.y
            self.z0 = self.z

            self.start_time = time.monotonic()

            self.get_logger().info(
                f"Starting position: "
                f"X={self.x0:.3f}, "
                f"Y={self.y0:.3f}, "
                f"Z={self.z0:.3f}"
            )

    def stop_drone(self):

        msg = Twist()
        self.cmd_pub.publish(msg)

    def finish(self):

        if not self.finished:
            self.finished = True
            self.stop_drone()
            self.timer.cancel()

            self.get_logger().info(
                "Trajectory tracking completed."
            )

    def control_loop(self):

        if self.finished:
            return

        if self.x is None:
            return

        # Safety: check odometry freshness
        if time.monotonic() - self.last_odom_time > 0.5:

            self.get_logger().error(
                "Odometry lost! Stopping."
            )

            self.finish()
            return

        t = time.monotonic() - self.start_time

        # End trajectory after 15 seconds
        if t >= self.duration:

            self.finish()
            return

        # Desired trajectory
        desired_x = (
            self.x0
            + self.amplitude * math.sin(self.omega * t)
        )

        desired_y = self.y0
        desired_z = self.z0

        # Desired velocity (feedforward)
        desired_vx = (
            self.amplitude
            * self.omega
            * math.cos(self.omega * t)
        )

        desired_vy = 0.0
        desired_vz = 0.0

        # Position errors (feedback)
        error_x = desired_x - self.x
        error_y = desired_y - self.y
        error_z = desired_z - self.z

        # Feedforward + feedback controller
        vx = desired_vx + self.kp * error_x
        vy = desired_vy + self.kp * error_y
        vz = desired_vz + self.kp * error_z

        # Limit commanded velocities
        vx = max(-self.max_speed, min(self.max_speed, vx))
        vy = max(-self.max_speed, min(self.max_speed, vy))
        vz = max(-self.max_speed, min(self.max_speed, vz))

        # Publish velocity command
        msg = Twist()

        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz

        self.cmd_pub.publish(msg)

        self.get_logger().info(
            f"Time={t:.1f}s | "
            f"Actual X={self.x:.3f} | "
            f"Desired X={desired_x:.3f} | "
            f"Error={error_x:.3f} | "
            f"Velocity X={vx:.3f}",
            throttle_duration_sec=1.0
        )


def main():

    rclpy.init()

    node = X3TrajectoryTracker()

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
