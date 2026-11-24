#!/usr/bin/env python3
"""Roll / pitch / yaw / throttle offboard control for PX4 SITL (gz_x500) from ROS 2 Humble.

Run with the Micro XRCE-DDS agent and `make px4_sitl gz_x500` already running.

Change the command live from another terminal (use floats, e.g. 0.6 not 1):
    ros2 param set /rpyt_controller throttle 0.6
    ros2 param set /rpyt_controller roll_deg 5.0
    ros2 param set /rpyt_controller pitch_deg -5.0
    ros2 param set /rpyt_controller yaw_deg 90.0

Roll/pitch are angles in degrees, yaw is an absolute heading in degrees
(0 = north, NED frame), throttle is 0.0 - 1.0.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import OffboardControlMode, VehicleAttitudeSetpoint, VehicleCommand

# If `ros2 topic list | grep fmu/in` shows different names (for example a
# version suffix such as _v1), edit them here.
TOPIC_MODE = "/fmu/in/offboard_control_mode"
TOPIC_ATT = "/fmu/in/vehicle_attitude_setpoint_v1"
TOPIC_CMD = "/fmu/in/vehicle_command_v1"

RATE_HZ = 20.0
# Offboard mode must see a setpoint stream for more than 1 s before the switch.
SWITCH_AFTER_CYCLES = int(1.5 * RATE_HZ)


def euler_to_quat(roll, pitch, yaw):
    """ZYX Euler angles (rad) -> quaternion [w, x, y, z] (body FRD -> world NED)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


class RPYTController(Node):
    def __init__(self):
        super().__init__("rpyt_controller")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.mode_pub = self.create_publisher(OffboardControlMode, TOPIC_MODE, qos)
        self.att_pub = self.create_publisher(VehicleAttitudeSetpoint, TOPIC_ATT, qos)
        self.cmd_pub = self.create_publisher(VehicleCommand, TOPIC_CMD, qos)

        self.declare_parameter("roll_deg", 0.0)
        self.declare_parameter("pitch_deg", 0.0)
        self.declare_parameter("yaw_deg", 0.0)
        self.declare_parameter("throttle", 0.0)
        self.declare_parameter("auto_arm", True)

        self.cycles = 0
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info("Streaming setpoints; will switch to offboard and arm in ~1.5 s")

    def now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = command
        msg.param1 = float(p1)
        msg.param2 = float(p2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)

    def tick(self):
        ts = self.now_us()

        # Heartbeat + tells PX4 we are controlling at the attitude level.
        mode = OffboardControlMode()
        mode.timestamp = ts
        mode.position = False
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = True
        mode.body_rate = False
        self.mode_pub.publish(mode)

        roll = math.radians(self.get_parameter("roll_deg").value)
        pitch = math.radians(self.get_parameter("pitch_deg").value)
        yaw = math.radians(self.get_parameter("yaw_deg").value)
        thrust = min(max(float(self.get_parameter("throttle").value), 0.0), 1.0)

        sp = VehicleAttitudeSetpoint()
        sp.timestamp = ts
        sp.q_d = [float(v) for v in euler_to_quat(roll, pitch, yaw)]
        # Body FRD frame: negative z is "up", so thrust is -throttle.
        sp.thrust_body = [0.0, 0.0, -thrust]
        self.att_pub.publish(sp)

        self.cycles += 1
        if self.cycles == SWITCH_AFTER_CYCLES and self.get_parameter("auto_arm").value:
            # DO_SET_MODE: param1 = 1 (custom mode), param2 = 6 (offboard)
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            # ARM_DISARM: param1 = 1 (arm)
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            self.get_logger().info("Sent offboard-mode + arm commands")


def main():
    rclpy.init()
    node = RPYTController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
