import time

import rclpy
from rclpy.node import Node
from custom_msgs.msg import PlutoMsg


class TestFlightSequence(Node):

    def __init__(self):
        super().__init__('test_flight_sequence')

        self.declare_parameter('drone_id', 1)
        self.drone_id = self.get_parameter('drone_id').value

        topic = f'/d{self.drone_id}_drone_command'

        self.publisher = self.create_publisher(
            PlutoMsg,
            topic,
            10
        )

        # Sequence: (phase, duration in seconds)
        self.steps = [
            ('BOX_ARM', 1.0),
            ('TAKEOFF', 0.2),
            ('HOVER', 3.0),
            ('YAW', 1.0),
            ('YAW_NEUTRAL', 2.0),
            ('LAND', 0.2),
            ('END', 3.0),
        ]

        self.phase_index = 0
        self.phase_start = None
        self.phase_sent = False

        self.wait_start = time.monotonic()

        self.timer = self.create_timer(
            0.1,
            self.execute_sequence
        )

        self.get_logger().info(
            f'Test sequence created for Drone {self.drone_id}'
        )

        self.get_logger().info(f'Publishing to {topic}')

    def make_command(self, phase):

        msg = PlutoMsg()

        # Neutral defaults
        msg.rc_roll = 1500
        msg.rc_pitch = 1500
        msg.rc_yaw = 1500
        msg.rc_throttle = 1500

        msg.rc_aux1 = 1500
        msg.rc_aux2 = 1500
        msg.rc_aux3 = 1500
        msg.rc_aux4 = 1500

        msg.pluto_index = 0
        msg.command_type = 0

        msg.trim_roll = 0
        msg.trim_pitch = 0

        msg.is_auto_pilot_on = False

        if phase == 'DISARM':
            msg.rc_throttle = 1300
            msg.rc_aux4 = 1200

        elif phase == 'BOX_ARM':
            msg.rc_throttle = 1500
            msg.rc_aux4 = 1500

        elif phase == 'TAKEOFF':
            if not self.phase_sent:
                msg.command_type = 1

        elif phase == 'HOVER':
            msg.rc_throttle = 1500

        elif phase == 'YAW':
            msg.rc_yaw = 1650

        elif phase == 'YAW_NEUTRAL':
            msg.rc_yaw = 1500

        elif phase == 'LAND':
            if not self.phase_sent:
                msg.command_type = 2

        elif phase == 'END':
            pass

        return msg

    def execute_sequence(self):

        # Wait until PlutoNode subscribes to this topic.
        if self.publisher.get_subscription_count() == 0:

            if time.monotonic() - self.wait_start > 15:

                self.get_logger().error(
                    'No subscriber found. Is PlutoNode running?'
                )

                self.timer.cancel()
                return

            return

        now = time.monotonic()

        if self.phase_index >= len(self.steps):

            self.get_logger().info(
                'Test sequence completed!'
            )

            self.timer.cancel()
            return

        phase, duration = self.steps[self.phase_index]

        if self.phase_start is None:

            self.phase_start = now
            self.phase_sent = False

            self.get_logger().info(
                f'Drone {self.drone_id}: {phase}'
            )

        msg = self.make_command(phase)

        self.publisher.publish(msg)

        self.phase_sent = True

        if now - self.phase_start >= duration:

            self.phase_index += 1
            self.phase_start = None
            self.phase_sent = False


def main(args=None):

    rclpy.init(args=args)

    node = TestFlightSequence()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()