import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16

import tty
import termios
import select


class KeyCommand(Node):

    def __init__(self):
        super().__init__('key_command')

        self.declare_parameter('drone_id', 1)
        self.drone_id = self.get_parameter('drone_id').value

        input_key_topic = f'/d{self.drone_id}_input_key'
        self.pub = self.create_publisher(Int16, input_key_topic, 1)

        self.keyboard_control = {
            'w': 50,
            's': 60,
            ' ': 70,
            'r': 80,
            't': 90,
            'p': 100,
            'n': 120,
            'q': 130,
            'e': 140,
            'a': 150,
            'd': 160,
            '+': 15,
            'Key.up': 10,
            'Key.down': 110,
            'Key.left': 30,
            'Key.right': 40,
        }

    def read_key(self, terminal):

        key = terminal.read(1)

        if key == '\x1b':
            if select.select([terminal], [], [], 0.05)[0]:
                second = terminal.read(1)

                if second == '[':
                    third = terminal.read(1)

                    return {
                        'A': 'Key.up',
                        'B': 'Key.down',
                        'C': 'Key.right',
                        'D': 'Key.left',
                    }.get(third)

            return None

        return key

    def run(self):

        try:
            terminal = open('/dev/tty', 'r')
        except OSError as e:
            self.get_logger().error(f'Cannot access terminal: {e}')
            return

        fd = terminal.fileno()
        old_settings = termios.tcgetattr(fd)

        try:
            tty.setraw(fd)

            self.get_logger().info(
                f'Controlling Drone {self.drone_id}. '
                'Only this terminal receives keyboard input.'
            )

            while rclpy.ok():

                key = self.read_key(terminal)

                if key == '\x03':
                    break

                if key is None or key not in self.keyboard_control:
                    continue

                msg = Int16()
                msg.data = self.keyboard_control[key]
                self.pub.publish(msg)

        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            terminal.close()


def main(args=None):

    rclpy.init(args=args)
    node = KeyCommand()

    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()