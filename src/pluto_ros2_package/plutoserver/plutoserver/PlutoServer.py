import rclpy
from rclpy.node import Node
from custom_msgs.srv import PlutoPilot
from custom_msgs.msg import SensorMsg

class PlutoServer(Node):
    def __init__(self):
        super().__init__('pluto_service')

        self.declare_parameter('drone_id', 1)
        self.drone_id = self.get_parameter('drone_id').value
        service_name = f'/d{self.drone_id}_pluto_service'
        sensor_data_topic = f'/d{self.drone_id}_sensor_data'

        self.srv = self.create_service(PlutoPilot, service_name, self.handle_request)
        self.sensor_data_pub = self.create_publisher(SensorMsg, sensor_data_topic, 10)
        self.get_logger().info('Ready to Provide Pluto Service')

    def handle_request(self, request, response):
        # Handle the service request here
        self.get_logger().info('Received Service Request:')
        self.get_logger().info('Ax=%f, Ay=%f, Az=%f' % (request.acc_x, request.acc_y, request.acc_z))
        self.get_logger().info('Gx=%f, Gy=%f, Gz=%f' % (request.gyro_x, request.gyro_y, request.gyro_z))
        self.get_logger().info('Mx=%f, My=%f, Mz=%f' % (request.mag_x, request.mag_y, request.mag_z))
        self.get_logger().info('Roll=%i, Pitch=%i, Yaw=%i' % (request.roll, request.pitch, request.yaw))
        self.get_logger().info('Altitude=%f' % request.alt)
        self.get_logger().info(
            'Battery=%f V Current=%i mA Drawn=%i mAh Remaining=%i mAh '
            'SOC=%i%% Warning=%i RSSI=%i'
            % (
                request.battery,
                request.current,
                request.mah_drawn,
                request.mah_remaining,
                request.battery_soc,
                request.battery_warning,
                request.rssi,
            )
        )

        sensor_msg = SensorMsg()
        sensor_msg.acc_x = request.acc_x
        sensor_msg.acc_y = request.acc_y
        sensor_msg.acc_z = request.acc_z
        sensor_msg.gyro_x = request.gyro_x
        sensor_msg.gyro_y = request.gyro_y
        sensor_msg.gyro_z = request.gyro_z
        sensor_msg.mag_x = request.mag_x
        sensor_msg.mag_y = request.mag_y
        sensor_msg.mag_z = request.mag_z
        sensor_msg.roll = request.roll
        sensor_msg.pitch = request.pitch
        sensor_msg.yaw = request.yaw
        sensor_msg.alt = request.alt
        sensor_msg.battery = request.battery
        sensor_msg.rssi = request.rssi
        sensor_msg.current = request.current
        sensor_msg.mah_drawn = request.mah_drawn
        sensor_msg.mah_remaining = request.mah_remaining
        sensor_msg.battery_soc = request.battery_soc
        sensor_msg.battery_warning = request.battery_warning

        self.sensor_data_pub.publish(sensor_msg)

        # Populate the response fields
        response.rc_aux1 = 1800

        self.get_logger().info('Sending back response: [%ld]'% response.rc_aux1)

        return response

def main(args=None):
    rclpy.init(args=args)
    node = PlutoServer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()