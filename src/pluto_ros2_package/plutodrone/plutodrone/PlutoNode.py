import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from custom_msgs.srv import PlutoPilot
from custom_msgs.msg import PlutoMsg, PlutoMsgAP

from plutodrone.Communication import Communication
from plutodrone.Protocol import (
    Protocol,
    MSP_FC_VARIANT,
    MSP_BOARD_INFO,
    MSP_BUILD_INFO,
    MSP_MODE_RANGES,
    MSP_STATUS,
    MSP_MOTOR,
    MSP_PID,
    MSP_BOXNAMES,
    MSP_BOXIDS,
    MSP_UID,
    MSP_ACC_TRIM,
)
from plutodrone.Common import connectSock


NONE_COMMAND = 0
TAKE_OFF = 1
LAND = 2

TRIM_MAX = 1000
TRIM_MIN = -1000

MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110

STATIC_DIAG_CMDS = [
    MSP_FC_VARIANT,
    MSP_BOARD_INFO,
    MSP_BUILD_INFO,
    MSP_UID,
    MSP_PID,
    MSP_BOXNAMES,
    MSP_BOXIDS,
    MSP_MODE_RANGES,
    MSP_ACC_TRIM,
]


class PlutoNode(Node):

    def __init__(self):

        super().__init__('pluto_node')

        # Drone configuration
        self.declare_parameter('drone_id', 1)
        self.declare_parameter('ip_address', '192.168.1.143')

        self.drone_id = self.get_parameter('drone_id').value
        self.ip_address = self.get_parameter('ip_address').value

        self.get_logger().info(
            f'Initializing Drone {self.drone_id} at {self.ip_address}'
        )

        # ROS topics
        command_topic = f'/d{self.drone_id}_drone_command'
        ap_command_topic = f'/d{self.drone_id}_drone_ap_command'

        # Communication objects
        self.sock = None
        self.pro = None
        self.communication = None

        self.is_socket_created = False

        # Command state
        self.is_auto_pilot_on = False

        self.command_type = NONE_COMMAND
        self.command_type_ap = NONE_COMMAND

        self.userRC = [
            1500, 1500, 1500, 1500,
            1000, 1000, 1000, 1000
        ]

        self.userRCAP = [1500, 1500, 1500, 1500]

        self.droneRC = [
            1500, 1500, 1500, 1500,
            1000, 1000, 1000, 1000
        ]

        # Trim initialization
        self.trim_roll = 0
        self.trim_pitch = 0

        # Thread synchronization
        self.lock_user_rc = threading.Lock()
        self.lock_command_type = threading.Lock()
        self.lock_command_type_ap = threading.Lock()

        self.stop_event = threading.Event()
        self.threads = []

        # ROS service client
        self.service_client = self.create_client(
            PlutoPilot,
            f'/d{self.drone_id}_pluto_service'
        )

        # ROS subscribers
        self.sub = self.create_subscription(
            PlutoMsg,
            command_topic,
            self.read_drone_command,
            10
        )

        self.sub_auto_pilot = self.create_subscription(
            PlutoMsgAP,
            ap_command_topic,
            self.read_drone_ap_command,
            10
        )

        # Non-breaking FC diagnostics publisher & disarmed-only ACC calibration service
        self.fc_status_pub = self.create_publisher(
            String,
            f'/d{self.drone_id}_fc_status',
            10
        )
        self.calibrate_acc_srv = self.create_service(
            Trigger,
            f'/d{self.drone_id}_calibrate_acc',
            self.handle_calibrate_acc
        )
        self.fc_status_timer = self.create_timer(0.5, self.publish_fc_status)

    def publish_fc_status(self):
        if self.pro is None:
            return
        diag = self.pro.returnDiagnostics()
        diag['drone_id'] = self.drone_id
        diag['ip_address'] = self.ip_address
        diag['connected'] = bool(self.is_socket_created and not self.stop_event.is_set())
        diag['timestamp'] = time.time()
        msg = String()
        msg.data = json.dumps(diag, separators=(',', ':'))
        self.fc_status_pub.publish(msg)

    def handle_calibrate_acc(self, _request, response):
        if self.pro is None or not self.is_socket_created:
            response.success = False
            response.message = f'Drone {self.drone_id} is not connected'
            return response
        with self.lock_user_rc:
            aux4 = self.userRC[7]
        if aux4 >= 1300 or self.droneRC[7] >= 1300:
            response.success = False
            response.message = (
                f'Refused ACC calibration on Drone {self.drone_id}: drone is armed (aux4={aux4})'
            )
            return response
        try:
            self.pro.sendRequestMSP_ACC_CALIBRATION()
            response.success = True
            response.message = f'Sent MSP_ACC_CALIBRATION to Drone {self.drone_id}'
            self.get_logger().info(response.message)
        except (ConnectionError, OSError) as exc:
            response.success = False
            response.message = f'ACC calibration failed: {exc}'
        return response

    # --------------------------------------------------
    # ROS COMMAND CALLBACKS
    # --------------------------------------------------

    def read_drone_command(self, msg):

        with self.lock_user_rc:

            self.userRC[0] = msg.rc_roll
            self.userRC[1] = msg.rc_pitch
            self.userRC[2] = msg.rc_throttle
            self.userRC[3] = msg.rc_yaw

            self.userRC[4] = msg.rc_aux1
            self.userRC[5] = msg.rc_aux2
            self.userRC[6] = msg.rc_aux3
            self.userRC[7] = msg.rc_aux4

        with self.lock_command_type:

            if self.command_type == NONE_COMMAND:
                self.command_type = msg.command_type

        # Handle trim commands
        if msg.trim_roll != 0 or msg.trim_pitch != 0:

            with self.lock_command_type_ap:

                self.trim_roll += msg.trim_roll
                self.trim_pitch += msg.trim_pitch

                self.trim_roll = max(
                    TRIM_MIN,
                    min(TRIM_MAX, self.trim_roll)
                )

                self.trim_pitch = max(
                    TRIM_MIN,
                    min(TRIM_MAX, self.trim_pitch)
                )

            if self.pro is not None:

                self.pro.sendRequestMSP_SET_ACC_TRIM(
                    self.trim_roll,
                    self.trim_pitch
                )

                self.pro.sendRequestMSP_EEPROM_WRITE()

    def read_drone_ap_command(self, msg):

        with self.lock_user_rc:

            self.userRCAP[0] = msg.rc_roll
            self.userRCAP[1] = msg.rc_pitch
            self.userRCAP[2] = msg.rc_throttle
            self.userRCAP[3] = msg.rc_yaw

        with self.lock_command_type_ap:

            if self.command_type_ap == NONE_COMMAND:
                self.command_type_ap = msg.command_type

    # --------------------------------------------------
    # SOCKET INITIALIZATION
    # --------------------------------------------------

    def create_socket(self):

        self.sock = connectSock(self.ip_address)

        if self.sock is None:

            self.get_logger().error(
                f'Failed to connect to Drone {self.drone_id}'
            )

            return

        # Initialize this drone's own protocol instance
        self.pro = Protocol(self.sock)

        # Initialize this drone's own communication parser
        self.communication = Communication(
            self.pro,
            self.sock
        )

        self.is_socket_created = True

        self.get_logger().info(
            f'Drone {self.drone_id} connected successfully'
        )

        self.threads.append(
            self.create_thread(self.write_function, 2)
        )

        self.threads.append(
            self.create_thread(self.read_function, 3)
        )

        self.threads.append(
            self.create_thread(self.service_function, 4)
        )

    # --------------------------------------------------
    # WRITE THREAD
    # --------------------------------------------------

    def write_function(self, thread_arg):

        requests = [
            MSP_RC,
            MSP_ATTITUDE,
            MSP_RAW_IMU,
            MSP_ALTITUDE,
            MSP_ANALOG
        ]

        try:

            self.pro.sendRequestMSP_ACC_TRIM()
            loop_tick = 0
            static_attempts = {cmd: 0 for cmd in STATIC_DIAG_CMDS}

            while not self.stop_event.is_set():

                with self.lock_user_rc:
                    self.droneRC[:] = self.userRC

                # Autonomous pilot correction
                if (
                    self.is_auto_pilot_on
                    and self.droneRC[7] == 1500
                ):

                    with self.lock_user_rc:

                        self.droneRC[0] += (
                            self.userRCAP[0] - 1500
                        )

                        self.droneRC[1] += (
                            self.userRCAP[1] - 1500
                        )

                        self.droneRC[2] += (
                            self.userRCAP[2] - 1500
                        )

                        self.droneRC[3] += (
                            self.userRCAP[3] - 1500
                        )

                # Send RC commands
                self.pro.sendRequestMSP_SET_RAW_RC(
                    self.droneRC
                )

                # Request telemetry (+ periodic ~2 Hz MSP_STATUS / MSP_MOTOR diagnostics)
                req_batch = list(requests)
                if loop_tick % 22 == 0:
                    req_batch.append(MSP_STATUS)
                    req_batch.append(MSP_MOTOR)
                elif loop_tick % 10 == 5:
                    for scmd in STATIC_DIAG_CMDS:
                        if not self.pro.has_static_cmd(scmd) and static_attempts[scmd] < 3:
                            req_batch.append(scmd)
                            static_attempts[scmd] += 1
                            break

                self.pro.sendRequestMSP_GET_DEBUG(
                    req_batch
                )
                loop_tick += 1

                # Process normal commands
                with self.lock_command_type:

                    if self.command_type != NONE_COMMAND:

                        self.pro.sendRequestMSP_SET_COMMAND(
                            self.command_type
                        )

                        self.command_type = NONE_COMMAND

                    elif (
                        self.command_type_ap != NONE_COMMAND
                        and self.is_auto_pilot_on
                        and self.droneRC[7] == 1500
                    ):

                        with self.lock_command_type_ap:

                            self.pro.sendRequestMSP_SET_COMMAND(
                                self.command_type_ap
                            )

                            self.command_type_ap = NONE_COMMAND

                self.stop_event.wait(0.022)

        except (ConnectionError, OSError) as e:

            self.get_logger().error(
                f'Drone {self.drone_id} write thread stopped: {e}'
            )

            self.stop_event.set()

    # --------------------------------------------------
    # READ THREAD
    # --------------------------------------------------

    def read_function(self, thread_arg):

        try:

            while not self.stop_event.is_set():

                self.communication.readFrame()

        except (ConnectionError, OSError) as e:

            self.get_logger().error(
                f'Drone {self.drone_id} read thread stopped: {e}'
            )

            self.stop_event.set()

    # --------------------------------------------------
    # SERVICE THREAD
    # --------------------------------------------------

    def service_function(self, thread_arg):

        while not self.stop_event.is_set():

            try:

                telemetry = self.pro.returnData()

                (
                    roll, pitch, yaw,
                    battery, rssi,
                    acc_x, acc_y, acc_z,
                    gyro_x, gyro_y, gyro_z,
                    mag_x, mag_y, mag_z,
                    alt,
                    rc_aux1, rc_aux2, rc_aux3, rc_aux4,
                    rc_throttle, rc_pitch, rc_yaw, rc_roll
                ) = telemetry

                request = PlutoPilot.Request()

                request.acc_x = float(acc_x)
                request.acc_y = float(acc_y)
                request.acc_z = float(acc_z)

                request.gyro_x = float(gyro_x)
                request.gyro_y = float(gyro_y)
                request.gyro_z = float(gyro_z)

                request.mag_x = float(mag_x)
                request.mag_y = float(mag_y)
                request.mag_z = float(mag_z)

                request.roll = int(roll)
                request.pitch = int(pitch)
                request.yaw = int(yaw)

                request.alt = float(alt)
                request.battery = float(battery)
                request.rssi = int(rssi)

                future = self.service_client.call_async(request)

                if future.done():

                    if future.result() is None:

                        self.get_logger().error(
                            f'Drone {self.drone_id} service call failed'
                        )

            except Exception as e:

                self.get_logger().error(
                    f'Drone {self.drone_id} service error: {e}'
                )

            self.stop_event.wait(0.01)

    # --------------------------------------------------
    # THREAD CREATION
    # --------------------------------------------------

    def create_thread(self, function, thread_id):

        thread = threading.Thread(
            target=function,
            args=(thread_id,),
            daemon=True
        )

        thread.start()

        return thread

    # --------------------------------------------------
    # CLEANUP
    # --------------------------------------------------

    def destroy_node(self):

        self.stop_event.set()

        if self.sock is not None:

            try:
                self.sock.shutdown(2)
            except OSError:
                pass

            try:
                self.sock.close()
            except OSError:
                pass

        super().destroy_node()


# --------------------------------------------------
# MAIN
# --------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    node = PlutoNode()

    try:

        node.create_socket()

        if node.is_socket_created:
            rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()