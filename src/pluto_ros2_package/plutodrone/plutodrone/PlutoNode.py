import json
import socket
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from custom_msgs.msg import PlutoMsg, PlutoMsgAP
from custom_msgs.srv import PlutoPilot
from plutodrone.Common import connectSock
from plutodrone.Communication import Communication
from plutodrone.Protocol import (
    ARMED_AUX4_THRESHOLD,
    DISARMED_AUX4_PWM,
    HARD_MAX_MOTOR_TEST_DURATION_MS,
    HARD_MAX_MOTOR_TEST_PWM,
    MOTOR_IDLE_PWM,
    MSP_ACC_TRIM,
    MSP_ALTITUDE,
    MSP_ANALOG,
    MSP_ATTITUDE,
    MSP_BOARD_INFO,
    MSP_BOXIDS,
    MSP_BOXNAMES,
    MSP_BUILD_INFO,
    MSP_FC_VARIANT,
    MSP_FC_VERSION,
    MSP_MODE_RANGES,
    MSP_MOTOR,
    MSP_PID,
    MSP_RAW_IMU,
    MSP_RC,
    MSP_STATUS,
    MSP_UID,
    Protocol,
    build_safe_motor_pulse,
)

NONE_COMMAND = 0
TAKE_OFF = 1
LAND = 2

TRIM_MAX = 1000
TRIM_MIN = -1000

STATIC_DIAG_CMDS = [
    MSP_FC_VARIANT,
    MSP_FC_VERSION,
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
    """Per-drone ROS 2 MagisV2 MSP driver with unified /dN_fc_status, safe motor test & ACC cal."""

    def __init__(self) -> None:
        super().__init__('pluto_node')

        self.declare_parameter('drone_id', 1)
        self.declare_parameter('ip_address', '192.168.1.143')
        self.declare_parameter('fc_status_rate_hz', 15.0)
        self.declare_parameter('telemetry_poll_divider', 3)
        self.declare_parameter('motor_msp_slots', [3, 2, 0, 1])
        self.declare_parameter('motor_test_default_pwm', 1150)
        self.declare_parameter('motor_test_max_pwm', HARD_MAX_MOTOR_TEST_PWM)
        self.declare_parameter(
            'motor_test_max_duration_ms', HARD_MAX_MOTOR_TEST_DURATION_MS
        )
        self.declare_parameter('auto_reconnect', True)

        self.drone_id: int = int(self.get_parameter('drone_id').value)
        self.ip_address: str = str(self.get_parameter('ip_address').value)
        self.fc_status_rate_hz: float = max(
            1.0, float(self.get_parameter('fc_status_rate_hz').value)
        )
        self.telemetry_poll_divider: int = max(
            1, int(self.get_parameter('telemetry_poll_divider').value)
        )
        raw_slots = list(self.get_parameter('motor_msp_slots').value)
        self.motor_msp_slots: List[int] = (
            [int(x) for x in raw_slots] if len(raw_slots) == 4 else [0, 1, 2, 3]
        )
        self.motor_test_default_pwm: int = int(
            self.get_parameter('motor_test_default_pwm').value
        )
        self.motor_test_max_pwm: int = min(
            HARD_MAX_MOTOR_TEST_PWM,
            int(self.get_parameter('motor_test_max_pwm').value),
        )
        self.motor_test_max_duration_ms: int = min(
            HARD_MAX_MOTOR_TEST_DURATION_MS,
            int(self.get_parameter('motor_test_max_duration_ms').value),
        )
        self.auto_reconnect: bool = bool(self.get_parameter('auto_reconnect').value)

        command_topic = f'/d{self.drone_id}_drone_command'
        ap_command_topic = f'/d{self.drone_id}_drone_ap_command'
        fc_status_topic = f'/d{self.drone_id}_fc_status'
        motor_test_topic = f'/d{self.drone_id}_motor_test'

        self.sock: Optional[socket.socket] = None
        self.is_socket_created: bool = False
        self.is_auto_pilot_on: bool = False
        self.command_type: int = NONE_COMMAND
        self.command_type_ap: int = NONE_COMMAND
        self.trim_roll: int = 0
        self.trim_pitch: int = 0

        self.userRC: List[int] = [1500, 1500, 1000, 1500, 2000, 1000, 1000, DISARMED_AUX4_PWM]
        self.userRCAP: List[int] = [1500, 1500, 1500, 1500]
        self.droneRC: List[int] = list(self.userRC)

        self.pro = Protocol(None)
        self.communication: Optional[Communication] = None

        self.lock_user_rc = threading.Lock()
        self.lock_command_type = threading.Lock()
        self.lock_command_type_ap = threading.Lock()
        self._motor_test_lock = threading.Lock()
        self._pending_trim: Optional[Tuple[int, int]] = None

        # Motor test state — mutated under _motor_test_lock, transmitted ONLY in write_function
        self._motor_pulse_pwms_8: List[int] = [MOTOR_IDLE_PWM] * 8
        self._motor_pulse_deadline: float = 0.0
        self._motor_zero_flushes_left: int = 0
        self._last_motor_test_msg: str = 'idle'

        self.stop_event = threading.Event()
        self._io_stop_event = threading.Event()
        self.threads: List[threading.Thread] = []

        self.service_client = self.create_client(
            PlutoPilot,
            f'/d{self.drone_id}_pluto_service',
        )

        self.fc_status_pub = self.create_publisher(String, fc_status_topic, 10)
        self.calibrate_acc_srv = self.create_service(
            Trigger,
            f'/d{self.drone_id}_calibrate_acc',
            self._handle_calibrate_acc,
        )
        self.sub = self.create_subscription(
            PlutoMsg, command_topic, self.read_drone_command, 10
        )
        self.sub_auto_pilot = self.create_subscription(
            PlutoMsgAP, ap_command_topic, self.read_drone_ap_command, 10
        )
        self.sub_motor_test = self.create_subscription(
            String, motor_test_topic, self._on_motor_test_command, 10
        )
        self.sub_estop = self.create_subscription(
            Empty, '/swarm/emergency_stop', self._on_emergency_stop, 10
        )

        self.fc_status_timer = self.create_timer(
            1.0 / self.fc_status_rate_hz, self._publish_fc_status
        )

    def _is_currently_armed(self) -> bool:
        with self.lock_user_rc:
            cmd_armed = int(self.userRC[7]) >= ARMED_AUX4_THRESHOLD
        ext = self.pro.returnExtendedStatus()
        fc_rc = ext.get('rc_channels', [])
        fc_armed = len(fc_rc) >= 8 and int(fc_rc[7]) >= ARMED_AUX4_THRESHOLD
        return bool(cmd_armed or fc_armed)

    def _handle_calibrate_acc(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if not self.is_socket_created or self.sock is None:
            response.success = False
            response.message = f'Drone {self.drone_id} is not connected'
            return response
        if self._is_currently_armed():
            response.success = False
            response.message = f'Refused ACC calibration on Drone {self.drone_id}: drone is armed'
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

    def _on_emergency_stop(self, _msg: Empty) -> None:
        with self.lock_user_rc:
            self.userRC[2] = MOTOR_IDLE_PWM
            self.userRC[7] = DISARMED_AUX4_PWM
        with self._motor_test_lock:
            self._motor_pulse_pwms_8 = [MOTOR_IDLE_PWM] * 8
            self._motor_pulse_deadline = 0.0
            self._motor_zero_flushes_left = 3
            self._last_motor_test_msg = 'estop_zeroed'

    def _on_motor_test_command(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        try:
            req = json.loads(raw)
        except json.JSONDecodeError as exc:
            self.get_logger().warning(f'Invalid JSON on /d{self.drone_id}_motor_test: {exc}')
            return
        if not isinstance(req, dict):
            return

        armed = self._is_currently_armed()
        ext = self.pro.returnExtendedStatus()
        airborne = armed and float(ext.get('alt_m', 0.0)) > 0.25

        ok, reason, pwms_8, dur_ms = build_safe_motor_pulse(
            request=req,
            is_armed=armed,
            is_airborne=airborne,
            motor_msp_slots=self.motor_msp_slots,
            default_pwm=self.motor_test_default_pwm,
            max_pwm=self.motor_test_max_pwm,
            max_duration_ms=self.motor_test_max_duration_ms,
        )

        if not ok:
            self.get_logger().warning(f'[Drone {self.drone_id} MotorTest] {reason}')
            with self._motor_test_lock:
                self._last_motor_test_msg = reason
            return

        with self._motor_test_lock:
            if dur_ms <= 0 or reason == 'STOP':
                self._motor_pulse_pwms_8 = [MOTOR_IDLE_PWM] * 8
                self._motor_pulse_deadline = 0.0
                self._motor_zero_flushes_left = 3
                self._last_motor_test_msg = 'stopped'
            else:
                with self.lock_user_rc:
                    self.userRC[2] = MOTOR_IDLE_PWM
                    self.userRC[7] = DISARMED_AUX4_PWM
                self._motor_pulse_pwms_8 = pwms_8
                self._motor_pulse_deadline = time.monotonic() + (dur_ms / 1000.0)
                self._motor_zero_flushes_left = 2
                self._last_motor_test_msg = reason

    def read_drone_command(self, msg: PlutoMsg) -> None:
        with self.lock_user_rc:
            self.userRC[0] = int(msg.rc_roll)
            self.userRC[1] = int(msg.rc_pitch)
            self.userRC[2] = int(msg.rc_throttle)
            self.userRC[3] = int(msg.rc_yaw)
            self.userRC[4] = int(msg.rc_aux1)
            self.userRC[5] = int(msg.rc_aux2)
            self.userRC[6] = int(msg.rc_aux3)
            self.userRC[7] = int(msg.rc_aux4)
            self.is_auto_pilot_on = bool(msg.is_auto_pilot_on)

            if self.userRC[7] >= ARMED_AUX4_THRESHOLD:
                with self._motor_test_lock:
                    if self._motor_pulse_deadline > 0.0:
                        self._motor_pulse_pwms_8 = [MOTOR_IDLE_PWM] * 8
                        self._motor_pulse_deadline = 0.0
                        self._motor_zero_flushes_left = 2
                        self._last_motor_test_msg = 'aborted_on_arm'

            if self.command_type == NONE_COMMAND:
                with self.lock_command_type:
                    self.command_type = int(msg.command_type)

            if msg.trim_roll != 0 or msg.trim_pitch != 0:
                self.trim_roll = max(
                    TRIM_MIN, min(TRIM_MAX, self.trim_roll + int(msg.trim_roll))
                )
                self.trim_pitch = max(
                    TRIM_MIN, min(TRIM_MAX, self.trim_pitch + int(msg.trim_pitch))
                )
                self._pending_trim = (self.trim_roll, self.trim_pitch)

    def read_drone_ap_command(self, msg: PlutoMsgAP) -> None:
        with self.lock_user_rc:
            self.userRCAP[0] = int(msg.rc_roll)
            self.userRCAP[1] = int(msg.rc_pitch)
            self.userRCAP[2] = int(msg.rc_throttle)
            self.userRCAP[3] = int(msg.rc_yaw)
            with self.lock_command_type_ap:
                if self.command_type_ap == NONE_COMMAND:
                    self.command_type_ap = int(msg.command_type)

    def _publish_fc_status(self) -> None:
        ext = self.pro.returnExtendedStatus()
        age_ms = float(ext['last_rx_age_ms'])
        tcp_live = bool(
            self.is_socket_created and 0.0 <= age_ms <= 1500.0
        )
        with self.lock_user_rc:
            out_rc = list(self.userRC)
        with self._motor_test_lock:
            pulse_active = time.monotonic() < self._motor_pulse_deadline
            motor_note = self._last_motor_test_msg

        armed_flag = bool(
            out_rc[7] >= ARMED_AUX4_THRESHOLD
            or (
                len(ext['rc_channels']) >= 8
                and int(ext['rc_channels'][7]) >= ARMED_AUX4_THRESHOLD
            )
        )

        payload: Dict[str, Any] = {
            **ext,
            'drone_id': self.drone_id,
            'namespace': f'd{self.drone_id}',
            'ip_address': self.ip_address,
            'timestamp': time.time(),
            'connected': tcp_live,
            'tcp_connected': tcp_live,
            'armed': armed_flag,
            'rc_channels': out_rc,
            'fc_rc_echo': ext['rc_channels'],
            'rc': ext['rc_channels'],
            'motor_test_active': pulse_active,
            'motor_test_status': motor_note,
            'motor_msp_slots': list(self.motor_msp_slots),
        }
        out = String()
        out.data = json.dumps(payload, separators=(',', ':'))
        self.fc_status_pub.publish(out)

    def create_socket(self) -> bool:
        sock = connectSock(self.ip_address)
        if sock is None:
            self.is_socket_created = False
            if self.auto_reconnect:
                self.threads.append(
                    self.create_thread(self._reconnect_supervisor, 1)
                )
            return False

        self._attach_connected_socket(sock)
        if self.auto_reconnect:
            self.threads.append(self.create_thread(self._reconnect_supervisor, 1))
        return True

    def _attach_connected_socket(self, sock: socket.socket) -> None:
        self._io_stop_event.clear()
        self.sock = sock
        self.pro.set_socket(sock)
        self.pro.reset_static_cmds()
        self.communication = Communication(self.pro, sock)
        self.is_socket_created = True
        self.threads.append(self.create_thread(self.write_function, 2))
        self.threads.append(self.create_thread(self.read_function, 3))
        self.threads.append(self.create_thread(self.service_function, 4))

    def _reconnect_supervisor(self, _thread_arg: int) -> None:
        while not self.stop_event.is_set():
            if not self.is_socket_created:
                sock = connectSock(self.ip_address, timeout=2.5)
                if sock is not None and not self.stop_event.is_set():
                    self._attach_connected_socket(sock)
            self.stop_event.wait(2.0)

    def _close_active_socket(self) -> None:
        self.is_socket_created = False
        self._io_stop_event.set()
        sock = self.sock
        self.sock = None
        self.pro.set_socket(None)
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def _next_telemetry_batch(
        self,
        tick: int,
        fast_requests: List[int],
        slow_requests: List[int],
        static_attempts: Dict[int, int],
    ) -> Optional[List[int]]:
        """Return MSP telemetry commands for this tick, decimating polling to reduce Wi-Fi load."""
        divider = max(1, int(self.telemetry_poll_divider))
        if tick % divider != 0:
            return None
        poll_idx = tick // divider
        req_batch = list(fast_requests)
        if poll_idx % 3 == 0:
            req_batch.extend(slow_requests)
        elif poll_idx % 4 == 2:
            for scmd in STATIC_DIAG_CMDS:
                if not self.pro.has_static_cmd(scmd) and static_attempts[scmd] < 3:
                    req_batch.append(scmd)
                    static_attempts[scmd] += 1
                    break
        return req_batch

    def write_function(self, _thread_arg: int) -> None:
        """Sole TCP writer thread: RC stream, telemetry polls, static MSP queries & motor pulses."""
        fast_requests = [MSP_RC, MSP_ATTITUDE, MSP_RAW_IMU, MSP_ALTITUDE, MSP_ANALOG]
        slow_requests = [MSP_MOTOR, MSP_STATUS]
        static_attempts = {cmd: 0 for cmd in STATIC_DIAG_CMDS}
        tick = 0

        try:
            self.pro.sendRequestMSP_ACC_TRIM()
            while not self.stop_event.is_set() and not self._io_stop_event.is_set():
                with self.lock_user_rc:
                    self.droneRC[:] = self.userRC
                    pending_trim = self._pending_trim
                    self._pending_trim = None

                if self.is_auto_pilot_on and self.droneRC[7] >= ARMED_AUX4_THRESHOLD:
                    with self.lock_user_rc:
                        self.droneRC[0] += self.userRCAP[0] - 1500
                        self.droneRC[1] += self.userRCAP[1] - 1500
                        self.droneRC[2] += self.userRCAP[2] - 1500
                        self.droneRC[3] += self.userRCAP[3] - 1500

                motor_packet_to_send: Optional[List[int]] = None
                now_mono = time.monotonic()
                with self._motor_test_lock:
                    if self._motor_pulse_deadline > 0.0:
                        if (
                            now_mono < self._motor_pulse_deadline
                            and self.droneRC[7] < ARMED_AUX4_THRESHOLD
                        ):
                            self.droneRC[2] = MOTOR_IDLE_PWM
                            self.droneRC[7] = DISARMED_AUX4_PWM
                            motor_packet_to_send = list(self._motor_pulse_pwms_8)
                        else:
                            self._motor_pulse_pwms_8 = [MOTOR_IDLE_PWM] * 8
                            self._motor_pulse_deadline = 0.0
                            self._motor_zero_flushes_left = max(
                                self._motor_zero_flushes_left, 2
                            )
                            self._last_motor_test_msg = 'cutoff_complete'

                    if motor_packet_to_send is None and self._motor_zero_flushes_left > 0:
                        motor_packet_to_send = [MOTOR_IDLE_PWM] * 8
                        self._motor_zero_flushes_left -= 1

                self.pro.sendRequestMSP_SET_RAW_RC(self.droneRC)

                if motor_packet_to_send is not None:
                    self.pro.sendRequestMSP_SET_MOTOR(motor_packet_to_send)

                if pending_trim is not None:
                    self.pro.sendRequestMSP_SET_ACC_TRIM(
                        pending_trim[0], pending_trim[1]
                    )
                    self.pro.sendRequestMSP_EEPROM_WRITE()

                req_batch = self._next_telemetry_batch(
                    tick, fast_requests, slow_requests, static_attempts
                )
                if req_batch:
                    self.pro.sendRequestMSP_GET_DEBUG(req_batch)
                tick += 1

                with self.lock_command_type:
                    if self.command_type != NONE_COMMAND:
                        self.pro.sendRequestMSP_SET_COMMAND(self.command_type)
                        self.command_type = NONE_COMMAND
                    elif (
                        self.command_type_ap != NONE_COMMAND
                        and self.is_auto_pilot_on
                        and self.droneRC[7] >= ARMED_AUX4_THRESHOLD
                    ):
                        with self.lock_command_type_ap:
                            self.pro.sendRequestMSP_SET_COMMAND(self.command_type_ap)
                            self.command_type_ap = NONE_COMMAND

                self.stop_event.wait(0.022)

        except (ConnectionError, OSError) as exc:
            self.get_logger().error(
                f'Drone {self.drone_id} write thread disconnected: {exc}'
            )
            self._close_active_socket()

    def read_function(self, _thread_arg: int) -> None:
        try:
            while not self.stop_event.is_set() and not self._io_stop_event.is_set():
                if self.communication is not None:
                    self.communication.readFrame()
        except (ConnectionError, OSError) as exc:
            self.get_logger().error(
                f'Drone {self.drone_id} read thread disconnected: {exc}'
            )
            self._close_active_socket()

    def service_function(self, _thread_arg: int) -> None:
        while not self.stop_event.is_set() and not self._io_stop_event.is_set():
            try:
                if self.service_client.service_is_ready():
                    (
                        roll, pitch, yaw,
                        battery, rssi,
                        acc_x, acc_y, acc_z,
                        gyro_x, gyro_y, gyro_z,
                        mag_x, mag_y, mag_z,
                        alt,
                        _rc_aux1, _rc_aux2, _rc_aux3, _rc_aux4,
                        _rc_throttle, _rc_pitch, _rc_yaw, _rc_roll,
                    ) = self.pro.returnData()

                    ext = self.pro.returnExtendedStatus()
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
                    request.roll = int(round(roll))
                    request.pitch = int(round(pitch))
                    request.yaw = int(round(yaw))
                    request.alt = float(alt)
                    request.battery = float(battery)
                    request.rssi = int(rssi)
                    request.current = int(ext.get('current_ma', 0))
                    request.mah_drawn = int(ext.get('mah_drawn', 0))
                    request.mah_remaining = int(ext.get('mah_remaining', 0))
                    request.battery_soc = int(ext.get('battery_soc', 0))
                    request.battery_warning = int(ext.get('battery_warning', 0))
                    self.service_client.call_async(request)
            except Exception as exc:
                self.get_logger().error(
                    f'Drone {self.drone_id} service error: {exc}'
                )
            self.stop_event.wait(0.02)

    def create_thread(self, function: Any, thread_id: int) -> threading.Thread:
        thread = threading.Thread(
            target=function,
            args=(thread_id,),
            daemon=True,
        )
        thread.start()
        return thread

    def destroy_node(self) -> None:
        self.stop_event.set()
        self._close_active_socket()
        super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = PlutoNode()
    try:
        node.create_socket()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
