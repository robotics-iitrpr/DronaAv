#!/usr/bin/env python3
"""
Physical Pluto 1.2 / Pluto X Hardware Bridge Node (Airlink & Final Hardware Arena).

Real-Hardware Hardened Features:
1. 4-Stage MagisV2 Pre-Arm Safety State Machine:
    MagisV2 / MultiWii firmware rejects `AUX4 = 1500` (BOXARM) if `rcThrottle > MINCHECK (1100)`
   at the moment `AUX4` transitions high. This bridge enforces:
     DISARMED -> PRE_ARM (T=1000, AUX4=1000) -> ARMING_LATCH (T=1000, AUX2=1500, AUX4=1500) -> ARMED,
   with soft post-arm throttle slew to prevent 1S LiPo brownout, and zero-latency E-Stop disarm.
2. Non-Blocking Async TCP/UDP Socket Management (`connect_ex` + `select`):
   An offline or rebooting drone takes <0.05 ms and NEVER blocks healthy flying drones.
3. Bidirectional TCP RX Draining + `MSP_ANALOG (110)` Battery Sag Telemetry:
   Continuously drains ESP8266 lwIP socket responses (preventing TCP ZeroWindow lockups)
   and publishes live battery voltage (`/drone_{i}/battery_v`, Volts) + low-voltage warnings.
4. Flexible Arena Network Topologies:
   Supports `ip` (default port 23), `ip:port` (Airlink Docker port-forwarded proxies), and
   `ip[:port]@bind_ip_or_iface` (multi-USB-Wi-Fi-dongle AP mode where all Plutos use 192.168.4.1).
5. Optional Native `pluto_ros2_package` (`custom_msgs/msg/PlutoMsg`) Dual Output.
"""

import errno
import json
import os
import select
import socket
import struct
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, Int32, Int32MultiArray, String

try:
    from custom_msgs.msg import PlutoMsg as _DronaPlutoMsg
except Exception:
    _DronaPlutoMsg = None

MSP_ANALOG = 110
MSP_SET_RAW_RC = 200


def encode_msp_packet(cmd_id: int, payload: bytes = b'') -> bytes:
    """Encode generic MultiWii Serial Protocol client->FC frame ($M<, size, cmd, payload, xor_crc)."""
    size = len(payload)
    crc = size ^ (cmd_id & 0xFF)
    for b in payload:
        crc ^= b
    return b'$M<' + bytes([size, cmd_id & 0xFF]) + payload + bytes([crc & 0xFF])


def encode_msp_raw_rc(
    roll: int,
    pitch: int,
    throttle: int,
    yaw: int,
    aux1: int = 1500,
    aux2: int = 1500,
    aux3: int = 1500,
    aux4: int = 1500,
) -> bytes:
    """Encode 8-channel uint16 MagisV2 MSP_SET_RAW_RC ($M<, len=16, code=200, payload, xor_crc)."""
    ch = [max(1000, min(2000, int(v))) for v in (roll, pitch, throttle, yaw, aux1, aux2, aux3, aux4)]
    payload = struct.pack('<8H', *ch)
    return encode_msp_packet(MSP_SET_RAW_RC, payload)


def parse_endpoint_spec(spec: str, default_port: int = 23):
    """Parse 'host[:port][@bind_ip_or_iface]' into (host, port, bind_target)."""
    raw = spec.strip()
    bind_target = None
    if '@' in raw:
        raw, bind_target = raw.split('@', 1)
        bind_target = bind_target.strip() or None
    if ':' in raw:
        host_part, port_part = raw.rsplit(':', 1)
        return host_part.strip(), int(port_part.strip()), bind_target
    return raw.strip(), int(default_port), bind_target


class _PlutoEndpoint:
    """Non-blocking TCP/UDP MSP client with 4-stage MagisV2 arming & MSP_ANALOG telemetry parser."""

    STATE_DISARMED = 0
    STATE_PRE_ARM = 1
    STATE_ARMING_LATCH = 2
    STATE_ARMED = 3

    def __init__(
        self,
        drone_id: int,
        spec: str,
        default_port: int = 23,
        protocol: str = 'tcp',
        pre_arm_s: float = 0.10,
        arm_latch_s: float = 0.32,
    ):
        self.drone_id = drone_id
        self.ip, self.port, self.bind_target = parse_endpoint_spec(spec, default_port)
        self.protocol = protocol.lower()
        self.pre_arm_s = max(0.04, float(pre_arm_s))
        self.arm_latch_s = max(0.08, float(arm_latch_s))

        self.sock = None
        self.connecting = False
        self.connected = False
        self.connect_started_mono = 0.0
        self.last_connect_attempt = 0.0

        self.arm_state = self.STATE_DISARMED
        self.state_entered_mono = 0.0
        self.last_sent_throttle = 1000

        self.rx_buf = bytearray()
        self.battery_v = None
        self.last_analog_req_mono = 0.0

    @property
    def armed(self) -> bool:
        return self.arm_state == self.STATE_ARMED

    def _bind_local_interface(self, s: socket.socket):
        if not self.bind_target:
            return
        # If bind_target looks like an IPv4 address, bind source IP; otherwise try SO_BINDTODEVICE (Linux)
        if all(part.isdigit() for part in self.bind_target.split('.')) and self.bind_target.count('.') == 3:
            s.bind((self.bind_target, 0))
        elif hasattr(socket, 'SO_BINDTODEVICE'):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, self.bind_target.encode('utf-8') + b'\x00')

    def ensure_connected(self, now_mono: float) -> bool:
        if self.connected and self.sock is not None:
            return True

        if self.connecting and self.sock is not None:
            try:
                _, writable, exceptional = select.select([], [self.sock], [self.sock], 0.0)
                if exceptional:
                    self.close_socket()
                    return False
                if writable:
                    err = self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
                    if err == 0:
                        self.connecting = False
                        self.connected = True
                        return True
                    self.close_socket()
                    return False
                if (now_mono - self.connect_started_mono) > 0.60:
                    self.close_socket()
                return False
            except OSError:
                self.close_socket()
                return False

        if (now_mono - self.last_connect_attempt) < 1.2:
            return False

        self.last_connect_attempt = now_mono
        self.close_socket()
        try:
            if self.protocol == 'udp':
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self._bind_local_interface(s)
                s.setblocking(False)
                s.connect((self.ip, self.port))
                self.sock = s
                self.connected = True
                return True

            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._bind_local_interface(s)
            s.setblocking(False)
            err = s.connect_ex((self.ip, self.port))
            self.sock = s
            if err == 0:
                self.connected = True
                return True
            if err in (errno.EINPROGRESS, errno.EWOULDBLOCK, getattr(errno, 'WSAEWOULDBLOCK', 10035)):
                self.connecting = True
                self.connect_started_mono = now_mono
                return False
            self.close_socket()
            return False
        except OSError:
            self.close_socket()
            return False

    def _drain_and_parse_rx(self):
        """Drain incoming MSP responses non-blocking so ESP8266 TCP window never stalls; parse MSP_ANALOG."""
        if self.sock is None or not self.connected:
            return
        while True:
            try:
                chunk = self.sock.recv(2048)
                if not chunk:
                    # Peer closed TCP socket
                    if self.protocol != 'udp':
                        self.close_socket()
                    return
                self.rx_buf.extend(chunk)
                if len(self.rx_buf) > 4096:
                    del self.rx_buf[:-512]
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                self.close_socket()
                return

        # Scan rx_buf for $M> MSP responses (specifically MSP_ANALOG = 110, size >= 1: uint8 vbat in 0.1V)
        while len(self.rx_buf) >= 6:
            idx = self.rx_buf.find(b'$M>')
            if idx < 0:
                self.rx_buf.clear()
                break
            if idx > 0:
                del self.rx_buf[:idx]
            if len(self.rx_buf) < 6:
                break
            size = self.rx_buf[3]
            cmd = self.rx_buf[4]
            frame_len = 6 + size
            if len(self.rx_buf) < frame_len:
                break
            payload = bytes(self.rx_buf[5:5 + size])
            crc = self.rx_buf[5 + size]
            calc = size ^ cmd
            for b in payload:
                calc ^= b
            del self.rx_buf[:frame_len]
            if (calc & 0xFF) == crc and cmd == MSP_ANALOG and size >= 1:
                vbat_raw = payload[0]
                if 20 <= vbat_raw <= 50:
                    self.battery_v = 0.1 * float(vbat_raw)

    def send_rc(
        self,
        roll: int,
        pitch: int,
        throttle: int,
        yaw: int,
        arm_enable: bool,
        now_mono: float,
    ) -> bool:
        if not self.ensure_connected(now_mono):
            return False

        self._drain_and_parse_rx()
        if not self.connected or self.sock is None:
            return False

        want_arm = bool(arm_enable and throttle > 1050)
        if not want_arm:
            self.arm_state = self.STATE_DISARMED
            self.state_entered_mono = now_mono
            self.last_sent_throttle = 1000
            r_out, p_out, t_out, y_out, aux2, aux4 = 1500, 1500, 1000, 1500, 1500, 1000
        else:
            if self.arm_state == self.STATE_DISARMED:
                self.arm_state = self.STATE_PRE_ARM
                self.state_entered_mono = now_mono

            if self.arm_state == self.STATE_PRE_ARM:
                if (now_mono - self.state_entered_mono) >= self.pre_arm_s:
                    self.arm_state = self.STATE_ARMING_LATCH
                    self.state_entered_mono = now_mono
                    r_out, p_out, t_out, y_out, aux2, aux4 = 1500, 1500, 1000, 1500, 1500, 1500
                else:
                    r_out, p_out, t_out, y_out, aux2, aux4 = 1500, 1500, 1000, 1500, 1500, 1000
                self.last_sent_throttle = 1000
            elif self.arm_state == self.STATE_ARMING_LATCH:
                if (now_mono - self.state_entered_mono) >= self.arm_latch_s:
                    self.arm_state = self.STATE_ARMED
                    self.state_entered_mono = now_mono
                    self.last_sent_throttle = 1150
                else:
                    r_out, p_out, t_out, y_out, aux2, aux4 = 1500, 1500, 1000, 1500, 1500, 1500
                    self.last_sent_throttle = 1000

            if self.arm_state == self.STATE_ARMED:
                # Soft spin-up ramp during first 0.25s of ARMED to prevent 4-motor inrush voltage sag
                if (now_mono - self.state_entered_mono) < 0.25:
                    t_slew = min(int(throttle), self.last_sent_throttle + 65)
                else:
                    t_slew = int(throttle)
                self.last_sent_throttle = t_slew
                r_out, p_out, t_out, y_out, aux2, aux4 = int(roll), int(pitch), t_slew, int(yaw), 1500, 1500

        pkt = encode_msp_raw_rc(r_out, p_out, t_out, y_out, aux2=aux2, aux4=aux4)
        if (now_mono - self.last_analog_req_mono) >= 0.50:
            self.last_analog_req_mono = now_mono
            pkt = pkt + encode_msp_packet(MSP_ANALOG)

        try:
            self.sock.send(pkt)
            return True
        except BlockingIOError:
            return True
        except OSError:
            self.close_socket()
            return False

    def close_socket(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None
        self.connecting = False
        self.connected = False
        self.arm_state = self.STATE_DISARMED
        self.last_sent_throttle = 1000
        self.rx_buf.clear()


class PlutoHardwareBridge(Node):
    def __init__(self):
        super().__init__('pluto_hardware_bridge')

        self.declare_parameter('num_drones', 4)
        self.declare_parameter('drone_ips', os.environ.get('DRONE_IPS', ''))
        self.declare_parameter('msp_port', int(os.environ.get('PLUTO_MSP_PORT', '23')))
        self.declare_parameter('protocol', os.environ.get('PLUTO_PROTOCOL', 'tcp'))
        self.declare_parameter('tx_rate_hz', 40.0)
        self.declare_parameter('pre_arm_s', float(os.environ.get('PLUTO_PRE_ARM_S', '0.10')))
        self.declare_parameter('arm_latch_s', float(os.environ.get('PLUTO_ARM_LATCH_S', '0.32')))

        self.num_drones = max(1, min(10, int(self.get_parameter('num_drones').value)))
        self.max_drones = 10
        ips_raw = str(self.get_parameter('drone_ips').value).strip()
        self.drone_ips_str = ips_raw
        self.msp_port = int(self.get_parameter('msp_port').value)
        self.protocol = str(self.get_parameter('protocol').value).strip().lower()
        self.tx_rate_hz = float(self.get_parameter('tx_rate_hz').value)
        self.pre_arm_s = float(self.get_parameter('pre_arm_s').value)
        self.arm_latch_s = float(self.get_parameter('arm_latch_s').value)

        ip_specs = [sp.strip() for sp in ips_raw.split(',') if sp.strip()]
        self.endpoints = {
            idx: _PlutoEndpoint(
                idx,
                sp,
                default_port=self.msp_port,
                protocol=self.protocol,
                pre_arm_s=self.pre_arm_s,
                arm_latch_s=self.arm_latch_s,
            )
            for idx, sp in enumerate(ip_specs[:self.max_drones])
        }

        self.latest_rc = {}
        self.last_rc_mono = {}
        self.estop_latched = False
        self.low_bat_warned = set()

        self.create_subscription(Empty, '/swarm/emergency_stop', self._estop_cb, 10)
        self.create_subscription(Empty, '/swarm/reset', self._reset_cb, 10)
        self.create_subscription(Int32, '/swarm/set_num_drones', self._set_num_drones_cb, 10)
        self.create_subscription(String, '/swarm/set_drone_ips', self._set_drone_ips_cb, 10)
        self.hw_status_pub = self.create_publisher(String, '/swarm/hw_status', 5)

        self.bat_pubs = {}
        self.pluto_msg_pubs = {}
        self.single_pluto_pub = (
            self.create_publisher(_DronaPlutoMsg, '/drone_command', 10)
            if (_DronaPlutoMsg is not None and self.num_drones == 1) else None
        )

        for i in range(self.max_drones):
            self.create_subscription(
                Int32MultiArray,
                f'/drone_{i}/magis_rc',
                lambda msg, idx=i: self._rc_cb(idx, msg),
                10,
            )
            self.bat_pubs[i] = self.create_publisher(Float32, f'/drone_{i}/battery_v', 5)
            if _DronaPlutoMsg is not None:
                self.pluto_msg_pubs[i] = self.create_publisher(_DronaPlutoMsg, f'/drone_{i}/drone_command', 10)

        self.tx_timer = self.create_timer(1.0 / self.tx_rate_hz, self._tx_loop)
        self.bat_timer = self.create_timer(0.5, self._publish_battery_cb)
        self.status_timer = self.create_timer(1.0, self._publish_hw_status_cb)

        if self.endpoints:
            mapping = ', '.join(
                f'D{i}->{ep.ip}:{ep.port}' + (f'@{ep.bind_target}' if ep.bind_target else '') + f'/{ep.protocol}'
                for i, ep in self.endpoints.items()
            )
            self.get_logger().info(
                f'Pluto Hardware MSP Bridge ACTIVE ({self.tx_rate_hz:.0f} Hz, 4-stage pre-arm safety): {mapping}'
            )
        else:
            self.get_logger().info(
                'Pluto Hardware MSP Bridge in simulation standby (set DRONE_IPS or -p drone_ips:=... for physical Plutos).'
            )

    def _publish_drona_pluto_msg(self, idx: int, r: int, p: int, t: int, y: int, aux4: int):
        if _DronaPlutoMsg is None:
            return
        msg = _DronaPlutoMsg()
        for field, val in (
            ('rcRoll', r), ('rcPitch', p), ('rcThrottle', t), ('rcYaw', y),
            ('rcAUX1', 1500), ('rcAUX2', 1500), ('rcAUX3', 1500), ('rcAUX4', aux4),
        ):
            if hasattr(msg, field):
                setattr(msg, field, int(val))
        if idx in self.pluto_msg_pubs:
            self.pluto_msg_pubs[idx].publish(msg)
        if self.single_pluto_pub is not None and idx == 0:
            self.single_pluto_pub.publish(msg)

    def _publish_battery_cb(self):
        for idx, ep in self.endpoints.items():
            if ep.battery_v is not None:
                self.bat_pubs[idx].publish(Float32(data=float(ep.battery_v)))
                if ep.battery_v < 3.55 and idx not in self.low_bat_warned:
                    self.low_bat_warned.add(idx)
                    self.get_logger().warn(
                        f'[LOW BATTERY] drone_{idx} at {ep.battery_v:.2f}V! Recommend Safe Land immediately.'
                    )
                elif ep.battery_v >= 3.65:
                    self.low_bat_warned.discard(idx)

    def _estop_cb(self, _msg: Empty):
        self.estop_latched = True
        now_mono = time.monotonic()
        for idx, ep in self.endpoints.items():
            ep.send_rc(1500, 1500, 1000, 1500, arm_enable=False, now_mono=now_mono)
            self._publish_drona_pluto_msg(idx, 1500, 1500, 1000, 1500, 1000)
        if self.endpoints:
            self.get_logger().warn('[E-STOP] Disarmed all physical Pluto drones immediately!')

    def _reset_cb(self, _msg: Empty):
        self.estop_latched = False

    def _set_drone_ips_cb(self, msg: String):
        now_mono = time.monotonic()
        for ep in self.endpoints.values():
            ep.send_rc(1500, 1500, 1000, 1500, arm_enable=False, now_mono=now_mono)
            ep.close_socket()

        ips_raw = str(msg.data).strip()
        ip_specs = [sp.strip() for sp in ips_raw.split(',') if sp.strip()]
        new_endpoints = {}
        for sp in ip_specs[:self.max_drones]:
            idx = len(new_endpoints)
            try:
                new_endpoints[idx] = _PlutoEndpoint(
                    idx,
                    sp,
                    default_port=self.msp_port,
                    protocol=self.protocol,
                    pre_arm_s=self.pre_arm_s,
                    arm_latch_s=self.arm_latch_s,
                )
            except ValueError as exc:
                self.get_logger().warn(f'[HW BRIDGE] Ignoring invalid endpoint spec "{sp}": {exc}')

        self.endpoints = new_endpoints
        self.drone_ips_str = ips_raw
        self.estop_latched = False
        self.low_bat_warned.clear()
        if self.endpoints:
            mapping = ', '.join(
                f'D{i}->{ep.ip}:{ep.port}' + (f'@{ep.bind_target}' if ep.bind_target else '') + f'/{ep.protocol}'
                for i, ep in self.endpoints.items()
            )
            self.get_logger().info(f'Updated live Pluto Hardware MSP endpoints: {mapping}')
        else:
            self.get_logger().info('Cleared Pluto Hardware MSP endpoints (simulation standby).')
        self._publish_hw_status_cb()

    def _publish_hw_status_cb(self):
        payload = {
            'drone_ips': self.drone_ips_str,
            'drones': [
                {
                    'id': idx,
                    'endpoint': f'{ep.ip}:{ep.port}',
                    'connected': bool(ep.connected),
                    'armed': bool(ep.armed),
                    'battery_v': (round(float(ep.battery_v), 2) if ep.battery_v is not None else None),
                }
                for idx, ep in sorted(self.endpoints.items())
            ],
        }
        self.hw_status_pub.publish(String(data=json.dumps(payload)))

    def _set_num_drones_cb(self, msg: Int32):
        new_n = max(1, min(self.max_drones, int(msg.data)))
        now_mono = time.monotonic()
        for idx, ep in self.endpoints.items():
            if idx >= new_n:
                ep.send_rc(1500, 1500, 1000, 1500, arm_enable=False, now_mono=now_mono)
        self.num_drones = new_n

    def _rc_cb(self, drone_idx: int, msg: Int32MultiArray):
        if len(msg.data) >= 4:
            self.latest_rc[drone_idx] = [int(v) for v in msg.data[:4]]
            self.last_rc_mono[drone_idx] = time.monotonic()

    def _tx_loop(self):
        now_mono = time.monotonic()
        target_indices = [
            idx for idx in sorted(set(self.endpoints.keys()) | set(self.pluto_msg_pubs.keys()))
            if idx < self.num_drones
        ]
        for idx in target_indices:
            ep = self.endpoints.get(idx)
            if self.estop_latched:
                if ep is not None:
                    ep.send_rc(1500, 1500, 1000, 1500, arm_enable=False, now_mono=now_mono)
                self._publish_drona_pluto_msg(idx, 1500, 1500, 1000, 1500, 1000)
                continue

            rc = self.latest_rc.get(idx)
            age = now_mono - self.last_rc_mono.get(idx, 0.0)
            if rc is None or age > 0.50:
                # Failsafe on controller timeout: cut/disarm if >2.0s stale or not yet armed; gentle descent if mid-flight
                if ep is not None:
                    keep_flying = ep.armed and age <= 2.0
                    t_fail = 1440 if keep_flying else 1000
                    ep.send_rc(1500, 1500, t_fail, 1500, arm_enable=keep_flying, now_mono=now_mono)
                    self._publish_drona_pluto_msg(idx, 1500, 1500, t_fail, 1500, 1500 if keep_flying else 1000)
                continue

            arm_en = (rc[2] > 1050)
            if ep is not None:
                ep.send_rc(rc[0], rc[1], rc[2], rc[3], arm_enable=arm_en, now_mono=now_mono)
            self._publish_drona_pluto_msg(idx, rc[0], rc[1], rc[2], rc[3], 1500 if arm_en else 1000)

    def destroy_node(self):
        now_mono = time.monotonic()
        for ep in self.endpoints.values():
            ep.send_rc(1500, 1500, 1000, 1500, arm_enable=False, now_mono=now_mono)
            ep.close_socket()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PlutoHardwareBridge()
    ext_exc = getattr(rclpy.executors, 'ExternalShutdownException', KeyboardInterrupt)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ext_exc):
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
