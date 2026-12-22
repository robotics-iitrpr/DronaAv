import hashlib
import socket
import struct
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

from plutodrone.Common import writeSock

MSP_API_VERSION = 1
MSP_FC_VARIANT = 2
MSP_FC_VERSION = 3
MSP_BOARD_INFO = 4
MSP_BUILD_INFO = 5
MSP_MODE_RANGES = 34
MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_MOTOR = 104
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_PID = 112
MSP_BOXNAMES = 116
MSP_BOXIDS = 119
MSP_UID = 160
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205
MSP_MAG_CALIBRATION = 206
MSP_SET_MOTOR = 214
MSP_SET_POS = 216
MSP_SET_COMMAND = 217
MSP_SET_ACC_TRIM = 239
MSP_ACC_TRIM = 240
MSP_EEPROM_WRITE = 250

IDLE = 0
HEADER_START = 1
HEADER_M = 2
HEADER_ARROW = 3
HEADER_SIZE = 4
HEADER_CMD = 5
HEADER_ERR = 6

MSP_HEADER = '$M<'

HARD_MAX_MOTOR_TEST_PWM = 1300
HARD_MAX_MOTOR_TEST_DURATION_MS = 2000
MOTOR_IDLE_PWM = 1000
DISARMED_AUX4_PWM = 1200
ARMED_AUX4_THRESHOLD = 1400


def build_safe_motor_pulse(
    request: Dict[str, Any],
    is_armed: bool,
    is_airborne: bool,
    motor_msp_slots: List[int],
    default_pwm: int = 1150,
    max_pwm: int = HARD_MAX_MOTOR_TEST_PWM,
    max_duration_ms: int = HARD_MAX_MOTOR_TEST_DURATION_MS,
) -> Tuple[bool, str, List[int], int]:
    """Validate and construct an 8-slot MSP_SET_MOTOR pulse with hard safety interlocks."""
    action = str(request.get('action', 'SPIN')).strip().upper()
    if action in ('STOP', 'STOP_ALL') or request.get('stop') is True:
        return True, 'STOP', [MOTOR_IDLE_PWM] * 8, 0

    if is_armed:
        return (
            False,
            'Rejected motor test: drone is ARMED (AUX4 >= 1400). Disarm first.',
            [MOTOR_IDLE_PWM] * 8,
            0,
        )
    if is_airborne:
        return (
            False,
            'Rejected motor test: drone altitude indicates airborne state.',
            [MOTOR_IDLE_PWM] * 8,
            0,
        )

    eff_max_pwm = min(HARD_MAX_MOTOR_TEST_PWM, max(MOTOR_IDLE_PWM, int(max_pwm)))
    eff_max_dur = min(HARD_MAX_MOTOR_TEST_DURATION_MS, max(100, int(max_duration_ms)))

    raw_pwm = int(request.get('pwm', default_pwm))
    if raw_pwm <= MOTOR_IDLE_PWM:
        return True, 'STOP', [MOTOR_IDLE_PWM] * 8, 0
    safe_pwm = max(1050, min(eff_max_pwm, raw_pwm))

    raw_dur = int(request.get('duration_ms', 1200))
    safe_dur = max(100, min(eff_max_dur, raw_dur))

    slots_map = list(motor_msp_slots) if len(motor_msp_slots) == 4 else [0, 1, 2, 3]
    pwms_8 = [MOTOR_IDLE_PWM] * 8

    motor_labels = {'M5': 0, 'M6': 1, 'M7': 2, 'M8': 3}
    target_motors = request.get('motors')
    if isinstance(target_motors, list) and len(target_motors) > 0:
        for item in target_motors:
            key = str(item).strip().upper()
            if key in motor_labels:
                msp_idx = int(slots_map[motor_labels[key]])
                if 0 <= msp_idx < 8:
                    pwms_8[msp_idx] = safe_pwm
            else:
                try:
                    direct_idx = int(item)
                    if 0 <= direct_idx < 8:
                        pwms_8[direct_idx] = safe_pwm
                except (TypeError, ValueError):
                    continue
    elif 'motor_id' in request and request.get('motor_id') is not None:
        key = str(request.get('motor_id')).strip().upper()
        if key in motor_labels:
            msp_idx = int(slots_map[motor_labels[key]])
            if 0 <= msp_idx < 8:
                pwms_8[msp_idx] = safe_pwm
        else:
            try:
                direct_idx = int(key)
                if 0 <= direct_idx < 8:
                    pwms_8[direct_idx] = safe_pwm
            except ValueError:
                pass
    else:
        for msp_idx in slots_map:
            if 0 <= int(msp_idx) < 8:
                pwms_8[int(msp_idx)] = safe_pwm

    if all(v == MOTOR_IDLE_PWM for v in pwms_8):
        return False, 'No valid motor slot selected for motor test.', pwms_8, 0

    return True, f'PWM={safe_pwm} for {safe_dur} ms', pwms_8, safe_dur


class Protocol:
    """Thread-safe per-instance MagisV2 / MultiWii MSP v1 encoder & signed decoder.

    Unifies real-time telemetry, safe MSP_SET_MOTOR bench testing, and deep
    MagisV2 FC identity/mode/PID/BMS diagnostics on a single isolated instance.
    """

    def __init__(self, sock: Optional[socket.socket] = None) -> None:
        self.sock: Optional[socket.socket] = sock
        self.inputBuffer = bytearray(1024)
        self.bufferIndex = 0
        self._payload_limit = 1024

        self._data_lock = threading.Lock()
        self._write_lock = threading.Lock()

        # Per-instance decoded telemetry (isolated across multi-drone instances)
        self.roll: float = 0.0
        self.pitch: float = 0.0
        self.yaw: float = 0.0
        self.battery: float = 0.0
        self.rssi: int = 0
        self.acc_x: float = 0.0
        self.acc_y: float = 0.0
        self.acc_z: float = 0.0
        self.gyro_x: float = 0.0
        self.gyro_y: float = 0.0
        self.gyro_z: float = 0.0
        self.mag_x: float = 0.0
        self.mag_y: float = 0.0
        self.mag_z: float = 0.0
        self.alt: float = 0.0
        self.vario: int = 0

        self.current_ma: int = 0
        self.mah_drawn: int = 0
        self.mah_remaining: int = 0
        self.battery_soc: int = 0
        self.battery_warning: int = 0

        self.fc_version_major: int = 0
        self.fc_version_minor: int = 0
        self.fc_version_patch: int = 0
        self.cycle_time_us: int = 0
        self.i2c_errors: int = 0
        self.sensor_mask: int = 0
        self.active_box_flags: int = 0
        self.profile: Optional[int] = None

        self.trim_roll: int = 0
        self.trim_pitch: int = 0
        self.trim_received: bool = False

        self.rc_roll: int = 1500
        self.rc_pitch: int = 1500
        self.rc_yaw: int = 1500
        self.rc_throttle: int = 1000
        self.rc_aux1: int = 1500
        self.rc_aux2: int = 1500
        self.rc_aux3: int = 1500
        self.rc_aux4: int = 1200

        self.msp_motor: List[int] = [1000] * 8
        self.last_rx_monotonic: float = 0.0

        # Extended MagisV2 / Primus V5 static & mode diagnostics
        self.variant: Optional[str] = None
        self.board_name: Optional[str] = None
        self.build_date: Optional[str] = None
        self.build_time: Optional[str] = None
        self.version_info: Optional[str] = None
        self.uid: Optional[str] = None
        self.pid_bytes: Optional[List[int]] = None
        self.pid_hash: Optional[str] = None
        self.box_names: List[str] = []
        self.box_ids: List[int] = []
        self.mode_ranges: List[Dict[str, int]] = []
        self.sensors: Optional[Dict[str, bool]] = None
        self.active_modes: List[str] = []
        self.status_rx_time: float = 0.0
        self.analog_rx_time: float = 0.0
        self.motor_rx_time: float = 0.0
        self.rc_rx_time: float = 0.0
        self._received_static_cmds: set = set()

    def set_socket(self, sock: Optional[socket.socket]) -> None:
        with self._write_lock:
            self.sock = sock

    def has_static_cmd(self, cmd_id: int) -> bool:
        with self._data_lock:
            return cmd_id in self._received_static_cmds

    def reset_static_cmds(self) -> None:
        with self._data_lock:
            self._received_static_cmds.clear()

    def _remaining_bytes(self) -> int:
        return max(0, self._payload_limit - self.bufferIndex)

    @staticmethod
    def _decode_active_modes(flags: Optional[int], box_names: List[str]) -> List[str]:
        if flags is None or not box_names:
            return []
        return [box_names[i] for i in range(len(box_names)) if (flags & (1 << i))]

    def read8(self) -> int:
        if self.bufferIndex >= len(self.inputBuffer):
            return 0
        val = self.inputBuffer[self.bufferIndex] & 0xFF
        self.bufferIndex += 1
        return val

    def read16(self) -> int:
        return self.read_u16()

    def read32(self) -> int:
        return self.read_u32()

    def read_u16(self) -> int:
        b0 = self.read8()
        b1 = self.read8()
        return b0 | (b1 << 8)

    def read_s16(self) -> int:
        value = self.read_u16()
        if value >= 32768:
            value -= 65536
        return value

    def read_u32(self) -> int:
        b0 = self.read8()
        b1 = self.read8()
        b2 = self.read8()
        b3 = self.read8()
        return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)

    def read_s32(self) -> int:
        value = self.read_u32()
        if value >= 2147483648:
            value -= 4294967296
        return value

    def evaluateCommand(self, command: int, payload_size: Optional[int] = None) -> None:
        """Decode an incoming MSP command frame into thread-safe per-instance fields."""
        data_size = (
            int(payload_size)
            if payload_size is not None
            else len(self.inputBuffer)
        )
        self._payload_limit = data_size
        now_mono = time.monotonic()
        now_wall = time.time()
        raw = bytes(self.inputBuffer[:data_size]) if payload_size is not None and data_size > 0 else b''

        if command == MSP_FC_VARIANT and data_size >= 4 and raw:
            variant = raw.decode('ascii', errors='replace').strip('\x00 ')
            with self._data_lock:
                self.variant = variant
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_FC_VERSION and self._remaining_bytes() >= 3:
            v_maj = self.read8()
            v_min = self.read8()
            v_pat = self.read8()
            with self._data_lock:
                self.fc_version_major = v_maj
                self.fc_version_minor = v_min
                self.fc_version_patch = v_pat
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_BOARD_INFO and data_size >= 4 and raw:
            name_len = struct.unpack_from('<H', raw, 0)[0]
            if 2 + name_len <= data_size and name_len > 0:
                board_name = raw[2:2 + name_len].decode('ascii', errors='replace').strip('\x00 ')
            else:
                board_name = raw.decode('ascii', errors='replace').strip('\x00 ')
            with self._data_lock:
                self.board_name = board_name
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_BUILD_INFO and data_size >= 19 and raw:
            build_date = raw[:11].decode('ascii', errors='replace').strip('\x00 ')
            build_time = raw[11:19].decode('ascii', errors='replace').strip('\x00 ')
            version_info = raw[19:].decode('ascii', errors='replace').strip('\x00 ') if data_size > 19 else ''
            with self._data_lock:
                self.build_date = build_date
                self.build_time = build_time
                self.version_info = version_info
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_UID and data_size >= 12 and raw:
            u0, u1, u2 = struct.unpack_from('<III', raw, 0)
            uid_str = f'{u0:08x}-{u1:08x}-{u2:08x}'
            with self._data_lock:
                self.uid = uid_str
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_PID and data_size >= 3 and raw:
            pid_list = list(raw)
            pid_hash = hashlib.sha256(raw).hexdigest()[:12]
            with self._data_lock:
                self.pid_bytes = pid_list
                self.pid_hash = pid_hash
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_BOXNAMES and data_size > 0 and raw:
            names = [item for item in raw.decode('ascii', errors='replace').split(';') if item]
            with self._data_lock:
                self.box_names = names
                self.active_modes = self._decode_active_modes(self.active_box_flags, names)
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_BOXIDS and data_size > 0 and raw:
            with self._data_lock:
                self.box_ids = list(raw)
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_MODE_RANGES and data_size >= 4 and raw:
            ranges: List[Dict[str, int]] = []
            for off in range(0, data_size - 3, 4):
                box_id, aux_ch, start_step, end_step = struct.unpack_from('<BBBB', raw, off)
                if start_step != end_step:
                    ranges.append({
                        'box_id': box_id,
                        'aux_channel': aux_ch + 1,
                        'start_us': 900 + start_step * 25,
                        'end_us': 900 + end_step * 25,
                    })
            with self._data_lock:
                self.mode_ranges = ranges
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_STATUS and self._remaining_bytes() >= 10:
            cyc = self.read_u16()
            i2c_err = self.read_u16()
            sensors_mask = self.read_u16()
            flags = self.read_u32()
            profile = self.read8() if self._remaining_bytes() >= 1 else None
            with self._data_lock:
                self.cycle_time_us = cyc
                self.i2c_errors = i2c_err
                self.sensor_mask = sensors_mask
                self.sensors = {
                    'ACC': bool(sensors_mask & (1 << 0)),
                    'BARO': bool(sensors_mask & (1 << 1)),
                    'MAG': bool(sensors_mask & (1 << 2)),
                    'GPS': bool(sensors_mask & (1 << 3)),
                    'SONAR': bool(sensors_mask & (1 << 4)),
                }
                self.active_box_flags = flags
                self.active_modes = self._decode_active_modes(flags, self.box_names)
                if profile is not None:
                    self.profile = profile
                self.status_rx_time = now_wall
                self.last_rx_monotonic = now_mono

        elif command == MSP_RAW_IMU and self._remaining_bytes() >= 18:
            ax = float(self.read_s16())
            ay = float(self.read_s16())
            az = float(self.read_s16())
            gx = float(self.read_s16())
            gy = float(self.read_s16())
            gz = float(self.read_s16())
            mx = float(self.read_s16())
            my = float(self.read_s16())
            mz = float(self.read_s16())
            with self._data_lock:
                self.acc_x, self.acc_y, self.acc_z = ax, ay, az
                self.gyro_x, self.gyro_y, self.gyro_z = gx, gy, gz
                self.mag_x, self.mag_y, self.mag_z = mx, my, mz
                self.last_rx_monotonic = now_mono

        elif command == MSP_ATTITUDE and self._remaining_bytes() >= 6:
            r_deg = self.read_s16() / 10.0
            p_deg = self.read_s16() / 10.0
            y_deg = float(self.read_s16())
            with self._data_lock:
                self.roll = r_deg
                self.pitch = p_deg
                self.yaw = y_deg
                self.last_rx_monotonic = now_mono

        elif command == MSP_ALTITUDE and self._remaining_bytes() >= 4:
            alt_m = self.read_s32() / 100.0
            vario_cms = self.read_s16() if self._remaining_bytes() >= 2 else 0
            with self._data_lock:
                self.alt = alt_m
                self.vario = vario_cms
                self.last_rx_monotonic = now_mono

        elif command == MSP_ANALOG and self._remaining_bytes() >= 3:
            rem = self._remaining_bytes()
            if rem >= 9:
                # MagisV2 Primus V5 extended MSP_ANALOG: uint16 mV + 3x uint16 + soc + warn
                bat_v = self.read_u16() / 1000.0
                curr = self.read_u16()
                drawn = self.read_u16()
                rem_mah = self.read_u16()
                soc = self.read8()
                warn = self.read8() if self._remaining_bytes() >= 1 else 0
                rssi_val = 0
            else:
                # Classic 7-byte MultiWii MSP_ANALOG fallback (decivolts)
                bat_v = self.read8() / 10.0
                drawn = self.read_u16() if self._remaining_bytes() >= 2 else 0
                rssi_val = self.read_u16() if self._remaining_bytes() >= 2 else 0
                curr = self.read_s16() if self._remaining_bytes() >= 2 else 0
                rem_mah = 0
                soc = int(max(0.0, min(100.0, (bat_v - 3.35) / (4.20 - 3.35) * 100.0)))
                warn = 0
            with self._data_lock:
                self.battery = bat_v
                self.current_ma = curr
                self.mah_drawn = drawn
                self.mah_remaining = rem_mah
                self.battery_soc = soc
                self.battery_warning = warn
                self.rssi = rssi_val
                self.analog_rx_time = now_wall
                self.last_rx_monotonic = now_mono

        elif command == MSP_MOTOR and self._remaining_bytes() >= 8:
            count = min(8, self._remaining_bytes() // 2)
            vals = [self.read_u16() for _ in range(count)]
            while len(vals) < 8:
                vals.append(1000)
            with self._data_lock:
                self.msp_motor = vals
                self.motor_rx_time = now_wall
                self.last_rx_monotonic = now_mono

        elif command == MSP_ACC_TRIM and self._remaining_bytes() >= 4:
            tp = self.read_s16()
            tr = self.read_s16()
            with self._data_lock:
                self.trim_pitch = tp
                self.trim_roll = tr
                self.trim_received = True
                self._received_static_cmds.add(command)
                self.last_rx_monotonic = now_mono

        elif command == MSP_RC and self._remaining_bytes() >= 16:
            r = self.read_u16()
            p = self.read_u16()
            y = self.read_u16()
            t = self.read_u16()
            a1 = self.read_u16()
            a2 = self.read_u16()
            a3 = self.read_u16()
            a4 = self.read_u16()
            with self._data_lock:
                self.rc_roll = r
                self.rc_pitch = p
                self.rc_yaw = y
                self.rc_throttle = t
                self.rc_aux1 = a1
                self.rc_aux2 = a2
                self.rc_aux3 = a3
                self.rc_aux4 = a4
                self.rc_rx_time = now_wall
                self.last_rx_monotonic = now_mono

    def returnData(
        self,
    ) -> Tuple[
        float, float, float, float, int,
        float, float, float, float, float, float,
        float, float, float, float,
        int, int, int, int, int, int, int, int,
    ]:
        """Backward-compatible 23-field tuple used by PlutoPilot.srv."""
        with self._data_lock:
            return (
                self.roll,
                self.pitch,
                self.yaw,
                self.battery,
                self.rssi,
                self.acc_x,
                self.acc_y,
                self.acc_z,
                self.gyro_x,
                self.gyro_y,
                self.gyro_z,
                self.mag_x,
                self.mag_y,
                self.mag_z,
                self.alt,
                self.rc_aux1,
                self.rc_aux2,
                self.rc_aux3,
                self.rc_aux4,
                self.rc_throttle,
                self.rc_pitch,
                self.rc_yaw,
                self.rc_roll,
            )

    def returnExtendedStatus(self) -> Dict[str, Any]:
        """Unified superset telemetry & MagisV2 diagnostics snapshot for /d{id}_fc_status."""
        now_mono = time.monotonic()
        with self._data_lock:
            age_ms = (
                round((now_mono - self.last_rx_monotonic) * 1000.0, 1)
                if self.last_rx_monotonic > 0.0
                else -1.0
            )
            return {
                'roll_deg': round(float(self.roll), 3),
                'pitch_deg': round(float(self.pitch), 3),
                'yaw_deg': round(float(self.yaw), 3),
                'acc_x': float(self.acc_x),
                'acc_y': float(self.acc_y),
                'acc_z': float(self.acc_z),
                'gyro_x': float(self.gyro_x),
                'gyro_y': float(self.gyro_y),
                'gyro_z': float(self.gyro_z),
                'mag_x': float(self.mag_x),
                'mag_y': float(self.mag_y),
                'mag_z': float(self.mag_z),
                'alt_m': round(float(self.alt), 4),
                'vario_cms': int(self.vario),
                'battery_v': round(float(self.battery), 3),
                'battery_soc': int(self.battery_soc),
                'battery_soc_pct': int(self.battery_soc),
                'battery_warning': int(self.battery_warning),
                'current_ma': int(self.current_ma),
                'mah_drawn': int(self.mah_drawn),
                'mah_remaining': int(self.mah_remaining),
                'rssi': int(self.rssi),
                'msp_motor': list(self.msp_motor),
                'motors': list(self.msp_motor[:4]),
                'rc_channels': [
                    int(self.rc_roll),
                    int(self.rc_pitch),
                    int(self.rc_throttle),
                    int(self.rc_yaw),
                    int(self.rc_aux1),
                    int(self.rc_aux2),
                    int(self.rc_aux3),
                    int(self.rc_aux4),
                ],
                'trim_roll': int(self.trim_roll) if self.trim_received else None,
                'trim_pitch': int(self.trim_pitch) if self.trim_received else None,
                'cycle_time_us': int(self.cycle_time_us),
                'i2c_errors': int(self.i2c_errors),
                'sensor_mask': int(self.sensor_mask),
                'sensors': dict(self.sensors) if self.sensors is not None else None,
                'flight_mode_flags': int(self.active_box_flags),
                'active_modes': list(self.active_modes),
                'box_names': list(self.box_names),
                'box_ids': list(self.box_ids),
                'mode_ranges': list(self.mode_ranges),
                'profile': self.profile,
                'variant': self.variant,
                'board_name': self.board_name,
                'build_date': self.build_date,
                'build_time': self.build_time,
                'version_info': self.version_info,
                'fc_version': (
                    f'{self.fc_version_major}.{self.fc_version_minor}.{self.fc_version_patch}'
                    if (self.fc_version_major or self.fc_version_minor or self.fc_version_patch)
                    else None
                ),
                'uid': self.uid,
                'pid_hash': self.pid_hash,
                'status_rx_time': self.status_rx_time,
                'analog_rx_time': self.analog_rx_time,
                'motor_rx_time': self.motor_rx_time,
                'rc_rx_time': self.rc_rx_time,
                'last_rx_age_ms': age_ms,
                'tcp_age_ms': age_ms,
            }

    def returnDiagnostics(self) -> Dict[str, Any]:
        """Alias of returnExtendedStatus for backward compatibility with preflight tools."""
        return self.returnExtendedStatus()

    def createPacketMSP(self, msp: int, payload: Sequence[int]) -> List[int]:
        bf = [ord(char) & 0xFF for char in MSP_HEADER]
        checksum = 0
        pl_size = len(payload) & 0xFF
        bf.append(pl_size)
        checksum ^= pl_size

        bf.append(msp & 0xFF)
        checksum ^= msp & 0xFF

        for byte_val in payload:
            masked = int(byte_val) & 0xFF
            bf.append(masked)
            checksum ^= masked

        bf.append(checksum & 0xFF)
        return bf

    def sendRequestMSP(self, data: Sequence[int]) -> None:
        with self._write_lock:
            if self.sock is None:
                raise ConnectionError('Pluto TCP socket is not connected')
            result = writeSock(self.sock, data)
            if result == -1:
                raise ConnectionError('Failed to send MSP packet to Pluto')

    def sendRequestMSP_SET_RAW_RC(self, channels: Sequence[int]) -> None:
        rc_signals = [0] * 16
        index = 0
        for i in range(8):
            ch = max(1000, min(2000, int(channels[i])))
            rc_signals[index] = ch & 0xFF
            rc_signals[index + 1] = (ch >> 8) & 0xFF
            index += 2
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_RAW_RC, rc_signals))

    def sendRequestMSP_SET_MOTOR(self, motor_pwms_8: Sequence[int]) -> List[int]:
        """Encode and transmit MSP_SET_MOTOR (214) with 8 x uint16 LE motor PWMs."""
        if len(motor_pwms_8) != 8:
            raise ValueError(f'MSP_SET_MOTOR expects 8 motor slots, got {len(motor_pwms_8)}')
        payload = [0] * 16
        idx = 0
        for slot_val in motor_pwms_8:
            clamped = max(1000, min(2000, int(slot_val)))
            payload[idx] = clamped & 0xFF
            payload[idx + 1] = (clamped >> 8) & 0xFF
            idx += 2
        packet = self.createPacketMSP(MSP_SET_MOTOR, payload)
        self.sendRequestMSP(packet)
        return packet

    def sendRequestMSP_SET_POS(self, posArray: Sequence[int]) -> None:
        pos_data = [0] * 8
        index = 0
        for i in range(4):
            val = int(posArray[i])
            pos_data[index] = val & 0xFF
            pos_data[index + 1] = (val >> 8) & 0xFF
            index += 2
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_POS, pos_data))

    def sendRequestMSP_SET_COMMAND(self, commandType: int) -> None:
        payload = [int(commandType) & 0xFF]
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_COMMAND, payload))

    def sendRequestMSP_GET_DEBUG(self, requests: Sequence[int]) -> None:
        for req in requests:
            self.sendRequestMSP(self.createPacketMSP(int(req), []))

    def sendRequestMSP_SET_ACC_TRIM(self, trim_roll: int, trim_pitch: int) -> None:
        payload = [
            int(trim_pitch) & 0xFF,
            (int(trim_pitch) >> 8) & 0xFF,
            int(trim_roll) & 0xFF,
            (int(trim_roll) >> 8) & 0xFF,
        ]
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_ACC_TRIM, payload))

    def sendRequestMSP_ACC_TRIM(self) -> None:
        self.sendRequestMSP(self.createPacketMSP(MSP_ACC_TRIM, []))

    def sendRequestMSP_ACC_CALIBRATION(self) -> None:
        self.sendRequestMSP(self.createPacketMSP(MSP_ACC_CALIBRATION, []))

    def sendRequestMSP_MAG_CALIBRATION(self) -> None:
        self.sendRequestMSP(self.createPacketMSP(MSP_MAG_CALIBRATION, []))

    def sendRequestMSP_EEPROM_WRITE(self) -> None:
        self.sendRequestMSP(self.createPacketMSP(MSP_EEPROM_WRITE, []))
