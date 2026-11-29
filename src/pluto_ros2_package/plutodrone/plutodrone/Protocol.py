import hashlib
import struct
import threading
import time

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

MSP_HEADER = "$M<"

alt = 0.0
roll = 0
pitch = 0
yaw = 0
battery = 0.0
rssi = 0
acc_x = 0.0
acc_y = 0.0
acc_z = 0.0
gyro_x = 0.0
gyro_y = 0.0
gyro_z = 0.0
mag_x = 0.0
mag_y = 0.0
mag_z = 0.0

vario = 0
current = 0
mah_drawn = 0
mah_remaining = 0
battery_soc = 0
battery_warning = 0

FC_versionMajor = 0
FC_versionMinor = 0
FC_versionPatchLevel = 0

trim_roll = 0
trim_pitch = 0

rc_throttle = 1500
rc_roll = 1500
rc_pitch = 1500
rc_yaw = 1500
rc_aux1 = 1500
rc_aux2 = 1500
rc_aux3 = 1500
rc_aux4 = 1500


class Protocol:

    def __init__(self, sock):
        self.sock = sock
        self.inputBuffer = bytearray(1024)
        self.bufferIndex = 0
        self._write_lock = threading.Lock()
        self._diag_lock = threading.Lock()

        # Extended MagisV2 / Primus V5 diagnostics (published on /dN_fc_status)
        self._diag = {
            "variant": None,
            "board_name": None,
            "build_date": None,
            "build_time": None,
            "version_info": None,
            "uid": None,
            "pid_bytes": None,
            "pid_hash": None,
            "box_names": [],
            "box_ids": [],
            "mode_ranges": [],
            "cycle_time_us": None,
            "i2c_errors": None,
            "sensor_mask": None,
            "sensors": None,
            "flight_mode_flags": None,
            "active_modes": [],
            "profile": None,
            "motors": None,
            "rc": None,
            "trim_pitch": None,
            "trim_roll": None,
            "battery_v": None,
            "current_ma": None,
            "mah_drawn": None,
            "mah_remaining": None,
            "battery_soc_pct": None,
            "battery_warning": None,
            "vario_cms": None,
            "status_rx_time": 0.0,
            "analog_rx_time": 0.0,
            "motor_rx_time": 0.0,
            "rc_rx_time": 0.0,
        }
        self._received_static_cmds = set()

    def has_static_cmd(self, cmd_id):
        with self._diag_lock:
            return cmd_id in self._received_static_cmds

    def read8(self):
        val = self.inputBuffer[self.bufferIndex] & 0xFF
        self.bufferIndex += 1
        return val

    def read16(self):
        val1 = self.inputBuffer[self.bufferIndex] & 0xFF
        self.bufferIndex += 1
        val2 = (self.inputBuffer[self.bufferIndex] << 8)
        self.bufferIndex += 1
        return val1 + val2

    def read32(self):
        val1 = self.inputBuffer[self.bufferIndex] & 0xFF
        self.bufferIndex += 1
        val2 = (self.inputBuffer[self.bufferIndex] & 0xFF) << 8
        self.bufferIndex += 1
        val3 = (self.inputBuffer[self.bufferIndex] & 0xFF) << 16
        self.bufferIndex += 1
        val4 = (self.inputBuffer[self.bufferIndex] & 0xFF) << 24
        self.bufferIndex += 1
        return val1 + val2 + val3 + val4

    def read_u16(self):
        b0 = self.read8()
        b1 = self.read8()
        return b0 | (b1 << 8)

    def read_s16(self):
        value = self.read_u16()
        if value >= 32768:
            value -= 65536
        return value

    def read_u32(self):
        b0 = self.read8()
        b1 = self.read8()
        b2 = self.read8()
        b3 = self.read8()
        return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)

    def read_s32(self):
        value = self.read_u32()
        if value >= 2147483648:
            value -= 4294967296
        return value

    def _decode_active_modes(self, flags, box_names):
        if flags is None or not box_names:
            return []
        return [box_names[i] for i in range(len(box_names)) if (flags & (1 << i))]

    def evaluateCommand(self, command, data_size=0):
        global roll, pitch, yaw, battery, rssi
        global acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z
        global mag_x, mag_y, mag_z, alt, vario
        global current, mah_drawn, mah_remaining, battery_soc, battery_warning
        global rc_aux1, rc_aux2, rc_aux3, rc_aux4
        global rc_throttle, rc_pitch, rc_yaw, rc_roll
        global FC_versionMajor, FC_versionMinor, FC_versionPatchLevel, trim_roll, trim_pitch

        now = time.time()
        raw = bytes(self.inputBuffer[:data_size]) if data_size > 0 else b""

        if command == MSP_FC_VARIANT and data_size >= 4:
            variant = raw.decode("ascii", errors="replace").strip("\x00 ")
            with self._diag_lock:
                self._diag["variant"] = variant
                self._received_static_cmds.add(command)

        elif command == MSP_FC_VERSION:
            FC_versionMajor = self.read8()
            FC_versionMinor = self.read8()
            FC_versionPatchLevel = self.read8()

        elif command == MSP_BOARD_INFO and data_size >= 4:
            name_len = struct.unpack_from("<H", raw, 0)[0]
            if 2 + name_len <= data_size and name_len > 0:
                board_name = raw[2:2 + name_len].decode("ascii", errors="replace").strip("\x00 ")
            else:
                board_name = raw.decode("ascii", errors="replace").strip("\x00 ")
            with self._diag_lock:
                self._diag["board_name"] = board_name
                self._received_static_cmds.add(command)

        elif command == MSP_BUILD_INFO and data_size >= 19:
            build_date = raw[:11].decode("ascii", errors="replace").strip("\x00 ")
            build_time = raw[11:19].decode("ascii", errors="replace").strip("\x00 ")
            version_info = raw[19:].decode("ascii", errors="replace").strip("\x00 ") if data_size > 19 else ""
            with self._diag_lock:
                self._diag["build_date"] = build_date
                self._diag["build_time"] = build_time
                self._diag["version_info"] = version_info
                self._received_static_cmds.add(command)

        elif command == MSP_UID and data_size >= 12:
            u0, u1, u2 = struct.unpack_from("<III", raw, 0)
            uid_str = f"{u0:08x}-{u1:08x}-{u2:08x}"
            with self._diag_lock:
                self._diag["uid"] = uid_str
                self._received_static_cmds.add(command)

        elif command == MSP_PID and data_size >= 3:
            pid_list = list(raw)
            pid_hash = hashlib.sha256(raw).hexdigest()[:12]
            with self._diag_lock:
                self._diag["pid_bytes"] = pid_list
                self._diag["pid_hash"] = pid_hash
                self._received_static_cmds.add(command)

        elif command == MSP_BOXNAMES and data_size > 0:
            names = [item for item in raw.decode("ascii", errors="replace").split(";") if item]
            with self._diag_lock:
                self._diag["box_names"] = names
                self._diag["active_modes"] = self._decode_active_modes(
                    self._diag["flight_mode_flags"], names
                )
                self._received_static_cmds.add(command)

        elif command == MSP_BOXIDS and data_size > 0:
            with self._diag_lock:
                self._diag["box_ids"] = list(raw)
                self._received_static_cmds.add(command)

        elif command == MSP_MODE_RANGES and data_size >= 4:
            ranges = []
            for off in range(0, data_size - 3, 4):
                box_id, aux_ch, start_step, end_step = struct.unpack_from("<BBBB", raw, off)
                if start_step != end_step:
                    ranges.append({
                        "box_id": box_id,
                        "aux_channel": aux_ch + 1,
                        "start_us": 900 + start_step * 25,
                        "end_us": 900 + end_step * 25,
                    })
            with self._diag_lock:
                self._diag["mode_ranges"] = ranges
                self._received_static_cmds.add(command)

        elif command == MSP_STATUS:
            cycle_us = self.read_u16()
            i2c_err = self.read_u16()
            sensor_mask = self.read_u16()
            flags = self.read_u32()
            profile = self.read8()
            with self._diag_lock:
                self._diag["cycle_time_us"] = cycle_us
                self._diag["i2c_errors"] = i2c_err
                self._diag["sensor_mask"] = sensor_mask
                self._diag["sensors"] = {
                    "ACC": bool(sensor_mask & (1 << 0)),
                    "BARO": bool(sensor_mask & (1 << 1)),
                    "MAG": bool(sensor_mask & (1 << 2)),
                    "GPS": bool(sensor_mask & (1 << 3)),
                    "SONAR": bool(sensor_mask & (1 << 4)),
                }
                self._diag["flight_mode_flags"] = flags
                self._diag["active_modes"] = self._decode_active_modes(
                    flags, self._diag["box_names"]
                )
                self._diag["profile"] = profile
                self._diag["status_rx_time"] = now

        elif command == MSP_MOTOR:
            motors = [self.read_u16() for _ in range(4)]
            with self._diag_lock:
                self._diag["motors"] = motors
                self._diag["motor_rx_time"] = now

        elif command == MSP_RAW_IMU:
            acc_x = self.read_s16()
            acc_y = self.read_s16()
            acc_z = self.read_s16()

            gyro_x = self.read_s16()
            gyro_y = self.read_s16()
            gyro_z = self.read_s16()

            mag_x = self.read_s16()
            mag_y = self.read_s16()
            mag_z = self.read_s16()

        elif command == MSP_ATTITUDE:
            roll = self.read_s16() / 10.0
            pitch = self.read_s16() / 10.0
            yaw = self.read_u16()

        elif command == MSP_ALTITUDE:
            alt = self.read_s32() / 100.0
            vario = self.read_s16()
            with self._diag_lock:
                self._diag["vario_cms"] = vario

        elif command == MSP_ANALOG:
            battery = self.read_u16() / 1000.0

            current = self.read_u16()
            mah_drawn = self.read_u16()
            mah_remaining = self.read_u16()

            battery_soc = self.read8()
            battery_warning = self.read8()

            rssi = 0
            with self._diag_lock:
                self._diag["battery_v"] = battery
                self._diag["current_ma"] = current
                self._diag["mah_drawn"] = mah_drawn
                self._diag["mah_remaining"] = mah_remaining
                self._diag["battery_soc_pct"] = battery_soc
                self._diag["battery_warning"] = battery_warning
                self._diag["analog_rx_time"] = now

        elif command == MSP_ACC_TRIM:
            trim_pitch = self.read_s16()
            trim_roll = self.read_s16()
            with self._diag_lock:
                self._diag["trim_pitch"] = trim_pitch
                self._diag["trim_roll"] = trim_roll
                self._received_static_cmds.add(command)

        elif command == MSP_RC:
            rc_roll = self.read16()
            rc_pitch = self.read16()
            rc_yaw = self.read16()
            rc_throttle = self.read16()
            rc_aux1 = self.read16()
            rc_aux2 = self.read16()
            rc_aux3 = self.read16()
            rc_aux4 = self.read16()
            with self._diag_lock:
                self._diag["rc"] = [
                    rc_roll, rc_pitch, rc_yaw, rc_throttle,
                    rc_aux1, rc_aux2, rc_aux3, rc_aux4,
                ]
                self._diag["rc_rx_time"] = now

        else:
            pass

    def returnData(self):
        global roll, pitch, yaw, battery, rssi, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z, alt, rc_aux1, rc_aux2, rc_aux3, rc_aux4, rc_throttle, rc_pitch, rc_yaw, rc_roll
        global FC_versionMajor, FC_versionMinor, FC_versionPatchLevel, trim_roll, trim_pitch
        return roll, pitch, yaw, battery, rssi, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z, alt, rc_aux1, rc_aux2, rc_aux3, rc_aux4, rc_throttle, rc_pitch, rc_yaw, rc_roll

    def returnDiagnostics(self):
        with self._diag_lock:
            snap = dict(self._diag)
            if snap["sensors"] is not None:
                snap["sensors"] = dict(snap["sensors"])
            if snap["active_modes"] is not None:
                snap["active_modes"] = list(snap["active_modes"])
            if snap["box_names"] is not None:
                snap["box_names"] = list(snap["box_names"])
            if snap["box_ids"] is not None:
                snap["box_ids"] = list(snap["box_ids"])
            if snap["motors"] is not None:
                snap["motors"] = list(snap["motors"])
            if snap["rc"] is not None:
                snap["rc"] = list(snap["rc"])
            return snap

    def sendRequestMSP(self, data):
        with self._write_lock:
            result = writeSock(self.sock, data)

        if result == -1:
            raise ConnectionError("Failed to send MSP packet to Pluto")

    def createPacketMSP(self, msp, payload):
        bf = [ord(char) & 0xFF for char in MSP_HEADER]
        checksum = 0
        pl_size = len(payload) & 0xFF
        bf.append(pl_size)
        checksum ^= pl_size

        bf.append(msp & 0xFF)
        checksum ^= msp & 0xFF

        if payload:
            for k in payload:
                bf.append(k & 0xFF)
                checksum ^= k & 0xFF

        bf.append(checksum & 0xFF)
        return bf

    def sendRequestMSP_SET_RAW_RC(self, channels):
        rc_signals = [0] * 16
        index = 0
        for i in range(8):
            rc_signals[index] = channels[i] & 0xFF
            rc_signals[index + 1] = (channels[i] >> 8) & 0xFF
            index += 2
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_RAW_RC, rc_signals))

    def sendMulRequestMSP_SET_RAW_RC(self, channels):
        rc_signals = [0] * 16
        index = 0
        droneNumber = channels[8]
        for i in range(8):
            rc_signals[index] = channels[i] & 0xFF
            rc_signals[index + 1] = (channels[i] >> 8) & 0xFF
            index += 2
        self.sendMulRequestMSP(self.createPacketMSP(MSP_SET_RAW_RC, rc_signals), droneNumber)

    def sendRequestMSP_SET_POS(self, posArray):
        posData = [0] * 8
        index = 0
        for i in range(4):
            posData[index] = posArray[i] & 0xFF
            posData[index + 1] = (posArray[i] >> 8) & 0xFF
            index += 2
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_POS, posData))

    def sendRequestMSP_SET_COMMAND(self, commandType):
        payload = [commandType & 0xFF]
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_COMMAND, payload))

    def sendRequestMSP_GET_DEBUG(self, requests):
        for req in requests:
            self.sendRequestMSP(self.createPacketMSP(req, []))

    def sendMulRequestMSP_GET_DEBUG(self, requests, index):
        for req in requests:
            self.sendMulRequestMSP(self.createPacketMSP(req, []), index)

    def sendRequestMSP_SET_ACC_TRIM(self, trim_roll, trim_pitch):
        payload = [
            trim_pitch & 0xFF,
            (trim_pitch >> 8) & 0xFF,
            trim_roll & 0xFF,
            (trim_roll >> 8) & 0xFF
        ]
        self.sendRequestMSP(self.createPacketMSP(MSP_SET_ACC_TRIM, payload))

    def sendRequestMSP_ACC_TRIM(self):
        self.sendRequestMSP(self.createPacketMSP(MSP_ACC_TRIM, []))

    def sendRequestMSP_ACC_CALIBRATION(self):
        self.sendRequestMSP(self.createPacketMSP(MSP_ACC_CALIBRATION, []))

    def sendRequestMSP_EEPROM_WRITE(self):
        self.sendRequestMSP(self.createPacketMSP(MSP_EEPROM_WRITE, []))
