from plutodrone.Common import writeSock

MSP_FC_VERSION=3
MSP_RAW_IMU=102
MSP_RC = 105
MSP_ATTITUDE=108
MSP_ALTITUDE=109
MSP_ANALOG=110
MSP_SET_RAW_RC=200
MSP_ACC_CALIBRATION=205
MSP_MAG_CALIBRATION=206
MSP_SET_MOTOR=214
MSP_SET_ACC_TRIM=239
MSP_ACC_TRIM=240
MSP_EEPROM_WRITE = 250
MSP_SET_POS= 216
MSP_SET_COMMAND = 217

# MagisV2 accelerometer scaling for MSP_RAW_IMU:
#   src/main/drivers/accgyro_icm20948.cpp sets acc_1G = 512 * 8 counts/g.
#   src/main/io/serial_msp.cpp divides accSmooth by 8 when acc_1G > 1024.
# One MSP accelerometer count is therefore 512 counts/g, so a level axis
# reading 512 in the raw payload corresponds to 1 g = 980.665 cm/s^2.
ACC_1G_COUNTS = 512 * 8
MSP_RAW_IMU_ACC_DIVISOR = 8
MSP_ACC_COUNTS_PER_G = ACC_1G_COUNTS // MSP_RAW_IMU_ACC_DIVISOR
STANDARD_GRAVITY_CM_S2 = 980.665
MSP_ACC_TO_CM_S2 = STANDARD_GRAVITY_CM_S2 / MSP_ACC_COUNTS_PER_G

IDLE = 0
HEADER_START = 1
HEADER_M = 2
HEADER_ARROW = 3
HEADER_SIZE = 4
HEADER_CMD = 5
HEADER_ERR = 6

MSP_HEADER="$M<"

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

    def evaluateCommand(self, command):
        global roll, pitch, yaw, battery, rssi
        global acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z
        global mag_x, mag_y, mag_z, alt, vario
        global current, mah_drawn, mah_remaining, battery_soc, battery_warning
        global rc_aux1, rc_aux2, rc_aux3, rc_aux4
        global rc_throttle, rc_pitch, rc_yaw, rc_roll
        global FC_versionMajor, FC_versionMinor, FC_versionPatchLevel, trim_roll, trim_pitch
    
        if command == MSP_FC_VERSION:
            FC_versionMajor = self.read8()
            FC_versionMinor = self.read8()
            FC_versionPatchLevel = self.read8()

        elif command == MSP_RAW_IMU:
            # MSP sends accSmooth / 8 (512 counts per g). Convert to cm/s^2
            # so the accelerometer is exposed in physical units.
            acc_x = self.read_s16() * MSP_ACC_TO_CM_S2
            acc_y = self.read_s16() * MSP_ACC_TO_CM_S2
            acc_z = self.read_s16() * MSP_ACC_TO_CM_S2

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
            
        elif command == MSP_ANALOG:
            battery = self.read_u16() / 1000.0

            current = self.read_u16()
            mah_drawn = self.read_u16()
            mah_remaining = self.read_u16()

            battery_soc = self.read8()
            battery_warning = self.read8()

            rssi = 0

        elif command == MSP_ACC_TRIM:
            trim_pitch = self.read16()
            trim_roll = self.read16()

        elif command == MSP_RC:
            rc_roll = self.read16()
            rc_pitch = self.read16()
            rc_yaw = self.read16()
            rc_throttle = self.read16()
            rc_aux1 = self.read16()
            rc_aux2 = self.read16()
            rc_aux3 = self.read16()
            rc_aux4 = self.read16()

        else:
            # Handle other cases here if needed
            pass

        
    def returnData(self):
        global roll, pitch, yaw, battery, rssi, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z, alt, rc_aux1, rc_aux2, rc_aux3, rc_aux4, rc_throttle, rc_pitch, rc_yaw, rc_roll
        global FC_versionMajor, FC_versionMinor, FC_versionPatchLevel, trim_roll, trim_pitch
        global current, mah_drawn, mah_remaining, battery_soc, battery_warning
        return (
            roll, pitch, yaw, battery, rssi,
            acc_x, acc_y, acc_z,
            gyro_x, gyro_y, gyro_z,
            mag_x, mag_y, mag_z,
            alt,
            rc_aux1, rc_aux2, rc_aux3, rc_aux4,
            rc_throttle, rc_pitch, rc_yaw, rc_roll,
            current, mah_drawn, mah_remaining, battery_soc, battery_warning
        )
  
    def sendRequestMSP(self, data):
        result = writeSock(self.sock, data)

        if result == -1:
            raise ConnectionError("Failed to send MSP packet to Pluto")

    # def sendMulRequestMSP(self, data, i):
    #     com.writeMulSock(data, i)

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
        # print(commandType)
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

    def sendRequestMSP_EEPROM_WRITE(self):
        self.sendRequestMSP(self.createPacketMSP(MSP_EEPROM_WRITE, []))