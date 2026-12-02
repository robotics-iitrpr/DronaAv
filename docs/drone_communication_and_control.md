# Drone Communication and Control

## 1. Network and MSP communication

The ROS 2 computer communicates with Pluto over Wi-Fi using a TCP socket. The port is configured in `plutodrone/Common.py` (`23`); the drone IP is supplied through the `ip_address` parameter of `plutodrone` or through the `droneN_ip_address` launch arguments. The IP must match the address assigned by the connected network.

The communication protocol used between the computer and the flight controller is MSP (MultiWii Serial Protocol). MSP messages contain a header, payload length, command identifier, optional payload, and checksum.

The code uses the following packet directions:

- `$M>`: response frame received from the flight controller.
- `$M!`: error response frame received from the flight controller.
- `$M<`: request frame sent by the ROS 2 computer.

## 2. Receiving and decoding telemetry

### Frame parsing: `Communication.py`

`readFrame()` reads the socket one byte at a time and advances through the MSP frame states:

1. Wait for `$`.
2. Match `M`.
3. Identify `>` or `!`.
4. Read the payload size and command identifier.
5. Read the payload bytes while calculating the checksum.
6. Compare the calculated checksum with the received checksum.
7. For a valid non-error frame, call `Protocol.evaluateCommand()`.

This layer is responsible for recognizing and validating the packet structure. The interpretation of each payload belongs to `Protocol.py`.

### Payload decoding: `Protocol.py`

The protocol decoder reads multi-byte values in little-endian order. It includes unsigned and signed 16-bit and 32-bit readers so that negative sensor and altitude values are represented correctly.

| MSP command | Telemetry | Decoding used by the current code |
|---|---|---|
| `MSP_ATTITUDE` (108) | Roll, pitch, yaw | Roll and pitch are signed 16-bit values divided by 10 to obtain degrees. Yaw is read as an unsigned 16-bit value in degrees. |
| `MSP_RAW_IMU` (102) | Accelerometer, gyroscope, magnetometer | Nine signed 16-bit values: three axes for each sensor. Accelerometer counts are converted to cm/s^2 (512 counts = 1 g = 980.665 cm/s^2); gyroscope and magnetometer values remain raw firmware counts. |
| `MSP_ALTITUDE` (109) | Altitude and vario | Signed 32-bit altitude in centimetres divided by 100 to obtain metres; signed 16-bit vario follows. |
| `MSP_ANALOG` (110) | Battery information | Unsigned 16-bit battery voltage in millivolts divided by 1000 to obtain volts, followed by current, consumed mAh, remaining mAh, state-of-charge byte, and warning byte. |
| `MSP_RC` (105) | RC input channels | Eight 16-bit channel values: roll, pitch, yaw, throttle, and AUX1–AUX4. |
| `MSP_ACC_TRIM` (240) | Accelerometer trim | Pitch and roll trim values. |

The accelerometer fields are converted from firmware counts to cm/s^2 in `Protocol.py`. MagisV2 sets `acc_1G = 4096` counts per g in `accgyro_icm20948.cpp`, then sends `accSmooth / 8` in `MSP_RAW_IMU` (`serial_msp.cpp`), so one MSP accelerometer count is 512 counts/g and the conversion is `raw * 980.665 / 512`. A level axis reading about `512` in the raw payload therefore becomes about `980.665 cm/s^2`.

The gyroscope and magnetometer fields are still passed through as decoded integer samples; their physical-unit conversion and sensor calibration are not performed by the ROS 2 decoder.

### Attitude: what ROS 2 receives and what firmware does

The roll, pitch, and yaw values are not calculated in `PlutoNode.py`. MagisV2's flight-controller software processes sensor information and reports the current attitude through `MSP_ATTITUDE`.

The ROS 2 implementation:
1. Requests `MSP_ATTITUDE` as part of its telemetry request list.
2. Receives the MSP response through the socket.
3. Decodes roll and pitch as signed deci-degrees and yaw as an unsigned heading value.
4. Makes the decoded values available through `Protocol.returnData()`.
5. Copies them into the `PlutoPilot` service request.

Therefore, the reported attitude is the flight controller's estimate, decoded and forwarded by ROS 2. This is the **feedback/telemetry direction**:

```text
IMU sensors -> MagisV2 attitude estimation -> MSP_ATTITUDE
            -> Communication.py -> Protocol.py -> ROS 2 service request
```

### Roll and pitch commands: how ROS 2 asks the drone to move

The command direction is different from the telemetry direction. The current ROS 2 interface does not send explicit angle setpoints in degrees. It sends RC channel values:

```text
ROS 2 command message
  rc_roll / rc_pitch (typically centred at 1500)
          |
          v
PlutoNode.py stores the RC channel values
          |
          v
Protocol.py encodes 8 RC channels into MSP_SET_RAW_RC
          |
          v
MagisV2 receives the RC channels
          |
          v
Firmware interprets the inputs according to the active flight mode
          |
          v
Firmware attitude controller / stabilization / motor mixing
```

The channel centre is `1500`; values above or below the centre represent a control demand in the corresponding direction. The exact scaling from channel displacement to commanded response is determined by the flight-controller configuration and firmware.

In **Angle mode**, the firmware uses its attitude estimate as feedback and controls the aircraft toward the attitude demanded by the pilot's roll/pitch input. In other modes, the same RC channels can have different control semantics. The ROS 2 code is therefore supplying RC inputs, not calculating the target angle or running the stabilization controller.

Keep these two paths separate when reading logs or designing a controller:

- `MSP_ATTITUDE`: current estimated roll/pitch/yaw sent **from** the flight controller **to** ROS 2.
- `MSP_SET_RAW_RC`: roll/pitch/yaw/throttle RC channel commands sent **from** ROS 2 **to** the flight controller.

### Battery and additional telemetry fields

The decoder reads these `MSP_ANALOG` fields:

- Battery voltage (`battery`), converted from millivolts to volts.
- Pack current (`current`), in milliamps.
- Consumed capacity (`mah_drawn`), in mAh.
- Remaining capacity (`mah_remaining`), in mAh.
- Battery state of charge (`battery_soc`), in percent.
- Battery warning (`battery_warning`), the firmware's `BatteryWarningMode`: `0` = OK, `1` = WARNING, `2` = CRITICAL.

It also decodes vertical speed (`vario`) from `MSP_ALTITUDE`.

All six `MSP_ANALOG` values are now returned by `returnData()`, carried in the `PlutoPilot.srv` request, and published in `SensorMsg` on `/dN_sensor_data`. `vario` remains internal to `Protocol.py`.

`battery_warning` is the firmware's `BatteryWarningMode`: `0` OK, `1` WARNING, `2` CRITICAL. With current sensing, warning starts at `<= 3745 mV/cell` or `<= 15%` remaining, and critical at `<= 3600 mV/cell` or `<= 5%`; without current sensing it uses fixed loaded thresholds of `<= 3100 mV` / `<= 3000 mV` per cell while armed, with a 1.5 s debounce. While armed, CRITICAL is reported as `1`, so in flight `1` means warning-or-worse. The firmware, not ROS, triggers the alarm and auto-land.

The current `MSP_ANALOG` decoder assigns `rssi = 0`; the service's RSSI field is consequently not a live RSSI value in this implementation.

## 3. Sending RC commands

### ROS 2 command messages

`PlutoNode.py` subscribes to two command topics.

**`/dN_drone_command` – `custom_msgs/msg/PlutoMsg`**

Contains:
- `rc_roll`
- `rc_pitch`
- `rc_yaw`
- `rc_throttle`
- `rc_aux1` through `rc_aux4`
- `command_type`
- `trim_roll` and `trim_pitch`
- `is_auto_pilot_on`
- `pluto_index`

The callback copies the RC and AUX channel values into the manual RC array. It also handles the trim command path, including sending the trim update and EEPROM-write requests when trim changes are processed.

**`/dN_drone_ap_command` – `custom_msgs/msg/PlutoMsgAP`**

Contains four RC channel values, a command type, and a Pluto index. The callback copies the four channels into the autopilot RC array.

### RC packet construction

The write loop in `PlutoNode.py` copies the current eight-channel RC array and passes it to `Protocol.sendRequestMSP_SET_RAW_RC()`.

The protocol method:
1. Converts each of the eight channel values into a little-endian pair of bytes.
2. Places the 16-byte channel payload into an MSP packet.
3. Adds the MSP command ID (`MSP_SET_RAW_RC`, 200) and checksum.
4. Sends the packet through the socket.

The write loop repeats with a sleep interval of approximately 22 ms, giving a nominal command transmission rate of about 45 Hz. It also requests telemetry using `MSP_RC`, `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_ALTITUDE`, and `MSP_ANALOG`.

### Autopilot channel blending

The code contains a branch that adds the autopilot channel offsets (relative to 1500) to the manual RC channels when `self.is_auto_pilot_on` is true and the relevant AUX channel condition is met.

However, in the `read_drone_command()` callback provided for this implementation, the message's `is_auto_pilot_on` field is not copied into `self.is_auto_pilot_on`. The blending branch is present, but the current callback does not demonstrate a complete path for enabling it. Treat this as an implementation boundary rather than assuming that publishing `is_auto_pilot_on = true` activates blending.

## 4. What MagisV2 does after receiving RC

The ROS 2 computer sends RC channel values; it does not directly command individual motor speeds through the normal RC path.

After receiving the RC inputs, MagisV2 performs the flight-controller work, including:
- interpreting roll, pitch, yaw, throttle, and auxiliary channel inputs;
- applying the selected flight mode and control logic;
- using its attitude estimate for stabilization;
- calculating and mixing motor outputs; and
- applying firmware arming and safety checks.

This separation is important: ROS 2 supplies the command interface, while MagisV2 closes the real-time flight-control loop on the aircraft.

## 5. MagisV2 crash-disarm behaviour

The inspected MagisV2 `failsafeOnCrash()` implementation contains a crash-disarm condition for Angle mode.

The condition is evaluated when:
- the aircraft is armed;
- crash detection (`fsCrash`) is enabled; and
- Angle mode is active.

Within that condition, the firmware triggers crash handling and disarms if either:
- the absolute roll inclination exceeds `700` deci-degrees (70 degrees);
- the absolute pitch inclination exceeds `700` deci-degrees (70 degrees); or
- the absolute X- or Y-axis raw acceleration sample (`accSmooth`, 4096 counts/g) exceeds `12000` (≈ `2.9 g`).

The firmware checks this condition in its main flight-control loop. This is a MagisV2 safety behaviour, not a ROS 2 threshold. ROS 2 receives attitude telemetry but does not implement or replace this crash-disarm logic.

## 6. Telemetry service

`PlutoNode.py` creates a client for the `/dN_pluto_service` service. It fills a `PlutoPilot` request with the currently returned telemetry fields:

- roll, pitch, yaw;
- accelerometer, gyroscope, and magnetometer axes;
- altitude;
- battery voltage, pack current, consumed and remaining capacity, state of charge, and warning; and
- RSSI field.

`PlutoServer.py` provides the matching service. Its callback logs the received telemetry, republishes it as `custom_msgs/msg/SensorMsg` on `/dN_sensor_data`, sets `response.rc_aux1 = 1800`, and returns the response. The other response channel fields are not actively populated in the server code provided.

This service currently demonstrates telemetry transfer and a basic response path. It is not a full autonomous controller; the sensor topic is the live telemetry output used by other nodes.

## 7. Operational safety

- Remove propellers during bench tests and communication debugging.
- Keep the aircraft disarmed while verifying network connectivity and command paths.
- Test flight behaviour only in an appropriate open area.
- Do not bypass MagisV2's arming or crash-disarm protections as part of routine ROS 2 integration.
