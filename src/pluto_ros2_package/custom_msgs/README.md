# `custom_msgs`

ROS 2 message and service definitions shared by the DronaAv packages.

## Contents

| File | Type | Used by |
|---|---|---|
| `msg/PlutoMsg.msg` | Manual RC command | `plutodrone`, keyboard nodes, trajectory controller |
| `msg/PlutoMsgAP.msg` | Autopilot RC command | `plutodrone` |
| `msg/SensorMsg.msg` | Decoded telemetry | `plutoserver`, localization, controller, logger |
| `srv/PlutoPilot.srv` | Telemetry request/response | `plutodrone` → `plutoserver` |

## `PlutoMsg`

Manual command packet. RC values are in microseconds (`1000..2000`, centre `1500`).

| Field | Type | Meaning |
|---|---|---|
| `rc_roll`, `rc_pitch`, `rc_yaw`, `rc_throttle` | `int64` | Manual RC channels |
| `rc_aux1` … `rc_aux4` | `int64` | Auxiliary channels / firmware mode switches |
| `pluto_index` | `int64` | Legacy drone index field |
| `command_type` | `int8` | `0` = none, `1` = take off, `2` = land |
| `trim_roll`, `trim_pitch` | `int8` | Accelerometer trim deltas |
| `is_auto_pilot_on` | `bool` | Autopilot flag in the message definition; the current `PlutoNode` callback does not consume it |

## `PlutoMsgAP`

Autopilot RC command packet. Same RC convention as `PlutoMsg`.

| Field | Type | Meaning |
|---|---|---|
| `rc_roll`, `rc_pitch`, `rc_yaw`, `rc_throttle` | `int64` | Autopilot RC channels |
| `pluto_index` | `int64` | Legacy drone index field |
| `command_type` | `int8` | `0` = none, `1` = take off, `2` = land |

## `SensorMsg`

Telemetry published by `plutoserver` on `/dN_sensor_data`.

| Field | Type | Unit / meaning |
|---|---|---|
| `roll`, `pitch` | `int32` | degrees |
| `yaw` | `int32` | degrees, `0..359` |
| `acc_x`, `acc_y`, `acc_z` | `float32` | **cm/s²** (512 MSP counts = 1 g) |
| `gyro_x`, `gyro_y`, `gyro_z` | `float32` | raw firmware counts |
| `mag_x`, `mag_y`, `mag_z` | `float32` | raw firmware counts |
| `alt` | `float32` | metres |
| `battery` | `float32` | volts |
| `rssi` | `int32` | currently `0` in the decoder |
| `current` | `uint16` | milliamps (mA) |
| `mah_drawn` | `uint16` | mAh consumed since power-up |
| `mah_remaining` | `uint16` | mAh estimated remaining |
| `battery_soc` | `uint8` | percent, `0..100` |
| `battery_warning` | `uint8` | `0` = OK, `1` = WARNING, `2` = CRITICAL |

### Battery warning codes

`battery_warning` is the firmware's `BatteryWarningMode`. ROS does not recalculate it, and it is not link quality.

| Value | Meaning |
|---|---|
| `0` | OK |
| `1` | WARNING |
| `2` | CRITICAL |

With current sensing, MagisV2 raises WARNING at `<= 3745 mV/cell` or `<= 15%` remaining, and CRITICAL at `<= 3600 mV/cell` or `<= 5%`. Without current sensing it uses fixed loaded thresholds of `<= 3100 mV` / `<= 3000 mV` per cell while armed. A condition must hold for 1.5 s before it changes state.

While armed, the firmware reports CRITICAL as `1`, so in flight `1` means "warning or worse" and only `0` is definitely healthy. The firmware itself handles the alarm and auto-land; ROS currently only publishes the code.

## `PlutoPilot.srv`

Request carries decoded telemetry; response carries the service server's RC/auxiliary reply.

### Request

| Field | Type | Unit / meaning |
|---|---|---|
| `roll`, `pitch`, `yaw` | `int32` | degrees |
| `acc_x`, `acc_y`, `acc_z` | `float32` | **cm/s²** |
| `gyro_x`, `gyro_y`, `gyro_z` | `float32` | raw firmware counts |
| `mag_x`, `mag_y`, `mag_z` | `float32` | raw firmware counts |
| `alt` | `float32` | metres |
| `battery` | `float32` | volts |
| `rssi` | `int32` | currently `0` |
| `current` | `uint16` | milliamps (mA) |
| `mah_drawn` | `uint16` | mAh consumed since power-up |
| `mah_remaining` | `uint16` | mAh estimated remaining |
| `battery_soc` | `uint8` | percent, `0..100` |
| `battery_warning` | `uint8` | `0` = OK, `1` = WARNING, `2` = CRITICAL |

### Response

| Field | Type |
|---|---|
| `rc_roll`, `rc_pitch`, `rc_yaw`, `rc_throttle` | `int64` |
| `rc_aux1` … `rc_aux4` | `int64` |

The current `PlutoServer` sets `rc_aux1 = 1800` and leaves the remaining response fields at their defaults.

## Build and inspect

After editing an interface, rebuild the dependent packages:

```bash
cd ~/DronaAv
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
colcon build --symlink-install --packages-up-to custom_msgs plutodrone plutoserver
source install/setup.bash
```

Inspect the generated definitions:

```bash
ros2 interface show custom_msgs/msg/PlutoMsg
ros2 interface show custom_msgs/msg/PlutoMsgAP
ros2 interface show custom_msgs/msg/SensorMsg
ros2 interface show custom_msgs/srv/PlutoPilot
```

If a consumer reports an unknown type after an interface change, rebuild `custom_msgs` and source `install/setup.bash` again before starting the nodes.
