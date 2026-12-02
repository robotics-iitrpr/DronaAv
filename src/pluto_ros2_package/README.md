# `pluto_ros2_package`

ROS 2 interface group for a Pluto drone running **MagisV2** firmware. This folder contains three ROS 2 packages:

| Package | Role |
|---|---|
| `custom_msgs` | Message and service definitions used by every other package. |
| `plutodrone` | TCP/MSP bridge: sends RC commands and decodes telemetry. |
| `plutoserver` | Telemetry service server, `/dN_sensor_data` publisher, and keyboard-control nodes. |

## Data path

```text
ROS 2 command source
        │
        ▼
/dN_drone_command  (PlutoMsg)
        │
        ▼
plutodrone ── MSP_SET_RAW_RC over TCP:23 ──> MagisV2
        ▲
        │ MSP telemetry
        │
/dN_pluto_service  (PlutoPilot.srv)
        │
        ▼
plutoserver ──> /dN_sensor_data  (SensorMsg)
```

The bridge requests `MSP_RC`, `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_ALTITUDE`, and `MSP_ANALOG` continuously. The service server consumes the decoded request, logs it, republishes it as `SensorMsg`, and returns the current response channels.

## Build

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to plutodrone plutoserver
source install/setup.bash
```

Rebuild after changing anything in `custom_msgs` before rebuilding the Python packages.

## Per-drone ROS interfaces

For drone ID `N` (`1..4`):

| Interface | Name | Type | Direction |
|---|---|---|---|
| Manual command | `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | Consumed by `plutodrone` |
| Autopilot command | `/dN_drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | Consumed by `plutodrone` |
| Telemetry service | `/dN_pluto_service` | `custom_msgs/srv/PlutoPilot` | `plutodrone` calls; `plutoserver` serves |
| Sensor topic | `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Published by `plutoserver` |
| Keyboard input | `/dN_input_key` | `std_msgs/msg/Int16` | Keyboard publisher → handler |

## Quick start

Single drone:

```bash
# Terminal 1
ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=<drone-ip>

# Terminal 2
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

Multiple drones with the launch file:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=2 \
  drone1_ip_address:=<drone-1-ip> \
  drone2_ip_address:=<drone-2-ip>

ros2 launch plutoserver plutoserver.launch.py   # starts servers for d1–d4
```

Keyboard control for one drone:

```bash
ros2 launch plutoserver drone_comb.launch.py drone_id:=1
```

Only one node should publish to a given `/dN_drone_command` at a time.

## Telemetry units

| Field | Unit / meaning |
|---|---|
| `roll`, `pitch`, `yaw` | degrees; yaw is `0..359` |
| `acc_x`, `acc_y`, `acc_z` | **cm/s²** (MagisV2 MSP acceleration; 512 counts = 1 g) |
| `gyro_x`, `gyro_y`, `gyro_z` | raw firmware counts |
| `mag_x`, `mag_y`, `mag_z` | raw firmware counts |
| `alt` | metres |
| `battery` | volts |
| `rssi` | currently always `0` in the decoder |
| `current` | milliamps (mA) |
| `mah_drawn` | mAh consumed since power-up |
| `mah_remaining` | mAh estimated remaining |
| `battery_soc` | percent, `0..100` |
| `battery_warning` | `0` = OK, `1` = WARNING, `2` = CRITICAL |

`battery_warning` comes from the firmware's `BatteryWarningMode`. While armed, MagisV2 reports CRITICAL as `1`, so in flight `1` means warning-or-worse. The firmware handles the alarm and auto-land; ROS only publishes the code.

Gyro and magnetometer physical-unit conversion/calibration is not performed by this workspace.

## Verify the bridge

```bash
ros2 node list
ros2 node info /pluto_node_d1
ros2 topic echo /d1_drone_command
ros2 topic echo /d1_sensor_data --once
ros2 service list | grep d1
```

With propellers removed, exercise the command path with:

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1
```

## Documentation

- [custom_msgs](custom_msgs/README.md) — field reference.
- [plutodrone](plutodrone/README.md) — bridge parameters, MSP details, Wi-Fi utility, tests.
- [plutoserver](plutoserver/README.md) — service behavior, sensor publisher, keyboard map.
- [MSP communication deep dive](../../docs/drone_communication_and_control.md).
- [System architecture](../../docs/system_architecture.md).
