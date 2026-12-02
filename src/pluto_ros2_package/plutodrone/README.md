# `plutodrone`

ROS 2 ↔ Pluto bridge. It opens a TCP connection to MagisV2, sends RC channel commands, requests telemetry with MSP, decodes incoming packets, and forwards decoded telemetry to the `plutoserver` service.

## Package structure

```text
src/pluto_ros2_package/plutodrone/
├── launch/plutodrone.launch.py
├── plutodrone/
│   ├── PlutoNode.py           # node, threads, command callbacks, service client
│   ├── Communication.py       # MSP frame parser and checksum validation
│   ├── Protocol.py            # payload decode/encode + telemetry state
│   ├── Common.py              # TCP socket helpers, port 23
│   ├── pluto_config_wifi.py   # AP → STA Wi-Fi configuration utility
│   └── test_flight_sequence.py
├── package.xml
├── setup.py
└── README.md
```

## Executables

| Command | Purpose |
|---|---|
| `ros2 run plutodrone plutonode` | Main TCP/MSP bridge node |
| `ros2 run plutodrone pluto_config_wifi` | Configure a drone's Wi-Fi station mode |
| `ros2 run plutodrone test_flight_sequence` | Scripted arm/takeoff/hover/yaw/land test |

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `drone_id` | `1` | Namespaces all topics/services as `/dN_*` |
| `ip_address` | `10.71.72.249` | Drone IP used for the TCP socket. The launch file instead defaults each drone to `192.168.1.143`; always pass the real IP explicitly |

## Interfaces

For drone `N`:

| Interface | Type | Direction |
|---|---|---|
| `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | Subscribed |
| `/dN_drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | Subscribed |
| `/dN_pluto_service` | `custom_msgs/srv/PlutoPilot` | Service client |

The node requests `MSP_RC`, `MSP_ATTITUDE`, `MSP_RAW_IMU`, `MSP_ALTITUDE`, and `MSP_ANALOG` at approximately 45 Hz and sends `MSP_SET_RAW_RC` in the same loop.

## Telemetry units

| Field | Unit / meaning |
|---|---|
| `roll`, `pitch` | degrees |
| `yaw` | degrees, `0..359` |
| `acc_x/y/z` | **cm/s²**; MagisV2 sends accelerometer counts divided by 8, so 512 MSP counts = 1 g and the decoder multiplies by `980.665 / 512` |
| `gyro_x/y/z` | raw firmware counts |
| `mag_x/y/z` | raw firmware counts |
| `alt` | metres |
| `battery` | volts |
| `rssi` | currently `0` |
| `current` | milliamps (mA) |
| `mah_drawn` | mAh consumed since power-up |
| `mah_remaining` | mAh estimated remaining |
| `battery_soc` | percent, `0..100` |
| `battery_warning` | `0` = OK, `1` = WARNING, `2` = CRITICAL |

`battery_warning` is the firmware's `BatteryWarningMode`. While armed, MagisV2 reports CRITICAL as `1`, so in flight `1` means warning-or-worse and only `0` is definitely healthy. The firmware handles the alarm and auto-land; this node only forwards the code.

The firmware source for the accelerometer scale is:
- `src/main/drivers/accgyro_icm20948.cpp` → `acc_1G = 512 * 8` (4096 counts/g)
- `src/main/io/serial_msp.cpp` → `MSP_RAW_IMU` sends `accSmooth / 8`

The firmware sends low-pass filtered acceleration and includes gravity. A level drone therefore reads about `980.665 cm/s²` on the up-facing axis, not zero.

## Run

Single drone:

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run plutodrone plutonode --ros-args \
  -p drone_id:=1 -p ip_address:=<drone-ip>
```

Multiple drones through the launch file:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=2 \
  drone1_ip_address:=<drone-1-ip> \
  drone2_ip_address:=<drone-2-ip>
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `num_drones` | `2` | Number of `plutonode` instances to start (`1..4`) |
| `drone1_ip_address` … `drone4_ip_address` | `192.168.1.143` | Per-drone IPs |

The launch file starts nodes named `pluto_node_d1` … `pluto_node_dN`, where `N = num_drones`.

## Wi-Fi configuration utility

The drone starts in AP mode at `192.168.4.1` (TCP port `23`). To make it join your router:

1. Connect the laptop to the drone AP.
2. Run `ros2 run plutodrone pluto_config_wifi`.
3. Enter the router SSID and password.
4. Move the laptop to the same router and find the drone's new IP.

The utility sends `+++AT`, `+++AT STA <ssid> <password>`, and `+++AT MODE 3`. SSIDs containing spaces are rejected by the current command format.

## Test sequence

With propellers removed and the bridge running:

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1
```

Phases: `BOX_ARM` → `TAKEOFF` → `HOVER` → `YAW` → `YAW_NEUTRAL` → `LAND` → `END`. The node waits up to 15 s for a subscriber on `/dN_drone_command`.

## Debugging

```bash
# Confirm the node and its interfaces
ros2 node list
ros2 node info /pluto_node_d1
ros2 topic info /d1_drone_command -v
ros2 service list | grep d1

# Inspect command input and decoded telemetry
ros2 topic echo /d1_drone_command
ros2 topic echo /d1_sensor_data --once

# Check the network endpoint
ping <drone-ip>
nc -vz <drone-ip> 23
```

Checklist when no telemetry appears:

1. Is `plutonode` running with the correct `drone_id` and `ip_address`?
2. Is the laptop on the same network as the drone?
3. Is TCP port `23` reachable?
4. Is `plutoserver` running? Without it, the service client has no provider and telemetry is not republished.
5. Is another node already publishing to the same `/dN_drone_command` topic?

The current `PlutoNode` does not use `PlutoMsg.is_auto_pilot_on` to enable its autopilot blending branch. Do not assume that setting the message flag alone activates blending.

## Related documentation

- [MSP communication and control](../../../docs/drone_communication_and_control.md)
- [System architecture](../../../docs/system_architecture.md)
- [Multi-drone setup](../../../docs/multi_drone_setup.md)
- [Pluto ROS 2 package overview](../README.md)
