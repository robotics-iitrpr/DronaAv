# `plutoserver`

Telemetry service server, `/dN_sensor_data` publisher, and keyboard-control nodes for Pluto drones.

## Package structure

```text
src/pluto_ros2_package/plutoserver/
├── launch/
│   ├── plutoserver.launch.py    # starts pluto_server_d1 … pluto_server_d4
│   └── drone_comb.launch.py     # starts keyCommand + keyHandling for one drone
├── plutoserver/
│   ├── PlutoServer.py           # /dN_pluto_service + /dN_sensor_data
│   ├── key_command.py           # raw terminal key -> /dN_input_key
│   ├── key_handling.py          # key -> PlutoMsg on /dN_drone_command
│   ├── RequestData.py           # legacy telemetry-print service endpoint
│   └── readInput.py             # standalone pynput key-press logger
├── package.xml
├── setup.py
└── README.md
```

## Executables

| Command | Purpose |
|---|---|
| `ros2 run plutoserver plutoserver` | Telemetry service + sensor publisher |
| `ros2 run plutoserver keyCommand` | Terminal keyboard reader |
| `ros2 run plutoserver keyHandling` | Converts key events into `PlutoMsg` RC commands |
| `ros2 run plutoserver plutoreceivedata` | Legacy debug service that prints incoming telemetry |

## Parameters

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| `plutoserver` | `drone_id` | `1` | Selects `/dN_pluto_service` and `/dN_sensor_data` |
| `keyCommand` | `drone_id` | `1` | Selects `/dN_input_key` |
| `keyHandling` | `drone_id` | `1` | Selects `/dN_input_key` and `/dN_drone_command` |

## Interfaces

For drone `N`:

| Interface | Type | Direction |
|---|---|---|
| `/dN_pluto_service` | `custom_msgs/srv/PlutoPilot` | Served by `PlutoServer`; called by `plutodrone` |
| `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Published by `PlutoServer` |
| `/dN_input_key` | `std_msgs/msg/Int16` | `keyCommand` publishes; `keyHandling` subscribes |
| `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | Published by `keyHandling` |

`PlutoServer` logs the incoming telemetry, republishes it as `SensorMsg` (including current, consumed/remaining capacity, state of charge, and warning), and returns `rc_aux1 = 1800`. The other response channel fields remain at their defaults. It is a telemetry/command bridge, not an autonomous controller.

`battery_warning` is the firmware's `BatteryWarningMode`: `0` OK, `1` WARNING, `2` CRITICAL. While armed, CRITICAL is reported as `1`; the firmware, not ROS, triggers the alarm and auto-land.

## Run

One telemetry server:

```bash
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

Four telemetry servers:

```bash
ros2 launch plutoserver plutoserver.launch.py
```

Keyboard control for one drone:

```bash
ros2 launch plutoserver drone_comb.launch.py drone_id:=1
```

Legacy debug receiver:

```bash
ros2 run plutoserver plutoreceivedata
```

## Keyboard map

`keyCommand` sends an `Int16` code to `keyHandling`. The current mapping is:

| Key | Action |
|---|---|
| `Space` | Toggle arm/disarm |
| `w` | Increase throttle (`1800`) |
| `s` | Decrease throttle (`1300`) |
| `↑` / `↓` | Forward (`pitch 1600`) / backward (`pitch 1400`) |
| `←` / `→` | Left roll (`1400`) / right roll (`1600`) |
| `a` / `d` | Left yaw (`1200`) / right yaw (`1800`) |
| `r` | Reset roll/pitch/yaw/throttle to `1500` |
| `q` | Take off (`command_type = 1`) |
| `e` | Land (`command_type = 2`) |
| `t` | Toggle the message's `is_auto_pilot_on` flag |
| `p`, `n`, `+` | Mapped by `keyCommand` but currently have no action |

Important behavior:

- Stick values **latch**: pressing an arrow key changes one channel and keeps publishing that value until `r` resets the channels or another key changes them.
- The current `plutodrone` callback does not consume `is_auto_pilot_on`, so `t` does not activate autopilot blending in `PlutoNode`.
- Only one keyboard handler should run per drone. Do not run `drone_comb.launch.py` and `pluto_trajectory_controller` at the same time: both write `/dN_drone_command`.

## Verify

```bash
ros2 node list
ros2 service list | grep d1
ros2 topic list | grep d1

ros2 service type /d1_pluto_service
ros2 topic echo /d1_sensor_data --once
ros2 topic echo /d1_drone_command
```

If `plutoserver` is not running, `plutodrone` has no service provider and the sensor topic will not be published.

## Debugging

- **No `/dN_sensor_data`:** confirm `plutonode` is running for the same `drone_id`, then confirm `plutoserver` is running and its service is listed.
- **Keyboard does nothing:** run `drone_comb.launch.py` in a real terminal (it needs `/dev/tty`), check `/dN_input_key`, and confirm `keyHandling` is publishing `/dN_drone_command`.
- **Drone reacts to two sources:** stop one publisher. Use `ros2 topic info /dN_drone_command -v` to see publishers/subscribers.
- **Service response looks wrong:** the current `PlutoServer` intentionally returns only `rc_aux1 = 1800`; do not treat the other response fields as live commands.

## Related documentation

- [custom_msgs field reference](../custom_msgs/README.md)
- [plutodrone bridge](../plutodrone/README.md)
- [Four‑drone Wi‑Fi setup](../../../docs/four_drone_configuration.md)
- [System architecture](../../../docs/system_architecture.md)
