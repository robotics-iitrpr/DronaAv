# Multi-Drone Setup (ROS 2 Jazzy)

This guide covers running multiple Pluto drones from one ROS 2 computer. Each drone gets a unique `drone_id` and IP address; the ID namespaces every topic and service as `/dN_*`.

Record each drone's network details in the table in the [root README](../README.md#3-drone-wi-fi-configuration).

## 1. Build

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to plutodrone plutoserver
source install/setup.bash
```

## 2. Launch the drone bridges

The `plutodrone.launch.py` file accepts `num_drones` (`1..4`) and up to four IP arguments.

Two drones:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=2 \
  drone1_ip_address:=<drone-1-ip> \
  drone2_ip_address:=<drone-2-ip>
```

One drone:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=1 \
  drone1_ip_address:=<drone-1-ip>
```

Four drones:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=4 \
  drone1_ip_address:=<drone-1-ip> \
  drone2_ip_address:=<drone-2-ip> \
  drone3_ip_address:=<drone-3-ip> \
  drone4_ip_address:=<drone-4-ip>
```

The launch file starts nodes named `pluto_node_d1` … `pluto_node_dN`. All IP arguments default to `192.168.1.143`; always override them with the real addresses.

**Use `ros2 launch` for multi-drone runs.** Starting several `ros2 run plutodrone plutonode` processes manually works, but you must set both `drone_id` and `ip_address` correctly for every instance.

## 3. Launch the telemetry servers

`plutoserver.launch.py` always starts four servers, `pluto_server_d1` … `pluto_server_d4`:

```bash
ros2 launch plutoserver plutoserver.launch.py
```

Each server provides `/dN_pluto_service` and publishes `/dN_sensor_data`. Servers for unused drone IDs are harmless.

For a single server:

```bash
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

## 4. Per-drone ROS interfaces

For drone ID `N`:

| Interface | Name | Type | Direction |
|---|---|---|---|
| Node | `/pluto_node_dN` | — | `plutodrone` bridge |
| Manual command | `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | Consumed by `plutodrone` |
| Autopilot command | `/dN_drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | Consumed by `plutodrone` |
| Telemetry service | `/dN_pluto_service` | `custom_msgs/srv/PlutoPilot` | `plutodrone` → `plutoserver` |
| Sensor data | `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | Published by `plutoserver` |
| Keyboard input | `/dN_input_key` | `std_msgs/msg/Int16` | `keyCommand` → `keyHandling` |
| Arm/disarm | `/dN_arm` | `std_msgs/msg/Bool` topic; `std_srvs/srv/SetBool` service | Localization publishes the topic; the controller subscribes and serves the service |

Each drone instance has its own TCP socket, protocol/parser state, read/write threads, and ROS interfaces.

## 5. One overhead camera for multiple drones

Run a single localization process so the camera is opened once. Pair each drone ID with the ArUco marker attached to that drone. Example for drone 1/marker 0 and drone 2/marker 1:

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  drone_id:=1 drone_ids:=1,2 marker_ids:=0,1 \
  camera_index:=2 camera_device:=/dev/video2 north_angle_deg:=<measured-angle>
```

Calibrate the floor with marker 0 at six or more spread-out points. Both markers must remain visible to publish both `/d1_odom` and `/d2_odom`. The camera window shows the status of each stream; press `1` or `2` to select a drone, then `A` to arm or `K`/Space to disarm that drone.

Start one hover launch per drone in separate terminals:

```bash
ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=1 z_hover:=0.40
ros2 launch pluto_trajectory_controller hover.launch.py drone_id:=2 z_hover:=0.40
```

Keep the drones disarmed until both odometry and telemetry topics are fresh and stable. Use the camera window to arm each selected drone. Keep adequate physical separation and be ready to disarm each through its selected ID.

## 6. Keyboard control for one drone

```bash
ros2 launch plutoserver drone_comb.launch.py drone_id:=2
```

This starts `key_command_d2` and `key_handling_d2`, publishing to `/d2_drone_command`. Run one keyboard handler per drone, and never run it at the same time as the trajectory controller for the same drone.

See the [plutoserver README](../src/pluto_ros2_package/plutoserver/README.md) for the key map.

## 7. Verify

```bash
ros2 node list
ros2 topic list
ros2 service list

ros2 node info /pluto_node_d1
ros2 node info /pluto_node_d2

ros2 topic info /d1_drone_command -v
ros2 topic info /d2_drone_command -v

ros2 topic echo /d1_sensor_data --once
ros2 topic echo /d2_sensor_data --once
```

Expected node names include `pluto_node_d1` … and `pluto_server_d1` …; service/topic names should follow the per-drone table.

## 8. Test flight sequence (propellers removed)

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=2
```

Sequence: `BOX_ARM` → `TAKEOFF` → `HOVER` → `YAW` → `YAW_NEUTRAL` → `LAND` → `END`. The test node waits for a subscriber on the selected drone's command topic before starting.

## 9. Multi-drone cautions

- Verify the physical drone-to-IP mapping before every flight. A successful TCP connection does not prove which drone is at the other end.
- Use a router/DHCP reservation so each drone keeps a stable IP.
- Do not run two command sources for the same drone. Check publishers with `ros2 topic info /dN_drone_command -v`.
- Keep drone IDs consistent across bridge, server, localization, planner, and logger.
- For localization/control split across PCs, use the same `ROS_DOMAIN_ID` and sync clocks.
- Perform initial routing and arm/disarm tests with propellers removed.
- Keep an emergency landing/disarm procedure ready.

## Related documentation

- [Root quick start](../README.md)
- [plutodrone README](../src/pluto_ros2_package/plutodrone/README.md)
- [plutoserver README](../src/pluto_ros2_package/plutoserver/README.md)
- [System architecture](system_architecture.md)
