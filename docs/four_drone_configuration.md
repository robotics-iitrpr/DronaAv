# Four-Drone ROS 2 Configuration

This guide covers running one `PlutoNode` and one `PlutoServer` for each of four Pluto drones. Each drone is assigned an ID from 1 to 4. The ID determines that drone's command topics, sensor topic, and telemetry service name.

## Build

From the workspace root, source the installed ROS 2 distribution and build the packages:

```bash
source /opt/ros/<ros_distro>/setup.bash
colcon build --packages-up-to plutodrone plutoserver
source install/setup.bash
```

Replace `<ros_distro>` with the installed distribution, such as `humble` or `jazzy`.

## Launch the four drone connections

In a second sourced terminal, provide each drone's IP address:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  drone1_ip_address:=192.168.1.101 \
  drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 \
  drone4_ip_address:=192.168.1.104
```

The IP arguments are optional. If omitted, all four default to `192.168.1.143`. Override them when the drones have different addresses. `PlutoNode` uses TCP port `23` to connect to the supplied IP.

The launch file starts `pluto_node_d1` through `pluto_node_d4`, setting each node's `drone_id` and `ip_address` parameters. When running a node directly instead of through the launch file, `drone_id` defaults to `1`, and `ip_address` defaults to `192.168.1.143`.

## Launch the four servers

In one sourced terminal:

```bash
ros2 launch plutoserver plutoserver.launch.py
```

This starts four server nodes: `pluto_server_d1` through `pluto_server_d4`. Each server provides its matching telemetry service and publishes its matching sensor topic.

## Launch keyboard control for one drone

The keyboard launch file accepts a `drone_id` argument, which defaults to `1`. For example, to send keyboard commands to drone 2:

```bash
ros2 launch plutoserver drone_comb.launch.py drone_id:=2
```

The keyboard nodes use `/d2_input_key` between them and publish manual commands to `/d2_drone_command`. Run only one keyboard listener at a time; multiple listeners on the same computer may all react to the same keystrokes.

## Per-drone ROS interfaces

For drone ID `N`, where `N` is 1, 2, 3, or 4:

| Interface | Name | Type | Direction |
|---|---|---|---|
| Keyboard input | `/dN_input_key` | `std_msgs/msg/Int16` | `key_command` publishes; `key_handling` subscribes |
| Manual command | `/dN_drone_command` | `custom_msgs/msg/PlutoMsg` | `PlutoNode` subscribes |
| Autopilot command | `/dN_drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | `PlutoNode` subscribes |
| Telemetry service | `/dN_pluto_service` | `custom_msgs/srv/PlutoPilot` | `PlutoNode` calls; `PlutoServer` provides |
| Sensor data | `/dN_sensor_data` | `custom_msgs/msg/SensorMsg` | `PlutoServer` publishes |

For example, drone 2 uses `/d2_drone_command`, `/d2_drone_ap_command`, `/d2_pluto_service`, and `/d2_sensor_data`.

An autopilot command source must publish to the corresponding `/dN_drone_ap_command` topic.

## Check the running interfaces

After launching, inspect the nodes, topics, and services:

```bash
ros2 node list
ros2 topic list
ros2 service list
```

Expect node names `pluto_node_d1` through `pluto_node_d4` and `pluto_server_d1` through `pluto_server_d4`. Per-drone service and topic names should follow the table above.

If a drone connection fails, verify that the computer and drone are on the same network, confirm the drone's current IP address, and check that TCP port `23` is reachable.

---

## Edge-Case Hardening & 4-Drone Safety Extensions (`HEAD`)

On the latest integration baseline (`unified_healing_swarm` `18`-state FSM @ `50 Hz`), 4-drone operations additionally enforce:
- **Webpage-First Launch (`READY_TO_START`):** Both `circular_wave_live.launch.py` and `line_wave_live.launch.py` default `wait_for_start_cmd:=true`, holding all `4` vehicles disarmed/idle on launch pads until `START_SWARM` is confirmed from the GCS (`3.5 s` UI watchdog).
- **Mode-Matched Proximity Guards:** 4-drone Circular Wave enforces **`2D XY`** planar cylindrical separation (`d_safe_xy = 0.40 m`, clamp `0.35 m`, `3-tick / 60 ms` debounce, `+0.05 m` hysteresis) excluding `confirmed_grounded_drones`, while 4-drone Line Wave enforces **`3D` Euclidean** separation (`d_safe = 0.40 m`).
- **Tuned Floor Persistence & Recovery Gates:** mode-auto `floor_z_threshold / floor_vz_threshold / floor_confirm_sec` is `0.12 m / 0.08 m/s / 0.25 s` (Gazebo sim) and `0.15 m / 0.10 m/s / 0.30 s` (hardware). Evictions branch through 3-branch `KILL_AND_CLEAR` (`Auto-Continue`, `GLOBAL_FAILSAFE`, or `OBSTACLE_HOLD` requiring `CONFIRM_FLOOR_CLEAR`), and solo landings pause survivors safely in `SINGLE_LAND_HOLD` (`< 2.5 cm` survivor hold drift verified in E2E).
- **Live Speed Scaling:** `SET_SPEED` (`[0.25, 1.50]`, `0.60 s` quintic ramp) scales both orbital ($T_{\text{rot}} = 12.0\text{ s}$) and vertical ($T_{\text{wave}} = 6.0\text{ s}$) timing smoothly across $N = 4 \to 3 \to 2 \to 1$.
