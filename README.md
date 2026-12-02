# DronaAv

ROS 2 Jazzy workspace for **Drona Aviation Pluto** quadrotors running **MagisV2** firmware. The workspace provides the Wi-Fi/MSP bridge, drone command interfaces, overhead-camera localization, camera calibration, trajectory control, and a WebSocket ground-control bridge.

**Start here if you are new:** follow sections 1–5 in order, then use the package references in section 6 for details.

## System at a glance

```text
Overhead camera ──> pluto_localization ──> /dN_odom ──┐
                                                      ▼
Trajectory planner ─────────────────────> pluto_trajectory_controller
                                                      │
                                                      ▼
                                         /dN_drone_command
                                                      │
Keyboard / GCS ───────────────────────────────────────┤
                                                      ▼
                                      plutodrone (MSP over TCP)
                                                      │
                                                      ▼
                                         MagisV2 flight controller
                                                      │
                                      /dN_pluto_service ──> plutoserver
                                                      │
                                                      ▼
                                              /dN_sensor_data
```

The flight controller always owns the real-time stabilization, motor mixing, arming, and safety logic. ROS 2 supplies commands and consumes telemetry; it does not replace the firmware flight loop.

## Repository layout

```text
DronaAv/
├── README.md                         # quick start (this file)
├── docs/                             # architecture, MSP, calibration, multi-drone
├── src/
│   ├── pluto_ros2_package/
│   │   ├── custom_msgs/              # ROS messages and services
│   │   ├── plutodrone/               # Pluto TCP/MSP bridge
│   │   └── plutoserver/              # telemetry service + keyboard nodes
│   ├── camera_calibration/           # ChArUco calibration + V4L2 + error logger
│   ├── pluto_localization/           # overhead ArUco -> /dN_odom
│   ├── pluto_trajectory_controller/  # offboard controller and test planners
│   └── ground_control/               # WebSocket ROS topic bridge
├── camera_calibration.npz            # local camera calibration (generated)
├── camera_settings.yaml              # local V4L2 settings (generated)
├── hover_logger.py                   # flight CSV logger
└── analyze_hover.py                  # flight CSV analysis
```

## 1. Prerequisites

- Ubuntu with **ROS 2 Jazzy**
- Python 3
- OpenCV with ArUco/ChArUco support (`opencv-contrib-python >= 4.7`)
- `numpy`, `pyyaml`
- Optional camera tools: `qv4l2`, `v4l2-ctl` (`v4l-utils`)
- The PC and drone on the same network, with **TCP port 23** reachable

## 2. Build the workspace

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If the system OpenCV is too old for `cv2.aruco.ArucoDetector`:

```bash
pip install "opencv-contrib-python>=4.7"
```

Source both ROS 2 and this workspace in every new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv/install/setup.bash
```

## 3. Drone Wi-Fi configuration

Each drone has its own Wi-Fi/network identity. Record the values below for your fleet and keep real passwords out of public commits.

| Drone ID | Drone AP SSID | Wi-Fi password | IP used by ROS 2 | Notes |
|---|---|---|---|---|
| `1` | `Pluto-<id>` | `<password>` | `<drone-1-ip>` | `192.168.4.1` in AP mode; router IP after STA |
| `2` | `Pluto-<id>` | `<password>` | `<drone-2-ip>` | |
| `3` | `Pluto-<id>` | `<password>` | `<drone-3-ip>` | |
| `4` | `Pluto-<id>` | `<password>` | `<drone-4-ip>` | |

To make a drone join your router/LAN:

1. Connect the laptop to that drone's access point.
2. Run:

   ```bash
   ros2 run plutodrone pluto_config_wifi
   ```

3. Enter the router **SSID** and **password** when prompted. The utility connects to `192.168.4.1:23`, sends the `+++AT STA` command, and switches the drone to station mode.
4. Reconnect the laptop to the same router/LAN.
5. Find the IP assigned to the drone and record it in the table above.
6. Verify reachability:

   ```bash
   ping <drone-ip>
   ```

The SSID must not contain spaces. If the router changes DHCP leases, reserve a fixed IP for each drone.

## 4. Run one drone (recommended first test)

Use four terminals, all sourced as shown in section 2 and started from `~/DronaAv`.

**Terminal 1 — Pluto bridge**

```bash
ros2 run plutodrone plutonode --ros-args \
  -p drone_id:=1 -p ip_address:=<drone-1-ip>
```

**Terminal 2 — telemetry service and sensor publisher**

```bash
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

**Terminal 3 — overhead localization**

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  drone_id:=1 marker_id:=0 camera_index:=2 camera_device:=/dev/video2
```

**Terminal 4 — choose one command source**

```bash
# Option A: keyboard control
ros2 launch plutoserver drone_comb.launch.py drone_id:=1

# Option B: trajectory controller + hover test
ros2 launch pluto_trajectory_controller hover.launch.py \
  drone_id:=1 z_hover:=0.40
```

Only one node may publish to `/d1_drone_command` at a time. Do not run keyboard control and the trajectory controller together.

Before flying, calibrate the camera/floor and verify `/d1_odom`. See [pluto_localization/README.md](src/pluto_localization/README.md).

## 5. Quick health checks

```bash
ros2 node list
ros2 topic list
ros2 topic hz /d1_odom
ros2 topic echo /d1_sensor_data --once
ros2 service list | grep d1
```

With propellers removed, you can exercise the command path with:

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1
```

For multiple drones, use the launch file and the dedicated guide:

```bash
ros2 launch plutodrone plutodrone.launch.py \
  num_drones:=2 \
  drone1_ip_address:=<drone-1-ip> \
  drone2_ip_address:=<drone-2-ip>
```

See [Multi-drone setup](docs/multi_drone_setup.md) for four-drone launches, interfaces, and checks.

## 6. Package and documentation map

**Status:** the primary completed packages are `pluto_ros2_package`, `camera_calibration`, and `pluto_localization`. `pluto_trajectory_controller` is under active development, and `ground_control` is a utility bridge.

| Area | Read this |
|---|---|
| Documentation index | [docs/README.md](docs/README.md) |
| System architecture and responsibility split | [docs/system_architecture.md](docs/system_architecture.md) |
| MSP protocol, telemetry, command path | [docs/drone_communication_and_control.md](docs/drone_communication_and_control.md) |
| Camera calibration deep dive and xyz error check | [docs/camera_calibration.md](docs/camera_calibration.md) |
| Multi-drone setup | [docs/multi_drone_setup.md](docs/multi_drone_setup.md) |
| `pluto_ros2_package` overview | [src/pluto_ros2_package/README.md](src/pluto_ros2_package/README.md) |
| `custom_msgs` interfaces | [src/pluto_ros2_package/custom_msgs/README.md](src/pluto_ros2_package/custom_msgs/README.md) |
| `plutodrone` bridge | [src/pluto_ros2_package/plutodrone/README.md](src/pluto_ros2_package/plutodrone/README.md) |
| `plutoserver` service/keyboard | [src/pluto_ros2_package/plutoserver/README.md](src/pluto_ros2_package/plutoserver/README.md) |
| `camera_calibration` | [src/camera_calibration/README.md](src/camera_calibration/README.md) |
| `pluto_localization` | [src/pluto_localization/README.md](src/pluto_localization/README.md) |
| `pluto_trajectory_controller` | [src/pluto_trajectory_controller/README.md](src/pluto_trajectory_controller/README.md) |
| `ground_control` WebSocket bridge | [src/ground_control/README.md](src/ground_control/README.md) |

## 7. Safety

- Remove propellers for every bench, network, and command-path test.
- Keep the drone disarmed until the IP mapping, topic mapping, and emergency stop are verified.
- Verify the physical drone-to-IP mapping before every flight; a successful TCP connection does not prove which drone is on the other end.
- Keep a clear flight area and a tested disarm/land procedure.
- Do not bypass or replace MagisV2 arming, crash-detection, or landing protections.
