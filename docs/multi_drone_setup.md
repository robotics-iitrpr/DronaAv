# Multi-Drone Setup (ROS 2 Humble)

This guide explains how to build, launch, and test multiple Pluto drones simultaneously using the `plutodrone` ROS 2 package.

## 1. Environment Setup

Open a terminal and source ROS 2 Humble and the DronaAv workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/DronaAv
source install/setup.bash
```

## 2. Build the Package

Whenever the package is modified, rebuild it:

```bash
cd ~/DronaAv
source /opt/ros/humble/setup.bash
colcon build --packages-select plutodrone
source install/setup.bash
```

## 3. Launch Multiple Drones

Use the launch file to start multiple drones. Each drone is assigned a unique ID and IP address.

### Launch two drones

```bash
ros2 launch plutodrone plutodrone.launch.py \
    num_drones:=2 \
    drone1_ip_address:=<DRONE_1_IP> \
    drone2_ip_address:=<DRONE_2_IP>
```

Example:

```bash
ros2 launch plutodrone plutodrone.launch.py \
    num_drones:=2 \
    drone1_ip_address:=10.145.20.249 \
    drone2_ip_address:=10.145.20.41
```

### Launch a single drone

```bash
ros2 launch plutodrone plutodrone.launch.py \
    num_drones:=1 \
    drone1_ip_address:=<DRONE_IP>
```

**Important:** Use `ros2 launch` for multi-drone execution. Running `plutonode` directly using `ros2 run` does not configure the multiple drone instances through the launch file.

## 4. ROS 2 Multi-Drone Architecture

Each drone receives its own ROS interfaces.

| Interface | Drone 1 | Drone 2 |
|---|---|---|
| Node | `/pluto_node_d1` | `/pluto_node_d2` |
| Command topic | `/d1_drone_command` | `/d2_drone_command` |
| Autonomous command topic | `/d1_drone_ap_command` | `/d2_drone_ap_command` |
| Input key topic | `/d1_input_key` | `/d2_input_key` |
| Service client | `/d1_pluto_service` | `/d2_pluto_service` |

Each drone instance maintains its own:
- TCP socket connection
- Protocol instance
- Communication parser
- Read and write threads
- Command topic subscriptions
- Service client

This separates the ROS communication interfaces for individual drones.

## 5. Verify the Running Nodes

In another terminal, source the workspace:

```bash
source /opt/ros/humble/setup.bash
cd ~/DronaAv
source install/setup.bash
```

List the active nodes:

```bash
ros2 node list
```

Inspect individual drone nodes:

```bash
ros2 node info /pluto_node_d1
ros2 node info /pluto_node_d2
```

Check command topic connections:

```bash
ros2 topic info /d1_drone_command -v
ros2 topic info /d2_drone_command -v
```

## 6. Test Flight Sequence

The package provides a test flight sequence executable to test the command interface for individual drones.

### Test Drone 1

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=1
```

### Test Drone 2

```bash
ros2 run plutodrone test_flight_sequence --ros-args -p drone_id:=2
```

The test sequence consists of:

1. BOX_ARM
2. TAKEOFF
3. HOVER
4. YAW
5. YAW_NEUTRAL
6. LAND
7. END

The `drone_id` parameter selects the ROS interface used by the test node.

## 7. Monitor Drone Commands

Monitor the command topics independently:

```bash
ros2 topic echo /d1_drone_command
ros2 topic echo /d2_drone_command
```

Monitor autonomous command topics:

```bash
ros2 topic echo /d1_drone_ap_command
ros2 topic echo /d2_drone_ap_command
```

## 8. Important Notes

- Drone IP addresses are supplied as launch arguments and may change depending on the network.
- The `drone_id` parameter selects the ROS interface, while the IP address determines the network endpoint.
- Successful ROS topic communication and TCP connection do not, by themselves, establish the physical identity of the drone responding at an IP address.
- Verify the physical drone-to-IP mapping before flight.
- Perform initial command and routing tests with propellers removed.
- Keep an emergency landing procedure ready before conducting flight tests.
