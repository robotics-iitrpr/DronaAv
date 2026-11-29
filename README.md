# DronaAv – Pluto ROS 2 Integration

ROS 2 interface for the Drona Aviation Pluto quadrotor running MagisV2 firmware. The repository provides Wi-Fi configuration, MSP communication, telemetry decoding, ROS 2 command interfaces, and keyboard-control nodes.

The integration is split between the ROS 2 computer-side software and the flight controller:

- **ROS 2 side:** connects to the drone over Wi-Fi, exchanges MSP packets, exposes command and service interfaces, and provides keyboard-control nodes.
- **MagisV2 side:** reads the incoming RC channels, estimates the drone's attitude, runs the flight-control and motor-mixing loops, and applies firmware safety logic.

For the detailed data paths and control responsibilities, see:
- [System architecture](docs/system_architecture.md)
- [Drone communication and control](docs/drone_communication_and_control.md)
- [Camera calibration and real xyz error check](docs/camera_calibration.md)

## Repository structure

```text
DronaAv/
├── README.md
├── docs/
│   ├── system_architecture.md
│   └── drone_communication_and_control.md
└── src/
    ├── drone_sim/
    └── pluto_ros2_package/
        ├── custom_msgs/
        │   ├── msg/
        │   │   ├── PlutoMsg.msg
        │   │   └── PlutoMsgAP.msg
        │   │
        │   └── srv/
        │       └── PlutoPilot.srv
        ├── plutodrone/
        │   └── plutodrone/
        │       ├── Common.py
        │       ├── Communication.py
        │       ├── Protocol.py
        │       ├── PlutoNode.py
        │       └── pluto_config_wifi.py
        └── plutoserver/
            ├── launch/
            │   └── drone_comb.launch.py
            └── plutoserver/
                ├── PlutoServer.py
                ├── key_command.py
                ├── key_handling.py
                ├── readInput.py
                └── RequestData.py
```

### ROS 2 packages

| Package | Purpose |
|---|---|
| `custom_msgs` | Defines the Pluto command messages and `PlutoPilot` service. |
| `plutodrone` | Implements the drone connection, MSP packet handling, telemetry decoding, and RC command transmission. |
| `plutoserver` | Provides the `pluto_service` server and keyboard-control nodes. |
| `drone_sim` | Contains the simulation package, models, worlds, and launch resources. |

## 1. PC setup

The current workspace targets **Ubuntu with ROS 2 Jazzy** and Python 3.

Install ROS 2 Jazzy by following the official [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation.html).

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

Install the common build and dependency tools:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-colcon-common-extensions python3-rosdep
```

Initialize rosdep if it has not already been initialized:

```bash
sudo rosdep init
rosdep update
```

If `rosdep init` reports that it has already been initialized, continue with `rosdep update`.

## 2. Clone the repository

Create a workspace and clone the hardware branch:

```bash
mkdir -p ~/DronaAv_ws/src
cd ~/DronaAv_ws/src
git clone -b pluto_hardware https://github.com/robotics-iitrpr/DronaAv.git
```

The resulting layout is:

```text
~/DronaAv_ws/
└── src/
    └── DronaAv/
```

## 3. Install dependencies and build

Run these commands from the workspace root:

```bash
cd ~/DronaAv_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

To source ROS 2 and this workspace automatically in new terminals, add the following lines to `~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash
```

Then reload the shell configuration:

```bash
source ~/.bashrc
```

## 4. Configure the Pluto Wi-Fi connection

The Pluto can be configured to join an external Wi-Fi network so that the computer and drone communicate over the same network.

1. Connect the computer to the Pluto's Wi-Fi access point.
2. Run the Wi-Fi configuration utility:

   ```bash
   ros2 run plutodrone pluto_config_wifi
   ```

3. Enter the external Wi-Fi network details when prompted.
4. Connect the computer to that same external Wi-Fi network.
5. Find the IP address assigned to the Pluto by the router. The address may change when DHCP assigns a new lease.
6. Update the drone IP address in:

   ```text
   src/pluto_ros2_package/plutodrone/plutodrone/Common.py
   ```

7. Verify that the configured address is reachable:

   ```bash
   ping <PLUTO_IP_ADDRESS>
   ```

The current communication configuration uses TCP port `23`. Confirm the IP address and port in `Common.py` before running the nodes. Do not assume that a previously used IP address will remain valid on a different router or after reconnecting.

## 5. Run the ROS 2 nodes

Open terminals with the ROS 2 and workspace environments sourced.

**Terminal 1 – drone interface:**

```bash
ros2 run plutodrone plutonode
```

This node opens the network connection to the Pluto, receives MSP telemetry, and sends RC channel commands.

**Terminal 2 – Pluto service server:**

```bash
ros2 run plutoserver plutoserver
```

This starts the `pluto_service` server. It receives telemetry requests from `plutonode` and logs the received values. The current server implementation returns a fixed `rc_aux1` value of `1800`; it is not currently a complete autonomous command-generation service.

**Terminal 3 – keyboard control:**

```bash
ros2 launch plutoserver drone_comb.launch.py
```

The launch file is intended to start the keyboard command and keyboard handling nodes. In the source currently documented, `generate_launch_description()` builds the launch description but does not return it; add `return ld` at the end of that function before relying on this launch command.

## 6. ROS 2 command interfaces

The main command topics are:

| Interface | Type | Role |
|---|---|---|
| `/drone_command` | `custom_msgs/msg/PlutoMsg` | Manual RC channels, auxiliary channels, command type, trim values, and autopilot flag. |
| `/drone_ap_command` | `custom_msgs/msg/PlutoMsgAP` | Four-channel autopilot RC command input. |
| `pluto_service` | `custom_msgs/srv/PlutoPilot` | Carries decoded telemetry to the service server and returns eight RC/auxiliary response fields. |

The exact message fields and data flow are described in [Drone communication and control](docs/drone_communication_and_control.md).

## 7. Troubleshooting checks

- **Package or executable not found:** source both ROS 2 Jazzy and the workspace, then rebuild if necessary.
- **Drone connection fails:** check that the computer and Pluto are on the same network, confirm the Pluto IP in `Common.py`, and test reachability with `ping`.
- **Connection works intermittently:** check whether the router has changed the Pluto's DHCP address. Consider a DHCP reservation on the router if a stable address is required.
- **Build fails:** run `rosdep install` from the workspace root and inspect the first package-specific build error.
- **No telemetry or commands:** confirm that the drone interface node is running and that the network connection is established.

## 8. Safety

- Remove the propellers during initial connection checks, software tests, and bench debugging.
- Verify the drone IP address and network before starting the interface.
- Keep the drone disarmed while checking command and telemetry paths.
- Test flight commands in a clear, controlled area and maintain a safe distance.
- MagisV2 contains its own flight-control and safety logic. Do not assume that a ROS 2 command overrides firmware protections.

## References

- [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/)
- [Drona Aviation ROS package / Pluto resources](https://github.com/DronaAviation)
