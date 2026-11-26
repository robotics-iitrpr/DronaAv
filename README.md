# DronaAv – Pluto ROS 2 Integration

This repository contains the ROS 2 integration for the **Drona Aviation Pluto drone**, including drone communication, Wi-Fi configuration, custom ROS 2 messages and keyboard-based control.

The repository includes the Pluto ROS 2 package along with a custom Wi-Fi configuration utility that allows users to configure the drone's connection to an external Wi-Fi network using a ROS 2 executable.

---

## 1. Repository Structure

```text
DronaAv/
├── README.md
└── src/
    ├── drone_sim/
    │
    └── pluto_ros2_package/
        ├── custom_msgs/
        ├── plutodrone/
        │   ├── plutodrone/
        │   │   ├── Common.py
        │   │   ├── Communication.py
        │   │   ├── PlutoNode.py
        │   │   ├── Protocol.py
        │   │   └── pluto_config_wifi.py
        │   └── setup.py
        │
        └── plutoserver/
            ├── launch/
            │   └── drone_comb.launch.py
            ├── plutoserver/
            └── setup.py
```

### ROS 2 Packages

| Package | Description |
|---|---|
| `custom_msgs` | Custom ROS 2 messages and services |
| `plutodrone` | Drone communication and control interface |
| `plutoserver` | Server-side communication and keyboard control |

---

## 2. PC Setup and Dependencies

Follow these steps when setting up the repository on a new PC.

### 2.1 Operating System

The development environment uses Ubuntu Linux.

### 2.2 Install ROS 2

Install ROS 2 on your system by following the official installation instructions:

[ROS 2 Installation Guide](https://docs.ros.org/en/jazzy/Installation.html)

The commands below assume ROS 2 Jazzy.

Source the ROS 2 environment:

```bash
source /opt/ros/jazzy/setup.bash
```

### 2.3 Install Required Tools

```bash
sudo apt update

sudo apt install -y \
    git \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep
```

Initialize rosdep if it has not already been initialized:

```bash
sudo rosdep init
rosdep update
```

---

## 3. Clone the Repository

Create a ROS 2 workspace:

```bash
mkdir -p ~/DronaAv_ws/src
cd ~/DronaAv_ws/src
```

Clone the required repository branch:

```bash
git clone -b pluto_hardware https://github.com/robotics-iitrpr/DronaAv.git
```

The repository will be available at:

```text
~/DronaAv_ws/src/DronaAv/
```

Navigate to the workspace:

```bash
cd ~/DronaAv_ws
```

---

## 4. Install Dependencies and Build

Source the ROS 2 environment:

```bash
source /opt/ros/jazzy/setup.bash
```

Install dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Build the workspace:

```bash
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

Verify that the packages are available:

```bash
ros2 pkg list | grep -E 'plutodrone|plutoserver|custom_msgs'
```

### Automatically Source the Workspace

To avoid sourcing the ROS 2 environment manually every time, add the following commands to your `~/.bashrc`:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/DronaAv_ws/install/setup.bash" >> ~/.bashrc
```

Reload the terminal configuration:

```bash
source ~/.bashrc
```

---

## 5. Pluto Drone Wi-Fi Configuration

The Pluto drone communicates with the PC over Wi-Fi.

This repository includes a custom ROS 2 executable:

```text
pluto_config_wifi
```

It is provided through:

```text
plutodrone/plutodrone/pluto_config_wifi.py
```

The utility is intended to configure the Pluto drone's Wi-Fi connection in Station (STA) mode, allowing the drone to connect to an external Wi-Fi network.

### 5.1 Connect to Pluto's Wi-Fi

1. Power on the Pluto drone.
2. Connect your PC to the Pluto drone's Wi-Fi network.
3. Ensure that the PC can communicate with the drone over the network.

### 5.2 Run the Wi-Fi Configuration Utility

Open a terminal and source the required environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash
```

Run the configuration utility:

```bash
ros2 run plutodrone pluto_config_wifi
```

Use the utility to configure the Wi-Fi credentials for the external network.

Once configured, the Pluto drone can connect to the external Wi-Fi network.

### 5.3 Connect the PC to the Same Network

After configuring STA mode:

1. Connect the PC to the same Wi-Fi network or hotspot.
2. Ensure that both the PC and Pluto drone are on the same network.
3. Identify the IP address assigned to the Pluto drone.

### 5.4 Configure the Drone IP Address

Open:

```text
src/pluto_ros2_package/plutodrone/plutodrone/Common.py
```

Update the drone IP address to match the IP assigned by the network.

The current development configuration uses:

```text
IP Address: 192.168.1.143
Port: 23
```

**Important:** The IP address may change depending on the network and DHCP configuration. Always verify the current IP address before running the communication node.

Test connectivity:

```bash
ping <PLUTO_IP_ADDRESS>
```

Replace `<PLUTO_IP_ADDRESS>` with the actual address of the drone.

---

## 6. Running the Pluto ROS 2 Package

Before running the ROS 2 nodes, ensure that:

- The Pluto drone is powered on.
- The PC and drone are connected to the same Wi-Fi network.
- The IP address in `Common.py` is correct.
- The ROS 2 workspace has been built and sourced.

The following commands should be executed in separate terminals.

### Terminal 1 – Pluto Communication Node

```bash
ros2 run plutodrone plutonode
```

This starts the main Pluto drone communication node.

### Terminal 2 – Pluto Server

```bash
ros2 run plutoserver plutoserver
```

This starts the Pluto server interface.

### Terminal 3 – Drone Control Launch

```bash
ros2 launch plutoserver drone_comb.launch.py
```

This launches the combined drone control interface, including keyboard-based control.

---

## 7. Keyboard-Based Control

The Pluto ROS 2 package supports keyboard-based drone control through the server interface.

Refer to the following documentation for the keyboard controls and corresponding key mappings:

[ROS Wiki – Pluto Drone Keyboard Control](https://wiki.ros.org/pluto_drone#Keyboard)

---

## 8. Troubleshooting

### ROS 2 Package Not Found

Source both environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash
```

### Drone Not Connecting

Check the following:

- The drone is powered on.
- The PC and drone are connected to the same network.
- The IP address in `Common.py` is correct.
- The drone is reachable over the network.

Test the connection:

```bash
ping <PLUTO_IP_ADDRESS>
```

### Build Errors

Try rebuilding the workspace:

```bash
cd ~/DronaAv_ws

rm -rf build install log

colcon build --symlink-install

source install/setup.bash
```

### Wi-Fi Configuration Issues

- Ensure that the PC is connected to the Pluto Wi-Fi network before running the configuration utility.
- Verify that the Wi-Fi credentials are correct.
- Ensure that the drone successfully connects to the external network.
- Verify the drone's assigned IP address before starting the communication node.

---

## 9. References and Documentation

### Pluto ROS 2 Package

[Drona Aviation – Pluto ROS 2 GitHub Repository](https://github.com/DronaAviation/pluto_ros2_package)

Original ROS 2 implementation, package structure and communication interface.

### Pluto Drone Keyboard Control

[ROS Wiki – Pluto Drone](https://wiki.ros.org/pluto_drone#Keyboard)

Keyboard-based drone control and operation instructions.

### ROS 2 Documentation

[ROS 2 Documentation](https://docs.ros.org/)

Installation, workspace configuration, package development and execution.

---

## 10. Safety Precautions

- Verify Wi-Fi connectivity before issuing drone commands.
- Verify the drone IP address before starting the communication node.
- Test communication with propellers removed before attempting flight.
- Ensure sufficient battery charge.
- Perform initial flight tests in a safe, open area.

---

**Project:** DronaAv – Pluto ROS 2 Integration  
**Repository:** [robotics-iitrpr/DronaAv](https://github.com/robotics-iitrpr/DronaAv)  
**Branch:** `pluto_hardware`
