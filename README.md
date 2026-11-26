# DronaAv – Pluto ROS 2 Integration

ROS 2-based communication and control interface for the **Drona Aviation Pluto drone**. This repository integrates the Pluto ROS 2 package with DronaAv, providing Wi-Fi configuration, drone communication, custom ROS 2 interfaces and keyboard-based control.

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
| `plutodrone` | Pluto drone communication and control interface |
| `plutoserver` | Server-side communication and keyboard input handling |

---

## 2. Requirements

### Hardware
- Drona Aviation Pluto drone.
- Ubuntu-based computer with Wi-Fi connectivity.
- Pluto drone battery.

### Software
- Ubuntu Linux.
- ROS 2.
- Python 3.
- Git.
- Colcon build tools.
- Telnet client.

Install the required tools:

```bash
sudo apt update
sudo apt install git telnet python3-pip python3-colcon-common-extensions
```

Source your ROS 2 installation. The following example uses ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
```

---

## 3. Pluto Wi-Fi Configuration

The Pluto drone supports different Wi-Fi operating modes:

| Mode | Description |
|---|---|
| AP Mode | Pluto creates its own Wi-Fi network. |
| STA Mode | Pluto connects to an external Wi-Fi network or hotspot. |
| AP + STA Mode | Pluto operates in both modes simultaneously. |

### 3.1 Access Point (AP) Mode

In AP mode, the Pluto drone creates its own Wi-Fi network.

**Steps:**

1. Power on the Pluto drone.
2. Connect your computer to the Pluto Wi-Fi network.
3. Open a terminal and establish a Telnet connection.

Default connection details:

| Parameter | Value |
|---|---|
| SSID | `Pluto_XXXX` |
| Password | `dronaaviation` |
| IP Address | `192.168.4.1` |
| Port | `23` |

Connect using:

```bash
telnet 192.168.4.1 23
```

Test the AT command interface:

```text
+++AT
```

Expected response:

```text
OK
```

Set AP mode:

```text
+++AT MODE 2
```

### 3.2 Station (STA) Mode

In STA mode, the Pluto drone connects to an external Wi-Fi network, such as a laptop or mobile hotspot.

**Step 1: Configure Wi-Fi credentials**

```text
+++AT STA <SSID> <PASSWORD>
```

Example:

```text
+++AT STA MyHotspot MyPassword123
```

**Step 2: Enable STA mode**

```text
+++AT MODE 1
```

**Step 3: Restart the Wi-Fi module**

```text
+++AT RESET
```

After restarting, the Pluto drone attempts to connect to the configured Wi-Fi network.

Check the connected devices list on your router or hotspot to identify the IP address assigned to Pluto.

### 3.3 AP + STA Mode

To enable simultaneous Access Point and Station operation:

```text
+++AT MODE 3
```

### 3.4 Check Current Wi-Fi Mode

```text
+++AT MODE
```

This command displays the current Wi-Fi operating mode.

**Note:** AT command availability and exact syntax may vary with the installed Pluto Wi-Fi firmware. Refer to the official documentation before changing firmware-specific settings.

---

## 4. Configure Drone IP Address

After establishing Wi-Fi connectivity, update the drone IP address in:

```text
src/pluto_ros2_package/plutodrone/plutodrone/Common.py
```

The current development configuration uses:

```text
IP Address: 192.168.1.143
Port: 23
```

The IP address must match the address assigned to your Pluto drone.

If using STA mode, ensure that both the computer and Pluto are connected to the same network.

Test connectivity:

```bash
ping 192.168.1.143
```

Replace the IP address with the actual address of your drone if it changes.

---

## 5. Clone the Repository

Create a ROS 2 workspace:

```bash
mkdir -p ~/DronaAv_ws/src
cd ~/DronaAv_ws/src
```

Clone the required branch:

```bash
git clone -b pluto_hardware https://github.com/robotics-iitrpr/DronaAv.git
```

Navigate to the workspace:

```bash
cd ~/DronaAv_ws
```

---

## 6. Build the ROS 2 Workspace

Source ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
```

Build the workspace:

```bash
cd ~/DronaAv_ws
colcon build --symlink-install
```

Source the workspace:

```bash
source install/setup.bash
```

Verify the installed packages:

```bash
ros2 pkg list | grep -E 'plutodrone|plutoserver|custom_msgs'
```

For convenience, add the following commands to `~/.bashrc`:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/DronaAv_ws/install/setup.bash" >> ~/.bashrc
```

---

## 7. Running Pluto ROS 2 Nodes

Before starting the nodes, ensure:

- Pluto is powered on.
- The computer is connected to the correct Wi-Fi network.
- The drone IP address in `Common.py` is correct.
- The ROS 2 workspace has been built and sourced.

Open three separate terminals.

### Terminal 1 – Pluto Drone Communication

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash

ros2 run plutodrone plutonode
```

This starts the main Pluto communication node.

### Terminal 2 – Pluto Server

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash

ros2 run plutoserver plutoserver
```

This starts the server-side ROS 2 interface.

### Terminal 3 – Keyboard Control

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash

ros2 launch plutoserver drone_comb.launch.py
```

This launches the keyboard-based control interface.

---

## 8. Wi-Fi Configuration Utility

The package also contains a Wi-Fi configuration utility:

```bash
ros2 run plutodrone pluto_config_wifi
```

This utility is registered as a ROS 2 executable in `plutodrone/setup.py`.

---

## 9. Keyboard Controls

The keyboard interface provides manual control of the Pluto drone.

Refer to the official ROS Wiki keyboard documentation for the supported controls and key mappings:

[ROS Wiki – Pluto Drone Keyboard Control](https://wiki.ros.org/pluto_drone#Keyboard)

---

## 10. Troubleshooting

### Pluto is not connecting

Check:
- Pluto is powered on.
- The computer is connected to the correct Wi-Fi network.
- The configured drone IP address is correct.
- The computer and drone are on the same network.

Test connectivity:

```bash
ping <PLUTO_IP_ADDRESS>
```

### Telnet connection fails

Check:
- Correct Wi-Fi network.
- Correct IP address.
- Port 23 accessibility.
- Wi-Fi module status.

### ROS 2 package not found

Source both environments:

```bash
source /opt/ros/jazzy/setup.bash
source ~/DronaAv_ws/install/setup.bash
```

### Rebuild after code changes

```bash
cd ~/DronaAv_ws

colcon build --symlink-install

source install/setup.bash
```

---

## 11. References and Documentation

The following resources were used for understanding and integrating the Pluto ROS 2 package and its control interface.

### Pluto ROS 2 Package
[Drona Aviation – Pluto ROS 2 GitHub Repository](https://github.com/DronaAviation/pluto_ros2_package)

Original ROS 2 implementation, package structure, communication interface and setup instructions.

### Pluto Drone Keyboard Control
[ROS Wiki – Pluto Drone](https://wiki.ros.org/pluto_drone#Keyboard)

Keyboard-based drone control and operation reference.

---

## 12. Safety Precautions

- Verify Wi-Fi connectivity before issuing drone commands.
- Check the configured IP address before starting communication.
- Test communication and motor commands with propellers removed.
- Ensure adequate battery charge before hardware testing.
- Perform initial flight tests in a safe, open area.

---

**Project:** DronaAv – Pluto ROS 2 Integration  
**Branch:** `pluto_hardware`  
**Repository:** [robotics-iitrpr/DronaAv](https://github.com/robotics-iitrpr/DronaAv)
```

**Important before publishing:** The AP/STA command syntax, keyboard mappings and Jazzy compatibility should be verified against the actual firmware and package. I've retained the commands from our setup discussion rather than claiming they've all been independently tested.
