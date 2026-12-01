# DronaAv - PX4 Sim

A PX4 SITL simulation environment with Gazebo, ROS 2, Micro XRCE-DDS Agent, QGroundControl, and attitude-based offboard control.

## 1. Clone the Repository

```bash
git clone --branch PX4 https://github.com/robotics-iitrpr/DronaAv
cd DronaAv
```

**Important:** Make sure ROS 2 is not automatically sourced in your `~/.bashrc`. Sourcing ROS 2 globally can interfere with PX4's build environment.

If you have the following line in your `.bashrc`, remove or comment it out:

```bash
source /opt/ros/humble/setup.bash
```

You can source ROS 2 manually in the terminals where it is required.

## 2. Get PX4 and Its Dependencies

Clone PX4 with all its submodules:

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
```

Install the required dependencies:

```bash
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools
```

## 3. Build and Test the Simulator

From the repository directory, run the launcher:

```bash
cd ~/DronaAv
python3 launch/launch_px4_sim.py
```

This runs `make px4_sitl gz_x500` from `PX4-Autopilot/`.

The first build may take some time.

When successful, you should see:
- The Gazebo window with the X500 quadcopter.
- A `pxh>` prompt in the terminal.

Stop the simulation using `Ctrl+C` for now.

**Troubleshooting:** If you encounter `unknown target 'gz_x500'`, run:

```bash
make distclean
make px4_sitl gz_x500
```

## 4. Build the Micro XRCE-DDS Agent

The Micro XRCE-DDS Agent acts as a bridge between PX4 and ROS 2.

Navigate back to the repository directory:

```bash
cd ~/DronaAv
```

Clone the required version:

```bash
git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
```

Build and install:

```bash
cd Micro-XRCE-DDS-Agent
mkdir build
cd build

cmake ..
make
sudo make install
sudo ldconfig /usr/local/lib/
```

**Note:** Version `v2.4.3` is the version specified in the PX4 v1.17 documentation.

## 5. Build the ROS 2 Workspace

Navigate to the ROS 2 workspace:

```bash
cd ~/DronaAv/px4_ws
```

Source ROS 2 Humble manually:

```bash
source /opt/ros/humble/setup.bash
```

Build the workspace:

```bash
colcon build
```

Source the workspace:

```bash
source install/setup.bash
```

## 6. Install QGroundControl

Download **QGroundControl v5.0.8**:

[Download QGroundControl v5.0.8 (AppImage)](https://github.com/mavlink/qgroundcontrol/releases/download/v5.0.8/QGroundControl-x86_64.AppImage)

Move the downloaded AppImage into the `DronaAv` repository directory.

Navigate to the repository directory:

```bash
cd ~/DronaAv
```

Make the AppImage executable:

```bash
chmod +x ./QGroundControl-x86_64.AppImage
```

Install the required dependencies:

```bash
sudo apt update

sudo apt install -y \
    libfuse2 \
    libxcb-xinerama0 \
    libxkbcommon-x11-0 \
    libxcb-cursor0 \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-libav \
    gstreamer1.0-gl
```

## 7. Run the Simulation and Offboard Controller

Once all the dependencies and workspaces are built, follow the terminal setup below.

### Terminal 1: Start QGroundControl and the Micro XRCE-DDS Agent

```bash
python3 launch/launch_qgc_agent.py
```

Run this helper once alongside the simulator. The single agent and QGroundControl
instance are shared by all four PX4 drones; this helper does not start the
simulation.

The launcher starts QGroundControl and `MicroXRCEAgent udp4 -p 8888` together. It uses QGroundControl's normal display when available, or Qt's offscreen platform when no display is detected. To force offscreen mode, pass `--headless`:

```bash
python3 launch/launch_qgc_agent.py --headless
```

Offscreen mode does not provide a visible QGroundControl interface and may be limited by the system's Qt rendering support. The PX4 simulator automatically starts its uXRCE-DDS client and connects to the agent on UDP port `8888` on localhost.

### Terminal 2: Start PX4 and Gazebo

Navigate to the repository directory and run the launcher:

```bash
cd ~/DronaAv
python3 launch/launch_px4_sim.py
```

The Micro XRCE-DDS Agent terminal should now start printing topic-creation messages as the connection is established.

### Alternative: Start the Camera World

This launch starts the camera world and four PX4 instances. Start
`launch_qgc_agent.py` separately once for the shared Micro XRCE-DDS Agent and
QGroundControl; do not also run `launch_px4_sim.py`. Build and launch from the
ROS 2 workspace:

```bash
cd ~/DronaAv/px4_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select px4_camera_world
source install/setup.bash
ros2 launch px4_camera_world sim.launch.py
```

By default, the launch uses `~/DronaAv/PX4-Autopilot`. To use another PX4
checkout, pass its path:

```bash
ros2 launch px4_camera_world sim.launch.py px4_dir:=/path/to/PX4-Autopilot
```

### Terminal 3: Start the Roll-Pitch-Yaw-Throttle Offboard Controller

The `rpyt_offboard.py` script is already provided in the repository root.

Navigate to the repository directory and run:

```bash
cd ~/DronaAv
python3 rpyt_offboard.py
```

The script follows PX4's offboard control requirements:

- **Setpoint streaming:** PX4 requires a continuous setpoint stream for at least one second before arming in offboard mode or switching to it. If the stream drops below 2 Hz, PX4 exits offboard mode. The script streams setpoints at 20 Hz and switches to offboard mode after 1.5 seconds.
- **Command format:** Attitude commands are sent as a quaternion along with a `thrust_body` value normalized to `[-1, 1]` in the body FRD (Forward-Right-Down) frame.
- **Angle conversion:** The script automatically converts the specified roll, pitch, and yaw angles into a quaternion.

The controller arms the drone with throttle initially set to `0`.

### Terminal 5: Send Control Commands

Use another terminal to adjust the drone's throttle and attitude through ROS 2 parameters.

First, source ROS 2 and the workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/DronaAv/px4_ws/install/setup.bash
```

**Increase throttle to lift off:**

```bash
ros2 param set /rpyt_controller throttle 0.6
```

**Adjust pitch:**

```bash
ros2 param set /rpyt_controller pitch_deg -5.0
```

**Adjust yaw:**

```bash
ros2 param set /rpyt_controller yaw_deg 90.0
```

You can change these parameters while the controller is running.

**Important:** Use floating-point values (e.g., `0.6` instead of `1`) when setting parameters. ROS 2 parameter types must match the types declared by the controller.

---

## Repository Structure

After completing the setup, the directory structure should look approximately like this:

```text
DronaAv/
│
├── PX4-Autopilot/
│
├── Micro-XRCE-DDS-Agent/
│
├── px4_ws/
│   ├── src/
│   ├── build/
│   ├── install/
│   └── log/
│
├── QGroundControl-x86_64.AppImage
│
└── rpyt_offboard.py
```