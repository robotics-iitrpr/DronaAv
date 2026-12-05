# DronaAv - Simulation

A PX4 SITL simulation environment with Gazebo, ROS 2, Micro XRCE-DDS Agent, QGroundControl, and attitude-based offboard control.

## 1. Clone the Repository

```bash
git clone --branch PX4 <repository-url>
cd DronaAv
```

**Important:** Make sure ROS 2 is not automatically sourced in your `~/.bashrc`. Sourcing ROS 2 globally can interfere with PX4's build environment.

If you have the following line in your `.bashrc`, remove or comment it out:

```bash
source /opt/ros/humble/setup.bash
```

You can source ROS 2 manually in the terminals where it is required.

## 2. Install PX4 Dependencies

Install the required dependencies:

```bash
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx --no-sim-tools
```

## 3. Build the Micro XRCE-DDS Agent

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

## 4. Build the ROS 2 Workspace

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

## 5. Install QGroundControl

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

## 6. Run the Simulation and Trajectory Controller

Once all the dependencies and workspaces are built, follow the terminal setup below.

### Terminal 1: Start QGroundControl and the Micro XRCE-DDS Agent

```bash
python3 launch/launch_qgc_agent.py
```

Run this helper once alongside the simulator. The single agent and QGroundControl
instance are shared by all four PX4 drones; this helper does not start the
simulation.

The launcher starts QGroundControl and `MicroXRCEAgent udp4 -p 8888` together. It uses QGroundControl's normal display when available, or Qt's offscreen platform when no display is detected.

### Terminal 2: Start PX4 and Gazebo world(4 drones)

Navigate to the repository directory and run the launcher:

```bash
cd ~/DronaAv
ros2 launch px4_camera_world sim.launch.py
```

The Micro XRCE-DDS Agent terminal should now start printing topic-creation messages as the connection is established.


### Terminal 3: Start all four controllers

#### Swarm Hover 

```bash
cd ~/pluto/DronaAvPX4/px4_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pluto_trajectory_controller swarm_hover.launch.py
```

#### Swarm Line Formation with Wave Motion 

```bash
cd ~/pluto/DronaAvPX4/px4_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pluto_trajectory_controller line_formation.launch.py
```

#### Swarm Ciruclar Formation with Wave Motion 

```bash
cd ~/pluto/DronaAvPX4/px4_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pluto_trajectory_controller circular_formation.launch.py
```

---

## Repository Structure

After completing the setup, the directory structure should look approximately like this:

```text
DronaAvPX4/
│
├── PX4-Autopilot/
├── Micro-XRCE-DDS-Agent/
├── launch/
│   ├── launch_px4_sim.py
│   └── launch_qgc_agent.py
├── px4_ws/
│   ├── src/
│   │   ├── pluto_trajectory_controller/
│   │   ├── px4_camera_world/
│   │   └── px4_msgs/
│   ├── build/
│   ├── install/
│   ├── log/
│   └── trajectory_logs/
├── QGroundControl-x86_64.AppImage
├── README.md
└── rpyt_offboard.py
```

## Docker

The repository includes a `Dockerfile` that builds ROS 2 Humble, PX4 SITL,
Gazebo, the Micro XRCE-DDS Agent, and the `px4_ws` ROS 2 workspace.

### Build the image

From the repository root:

```bash
docker build -t dronaav-px4:latest .
```

### Start the container

For Linux hosts with X11 forwarding and host networking:

```bash
xhost +SI:localuser:"$(id -un)"
docker run --rm -it \
  --network host \
  --env DISPLAY="${DISPLAY}" \
  --env QT_X11_NO_MITSHM=1 \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  dronaav-px4:latest
```

The container's default shell sources ROS 2 Humble and the built
`px4_ws/install` workspace.

Inside the container, start the shared DDS bridge and optional graphical
QGroundControl:

```bash
cd /DronaAv
python3 launch/launch_qgc_agent.py
```

Open additional containers with `docker exec` requires starting the container
in the background instead of using the interactive command above:

```bash
xhost +SI:localuser:"$(id -un)"
docker run --name dronaav-px4 \
  --network host \
  --env DISPLAY="${DISPLAY}" \
  --env QT_X11_NO_MITSHM=1 \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -d dronaav-px4:latest \
  bash -lc "while true; do sleep 3600; done"
```

Start the simulation in one container shell:

```bash
docker exec -it dronaav-px4 bash
cd /DronaAv
source /opt/ros/humble/setup.bash
source /DronaAv/px4_ws/install/setup.bash
ros2 launch px4_camera_world sim.launch.py
```

Start a swarm controller in another shell:

```bash
docker exec -it dronaav-px4 bash
cd /DronaAv
source /opt/ros/humble/setup.bash
source /DronaAv/px4_ws/install/setup.bash
ros2 launch pluto_trajectory_controller swarm_hover.launch.py
```

Stop and remove the background container when finished:

```bash
docker stop dronaav-px4
docker rm dronaav-px4
```