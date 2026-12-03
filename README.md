# DronaAv

Connect a Pluto quadrotor over Wi-Fi, read its MagisV2 telemetry in ROS 2 and view it in the ground control station. Start with one drone so you can verify its address and sensor stream before connecting the rest of the fleet.

## 1. Clone the branch

The commands below assume the checkout is in `~/DronaAv`.

```bash
cd ~
git clone --branch swarm-gcs-and-algo-final https://github.com/robotics-iitrpr/DronaAv.git
cd DronaAv
```

## 2. Build the ROS 2 workspace

Start in a new Bash terminal with ROS 2 already installed. These commands use Jazzy on Ubuntu 24.04. For a Humble Airlink on Ubuntu 22.04, source `/opt/ros/humble/setup.bash` instead.

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions python3-rosdep python3-venv ros-$ROS_DISTRO-cv-bridge
```

If this is the first time using rosdep on this machine, run `sudo rosdep init` once. Then install the workspace dependencies and build.

```bash
rosdep update
rosdep install --from-paths src/pluto_ros2_package src/pluto_localization src/pluto_trajectory_controller src/ground_control --ignore-src -r -y
/usr/bin/python3 -m venv --system-site-packages .venv
touch .venv/COLCON_IGNORE
source .venv/bin/activate
python -m pip install -r requirements.txt
# Make the same Python dependencies visible to ROS executables using system Python.
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
colcon build --symlink-install --packages-up-to custom_msgs plutodrone plutoserver pluto_localization pluto_trajectory_controller ground_control
source install/setup.bash
ros2 pkg prefix plutodrone
```

The last command should print a path inside `~/DronaAv/install`. **In every new ROS terminal**, load the environment before running a node or checking a topic.

```bash
cd ~/DronaAv
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
export PYTHONPATH="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))'):${PYTHONPATH:-}"
source install/setup.bash
```

## 3. Connect a physical Pluto

Start with the propellers removed. Connect the computer and drone to the same network. For router setup, run `ros2 run plutodrone pluto_config_wifi` while connected to the drone's access point, then reconnect the computer to the router and look up the drone's assigned IP.

Start the telemetry server for drone 1 in a sourced terminal.

```bash
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

In a second sourced terminal, replace the example IP with the drone's address and start the bridge.

```bash
ros2 run plutodrone plutonode --ros-args -p drone_id:=1 -p ip_address:=192.168.1.101
```

In a third sourced terminal, read one sensor message.

```bash
ros2 topic echo /d1_sensor_data --once
```

Look for battery and attitude readings from drone 1. If the command keeps waiting, check the bridge terminal for connection errors and confirm the IP address assigned by the router. For a fleet, follow the [four-drone connection guide](docs/four_drone_configuration.md).

## 4. View live telemetry

Keep the bridge and telemetry server running. In the third terminal, start the GCS backend for one physical drone.

```bash
ros2 launch ground_control ground_control.launch.py profile:=hardware_pluto num_drones:=1
```

In another terminal, start the portal with Node.js 18.19+ and npm installed.

```bash
cd ~/DronaAv/src/ground_control/web_portal
npm ci
npm run dev
```

Open the URL printed by Vite (normally http://127.0.0.1:5173). Select **LIVE WS**. **WS OK** confirms the browser is connected to the backend. Check the drone's readings against the sensor topic from step 3.

## Where to go next

| Task | Guide |
|---|---|
| Calibrate the overhead camera and verify position on `/d1_odom` | [Localization](src/pluto_localization/README.md) |
| Configure position control for a drone | [Trajectory controller](src/pluto_trajectory_controller/README.md) |
| Inspect Line Wave and Circular Wave setpoints | [Swarm planner](src/circular_wave_sim/README.md) |
| Inspect pre-flight checks or serve the portal offline | [Ground control](src/ground_control/README.md) |
| Trace a telemetry packet from the drone to ROS | [Drone communication and control](docs/drone_communication_and_control.md) |
| Browse package and architecture references | [Documentation index](docs/README.md) |
