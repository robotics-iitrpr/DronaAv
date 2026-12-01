# DronaAv

ROS 2 Humble software stack for Pluto 1.2 drones running MagisV2 firmware. It
provides Wi-Fi/MSP communication, telemetry, overhead-camera ArUco localization,
offboard position control, camera calibration, and optional keyboard control.

The normal flight stack has one drone node, one telemetry server, an ArUco
localization node, and a trajectory controller. Each drone is addressed by
`drone_id` and uses namespaced topics such as `/d1_odom` and `/d1_drone_command`.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- Pluto 1.2 / MagisV2 with `ANGLE` mode enabled and `BARO_MODE` OFF
- Wi-Fi TCP access to the drone, normally port `23`
- An overhead USB camera for localization

## Setup

Clone the repository and install the build tools:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-colcon-common-extensions \
  python3-rosdep v4l-utils qv4l2

sudo rosdep init          # skip if already initialized
rosdep update

git clone <repository-url> DronaAv
cd DronaAv
```

Install Python packages and ROS dependencies:

```bash
python3 -m pip install --user "numpy<2" "opencv-contrib-python==4.11.0.86"

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --skip-keys=ament_python -r -y
colcon build --symlink-install
source install/setup.bash
```

After a successful build, source these in every new terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/DronaAv
source install/setup.bash
```

### Docker

For the Docker workflow used by the team, see [Instructions.md](Instructions.md).
It uses Docker Compose to build the ROS workspace, publish the browser camera at
port `8080`, and preserve camera calibration data in a Docker volume.

From the repository root, start the same setup with:

```bash
xhost +local:root
docker compose -f compose.yaml -f compose.linux-gui.yaml up --build -d
docker compose -f compose.yaml -f compose.linux-gui.yaml exec dronaav bash
```

The container connects to the Pluto over the host PC's network. Open
`http://localhost:8080` on the host to use the browser camera. The Linux GUI
override forwards X11 for OpenCV calibration and localization windows. After
stopping the container, revoke local X11 access with `xhost -local:root`.

## Configure the drone

Connect the computer and Pluto to the same network. The default IP passed to
nodes is `192.168.1.143`; verify the actual address and pass it explicitly.

```bash
ping <PLUTO_IP>
ros2 run plutodrone pluto_config_wifi
```

The Wi-Fi utility can configure the drone to join a network. TCP port `23` is
configured in `src/pluto_ros2_package/plutodrone/plutodrone/Common.py`.

## Calibrate the camera

Run this from the directory containing the calibration output. The calibration
node receives images from `/camera/image_raw`; a camera publisher must be
running on that topic.

```bash
ros2 launch camera_calibration camera_calibration.launch.py
```

Useful overrides:

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  camera_topic:=/camera/image_raw camera_device:=/dev/video1 \
  width:=1280 height:=720
```

The result is `camera_calibration.npz`, along with `camera_settings.yaml`.
Measure the printed board size and override `square_len` / `marker_len` if
needed. See [camera_calibration](src/camera_calibration/README.md).

## Launch the full stack

Run the combined bringup for one drone:

```bash
ros2 launch bringup bringup.launch.py \
  drone_id:=1 \
  ip_address:=<PLUTO_IP> \
  marker_id:=<ARUCO_MARKER_ID> \
  camera_topic:=/camera/image_raw \
  calibration_file:=camera_calibration.npz \
  north_angle_deg:=0.0 \
  z_hover:=0.80
```

The combined launch starts the hardware bridge, telemetry service,
overhead-camera localizer, trajectory controller, hover planner, and browser
camera bridge.

For the browser-camera option, open `http://localhost:8080` and allow camera
access. For a physical overhead camera, use the standalone localization launch:

```bash
ros2 launch pluto_localization aruco_localization.launch.py \
  drone_id:=1 marker_id:=<ARUCO_MARKER_ID> camera_topic:=/camera/image_raw
```

The localization window shows a floor-calibration procedure. Calibrate it before
arming; key controls are `P` for a floor point, `A` to arm, and `K` or `Space`
to disarm.

## Other launch options

Hardware bridge and telemetry for one drone:

```bash
ros2 run plutodrone plutonode --ros-args \
  -p drone_id:=1 -p ip_address:=<PLUTO_IP>
ros2 run plutoserver plutoserver --ros-args -p drone_id:=1
```

Controller and a safe position-hold hover:

```bash
ros2 launch pluto_trajectory_controller hover.launch.py \
  drone_id:=1 z_hover:=0.80
```

Controller and circular trajectory:

```bash
ros2 launch pluto_trajectory_controller circular_wave.launch.py \
  drone_id:=1 radius:=0.45 z_center:=1.0 wave_amp:=0.15 omega:=0.65
```

Arm or disarm through ROS 2:

```bash
ros2 service call /d1_arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /d1_arm std_srvs/srv/SetBool "{data: false}"
```

Do not run keyboard command nodes at the same time as the trajectory controller;
both can publish `/d1_drone_command`.

## Basic checks

```bash
ros2 topic echo /d1_odom
ros2 topic echo /d1_sensor_data
ros2 topic echo /d1_drone_command
ros2 topic info /d1_drone_command
```

Package lookup and connection troubleshooting:

```bash
ros2 pkg list | grep -E 'pluto|camera'
ping <PLUTO_IP>
```

## Safety

- Remove propellers for software, network, and localization tests.
- Calibrate the floor and verify `/d1_odom`, axes, and setpoints before arming.
- Keep the drone on the ground until control values and world coordinates are
  verified.
- Use the disarm service or camera window immediately if tracking is lost.
- Flight is outside for initial open-loop testing; use a clear controlled area.

## Documentation

- [System architecture](docs/system_architecture.md)
- [Drone communication and control](docs/drone_communication_and_control.md)
- [Camera calibration](src/camera_calibration/README.md)
- [Overhead localization](src/pluto_localization/README.md)
- [Trajectory controller](src/pluto_trajectory_controller/README.md)
