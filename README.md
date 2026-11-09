# X3 Drone Simulation (ROS 2 + Gazebo Harmonic)

A standalone ROS 2 workspace for simulating an X3 quadcopter in Gazebo
Harmonic and sending velocity commands from ROS 2.

## 1. Tested environment

  Component            Version / configuration
  -------------------- ----------------------------
  OS                   Ubuntu 22.04.5 LTS
  ROS 2                Humble
  Gazebo               Harmonic / Gazebo Sim 8.14
  ROS--Gazebo bridge   `ros_gz_bridge`
  Build system         `colcon`
  Drone model          X3 UAV, stored locally

Use Gazebo Harmonic (Gazebo Sim 8) with this project. Ensure that the
installed `ros_gz_bridge` is compatible with ROS 2 Humble and Gazebo
Harmonic.

The simulation does not require PX4, CUDA, PyTorch, or an NVIDIA GPU.

## 2. Workspace structure

``` text
DronaAv/
└── src/
    └── drone_sim/
        ├── launch/
        │   └── x3_sim.launch.py
        ├── worlds/
        │   └── multicopter_velocity_control.sdf
        ├── models/
        │   └── X3/
        │       ├── meshes/
        │       ├── model.config
        │       └── model.sdf
        ├── package.xml
        └── CMakeLists.txt
```

The world includes the local model using:

``` xml
<uri>model://X3</uri>
```

The world has been modified to include X3 only; the X4 include has been
removed.

**When sharing this project, include the complete `models/X3`
directory**, including its meshes and model files.

## 3. Prerequisites

Install:

-   Ubuntu 22.04
-   ROS 2 Humble
-   Gazebo Harmonic / Gazebo Sim 8
-   A `ros_gz_bridge` build compatible with Humble and Harmonic
-   `colcon`, `rosdep`, and `catkin_pkg`

After configuring the ROS 2 and Gazebo package repositories, install the
relevant packages:

``` bash
sudo apt update
sudo apt install -y \
  gz-harmonic \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-catkin-pkg
```

Install the Harmonic-compatible ROS--Gazebo bridge package available in
your configured repositories. Verify that `parameter_bridge` is
available:

``` bash
ros2 pkg executables ros_gz_bridge
```

Official references:

-   [ROS 2 Humble
    installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
-   [Gazebo Harmonic
    installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)
-   [Gazebo ROS 2
    integration](https://gazebosim.org/docs/harmonic/ros2_integration/)

## 4. Build

Source ROS 2:

``` bash
source /opt/ros/humble/setup.bash
```

Build the workspace:

``` bash
cd ~/DronaAv

colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Then source the workspace:

``` bash
source install/setup.bash
```

### Python environment note

ROS 2 Humble on Ubuntu 22.04 uses the system Python 3.10 environment. An
active Conda environment may cause CMake/ament to select Conda's Python
and fail to find dependencies such as `catkin_pkg`.

Before building, deactivate Conda until `which python3` returns
`/usr/bin/python3`:

``` bash
conda deactivate
which python3
python3 --version
```

The explicit CMake argument `-DPython3_EXECUTABLE=/usr/bin/python3` also
selects system Python.

## 5. Launch

After building and sourcing the workspace:

``` bash
ros2 launch drone_sim x3_sim.launch.py
```

The launch file starts Gazebo with the X3-only world, configures the
local model resource path, and starts the ROS--Gazebo bridge for the
velocity command topic.

## 6. ROS 2 topics and message types

The launch file bridges this command topic:

  --------------------------------------------------------------------------------------------
  ROS 2 topic                  ROS 2 type                  Gazebo type       Direction
  ---------------------------- --------------------------- ----------------- -----------------
  `/X3/gazebo/command/twist`   `geometry_msgs/msg/Twist`   `gz.msgs.Twist`   ROS 2 → Gazebo

  --------------------------------------------------------------------------------------------

Equivalent bridge command:

``` bash
ros2 run ros_gz_bridge parameter_bridge \
  "/X3/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist"
```

The following Gazebo Transport topics have been observed:

  Gazebo topic                       Purpose
  ---------------------------------- -------------------------------------
  `/X3/enable`                       Multicopter controller enable input
  `/X3/gazebo/command/twist`         Velocity command input
  `/X3/gazebo/command/motor_speed`   Motor-speed command input

These are Gazebo topics; they are not ROS 2 topics unless separately
bridged.

Inspect Gazebo topics:

``` bash
gz topic -l
gz topic -i -t /X3/gazebo/command/twist
```

Inspect ROS 2 topics:

``` bash
ros2 topic list
```

## 7. Control the drone

### Direct Gazebo command

Send a one-time vertical velocity command:

``` bash
gz topic -t /X3/gazebo/command/twist \
  -m gz.msgs.Twist \
  -p 'linear: {z: 0.5}'
```

Continuously publish at 10 Hz:

``` bash
gz topic -t /X3/gazebo/command/twist \
  -m gz.msgs.Twist \
  -p 'linear: {z: 0.5}' \
  -r 10
```

Stop the publisher with `Ctrl+C`.

### ROS 2 command

With the launch file running, open another terminal:

``` bash
source /opt/ros/humble/setup.bash
source ~/DronaAv/install/setup.bash
```

Publish a vertical velocity command at 10 Hz:

``` bash
ros2 topic pub --rate 10 /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {z: 0.5}}"
```

For a forward velocity command:

``` bash
ros2 topic pub --rate 10 /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}}"
```

`geometry_msgs/msg/Twist` contains linear and angular velocity fields.
Axis interpretation and command behavior depend on the Gazebo plugin
configuration.

> **Safety note:** This is a simulation interface, not a real-drone
> control interface. The drone may continue moving after publishing
> stops, depending on controller behavior. Stop the publisher with
> `Ctrl+C` and reset or stop the simulation when needed.

## 8. Troubleshooting

### Gazebo cannot find `model://X3`

Check that the model assets exist:

``` bash
ls ~/DronaAv/src/drone_sim/models/X3
```

The directory should contain `model.config`, `model.sdf`, and the model
assets, including `meshes/`.

The launch file sets `GZ_SIM_RESOURCE_PATH` to include the package's
`models` directory. For a manual Gazebo launch, set it yourself:

``` bash
export GZ_SIM_RESOURCE_PATH=$HOME/DronaAv/src/drone_sim/models:$GZ_SIM_RESOURCE_PATH
```

### No subscriber on the velocity command topic

Check that Gazebo is running and that the multicopter control plugin
loaded:

``` bash
gz topic -i -t /X3/gazebo/command/twist
```

The topic should show a subscriber with message type `gz.msgs.Twist`.

### ROS 2 cannot find `ros_gz_bridge`

Source ROS 2 and check the bridge installation:

``` bash
source /opt/ros/humble/setup.bash
ros2 pkg executables ros_gz_bridge
```

### `ModuleNotFoundError: catkin_pkg` during build

Deactivate Conda, source ROS 2, remove stale build outputs, and rebuild:

``` bash
conda deactivate
source /opt/ros/humble/setup.bash

cd ~/DronaAv
rm -rf build install log

colcon build --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

## 9. Current scope and limitations

-   This package runs an X3 model using Gazebo's multicopter
    velocity-control and motor-model systems.
-   The velocity controller can use the simulated state maintained by
    Gazebo; the current X3 model does not define onboard IMU, camera,
    LiDAR, GPS, or other sensor elements.
-   This is a Gazebo-only control setup. It does not run PX4 or Pluto's
    MagisV2 firmware.
-   Sensor simulation, ROS sensor topics, localization, state
    estimation, and autonomous trajectory tracking are not included
    unless added separately.

## 10. Model licensing

Before redistributing the X3 model assets, check the original model's
`model.config` and source listing for license and attribution
requirements. Include any required attribution and license notices in
your repository.
