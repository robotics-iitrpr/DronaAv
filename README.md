# X3 Drone Simulation (ROS 2 + Gazebo Harmonic)

A standalone ROS 2 workspace for simulating an X3 quadcopter in Gazebo
Harmonic and sending velocity commands from ROS 2.

## 1. Workspace structure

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

## 2. Prerequisites

Install:

-   Ubuntu 22.04
-   ROS 2 Humble
-   Gazebo Harmonic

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

Official references:

-   [ROS 2 Humble
    installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
-   [Gazebo Harmonic
    installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)
-   [Gazebo ROS 2
    integration](https://gazebosim.org/docs/harmonic/ros2_integration/)

## 3. Build

Source ROS 2:

``` bash
source /opt/ros/humble/setup.bash
```

Build the workspace:

``` bash
cd ~/DronaAv

colcon build --symlink-install
```

Then source the workspace:

``` bash
source install/setup.bash
```


## 4. Launch

After building and sourcing the workspace:

``` bash
ros2 launch drone_sim x3_sim.launch.py
```

The launch file starts Gazebo with the X3-only world, configures the
local model resource path, and starts the ROS--Gazebo bridge for the
velocity command topic.

## 5. Control the drone



With the launch file running, open another terminal:

``` bash
source /opt/ros/humble/setup.bash
source ~/DronaAv/install/setup.bash
```

Publish a vertical velocity command:

``` bash
ros2 topic pub --once /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {z: 0.5}}"
```

For a forward velocity command:

``` bash
ros2 topic pub --once /X3/gazebo/command/twist \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}}"
```

`geometry_msgs/msg/Twist` contains linear and angular velocity fields.
Axis interpretation and command behavior depend on the Gazebo plugin
configuration.


## 6. Troubleshooting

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

---

## 7. Four-Drone Swarm Simulation

This repository also includes a four-drone X3 swarm simulation for
formation-control and coordinated-movement experiments. The single-drone
instructions above are unchanged.

### Features

- Four independently simulated X3 drones.
- ROS 2 communication through `ros_gz_bridge`.
- Odometry feedback for each drone.
- Python-based swarm control algorithms.
- Formation and trajectory experiments.

### Launch the four-drone simulation

Build and source the workspace:

```bash
cd ~/DronaAv
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Launch Gazebo and the ROS-Gazebo bridge:

```bash
ros2 launch drone_sim swarm_four.launch.py
```

### Run the swarm missions

Open another terminal and source the workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/DronaAv/install/setup.bash
cd ~/DronaAv
```

Square formation mission:

```bash
python3 scripts/x3_unified_swarm_controller.py --task square
```

Line formation with travelling vertical wave:

```bash
python3 scripts/x3_unified_swarm_controller.py --task line_wave
```

Circular formation with travelling vertical wave:

```bash
python3 scripts/x3_unified_swarm_controller.py --task circle_wave
```

If you cloned the repository somewhere other than `~/DronaAv`, replace
that path with your own workspace path.

### Detailed swarm documentation

For the algorithm architecture, controller details, configuration,
mathematical explanation, and troubleshooting, see:
[Multi-Drone Swarm Algorithms](swarm-algorithms/README.md)
