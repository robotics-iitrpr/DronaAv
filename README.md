# X3 & Multi-Drone Swarm Simulation (ROS 2 Humble + Gazebo Harmonic)

A standalone ROS 2 workspace for simulating both a single X3 quadcopter and a **4-Drone Synchronized Swarm** (with a 10-foot overhead ArUco vision localizer, virtual structure trajectory planner, and closed-loop Pluto drift controller) in Gazebo Harmonic.

## 1. Workspace structure

``` text
DronaAv/
└── src/
    └── drone_sim/
        ├── launch/
        │   ├── swarm_wave_sim.launch.py         # 4-drone ArUco swarm line formation & wave launch
        │   └── x3_sim.launch.py                 # Single X3 drone launch
        ├── scripts/
        │   ├── aruco_vision_localizer.py        # 10ft ceiling camera OpenCV ArUco + solvePnP node & HUD
        │   ├── virtual_structure_generator.py   # 4-stage takeoff -> line formation -> rope-wave planner
        │   ├── pluto_drift_controller.py        # Closed-loop 3D PID + feedforward drift controller
        │   ├── pluto_to_gazebo_adapter.py       # Pluto (Roll/Pitch/Throttle/Yaw) -> Gazebo Twist adapter
        │   ├── start_gazebo.sh                  # Staggered Gazebo Server + GUI launcher with cleanup
        │   └── kill_sim.sh                      # Utility script to stop all simulation processes
        ├── worlds/
        │   ├── multicopter_4drones.sdf          # 4 scattered X3 drones with top ArUco markers + 10ft camera
        │   └── multicopter_velocity_control.sdf # Single X3 drone world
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

-   Ubuntu 22.04 (native or WSL2 with WSLg)
-   ROS 2 Humble
-   Gazebo Harmonic

After configuring the ROS 2 and Gazebo package repositories, install the relevant packages:

``` bash
sudo apt update
sudo apt install -y \
  gz-harmonic \
  ros-humble-ros-gzharmonic-bridge \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-catkin-pkg \
  python3-opencv \
  python3-numpy \
  psmisc
```

Official references:

-   [ROS 2 Humble installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
-   [Gazebo Harmonic installation](https://gazebosim.org/docs/harmonic/install_ubuntu/)
-   [Gazebo ROS 2 integration](https://gazebosim.org/docs/harmonic/ros2_integration/)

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

## 4. Launch Multi-Drone Swarm Simulation (Task 1: Line Formation + Wave)

After building and sourcing the workspace, launch the 4-drone ArUco-guided swarm simulation:

``` bash
ros2 launch drone_sim swarm_wave_sim.launch.py
```

### What happens on launch:
1. **Gazebo Harmonic** opens with 4 X3 quadcopters (`drone_0` to `drone_3`) placed at scattered ground positions beneath a **10-foot ($3.048\,\text{m}$) overhead ceiling camera**. Each drone carries a unique top-mounted `DICT_4X4_50` ArUco marker (`ID 0..3`).
2. **Drona Swarm Monitor Window** opens alongside Gazebo showing:
   - **Left Pane (`640×640`):** Live 10-foot ceiling camera feed overlaid with the target line formation, 3D-projected desired positions (`Des D0..D3`), detected ArUco markers (`Cur D0..D3`), and drift error vectors.
   - **Right Pane (`360×640`):** Interactive **`[RESTART SIM (R)]`** and **`[RANDOMIZE (N)]`** GUI buttons, a live side-elevation $(Y \text{ vs } Z)$ wave plot, and per-drone telemetry cards.
3. **4-Stage Autonomous Mission:**
   - **Stage 1 (Vertical Takeoff):** Overhead ArUco vision discovers all 4 scattered ground positions and lifts each drone straight up to $z = 1.0\,\text{m}$.
   - **Stage 2 (Line Formation Convergence):** Assigns non-crossing stations along the collinear line ($X = 0.0\,\text{m}, Y \in \{-1.5, -0.5, +0.5, +1.5\}\,\text{m}$) and drives the drones smoothly into formation.
   - **Stage 3 (Line Hold & Settle):** Stabilizes the 4-drone line formation.
   - **Stage 4 (Transverse Rope Wave):** Executes a synchronized particle-on-a-rope sinusoidal vertical wave while locking horizontal stations.

### Interactive GUI Controls:
- Click **`RESTART SIM (R)`** (or press `R` in the monitor window, or click Gazebo's `|<<` reset button) to reset and replay the mission from the default scattered positions without restarting the terminal.
- Click **`RANDOMIZE (N)`** (or press `N` in the monitor window) to spawn the 4 drones at **brand-new random scattered ground positions** and watch the ArUco vision planner re-solve and fly the line formation.

---

## 5. Launch Single X3 Drone Simulation

To run the baseline single-drone world instead:

``` bash
ros2 launch drone_sim x3_sim.launch.py
```

With the single-drone launch file running, open another terminal:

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

## 6. Troubleshooting

### Gazebo cannot find `model://X3`

Check that the model assets exist:

``` bash
ls ~/DronaAv/src/drone_sim/models/X3
```

The directory should contain `model.config`, `model.sdf`, and the model assets, including `meshes/`.

The launch file sets `GZ_SIM_RESOURCE_PATH` to include the package's `models` directory. For a manual Gazebo launch, set it yourself:

``` bash
export GZ_SIM_RESOURCE_PATH=$HOME/DronaAv/src/drone_sim/models:$GZ_SIM_RESOURCE_PATH
```

### No subscriber on the velocity command topic

Check that Gazebo is running and that the multicopter control plugin loaded:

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
