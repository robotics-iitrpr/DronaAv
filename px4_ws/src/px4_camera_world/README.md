# PX4 Camera World

This package starts four PX4 SITL X500s in one Gazebo world, each carrying a
different 70 mm ArUco marker (IDs 0-3), under one fixed, downward-facing
camera. The camera is at 5.0 m, has a 1.1 rad horizontal field of view, and
publishes a 1920x1080 image at 30 Hz on `/overhead_camera/image`. The localizer
detects all four markers in that image and publishes each estimated pose as
`nav_msgs/Odometry` on `/x500_<id>/vision/odom`.

| Drone ID | Gazebo model | ArUco ID | Localization topic | PX4 ROS 2 namespace |
|---|---|---|---|---|
| 0 | `x500_0` | 0 | `/x500_0/vision/odom` | `/drone_0/fmu/...` |
| 1 | `x500_1` | 1 | `/x500_1/vision/odom` | `/drone_1/fmu/...` |
| 2 | `x500_2` | 2 | `/x500_2/vision/odom` | `/drone_2/fmu/...` |
| 3 | `x500_3` | 3 | `/x500_3/vision/odom` | `/drone_3/fmu/...` |

Build PX4 SITL, then build and source the ROS 2 workspace:

```bash
cd PX4-Autopilot
make px4_sitl_default
cd ../px4_ws
colcon build --packages-select px4_camera_world
source install/setup.bash
```

Start the simulation:

```bash
ros2 launch px4_camera_world sim.launch.py
```

Gazebo rendering is offloaded to the NVIDIA GPU by default on PRIME/hybrid
graphics systems. To use the default graphics device instead:

```bash
ros2 launch px4_camera_world sim.launch.py use_nvidia_gpu:=false
```

This affects Gazebo's rendering only. ODE physics, PX4 SITL, and the OpenCV
ArUco localization node still run on the CPU; OpenCV's ArUco detection and
`solvePnP` path used here do not automatically use CUDA. GPU rendering can
reduce graphics load, but it cannot by itself guarantee real-time factor 1.0
when physics or CPU image processing is the bottleneck. To check which GPU
OpenGL selects, run `glxinfo -B` with the same PRIME offload variables, or
watch `nvidia-smi` while Gazebo is running.

The launch starts Gazebo once, then starts four PX4 instances (`-i 0` through
`-i 3`) attached to the four models already in the world. PX4 assigns system
IDs 1-4, and the PX4 DDS clients use the `drone_<id>` namespaces shown above.
No controllers are started.

To launch only drone 0, use the single-drone world:

```bash
ros2 launch px4_camera_world sim_single.launch.py
```

This starts one PX4 instance attached to `x500_0`; the camera and other
simulation nodes remain enabled. NVIDIA rendering can be disabled here too
with `use_nvidia_gpu:=false`.

Start the shared Micro XRCE-DDS Agent and QGroundControl separately from the
repository root:

```bash
python3 launch/launch_qgc_agent.py
```

Run this helper once; its agent listens on UDP port 8888 for all four PX4
clients, and its single QGroundControl instance can display all four vehicles.

PX4, Gazebo Harmonic, ROS-Gazebo bridge, OpenCV ArUco, and Tk must be available.
The QGroundControl helper requires `MicroXRCEAgent` on `PATH` and the executable
`QGroundControl-x86_64.AppImage` in the repository root. It selects offscreen
mode when no graphical display is available.

The launch file defaults to `PX4-Autopilot/` in the repository root. To use a
different PX4 checkout:

```bash
ros2 launch px4_camera_world sim.launch.py px4_dir:=/path/to/PX4-Autopilot
```

The four model variants are generated from the base X500 ArUco model using
OpenCV's `DICT_4X4_50` dictionary. To regenerate them after changing the base
model:

```bash
python3 src/px4_camera_world/scripts/generate_aruco_models.py
```

The camera monitor previews and re-detects tags at 5 Hz to avoid duplicating
full-rate image processing; the localizer continues to process incoming camera
frames independently. It shows the four detected tags and their latest
camera-derived poses. The camera image can also be inspected with Gazebo
Transport:

```bash
gz topic -e -t /overhead_camera/image
```

To plot the 3D position error between each Gazebo model position and its
camera-localized odometry, start the simulation and run this in another
terminal:

```bash
ros2 run px4_camera_world pose_error_plot.py
```

The plot pairs each odometry update with the nearest Gazebo pose received
within 0.1 seconds and displays the last 60 seconds of error for each drone.

The launch uses PX4's Gazebo server configuration for the X500's IMU,
barometer, magnetometer, and GNSS sensors, and the world uses the same WGS84
origin as PX4's default Gazebo world.
