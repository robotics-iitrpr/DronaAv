# PX4 Camera World

This package starts a Gazebo world with one PX4 SITL X500 carrying an ArUco
marker and one fixed, downward-facing camera. The camera is at 5.0 m and
publishes a 1920x1080 image at 30 Hz on `/overhead_camera/image`. The localizer
uses the Gazebo camera calibration and a 70 mm ArUco marker (ID 0), then
publishes the estimated drone pose as `nav_msgs/Odometry` on
`/x500_0/vision/odom`.

Build and source the ROS 2 workspace:

```bash
cd px4_ws
colcon build --packages-select px4_camera_world
source install/setup.bash
```

Start the simulation after PX4-Autopilot and Gazebo Harmonic have been built
and installed, with ROS-Gazebo bridge, OpenCV ArUco, and Tk available:

```bash
ros2 launch px4_camera_world sim.launch.py
```

The launch file defaults to `PX4-Autopilot/` in the repository root. To use a
different PX4 checkout:

```bash
ros2 launch px4_camera_world sim.launch.py px4_dir:=/path/to/PX4-Autopilot
```

PX4 connects to the tagged X500 already in the world, so no additional drone
is spawned. The launch opens a camera monitor window with the detected marker
and estimated position/orientation. The camera image can also be inspected
with Gazebo Transport:

```bash
gz topic -e -t /overhead_camera/image
```

The launch uses PX4's Gazebo server configuration for the X500's IMU,
barometer, magnetometer, and GNSS sensors, and the world uses the same WGS84
origin as PX4's default Gazebo world.
