# 4-Drone Circular Wave Formation

ROS 2 trajectory generator, pre-flight validator, and mock odometry bridge for the 4-drone circular rotating wave formation.

## Overview

- **Drones:** 4 (`X3_1`, `X3_2`, `X3_3`, `X3_4`)
- **Subscribed Topics:** `/X3_1/odometry` to `/X3_4/odometry` (`nav_msgs/msg/Odometry` at 30 Hz)
- **Published Topics (50 Hz):**
  - `/X3_i/target_pose` (`geometry_msgs/msg/PoseStamped` with `header.stamp` and `frame_id = 'world'`)
  - `/X3_i/cmd_vel` (`geometry_msgs/msg/Twist` feedforward velocity)
- **State Machine:** `WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE -> LAND`

## Trajectory Logic (4 Drones)

Each drone `i` in `{0, 1, 2, 3}` is spaced 90 degrees (`pi / 2` rad) apart around the formation center `(x_c, y_c)`:

- **Angle:** `theta_i(t) = omega_rot * t + i * (pi / 2)`
- **Position:**
  - `x_i(t) = x_c + R * cos(theta_i(t))`
  - `y_i(t) = y_c + R * sin(theta_i(t))`
  - `z_i(t) = z_0 + A * sin(omega_z * t - i * (pi / 2))`
- **Feedforward Velocity:**
  - `vx_i(t) = -R * omega_rot * sin(theta_i(t))`
  - `vy_i(t) =  R * omega_rot * cos(theta_i(t))`
  - `vz_i(t) =  A * omega_z * cos(omega_z * t - i * (pi / 2))`

## Default Parameters

- `radius`: `0.80` m (fits within the 10 ft overhead camera FOV)
- `z_base`: `1.30` m (center hover altitude)
- `amplitude`: `0.30` m (vertical wave range from `1.00` m to `1.60` m)
- `t_rot`: `12.0` s (full circle rotation period)
- `t_wave`: `6.0` s (vertical sine wave period)
- `rate_hz`: `50.0` Hz (control publishing rate)
- `d_safe`: `0.40` m (minimum safe distance between drones)

## Files

- `circular_structure_generator.py`: Main ROS 2 node running the state machine, trajectory generator, and safety checks.
- `preflight_circular_wave_validator.py`: Offline NumPy/Matplotlib script to check velocity limits, verify inter-drone separation, and save 3D trajectory plots.
- `aruco_odometry_bridge.py`: Mock odometry publisher to test the state machine without Gazebo.

## How to Run

### 1. Run Offline Pre-Flight Validation
```bash
python3 src/drone_sim/circular_motion/preflight_circular_wave_validator.py
```

### 2. Run with Gazebo Simulation
Terminal 1 (Launch Simulation):
```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py
```

Terminal 2 (Run Circular Wave Node):
```bash
source /opt/ros/jazzy/setup.bash
python3 src/drone_sim/circular_motion/circular_structure_generator.py
```

### 3. Run Standalone (Without Gazebo)
Terminal 1 (Start Mock Odometry):
```bash
source /opt/ros/jazzy/setup.bash
python3 src/drone_sim/circular_motion/aruco_odometry_bridge.py
```

Terminal 2 (Start Circular Wave Node):
```bash
source /opt/ros/jazzy/setup.bash
python3 src/drone_sim/circular_motion/circular_structure_generator.py
```

Terminal 3 (Check Output Topics):
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /X3_1/target_pose
```

### 4. Run with Custom Parameters
```bash
python3 src/drone