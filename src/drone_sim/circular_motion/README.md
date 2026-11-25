# Multi-Drone Circular Rotating Wave Module (`circular_motion`)

ROS 2 Jazzy trajectory generator, dual-camera overhead ArUco localization + live HUD bridge, and offline pre-flight validator for a scalable multi-quadrotor **Circular Rotating Wave** formation (`X3_1` to `X3_N`, default `N = 4`).

---

## Key Features

1. **Decoupled Orbital + Vertical Wave Kinematics (`50 Hz`):**
   - Planar orbital rotation (`theta_k(t) = phi_orb(t) + k * (2*pi/N)`) decoupled from vertical travelling sine wave oscillation (`z_k(t) = z_base + alpha(t) * A * sin(phi_wave(t) - k * (2*pi/N))`), with exact analytical feedforward velocities on `/<ns>/cmd_vel` and EKF-ready time-stamped world poses on `/<ns>/target_pose`.
   - Incremental phase integration (`phi += omega_eff * dt`) prevents discontinuous jumps after any safety hold.
2. **5-Stage Minimum-Jerk Finite State Machine:**
   - `WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE -> LAND` (`-> COMPLETED`).
   - Uses 5th-order minimum-jerk splines (`10*tau^3 - 15*tau^4 + 6*tau^5`) for smooth transitions and symmetric quintic wave ramp-in and ramp-out envelopes.
3. **Non-Crossing Optimal Circular Slot Assignment:**
   - Sorts vehicles counterclockwise around the locked ground centroid `(x_c, y_c)` and selects the cyclic slot shift minimizing total squared chord travel to perimeter targets, preventing trajectory crossings from arbitrary or randomized spawns.
4. **Dual-Mode Localization & Interactive Live HUD (`aruco_odometry_bridge.py`):**
   - **Standalone Mock Mode:** Publishes `/<ns>/odometry` and `/<ns>/pose` at `30 Hz` with active timestamps, realistic diagonal 6x6 covariances, and first-order target responder physics for offline testing without Gazebo.
   - **Gazebo Overhead Vision + HUD Mode:** Fuses dual 10 ft (`3.048 m`) overhead camera detections using `SOLVEPNP_IPPE_SQUARE` (compatible with OpenCV 4.6 and 4.7+) onto `/<ns>/vision/odom` and displays a live OpenCV HUD with `[RESTART (R)]`, `[RANDOMIZE (N)]`, and `[LAND (L)]` controls.
5. **Continuous Safety & Auto-Reset Recovery:**
   - `250 ms` per-drone odometry watchdog, `0.40 m` 3D Euclidean collision freeze, `10 ft` ceiling camera frustum check, `/swarm/reset` & `/swarm/land` topics, and automatic Gazebo `|<<` clock-rollback recovery.

---

## Module Files

- `circular_structure_generator.py`: Main 50 Hz ROS 2 trajectory generator and safety state machine (registered executable: `circular_wave_generator`).
- `aruco_odometry_bridge.py`: Mock odometry responder, dual-camera 6-DoF ArUco localizer, and interactive OpenCV HUD (registered executable: `aruco_odometry_bridge`).
- `preflight_circular_wave_validator.py`: Offline NumPy/Matplotlib script verifying 3D separation (`>= 0.40 m`), velocity (`<= 1.50 m/s`), acceleration (`<= 2.00 m/s^2`), and arena frustum bounds; outputs `circular_wave_validation.png` (registered executable: `preflight_circular_wave_validator`).
- `OVERVIEW_FOR_REVIEW.md`: Detailed architectural, mathematical, and control-law documentation.

---

## Process to Build & Run

Every snippet automatically resolves the `DronaAv` workspace directory from any terminal.

### 1. Build the Package

```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drone_sim
source install/setup.bash
```

### 2. Run Offline Pre-Flight Validation

```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim preflight_circular_wave_validator
```

### 3. Run 4-Drone Gazebo Simulation + Live HUD

**Terminal 1 — Launch Gazebo Harmonic (4 Drones + Bridge + Controller + Live HUD):**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch drone_sim x3_sim.launch.py
```

**Terminal 2 — Run Circular Wave Trajectory Generator:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator
```

*(Optional Vision-Feedback Mode)* Add `localization:=vision` in Terminal 1 and `--ros-args -p localization_source:=vision` in Terminal 2 to close the loop purely on overhead ArUco vision.

### 4. Run Standalone Offline Test (Without Gazebo)

**Terminal 1 — Start Mock Odometry Bridge:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim aruco_odometry_bridge
```

**Terminal 2 — Start Circular Wave Generator:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run drone_sim circular_wave_generator
```

**Terminal 3 — Verify 50 Hz Setpoints:**
```bash
cd "$(git rev-parse --show-toplevel 2>/dev/null || find "$HOME" -maxdepth 4 -type d -name DronaAv -print -quit)"
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 topic hz /X3_1/target_pose
ros2 topic echo /X3_1/cmd_vel --once
```
