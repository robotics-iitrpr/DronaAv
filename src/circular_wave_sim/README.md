# Circular Wave Gazebo Simulation & Live GCS Integration (`circular_wave_sim`)

Standalone ROS 2 `ament_cmake` package isolated in `src/circular_wave_sim/` so the 4-drone (scalable $N$-drone) **Circular Rotating Wave** simulation, trajectory generator, and unified Ground Control launcher coexist cleanly alongside `src/ground_control/` without package or path collisions across repository branches.

---

## Included Components

| Path | Executable / Launch | Description |
|---|---|---|
| `launch/circular_wave_live.launch.py` | `ros2 launch circular_wave_sim circular_wave_live.launch.py` | **Unified Live Launcher:** Starts Gazebo Harmonic (`swarm_four.sdf`), `ros_gz_bridge`, `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, `px4_rpyt_bridge`, `circular_wave_generator`, and `ground_control` (`websocket_server` on `:8765` + `video_server` on `:8080`) in one ROS 2 DDS graph. |
| `launch/x3_sim.launch.py` | `ros2 launch circular_wave_sim x3_sim.launch.py` | Launches Gazebo world, ROS-Gazebo bridges, and offboard attitude/RC bridges standalone. |
| `circular_motion/circular_structure_generator.py` | `ros2 run circular_wave_sim circular_wave_generator` | `50 Hz` 5-stage FSM (`WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE -> LAND -> COMPLETED`), non-crossing minimum-chord slot assignment, `250 ms` watchdog, and `0.40 m` 3D collision guard. |
| `circular_motion/pluto_cascaded_rc_controller.py` | `ros2 run circular_wave_sim pluto_cascaded_rc_controller` | `50 Hz` cascaded Position PI + Velocity PID + nonlinear 3D thrust-vectoring controller publishing `1000–2000 us` RC PWM on `/X3_i/magis_rc`. |
| `circular_motion/aruco_odometry_bridge.py` | `ros2 run circular_wave_sim aruco_odometry_bridge` | Dual `10 ft` overhead camera `solvePnPGeneric` ArUco localizer (`/X3_i/vision/odom`) and optional interactive OpenCV HUD. |
| `circular_motion/preflight_circular_wave_validator.py` | `ros2 run circular_wave_sim preflight_circular_wave_validator` | Offline kinematic, separation, and frustum verifier generating `circular_wave_validation.png`. |

---

## Published & Subscribed ROS 2 Topics (Live Mode Contract)

- **Published Live to GCS:**
  - `/X3_1/odometry .. /X3_N/odometry` (`nav_msgs/msg/Odometry`) — Live 3D pose & twist from Gazebo.
  - `/X3_1/target_pose .. /X3_N/target_pose` (`geometry_msgs/msg/PoseStamped`) — Live circular-wave target poses plotted as dashed-circle `+` crosshair reticles.
  - `/X3_1/cmd_vel .. /X3_N/cmd_vel` (`geometry_msgs/msg/Twist`) — Velocity setpoints.
  - `/X3_1/magis_rc .. /X3_N/magis_rc` (`std_msgs/msg/Int32MultiArray`) — Cascaded MagisV2 RC PWM channels.
  - `/swarm/state` (`std_msgs/msg/String`) — Live FSM stage (`WAITING_ODOM`, `TAKEOFF`, `ALIGN_CIRCLE`, `CIRCULAR_WAVE`, `LAND`, `COMPLETED`).
  - `/overhead_camera/image`, `/overhead_camera_2/image` (`sensor_msgs/msg/Image`) — Overhead `10 ft` Gazebo camera streams (`24–30 FPS` via `video_server`).
- **Command Inputs from GCS:**
  - `/swarm/reset` (`std_msgs/msg/Empty`) — Triggered by **Start Wave** in the Web Portal (`sim_circular_x3` profile).
  - `/swarm/land` (`std_msgs/msg/Empty`) — Triggered by **Land** in the Web Portal.
- **Unpublished in Gazebo Simulation (Displayed Strictly as `N/A` in GCS `LIVE WS` Mode):**
  - Per-drone battery voltage (`Battery: N/A`), ArUco floor origin lock (`Origin ID 100: N/A`), wave cycle counter (`Cycle N/A`), and evaluation window fit (`Win N/A`).

---

## Quick Run With Live Web Portal

```bash
# Terminal 1 — Build & launch full Circular Wave + Ground Control ROS 2 stack
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true

# Terminal 2 — Start Web Portal (opens http://127.0.0.1:5173/ in LIVE WS mode)
cd src/ground_control/web_portal
npm install
npm run dev
```
