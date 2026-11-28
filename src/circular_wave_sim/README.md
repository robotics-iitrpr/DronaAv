# Resilient Circular Wave Gazebo Simulation & Live GCS Integration (`circular_wave_sim`)

Standalone ROS 2 `ament_cmake` package providing the **fault-tolerant, self-healing Circular Rotating Wave** (`4 -> 3 -> 2 -> 1`, generalizable to any initial $N \ge 2$) trajectory stack, Gazebo Harmonic multi-quadrotor simulation, single/dual-camera overhead ArUco localization, cascaded hardware RC/PX4 bridges, and unified Ground Control launcher.

For deep mathematical derivations, state-machine proofs, and wire schemas, see [`circular_motion/OVERVIEW_FOR_REVIEW.md`](circular_motion/OVERVIEW_FOR_REVIEW.md).

---

## Prerequisites & Installation (`apt` + `requirements.txt`)

```bash
# 1. System & ROS 2 Gazebo packages:
sudo apt update
sudo apt install -y \
  python3-pip python3-venv python3-colcon-common-extensions \
  ros-${ROS_DISTRO:-jazzy}-ros-gz ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge ros-${ROS_DISTRO:-jazzy}-cv-bridge

# 2. Python dependencies via root requirements.txt (NumPy <2.0, Matplotlib, OpenCV-ArUco, WebSockets, Pytest):
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```

---

## Included Components

| Path | Executable / Module | Description |
|---|---|---|
| `launch/circular_wave_live.launch.py` | `ros2 launch circular_wave_sim circular_wave_live.launch.py` | **Unified Live Launcher:** Starts Gazebo Harmonic (`swarm_four.sdf`), `ros_gz_bridge`, `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, `px4_rpyt_bridge`, `circular_wave_generator`, and `ground_control` (`websocket_server` `:8765` + `video_server` `:8080`). |
| `launch/x3_sim.launch.py` | `ros2 launch circular_wave_sim x3_sim.launch.py` | Launches Gazebo Harmonic world, ROS-Gazebo bridges, optional ArUco HUD, and hardware attitude/RC bridges standalone. |
| `circular_motion/ring_geometry.py` | Pure-Python module | Dynamic ring scaling (`0.80 -> 0.65 -> 0.50 -> 0.00 m`), `wrap_angle_pi`, circular-mean CCW slot solver, quintic & C1 Hermite splines, and exact polar/wave feedforward kinematics (`0` `rclpy` imports). |
| `circular_motion/fault_monitor.py` | Pure-Python module | 50 Hz `SwarmFaultMonitor` (`0.25 s` odom watchdog, `0.40 m` drift trigger, `0.30 s` floor-drop persistence filter, `0.50 s` recovery hysteresis, `0.45 m` rear-end guard, and `1.50 s` correlated-drop failsafe). |
| `circular_motion/circular_structure_generator.py` | `ros2 run circular_wave_sim circular_wave_generator` | 50 Hz self-healing FSM (`3s` fly-grace + `3s` hover-wait -> `KILL_AND_CLEAR` -> `LEVEL_Z` -> `RECONFIG_XY` -> `CIRCULAR_WAVE` / `DEGRADED_HOVER` / `GLOBAL_FAILSAFE`) + `/swarm/command` & `/swarm/state` JSON contract + Task 1 `LINE_WAVE` support. |
| `circular_motion/circular_structure_generator_baseline.py` | `ros2 run circular_wave_sim circular_wave_generator_baseline` | Verbatim preserved baseline backup. |
| `scripts/x3_swarm_gazebo_controller.py` | `ros2 run circular_wave_sim x3_swarm_gazebo_controller.py` | 50 Hz 3D PID + feedforward + active-only APF controller with true Gazebo eviction/kill (`/X3_i/enable = False` rotor cut, or `-1.5 m/s` rapid descent if unbridged). |
| `circular_motion/aruco_odometry_bridge.py` | `ros2 run circular_wave_sim aruco_odometry_bridge` | Centered `10 ft` (`80°` HFOV) camera ArUco localizer (`use_gazebo_vision:=true`) and standalone closed-loop mock responder with `/swarm/mock_fault` (`drop_odom`, `freeze_pose`, `recover`). |
| `circular_motion/preflight_circular_wave_validator.py` | `ros2 run circular_wave_sim preflight_circular_wave_validator` | Validates `N = 4, 3, 2` self-healing rings, polar shrink transitions, and 10 ft camera FOV clearance. |
| `circular_motion/test_self_healing_circular_swarm.py` | `pytest ... -v` | 8-part offline unit test suite verifying every mathematical and fault invariant. |

---

## Build, Verify & Run

```bash
# 1. Build & run automated checks from workspace root
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash

pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
ros2 run circular_wave_sim preflight_circular_wave_validator

# 2. Launch Gazebo + Self-Healing Circular Swarm + Ground Control Bridges
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false

# 3. Launch Web Portal in a second terminal (opens http://127.0.0.1:5173/)
cd src/ground_control/web_portal && npm install && npm run dev
```
