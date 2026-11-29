# Unified Self-Healing Line & Circular Wave Simulation (`circular_wave_sim`)

ROS 2 `ament_cmake` package providing the **Unified Fault-Tolerant Self-Healing Swarm Trajectory Engine** (`4 -> 3 -> 2 -> 1`, scalable to any initial $N \ge 2$) across **Task 1: Collinear Line Wave** and **Task 2: Circular Rotating Wave**, Gazebo Harmonic multi-quadrotor simulation, single/dual-camera `10 ft` overhead ArUco localization, cascaded MagisV2 hardware RC & PX4 attitude bridges, and live Ground Control Station launch files.

For full mathematical derivations, spline proofs, and state-machine invariants, see [`circular_motion/OVERVIEW_FOR_REVIEW.md`](circular_motion/OVERVIEW_FOR_REVIEW.md) and [`circular_motion/README.md`](circular_motion/README.md).

---

## Included Launch Files, Nodes & Preserved Baselines

| Path | Executable / Launch Target | Responsibility |
|---|---|---|
| `launch/unified_swarm_live.launch.py` | `ros2 launch circular_wave_sim unified_swarm_live.launch.py` | **Canonical Live Launcher:** Starts Gazebo Harmonic (`swarm_four.sdf`), `ros_gz_bridge`, `x3_swarm_gazebo_controller`, `pluto_cascaded_rc_controller`, `px4_rpyt_bridge`, `unified_healing_swarm` (`task:=line_wave \| circular_wave`), and `ground_control` (`:8765` WS + `:8080` MJPEG). |
| `launch/line_wave_live.launch.py` | `ros2 launch circular_wave_sim line_wave_live.launch.py` | Convenience live launcher defaulting to **Task 1 (`task:=line_wave`)**. |
| `launch/circular_wave_live.launch.py` | `ros2 launch circular_wave_sim circular_wave_live.launch.py` | Convenience live launcher defaulting to **Task 2 (`task:=circular_wave`)**. |
| `launch/x3_sim.launch.py` | `ros2 launch circular_wave_sim x3_sim.launch.py` | Launches Gazebo Harmonic world, ROS-Gazebo bridges, ArUco vision/HUD, and hardware RC/PX4 bridges standalone. |
| `circular_motion/unified_healing_swarm.py` | `ros2 run circular_wave_sim unified_healing_swarm` | 50 Hz unified self-healing trajectory planner (`task:=line_wave \| circular_wave`), `3s+3s` fault isolation, non-crossing contraction (`L=(N-1)d` & `R(N)`), zero-bounce `/swarm/land`, and latched `/swarm/emergency_stop`. |
| `circular_motion/line_wave_generator.py` | `ros2 run circular_wave_sim line_wave_generator` | Backward-compatible Task 1 entry point delegating to `UnifiedHealingSwarmNode` (`default_task='line_wave'`). |
| `circular_motion/circular_structure_generator.py` | `ros2 run circular_wave_sim circular_wave_generator` | Backward-compatible Task 2 entry point delegating to `UnifiedHealingSwarmNode` (`default_task='circular_wave'`). |
| `scripts/x3_swarm_gazebo_controller.py` | `ros2 run circular_wave_sim x3_swarm_gazebo_controller` | Canonical 50 Hz Gazebo 3D PID + feedforward + active-only APF controller with `/X3_i/enable = False` kill, latched fleet E-Stop, and zero-bounce `LANDED` touchdown latch. |
| `circular_motion/pluto_cascaded_rc_controller.py` | `ros2 run circular_wave_sim pluto_cascaded_rc_controller` | 50 Hz cascaded thrust-vectoring MagisV2 RC hardware controller (strictly disarms to `1500/1500/1000/1500` + `AUX4=disarm` on E-Stop/eviction; zero negative dive commands). |
| `circular_motion/aruco_odometry_bridge.py` | `ros2 run circular_wave_sim aruco_odometry_bridge` | `10 ft` (`80°` HFOV) overhead ArUco PnP localizer (`use_gazebo_vision:=true`) and 50 Hz closed-loop mock responder (`use_mock:=true`) with `/swarm/mock_fault`. |
| `circular_motion/preflight_circular_wave_validator.py` | `ros2 run circular_wave_sim preflight_validator` | Offline validator verifying BOTH Line Wave (`3d -> 2d -> 1d`) and Circular Wave (`0.80 -> 0.65 -> 0.50 m`) across `N=4, 3, 2` + Safe Land + 10 ft camera FOV. |
| `circular_motion/*_baseline.py` | `circular_wave_generator_baseline`, `circular_self_healing_baseline`, `line_wave_generator_baseline`, `virtual_structure_generator_baseline` | Verbatim preserved baseline scripts from prior circular and line-wave milestones. |

---

## Verified Build, Test & Run Commands

```bash
# 1. Build & run unit + offline pre-flight checks from workspace root
source /opt/ros/jazzy/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select custom_msgs circular_wave_sim ground_control
source install/setup.bash

python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim preflight_validator --task both

# 2A. Launch Gazebo + Self-Healing Line Wave + Ground Control Bridges
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim line_wave_live.launch.py headless:=false

# 2B. Launch Gazebo + Self-Healing Circular Wave + Ground Control Bridges
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false

# 3. Launch Offline Web Portal in a second terminal (http://127.0.0.1:5173/)
cd src/ground_control/web_portal && npm install && npm run dev
```
