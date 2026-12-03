# Unified Self-Healing Line & Circular Wave Simulation (`circular_wave_sim`)

ROS 2 `ament_cmake` package (compatible with **ROS 2 Humble / Python 3.10 Airlink** and **ROS 2 Jazzy**) providing the **Unified Fault-Tolerant Self-Healing Swarm Trajectory Engine** (`4 -> 3 -> 2 -> 1`, scalable to $N = 1\text{--}10$) across **Task 1: Collinear Line Wave** and **Task 2: Circular Rotating Wave**, Gazebo Harmonic multi-quadrotor simulation, `10 ft` overhead ArUco localization & optical diagnostics, cascaded MagisV2 RC & PX4 bridges, and 2D rectangular frustum CLI validation.

For full mathematical derivations and system specifications, see [`../../docs/TECHNICAL_DOCUMENTATION.md`](../../docs/TECHNICAL_DOCUMENTATION.md) and [`circular_motion/OVERVIEW_FOR_REVIEW.md`](circular_motion/OVERVIEW_FOR_REVIEW.md).

---

## Included Launch Files, Executables & Preserved Baselines

| Path | Executable / Launch Target | Responsibility |
|---|---|---|
| `launch/unified_swarm_live.launch.py` | `ros2 launch circular_wave_sim unified_swarm_live.launch.py` | Launches Gazebo (`swarm_four.sdf`), `ros_gz_bridge`, `x3_swarm_gazebo_controller`, `unified_healing_swarm`, and `ground_control` (`websocket_server`, `video_server`, `preflight_validator`). |
| `launch/line_wave_live.launch.py` | `ros2 launch circular_wave_sim line_wave_live.launch.py` | Convenience live launcher defaulting to **Task 1 (`task:=line_wave`)**. |
| `launch/circular_wave_live.launch.py` | `ros2 launch circular_wave_sim circular_wave_live.launch.py` | Convenience live launcher defaulting to **Task 2 (`task:=circular_wave`)**. |
| `launch/x3_sim.launch.py` | `ros2 launch circular_wave_sim x3_sim.launch.py` | Standalone Gazebo Harmonic multi-drone arena, bridges, and optional HUD. |
| `circular_motion/unified_healing_swarm.py` | `ros2 run circular_wave_sim unified_healing_swarm` | 50 Hz self-healing planner (`task:=line_wave \| circular_wave`), `3s+3s` fault isolation, non-crossing contraction, zero-bounce `/swarm/land`, and latched `/swarm/emergency_stop`. |
| `circular_motion/aruco_odometry_bridge.py` | `ros2 run circular_wave_sim aruco_odometry_bridge` | Single/dual-camera `10 ft` ArUco PnP localizer + 50 Hz mock responder, publishing `/{ns}/odometry`, `/{ns}/vision/odom`, `/d{id}_odom`, `/aruco/diagnostics`, and `/aruco/origin_locked`. |
| `circular_motion/preflight_circular_wave_validator.py` | `ros2 run circular_wave_sim preflight_validator` | CLI validator auditing Line & Circular waves (`N=4, 3, 2`), 2D rectangular `HFOV+VFOV` crest frustum (`--aspect-ratio`), centripetal bank angle, geofence, and Safe Land. |
| `scripts/x3_swarm_gazebo_controller.py` | `ros2 run circular_wave_sim x3_swarm_gazebo_controller` | 50 Hz Gazebo 3D PID + FF + active-only APF controller with `/enable` kill and touchdown latch. |
| `circular_motion/pluto_cascaded_rc_controller.py` | `ros2 run circular_wave_sim pluto_cascaded_rc_controller` | 50 Hz cascaded MagisV2 RC controller (immediate neutral/1000-us disarm on E-Stop/eviction). |
| `circular_motion/*_baseline.py` | `circular_wave_generator_baseline`, `line_wave_generator_baseline`, etc. | Untouched foundational milestone scripts preserved for regression comparison. |

---

## Verified Build, Test & Run Commands

```bash
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select custom_msgs circular_wave_sim ground_control
source install/setup.bash

# Unit tests + CLI 2D frustum & self-healing validator
PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim preflight_validator --task both

# Launch Gazebo + Self-Healing Circular or Line Wave + GCS + Pre-Flight Validator
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false
PYTHONNOUSERSITE=1 ros2 launch circular_wave_sim line_wave_live.launch.py headless:=false
```

---

## Edge-Case Hardening & Headless Verification Updates (`HEAD`)

- **New Launch & Safety Parameters (`circular_wave_live.launch.py`, `line_wave_live.launch.py`):**
  - `wait_for_start_cmd:=true` (default `READY_TO_START` idle gate until `/swarm/command` `START_SWARM`)
  - `floor_z_threshold:=0.12` (sim default with `0.08 m/s`, `0.25 s`; hardware defaults to `0.15 m / 0.10 m/s / 0.30 s` when `-1.0`)
  - `d_safe_xy:=0.40` (`2D XY` separation guard for Circular Wave with `0.35 m` clamp and `3-tick / 60 ms` debounce; Line Wave uses `3D` Euclidean)
  - `port:=8765`, `video_port:=8080`
- **Extended Planner Commands & States (`18`-State `unified_healing_swarm`):**
  - `SET_SPEED` (`[0.25, 1.50]` multiplier, `0.60 s` ramp)
  - `SINGLE_LAND_HOLD` (per-drone `LAND_DRONE` pause + `N -> N-1` contraction)
  - 3-branch `KILL_AND_CLEAR` (`Auto-Continue`, `GLOBAL_FAILSAFE`, and `OBSTACLE_HOLD` with `CONFIRM_FLOOR_CLEAR`)
- **Additional Automated Verification (`test_headless_ros2_e2e.py`):**
  ```bash
  PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
  PYTHONNOUSERSITE=1 python3 -m pytest src/circular_wave_sim/circular_motion/test_headless_ros2_e2e.py -v
  ```
