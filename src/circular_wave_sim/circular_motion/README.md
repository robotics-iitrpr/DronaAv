# Fault-Tolerant, Self-Healing Circular Rotating Wave Module (`circular_motion`)

Modular ROS 2 Jazzy / Humble (Python 3.10-compatible) trajectory planning, fault monitoring, single/dual-camera overhead ArUco localization, cascaded 3D thrust-vectoring MagisV2 RC control, PX4 NED/FRD attitude bridging, and offline pre-flight verification for a resilient multi-quadrotor **Circular Rotating Wave** formation (`4 -> 3 -> 2 -> 1`, generalizable to any initial `N >= 2`).

---

## Prerequisites & Installation (`requirements.txt`)

```bash
# Install ROS 2 / Gazebo system packages and Python requirements from workspace root:
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```

---

## Module Architecture & Files

- **`ring_geometry.py`** *(Pure Python, zero `rclpy` imports)*:
  - Dynamic collision-safe radius schedule (`N=4 -> 0.80 m`, `N=3 -> 0.65 m`, `N=2 -> 0.50 m`, `N=1 -> 0.00 m`, `N>=5 -> max(0.80, ...)`), 10 ft (`3.05 m`) camera frustum clearance, `wrap_angle_pi` branch-cut protection, circular-mean minimum-displacement CCW slot solver (`solve_minimum_displacement_slots`), quintic & C1 Hermite splines (`LevelZSpline`, `PolarReconfigSpline`), and exact analytical polar + product-rule wave feedforward velocities.
- **`fault_monitor.py`** *(Pure Python, zero `rclpy` imports)*:
  - 50 Hz `SwarmFaultMonitor` tracking `ACTIVE`, `SUSPECT`, and `EVICTED` drones across 4 triggers (`odom_timeout > 0.25 s`, `tracking_error > 0.40 m`, ArUco-spike-protected `grounded_floor` persistence `0.30 s`, and explicit `KILL_DRONE` / disarm), `0.50 s` recovery hysteresis (`< 0.25 m` error), `1.50 s` correlated multi-drone drop failsafe guard, and `< 0.45 m` rear-end proximity guard.
- **`circular_structure_generator.py`** (`ros2 run circular_wave_sim circular_wave_generator`):
  - 50 Hz deterministic self-healing FSM (`WAITING_ODOM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE -> FAULT_FLY_GRACE -> FAULT_HOVER_WAIT -> KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY -> CIRCULAR_WAVE / DEGRADED_HOVER / GLOBAL_FAILSAFE`) plus Task 1 collinear `LINE_WAVE` compatibility and lean JSON `/swarm/command` & `/swarm/state` contract.
- **`circular_structure_generator_baseline.py`** (`ros2 run circular_wave_sim circular_wave_generator_baseline`):
  - Preserved verbatim backup of the pre-self-healing baseline generator.
- **`aruco_odometry_bridge.py`** (`ros2 run circular_wave_sim aruco_odometry_bridge`):
  - Overhead `solvePnPGeneric` + LM ArUco localizer, standalone closed-loop mock responder, and `/swarm/mock_fault` (`drop_odom`, `freeze_pose`, `recover`) fault-injection harness.
- **`preflight_circular_wave_validator.py`** (`ros2 run circular_wave_sim preflight_circular_wave_validator`):
  - Validates `N = 4` (`0.80 m`), `N = 3` (`0.65 m`), and `N = 2` (`0.50 m`) rings, polar shrink transitions (`4 -> 3 -> 2`), dynamic limits, and 10 ft ceiling camera FOV clearance.
- **`test_self_healing_circular_swarm.py`**:
  - Offline unit test suite verifying every mathematical, spline, hysteresis, and safety invariant.
- **`OVERVIEW_FOR_REVIEW.md`**:
  - In-depth mathematical derivations, timing proofs, Gazebo physics audit, and architecture reference.

---

## Build, Test & Run Commands

```bash
# 1. Run pure-Python unit tests & multi-ring pre-flight validator:
pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
python3 src/circular_wave_sim/circular_motion/preflight_circular_wave_validator.py

# 2. Build ROS 2 packages:
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
colcon build --symlink-install --packages-select custom_msgs circular_wave_sim ground_control
source install/setup.bash

# 3. Launch full Gazebo + Self-Healing Circular Swarm + Ground Control bridges:
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false

# 4. Or run standalone headless Mock Mode + fault injection without Gazebo:
ros2 run circular_wave_sim aruco_odometry_bridge --ros-args -p use_mock:=true -p simulate_motion:=true
ros2 run circular_wave_sim circular_wave_generator
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"freeze_pose\"}"}'
```
