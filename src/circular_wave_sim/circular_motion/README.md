# Unified Fault-Tolerant Self-Healing Trajectory & Control Module (`circular_motion`)

Modular ROS 2 Jazzy / Humble (strictly Python `3.10`-compatible) trajectory planning, fault monitoring, overhead ArUco localization, cascaded 3D thrust-vectoring MagisV2 RC control, PX4 NED/FRD attitude bridging, and offline pre-flight verification for **BOTH**:
- **Task 1 — Collinear Line Wave (`task:=line_wave`):** Total line length contracts $L(N) = (N - 1)d$ (`2.10 -> 1.40 -> 0.70 -> 0.00 m` at default `d = 0.70 m`) with `<= 0.5d` shift per surviving drone, permanent centroid lock, and `90° -> 120° -> 180°` wave resynchronization.
- **Task 2 — Circular Rotating Wave (`task:=circular_wave`):** Orbit radius contracts $R(N)$ (`0.80 -> 0.65 -> 0.50 -> 0.00 m`) via branch-cut-safe `wrap_angle_pi` circular-mean minimum-displacement CCW polar splines.
- **First-Class Safety Across Both Tasks:** `3.0 s` Fly-Grace (`+ < 0.45 m` proximity early-hold) + `3.0 s` Hover-Wait $\to$ `KILL_AND_CLEAR`, monotonic velocity-limited **Zero-Bounce Safe Land (`/swarm/land`, `<= 0.32 m/s`)**, and instant latched **Remote E-Stop (`/swarm/emergency_stop`)**.

---

## Module Files

- **`ring_geometry.py`** *(Pure Python, zero `rclpy` imports)*:
  - Line Wave contraction & non-crossing 2D assignment (`compute_line_spacing`, `compute_target_line_length`, `check_line_camera_fov`, `solve_initial_line_assignment`, `solve_line_contraction_slots`, `LineReconfigSpline`).
  - Circular Wave contraction & polar splines (`compute_target_radius`, `wrap_angle_pi`, `solve_minimum_displacement_slots`, `PolarReconfigSpline`, `eval_polar_pose_vel`).
  - Shared splines, product-rule wave envelopes, and zero-bounce landing (`quintic_profile`, `hermite_eval`, `LevelZSpline`, `eval_wave_z_vz`, `compute_safe_land_duration`, `eval_safe_land_z_vz`).
- **`fault_monitor.py`** *(Pure Python, zero `rclpy` imports)*:
  - 50 Hz `SwarmFaultMonitor` (`0.25 s` odom watchdog, `0.40 m` tracking trigger, `0.30 s` ArUco Z-spike persistence filter, `0.50 s` recovery hysteresis, `< 0.45 m` proximity early-hold guard, and `1.50 s` rolling correlated-drop `GLOBAL_FAILSAFE`).
- **`unified_healing_swarm.py`** (`unified_healing_swarm`, `line_wave_generator`, `circular_wave_generator`):
  - Canonical 50 Hz ROS 2 lifecycle node emitting `ALIGN_LINE` / `LINE_WAVE` or `ALIGN_CIRCLE` / `CIRCULAR_WAVE`, `/swarm/state` (`10 Hz` + immediate on transitions/ACKs/E-Stop), `/swarm/command`, `/swarm/land`, and `/swarm/emergency_stop`.
- **`aruco_odometry_bridge.py`**, **`pluto_cascaded_rc_controller.py`**, **`px4_rpyt_bridge.py`**, **`preflight_circular_wave_validator.py`**, and **`test_self_healing_circular_swarm.py`**.
- **Preserved Baselines:** `circular_structure_generator_baseline.py`, `circular_self_healing_baseline.py`, `line_wave_generator_baseline.py`, and `virtual_structure_generator_baseline.py`.

---

## Quick Verification & Standalone Mock Execution

```bash
# 1. Pure-Python unit tests & dual-task pre-flight validation
python3 -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
PYTHONNOUSERSITE=1 python3 src/circular_wave_sim/circular_motion/preflight_circular_wave_validator.py --task both

# 2. Standalone headless ROS 2 Mock Mode (Line Wave or Circular Wave)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim aruco_odometry_bridge --ros-args -p use_mock:=true -p simulate_motion:=true
PYTHONNOUSERSITE=1 ros2 run circular_wave_sim unified_healing_swarm --ros-args -p task:=line_wave

# 3. Trigger fault, Safe Land, or Remote E-Stop in a third terminal
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"freeze_pose\"}"}'
ros2 topic pub --once /swarm/land std_msgs/msg/Empty '{}'
ros2 topic pub --once /swarm/emergency_stop std_msgs/msg/Empty '{}'
```

---

## Edge-Case Hardening & Verification Updates (`unified_healing_swarm`)

- **`18`-State Unified FSM (`unified_healing_swarm.py` @ `50 Hz`):** Adds `READY_TO_START` (`wait_for_start_cmd=true`), `SET_SPEED` (`[0.25, 1.50]` smooth `0.60 s` ramp), `SINGLE_LAND_HOLD` (`LAND_DRONE` per-vehicle safe descent), and 3-branch `KILL_AND_CLEAR` (`OBSTACLE_HOLD` requiring `CONFIRM_FLOOR_CLEAR` or `LAND_ALL`).
- **Tuned Safety Thresholds:** mode-auto `floor_z_threshold / floor_vz_threshold / floor_confirm_sec = 0.12 m / 0.08 m/s / 0.25 s` (sim) | `0.15 m / 0.10 m/s / 0.30 s` (hw); Circular Wave uses `2D XY` separation (`d_safe_xy = 0.40 m`, clamp `0.35 m`, 3-tick / `60 ms` debounce) excluding `confirmed_grounded_drones`, while Line Wave uses `3D` Euclidean.
- **Full Verification:** `test_self_healing_circular_swarm.py` (`19` unit tests) + `test_headless_ros2_e2e.py` (`2` multi-node DDS E2E suites covering Circular Scenarios 1–5 and Line Scenario 6).
