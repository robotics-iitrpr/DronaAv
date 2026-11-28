# Multi-Drone Resilient Swarm ROS 2 Control & Ground Control Station

End-to-end ROS 2 Jazzy / Humble workspace for **fault-tolerant, self-healing multi-drone swarm formations** (`4 -> 3 -> 2 -> 1`, generalizable to $N \ge 2$), cascaded offboard attitude/thrust control on MagisV2 nano-quadrotors and PX4 bridges, Gazebo Harmonic multi-UAV physics simulation, and an offline-first **Two-Lane Localhost Ground Control Station (GCS)** with 3D/2D real-time telemetry visualization and overhead ArUco MJPEG video streaming.

---

## System Overview

The repository integrates five cooperative subsystems:

1. **Resilient Self-Healing Circular & Line Wave Simulation (`src/circular_wave_sim`)** — Self-contained ROS 2 `ament_cmake` package providing:
   - Pure-Python geometry & kinematics (`ring_geometry.py`) and 50 Hz fault monitoring (`fault_monitor.py`) with zero `rclpy` dependencies.
   - Sequential **`3s` Fly-Grace + `3s` Hover-Wait -> Evict & Floor-Clear -> Level-Z -> Polar Reconfig-XY (`0.80 m -> 0.65 m -> 0.50 m -> 0.00 m`) -> Re-Synchronized Wave** self-healing FSM (`circular_structure_generator.py`), alongside a preserved verbatim baseline (`circular_structure_generator_baseline.py`) and live Task 1 `line_wave` support.
   - True Gazebo rotor-cutoff / rapid-drop isolation (`x3_swarm_gazebo_controller.py`), overhead `10 ft` (`3.048 m`, `80°` HFOV) ArUco localizer + `/swarm/mock_fault` offline fault harness (`aruco_odometry_bridge.py`), cascaded 3D thrust-vectoring `pluto_cascaded_rc_controller.py`, PX4 NED/FRD `px4_rpyt_bridge.py`, and multi-ring pre-flight validator (`preflight_circular_wave_validator.py`).
2. **Ground Control Station (`src/ground_control`)** — Two-lane localhost ROS 2 bridge (`websocket_server` on `127.0.0.1:8765` draining up to `512` ROS callbacks/tick for JSON telemetry & allowlisted `/swarm/command` / service dispatch + `video_server` on `127.0.0.1:8080` for lazy-subscribed `24–30 FPS` MJPEG camera streaming) paired with a 100% offline-bundled **Vite + React 18 + TypeScript + Three.js** web portal (`web_portal/`).
3. **Swarm Formations (Single Active Mode)** — Executes and validates one active formation at a time across $N = 1\text{--}10$ drones:
   - **Task 1 — Line Formation with Wave Effect (`line_wave`):** Collinear alignment along the $X$ or $Y$ axis executing a phase-shifted vertical ($Z$-axis) traveling sine wave.
   - **Task 2 — Resilient Circular Formation with Wave Effect (`circle_wave`):** Equispaced circular orbit ($R = 0.80\text{ m}$ at $N=4$, shrinking non-crossingly to $0.65\text{ m}$ at $N=3$, $0.50\text{ m}$ at $N=2$, and centroid hover at $N=1$) combined with a decoupled vertical traveling sine wave.
4. **Cascaded Offboard Trajectory Controller (`src/pluto_trajectory_controller`)** — Per-drone `50 Hz` outer-loop Position PI + inner-loop Velocity PID + nonlinear 3D thrust-vectoring inversion outputting MagisV2 `1000–2000 us` RC PWM channels.
5. **MagisV2 MSP Hardware Stack (`src/pluto_ros2_package`)** — Custom ROS 2 interfaces (`custom_msgs`), TCP MultiWii Serial Protocol (MSP) socket bridge (`plutodrone`), and telemetry/override servers (`plutoserver`).

---

## Documentation Index

- **[Swarm GCS & Self-Healing Architecture — Comprehensive Technical Specification](docs/swarm_gcs_documentation.md)** — End-to-end requirements, two-lane wire protocols, `/swarm/state` & `/swarm/command` JSON schemas, self-healing FSM & kinematics equations, 4-layer frontend architecture, safety interlocks, `20`-column CSV schema, and field runbooks.
- **[Circular Rotating Wave Deep-Dive Engineering & Mathematical Guide](src/circular_wave_sim/circular_motion/OVERVIEW_FOR_REVIEW.md)** — Complete derivations for polar minimum-displacement slot assignment, quintic/Hermite C1 re-seeding, decoupled `alpha/beta/gamma` braking envelopes, `3s + 3s` hysteresis/rear-end/floor-persistence guards, Gazebo rotor-cutoff physics, and hardware RC/PX4 bridges.
- **[Circular Wave Simulation Package Guide](src/circular_wave_sim/README.md)** & **[Circular Motion Module Reference](src/circular_wave_sim/circular_motion/README.md)**
- **[Ground Control Package Quick-Start](src/ground_control/README.md)**
- **[MagisV2 MSP System Architecture](docs/system_architecture.md)**, **[Drone Communication & Control](docs/drone_communication_and_control.md)**, & **[Four-Drone Hardware Configuration](docs/four_drone_configuration.md)**

---

## Complete Setup & Prerequisites (Things to Download Before Running)

### 1. System, ROS 2 & Gazebo Harmonic Packages (`apt`)

Supported platforms:
- **Ubuntu 24.04 LTS** with **ROS 2 Jazzy** (Python `3.12`) + **Gazebo Harmonic** (`gz-sim8`) — *Primary*
- **Ubuntu 22.04 LTS** with **ROS 2 Humble** (Python `3.10`) + **Gazebo Fortress / Harmonic** — *Syntax & typing compatible*

Install required ROS 2, Gazebo bridge, build tools, and Node.js (`>= 18.19`) packages:

```bash
sudo apt update
sudo apt install -y \
  python3-pip \
  python3-venv \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-opencv \
  python3-numpy \
  python3-matplotlib \
  python3-websockets \
  python3-yaml \
  python3-pytest \
  ros-${ROS_DISTRO:-jazzy}-ros-gz \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-sim \
  ros-${ROS_DISTRO:-jazzy}-ros-gz-bridge \
  ros-${ROS_DISTRO:-jazzy}-cv-bridge \
  nodejs \
  npm
```

### 2. Python Dependencies via `requirements.txt`

From the repository root, install the pinned Python dependencies in `requirements.txt` (`numpy<2.0`, `matplotlib`, `opencv-contrib-python`, `websockets`, `PyYAML`, `pytest`).

**Option A — Virtual Environment Inheriting ROS 2 Site Packages (Recommended on Ubuntu 24.04 PEP 668):**
```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
```
*(Note: `--system-site-packages` is essential so ROS 2 Python packages like `rclpy`, `geometry_msgs`, and `rosidl_runtime_py` under `/opt/ros/jazzy` remain accessible inside `.venv`.)*

**Option B — Direct User/System Install:**
```bash
pip install --break-system-packages -r requirements.txt
```

### 3. Web Portal Frontend Dependencies (`npm`)

```bash
cd src/ground_control/web_portal
npm install
cd ../../..
```
*(Once `npm install` completes, the entire web portal builds and runs 100% offline with zero external CDN requests.)*

---

## Build & Pre-Flight Verification

From the repository root:

```bash
# 1. Source ROS 2 (and .venv if created)
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate

# 2. Build the ROS 2 packages
colcon build --symlink-install --packages-select custom_msgs circular_wave_sim ground_control
source install/setup.bash

# 3. Run the 8-part self-healing unit test suite & multi-ring pre-flight validator (N = 4, 3, 2)
pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -v
ros2 run circular_wave_sim preflight_circular_wave_validator

# 4. Verify Web Portal TypeScript & offline production bundle
cd src/ground_control/web_portal
npx tsc --noEmit
npm run build
cd ../../..
```

---

## Execution Guide (3 Operational Modes)

### Mode 1: Full Live Gazebo Simulation + Self-Healing Swarm + Web Portal

**Terminal 1 — Gazebo Harmonic + Controllers + Self-Healing Trajectory Node + GCS Bridges (`:8765` & `:8080`):**
```bash
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
source install/setup.bash

# Launch with Gazebo GUI window (set headless:=true for server-only mode):
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false
```

**Terminal 2 — Ground Control Web Portal (`http://127.0.0.1:5173/`):**
```bash
cd src/ground_control/web_portal
npm run dev
```

- Open **`http://127.0.0.1:5173/`** in your browser (`LIVE WS` mode).
- Watch all 4 drones take off to `z = 1.30 m`, align to `R = 0.80 m` (`90°` spacing), and enter `CIRCULAR_WAVE`.
- To trigger **live self-healing eviction & ring shrinkage (`4 -> 3 -> 2 -> 1`)**:
  - Click **`Kill / Disarm`** -> **`Confirm (4s)`** on any drone card in the Web Portal, **or** publish on `/swarm/command`:
    ```bash
    ros2 topic pub --once /swarm/command std_msgs/msg/String '{data: "{\"cmd_id\":\"1\",\"action\":\"KILL_DRONE\",\"drone_id\":\"X3_2\",\"reason\":\"manual_disarm\"}"}'
    ```
  - Observe the killed drone cut rotors and drop to the Gazebo floor while surviving drones execute `KILL_AND_CLEAR -> LEVEL_Z -> RECONFIG_XY (R: 0.80 -> 0.65 -> 0.50 m) -> CIRCULAR_WAVE` (and `DEGRADED_HOVER` at the permanent centroid when 1 drone remains).

---

### Mode 2: Standalone Headless ROS 2 Mock Mode (No Gazebo Required)

```bash
# Terminal 1 — Closed-Loop Mock Odometry + Fault-Injection Harness (30 Hz)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run circular_wave_sim aruco_odometry_bridge --ros-args -p use_mock:=true -p simulate_motion:=true

# Terminal 2 — Self-Healing Circular Trajectory Generator (50 Hz) + Optional GCS Bridges
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run circular_wave_sim circular_wave_generator

# Terminal 3 — Inject Freeze-Pose (tests 3s+3s + <0.45m rear-end guard), Drop-Odom, or Recover:
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 topic pub --once /swarm/mock_fault std_msgs/msg/String '{data: "{\"drone_id\":\"X3_2\",\"mode\":\"freeze_pose\"}"}'
# Other modes: "drop_odom" | "recover"
```

---

### Mode 3: Pure Browser Offline `MOCK` Simulator Mode

1. Start only `cd src/ground_control/web_portal && npm run dev` and open `http://127.0.0.1:5173/`.
2. Click **`MOCK`** in the top-left source switcher.
3. Use the **Self-Healing Sim** buttons in the Mission Control Strip (**`Freeze Drone (3s+3s Auto-Kill)`**, **`Drop Odom`**, **`Instant Kill Drone`**) and the banner **`Kill Now`** / **`Cancel Fault`** overrides to inspect and record CSV logs of every self-healing stage completely offline.

---

## Safety Guidelines

- **Propellers Off on Bench:** Always remove propellers when testing Wi-Fi connectivity, topic mappings, arming latches, or controller gains.
- **Verify Remote E-Stop Allowlist:** Before arming in `LIVE WS` mode, confirm that `/swarm/emergency_stop` and `/swarm/command` show `PUBLISHABLE` in the **Topics** drawer (`ground_control.launch.py` enables both by default).
- **Respect Overhead Camera Frustum & Floor Bounds:** Keep base altitude and wave amplitude within the validated `10 ft` (`3.05 m`) overhead camera frustum and above the `0.30 m` ground-effect floor using the **Pre-Flight** validator.
