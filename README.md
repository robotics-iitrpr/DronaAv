# Multi-Drone Swarm ROS 2 Control & Ground Control Station

End-to-end ROS 2 workspace for multi-drone autonomous swarm formations, cascaded offboard attitude/thrust control on MagisV2 nano-quadrotors, and an offline-first **Two-Lane Localhost Ground Control Station (GCS)** with 3D/2D real-time telemetry visualization and overhead ArUco MJPEG video streaming.

---

## System Overview

The repository integrates five cooperative subsystems:

1. **Ground Control Station (`src/ground_control`)** — Two-lane localhost ROS 2 bridge (`websocket_server` on `127.0.0.1:8765` for high-rate JSON telemetry & allowlisted commands/services + `video_server` on `127.0.0.1:8080` for lazy-subscribed `24–30 FPS` MJPEG camera streaming) paired with a 100% offline-bundled **Vite + React + TypeScript + Three.js** web portal (`web_portal/`).
2. **Dual-Formation Gazebo Simulation & Live GCS Integration (`src/circular_wave_sim`)** — Self-contained ROS 2 `ament_cmake` package in its own dedicated folder providing the 4-drone single-camera (`R = 0.60 m`, `line_spacing = 0.50 m`) and scalable $N \ne 4$ dual-camera (`R >= 0.80 m`) Gazebo Harmonic arena, `50 Hz` dual-formation `circular_wave_generator` supporting both `circle_wave` and `line_wave` via `/swarm/set_task`, cascaded 3D thrust-vectoring `pluto_cascaded_rc_controller`, `aruco_odometry_bridge`, full Gazebo rotor-cutoff Remote E-Stop / Disarm bridges (`/X3_i/enable`), and unified `circular_wave_live.launch.py` launcher linked directly to the Web Portal in `LIVE WS` mode.
3. **Swarm Formations (Single Active Mode)** — Supports executing and validating one active formation at a time across $N = 1\text{--}10$ drones:
   - **Task 1 — Line Formation with Wave Effect:** Collinear alignment along the $X$ or $Y$ axis executing a phase-shifted vertical ($Z$-axis) traveling sine wave while holding horizontal $(X, Y)$ slots.
   - **Task 2 — Circular Formation with Wave Effect:** Equispaced circular orbit at radius $R$ and angular rate $\omega_{\text{rot}}$ combined with a decoupled vertical traveling wave at rate $\omega_{\text{wave}}$.
4. **Cascaded Offboard Trajectory Controller (`src/pluto_trajectory_controller`)** — Per-drone `50 Hz` outer-loop Position PI + inner-loop Velocity PID + nonlinear 3D thrust-vectoring inversion outputting MagisV2 `1000–2000 us` RC PWM channels, with topic/service arming and sensor-timeout watchdogs.
5. **MagisV2 MSP Hardware Stack (`src/pluto_ros2_package`)** — Custom ROS 2 interfaces (`custom_msgs`), TCP MultiWii Serial Protocol (MSP) socket bridge (`plutodrone`), telemetry service server, and manual keyboard override utilities (`plutoserver`).

---

## Documentation Index

- **[Swarm GCS Detailed Technical Specification & Architecture](docs/swarm_gcs_documentation.md)** — Complete requirements, explicit assumptions, two-lane backend wire protocols, Circular Wave live integration contract, 4-layer frontend architecture, kinematic/accuracy/pre-flight equations, safety watchdogs, CSV schema, and deployment runbooks.
- **[Ground Control Package Quick-Start](src/ground_control/README.md)** — Node parameters, HTTP/WebSocket endpoints, runtime topic remapping, and frontend build scripts.
- **[Circular Wave Simulation & Live GCS Integration](src/circular_wave_sim/README.md)** — Gazebo X3 swarm simulation, `circular_wave_generator` FSM, ROS 2 topic contract, and unified live launch instructions.
- **[MagisV2 MSP System Architecture](docs/system_architecture.md)** — Flight controller MSP packet lifecycle and ROS 2 node responsibilities.
- **[Drone Communication & Control](docs/drone_communication_and_control.md)** — RC channel scaling, MSP command frames, and manual/autopilot interfaces.
- **[Four-Drone Hardware Configuration](docs/four_drone_configuration.md)** — Multi-drone Wi-Fi IP setup and per-drone `/d1..d4` ROS 2 namespaces.

---

## Repository Structure

```text
.
├── README.md
├── docs/
│   ├── swarm_gcs_documentation.md        # Comprehensive GCS requirements, assumptions & specs
│   ├── system_architecture.md            # MagisV2 MSP <-> ROS 2 data flow
│   ├── drone_communication_and_control.md
│   └── four_drone_configuration.md
└── src/
    ├── circular_wave_sim/                # Dedicated Circular Wave Gazebo sim & live GCS package
    │   ├── circular_motion/              # 50 Hz circular_wave_generator, ArUco localizer & RC controller
    │   ├── config/                       # gz_bridge_swarm.yaml ROS <-> Gazebo topic mappings
    │   ├── launch/
    │   │   ├── circular_wave_live.launch.py # Unified Gazebo + Circular Wave + Ground Control launch
    │   │   └── x3_sim.launch.py          # Standalone Gazebo X3 swarm & hardware bridge launch
    │   ├── models/                       # X3_1..X3_4 quadrotor & ArUco fiducial SDF models
    │   └── worlds/                       # swarm_four.sdf 10 ft overhead-camera arena
    ├── ground_control/                   # Two-lane ROS 2 GCS backend + offline web portal
    │   ├── ground_control/
    │   │   ├── websocket_server.py       # 127.0.0.1:8765 JSON telemetry & command/service bridge
    │   │   └── video_server.py           # 127.0.0.1:8080 lazy-subscribed 24-30 FPS MJPEG server
    │   ├── launch/
    │   │   ├── ground_control.launch.py  # Standalone launch for WebSocket + MJPEG bridges
    │   │   └── circular_wave_live.launch.py # Convenience wrapper launching circular_wave_sim + bridges
    │   └── web_portal/                   # Offline Vite + React + TS + Three.js GCS portal
    │       ├── src/config/               # Presets, TopicConfig templates & JSON field extractors
    │       ├── src/services/             # WS client, TopicAdapter, 30 Hz Mock Sim, FlightRecorder
    │       ├── src/store/                # Mutable ring buffers, Zustand UI store & analytics
    │       └── src/components/           # Light-studio 3D/2D views, Camera, Pre-Flight & Fleet UI
    ├── pluto_trajectory_controller/      # 50 Hz cascaded PID -> MagisV2 RC PWM controller
    └── pluto_ros2_package/
        ├── custom_msgs/                  # PlutoMsg, PlutoMsgAP, SensorMsg, PlutoPilot.srv
        ├── plutodrone/                   # TCP port 23 MSP client & Wi-Fi STA configurator
        └── plutoserver/                  # Telemetry service server & keyboard override nodes
```

### ROS 2 Packages

| Package | Build Type | Primary Executables / Artifacts | Purpose |
|---|---|---|---|
| `ground_control` | `ament_python` | `websocket_server`, `video_server`, `ground_control.launch.py` | Localhost JSON WebSocket telemetry/command bridge, MJPEG camera server, and offline web portal. |
| `circular_wave_sim` | `ament_cmake` | `circular_wave_generator`, `aruco_odometry_bridge`, `pluto_cascaded_rc_controller`, `circular_wave_live.launch.py` | Dedicated 4-drone Gazebo Harmonic Circular Wave simulation, trajectory generator, and unified live GCS launcher. |
| `pluto_trajectory_controller` | `ament_python` | `trajectory_controller`, `controller.launch.py` | Cascaded 3D position/velocity PID controller outputting MagisV2 ANGLE-mode RC PWM. |
| `custom_msgs` | `ament_cmake` | `PlutoMsg`, `PlutoMsgAP`, `SensorMsg`, `PlutoPilot.srv` | Message and service definitions for MagisV2 nano-drone telemetry and actuation. |
| `plutodrone` | `ament_python` | `plutonode`, `pluto_config_wifi`, `plutodrone.launch.py` | Per-drone TCP MSP socket driver and Wi-Fi station-mode provisioning utility. |
| `plutoserver` | `ament_python` | `plutoserver`, `key_command`, `key_handling` | Telemetry service endpoint and single-drone keyboard test utilities. |

---

## Quick Start

### 0. Checkout & Pull the Ground Control Branch (`feat/swarm-gcs`)

If you are on `main` or another branch (or on another laptop), fetch and switch to `feat/swarm-gcs` first so `src/ground_control/web_portal` is present:

```bash
git fetch origin
git checkout feat/swarm-gcs
git pull origin feat/swarm-gcs
```

### 1. Prerequisites

- **OS & ROS 2:** Ubuntu 24.04 with **ROS 2 Jazzy** (Python 3.12) or Ubuntu 22.04 with **ROS 2 Humble** (Python 3.10).
- **Python packages:** `python3-colcon-common-extensions`, `python3-rosdep`, `python3-opencv`, `python3-numpy`, `python3-websockets`.
- **Frontend toolchain:** Node.js `>= 18.19` and `npm >= 9` (required only to build or run `web_portal/`; zero internet access is needed at runtime once installed/built).

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-opencv \
  python3-numpy \
  python3-websockets
```

### 2. Build the ROS 2 Workspace

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash   # or /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

To build only the Circular Wave simulation and Ground Control packages:

```bash
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash
```

### 3. Launch the Ground Control Station (Backend + Web Portal)

**Terminal 1 — ROS 2 Two-Lane Backend (`127.0.0.1:8765` + `127.0.0.1:8080`):**

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Option 1 (Live Gazebo Dual-Formation Wave + Ground Control in one command):
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true

# Optional launch arguments (initial mode or disabling Line Wave to test N/A gating):
# ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true task_mode:=line_wave
# ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true enable_line_wave:=false

# Option 2 (Standalone WebSocket + MJPEG bridges for physical hardware or external nodes):
ros2 launch ground_control ground_control.launch.py
```

**Terminal 2 — GCS Web Portal (Development Server or Offline Production Bundle):**

Run from the **repository root**:

```bash
cd src/ground_control/web_portal
npm install

# Option A: Interactive Vite dev server — automatically opens http://127.0.0.1:5173 in your browser
npm run dev

# Option B: Self-contained offline static bundle in dist/ — automatically opens http://127.0.0.1:4173
npm run build
npm run preview
```

> **If the browser tab does not pop open automatically** (for example inside SSH, Docker, or a headless shell), Ctrl+Click or copy-paste **`http://127.0.0.1:5173/`** (for `npm run dev`) or **`http://127.0.0.1:4173/`** (for `npm run preview`) directly into Chrome/Firefox. If port `5173` was already occupied by an older terminal, either free it with `fuser -k 5173/tcp` or open the fallback URL (`http://127.0.0.1:5174/`) printed by Vite.

> **Live-First Mode & Strict `N/A` Telemetry Policy:** Opening the portal boots directly into **`LIVE WS` mode** (`Task 2: Circular Wave`, `sim_circular_x3` profile) so zero synthetic or hardcoded fallback numbers ever appear during live testing—any unreceived ROS telemetry (such as battery voltage, floor origin lock, cycle index, or window fit in Gazebo simulation) strictly displays **`N/A`**. Whenever a selected formation is inactive or unavailable on the connected ROS stream, 3D and 2D stages explicitly display **`Not Available (N/A)`** rather than plotting mismatched poses. Click **MOCK** in the top bar anytime to switch into the isolated `30 Hz` synthetic simulator with fault injectors.

#### Mode-Switch Lifecycle, Armed-Drone Safety Guard & Session Restart

- **Deterministic `Stop → Flush → Restart` Lifecycle:** Every switch between formations (`Task 1: Line Wave` ↔ `Task 2: Circular Wave`), telemetry sources (`LIVE WS` ↔ `MOCK`), or **`Restart Sim / Reset Session`** executes a centralized atomic sequence that halts the outgoing mission, flushes all `Float32Array` trajectory rings, $Z(t)$ waveform histories, and fault latches, and restarts cleanly into the target state.
- **Armed-Drone Safety Confirmation (`LIVE WS` Mode):** If any drone is currently **`ARMED`** in `LIVE WS` mode when an operator clicks to switch formations, switch to `MOCK`, or restart the session, a high-visibility **`Warning: Drones Are Currently ARMED`** modal intercepts the click, lists every armed vehicle (e.g., `X3_1, X3_2, X3_3, X3_4`), and offers **`Cancel (Keep Flying)`** (`Esc`, zero flight disruption) or **`Confirm E-Stop & Switch`** (immediately dispatches global `/swarm/emergency_stop` before flushing and restarting). When disarmed or in `MOCK` mode, transitions run directly without modal interruption.
- **Instant Single-Click `REMOTE E-STOP`:** The top-bar **`REMOTE E-STOP`** button (and `Alt+Shift+X` shortcut) is **never** gated behind any confirmation modal—it always dispatches an immediate emergency motor cut on a single click, exposing a one-click **`Restart Sim / Reset Session`** recovery action afterward.
- **Full-Screen Blurred Wait-Time Loader:** During active restarts, a full-viewport `backdrop-blur` overlay with a Coral-Red **`Please wait a few seconds...`** alert card locks out duplicate/rapid clicks and displays live step progress (`STOPPING → FLUSHING → RESTARTING`) with a hard watchdog timeout preventing permanent UI lockup.

### 4. Launch Four-Drone Hardware Stack (Optional Physical Flight)

1. Provision each drone onto the local Wi-Fi router in station (STA) mode using `ros2 run plutodrone pluto_config_wifi` and verify reachability (`ping <DRONE_IP>` on TCP port `23`).
2. Start per-drone MSP bridges, telemetry servers, and trajectory controllers:

```bash
# Terminal 3: Pluto MSP nodes
ros2 launch plutodrone plutodrone.launch.py \
  drone1_ip_address:=192.168.1.101 \
  drone2_ip_address:=192.168.1.102 \
  drone3_ip_address:=192.168.1.103 \
  drone4_ip_address:=192.168.1.104

# Terminal 4: Telemetry servers
ros2 launch plutoserver plutoserver.launch.py

# Terminal 5: Offboard cascaded trajectory controllers
ros2 launch pluto_trajectory_controller controller.launch.py
```

3. In the GCS Web Portal, open **Config** → select **Hardware — Pluto 1.2 Offboard**, open **Pre-Flight** to verify `PASS` across all five dry-run & live readiness gates, and execute **ARM SWARM**.

---

## Safety Guidelines

- **Propellers Off on Bench:** Always remove propellers when testing Wi-Fi connectivity, topic mappings, arming latches, or controller gains.
- **Verify Remote E-Stop Allowlist:** Before arming in `LIVE WS` mode, confirm that no E-Stop warning banner is shown and that `/swarm/emergency_stop` (and per-drone disarm endpoints) show `PUBLISHABLE` in the **Topics** drawer.
- **Respect Overhead Camera Frustum & Floor Bounds:** Keep base altitude and wave amplitude within the validated `10 ft` (`3.05 m`) overhead camera frustum and above the `0.30 m` ground-effect floor using the **Pre-Flight** validator.
