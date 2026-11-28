# Swarm Ground Control (`ground_control`)

ROS 2 `ament_python` package and self-contained offline React/TypeScript web application implementing a **Two-Lane Localhost Ground Control Station** for $N = 1\text{--}10$ nano-drones.

For full architectural diagrams, assumptions, wire schemas, and mathematical equations, see [`../../docs/swarm_gcs_documentation.md`](../../docs/swarm_gcs_documentation.md).

---

## Package Architecture

| Component | Path | Bind Address | Responsibility |
|---|---|---|---|
| **JSON WebSocket Bridge** | `ground_control/websocket_server.py` | `ws://127.0.0.1:8765` | Drains up to `256` ROS callbacks/tick, streams non-image telemetry as JSON, advertises image topics with `"is_image": true`, and executes allowlisted `publish` and `call_service` requests. |
| **MJPEG Video Server** | `ground_control/video_server.py` | `http://127.0.0.1:8080` | Lazily subscribes to `sensor_msgs/msg/Image` and `CompressedImage` only while a viewer is connected, stores a single latest frame (zero queue lag), passes JPEG `CompressedImage` bytes through without re-encoding, and serves `24–30 FPS` (`5..30` clamped) MJPEG. |
| **Standalone Launch** | `launch/ground_control.launch.py` | — | Starts `websocket_server` and `video_server` with pre-populated `publish_allowlist` and `service_allowlist` defaults for simulation and hardware profiles. |
| **Circular Wave Live Launch** | `launch/circular_wave_live.launch.py` | — | Launches `src/circular_wave_sim` Gazebo 4-drone simulation + dual-formation `circular_wave_generator` (`circle_wave` & `line_wave`) + `ground_control` bridges in one unified DDS graph. |
| **Offline Web Portal** | `web_portal/` | `http://127.0.0.1:5173` (dev) | Light-studio React + TypeScript + Three.js + Zustand dashboard with Armed-Drone Safety Guard (`ArmedDroneGuardModal`), full-screen blurred `Stop → Flush → Restart` loader (`TransitionOverlay`), strict `N/A` handling for unreceived/unavailable telemetry, formation-mean FOV frustum slice, overhead camera viewer, pre-flight validator, runtime topic mapper, and CSV flight recorder. |

---

## Building & Running the ROS 2 Backend

```bash
# From workspace root:
source /opt/ros/jazzy/setup.bash   # or /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash

# Launch both bridges standalone (for physical hardware or external Gazebo session):
ros2 launch ground_control ground_control.launch.py

# Or launch the full Gazebo 4-drone Circular Wave + Ground Control live stack in one command:
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=true
```

### Launch Arguments

```bash
ros2 launch ground_control ground_control.launch.py \
  port:=8765 \
  video_port:=8080 \
  default_fps:=24 \
  publish_allowlist:="/swarm/emergency_stop:std_msgs/msg/Empty,/swarm/land:std_msgs/msg/Empty" \
  service_allowlist:="/d1_arm:std_srvs/srv/SetBool,/d2_arm:std_srvs/srv/SetBool"
```

### Running Nodes Individually

```bash
# Lane 1: JSON Telemetry & Command WebSocket Server
ros2 run ground_control websocket_server --ros-args \
  -p port:=8765 \
  -p publish_allowlist:="/swarm/emergency_stop:std_msgs/msg/Empty,/swarm/arm:std_msgs/msg/Bool" \
  -p service_allowlist:="/d1_arm:std_srvs/srv/SetBool"

# Lane 2: Localhost MJPEG Video Server
ros2 run ground_control video_server --ros-args \
  -p port:=8080 \
  -p default_fps:=24 \
  -p default_width:=960 \
  -p default_quality:=75
```

### Video Server HTTP Endpoints

- `GET http://127.0.0.1:8080/topics` — JSON list of discovered `sensor_msgs/msg/Image` and `sensor_msgs/msg/CompressedImage` topics.
- `GET http://127.0.0.1:8080/health` — JSON health status (`ok`, `active_topic`, `measured_fps`, `viewer_count`, `discovered_topic_count`).
- `GET http://127.0.0.1:8080/stream?topic=/overhead_camera/aruco_debug&fps=24&width=960&quality=75` — `multipart/x-mixed-replace; boundary=frame` MJPEG stream.

---

## Building & Running the Offline Web Portal

From the repository root (`DronaAv/`), ensure you are on the `feat/swarm-gcs` branch (`git checkout feat/swarm-gcs && git pull origin feat/swarm-gcs`), then run:

```bash
cd src/ground_control/web_portal
npm install

# Type-check strictly:
npx tsc --noEmit

# Start development server and auto-open http://127.0.0.1:5173 in your default browser:
npm run dev

# Headless/Docker mode (no browser auto-open):
npm run dev:headless

# Build 100% offline static bundle into dist/ (zero external CDN URLs):
npm run build

# Serve built static bundle locally and auto-open http://127.0.0.1:4173:
npm run preview
```

> **Note:** Keep the `npm run dev` (or `npm run preview`) terminal running while using the dashboard. In headless/SSH environments where a browser cannot auto-launch, manually open **`http://127.0.0.1:5173/`** in your browser. If port `5173` is already in use by an earlier session, run `fuser -k 5173/tcp` first.

---

## Runtime Configuration & Profiles

No ROS topic names or JSON message paths are hardcoded inside UI components (`web_portal/src/components/`). Click **Config** in the top command bar to switch between built-in presets or customize mappings (persisted in `localStorage` under `swarm_gcs_topic_config_v1`):

1. **Simulation — Gazebo X3 (`sim_circular_x3`):** `X3_1..X3_N`, `/{ns}/odometry`, `/{ns}/target_pose`, `/{ns}/cmd_vel`, `/{ns}/magis_rc`, `/swarm/state`, `/overhead_camera/image`.
2. **Simulation — Overhead ArUco (`sim_aruco_line`):** `drone_0..drone_N`, `/aruco/{ns}/odometry`, `/{ns}/desired_state`, `/{ns}/pluto_cmd`, `/{ns}/battery_v`, `/{ns}/enable`, `/swarm/status_text`, `/overhead_camera/aruco_debug`.
3. **Hardware — Pluto 1.2 Offboard (`hardware_pluto`):** `d1..dN`, `/{ns}_odom`, `/{ns}_trajectory_setpoint`, `/{ns}_drone_command`, `/{ns}_sensor_data`, `/{ns}_arm` (`std_srvs/srv/SetBool` service), `/overhead_camera/aruco_debug`.
4. **Custom Operator Mapping (`custom`):** Arbitrary namespaces ($1\text{--}10$ drones), ArUco tag IDs, topic/service bindings, and dot-notation JSON field extractors (e.g., `pose.pose.position.x`, `data.0`).
