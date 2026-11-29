# Swarm Ground Control Station (`ground_control`)

ROS 2 `ament_python` backend package and 100% offline **Vite + React 18 + TypeScript + Three.js (React Three Fiber) + Zustand** web portal implementing a **Two-Lane Localhost Ground Control Station (GCS)** for $N = 1\text{--}10$ autonomous quadrotors across **Task 1 (Collinear Line Wave)** and **Task 2 (Circular Rotating Wave)**.

For complete wire protocol schemas, coordinate transforms, and safety interlock specifications, see [`../../docs/swarm_gcs_documentation.md`](../../docs/swarm_gcs_documentation.md).

---

## 1. Two-Lane Backend & Web Portal Components

| Component | Path | Endpoint | Responsibility |
|---|---|---|---|
| **Lane 1 — JSON WebSocket Bridge** | `ground_control/websocket_server.py` | `ws://127.0.0.1:8765` | Drains up to `512` ROS callbacks/tick via `SingleThreadedExecutor`, uses drop-oldest `Queue(2048)` backpressure, excludes raw `Image`/`CompressedImage` pixel payloads (`"is_image": true`), validates localhost `Origin`, and dispatches allowlisted `publish` and `call_service` requests with ACKs. |
| **Lane 2 — MJPEG Video Server** | `ground_control/video_server.py` | `http://127.0.0.1:8080` | Multi-threaded HTTP `multipart/x-mixed-replace` streamer (`5..30 FPS`, default `24 FPS`), $O(1)$ single-slot frame overwrite, shared JPEG cache across tabs, **lazy ROS subscription** (`0%` idle CPU at `0` viewers), and zero-reencode `CompressedImage` passthrough. |
| **Standalone GCS Launch** | `launch/ground_control.launch.py` | — | Launches `websocket_server` and `video_server` with pre-populated `publish_allowlist` (`/swarm/emergency_stop`, `/swarm/land`, `/swarm/command`, `/swarm/mock_fault`, `/swarm/arm`, `/swarm/takeoff`, `/swarm/align`, `/swarm/start_wave`, `/swarm/hover_freeze`, `/swarm/reset`, `/swarm/set_task`, `/X3_1..10/arm`, `/X3_1..10/enable`, `/drone_0..9/enable`, `/d1..10_arm`) and `service_allowlist` (`/d1..10_arm:std_srvs/srv/SetBool`). |
| **Unified Live Sim Launch** | `launch/circular_wave_live.launch.py` | — | Launches Gazebo simulation + `unified_healing_swarm` (`task:=circular_wave \| line_wave`) + both GCS bridges. |
| **Offline Web Portal** | `web_portal/` | `http://127.0.0.1:5173` | Crisp White & Soft Sky-Blue light-studio UI (`0` external CDNs) with full self-healing observability (`3d -> 2d -> 1d` line contraction & `0.80 -> 0.65 -> 0.50 m` ring contraction), `Z(t)` strip charts, `REMOTE E-STOP` (`Alt+Shift+X`), Safe Land, `ArmedDroneGuardModal`, `TransitionOverlay`, Pre-Flight Validator, CSV Recorder, and `30 Hz` `MOCK` simulator. |

---

## 2. Building & Running

### ROS 2 Two-Lane Backend (With Explicit `publish_allowlist` Reference)

```bash
# Build from workspace root:
source /opt/ros/jazzy/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select ground_control
source install/setup.bash

# Recommended: Launch both bridges (:8765 WebSocket + :8080 MJPEG) with full allowlist:
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py \
  port:=8765 \
  video_port:=8080 \
  default_fps:=24

# Direct CLI invocation with explicit publish_allowlist for E-Stop, Safe Land & Swarm Commands:
PYTHONNOUSERSITE=1 ros2 run ground_control websocket_server --ros-args \
  -p port:=8765 \
  -p publish_allowlist:="/swarm/emergency_stop:std_msgs/msg/Empty,/swarm/land:std_msgs/msg/Empty,/swarm/command:std_msgs/msg/String,/swarm/mock_fault:std_msgs/msg/String,/swarm/arm:std_msgs/msg/Bool,/swarm/takeoff:std_msgs/msg/Empty,/swarm/align:std_msgs/msg/Empty,/swarm/start_wave:std_msgs/msg/Empty,/swarm/hover_freeze:std_msgs/msg/Bool,/swarm/reset:std_msgs/msg/Empty,/swarm/set_task:std_msgs/msg/String"

PYTHONNOUSERSITE=1 ros2 run ground_control video_server --ros-args \
  -p port:=8080 -p default_fps:=24 -p default_width:=960 -p default_quality:=75
```

### Offline Web Portal (`web_portal/`)

```bash
cd src/ground_control/web_portal
npm install

# Strict TypeScript check & 100% offline production bundle into dist/:
npx tsc --noEmit
npm run build

# Interactive dev server (http://127.0.0.1:5173/) or headless dev server:
npm run dev
npm run dev:headless

# Static offline hosting (zero Node.js runtime needed after build):
python3 -m http.server 4173 --bind 127.0.0.1 --directory dist
```
