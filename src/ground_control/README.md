# Swarm Ground Control Station (`ground_control`)

ROS 2 `ament_python` backend package and 100% offline **Vite + React 18 + TypeScript + Three.js (React Three Fiber) + Zustand** web portal implementing a **Two-Lane Localhost Ground Control Station (GCS)** for $N = 1\text{--}10$ autonomous quadrotors.

For complete mathematical derivations, coordinate transforms, wire protocol schemas, and safety interlock state machines, see [`../../docs/swarm_gcs_documentation.md`](../../docs/swarm_gcs_documentation.md).

---

## 1. Package & Web Portal Architecture

| Component | Path | Endpoint | Responsibility |
|---|---|---|---|
| **Lane 1 — JSON WebSocket Bridge** | `ground_control/websocket_server.py` | `ws://127.0.0.1:8765` | Drains up to `512` ROS callbacks/tick via `SingleThreadedExecutor`, uses drop-oldest `Queue(2048)` backpressure, skips heavy `Image`/`CompressedImage` pixel arrays while advertising `"is_image": true` in `op: "topics"`, validates localhost `Origin`, and dispatches allowlisted `publish` and `call_service` requests with request-ID ACKs. |
| **Lane 2 — MJPEG Video Server** | `ground_control/video_server.py` | `http://127.0.0.1:8080` | Multi-threaded HTTP `multipart/x-mixed-replace` server (`5..30 FPS` clamped, default `24 FPS`), $O(1)$ single-slot overwrite buffer (zero frame lag), shared per-frame JPEG encode cache across tabs, **lazy ROS subscription** (`0%` idle CPU when `viewer_count == 0`), and zero-reencode `CompressedImage` JPEG passthrough. |
| **Standalone GCS Launch** | `launch/ground_control.launch.py` | — | Launches `websocket_server` and `video_server` with pre-populated `publish_allowlist` (`/swarm/*`, `/X3_1..10/arm`, `/drone_0..9/enable`, `/d1..10_arm`) and `service_allowlist` (`/d1..10_arm:std_srvs/srv/SetBool`). |
| **Unified Live Sim Launch** | `launch/circular_wave_live.launch.py` | — | Launches Gazebo Harmonic simulation + trajectory planner + `ground_control` bridges inside one ROS 2 DDS session. |
| **Offline Studio Web Portal** | `web_portal/` | `http://127.0.0.1:5173` (`dev`) / `:4173` (`preview`) | Zero-CDN daylight-studio web application with `60 FPS` 3D/2D canvases, live MJPEG + synthetic ArUco camera viewer, runtime topic/field-path mapper, live ROS topic inspector, 5-gate pre-flight validator, `ArmedDroneGuard`, blurred `Stop → Flush → Restart` transition controller, adaptive $N=1\text{--}10$ fleet UI, and `10 Hz` CSV/JSON flight recorder. |

---

## 2. Web Portal Feature & Component Breakdown (`web_portal/src/`)

### Visualization & Spatial Awareness (`components/visualization/`)
- **`VizStage.tsx`:** Single-active-mode stage controller switching between **3D Arena** and **2D Projection** tabs, `Y–Z` / `X–Z` elevation selectors (in Line mode), and **5 independent layer toggles** (`Expected Path`, `Actual Trails`, `Drift Tethers`, `Camera FOV Cone`, `Geofence Box`).
- **`Arena3D.tsx`:** 60 FPS Three.js / React Three Fiber scene reading `Float32Array` ring buffers directly via `useFrame` (zero React GC churn). Renders metric `1.0 m` / `0.5 m` floor grids, ArUco `ID 100` floor origin, 3D quadrotors with live yaw & `LOC LOST` dimming, `+` crosshair target reticles, 140-point trails, 3D drift vectors, pulsing Coral-Red proximity breach beams ($d_{ij} < d_{\text{safe}}$), wireframe geofence, and formation-mean-altitude ($\bar{z}$) overhead camera frustum slice.
- **`Line2DView.tsx`:** High-DPI HTML5 2D side-elevation (`Y–Z` / `X–Z`) canvas for Task 1 Line Wave with harmonic wave curve reconstruction, `0.30 m` floor & `3.05 m` ceiling markers, collinearity & spacing error KPIs, and per-drone signed $\Delta z_i$ bars.
- **`Circle2DView.tsx`:** Split dual-canvas view for Task 2 Circular Wave pairing a **Top-Down `X–Y` Orbital Radar** (dynamic target ring, slot spokes, FOV box, radial/angular spacing KPIs, wave sync `%`) with a live **360-Point Multi-Drone $Z(t)$ Altitude Strip Chart**.

### Camera, Safety, Health & Fleet Panels
- **`CameraPanel.tsx` (`components/camera/`):** Live `video_server` MJPEG viewer with auto-discovered camera topic selector, `10 / 15 / 24 / 30 FPS` selector, stream refresh, `/health` diagnostics, fullscreen modal view, and a perspective-accurate synthetic `10 ft` nadir ArUco canvas in `MOCK` mode.
- **`TopCommandBar.tsx` & `MissionControlStrip.tsx` (`components/layout/`):** `LIVE WS | MOCK` switcher, WS `Hz` & video status pills, `Task 1: Line | Task 2: Circle` switcher, FSM progression stepper & mission clock, 2-step `ARM SWARM / DISARM`, stage-highlighted `Takeoff / Align / Start Wave / Land`, `Hover / Freeze`, `Reset`, offline `MOCK` fault injectors, and single-click **`REMOTE E-STOP`** (`Alt+Shift+X`).
- **`SwarmHealthPanel.tsx` & `EventConsole.tsx` (`components/safety/`):** Real-time Fleet RMS Drift (`cm`), Min Separation $d_{\min}$ (`m`), Localization count, 1S LiPo Battery Min/Mean + Flight Window, Origin Lock, live fault-grace progress & `Cancel Fault` / `Kill Now` overrides, and categorized event log (`ALL | ALERTS | COMMANDS | FSM`).
- **`ArmedDroneGuardModal.tsx` & `TransitionOverlay.tsx`:** Intercepts live mode/source/restart actions whenever $\ge 1$ drone is `ARMED` (`Cancel` on `Esc` vs `Confirm E-Stop & Switch`) and locks duplicate clicks behind a full-screen blurred `STOPPING → FLUSHING → RESTARTING` transition sequence with `3.9 s / 4.2 s` watchdogs.
- **`DroneFleetSection.tsx` (`components/fleet/`):** Adaptive 4-column rich telemetry cards ($N \le 4$) and compact `tabular-nums` fleet table ($N = 5\text{--}10$) with `250 ms` `LOC LOST` watchdogs and 2-step `4s` per-drone `Kill / Disarm`.

### Modals & Slide-Over Drawers (`components/preflight/` & `components/drawers/`)
- **`PreFlightValidatorModal.tsx`:** Interactive parameter editor ($N = 1\text{--}10$, radius/spacing, $z_{\text{base}}$, amplitude, $T_{\text{rot}}$, $T_{\text{wave}}$, ceiling height, HFOV, geofence, $d_{\text{safe}}$) running 5 live `PASS / WARN / FAIL` checks + one-click ROS 2 launch command copy.
- **`ConfigMapperDrawer.tsx`:** Switches across 4 presets (`sim_circular_x3`, `sim_aruco_line`, `hardware_pluto`, `custom`), edits $1\text{--}10$ drone namespaces/ArUco IDs, remaps `{ns}`/`{index}`/`{id1}` topic/service templates with autocomplete, and edits dot-notation JSON field paths (`localStorage` persisted).
- **`AllTopicsInspectorDrawer.tsx`:** Searchable live ROS 2 topic directory showing interface types, live `Hz` rates, `PUBLISHABLE` / `MJPEG LANE` badges, `Pause/Resume JSON`, and expandable raw JSON payloads.
- **`PostFlightSummaryModal.tsx`:** Summarizes recorded `10 Hz` flights (Duration, Rows, RMS Drift, Peak Drift, Min $d_{ij}$, Localization Uptime, Fault Alerts) and exports the **20-column CSV** and **Event Log JSON**.

---

## 3. Prerequisites & Installation (`apt` + `requirements.txt` + `npm`)

```bash
# 1. System, ROS 2 & Node.js packages (Ubuntu 24.04 Jazzy / Ubuntu 22.04 Humble):
sudo apt update
sudo apt install -y \
  python3-pip python3-venv python3-colcon-common-extensions \
  ros-${ROS_DISTRO:-jazzy}-cv-bridge nodejs npm

# 2. Python dependencies from workspace root requirements.txt:
cd "$(git rev-parse --show-toplevel)"
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt

# 3. Web Portal npm dependencies:
cd src/ground_control/web_portal
npm install
```

---

## 4. Building & Running

### ROS 2 Two-Lane Backend

```bash
# From workspace root:
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
colcon build --symlink-install --packages-select ground_control
source install/setup.bash

# Launch both bridges standalone (:8765 WebSocket + :8080 MJPEG):
ros2 launch ground_control ground_control.launch.py \
  port:=8765 \
  video_port:=8080 \
  default_fps:=24

# Or run individual bridge nodes:
ros2 run ground_control websocket_server --ros-args -p port:=8765
ros2 run ground_control video_server --ros-args -p port:=8080 -p default_fps:=24 -p default_width:=960 -p default_quality:=75
```

### Offline Web Portal (`web_portal/`)

```bash
cd src/ground_control/web_portal

# Strict TypeScript check:
npx tsc --noEmit

# Interactive development server (http://127.0.0.1:5173/):
npm run dev

# Headless / SSH / Docker dev server (no browser auto-open):
npm run dev:headless

# Build 100% offline production bundle into dist/ & preview on http://127.0.0.1:4173/:
npm run build
npm run preview
```

### Video Server HTTP Endpoints (`http://127.0.0.1:8080`)
- `GET http://127.0.0.1:8080/topics` — Discovered ROS `Image` & `CompressedImage` topics.
- `GET http://127.0.0.1:8080/health` — Live stream health, FPS, and viewer count JSON.
- `GET http://127.0.0.1:8080/stream?topic=/overhead_camera/image&fps=24&width=960&quality=75` — Multipart MJPEG stream.
