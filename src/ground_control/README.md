# Swarm Ground Control (`ground_control`)

ROS 2 `ament_python` package and self-contained offline React/TypeScript/Three.js web application implementing a **Two-Lane Localhost Ground Control Station** with full **Self-Healing Circular Swarm (`4 -> 3 -> 2 -> 1`)** observability and command authority across $N = 1\text{--}10$ nano-drones.

For full architectural diagrams, mathematical derivations, `/swarm/state` & `/swarm/command` JSON wire schemas, and safety interlocks, see [`../../docs/swarm_gcs_documentation.md`](../../docs/swarm_gcs_documentation.md).

---

## Prerequisites & Dependencies

1. **System & ROS 2 Packages (`apt`):** ROS 2 Jazzy (Ubuntu 24.04) or Humble (Ubuntu 22.04), `python3-colcon-common-extensions`, `ros-${ROS_DISTRO}-cv-bridge`, `nodejs >= 18.19`, `npm >= 9`.
2. **Python Packages (`requirements.txt` at repository root):**
   ```bash
   # From repository root:
   python3 -m venv --system-site-packages .venv
   source .venv/bin/activate
   pip install -r requirements.txt
   ```
3. **Web Portal Packages (`npm`):**
   ```bash
   cd src/ground_control/web_portal
   npm install
   ```

---

## Package Architecture

| Component | Path | Bind Address | Responsibility |
|---|---|---|---|
| **JSON WebSocket Bridge** | `ground_control/websocket_server.py` | `ws://127.0.0.1:8765` | Drains up to `512` ROS callbacks/tick, skips heavy `Image` / `CompressedImage` pixel payloads while tagging `"is_image": true` in the topic directory, streams `/swarm/state` & drone telemetry, and dispatches allowlisted `publish` (`/swarm/command`, `/swarm/emergency_stop`, etc.) and `call_service` requests. |
| **MJPEG Video Server** | `ground_control/video_server.py` | `http://127.0.0.1:8080` | Lazily subscribes to `sensor_msgs/msg/Image` and `CompressedImage` only while a viewer is connected, stores a single latest frame (zero queue lag), and streams `24–30 FPS` MJPEG. |
| **Standalone Launch** | `launch/ground_control.launch.py` | — | Starts `websocket_server` and `video_server` with pre-populated `publish_allowlist` (including `/swarm/command`, `/swarm/mock_fault`, `/swarm/emergency_stop`) and `service_allowlist` defaults. |
| **Circular Wave Live Launch** | `launch/circular_wave_live.launch.py` | — | Launches `src/circular_wave_sim` Gazebo 4-drone simulation + self-healing `circular_wave_generator` + `ground_control` bridges in one unified DDS graph. |
| **Offline Web Portal** | `web_portal/` | `http://127.0.0.1:5173` (dev) | Light-studio React + TypeScript + Three.js + Zustand dashboard featuring live self-healing stepper/progress banner, dynamic `0.80 -> 0.65 -> 0.50 m` ring & spoke morphing, greyed `✕ EVICTED` isolation, progressive `MONITORING` / `KILLING IN` badges, 2-step `4s` confirmed `Kill / Disarm`, Armed-Drone Safety Guard, and `20`-column CSV flight recorder. |

---

## Building & Running

```bash
# 1. Build from workspace root:
source /opt/ros/jazzy/setup.bash
[ -f .venv/bin/activate ] && source .venv/bin/activate
colcon build --symlink-install --packages-select circular_wave_sim ground_control
source install/setup.bash

# 2. Launch Gazebo + Self-Healing Circular Swarm + Ground Control in one command:
ros2 launch circular_wave_sim circular_wave_live.launch.py headless:=false

# (Or launch only the WebSocket + MJPEG bridges for hardware / standalone mock runs):
# ros2 launch ground_control ground_control.launch.py

# 3. Start the Web Portal in a second terminal:
cd src/ground_control/web_portal
npx tsc --noEmit
npm run dev
```
