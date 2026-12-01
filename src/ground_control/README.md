# Swarm Ground Control Station & Pre-Flight Validator (`ground_control`)

ROS 2 `ament_python` backend package (compatible with **ROS 2 Humble / Python 3.10 Airlink** and **ROS 2 Jazzy**) and **100% offline Vite + React 18 + TypeScript + Three.js + Zustand** web portal implementing:
1. **Two-Lane Localhost ROS 2 Bridge** (`websocket_server` on `:8765` + `video_server` on `:8080`),
2. **Pre-Flight Readiness, 4-Layer ROS 2 Pipeline Health & Primus V5 `M5–M8` Motor Test Orchestrator** (`preflight_validator`), and
3. **Daylight-Studio 3D/2D Operations & Advisory Pre-Flight Override Web UI** (`web_portal/`).

For complete mathematical derivations, MSP protocols, and wire contracts, see [`../../docs/TECHNICAL_DOCUMENTATION.md`](../../docs/TECHNICAL_DOCUMENTATION.md).

---

## 1. Package Components

| Component | Path | Endpoint / Topic | Responsibility |
|---|---|---|---|
| **Lane 1 — JSON WebSocket Bridge** | `ground_control/websocket_server.py` | `ws://127.0.0.1:8765` | Drains up to `512` ROS callbacks/tick, applies drop-oldest `Queue(2048)` backpressure, filters raw image pixel topics, answers `ping/pong` RTT probes, and dispatches allowlisted `publish` & `call_service` commands. |
| **Lane 2 — MJPEG Video Server** | `ground_control/video_server.py` | `http://127.0.0.1:8080` | Lazy-subscribed (`0%` idle CPU) multi-threaded HTTP `multipart/x-mixed-replace` MJPEG streamer (`5..30 FPS`) with zero-reencode `CompressedImage` passthrough. |
| **Pre-Flight Validator Core** | `ground_control/preflight_validator_core.py` | Pure Python + NumPy | Zero-`rclpy` engine: `UnitNormalizationAdapter` (`512 LSB = 1g` MagisV2 vs SI Gazebo), `2.0 s` ring stats, `2.5 s` warmup, hysteresis, arm latch, IMU/Cam/LiPo/Spacing checks, and 2D rectangular `HFOV+VFOV` Line/Circle (`N -> N-1 -> 2`) validator. |
| **Pre-Flight Validator Node** | `ground_control/preflight_validator_node.py` | `/swarm/preflight_status` (`4 Hz`) | 4-Layer ROS 2 Graph/QoS/Data-Plane auditor, `/swarm/motor_test` $\to$ `/d{id}_motor_test` orchestrator, `/swarm/preflight_ack` handler, and `--mock --scenario <...>` standalone generator. |
| **SSOT Configuration** | `config/preflight_config.yaml` | Installed in `share/` | Profiles (`sim_circular_x3`, `hardware_pluto`, `sim_aruco_line`), Primus V5 `M5–M8` MSP slot map, and all sensor/optical/kinematic thresholds. |
| **Offline Web Portal** | `web_portal/` | `http://127.0.0.1:5173` | 60 FPS 3D/2D swarm telemetry, top-bar Pre-Flight status button, `PreFlightValidatorModal`, `PipelineHealthStrip`, `MotorTestWorkbench`, `TagVerificationCard`, and `PreFlightOverrideModal`. |

---

## 2. Verified Build, Test & Launch Commands

```bash
# 1. Build & source from workspace root
source /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash
PYTHONNOUSERSITE=1 colcon build --symlink-install --packages-select ground_control
source install/setup.bash

# 2. Run Pre-Flight Validator unit test suite
PYTHONNOUSERSITE=1 python3 -m pytest src/ground_control/test/test_preflight_validator.py -v

# 3. Launch full GCS stack (WebSocket :8765 + MJPEG :8080 + Pre-Flight Validator)
PYTHONNOUSERSITE=1 ros2 launch ground_control ground_control.launch.py \
  port:=8765 video_port:=8080 profile:=sim_circular_x3 num_drones:=4

# 4. Run standalone Pre-Flight Validator with synthetic failure scenarios (zero hardware/Gazebo)
PYTHONNOUSERSITE=1 ros2 run ground_control preflight_validator --mock --scenario all_pass

# 5. Type-check & build 100% offline Web Portal bundle
cd src/ground_control/web_portal
npx tsc --noEmit && npm run build
npm run dev
```
