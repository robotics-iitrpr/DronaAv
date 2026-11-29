# `ground_control` — Pre-Flight Validation & WebSocket GCS

ROS 2 Ground Control package providing:
1. **Internal Pre-Flight Validation Engine** (`preflight_validator.py`) evaluating 6 hardware-calibrated domains (`Network`, `Power/BMS`, `MagisV2 FC`, `Localization`, `Controller`, `Trajectory & Swarm Collision`) from `config/preflight_thresholds.yaml`.
2. **Safety-Gated WebSocket Server** (`websocket_server.py`, `ws://127.0.0.1:8765`) that streams live `preflight_report` (2 Hz), compact `telemetry_snapshot` (10 Hz), `event_log`, blocks arming on `NO_GO`, always permits `kill_all`, and logs events to JSONL.
3. **Offline HTML/JS Pre-Flight Dashboard** (`web/index.html`, served automatically on `http://127.0.0.1:8080`).
4. **Read-Only MagisV2 MSP Probe** (`msp_probe.py`) and **Dry-Run Mock Simulator** (`mock_preflight_sim.py`).

## Build

```bash
cd /home/vecrazy/project/drona_av/DronaAv-controller_node
source /opt/ros/jazzy/setup.bash
colcon build --packages-select plutodrone ground_control --symlink-install
source install/setup.bash
```

## Launch

**Single drone:**
```bash
ros2 launch ground_control ground_control.launch.py drone_ids:="[1]"
```

**Four-drone swarm:**
```bash
ros2 launch ground_control ground_control.launch.py drone_ids:="[1,2,3,4]"
```

Open **`http://127.0.0.1:8080`** in your browser to view the live Pre-Flight Validation Matrix, 2D arena / planned trajectory / separation plot, and operator controls (`Spacebar` triggers instant `KILL ALL`).

## Dry-Run Testing Without Physical Drones

```bash
# Terminal 1: Pre-Flight WebSocket & Dashboard
ros2 launch ground_control ground_control.launch.py drone_ids:="[1,2,3,4]"

# Terminal 2: 4-Drone Mock Simulator (fault:= none | low_battery | baro_on | collision | duplicate_uid | i2c_storm | oob_path)
ros2 run ground_control mock_preflight_sim --ros-args -p num_drones:=4 -p fault:=none
```

## WebSocket JSON API (`ws://127.0.0.1:8765`)

### Server → Client
* `preflight_report` (2 Hz): `overall` (`"GO" | "NO_GO"`), `counts`, `blocker_reasons`, `swarm_checks`, `swarm_metrics`, and per-drone check arrays.
* `telemetry_snapshot` (10 Hz): compact drone positions, velocities, setpoints, tracking errors, battery/SoC, active modes, planned paths, and pairwise distances.
* `event_log`: timestamped state transitions, arm/disarm actions, and faults.
* `topics` & `message`: raw ROS 2 topic list & opt-in throttled raw topic stream.

### Client → Server
* `{"op": "run_preflight", "drone_ids": [1,2,3,4]}`
* `{"op": "arm", "drone_ids": [1,2,3,4], "force": false}` *(blocked internally unless `overall == "GO"`)*
* `{"op": "disarm", "drone_ids": [1,2,3,4]}`
* `{"op": "kill_all"}` *(always immediate, zero gating)*
* `{"op": "calibrate_acc", "drone_id": 1}` *(disarmed only; calls `/dN_calibrate_acc`)*
* `{"op": "bench_axis_start", "drone_id": 1}` / `{"op": "bench_axis_confirm", "drone_id": 1, "confirmed": true}`
* `{"op": "set_config", "config": {"drone_ids": [1,2,3,4], "strict_mode": false}}`
* `{"op": "subscribe", "topics": ["/d1_odom"], "max_hz": 10}`
* `{"op": "publish", "topic": "/d1_arm", "msg": {"data": false}}`
