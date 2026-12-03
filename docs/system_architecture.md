# System Architecture

## 1. Overview

DronaAv connects a ROS 2 computer to a Drona Aviation Pluto quadrotor running MagisV2 firmware. The computer communicates with the flight controller over a network socket using the MultiWii Serial Protocol (MSP).

The system has three main responsibilities:

1. **Command input:** ROS 2 nodes produce manual or autopilot RC channel values.
2. **Drone communication:** the `plutodrone` package converts those values into MSP packets and sends them to the flight controller. It also receives and decodes MSP telemetry.
3. **Telemetry service and keyboard interface:** ROS 2 messages and a service provide interfaces between the drone node, keyboard nodes, and the service server.

The flight controller remains responsible for real-time stabilization, motor control, and firmware safety checks.

## 2. Main software components

### `custom_msgs`

Defines the ROS 2 interfaces used by the system:

- `PlutoMsg.msg`: manual command message, including roll, pitch, yaw, throttle, four auxiliary channels, command type, trim values, and the autopilot flag.
- `PlutoMsgAP.msg`: autopilot command message containing roll, pitch, yaw, throttle, command type, and Pluto index.
- `PlutoPilot.srv`: service interface that carries attitude, IMU, altitude, battery, and RSSI fields in its request and eight RC/auxiliary channel values in its response.

### `plutodrone`

This package contains the drone-side ROS 2 interface.

| File | Responsibility |
|---|---|
| `PlutoNode.py` | ROS 2 node, command subscriptions, service client, worker threads, and periodic MSP requests/transmission. |
| `Communication.py` | Reads the socket byte stream, recognizes MSP frames, checks packet checksums, and passes valid packets to the protocol decoder. |
| `Protocol.py` | Decodes incoming MSP payloads, maintains telemetry values, and constructs outgoing MSP packets. |
| `Common.py` | Holds common network configuration and socket communication utilities. |
| `pluto_config_wifi.py` | Utility for configuring the Pluto's Wi-Fi connection. |

### `plutoserver`

This package contains:

- `PlutoServer.py`: ROS 2 service server for `pluto_service`. It logs the telemetry fields received from `plutonode` and currently sets `rc_aux1` to `1800` in its response.
- `key_command.py`, `key_handling.py`, and related input modules: keyboard command generation and handling.

The service server's current implementation is a basic telemetry receiver/logging endpoint. It should not be described as a complete autonomous controller.

## 3. End-to-end data flow

### Telemetry: flight controller to ROS 2

```text
MagisV2 flight controller
        |
        | MSP telemetry responses
        v
Network socket (TCP)
        |
        v
Communication.py
  - reads incoming bytes
  - identifies MSP frame boundaries
  - checks checksum
        |
        v
Protocol.py
  - identifies MSP command ID
  - decodes payload fields
  - updates telemetry values
        |
        v
PlutoNode.py
  - reads Protocol.returnData()
  - fills PlutoPilot service request
        |
        v
pluto_service
        |
        v
PlutoServer.py
  - receives request
  - logs telemetry
  - returns current response fields
```

The telemetry values decoded by `Protocol.py` include:

- Roll, pitch, and yaw from `MSP_ATTITUDE`.
- Accelerometer, gyroscope, and magnetometer samples from `MSP_RAW_IMU`.
- Altitude and vertical speed (vario) from `MSP_ALTITUDE`.
- Battery voltage, current, consumed capacity, remaining capacity, state of charge, and warning from `MSP_ANALOG`.
- RC channel values from `MSP_RC`.

The current `returnData()` tuple passes attitude, battery, RSSI, IMU axes, altitude, and RC/auxiliary values to `PlutoNode.py`. Although `Protocol.py` decodes vario, current, capacity, state-of-charge, and battery-warning fields, those additional values are not currently included in `returnData()` or the `PlutoPilot.srv` definition.

The current analog decoder sets RSSI to `0`; therefore the RSSI field in the service request should not be interpreted as a live signal-strength measurement.

### Commands: ROS 2 to flight controller

```text
Keyboard / ROS 2 command source
        |
        +---- /drone_command  (PlutoMsg)
        |
        +---- /drone_ap_command (PlutoMsgAP)
                       |
                       v
                 PlutoNode.py
                       |
             RC channel selection/
                 command handling
                       |
                       v
              Protocol.py packet builder
                       |
                MSP_SET_RAW_RC
                       |
                       v
                Network socket
                       |
                       v
              MagisV2 flight controller
                       |
             firmware control pipeline
                       |
                 motor outputs
```

`PlutoNode.py` maintains the manual RC channels and autopilot RC channels. Its write loop transmits the selected eight-channel RC array and requests telemetry. The write-loop sleep interval is approximately 22 ms, corresponding to a nominal rate of about 45 Hz.

The autopilot blending code is present in `PlutoNode.py`, but the command callback shown in the current implementation does not update `self.is_auto_pilot_on` from the message's `is_auto_pilot_on` field. Consequently, the documentation does not treat autopilot blending as confirmed active behaviour.

## 4. Responsibility split: ROS 2 and MagisV2

| Function | ROS 2 computer | MagisV2 firmware |
|---|---|---|
| Network connection | Opens and manages the socket connection. | Responds to MSP communication. |
| RC command source | Receives manual/autopilot channel messages and sends RC values. | Interprets the received RC channels. |
| Attitude telemetry | Requests and decodes the reported attitude values. | Estimates and reports the attitude. |
| IMU telemetry | Decodes the raw accelerometer, gyroscope, and magnetometer fields. | Samples and prepares sensor data for MSP responses. |
| Stabilization | Does not implement the flight controller's inner stabilization loop. | Runs the flight-control and stabilization logic. |
| Motor mixing/output | Does not directly perform the flight controller's motor-output loop. | Mixes control outputs and drives the motors. |
| Crash/safety handling | Does not replace firmware safety checks. | Applies arming, flight-mode, crash-detection, and disarm logic. |

## 5. Important implementation boundaries

- The ROS 2 node exchanges RC channel values; the flight controller determines how those channels affect the aircraft.
- The roll/pitch/yaw values in ROS 2 are telemetry reported by MagisV2, not an independent ROS-side attitude estimate.
- The service server currently logs telemetry and returns a fixed auxiliary-channel value. It is not currently implementing a closed-loop autonomy algorithm.
- Extra battery and vertical-speed fields decoded internally by `Protocol.py` are not yet exposed through the current service interface.
- The keyboard launch file should return its `LaunchDescription` object (`return ld`) for the launch system to use it.

---

## 6. Unified `18`-State Planner, Pure-Hardware Interlocks & GCS Synchronization (`HEAD`)

On the latest integration baseline, the four-layer architecture incorporates full-stack edge-case hardening across both Gazebo simulation and Pluto hardware pipelines:

- **Planner & Safety Determinism (`unified_healing_swarm.py` @ `50 Hz`):**
  - Upgrades from `15` to **`18` FSM states**, adding `READY_TO_START` (`wait_for_start_cmd:=true`), `SINGLE_LAND_HOLD` (individual `LAND_DRONE` pause + survivor contraction), and **3-branch `KILL_AND_CLEAR`** (`Auto-Continue`, `GLOBAL_FAILSAFE` on correlated drop, and `OBSTACLE_HOLD` requiring explicit operator `CONFIRM_FLOOR_CLEAR` or `LAND_ALL`).
  - Supports dynamic mid-wave `SET_SPEED` (`[0.25, 1.50]`, `0.60 s` ramp) and differentiates separation metrics by active choreography: **`2D XY`** planar guard (`d_safe_xy = 0.40 m`, floor clamp `0.35 m`, `3-tick / 60 ms` debounce) for Circular Wave vs. **`3D` Euclidean** for Line Wave, excluding `confirmed_grounded_drones`.
  - Tightens mode-auto floor persistence (`floor_z_threshold / floor_vz_threshold / floor_confirm_sec`) to **`0.12 m / 0.08 m/s / 0.25 s` (sim)** and **`0.15 m / 0.10 m/s / 0.30 s` (hardware)**.
- **Two-Lane Bridge & Hardware FC Plane:**
  - `websocket_server.py` (`ws://127.0.0.1:8765`, `MAX_DRAIN_PER_TICK = 512`, `IDLE_SPIN_SLEEP_SEC = 0.002`) pairs with zero-reencode MJPEG `video_server.py` (`http://127.0.0.1:8080`, `16:9` / `4:3`, `80°` HFOV).
  - Physical Pluto nodes expose `/d{id}_fc_status` (`15 Hz`), `MSP_MOTOR (104)`, and disarmed-only `MSP_SET_MOTOR (214)` bench testing (`<= 1300 us` backend cap, `<= 25°` tilt guard).
- **Web Portal & Walkthrough Synchronization:** Adds `Start Swarm` `3.5 s` watchdog (`6` explicit failure banners), Speed pills (`0.5x..1.25x`), strict `NA` pure-hardware formatting (`fmtNum`), 5-tab Live Graphs (`19`-col CSV), `44`-column full-flight CSV logging, and the opt-in Mock-only **13-step** Interactive Walkthrough spanning **28 unique `data-tour` anchor IDs** (`29` JSX sites) with permanently unshielded `REMOTE E-STOP`.
