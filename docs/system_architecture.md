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

For each service request, the server also publishes the decoded sensor readings on `/dN_sensor_data`, including the yaw used by the trajectory controller.

### Camera calibration

Before tracking a drone, the `calibrate_camera` executable in `pluto_localization` estimates the camera matrix and lens distortion from chessboard images. It saves both in `camera_calibration.npz`. The localizer loads that file for the camera and capture resolution used during calibration. [Calibration source](../src/pluto_localization/pluto_localization/calibrate_camera.py)

### Localization

During operation, `pluto_localization` detects the drone’s ArUco marker in overhead images. Floor samples establish the origin and floor plane. The node then estimates position and velocity in that frame and publishes them on `/dN_odom`, where `N` is the drone ID. The planner and controller both use this measurement. [Localization guide](../src/pluto_localization/README.md)

### Trajectory generator

The `unified_healing_swarm` node in `circular_wave_sim` generates the Line Wave and Circular Wave formations. It reads each drone’s odometry, assigns a place in the formation, and publishes the desired motion on `/dN_trajectory_setpoint`. When a drone leaves the formation, the generator updates the targets for the remaining drones. [Trajectory generator source](../src/circular_wave_sim/circular_motion/unified_healing_swarm.py)

### Trajectory controller

At 50 Hz, `pluto_trajectory_controller` compares each target with the measured position and velocity. It uses heading from `/dN_sensor_data` to compute roll, pitch, yaw and throttle commands, then publishes them on `/dN_drone_command`. The Pluto bridge forwards these channels to MagisV2. [Controller guide](../src/pluto_trajectory_controller/README.md)

### Ground control

The ground control station (GCS) displays the formation, telemetry, pre-flight checks and overhead video. Its WebSocket bridge carries ROS telemetry and operator commands. A separate HTTP server streams camera images. [Ground control guide](../src/ground_control/README.md)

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

## 6. How the hardware system works together

### During a formation

| Event | Planner response |
|---|---|
| Ready to start | With the start gate enabled, the planner waits in `READY_TO_START` for **Start Swarm**. The portal waits up to 3.5 s for acknowledgement and reports a failure if the command cannot be confirmed. |
| Operator changes speed | The planner ramps to the requested scale over 0.60 s. It accepts 0.25× to 1.50×. The portal offers presets from 0.5× to 1.25×. |
| Two drones move close together | Line Wave checks 3D separation. Circular Wave checks horizontal separation over three planner ticks (60 ms), with a 0.40 m default threshold and a 0.35 m lower limit. Confirmed grounded drones are excluded. |
| One drone lands | In `SINGLE_LAND_HOLD`, the others hold position. After touchdown, the planner assigns new slots. Hardware floor confirmation uses a 0.15 m height threshold and a 0.10 m/s vertical-speed threshold for 0.30 s. |
| A drone drops out | The planner can continue after clearance, enter `GLOBAL_FAILSAFE` for a correlated drop, or wait in `OBSTACLE_HOLD`. In the hold, the operator can confirm the floor is clear or land the remaining drones. |

### What the operator sees

- **Telemetry and commands.** The WebSocket bridge on port `8765` carries planner state and flight-controller status. Each Pluto bridge publishes `/dN_fc_status` at 15 Hz by default. The portal displays `NA` until hardware readings arrive.
- **Camera and pre-flight checks.** The video server on port `8080` streams the overhead view separately. The motor workbench reads MSP motor feedback (104). Its disarmed bench test uses MSP command 214, with a 1300 µs output cap and a 25° tilt guard.
- **Review and controls.** The five Live Graphs tabs export the visible window as a 19-column CSV. The flight recorder exports a 44-column session log. The remote emergency stop stays accessible during the optional 13-step portal walkthrough.

### System flow

For one drone, follow the two controller inputs: where the drone **is** and where it **should be**. Onboard telemetry also returns through the bridge so the controller can use the measured heading.

```mermaid
flowchart TD
    Cal[Camera calibration] -->|Lens parameters| Loc[Localization]
    Cam[Overhead camera] -->|Marker images| Loc
    Loc -->|Measured position and velocity| Ctrl[Trajectory controller]
    Loc -->|Odometry| Gen[Trajectory generator]
    Gen -->|Target position and velocity| Ctrl
    Ctrl -->|RC commands| Bridge[Pluto bridge]
    Bridge -->|MSP over Wi-Fi| FC[MagisV2 and motors]
    FC -->|Onboard telemetry| Bridge
    Bridge -->|Telemetry service| Server[Pluto server]
    Server -->|Heading| Ctrl
    Bridge -->|Flight status| GCS[Ground control]
    GCS -->|Operator commands| Gen
```
