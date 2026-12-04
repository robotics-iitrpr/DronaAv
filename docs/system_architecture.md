# System Architecture

## 1. System Overview

DronaAv connects a ROS 2 computer to a Drona Aviation Pluto quadrotor running MagisV2 firmware. Communication between the ROS 2 computer and the flight controller takes place over a network socket using the MultiWii Serial Protocol (MSP).

The system is organised around three primary responsibilities:

1. **Command Generation:** ROS 2 nodes generate manual or autopilot RC channel values.
2. **Drone Communication:** The `plutodrone` package converts RC values into MSP packets, transmits them to the flight controller, and receives and decodes MSP telemetry.
3. **Telemetry and Operator Interface:** ROS 2 messages and services connect the drone node, keyboard interface, service server, trajectory controller, and ground control station.

The flight controller remains responsible for real-time attitude stabilisation, motor control, and firmware-level safety checks.

---

## 2. Software Architecture and Components

The software architecture is divided into communication interfaces, drone control, localisation, trajectory generation, trajectory control, and ground control.

### 2.1 ROS 2 Message Interfaces – `custom_msgs`

The `custom_msgs` package defines the ROS 2 interfaces used for communication between system components.

| Interface | Description |
|---|---|
| `PlutoMsg.msg` | Manual command message containing roll, pitch, yaw, throttle, four auxiliary channels, command type, trim values, and the autopilot flag. |
| `PlutoMsgAP.msg` | Autopilot command message containing roll, pitch, yaw, throttle, command type, and Pluto index. |
| `PlutoPilot.srv` | Service interface carrying attitude, IMU, altitude, battery, and RSSI fields in its request, and eight RC/auxiliary channel values in its response. |

### 2.2 Drone Communication – `plutodrone`

The `plutodrone` package implements the communication interface between ROS 2 and the Pluto flight controller.

| File | Responsibility |
|---|---|
| `PlutoNode.py` | Main ROS 2 node responsible for command subscriptions, service client communication, worker threads, and periodic MSP requests and transmission. |
| `Communication.py` | Reads the socket byte stream, identifies MSP frame boundaries, validates packet checksums, and forwards valid packets to the protocol decoder. |
| `Protocol.py` | Decodes incoming MSP payloads, maintains telemetry values, and constructs outgoing MSP packets. |
| `Common.py` | Contains common network configuration and socket communication utilities. |
| `pluto_config_wifi.py` | Utility for configuring the Pluto's Wi-Fi connection. |

### 2.3 Service and Keyboard Interface – `plutoserver`

The `plutoserver` package provides the ROS 2 service interface and keyboard-based command handling.

Its primary components include:

- **`PlutoServer.py`:** Implements the `pluto_service` ROS 2 service server. It logs telemetry fields received from `plutonode` and currently sets `rc_aux1` to `1800` in its response.
- **`key_command.py`, `key_handling.py`, and related input modules:** Handle keyboard command generation and processing.

For every service request, the server also publishes decoded sensor readings on `/dN_sensor_data`, including the yaw measurement used by the trajectory controller.

### 2.4 Camera Calibration – `pluto_localization`

Before drone tracking begins, the `calibrate_camera` executable estimates the camera matrix and lens distortion parameters using chessboard images.

The calibration results are saved in `camera_calibration.npz`. The localisation node subsequently loads this file for the camera and capture resolution used during calibration.

**Implementation reference:** [Camera Calibration Source](../src/pluto_localization/pluto_localization/calibrate_camera.py)

### 2.5 Drone Localisation – `pluto_localization`

During operation, `pluto_localization` detects the drone's ArUco marker in overhead camera images.

Floor samples establish the coordinate origin and floor plane. Using these references, the node estimates the drone's position and velocity in the established coordinate frame.

The resulting measurements are published on `/dN_odom`, where `N` represents the drone ID. Both the trajectory generator and trajectory controller use these measurements.

**Implementation reference:** [Localisation Guide](../src/pluto_localization/README.md)

### 2.6 Trajectory Generation – `circular_wave_sim`

The `unified_healing_swarm` node in `circular_wave_sim` generates the Line Wave and Circular Wave formations.

Its responsibilities include:

- Reading the odometry of individual drones.
- Assigning formation positions to each drone.
- Generating desired position and velocity setpoints.
- Publishing targets on `/dN_trajectory_setpoint`.
- Updating the formation targets when a drone leaves the formation.

**Implementation reference:** [Trajectory Generator Source](../src/circular_wave_sim/circular_motion/unified_healing_swarm.py)

### 2.7 Trajectory Control – `pluto_trajectory_controller`

The `pluto_trajectory_controller` operates at 50 Hz and compares the desired trajectory with the measured position and velocity of each drone.

It also uses heading information received through `/dN_sensor_data` to calculate the required roll, pitch, yaw, and throttle commands.

The resulting RC commands are published on `/dN_drone_command` and forwarded to the MagisV2 flight controller through the Pluto communication bridge.

**Implementation reference:** [Trajectory Controller Guide](../src/pluto_trajectory_controller/README.md)

### 2.8 Ground Control Station (GCS)

The Ground Control Station provides the operator-facing interface for monitoring and controlling the swarm.

Its primary capabilities include:

- Formation visualisation.
- Live telemetry monitoring.
- Pre-flight checks.
- Overhead camera video streaming.
- Operator command handling.

The WebSocket bridge handles ROS telemetry and operator commands, while a separate HTTP server streams camera images.

**Implementation reference:** [Ground Control Guide](../src/ground_control/README.md)

---

## 3. End-to-End Communication Architecture

Communication within DronaAv consists of two primary data paths:

1. **Telemetry Path:** Flight controller to ROS 2.
2. **Command Path:** ROS 2 to flight controller.

### 3.1 Telemetry Pipeline: Flight Controller to ROS 2

The telemetry pipeline begins with MSP responses generated by the MagisV2 flight controller.

These responses are received over the network socket, decoded by the communication and protocol modules, and passed to the ROS 2 service interface.

**Telemetry processing sequence:**

```text
MagisV2 Flight Controller
          |
          | MSP telemetry responses
          v
Network Socket (TCP)
          |
          v
Communication.py
  - Reads incoming bytes
  - Identifies MSP frame boundaries
  - Checks packet checksum
          |
          v
Protocol.py
  - Identifies MSP command ID
  - Decodes payload fields
  - Updates telemetry values
          |
          v
PlutoNode.py
  - Reads Protocol.returnData()
  - Fills PlutoPilot service request
          |
          v
pluto_service
          |
          v
PlutoServer.py
  - Receives service request
  - Logs telemetry
  - Returns current response fields
```

#### 3.1.1 Telemetry Parameters

The `Protocol.py` module decodes the following MSP telemetry information:

| MSP Command | Telemetry Parameters |
|---|---|
| `MSP_ATTITUDE` | Roll, pitch, and yaw. |
| `MSP_RAW_IMU` | Accelerometer, gyroscope, and magnetometer samples. |
| `MSP_ALTITUDE` | Altitude and vertical speed (vario). |
| `MSP_ANALOG` | Battery voltage, current, consumed capacity, remaining capacity, state of charge, and battery warning. |
| `MSP_RC` | RC channel values. |

#### 3.1.2 Telemetry Interface Limitations

The current `returnData()` tuple passes attitude, battery, RSSI, IMU axes, altitude, and RC/auxiliary values to `PlutoNode.py`.

Although `Protocol.py` internally decodes vertical speed, current, capacity, state-of-charge, and battery-warning fields, these additional values are not currently included in `returnData()` or the `PlutoPilot.srv` definition.

**RSSI limitation:** The current analog decoder sets RSSI to `0`. Therefore, the RSSI field in the service request must not be interpreted as a live signal-strength measurement.

### 3.2 Command Pipeline: ROS 2 to Flight Controller

The command pipeline carries manual or autopilot RC channel values from ROS 2 command sources to the MagisV2 flight controller.

**Command processing sequence:**

```text
Keyboard / ROS 2 Command Source
          |
          +---- /drone_command
          |       (PlutoMsg)
          |
          +---- /drone_ap_command
                  (PlutoMsgAP)
                         |
                         v
                   PlutoNode.py
                         |
                RC Channel Selection /
                  Command Handling
                         |
                         v
                Protocol.py
                 Packet Builder
                         |
                    MSP_SET_RAW_RC
                         |
                         v
                  Network Socket
                         |
                         v
               MagisV2 Flight Controller
                         |
                Firmware Control Pipeline
                         |
                         v
                    Motor Outputs
```

`PlutoNode.py` maintains separate manual and autopilot RC channel values.

Its write loop transmits the selected eight-channel RC array and periodically requests telemetry.

The write-loop sleep interval is approximately 22 ms, corresponding to a nominal transmission rate of approximately 45 Hz.

#### 3.2.1 Autopilot Command Handling

The autopilot blending implementation is present in `PlutoNode.py`. However, the command callback in the current implementation does not update `self.is_auto_pilot_on` using the message's `is_auto_pilot_on` field.

Consequently, autopilot blending is not documented as confirmed active behaviour in the current implementation.

---

## 4. Responsibility Distribution: ROS 2 and MagisV2

The system follows a distributed control architecture in which high-level command generation and swarm coordination are performed by the ROS 2 computer, while low-level flight stabilisation and motor control remain on the flight controller.

| Function | ROS 2 Computer | MagisV2 Firmware |
|---|---|---|
| Network connection | Opens and manages the socket connection. | Responds to MSP communication. |
| RC command source | Receives manual/autopilot channel messages and sends RC values. | Interprets the received RC channels. |
| Attitude telemetry | Requests and decodes reported attitude values. | Estimates and reports the attitude. |
| IMU telemetry | Decodes raw accelerometer, gyroscope, and magnetometer fields. | Samples and prepares sensor data for MSP responses. |
| Stabilisation | Does not implement the flight controller's inner stabilisation loop. | Runs the flight-control and stabilisation logic. |
| Motor mixing/output | Does not directly perform the flight controller's motor-output loop. | Mixes control outputs and drives the motors. |
| Crash/safety handling | Does not replace firmware safety checks. | Applies arming, flight-mode, crash-detection, and disarm logic. |

---

## 5. Implementation Boundaries and Considerations

The following implementation details are important when interpreting the system architecture and its current capabilities.

1. **RC Command Interface:** The ROS 2 node exchanges RC channel values. The flight controller determines how these channels affect the aircraft.

2. **Attitude Measurement:** Roll, pitch, and yaw values received by ROS 2 are telemetry reported by MagisV2, not an independent ROS-side attitude estimate.

3. **Service Server Functionality:** The service server currently logs telemetry and returns a fixed auxiliary-channel value. It does not currently implement a closed-loop autonomy algorithm.

4. **Additional Telemetry Fields:** Battery and vertical-speed fields decoded internally by `Protocol.py` are not yet exposed through the current service interface.

5. **Keyboard Launch Configuration:** The keyboard launch file must return its `LaunchDescription` object using `return ld` for the launch system to use it.

---

## 6. Hardware Integration and Swarm Operation

This section describes how the software architecture interacts with the physical drones, overhead camera, communication infrastructure, and operator interface during swarm operation.

### 6.1 Formation Operation and Planner Behaviour

The trajectory planner manages formation execution, speed adjustments, inter-drone separation, landing transitions, and drone dropouts.

| Event | Planner Response |
|---|---|
| Ready to start | With the start gate enabled, the planner waits in `READY_TO_START` for **Start Swarm**. The portal waits up to 3.5 s for acknowledgement and reports a failure if the command cannot be confirmed. |
| Operator changes speed | The planner ramps to the requested scale over 0.60 s. It accepts 0.25× to 1.50×. The portal offers presets from 0.5× to 1.25×. |
| Two drones move close together | Line Wave checks 3D separation. Circular Wave checks horizontal separation over three planner ticks (60 ms), with a 0.40 m default threshold and a 0.35 m lower limit. Confirmed grounded drones are excluded. |
| One drone lands | In `SINGLE_LAND_HOLD`, the remaining drones hold position. After touchdown, the planner assigns new slots. Hardware floor confirmation uses a 0.15 m height threshold and a 0.10 m/s vertical-speed threshold for 0.30 s. |
| A drone drops out | The planner can continue after clearance, enter `GLOBAL_FAILSAFE` for a correlated drop, or wait in `OBSTACLE_HOLD`. In the hold, the operator can confirm the floor is clear or land the remaining drones. |

### 6.2 Ground Control Station: Operator Monitoring and Interaction

The Ground Control Station provides the operator with telemetry, camera feedback, pre-flight checks, and flight-control interfaces.

#### 6.2.1 Telemetry and Command Communication

- The WebSocket bridge operates on port `8765` and carries planner state and flight-controller status.
- Each Pluto bridge publishes `/dN_fc_status` at a default frequency of 15 Hz.
- The portal displays `NA` until hardware readings arrive.

#### 6.2.2 Camera and Pre-flight Checks

- The video server operates on port `8080` and streams the overhead camera view separately.
- The motor workbench reads MSP motor feedback (`104`).
- Its disarmed bench test uses MSP command `214`, with a 1300 µs output cap and a 25° tilt guard.

#### 6.2.3 Monitoring, Data Export, and Emergency Controls

- The five Live Graphs tabs export the visible window as a 19-column CSV.
- The flight recorder exports a 44-column session log.
- The remote emergency stop remains accessible during the optional 13-step portal walkthrough.

### 6.3 Integrated System Data Flow

For an individual drone, the control architecture relies on two primary inputs:

- **Measured State:** Where the drone currently is, obtained through overhead-camera localisation.
- **Desired State:** Where the drone should be, generated by the trajectory planner.

The trajectory controller compares these inputs to calculate the required RC commands. Additionally, onboard telemetry returns through the Pluto communication bridge, allowing the controller to incorporate the measured heading.

The following diagram illustrates the interaction between camera calibration, localisation, trajectory generation, trajectory control, flight-controller communication, and the Ground Control Station.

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

---

## 7. System Architecture Summary

DronaAv integrates ROS 2, overhead-camera localisation, trajectory planning, trajectory control, network-based MSP communication, and MagisV2 firmware into a unified multi-drone control architecture.

The ROS 2 computer is responsible for high-level autonomy, trajectory generation, command computation, telemetry handling, and operator interaction. The MagisV2 flight controller executes the received RC commands through its onboard stabilisation and motor-control pipeline.

This separation allows the system to coordinate multiple drones while retaining the flight controller's responsibility for low-level flight execution and firmware safety.
