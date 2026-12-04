# Documentation

This folder contains **cross-package** documentation and deep dives. Operational commands, parameters, interfaces, and troubleshooting for a single package live in that package's `README.md`.

## Reading order

1. [Root README](../README.md) — clone, build, Wi-Fi, and first flight.
2. [System architecture](system_architecture.md) — how the ROS 2 nodes and MagisV2 firmware share responsibility.
3. [Drone communication and control](drone_communication_and_control.md) — MSP packets, telemetry decoding, RC command path, and known implementation boundaries.
4. [Camera calibration](camera_calibration.md) — ChArUco calibration model, expected results, and real xyz error measurement.
5. [Multi-drone setup](multi_drone_setup.md) — 1–4 drone launches, per-drone interfaces, and verification.

## GCS & Swarm Reference (`docs/gcs/`)

- [Hardware swarm, MSP & Pre-Flight reference](gcs/hardware_swarm_reference.md) — `Primus V5` MSP telemetry, `M5–M8` motor bench interlocks, 2D optical frustum, self-healing FSM, and hardware ROS 2 interfaces.
- [Swarm GCS wire & Web Portal specification](gcs/swarm_gcs_documentation.md) — two-lane localhost WebSocket (`:8765`) + MJPEG (`:8080`) backend, static Web UI (`:5173`), safety interlocks, and telemetry recording.

## Package references

| Package | Status | Purpose | Documentation |
|---|---|---|---|
| `pluto_ros2_package` | Complete | Group of the three Pluto ROS 2 packages | [README](../src/pluto_ros2_package/README.md) |
| `custom_msgs` | Complete | Messages and services | [README](../src/pluto_ros2_package/custom_msgs/README.md) |
| `plutodrone` | Complete | TCP/MSP bridge to MagisV2 | [README](../src/pluto_ros2_package/plutodrone/README.md) |
| `plutoserver` | Complete | Telemetry service, sensor topic, keyboard nodes | [README](../src/pluto_ros2_package/plutoserver/README.md) |
| `camera_calibration` | Complete | ChArUco calibration, V4L2 controls, trajectory error logger | [README](../src/camera_calibration/README.md) |
| `pluto_localization` | Complete | Overhead ArUco localization and floor frame | [README](../src/pluto_localization/README.md) |
| `pluto_trajectory_controller` | Active development | Offboard controller, self-healing swarm planner, and test planners | [README](../src/pluto_trajectory_controller/README.md) |
| `ground_control` | Complete | WebSocket/MJPEG GCS backend, Pre-Flight Validator, and Web Portal | [README](../src/ground_control/README.md) |

## Where should new documentation go?

- **Root `README.md`:** only the shared setup path: prerequisites, build, Wi-Fi table, first run, and links.
- **Package `README.md`:** package-specific interfaces, parameters, launch commands, tests, and troubleshooting.
- **`docs/`:** cross-package architecture, protocol explanations, calibration theory, multi-drone procedures, and validation results.

This keeps the start-up path short while preserving detailed notes next to the code they describe.
