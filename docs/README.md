# Documentation

This folder contains **cross-package** documentation and deep dives. Operational commands, parameters, interfaces, and troubleshooting for a single package live in that package's `README.md`.

## Reading order

1. [Root README](../README.md) — clone, build, Wi‑Fi setup, and first run of the full software stack.
2. [System architecture](system_architecture.md) — how every ROS 2 package and the MagisV2 firmware share responsibility, plus the end‑to‑end data flow. **All packages are summarized here in brief; details live in each package's `README.md`.**
3. [Drone communication and control](drone_communication_and_control.md) — MSP packets, telemetry decoding, RC command path, and known implementation boundaries.
4. [Four‑drone Wi‑Fi setup](four_drone_configuration.md) — multi‑drone STA IP mapping and `/d1..d4` hardware bring‑up.
5. [Swarm GCS wire & UI specification](swarm_gcs_documentation.md) — two‑lane localhost backend, web portal state machines, and the interactive walkthrough.
6. [Technical documentation](TECHNICAL_DOCUMENTATION.md) — complete mathematical & systems reference (9 chapters).
7. [Tech doc notes](TECH_DOC_NOTES.md) — supplementary engineering notes.

## Package references

| Package | Status | Purpose | Documentation |
|---|---|---|---|
| `pluto_ros2_package` | Complete | Group of `custom_msgs`, `plutodrone`, `plutoserver` | [README](../src/pluto_ros2_package/README.md) |
| `custom_msgs` | Complete | ROS 2 messages & services | [README](../src/pluto_ros2_package/custom_msgs/README.md) |
| `plutodrone` | Complete | TCP/MSP bridge to MagisV2 | [README](../src/pluto_ros2_package/plutodrone/README.md) |
| `plutoserver` | Complete | Telemetry service, `/dN_sensor_data`, keyboard nodes | [README](../src/pluto_ros2_package/plutoserver/README.md) |
| `pluto_localization` | Complete | Overhead ArUco localization & floor frame | [README](../src/pluto_localization/README.md) |
| `pluto_trajectory_controller` | Complete | Offboard cascaded trajectory controller | [README](../src/pluto_trajectory_controller/README.md) |
| `circular_wave_sim` | Complete | Line Wave and Circular Wave planner, ArUco odometry | [README](../src/circular_wave_sim/README.md) |
| `ground_control` | Complete | Two‑lane GCS backend, Pre‑Flight Validator, offline web portal | [README](../src/ground_control/README.md) |

## Where should new documentation go?

- **Root `README.md`:** only the shared setup path: prerequisites, build, Wi‑Fi, first run, and links.
- **Package `README.md`:** package‑specific interfaces, parameters, launch commands, tests, and troubleshooting.
- **`docs/`:** cross‑package architecture, protocol explanations, calibration theory, multi‑drone procedures, and validation results.

This keeps the start‑up path short while preserving detailed notes next to the code they describe.
