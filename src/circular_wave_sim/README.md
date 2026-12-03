# Swarm formation planner

The planner generates Line Wave and Circular Wave setpoints. For physical Pluto drones, the localization input for drone 1 is `/d1_odom` and the trajectory output is `/d1_trajectory_setpoint`. Each additional drone uses its own ID.

## Check the inputs

Follow the [hardware setup](../../README.md) and [overhead localization guide](../pluto_localization/README.md). In a sourced ROS terminal, check the odometry for each drone you intend to use.

```bash
ros2 topic echo /d1_odom --once
```

Check that the reported position matches the drone's location in the calibrated floor frame. The [trajectory controller](../pluto_trajectory_controller/README.md) consumes the planner's setpoints.

## Inspect a running planner

```bash
ros2 topic echo /swarm/state --once
ros2 topic info /d1_trajectory_setpoint
```

For source files and geometry checks, see the [planner module guide](circular_motion/README.md).
