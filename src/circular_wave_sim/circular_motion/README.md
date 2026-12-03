# Formation geometry and fault handling

The Line Wave and Circular Wave planners share slot assignment, odometry monitoring and landing logic. See the [package guide](../README.md) for the physical drone interfaces.

## Check the geometry

From the workspace root with the Python dependencies installed, run the geometry and fault-handling tests.

```bash
python -m pytest src/circular_wave_sim/circular_motion/test_self_healing_circular_swarm.py -q
```

## Find the implementation

| File | Responsibility |
|---|---|
| [unified_healing_swarm.py](unified_healing_swarm.py) | Planner state, formation changes and ROS commands |
| [ring_geometry.py](ring_geometry.py) | Line and ring slot assignments, reconfiguration and landing curves |
| [fault_monitor.py](fault_monitor.py) | Odometry loss and tracking-error detection |
| [aruco_odometry_bridge.py](aruco_odometry_bridge.py) | Camera odometry bridge |

Earlier planner versions are kept alongside these files as `*_baseline.py`. See the [engineering reference](../../../docs/TECHNICAL_DOCUMENTATION.md) for the formation and recovery algorithms.
