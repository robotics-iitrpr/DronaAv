"""Pure calculations for aggregate trajectory metrics."""

import math
from dataclasses import dataclass
from typing import Mapping, Tuple

Vector3 = Tuple[float, float, float]


def vehicle_names(num_drones: int, start_id: int = 0) -> Tuple[str, ...]:
    """Create consecutive camera-world vehicle names."""
    if num_drones < 2:
        raise ValueError("num_drones must be at least 2")
    if start_id < 0:
        raise ValueError("start_id must not be negative")
    return tuple(
        f"x500_{drone_id}"
        for drone_id in range(start_id, start_id + num_drones)
    )


def _distance(first: Vector3, second: Vector3) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))


@dataclass(frozen=True)
class SampleMetrics:
    mean_formation_error: float
    maximum_formation_error: float
    mean_positional_error: float
    maximum_positional_error: float
    minimum_inter_drone_distance: float


def calculate_sample_metrics(
    names: Tuple[str, ...],
    desired: Mapping[str, Vector3],
    measured: Mapping[str, Vector3],
    positional_vehicle: str = "x500_0",
) -> SampleMetrics:
    """Calculate the requested errors for one synchronized swarm sample."""
    positional_error = _distance(
        desired[positional_vehicle], measured[positional_vehicle]
    )
    formation_errors = [
        _distance(
            (
                measured[first][0] - measured[second][0],
                measured[first][1] - measured[second][1],
                measured[first][2] - measured[second][2],
            ),
            (
                desired[first][0] - desired[second][0],
                desired[first][1] - desired[second][1],
                desired[first][2] - desired[second][2],
            ),
        )
        for index, first in enumerate(names)
        for second in names[index + 1 :]
    ]
    distances = [
        _distance(measured[first], measured[second])
        for index, first in enumerate(names)
        for second in names[index + 1 :]
    ]
    return SampleMetrics(
        mean_formation_error=sum(formation_errors) / len(formation_errors),
        maximum_formation_error=max(formation_errors),
        mean_positional_error=positional_error,
        maximum_positional_error=positional_error,
        minimum_inter_drone_distance=min(distances),
    )
