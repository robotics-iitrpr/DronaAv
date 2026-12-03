import pytest

from pluto_trajectory_controller.trajectory_path_monitor_node import (
    vehicle_names,
)


def test_vehicle_names_builds_requested_consecutive_range():
    assert vehicle_names(4, 2) == (
        "x500_2",
        "x500_3",
        "x500_4",
        "x500_5",
    )


@pytest.mark.parametrize(
    ("num_drones", "start_id", "message"),
    [(0, 0, "num_drones"), (4, -1, "start_id")],
)
def test_vehicle_names_rejects_invalid_range(num_drones, start_id, message):
    with pytest.raises(ValueError, match=message):
        vehicle_names(num_drones, start_id)
