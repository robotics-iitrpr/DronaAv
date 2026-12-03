import math

import pytest

from pluto_trajectory_controller.collinearity_monitor_node import (
    horizontal_collinearity_deviations,
    vehicle_names,
)


def test_horizontal_collinearity_is_zero_for_a_rotated_line():
    points = ((1.0, 2.0), (2.0, 4.0), (3.0, 6.0), (4.0, 8.0))

    assert horizontal_collinearity_deviations(points) == pytest.approx(
        (0.0, 0.0, 0.0, 0.0), abs=1e-12
    )


def test_horizontal_collinearity_reports_nonzero_error_for_off_line_drone():
    points = ((0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.0, 1.0))
    deviations = horizontal_collinearity_deviations(points)

    assert deviations[2] > 0.0
    rms = math.sqrt(
        sum(value * value for value in deviations) / len(points)
    )
    assert rms > 0.0


def test_vehicle_names_builds_requested_consecutive_range():
    assert vehicle_names(3, 2) == ("x500_2", "x500_3", "x500_4")


@pytest.mark.parametrize(
    ("num_drones", "start_id", "message"),
    [(1, 0, "num_drones"), (2, -1, "start_id")],
)
def test_vehicle_names_rejects_invalid_range(num_drones, start_id, message):
    with pytest.raises(ValueError, match=message):
        vehicle_names(num_drones, start_id)


def test_collinearity_rejects_non_finite_coordinates():
    with pytest.raises(ValueError, match="finite"):
        horizontal_collinearity_deviations(((0.0, 0.0), (math.nan, 1.0)))
