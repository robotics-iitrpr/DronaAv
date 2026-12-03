import math

import pytest

from pluto_trajectory_controller.concyclicity_monitor_node import (
    horizontal_circle_residuals,
    vehicle_names,
)


def test_circle_residuals_are_zero_for_points_on_a_circle():
    points = ((2.0, 3.0), (1.0, 4.0), (0.0, 3.0), (1.0, 2.0))

    assert horizontal_circle_residuals(points) == pytest.approx(
        (0.0, 0.0, 0.0, 0.0), abs=1e-12
    )


def test_circle_residuals_detect_a_drone_outside_the_circle():
    points = ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -2.0))
    residuals = horizontal_circle_residuals(points)

    assert residuals[3] > 0.0
    rms = math.sqrt(
        sum(value * value for value in residuals) / len(points)
    )
    assert rms > 0.0


def test_circle_fit_rejects_collinear_positions():
    with pytest.raises(ValueError, match="stable circle"):
        horizontal_circle_residuals(
            ((-2.0, 0.0), (-1.0, 0.0), (1.0, 0.0), (2.0, 0.0))
        )


def test_vehicle_names_builds_requested_consecutive_range():
    assert vehicle_names(4, 1) == (
        "x500_1",
        "x500_2",
        "x500_3",
        "x500_4",
    )


@pytest.mark.parametrize(
    ("num_drones", "start_id", "message"),
    [(3, 0, "num_drones"), (4, -1, "start_id")],
)
def test_vehicle_names_rejects_invalid_range(num_drones, start_id, message):
    with pytest.raises(ValueError, match=message):
        vehicle_names(num_drones, start_id)


def test_circle_fit_rejects_non_finite_coordinates():
    with pytest.raises(ValueError, match="finite"):
        horizontal_circle_residuals(
            ((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (math.nan, -1.0))
        )
