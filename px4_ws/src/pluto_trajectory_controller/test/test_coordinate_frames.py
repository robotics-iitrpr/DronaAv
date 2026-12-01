import math

import pytest

from pluto_trajectory_controller.coordinate_frames import (
    acceleration_enu_to_px4_attitude,
)


def test_hover_maps_to_identity_attitude_and_hover_thrust():
    quaternion, thrust_ratio = acceleration_enu_to_px4_attitude((0.0, 0.0, 0.0), 0.0)

    assert quaternion == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert thrust_ratio == pytest.approx(1.0)


def test_yaw_is_preserved_in_px4_ned_quaternion():
    quaternion, thrust_ratio = acceleration_enu_to_px4_attitude(
        (0.0, 0.0, 0.0), math.pi / 2.0
    )

    assert quaternion == pytest.approx(
        (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
    )
    assert thrust_ratio == pytest.approx(1.0)


def test_vertical_acceleration_changes_thrust_without_changing_attitude():
    quaternion, thrust_ratio = acceleration_enu_to_px4_attitude(
        (0.0, 0.0, 1.0), 0.0
    )

    assert quaternion == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert thrust_ratio == pytest.approx(10.81 / 9.81)


def test_northward_acceleration_tilts_thrust_toward_north_in_ned():
    acceleration = (0.0, 1.0, 0.0)
    quaternion, thrust_ratio = acceleration_enu_to_px4_attitude(acceleration, 0.0)
    w, x, y, z = quaternion
    body_z_ned = (
        2.0 * (x * z + w * y),
        2.0 * (y * z - w * x),
        1.0 - 2.0 * (x * x + y * y),
    )
    thrust_direction = tuple(-value for value in body_z_ned)
    expected_norm = math.sqrt(1.0 + 9.81**2)

    assert thrust_direction == pytest.approx(
        (1.0 / expected_norm, 0.0, -9.81 / expected_norm)
    )
    assert thrust_ratio == pytest.approx(expected_norm / 9.81)


def test_free_fall_thrust_vector_is_rejected():
    with pytest.raises(ValueError, match="no thrust"):
        acceleration_enu_to_px4_attitude((0.0, 0.0, -9.81), 0.0)
