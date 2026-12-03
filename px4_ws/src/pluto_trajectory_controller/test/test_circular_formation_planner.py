import math

import pytest

from pluto_trajectory_controller.circular_formation_planner import (
    CircularFormationPlanner,
)


def _planner_for_setpoint_tests():
    planner = object.__new__(CircularFormationPlanner)
    planner.spawn_positions = {
        "x500_0": (0.0, 0.0, 0.02),
        "x500_1": (0.0, 0.0, 0.02),
    }
    planner.slot_angles = {
        "x500_0": 0.0,
        "x500_1": math.pi,
    }
    planner.center_x = 0.0
    planner.center_y = 0.0
    planner.radius = 1.0
    planner.z_hover = 0.8
    planner.t_lift = 2.0
    planner.t_assemble = 2.0
    planner.wave_amp = 0.2
    planner.wave_period = 4.0
    planner.wave_cycles = 1
    planner.wave_duration = 4.0
    planner.wave_ramp_time = 2.0
    planner.wave_omega = math.pi / 2.0
    planner.rotation_cycles = 1
    return planner


def test_circle_assembles_then_rotates_with_travelling_vertical_wave():
    planner = _planner_for_setpoint_tests()

    assembly_position, _, assembly_phase = planner._compute_setpoint("x500_0", 3.0)
    assert assembly_phase == "ASSEMBLE_CIRCLE"
    assert assembly_position == pytest.approx((0.5, 0.0, 0.8))

    first_position, first_velocity, phase = planner._compute_setpoint("x500_0", 6.0)
    second_position, second_velocity, _ = planner._compute_setpoint("x500_1", 6.0)
    assert phase == "ROTATE_WITH_WAVE"
    assert first_position == pytest.approx((-1.0, 0.0, 0.8))
    assert second_position == pytest.approx((1.0, 0.0, 0.8))
    assert first_velocity[1] < 0.0
    assert second_velocity[1] > 0.0
    assert first_velocity[2] == pytest.approx(-second_velocity[2])
    assert first_velocity[2] != 0.0

    hold_position, hold_velocity, hold_phase = planner._compute_setpoint(
        "x500_0", 9.0
    )
    assert hold_phase == "HOLD_CIRCLE"
    assert hold_position == pytest.approx((1.0, 0.0, 0.8))
    assert hold_velocity == (0.0, 0.0, 0.0)
