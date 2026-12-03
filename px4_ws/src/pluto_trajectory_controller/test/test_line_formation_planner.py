import pytest

from pluto_trajectory_controller.line_formation_planner import LineFormationPlanner


class _Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _planner_for_setpoint_tests():
    planner = object.__new__(LineFormationPlanner)
    planner.spawn_positions = {
        "x500_0": (1.0, -1.0, 0.02),
    }
    planner.line_targets = {
        "x500_0": (0.0, 0.0, 0.8),
    }
    planner.z_hover = 0.8
    planner.t_lift = 2.0
    planner.t_assemble = 2.0
    planner.t_move = 4.0
    planner.move_duration = 4.0
    planner.move_distance = 2.0
    planner.wave_amp = 0.2
    planner.wave_duration = 4.0
    planner.wave_ramp_time = 2.0
    planner.wave_omega = 2.0 * 3.141592653589793 / 4.0
    planner.line_order = ["x500_0"]
    return planner


def test_planner_requests_arming_once_for_each_unarmed_vehicle():
    planner = object.__new__(LineFormationPlanner)
    planner.vehicle_names = ["x500_0", "x500_1"]
    planner.armed = {"x500_0": False, "x500_1": False}
    planner.arm_request_sent = {"x500_0": False, "x500_1": False}
    planner.arm_pubs = {"x500_0": _Publisher(), "x500_1": _Publisher()}
    planner.get_logger = lambda: type(
        "Logger", (), {"info": lambda self, message: None}
    )()

    planner._request_arming()
    planner._request_arming()

    assert [message.data for message in planner.arm_pubs["x500_0"].messages] == [True]
    assert [message.data for message in planner.arm_pubs["x500_1"].messages] == [True]


def test_line_planner_lifts_assembles_and_translates_with_bounded_z_wave():
    planner = _planner_for_setpoint_tests()

    lift_position, lift_velocity, lift_phase = planner._compute_setpoint("x500_0", 1.0)
    assert lift_phase == "TAKEOFF"
    assert lift_position[:2] == (1.0, -1.0)
    assert lift_position[2] == pytest.approx(0.41)
    assert lift_velocity[2] > 0.0

    assembly_position, assembly_velocity, assembly_phase = planner._compute_setpoint(
        "x500_0", 3.0
    )
    assert assembly_phase == "ASSEMBLE_LINE"
    assert assembly_position == pytest.approx((0.5, -0.5, 0.8))
    assert assembly_velocity == pytest.approx((-0.9375, 0.9375, 0.0))

    wave_position, wave_velocity, wave_phase = planner._compute_setpoint("x500_0", 5.0)
    assert wave_phase == "LINE_WAVE"
    assert wave_position[2] == pytest.approx(0.9)
    assert wave_velocity[2] == pytest.approx(0.15)

    move_position, move_velocity, move_phase = planner._compute_setpoint("x500_0", 6.0)
    assert move_phase == "LINE_WAVE"
    assert move_position == pytest.approx((0.0, 1.0, 0.8))
    assert move_velocity == pytest.approx((0.0, 0.9375, -0.3141592654))

    hold_position, hold_velocity, hold_phase = planner._compute_setpoint("x500_0", 9.0)
    assert hold_phase == "HOLD_LINE"
    assert hold_position == (0.0, 2.0, 0.8)
    assert hold_velocity == (0.0, 0.0, 0.0)


def test_vertical_wave_is_phase_shifted_across_the_line():
    planner = _planner_for_setpoint_tests()
    planner.spawn_positions["x500_1"] = (1.0, 1.0, 0.02)
    planner.line_targets["x500_1"] = (0.0, 1.0, 0.8)
    planner.line_order = ["x500_0", "x500_1"]

    first_position, _, _ = planner._compute_setpoint("x500_0", 5.0)
    second_position, _, _ = planner._compute_setpoint("x500_1", 5.0)

    assert first_position[2] == pytest.approx(0.9)
    assert second_position[2] == pytest.approx(0.7)
