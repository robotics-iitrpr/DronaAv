from pluto_trajectory_controller.trajectory_controller_node import (
    Px4TrajectoryController,
)


class _Logger:
    def __init__(self):
        self.warnings = []
        self.errors = []

    def warning(self, message):
        self.warnings.append(message)

    def error(self, message):
        self.errors.append(message)


def test_vertical_integrator_does_not_wind_up_at_thrust_limit():
    controller = object.__new__(Px4TrajectoryController)
    controller.control_period = 0.02
    controller.position_d = (0.0, 0.0, 1.0)
    controller.position = (0.0, 0.0, 0.0)
    controller.velocity_d = (0.0, 0.0, 0.0)
    controller.velocity = (0.0, 0.0, 0.0)
    controller.int_pos = (0.0, 0.0, 0.0)
    controller.int_vel = (0.0, 0.0, 0.0)
    controller.prev_err_vel = (0.0, 0.0, 0.0)
    controller.kp_pos = (0.0, 0.0, 1.0)
    controller.ki_pos = (0.0, 0.0, 0.0)
    controller.kp_vel = (0.0, 0.0, 2.5)
    controller.ki_vel = (0.0, 0.0, 0.15)
    controller.kd_vel = (0.0, 0.0, 0.0)
    controller.max_vel_xy = 0.5
    controller.max_vel_z = 0.5
    controller.max_tilt_deg = 15.0
    controller.max_accel_z = 3.0
    controller.hover_thrust = 0.85
    controller.max_thrust = 0.9

    for _ in range(100):
        acceleration = controller._compute_acceleration()

    thrust_limited_accel = 9.81 * (0.9 / 0.85 - 1.0)
    assert acceleration[2] <= thrust_limited_accel
    assert controller.int_vel[2] == 0.0


def test_arming_waits_through_temporary_sensor_staleness():
    controller = object.__new__(Px4TrajectoryController)
    controller.arm_intent = True
    controller.px4_armed = False
    controller.arm_start_time = 1.0
    controller.offboard_request_timeout = 8.0
    controller.arm_request_is_automatic = True
    controller.auto_arm = True
    controller.auto_arm_triggered = True
    controller.arming_sensor_loss_reported = False
    controller._now = lambda: 1.1
    controller._stale_sensor_names = lambda: ("localization odometry",)
    controller.logger = _Logger()
    controller.get_logger = lambda: controller.logger

    controller._advance_arming()

    assert controller.arm_intent
    assert controller.auto_arm_triggered
    assert controller.logger.warnings == [
        "Waiting to arm; stale sensor data: localization odometry"
    ]


def test_automatic_arming_can_retry_after_request_timeout():
    controller = object.__new__(Px4TrajectoryController)
    controller.arm_intent = True
    controller.px4_armed = False
    controller.arm_start_time = 1.0
    controller.offboard_request_timeout = 8.0
    controller.arm_request_is_automatic = True
    controller.auto_arm = True
    controller.auto_arm_triggered = True
    controller.arming_sensor_loss_reported = False
    controller._now = lambda: 9.1
    controller.logger = _Logger()
    controller.get_logger = lambda: controller.logger

    controller._advance_arming()

    assert not controller.arm_intent
    assert not controller.auto_arm_triggered
    assert controller.logger.errors
