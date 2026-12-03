"""Unit tests for optical ArUco (/dN_odom) yaw control and fallback behavior."""

import math
from types import SimpleNamespace

import numpy as np

from custom_msgs.msg import SensorMsg
from nav_msgs.msg import Odometry
from pluto_trajectory_controller.trajectory_controller_node import (
    PlutoTrajectoryController,
    wrap_angle_rad,
)


class _DummyLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []
        self.errors = []

    def info(self, msg):
        self.infos.append(msg)

    def warn(self, msg):
        self.warnings.append(msg)

    def warning(self, msg):
        self.warnings.append(msg)

    def error(self, msg):
        self.errors.append(msg)


def _make_odom(x=0.0, y=0.0, z=0.0, yaw_rad=0.0, zero_quat=False):
    msg = Odometry()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    if zero_quat:
        msg.pose.pose.orientation.w = 0.0
    else:
        msg.pose.pose.orientation.z = math.sin(0.5 * yaw_rad)
        msg.pose.pose.orientation.w = math.cos(0.5 * yaw_rad)
    return msg


def _make_imu(yaw_deg=0.0, battery=4.05):
    msg = SensorMsg()
    msg.yaw = float(yaw_deg)
    msg.battery = float(battery)
    return msg


def _make_stub_controller(use_odom_yaw=True):
    logger = _DummyLogger()
    clock = [100.0]
    node = SimpleNamespace(
        drone_id=1,
        m=0.058,
        roll_sign=1.0,
        yaw_rc_sign=1.0,
        yaw_sign=-1.0,
        use_odom_yaw=use_odom_yaw,
        hold_yaw_at_arm=True,
        yaw_deadband_deg=2.0,
        max_yaw_rc_delta=250,
        max_angle_deg=12.0,
        roll_trim_deg=0.0,
        pitch_trim_deg=0.0,
        rc_per_deg=5.0,
        pitch_roll_lookup=None,
        rc_hover=1730,
        v_bat_ref=4.00,
        k_bat_hover=280.0,
        v_bat_knee=3.72,
        k_bat_low_hover=450.0,
        rc_hover_min=1560,
        rc_hover_max=1850,
        bat_lpf_alpha=0.05,
        k_thrust=800.0,
        kp_yaw=4.0,
        max_throttle_delta=150,
        odom_timeout=0.30,
        imu_timeout=0.50,
        bypass_odom_to_arm=False,
        yaw_hold_pending=True,
        pos_meas=np.zeros(3, dtype=np.float64),
        vel_meas=np.zeros(3, dtype=np.float64),
        yaw_meas=0.0,
        odom_yaw_meas=0.0,
        imu_to_world_offset=None,
        bat_filt=None,
        pos_d=np.zeros(3, dtype=np.float64),
        vel_d=np.zeros(3, dtype=np.float64),
        yaw_d=0.0,
        last_odom_time=None,
        last_odom_yaw_time=None,
        last_imu_time=None,
        _clock=clock,
        _now_sec=lambda: clock[0],
        get_logger=lambda: logger,
    )
    for name in (
        '_imu_yaw_world',
        '_odom_yaw_is_fresh',
        '_current_yaw_world',
        '_latch_yaw_hold',
        '_odom_cb',
        '_imu_cb',
        '_effective_rc_hover',
        '_accel_world_to_attitude_thrust',
        '_angle_deg_to_rc_delta',
        '_to_magis_rc',
    ):
        fn = getattr(PlutoTrajectoryController, name)
        setattr(node, name, fn.__get__(node, SimpleNamespace))
    return node


def test_odom_yaw_overrides_broken_compass_for_xy_rotation():
    ctrl = _make_stub_controller(use_odom_yaw=True)
    # Compass reads nonsense (326 deg) while physical ArUco yaw is +90 deg (+Y world nose)
    ctrl._imu_cb(_make_imu(yaw_deg=326.0))
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(90.0)))

    assert math.isclose(ctrl._current_yaw_world(), math.pi / 2.0, abs_tol=1e-6)

    # Pure +Y world acceleration -> pure forward pitch (theta_d > 0), zero roll
    phi_y, theta_y, _ = ctrl._accel_world_to_attitude_thrust(0.0, 2.0, 0.0)
    assert theta_y > 0.15
    assert abs(phi_y) < 1e-6

    # Pure +X world acceleration (to the drone's right) -> positive roll (phi_d > 0), zero pitch
    phi_x, theta_x, _ = ctrl._accel_world_to_attitude_thrust(2.0, 0.0, 0.0)
    assert phi_x > 0.15
    assert abs(theta_x) < 1e-6


def test_odom_yaw_heading_hold_rc_sign():
    ctrl = _make_stub_controller(use_odom_yaw=True)
    ctrl._imu_cb(_make_imu(yaw_deg=12.0))
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(90.0)))
    assert ctrl._latch_yaw_hold(ctrl._now_sec())
    assert math.isclose(ctrl.yaw_d, math.radians(90.0), abs_tol=1e-6)

    # Drone yawed CCW to +110 deg -> rc_yaw > 1500 to yaw CW back to +90 deg
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(110.0)))
    _, _, _, rc_yaw_ccw = ctrl._to_magis_rc(0.0, 0.0, ctrl.m * 9.81)
    assert rc_yaw_ccw == 1580

    # Drone yawed CW to +70 deg -> rc_yaw < 1500 to yaw CCW back to +90 deg
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(70.0)))
    _, _, _, rc_yaw_cw = ctrl._to_magis_rc(0.0, 0.0, ctrl.m * 9.81)
    assert rc_yaw_cw == 1420

    # Inside 2 deg deadband -> neutral 1500
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(91.0)))
    _, _, _, rc_yaw_db = ctrl._to_magis_rc(0.0, 0.0, ctrl.m * 9.81)
    assert rc_yaw_db == 1500


def test_legacy_imu_yaw_mode_unchanged():
    ctrl = _make_stub_controller(use_odom_yaw=False)
    ctrl._imu_cb(_make_imu(yaw_deg=180.0))
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(45.0)))  # ignored when use_odom_yaw=False
    assert ctrl._latch_yaw_hold(ctrl._now_sec())

    # 180 deg compass -> yaw_world = -pi -> nose along -X world
    phi, theta, _ = ctrl._accel_world_to_attitude_thrust(-2.0, 0.0, 0.0)
    assert theta > 0.15 and abs(phi) < 1e-6

    # Yawed CW from 180 -> 195 deg -> rc_yaw < 1500 restores CCW toward 180
    ctrl._imu_cb(_make_imu(yaw_deg=195.0))
    _, _, _, rc_yaw = ctrl._to_magis_rc(0.0, 0.0, ctrl.m * 9.81)
    assert rc_yaw == 1440


def test_brief_odom_dropout_preserves_world_offset_and_ignores_zero_quat():
    ctrl = _make_stub_controller(use_odom_yaw=True)
    # Live odom=+90 deg while IMU compass reads +10 deg CW -> imu_to_world_offset = +100 deg
    ctrl._imu_cb(_make_imu(yaw_deg=10.0))
    ctrl._odom_cb(_make_odom(yaw_rad=math.radians(90.0)))
    assert math.isclose(ctrl.imu_to_world_offset, math.radians(100.0), abs_tol=1e-6)

    # Zero/uninitialized quaternion must not overwrite valid odom_yaw_meas
    ctrl._odom_cb(_make_odom(zero_quat=True))
    assert math.isclose(ctrl.odom_yaw_meas, math.radians(90.0), abs_tol=1e-6)

    # Advance clock past odom_timeout (0.30s) while IMU rotates +10 deg CW (10 -> 20 deg)
    ctrl._clock[0] += 0.45
    ctrl._imu_cb(_make_imu(yaw_deg=20.0))
    # Preserved optical world heading should shift from +90 deg to +80 deg, NOT raw -20 deg!
    expected = wrap_angle_rad(math.radians(80.0))
    assert math.isclose(ctrl._current_yaw_world(), expected, abs_tol=1e-6)
