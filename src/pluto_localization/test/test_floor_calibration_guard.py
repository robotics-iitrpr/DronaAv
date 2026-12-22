"""Unit tests for floor plane sanity checks and sampling noise rejection."""

import logging
from types import SimpleNamespace

import numpy as np

from pluto_localization.aruco_localization_node import (
    ArucoLocalization,
    FLOOR_MAX_RMS_CM,
    FLOOR_MAX_TILT_DEG,
    SAMPLE_FRAMES,
    SAMPLE_REJECT_SPREAD_CM,
    fit_plane,
    floor_plane_rejection_reason,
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


def _make_stub_node():
    logger = _DummyLogger()
    saved_calls = []
    node = SimpleNamespace(
        plane=None,
        floor_fit_error=None,
        cal_points=[],
        cal_tags=[],
        cal_batches=[],
        sampling=False,
        sample_bufs={},
        sample_deadline=0.0,
        marker_ids=[0, 1],
        get_logger=lambda: logger,
        _save_floor_calibration=lambda: saved_calls.append(len(node.cal_points)),
        _saved_calls=saved_calls,
        _logger=logger,
    )
    node._refit = ArucoLocalization._refit.__get__(node, SimpleNamespace)
    node._update_sampling = ArucoLocalization._update_sampling.__get__(node, SimpleNamespace)
    node._floor_status_hud = ArucoLocalization._floor_status_hud.__get__(node, SimpleNamespace)
    return node


def test_accepts_clean_floor_plane():
    # Realistic ~9 deg camera tilt floor points with sub-cm residual RMS
    pts = [
        [10.45, -2.93, 278.69],
        [-34.05, 5.83, 271.30],
        [-12.91, -25.92, 279.45],
        [-12.21, 34.93, 272.23],
        [28.48, 24.11, 277.05],
        [-73.58, 11.00, 268.02],
    ]
    pl = fit_plane(pts)
    assert floor_plane_rejection_reason(pl) is None

    node = _make_stub_node()
    node.cal_points = [np.array(p, dtype=float) for p in pts]
    node.cal_tags = [0] * len(pts)
    node._refit(save=True)

    assert node.plane is not None
    assert node.floor_fit_error is None
    assert len(node._saved_calls) == 1
    msg, _ = node._floor_status_hud(compact=True)
    assert 'Floor OK' in msg and 'tilt' in msg


def test_rejects_excessive_tilt_even_with_low_rms():
    # Exact 45 deg tilted plane with near-zero RMS
    pts = [
        [0.0, 0.0, 270.0],
        [40.0, 0.0, 270.0],
        [0.0, 40.0, 230.0],
        [40.0, 40.0, 230.0],
    ]
    pl = fit_plane(pts)
    assert pl['tilt'] > FLOOR_MAX_TILT_DEG
    assert pl['rms'] < 0.1
    reason = floor_plane_rejection_reason(pl)
    assert reason is not None and 'tilt' in reason

    node = _make_stub_node()
    node.cal_points = [np.array(p, dtype=float) for p in pts]
    node.cal_tags = [0] * len(pts)
    node._refit(save=True)

    assert node.plane is None
    assert node.floor_fit_error == reason
    assert node._saved_calls == []
    assert any('Rejected floor plane' in m for m in node._logger.errors)
    msg, _ = node._floor_status_hud(compact=True)
    assert 'Floor REJECTED' in msg


def test_rejects_high_rms_plane():
    pts = [
        [-40.0, -40.0, 270.0],
        [40.0, -40.0, 270.0],
        [40.0, 40.0, 270.0],
        [-40.0, 40.0, 270.0],
        [0.0, 0.0, 282.0],
    ]
    pl = fit_plane(pts)
    assert pl['rms'] > FLOOR_MAX_RMS_CM
    reason = floor_plane_rejection_reason(pl)
    assert reason is not None and 'RMS' in reason

    node = _make_stub_node()
    node.cal_points = [np.array(p, dtype=float) for p in pts]
    node.cal_tags = [0] * len(pts)
    node._refit(save=True)

    assert node.plane is None
    assert node.floor_fit_error == reason
    assert node._saved_calls == []


def test_sampling_rejects_noisy_tag_and_preserves_steady_tag():
    node = _make_stub_node()
    steady = [np.array([0.0, 0.0, 275.0 + (i % 2) * 0.1]) for i in range(SAMPLE_FRAMES)]
    noisy = [
        np.array([20.0, 0.0, 275.0 + (7.5 if i % 2 == 0 else -7.5)])
        for i in range(SAMPLE_FRAMES)
    ]

    # Case 1: only noisy tag finishes -> rejected completely
    node.sampling = True
    node.sample_deadline = 1e18
    node.sample_bufs = {0: noisy}
    node._update_sampling()
    assert node.cal_points == []
    assert node.cal_batches == []
    assert node.floor_fit_error is not None
    assert f'{SAMPLE_REJECT_SPREAD_CM:.1f} cm' in node.floor_fit_error

    # Case 2: mixed batch -> steady tag kept, noisy tag skipped
    node.sampling = True
    node.sample_bufs = {0: steady, 1: noisy}
    node._update_sampling()
    assert node.cal_tags == [0]
    assert node.cal_batches == [1]
    assert node.floor_fit_error is None
