"""Tests for workspace-aware calibration/runtime path resolution."""

import os

from camera_calibration.paths import (
    find_workspace_root,
    resolve_project_dir,
    resolve_project_path,
)


def _make_workspace(tmp_path):
    """Create a minimal workspace layout with src/bringup and config/."""
    root = tmp_path / 'ws'
    (root / 'src' / 'bringup').mkdir(parents=True)
    (root / 'config').mkdir()
    return root


def test_relative_file_uses_workspace_config(tmp_path, monkeypatch):
    """A bare filename resolves below <workspace>/config, not the CWD."""
    workspace = _make_workspace(tmp_path)
    expected = workspace / 'config' / 'camera_calibration.npz'
    expected.write_bytes(b'npz')

    monkeypatch.setenv('DRONAAV_ROOT', str(workspace))
    monkeypatch.chdir(tmp_path)

    assert find_workspace_root() == str(workspace)
    assert resolve_project_path('camera_calibration.npz') == str(expected)
    assert resolve_project_path('config/camera_calibration.npz') == str(expected)


def test_new_root_file_is_anchored_to_workspace(tmp_path, monkeypatch):
    """A new root-level file (floor calibration) stays at the workspace root."""
    workspace = _make_workspace(tmp_path)
    monkeypatch.setenv('DRONAAV_ROOT', str(workspace))
    monkeypatch.chdir(tmp_path)

    resolved = resolve_project_path('new_floor_calibration.json', default_subdir='')
    assert resolved == str(workspace / 'new_floor_calibration.json')


def test_absolute_and_home_paths_are_unchanged(tmp_path, monkeypatch):
    """Explicit absolute and home-relative paths never move."""
    workspace = _make_workspace(tmp_path)
    monkeypatch.setenv('DRONAAV_ROOT', str(workspace))
    monkeypatch.chdir(tmp_path)

    absolute = str(tmp_path / 'outside' / 'calibration.npz')
    assert resolve_project_path(absolute) == absolute
    assert resolve_project_path('~/calibration.npz') == os.path.expanduser(
        '~/calibration.npz')


def test_output_directory_is_anchored_to_workspace(tmp_path, monkeypatch):
    """Log directories anchor to the workspace rather than the CWD."""
    workspace = _make_workspace(tmp_path)
    monkeypatch.setenv('DRONAAV_ROOT', str(workspace))
    monkeypatch.chdir(tmp_path)

    assert resolve_project_dir('logger_multidrone') == str(
        workspace / 'logger_multidrone')
