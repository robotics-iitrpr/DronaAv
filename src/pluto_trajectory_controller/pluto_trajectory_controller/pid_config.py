"""Persistent user PID gains shared by launch files and the tuning GUI."""

import os

import yaml


DEFAULT_GAINS = {
    'kp_pos': [1.6, 1.6, 2.0],
    'ki_pos': [0.12, 0.12, 0.12],
    'kp_vel': [2.3, 2.3, 5.0],
    'ki_vel': [0.30, 0.30, 0.60],
    'kd_vel': [0.0, 0.0, 0.0],
}


def config_path():
    """Return the per-user configuration path, creating its parent directory."""
    path = os.path.expanduser('~/.ros/pluto_trajectory_controller/pid_gains.yaml')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    return path


def ensure_config():
    """Create the persistent ROS parameter file on first launch."""
    path = config_path()
    if not os.path.exists(path):
        save_gains(DEFAULT_GAINS, path)
    return path


def load_gains(path=None):
    """Load gain arrays from the ROS parameter YAML file."""
    path = path or ensure_config()
    with open(path, encoding='utf-8') as config_file:
        document = yaml.safe_load(config_file) or {}
    params = document.get('/**', {}).get('ros__parameters', {})
    return {name: list(params.get(name, values)) for name, values in DEFAULT_GAINS.items()}


def save_gains(gains, path=None):
    """Atomically save gain arrays in ROS 2 parameter-file format."""
    path = path or config_path()
    document = {'/**': {'ros__parameters': {
        name: [float(value) for value in gains[name]] for name in DEFAULT_GAINS
    }}}
    temporary = path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as config_file:
        yaml.safe_dump(document, config_file, sort_keys=False)
    os.replace(temporary, path)
