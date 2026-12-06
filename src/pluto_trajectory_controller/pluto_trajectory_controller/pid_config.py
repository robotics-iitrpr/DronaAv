"""Persistent user PID gains shared by launch files and the tuning GUI."""

import os

import yaml


DEFAULT_GAINS = {
    'kp_pos': [1.6, 1.6, 2.5],
    'ki_pos': [0.12, 0.12, 0.12],
    'kp_vel': [2.3, 2.3, 6.0],
    'ki_vel': [0.30, 0.30, 0.60],
    'kd_vel': [0.0, 0.0, 0.15],
}


def workspace_root():
    """Find the repository/workspace root so output paths do not depend on CWD."""
    for var in ('DRONAAV_ROOT', 'DRONAAV_WS'):
        env_root = os.environ.get(var, '').strip()
        if env_root:
            return os.path.abspath(os.path.expanduser(env_root))

    candidates = []
    starts = [os.path.dirname(os.path.realpath(__file__)), os.getcwd()]
    for start in starts:
        current = os.path.abspath(start)
        while True:
            candidates.append(current)
            parent = os.path.dirname(current)
            if parent == current:
                break
            current = parent

    for var in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH'):
        for entry in os.environ.get(var, '').split(os.pathsep):
            if not entry.strip():
                continue
            current = os.path.abspath(entry.strip())
            while True:
                candidates.append(current)
                parent = os.path.dirname(current)
                if parent == current:
                    break
                current = parent

    unique = []
    for candidate in candidates:
        if candidate not in unique:
            unique.append(candidate)
    for candidate in unique:
        if os.path.isdir(os.path.join(candidate, 'src', 'bringup')):
            return candidate
    for candidate in unique:
        if (os.path.isdir(os.path.join(candidate, 'logger_multidrone'))
                or os.path.isdir(os.path.join(candidate, 'config'))):
            return candidate
    return unique[0] if unique else os.getcwd()


def resolve_output_dir(path):
    """Resolve a log/output directory below the workspace instead of the CWD."""
    raw = os.path.expanduser(str(path or '').strip())
    if not raw:
        return raw
    if os.path.isabs(raw):
        return raw
    return os.path.join(workspace_root(), raw)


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
