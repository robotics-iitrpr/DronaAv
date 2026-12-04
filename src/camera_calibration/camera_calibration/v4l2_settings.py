#!/usr/bin/env python3
"""Read, save and restore the *actual* V4L2 camera controls.

The values written to YAML come from ``v4l2-ctl --list-ctrls``; nothing here
invents hardware defaults.  A settings file is applied once (at calibration
node startup), never continuously, so controls can be changed live in qv4l2.

CLI examples::

    ros2 run camera_calibration v4l2_camera_settings --save \
        --device /dev/video2 --output config/camera_settings.yaml

    ros2 run camera_calibration v4l2_camera_settings --restore \
        --device /dev/video2 --output config/camera_settings.yaml
"""

import argparse
import os
import re
import subprocess
import sys

import yaml

from camera_calibration.paths import resolve_project_path

CONTROL_RE = re.compile(
    r'^\s*([A-Za-z0-9_]+)\s+0x[0-9a-fA-F]+\s+\(([^)]+)\)\s*:\s*(.*)$')
VALUE_RE = re.compile(r'\bvalue=("[^"]*"|\'[^\']*\'|[^\s]+)')


def ensure_parent(path):
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)


def _as_value(text):
    """Convert a v4l2-ctl value token to int where possible."""
    s = text.strip().strip('"\'')
    if s.lower().startswith('0x'):
        try:
            return int(s, 16)
        except ValueError:
            return s
    try:
        return int(s, 10)
    except ValueError:
        return s


def list_controls(device):
    """Return {name: {'type', 'value', 'flags'}} from the real camera."""
    cmd = ['v4l2-ctl', '-d', device, '--list-ctrls']
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
    except FileNotFoundError as exc:
        raise RuntimeError('v4l2-ctl not found (install v4l-utils)') from exc
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(f'v4l2-ctl timed out on {device}') from exc
    if result.returncode:
        raise RuntimeError(
            f'Cannot read controls from {device}: {result.stderr.strip()}')

    controls = {}
    for line in result.stdout.splitlines():
        match = CONTROL_RE.match(line)
        if not match:
            continue
        name, ctrl_type, info = match.groups()
        value_match = VALUE_RE.search(info)
        if not value_match:  # buttons / write-only controls have no current value
            continue
        flags_match = re.search(r'\bflags=([^\s]+)', info)
        controls[name] = {
            'type': ctrl_type.strip(),
            'value': _as_value(value_match.group(1)),
            'flags': flags_match.group(1) if flags_match else '',
        }
    return controls


def save_settings(device, path):
    """Save the currently tuned hardware controls; return the control count."""
    controls = list_controls(device)
    document = {
        'device': device,
        'controls': controls,
    }
    ensure_parent(path)
    with open(path, 'w') as handle:
        yaml.safe_dump(document, handle, sort_keys=True, default_flow_style=False)
    return len(controls)


def restore_settings(device, path):
    """Apply a saved YAML file once.  Returns applied/skipped/failed lists."""
    if not os.path.exists(path):
        return {'applied': [], 'skipped': [], 'failed': [],
                'missing_file': True}

    with open(path) as handle:
        document = yaml.safe_load(handle) or {}
    saved = document.get('controls', {})
    if not isinstance(saved, dict):
        raise RuntimeError(f'{path}: "controls" must be a mapping')

    current = list_controls(device)
    applied, skipped, failed = [], [], []
    for name, entry in saved.items():
        if name not in current:
            skipped.append(f'{name} (not present on {device})')
            continue
        info = current[name]
        if info['type'] == 'button' or 'inactive' in info.get('flags', ''):
            skipped.append(f'{name} (not settable right now)')
            continue
        value = entry.get('value') if isinstance(entry, dict) else entry
        if value is None:
            skipped.append(f'{name} (no saved value)')
            continue
        cmd = ['v4l2-ctl', '-d', device, f'--set-ctrl={name}={value}']
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            failed.append(name)
            continue
        if result.returncode:
            failed.append(f'{name}: {result.stderr.strip()}')
        else:
            applied.append(name)
    return {'applied': applied, 'skipped': skipped, 'failed': failed,
            'missing_file': False, 'saved_device': document.get('device')}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--save', action='store_true',
                       help='read the real camera controls and write YAML')
    group.add_argument('--restore', action='store_true',
                       help='apply a saved YAML file once')
    group.add_argument('--show', action='store_true',
                       help='print the real camera controls')
    parser.add_argument('--device', default='/dev/video2')
    parser.add_argument('--output', default='config/camera_settings.yaml')
    args = parser.parse_args(argv)
    args.output = resolve_project_path(args.output)

    try:
        if args.show:
            controls = list_controls(args.device)
            for name in sorted(controls):
                print(f'{name}={controls[name]["value"]}')
            print(f'{len(controls)} controls read from {args.device}')
        elif args.save:
            count = save_settings(args.device, args.output)
            print(f'Saved {count} controls from {args.device} -> {args.output}')
        else:
            result = restore_settings(args.device, args.output)
            if result['missing_file']:
                print(f'No settings file at {args.output}; camera left unchanged')
                return 0
            print(f'Restored {len(result["applied"])} controls from {args.output}')
            for name in result['skipped']:
                print(f'  skipped: {name}')
            for name in result['failed']:
                print(f'  failed: {name}', file=sys.stderr)
    except (OSError, RuntimeError, yaml.YAMLError) as exc:
        print(f'Error: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
