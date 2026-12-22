"""Workspace-aware path resolution for calibration and runtime files.

The packages in this workspace keep generated/user files in the repository root
(``config/``, ``calibration-output/`` and ``floor_calibration.json``) rather than
inside the installed package shares.  Resolving those paths against the current
working directory therefore breaks as soon as ``ros2 launch`` is started from
somewhere other than the repository root.

This module finds the workspace root from, in order:

1. ``DRONAAV_ROOT`` (or ``DRONAAV_WS``) environment variables,
2. the location of this Python file (source checkout or installed overlay),
3. the current working directory,
4. every ``AMENT_PREFIX_PATH`` / ``COLCON_PREFIX_PATH`` entry.

An explicit ``DRONAAV_ROOT`` / ``DRONAAV_WS`` / ``DRONAAV_CONFIG_DIR`` override
is authoritative: when present, no other candidate root is considered.

Relative paths are then looked up below each candidate root.  The literal path
is tried first; bare filenames additionally fall back to ``config/`` and
``calibration-output/`` (``config/`` is preferred for new camera files).
New files are placed below the workspace ``config/`` directory (or the workspace
root when ``default_subdir=''``).
"""

import os

ENV_ROOTS = ('DRONAAV_ROOT', 'DRONAAV_WS', 'DRONAAV_CONFIG_DIR')
SEARCH_SUBDIRS = ('config', 'calibration-output')


def _append_unique(values, value):
    value = os.path.abspath(os.path.expanduser(str(value)))
    if value and value not in values:
        values.append(value)


def _ancestors(start):
    current = os.path.abspath(os.path.expanduser(str(start)))
    while True:
        yield current
        parent = os.path.dirname(current)
        if parent == current:
            return
        current = parent


def _explicit_workspace_roots():
    """Return roots from the environment; an explicit override is authoritative."""
    roots = []
    for var in ENV_ROOTS:
        value = os.environ.get(var, '').strip()
        if not value:
            continue
        path = os.path.abspath(os.path.expanduser(value))
        if var == 'DRONAAV_CONFIG_DIR':
            # Allow either the config directory itself or a workspace root.
            _append_unique(roots, os.path.dirname(path))
            _append_unique(roots, path)
        else:
            _append_unique(roots, path)
    return roots


def workspace_roots():
    """Return candidate workspace roots, most relevant first."""
    explicit = _explicit_workspace_roots()
    if explicit:
        return explicit

    roots = []
    here = os.path.realpath(__file__)
    for candidate in _ancestors(os.path.dirname(here)):
        _append_unique(roots, candidate)

    for candidate in _ancestors(os.getcwd()):
        _append_unique(roots, candidate)

    for var in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH'):
        for entry in os.environ.get(var, '').split(os.pathsep):
            entry = entry.strip()
            if not entry:
                continue
            for candidate in _ancestors(entry):
                _append_unique(roots, candidate)
    return roots


def find_workspace_root():
    """Return the best guess for this repository/workspace root."""
    roots = workspace_roots()
    for root in roots:
        if os.path.isdir(os.path.join(root, 'src', 'bringup')):
            return root
    for root in roots:
        if (os.path.isdir(os.path.join(root, 'config'))
                and os.path.isdir(os.path.join(root, 'src'))):
            return root
    for root in roots:
        if os.path.isdir(os.path.join(root, 'config')):
            return root
    return roots[0] if roots else os.getcwd()


def _candidate_names(path, basename, default_subdir):
    names = []
    if path:
        names.append(path)
    if basename:
        for subdir in (default_subdir, *SEARCH_SUBDIRS):
            if subdir:
                names.append(os.path.join(subdir, basename))
        names.append(basename)
    unique = []
    for name in names:
        if name not in unique:
            unique.append(name)
    return unique


def resolve_project_path(path, default_subdir='config'):
    """Resolve a file path, returning an absolute path.

    An absolute ``path`` is returned unchanged (it may point outside the
    workspace, e.g. a Docker calibration volume).  For relative paths, existing
    files below any known workspace root win.  If nothing exists yet, the path
    is anchored below the workspace root so generated files do not depend on the
    caller's working directory.
    """
    raw = os.path.expanduser(str(path or '').strip())
    if not raw:
        return raw
    if os.path.isabs(raw):
        return raw

    basename = os.path.basename(raw)
    names = _candidate_names(raw, basename, default_subdir)
    for root in workspace_roots():
        for name in names:
            candidate = os.path.abspath(os.path.join(root, name))
            if os.path.isfile(candidate):
                return candidate

    root = find_workspace_root()
    if os.path.dirname(raw):
        return os.path.abspath(os.path.join(root, raw))
    target_dir = os.path.join(root, default_subdir) if default_subdir else root
    return os.path.abspath(os.path.join(target_dir, basename or raw))


def resolve_project_dir(path):
    """Resolve a directory path, returning an absolute path (may not exist yet)."""
    raw = os.path.expanduser(str(path or '').strip())
    if not raw:
        return raw
    if os.path.isabs(raw):
        return raw
    return os.path.abspath(os.path.join(find_workspace_root(), raw))
