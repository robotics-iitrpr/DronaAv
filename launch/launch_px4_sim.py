#!/usr/bin/env python3
"""Launch the PX4 Gazebo X500 SITL simulation."""

from pathlib import Path
import os
import subprocess
import sys


def main() -> int:
    repository_root = Path(__file__).resolve().parent.parent
    px4_directory = repository_root / "PX4-Autopilot"

    if not (px4_directory / "Makefile").is_file():
        print(
            f"PX4 checkout not found at {px4_directory}; "
            "expected PX4-Autopilot/ in the repository root.",
            file=sys.stderr,
        )
        return 1

    environment = os.environ.copy()
    environment.pop("LD_LIBRARY_PATH", None)

    return subprocess.run(
        ["make", "px4_sitl", "gz_x500"],
        cwd=px4_directory,
        env=environment,
        check=False,
    ).returncode


if __name__ == "__main__":
    raise SystemExit(main())
