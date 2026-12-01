#!/usr/bin/env python3
"""Launch one shared QGroundControl and Micro XRCE-DDS agent for the PX4 swarm."""

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time


def stop_processes(processes: list[tuple[str, subprocess.Popen[bytes]]]) -> None:
    running = [(name, process) for name, process in processes if process.poll() is None]
    for _, process in running:
        process.terminate()

    for name, process in running:
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            print(f"{name} did not stop in time; terminating it.", file=sys.stderr)
            process.kill()
            process.wait()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--headless",
        action="store_true",
        help="run QGroundControl with Qt's offscreen platform (no visible UI)",
    )
    args = parser.parse_args()

    repository_root = Path(__file__).resolve().parent.parent
    qgroundcontrol = repository_root / "QGroundControl-x86_64.AppImage"
    if not qgroundcontrol.is_file():
        print(f"QGroundControl AppImage not found: {qgroundcontrol}", file=sys.stderr)
        return 1
    if not os.access(qgroundcontrol, os.X_OK):
        print(f"QGroundControl AppImage is not executable: {qgroundcontrol}", file=sys.stderr)
        print(f"Run: chmod +x {qgroundcontrol}", file=sys.stderr)
        return 1

    agent = shutil.which("MicroXRCEAgent")
    if agent is None:
        print("MicroXRCEAgent was not found on PATH.", file=sys.stderr)
        return 1

    headless = args.headless or not (
        os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    )
    qgc_environment = os.environ.copy()
    if headless:
        qgc_environment["QT_QPA_PLATFORM"] = "offscreen"

    commands = [
        ("Micro XRCE-DDS Agent", [agent, "udp4", "-p", "8888"], os.environ.copy()),
        ("QGroundControl", [str(qgroundcontrol)], qgc_environment),
    ]
    processes: list[tuple[str, subprocess.Popen[bytes]]] = []

    try:
        for name, command, environment in commands:
            process = subprocess.Popen(command, cwd=repository_root, env=environment)
            processes.append((name, process))
            mode = " (headless)" if name == "QGroundControl" and headless else ""
            print(f"Started {name}{mode}")

        while True:
            for name, process in processes:
                returncode = process.poll()
                if returncode is not None:
                    print(f"{name} exited with status {returncode}.", file=sys.stderr)
                    return returncode
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nStopping QGroundControl and Micro XRCE-DDS Agent.")
        return 130
    except OSError as error:
        print(f"Could not start processes: {error}", file=sys.stderr)
        return 1
    finally:
        stop_processes(processes)


if __name__ == "__main__":
    raise SystemExit(main())
