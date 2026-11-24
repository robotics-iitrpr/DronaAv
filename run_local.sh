#!/bin/bash
# One-Command Local Launcher for Drona Pluto Swarm Simulation (WSL2 & Native Ubuntu 22.04)
# Usage:
#   ./run_local.sh                     # Full 3D Gazebo GUI + 3-cam T-bar + OpenCV HUD + Web HUD (:8080)
#   ./run_local.sh --fast              # Single-camera mode (skips 2 stereo cams -> ~2x faster RTF on WSL2!)
#   ./run_local.sh --headless          # Headless Gazebo physics + OpenCV HUD + http://localhost:8080 Web HUD
#   ./run_local.sh --headless --fast   # Fastest possible local WSL2 mode (~1.0x real-time!)
#   ./run_local.sh --circle            # Start directly in Task 2 (Circular Formation + Rotating Wave)
#   ./run_local.sh --drones 6          # Launch scalable N-drone swarm (1..10)
#   ./run_local.sh --hardware --ips 192.168.4.1  # Pure physical Pluto + webcam mode (no Gazebo)
#   ./run_local.sh --rebuild           # Force colcon rebuild before launching

set -e

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

NUM_DRONES="${NUM_DRONES:-4}"
TASK_MODE="line_wave"
USE_MULTI_CAM="true"
HEADLESS="false"
HARDWARE_ONLY="false"
DRONE_IPS="${DRONE_IPS:-}"
SHOW_GUI="true"
PORT="8080"
FORCE_REBUILD="false"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --fast|--1cam)
      USE_MULTI_CAM="false"
      shift
      ;;
    --headless)
      HEADLESS="true"
      shift
      ;;
    --hardware)
      HARDWARE_ONLY="true"
      USE_MULTI_CAM="false"
      shift
      ;;
    --ips)
      DRONE_IPS="$2"
      shift 2
      ;;
    --no-hud)
      SHOW_GUI="false"
      shift
      ;;
    --circle|--task2)
      TASK_MODE="circle_wave"
      shift
      ;;
    --line|--task1)
      TASK_MODE="line_wave"
      shift
      ;;
    --drones|-n)
      NUM_DRONES="$2"
      shift 2
      ;;
    --port|-p)
      PORT="$2"
      shift 2
      ;;
    --rebuild|-b)
      FORCE_REBUILD="true"
      shift
      ;;
    --help|-h)
      sed -n '2,10p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

echo "=================================================================="
echo " Drona Swarm Local & Hardware Launcher"
echo " Mode: drones=${NUM_DRONES} | task=${TASK_MODE} | multi_cam=${USE_MULTI_CAM} | headless=${HEADLESS} | hw_only=${HARDWARE_ONLY}"
echo " Web HUD & Webcam Bridge: http://localhost:${PORT}"
echo " OpenCV HUD Shortcuts:    [1]=Line [2]=Circle [L]=Land [+/-]=Drones(1..10) [C]=Calib [R]=Reset [N]=Rand [E]=E-STOP"
echo "=================================================================="

# 1. Clean up any leftover Gazebo / ROS 2 / port 8080 processes
bash "$REPO_DIR/src/drone_sim/scripts/kill_sim.sh" >/dev/null 2>&1 || true
chmod +x "$REPO_DIR/src/drone_sim/scripts/"*.py "$REPO_DIR/src/drone_sim/scripts/"*.sh 2>/dev/null || true

# 2. Source ROS 2 Humble (avoid set -u around ROS setup scripts)
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[ERROR] /opt/ros/humble/setup.bash not found. Run inside WSL2 Ubuntu 22.04 or native Ubuntu 22.04."
  exit 1
fi
source /opt/ros/humble/setup.bash

# 3. Locate workspace (prefer ~/ros2_ws if symlinked on WSL2 to keep build artifacts on fast Linux ext4)
if [ -e "$HOME/ros2_ws/src/drone_sim" ]; then
  WS_DIR="$HOME/ros2_ws"
else
  WS_DIR="$REPO_DIR"
fi

# 4. Auto-build if install/ is missing, new scripts were added, or --rebuild was requested
if [ "$FORCE_REBUILD" = "true" ] || [ ! -f "$WS_DIR/install/setup.bash" ] || [ ! -f "$WS_DIR/install/drone_sim/lib/drone_sim/pluto_hardware_bridge.py" ]; then
  echo "[run_local] Building ROS 2 workspace in $WS_DIR ..."
  (
    cd "$WS_DIR"
    colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
  )
fi

source "$WS_DIR/install/setup.bash"

LAUNCH_ARGS=(
  "num_drones:=${NUM_DRONES}"
  "task_mode:=${TASK_MODE}"
  "use_multi_cam:=${USE_MULTI_CAM}"
  "headless:=${HEADLESS}"
  "hardware_only:=${HARDWARE_ONLY}"
  "show_gui:=${SHOW_GUI}"
  "port:=${PORT}"
)
if [ -n "$DRONE_IPS" ]; then
  LAUNCH_ARGS+=("drone_ips:=${DRONE_IPS}")
fi

exec ros2 launch drone_sim swarm_wave_sim.launch.py "${LAUNCH_ARGS[@]}" "${EXTRA_ARGS[@]}"
