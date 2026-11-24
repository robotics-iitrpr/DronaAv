#!/bin/bash
# Reliable Cross-Platform Gazebo Harmonic Launcher (Native Ubuntu 22.04 + WSL2/WSLg)
# - Supports optional headless mode (`start_gazebo.sh <world.sdf> true`) for fast WSL2 runs
# - Auto-frames Gazebo 3D camera onto the 3m x 3m Pluto swarm arena
# - Keeps physics/sensor server & HUD alive if WSLg 3D GUI crashes with non-zero code

WORLD_FILE="$1"
HEADLESS_RAW="${2:-false}"
HEADLESS_LC=$(echo "$HEADLESS_RAW" | tr '[:upper:]' '[:lower:]')

# 1. Clean up any leftover Gazebo server/GUI processes from a previous run
pkill -9 -x ruby 2>/dev/null || true
pkill -9 -x gz 2>/dev/null || true
killall -9 ruby gz 2>/dev/null || true
sleep 0.3

export GZ_IP=127.0.0.1
export GZ_PARTITION=drona_swarm
export QT_QPA_PLATFORM=xcb

SERVER_PID=""
GUI_PID=""

cleanup() {
    trap - SIGINT SIGTERM EXIT
    if [ -n "$GUI_PID" ]; then
        kill -9 "$GUI_PID" 2>/dev/null || true
    fi
    if [ -n "$SERVER_PID" ]; then
        kill -9 "$SERVER_PID" 2>/dev/null || true
    fi
    pkill -9 -x ruby 2>/dev/null || true
    pkill -9 -x gz 2>/dev/null || true
}

trap cleanup SIGINT SIGTERM EXIT

# 2. Start Gazebo Physics + Sensor Server first
gz sim -s -r -v 1 "$WORLD_FILE" &
SERVER_PID=$!

if [ "$HEADLESS_LC" = "true" ] || [ "$HEADLESS_LC" = "1" ] || [ "$HEADLESS_LC" = "yes" ]; then
    echo "[start_gazebo] Headless server active (OpenCV Monitor + http://localhost:8080 Web HUD)."
    wait "$SERVER_PID" 2>/dev/null || true
    cleanup
    exit 0
fi

# Wait 2 seconds for server & Ogre2 camera context to come online before opening Qt GUI
sleep 2.0

# 3. Start Gazebo 3D GUI client
gz sim -g -v 1 &
GUI_PID=$!

# 4. Frame the 3D viewport closely onto the 3m x 3m Pluto swarm arena once GUI initializes
(
    sleep 3.0
    gz service -s /gui/move_to/pose \
        --reqtype gz.msgs.GUICamera \
        --reptype gz.msgs.Boolean \
        --timeout 2000 \
        --req 'pose: {position: {x: 2.15, y: -2.05, z: 1.75}, orientation: {x: -0.0825, y: 0.1930, z: 0.9001, w: 0.3807}}' \
        >/dev/null 2>&1 || true
) &

# 5. Wait for Server or GUI; if WSLg GUI crashes abnormally, keep Server + HUD running!
wait -n "$SERVER_PID" "$GUI_PID" 2>/dev/null
EXIT_RC=$?

if kill -0 "$SERVER_PID" 2>/dev/null && ! kill -0 "$GUI_PID" 2>/dev/null && [ "$EXIT_RC" -ne 0 ]; then
    echo "[start_gazebo] Warning: Gazebo 3D GUI exited (code $EXIT_RC); keeping physics server & Swarm HUD active!"
    GUI_PID=""
    wait "$SERVER_PID" 2>/dev/null || true
fi

cleanup
exit 0
