#!/bin/bash
# Reliable Cross-Platform Gazebo Harmonic Launcher (Native Ubuntu 22.04 + WSL2/WSLg)
# - Cleans up orphaned gz-sim-server / gz-sim-gui processes using built-in `pkill`
# - Forces XCB on Wayland sessions so Ogre2 + Qt never hit a blank Wayland surface
# - Binds gz-transport to localhost (127.0.0.1) and staggers Server -> GUI startup

WORLD_FILE="$1"

# 1. Clean up any leftover Gazebo server/GUI processes from a previous run
pkill -9 -x ruby 2>/dev/null || true
pkill -9 -x gz 2>/dev/null || true
killall -9 ruby gz 2>/dev/null || true
sleep 0.4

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

# 2. Start Gazebo Physics + Sensor Server first so world & 10ft camera initialize cleanly
gz sim -s -r -v 2 "$WORLD_FILE" &
SERVER_PID=$!

# Wait 2 seconds for server & Ogre2 camera sensor context to come online before opening Qt GUI
sleep 2.0

# 3. Start Gazebo GUI client connecting over 127.0.0.1 / drona_swarm partition
gz sim -g -v 2 &
GUI_PID=$!

# Wait until either Server or GUI exits (or Ctrl+C is pressed), then clean up both
wait -n "$SERVER_PID" "$GUI_PID" 2>/dev/null || wait "$GUI_PID" 2>/dev/null
cleanup
