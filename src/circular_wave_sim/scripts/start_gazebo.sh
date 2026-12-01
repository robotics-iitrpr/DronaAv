#!/usr/bin/env bash
# Staggered & Orphan-Free Gazebo Harmonic Launcher (GUI + Headless Support)
# - Cleans up orphaned 'gz sim server' / 'gz sim gui' processes on start and exit
# - Binds gz-transport to 127.0.0.1 and staggers Server -> GUI startup so Ogre2
#   overhead cameras initialize cleanly before the Qt GUI attaches.

set -u

WORLD_FILE="$1"
HEADLESS="${2:-false}"

# 1. Clean up any orphaned Gazebo server/GUI processes from prior sessions
pkill -9 -f '^gz sim' 2>/dev/null || true
pkill -9 -x gz 2>/dev/null || true
sleep 0.4

export GZ_IP="${GZ_IP:-127.0.0.1}"
export GZ_PARTITION="${GZ_PARTITION:-swarm_sim}"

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
    pkill -9 -f '^gz sim' 2>/dev/null || true
}

trap cleanup SIGINT SIGTERM EXIT

# 2. Launch Gazebo Physics & Sensor Server
gz sim -s -r -v 2 "$WORLD_FILE" &
SERVER_PID=$!

if [ "$HEADLESS" = "true" ]; then
    wait "$SERVER_PID" 2>/dev/null || true
    cleanup
    exit 0
fi

# 3. Allow Ogre2 camera render context to come online before attaching Qt GUI
sleep 1.8
QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}" gz sim -g -v 2 &
GUI_PID=$!

wait -n "$SERVER_PID" "$GUI_PID" 2>/dev/null || wait "$GUI_PID" 2>/dev/null || true
cleanup
