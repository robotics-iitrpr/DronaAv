#!/bin/bash
# Safely terminate all Gazebo and ROS 2 drone_sim processes on both Native Linux & WSL
pkill -9 -x ruby 2>/dev/null || true
pkill -9 -x gz 2>/dev/null || true
pkill -9 -x parameter_bridge 2>/dev/null || true
killall -9 ruby gz parameter_bridge 2>/dev/null || true
pkill -9 -f "[v]irtual_structure_generator" 2>/dev/null || true
pkill -9 -f "[p]luto_drift_controller" 2>/dev/null || true
pkill -9 -f "[p]luto_to_gazebo_adapter" 2>/dev/null || true
pkill -9 -f "[a]ruco_vision_localizer" 2>/dev/null || true
pkill -9 -f "[w]eb_camera_hud_server" 2>/dev/null || true
pkill -9 -f "[p]luto_hardware_bridge" 2>/dev/null || true
echo "All simulation instances stopped."
exit 0
