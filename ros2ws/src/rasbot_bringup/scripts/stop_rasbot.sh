#!/usr/bin/env bash
# Cleanly stop all running RasBot / ROS 2 launch processes.
set -euo pipefail

PATTERN='ros2 launch rasbot_bringup|uart_bridge|rplidar_node|camera_node|foxglove_bridge|async_slam_toolbox_node|controller_server|smoother_server|planner_server|route_server|behavior_server|bt_navigator|waypoint_follower|velocity_smoother|collision_monitor|opennav_docking|lifecycle_manager|robot_state_publisher|joint_state_publisher|ekf_node'

echo "Stopping RasBot processes (SIGINT)..."
pkill -INT -f "$PATTERN" 2>/dev/null || true
sleep 2
pkill -TERM -f "$PATTERN" 2>/dev/null || true
sleep 1
pkill -KILL -f "$PATTERN" 2>/dev/null || true

# Safety: guarantee ESP32-C3 motors are stopped
if [ -e /dev/ttyAMA0 ]; then
  python3 - <<'PY' 2>/dev/null || true
import serial
with serial.Serial('/dev/ttyAMA0', 115200, timeout=0.2) as s:
    s.write(b'STOP\n')
    s.flush()
PY
fi

echo "Remaining RasBot processes:"
pgrep -af "$PATTERN" || echo "  NONE (clean!)"
