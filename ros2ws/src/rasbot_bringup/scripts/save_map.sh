#!/usr/bin/env bash
set -euo pipefail

MAP_NAME="${1:-rasbot_map}"
MAPS_DIR="${2:-$HOME/RasBot/maps}"
mkdir -p "$MAPS_DIR"

echo "Saving occupancy map to ${MAPS_DIR}/${MAP_NAME}.{pgm,yaml} ..."
ros2 run nav2_map_server map_saver_cli -f "${MAPS_DIR}/${MAP_NAME}" --ros-args -p save_map_timeout:=10.0

if ros2 service list | grep -q '/slam_toolbox/serialize_map'; then
  echo "Serializing slam_toolbox posegraph to ${MAPS_DIR}/${MAP_NAME}.posegraph ..."
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '${MAPS_DIR}/${MAP_NAME}'}" || true
fi

ls -lh "${MAPS_DIR}/${MAP_NAME}"*
