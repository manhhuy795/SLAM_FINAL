#!/usr/bin/env bash
# Save current slam_toolbox map as serialized posegraph (.posegraph + .data)
# and standard occupancy grid (.pgm + .yaml) for localization mode.

set -eo pipefail

# Usage: ./save_arena_map.sh [MAP_NAME]   (default: warehouse_arena)
MAP_NAME="${1:-${MAP_NAME:-warehouse_arena}}"
if [[ ! "$MAP_NAME" =~ ^[A-Za-z0-9_-]{1,64}$ ]]; then
  echo "ERROR: MAP_NAME='$MAP_NAME' must match [A-Za-z0-9_-]{1,64}" >&2
  exit 1
fi
MAP_DIR="${HOME}/SLAM_KLTN_FINAL/maps"
MAP_BASE="${MAP_DIR}/${MAP_NAME}"
mkdir -p "$MAP_DIR"

source /opt/ros/jazzy/setup.bash
if [[ -f "${HOME}/SLAM_KLTN_FINAL/ros2_ws/install/setup.bash" ]]; then
  source "${HOME}/SLAM_KLTN_FINAL/ros2_ws/install/setup.bash"
fi

export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 daemon stop >/dev/null 2>&1 || true

echo "[1/2] Serializing slam_toolbox posegraph -> ${MAP_BASE}.posegraph ..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '${MAP_BASE}'}"

echo "[2/2] Saving standard occupancy grid (.pgm + .yaml)..."
ros2 run nav2_map_server map_saver_cli -f "${MAP_BASE}" --ros-args -p save_map_timeout:=10.0 || true

echo ""
echo "=== Saved map files ==="
ls -lh "${MAP_BASE}".*
