#!/usr/bin/env bash
# Save current slam_toolbox map as serialized posegraph (.posegraph + .data)
# and standard occupancy grid (.pgm + .yaml) for localization mode.

set -eo pipefail

MAP_DIR="${HOME}/SLAM_KLTN_FINAL/maps"
MAP_BASE="${MAP_DIR}/warehouse_arena"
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
ls -lh "${MAP_DIR}"/warehouse_arena*
