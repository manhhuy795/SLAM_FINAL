#!/usr/bin/env bash
# Single-command bringup for real AMR on Raspberry Pi 5:
#   amr_hardware + LDLiDAR LD14 + scan_fix + slam_toolbox + Nav2 (+ optional web_bridge)
# Usage:
#   ./start_robot.sh                         # without web_bridge
#   ./start_robot.sh http://192.168.1.10:8000  # with web_bridge to Windows backend

set -eo pipefail

BACKEND_URL="${1:-${BACKEND_URL:-${WEB_SERVER_URL:-}}}"
LIDAR_X="${LIDAR_X:-0.0}"
LIDAR_Y="${LIDAR_Y:-0.0}"
LIDAR_Z="${LIDAR_Z:-0.15}"
LIDAR_YAW="${LIDAR_YAW:--0.045}"
SCAN_MIN_RANGE="${SCAN_MIN_RANGE:-0.16}"
SLAM_MODE="${SLAM_MODE:-mapping}"
# Saved slam_toolbox map under $ROOT_DIR/maps/<MAP_NAME>.{posegraph,data} (localization) and
# the default name reported to the web UI / benchmark run_config (both modes).
MAP_NAME="${MAP_NAME:-warehouse_arena}"
if [[ ! "$MAP_NAME" =~ ^[A-Za-z0-9_-]{1,64}$ ]]; then
  echo "[start_robot] ERROR: MAP_NAME='$MAP_NAME' must match [A-Za-z0-9_-]{1,64}" >&2
  exit 1
fi
USE_EKF="${USE_EKF:-0}"
SLIP_AWARE="${SLIP_AWARE:-1}"   # with USE_EKF=1: 1 = slip-aware EKF, 0 = standard EKF (A/B)
AUTO_RELOC="${AUTO_RELOC:-0}"
if [[ "$USE_EKF" != "1" && "$SLIP_AWARE" == "1" ]]; then
  echo "[start_robot] WARNING: SLIP_AWARE=1 has no effect when USE_EKF=0 (slip_aware_odom/EKF not running); exporting SLIP_AWARE_EFFECTIVE=0" >&2
  SLIP_AWARE_EFFECTIVE="0"
elif [[ "$USE_EKF" == "1" && "$SLIP_AWARE" == "1" ]]; then
  SLIP_AWARE_EFFECTIVE="1"
else
  SLIP_AWARE_EFFECTIVE="0"
fi
export SLIP_AWARE_EFFECTIVE
IMU_YAW_SIGN="${IMU_YAW_SIGN:-1}"
FLIGHT_LOG="${FLIGHT_LOG:-1}"
ENABLE_CAMERA="${ENABLE_CAMERA:-1}"
LIDAR_WATCHDOG="${LIDAR_WATCHDOG:-1}"  # 1 = restart LD14 driver after USB re-enumeration
CAMERA_PORT="${CAMERA_PORT:-8081}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
LOG_DIR="$ROOT_DIR/logs"
MAPS_DIR="$ROOT_DIR/maps"
MAP_BASE="$MAPS_DIR/$MAP_NAME"
mkdir -p "$LOG_DIR"
RUN_TS="$(date +%Y%m%d_%H%M%S)"
FLIGHT_FILE="$LOG_DIR/flight_${RUN_TS}.jsonl"

source /opt/ros/jazzy/setup.bash
source "$ROOT_DIR/ros2_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Clean up any leftover orphan ROS2/driver processes holding UART/USB ports
pkill -f "lidar_watchdog\.sh|real_lidar\.launch|ldlidar_ros2_node|/amr_hardware/|scan_fix\.py|flight_recorder\.py|slip_aware_odom\.py|relocalization_monitor\.py|camera_stream\.py|ekf_node|slam_toolbox_node|/nav2_|/web_bridge/" 2>/dev/null || true
sleep 1
rm -f /dev/shm/fastrtps_* 2>/dev/null || true

wait_for_topic() {
  local topic="$1"
  local timeout_sec="$2"
  local required="${3:-0}"
  echo "  [wait] Waiting for $topic (up to ${timeout_sec}s)..."
  for ((i=0; i<timeout_sec; i++)); do
    if timeout 2 ros2 topic echo "$topic" --once >/dev/null 2>&1; then
      echo "  [wait] $topic is ready!"
      return 0
    fi
    sleep 1
  done
  if [[ "$required" == "1" ]]; then
    echo "  [wait] ERROR: required topic $topic not ready after ${timeout_sec}s!" >&2
    return 1
  fi
  echo "  [wait] WARN: $topic not ready after ${timeout_sec}s, continuing..."
  return 0
}

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo ""
  echo "[start_robot] Stopping all ROS2 nodes..."
  for pid in "${PIDS[@]}"; do
    pkill -P "$pid" 2>/dev/null || true
    kill "$pid" 2>/dev/null || true
  done
  pkill -f "lidar_watchdog\.sh|real_lidar\.launch|ldlidar_ros2_node|/amr_hardware/|scan_fix\.py|flight_recorder\.py|slip_aware_odom\.py|relocalization_monitor\.py|camera_stream\.py|ekf_node|slam_toolbox_node|/nav2_|/web_bridge/" 2>/dev/null || true
  wait 2>/dev/null || true
  if [[ "$FLIGHT_LOG" == "1" && -f "$FLIGHT_FILE" ]]; then
    echo "[start_robot] Saved flight telemetry: $FLIGHT_FILE"
  fi
  echo "[start_robot] Stopped cleanly."
}
trap cleanup INT TERM EXIT

if [[ "$USE_EKF" == "1" ]]; then
  echo "[1/5] Starting amr_hardware (/dev/ttyAMA2, IMU->EKF mode)..."
  ros2 launch amr_hardware hardware.launch.py publish_odom_tf:=false imu_yaw_sign:="$IMU_YAW_SIGN" &
  PIDS+=($!)
  sleep 3
  if [[ "$SLIP_AWARE" == "1" ]]; then SLIP_INFLATE=true; else SLIP_INFLATE=false; fi
  echo "[1b/5] Starting slip_aware_odom (/odom + /imu/data -> /odom_slip_aware, inflation=$SLIP_INFLATE)..."
  python3 "$SCRIPT_DIR/slip_aware_odom.py" --ros-args -p enable_inflation:="$SLIP_INFLATE" &
  PIDS+=($!)
  echo "[1c/5] Starting robot_localization EKF (ekf.yaml)..."
  ros2 run robot_localization ekf_node --ros-args --params-file "$SCRIPT_DIR/ekf.yaml" &
  PIDS+=($!)
  sleep 3
else
  echo "[1/5] Starting amr_hardware (/dev/ttyAMA2, publishing /odom + /imu/data)..."
  ros2 launch amr_hardware hardware.launch.py publish_odom_tf:=true imu_yaw_sign:="$IMU_YAW_SIGN" &
  PIDS+=($!)
  sleep 3
fi

echo "[2/5] Starting scan_fix (min_range_m=$SCAN_MIN_RANGE) & LDLiDAR LD14..."
python3 "$SCRIPT_DIR/scan_fix.py" --ros-args -p min_range_m:="$SCAN_MIN_RANGE" &
PIDS+=($!)
LIDAR_MOUNT_ARGS=(publish_mount_tf:=true x:="$LIDAR_X" y:="$LIDAR_Y" z:="$LIDAR_Z"
  roll:=0.0 pitch:=0.0 yaw:="$LIDAR_YAW")
if [[ "$LIDAR_WATCHDOG" == "1" ]]; then
  # Restarts the driver on the stable by-id port after a USB re-enumeration.
  bash "$SCRIPT_DIR/lidar_watchdog.sh" "${LIDAR_MOUNT_ARGS[@]}" &
else
  ros2 launch amr_hardware real_lidar.launch.py "${LIDAR_MOUNT_ARGS[@]}" &
fi
PIDS+=($!)
wait_for_topic /odom 15
wait_for_topic /scan_fixed 15

if [[ "$SLAM_MODE" == "localization" ]]; then
  if [[ ! -f "${MAP_BASE}.posegraph" || ! -f "${MAP_BASE}.data" ]]; then
    echo "[3/5] ERROR: SLAM_MODE=localization requested but ${MAP_BASE}.{posegraph,data} is missing! Refusing to fall back to mapping." >&2
    exit 1
  fi
  # localization_launch.py takes a single params file, so write a runtime copy of
  # slam_localization.yaml whose only difference is map_file_name (the tracked file stays as is).
  SLAM_LOC_PARAMS="${XDG_RUNTIME_DIR:-/tmp}/amr_slam_localization_${MAP_NAME}.yaml"
  sed -E "s#^([[:space:]]*map_file_name:[[:space:]]*).*\$#\1${MAP_BASE}#" \
    "$SCRIPT_DIR/slam_localization.yaml" > "$SLAM_LOC_PARAMS"
  if ! grep -qxE "[[:space:]]*map_file_name:[[:space:]]*${MAP_BASE}" "$SLAM_LOC_PARAMS"; then
    echo "[3/5] ERROR: could not set map_file_name=${MAP_BASE} in $SLAM_LOC_PARAMS" >&2
    exit 1
  fi
  echo "[3/5] Starting slam_toolbox LOCALIZATION (map=${MAP_NAME}, params=$SLAM_LOC_PARAMS)..."
  ros2 launch slam_toolbox localization_launch.py use_sim_time:=false \
    slam_params_file:="$SLAM_LOC_PARAMS" &
  PIDS+=($!)
else
  echo "[3/5] Starting slam_toolbox MAPPING (slam_real.yaml; save it from the web UI as a named map)..."
  ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
    slam_params_file:="$SCRIPT_DIR/slam_real.yaml" &
  PIDS+=($!)
fi
wait_for_topic /map 25 1

if [[ "$AUTO_RELOC" == "1" ]]; then
  if [[ "$SLAM_MODE" == "localization" ]]; then ALLOW_RELOC=true; else ALLOW_RELOC=false; fi
  echo "[3b/5] Starting relocalization_monitor (allow_relocalize=$ALLOW_RELOC)..."
  python3 "$SCRIPT_DIR/relocalization_monitor.py" --ros-args -p allow_relocalize:="$ALLOW_RELOC" &
  PIDS+=($!)
fi

echo "[4/5] Starting Nav2 (nav2_real.yaml)..."
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=false \
  params_file:="$SCRIPT_DIR/nav2_real.yaml" &
PIDS+=($!)

if [[ -n "$BACKEND_URL" ]]; then
  sleep 4
  echo "[5/5] Starting web_bridge -> $BACKEND_URL ..."
  # Run configuration recorded in each benchmark summary.json (web_bridge/measurement.py).
  SLAM_MODE="$SLAM_MODE" MAP_NAME="$MAP_NAME" AMR_MAPS_DIR="$MAPS_DIR" USE_EKF="$USE_EKF" SLIP_AWARE="$SLIP_AWARE" SLIP_AWARE_EFFECTIVE="$SLIP_AWARE_EFFECTIVE" AUTO_RELOC="$AUTO_RELOC" AMR_BRINGUP_DIR="$SCRIPT_DIR" ros2 launch web_bridge web_bridge.launch.py \
    use_sim_time:=false telemetry_source:=HARDWARE telemetry_only:=false backend_url:="$BACKEND_URL" &
  PIDS+=($!)
else
  echo "[5/5] web_bridge skipped (pass backend URL as arg 1 to enable)."
fi

if [[ "$FLIGHT_LOG" == "1" ]]; then
  echo "[log] Starting 5 Hz black-box flight recorder -> $FLIGHT_FILE"
  python3 "$SCRIPT_DIR/flight_recorder.py" "$FLIGHT_FILE" &
  PIDS+=($!)
fi

if [[ "$ENABLE_CAMERA" == "1" && -f "$SCRIPT_DIR/camera_stream.py" ]]; then
  CAM_DEV="${CAMERA_DEVICE:-}"
  if [[ -z "$CAM_DEV" ]]; then
    if [[ -e /dev/video0 ]]; then CAM_DEV=0
    elif [[ -e /dev/video1 ]]; then CAM_DEV=1
    fi
  fi
  if [[ -n "$CAM_DEV" ]]; then
    CAM_W="${CAMERA_WIDTH:-1280}"
    CAM_H="${CAMERA_HEIGHT:-720}"
    CAM_FPS="${CAMERA_FPS:-10}"
    CAM_ROT="${CAMERA_ROTATE:-0}"
    if [[ -f "$SCRIPT_DIR/camera_setup.sh" ]]; then
      bash "$SCRIPT_DIR/camera_setup.sh" "/dev/video${CAM_DEV}" || true
    fi
    echo "[cam] Starting Tier-3 USB webcam server (/dev/video${CAM_DEV}, ${CAM_W}x${CAM_H}@${CAM_FPS}, rot=${CAM_ROT}) on :$CAMERA_PORT..."
    python3 "$SCRIPT_DIR/camera_stream.py" --device "$CAM_DEV" --port "$CAMERA_PORT" --width "$CAM_W" --height "$CAM_H" --fps "$CAM_FPS" --rotate "$CAM_ROT" &
    PIDS+=($!)
  else
    echo "[cam] skipped (no /dev/video0 or /dev/video1)"
  fi
fi

echo ""
echo "[start_robot] All nodes running. Robot starts in safe STARTUP_ESTOP."
echo "  Clear ESTOP: ros2 topic pub --once /hardware/emergency_stop std_msgs/msg/Bool '{data: false}'"
echo "  Press Ctrl+C to stop everything."
wait
