#!/usr/bin/env bash
# Single-command bringup for real AMR on Raspberry Pi 5:
#   amr_hardware + LDLiDAR LD14 + scan_fix + slam_toolbox + Nav2 (+ optional web_bridge)
# Usage:
#   ./start_robot.sh                         # without web_bridge
#   ./start_robot.sh http://192.168.1.10:8000  # with web_bridge to Windows backend

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Auto-load allowlisted keys from pi_bringup/backend.env when launched manually
# (outside systemd EnvironmentFile) without executing shell commands, clobbering
# caller overrides, or accepting dangerous loader/shell keys (LD_*, PYTHON*, PATH, *_CMD).
_BACKEND_ENV_ALLOWLIST='^(WRMS_[A-Za-z0-9_]+|AGV_[A-Za-z0-9_]+|AMR_ROBOT_ID|BACKEND_URL|WEB_SERVER_URL|MAP_NAME|SLAM_MODE|USE_EKF|SLIP_AWARE|AUTO_RELOC|EXTRA_PAYLOAD_KG|IMU_YAW_SIGN|LIDAR_(X|Y|Z|YAW|FIX_YAW_DEG|FIX_X|FIX_Y|WATCHDOG|DEV|WATCHDOG_CHECK_SEC|WATCHDOG_RESTART_DELAY_SEC|WATCHDOG_NODE_GRACE_SEC)|SCAN_(MIN_RANGE|STAMP_MIDPOINT_FRACTION|STAMP_OFFSET_SEC)|FW_(RAMP_MPS2|RAMP_PROP|BREAKAWAY)|FLIGHT_LOG|ENABLE_CAMERA|CAMERA_(DEVICE|PORT|WIDTH|HEIGHT|FPS|ROTATE)|CAM_(EXPOSURE|WB_TEMP)|ROS_DOMAIN_ID)$'
if [[ -r "$SCRIPT_DIR/backend.env" ]]; then
  while IFS= read -r _env_line || [[ -n "$_env_line" ]]; do
    _env_line="${_env_line%$'\r'}"
    [[ "$_env_line" =~ ^[[:space:]]*(#|$) ]] && continue
    if [[ "$_env_line" =~ ^[[:space:]]*(export[[:space:]]+)?([A-Za-z_][A-Za-z0-9_]*)=(.*)$ ]]; then
      _env_key="${BASH_REMATCH[2]}"
      _env_val="${BASH_REMATCH[3]}"
      [[ "$_env_key" =~ $_BACKEND_ENV_ALLOWLIST ]] || continue
      _env_val="${_env_val#\"}"; _env_val="${_env_val%\"}"
      _env_val="${_env_val#\'}"; _env_val="${_env_val%\'}"
      if [[ -z "${!_env_key+x}" ]]; then
        export "$_env_key=$_env_val"
      fi
    fi
  done < "$SCRIPT_DIR/backend.env"
fi

BACKEND_URL="${1:-${BACKEND_URL:-${WEB_SERVER_URL:-}}}"
LIDAR_X="${LIDAR_X:-0.0}"
LIDAR_Y="${LIDAR_Y:-0.0}"
LIDAR_Z="${LIDAR_Z:-0.15}"
LIDAR_YAW="${LIDAR_YAW:--0.045}"
SCAN_MIN_RANGE="${SCAN_MIN_RANGE:-0.16}"
SCAN_STAMP_MIDPOINT_FRACTION="${SCAN_STAMP_MIDPOINT_FRACTION:-0.5}"
SCAN_STAMP_OFFSET_SEC="${SCAN_STAMP_OFFSET_SEC:-0.0}"
# Real LiDAR pose minus the declared LIDAR_X/Y/YAW, applied to the beams by scan_fix.py.
# Recalibrated 2026-12-20 via tools/calibrate_lidar_mount.py (158 SLAM corrections,
# RMS 4.5 -> 1.8 cm). Whenever the LiDAR is touched: drive a run and rerun calibrate_lidar_mount.py.
# Keep LIDAR_X/Y/YAW as they were when the map was built (changing them smears the saved map).
LIDAR_FIX_YAW_DEG="${LIDAR_FIX_YAW_DEG:--1.7}"
LIDAR_FIX_X="${LIDAR_FIX_X:--0.031}"
LIDAR_FIX_Y="${LIDAR_FIX_Y:-0.005}"
# rclpy refuses an integer ("0") for a double parameter: always pass a decimal point.
for _v in SCAN_MIN_RANGE SCAN_STAMP_MIDPOINT_FRACTION SCAN_STAMP_OFFSET_SEC LIDAR_FIX_YAW_DEG LIDAR_FIX_X LIDAR_FIX_Y; do
  LC_ALL=C printf -v "$_v" '%.4f' "${!_v}"
done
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
# Optional firmware ramp override (empty = hardware.yaml). Rollback without reflash:
# FW_RAMP_MPS2=0.20 FW_RAMP_PROP=false in backend.env, then restart amr-robot.service.
FW_RAMP_MPS2="${FW_RAMP_MPS2:-}"
FW_RAMP_PROP="${FW_RAMP_PROP:-}"
# Breakaway assist (true/false, or 80-150 = on with that hold PWM; empty = hardware.yaml, off). Rollback: FW_BREAKAWAY=false + restart.
FW_BREAKAWAY="${FW_BREAKAWAY:-}"; FW_BREAKAWAY="${FW_BREAKAWAY,,}"
# A typo here must not keep amr_hardware from starting: ignore it and drive without the assist.
if [[ -n "$FW_BREAKAWAY" && ! "$FW_BREAKAWAY" =~ ^(true|false|0|1|[89][0-9]|1[0-4][0-9]|150)$ ]]; then
  echo "[start_robot] WARNING: FW_BREAKAWAY='$FW_BREAKAWAY' ignored (use true, false or 80-150); assist OFF" >&2
  FW_BREAKAWAY="false"
fi
# Pass each override only when set: ros2 launch rejects an empty "name:=" argument
# (RuntimeError: malformed launch argument) and amr_hardware would never start.
HW_FW_ARGS=()
if [[ -n "$FW_RAMP_MPS2" ]]; then HW_FW_ARGS+=("firmware_ramp_mps2:=$FW_RAMP_MPS2"); fi
if [[ -n "$FW_RAMP_PROP" ]]; then HW_FW_ARGS+=("firmware_ramp_proportional:=$FW_RAMP_PROP"); fi
if [[ -n "$FW_BREAKAWAY" ]]; then HW_FW_ARGS+=("firmware_breakaway_assist:=$FW_BREAKAWAY"); fi
FLIGHT_LOG="${FLIGHT_LOG:-1}"
ENABLE_CAMERA="${ENABLE_CAMERA:-1}"
LIDAR_WATCHDOG="${LIDAR_WATCHDOG:-1}"  # 1 = restart LD14 driver after USB re-enumeration
CAMERA_PORT="${CAMERA_PORT:-8081}"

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
  ros2 launch amr_hardware hardware.launch.py publish_odom_tf:=false imu_yaw_sign:="$IMU_YAW_SIGN" \
    "${HW_FW_ARGS[@]}" &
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
  ros2 launch amr_hardware hardware.launch.py publish_odom_tf:=true imu_yaw_sign:="$IMU_YAW_SIGN" \
    "${HW_FW_ARGS[@]}" &
  PIDS+=($!)
  sleep 3
fi

echo "[2/5] Starting scan_fix (min_range_m=$SCAN_MIN_RANGE, stamp_midpoint_fraction=$SCAN_STAMP_MIDPOINT_FRACTION, stamp_offset_sec=$SCAN_STAMP_OFFSET_SEC, mount_fix=$LIDAR_FIX_YAW_DEG deg/$LIDAR_FIX_X/$LIDAR_FIX_Y m) & LDLiDAR LD14..."
python3 "$SCRIPT_DIR/scan_fix.py" --ros-args \
  -p min_range_m:="$SCAN_MIN_RANGE" \
  -p stamp_midpoint_fraction:="$SCAN_STAMP_MIDPOINT_FRACTION" \
  -p stamp_offset_sec:="$SCAN_STAMP_OFFSET_SEC" \
  -p mount_yaw_deg:="$LIDAR_FIX_YAW_DEG" \
  -p mount_x_m:="$LIDAR_FIX_X" \
  -p mount_y_m:="$LIDAR_FIX_Y" &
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
