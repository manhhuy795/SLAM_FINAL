#!/usr/bin/env bash
# LD14 driver supervisor. ldlidar_ros2_node opens the serial port once: after a USB
# re-enumeration (2026-12-09 19:49:16, CP2102 ttyUSB0 -> ttyUSB1) the stable by-id link
# points at the new node but the driver keeps the dead fd and /scan stops for good.
# This script runs real_lidar.launch.py on the by-id path and restarts it whenever the
# resolved device changes (major:minor:inode), the launch exits, or the driver node dies
# (e.g. 'ldlidar communication is abnormal' -> exit 1 while the static TF keeps the launch up).
# Usage: lidar_watchdog.sh [extra real_lidar.launch.py args...]
set -u

LIDAR_DEV="${LIDAR_DEV:-/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0}"
CHECK_SEC="${LIDAR_WATCHDOG_CHECK_SEC:-1}"
RESTART_DELAY_SEC="${LIDAR_WATCHDOG_RESTART_DELAY_SEC:-3}"
LIDAR_LAUNCH_CMD="${LIDAR_LAUNCH_CMD:-ros2 launch amr_hardware real_lidar.launch.py}"
# The launch outlives a dead driver (its static TF node keeps it up), so probe the node itself.
LIDAR_NODE_CHECK_CMD="${LIDAR_NODE_CHECK_CMD:-pgrep -f ldlidar_ros2_node}"
NODE_GRACE_SEC="${LIDAR_WATCHDOG_NODE_GRACE_SEC:-10}"
LAUNCH_ARGS=("$@")
child=""
started_at=0

log() { echo "[lidar_watchdog] $*"; }

dev_id() { stat -L -c '%t:%T:%i' "$LIDAR_DEV" 2>/dev/null || true; }

stop_child() {
  if [[ -n "$child" ]] && kill -0 "$child" 2>/dev/null; then
    # Background jobs of a non-interactive bash ignore SIGINT: ros2 launch shuts down on TERM.
    kill -TERM "$child" 2>/dev/null || true
    for _ in $(seq 1 25); do
      kill -0 "$child" 2>/dev/null || break
      sleep 0.2
    done
    kill -KILL "$child" 2>/dev/null || true
  fi
  pkill -f "ldlidar_ros2_node|__node:=real_lidar_mount" 2>/dev/null || true
  child=""
}

trap 'stop_child; exit 0' INT TERM

wait_dev() {
  local warned=0
  until [[ -e "$LIDAR_DEV" ]]; do
    if [[ "$warned" == "0" ]]; then
      log "waiting for $LIDAR_DEV (USB unplugged/re-enumerating?)"
      warned=1
    fi
    sleep 1
  done
}

start_child() {
  log "starting LD14 driver on $LIDAR_DEV -> $(readlink -f "$LIDAR_DEV")"
  # shellcheck disable=SC2086
  $LIDAR_LAUNCH_CMD port_name:="$LIDAR_DEV" "${LAUNCH_ARGS[@]}" &
  child=$!
  started_at=$SECONDS
}

wait_dev
current="$(dev_id)"
start_child
while true; do
  sleep "$CHECK_SEC"
  now="$(dev_id)"
  if [[ "$now" != "$current" ]]; then
    log "device changed (${current:-none} -> ${now:-none}); restarting LD14 driver"
  elif ! kill -0 "$child" 2>/dev/null; then
    log "LD14 launch exited; restarting"
  elif (( SECONDS - started_at >= NODE_GRACE_SEC )) && ! $LIDAR_NODE_CHECK_CMD >/dev/null 2>&1; then
    log "ldlidar_ros2_node is not running (no data from LD14?); restarting"
  else
    continue
  fi
  stop_child
  # Let the old /scan publisher leave the ROS graph (launch preflight rejects a live /scan).
  sleep "$RESTART_DELAY_SEC"
  wait_dev
  current="$(dev_id)"
  start_child
done
