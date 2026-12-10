#!/usr/bin/env bash
# Switch the benchmark configuration A/B/C in backend.env and restart amr-robot.service.
#   A = A_baseline  (USE_EKF=0 SLIP_AWARE=0)
#   B = B_ekf       (USE_EKF=1 SLIP_AWARE=0)
#   C = C_ekf_slip  (USE_EKF=1 SLIP_AWARE=1)
# Always: SLAM_MODE=localization MAP_NAME=<map, default warehouse_arena> AUTO_RELOC=0.
# Usage: [EXTRA_PAYLOAD_KG=1.5] ./set_run_config.sh A|B|C [MAP_NAME] [--no-restart]
# EXTRA_PAYLOAD_KG = load added on top of the normal robot (default 0); recorded in run_config.
# Only these 5 keys are touched; BACKEND_URL and other lines are left as they are.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENV_FILE="${AMR_BACKEND_ENV:-$SCRIPT_DIR/backend.env}"
LABEL="${1:-}"
MAP="${2:-warehouse_arena}"
RESTART=1
for arg in "$@"; do [[ "$arg" == "--no-restart" ]] && RESTART=0; done
[[ "$MAP" == "--no-restart" ]] && MAP="warehouse_arena"

case "$LABEL" in
  A) EKF=0; SLIP=0 ;;
  B) EKF=1; SLIP=0 ;;
  C) EKF=1; SLIP=1 ;;
  *) echo "Usage: $0 A|B|C [MAP_NAME] [--no-restart]" >&2; exit 2 ;;
esac
if [[ ! "$MAP" =~ ^[A-Za-z0-9_-]{1,64}$ ]]; then
  echo "ERROR: MAP_NAME='$MAP' must match [A-Za-z0-9_-]{1,64}" >&2; exit 2
fi
PAYLOAD="${EXTRA_PAYLOAD_KG:-0}"
if [[ ! "$PAYLOAD" =~ ^[0-9]{1,2}(\.[0-9]{1,3})?$ ]]; then
  echo "ERROR: EXTRA_PAYLOAD_KG='$PAYLOAD' must be a number of kg, e.g. 1.5" >&2; exit 2
fi
if [[ ! -f "$ENV_FILE" || ! -w "$ENV_FILE" ]]; then
  echo "ERROR: cannot write $ENV_FILE (owner? try: sudo chown $USER:$USER $ENV_FILE)" >&2; exit 1
fi

# Strip CRLF, make sure the file ends with a newline before appending.
sed -i 's/\r$//' "$ENV_FILE"
[[ -n "$(tail -c1 "$ENV_FILE")" ]] && echo >> "$ENV_FILE"

for kv in "SLAM_MODE=localization" "MAP_NAME=$MAP" "AUTO_RELOC=0" "USE_EKF=$EKF" "SLIP_AWARE=$SLIP" "EXTRA_PAYLOAD_KG=$PAYLOAD"; do
  key="${kv%%=*}"
  # Also replaces "export KEY=..." / indented forms so there is exactly one effective line.
  if grep -qE "^[[:space:]]*(export[[:space:]]+)?$key=" "$ENV_FILE"; then
    sed -i -E "s|^[[:space:]]*(export[[:space:]]+)?$key=.*|$kv|" "$ENV_FILE"
  else
    echo "$kv" >> "$ENV_FILE"
  fi
done

echo "--- $ENV_FILE (config $LABEL):"
grep -E "^(SLAM_MODE|MAP_NAME|AUTO_RELOC|USE_EKF|SLIP_AWARE|EXTRA_PAYLOAD_KG)=" "$ENV_FILE"

if [[ "$RESTART" == "1" ]]; then
  sudo systemctl restart amr-robot.service
  echo "amr-robot.service restarted with config $LABEL. Wait ~60 s, then verify:"
  echo "  sudo cat /proc/\$(pgrep -of start_robot.sh)/environ | tr '\\0' '\\n' | grep -E '^(USE_EKF|SLIP_AWARE|MAP_NAME|SLAM_MODE|AUTO_RELOC|EXTRA_PAYLOAD_KG)='"
  if [[ "$EKF" == "1" ]]; then
    echo "  ROS_DOMAIN_ID=0 ros2 param get /slip_aware_odom enable_inflation   # expect $([[ $SLIP == 1 ]] && echo True || echo False)"
  fi
fi
