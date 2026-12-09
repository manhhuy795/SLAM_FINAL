#!/usr/bin/env bash
# Lock manual exposure and white balance on the AMR-01 Tier-3 USB webcam via v4l2-ctl.
# Usage:
#   ./camera_setup.sh [/dev/video0]
#   CAM_EXPOSURE=150 CAM_WB_TEMP=4500 ./camera_setup.sh /dev/video0
#
# Check native uncropped MJPG sensor resolutions (prefer 1280x720):
#   v4l2-ctl -d /dev/video0 --list-formats-ext
#
# Non-fatal by design: missing controls or missing v4l2-ctl log a warning and exit 0.

set -u

DEV="${1:-/dev/video${CAMERA_DEVICE:-0}}"
CAM_EXPOSURE="${CAM_EXPOSURE:-150}"
CAM_WB_TEMP="${CAM_WB_TEMP:-4500}"

if [[ ! -e "$DEV" ]]; then
  echo "[cam-setup] WARN: device $DEV not found, skipping v4l2 control setup." >&2
  exit 0
fi

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "[cam-setup] WARN: v4l2-ctl not installed (install with: sudo apt install -y v4l-utils); skipping." >&2
  exit 0
fi

echo "[cam-setup] Available V4L2 controls on $DEV:"
CONTROLS="$(v4l2-ctl -d "$DEV" -l 2>&1 || true)"
printf '%s\n' "$CONTROLS"

set_ctrl_if_supported() {
  local primary="$1"
  local fallback="$2"
  local value="$3"
  local target=""

  if printf '%s\n' "$CONTROLS" | grep -Eq "(^|[[:space:]])${primary}[[:space:]]+0x"; then
    target="$primary"
  elif [[ -n "$fallback" ]] && printf '%s\n' "$CONTROLS" | grep -Eq "(^|[[:space:]])${fallback}[[:space:]]+0x"; then
    target="$fallback"
  fi

  if [[ -z "$target" ]]; then
    echo "[cam-setup] WARN: control '${primary}' not supported on $DEV — skipped." >&2
    return 0
  fi

  if v4l2-ctl -d "$DEV" -c "${target}=${value}" >/dev/null 2>&1; then
    echo "[cam-setup] Set ${target}=${value} on $DEV"
  else
    echo "[cam-setup] WARN: failed to set ${target}=${value} on $DEV — skipped." >&2
  fi
}

# 1 = Manual Mode on UVC auto_exposure / exposure_auto
set_ctrl_if_supported "auto_exposure" "exposure_auto" "1"
set_ctrl_if_supported "exposure_time_absolute" "exposure_absolute" "$CAM_EXPOSURE"
set_ctrl_if_supported "white_balance_automatic" "white_balance_temperature_auto" "0"
set_ctrl_if_supported "white_balance_temperature" "" "$CAM_WB_TEMP"

exit 0
