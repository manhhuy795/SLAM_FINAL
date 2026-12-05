#!/usr/bin/env bash
set -eo pipefail

package_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
workspace=$(cd "$package_dir/../.." && pwd)
device=${1:-/dev/ttyAMA2}

if [[ -n ${2:-} ]]; then
  config=$2
elif [[ -f "$package_dir/config/hardware_pi.yaml" ]]; then
  config="$package_dir/config/hardware_pi.yaml"
else
  config="$package_dir/config/hardware.yaml"
fi

source /etc/os-release
[[ ${VERSION_ID:-} == 24.04 && $(uname -m) == aarch64 ]] || {
  echo 'Requires Ubuntu 24.04 arm64 on Raspberry Pi 5' >&2; exit 1;
}
[[ -f /opt/ros/jazzy/setup.bash ]] || {
  echo 'Install ROS 2 Jazzy first (see PI5_DEPLOYMENT.md)' >&2; exit 1;
}
[[ $device == /dev/ttyAMA2 ]] || {
  echo "Expected Pi 5 hardware UART /dev/ttyAMA2, got: $device" >&2; exit 1;
}
[[ -e $device && -r $device && -w $device ]] || {
  echo "Supply an accessible serial device ($device); check dialout membership" >&2; exit 1;
}
id -nG | grep -qw dialout || {
  echo "Add $USER to dialout, then log out and back in" >&2; exit 1;
}
[[ -f $config ]] || {
  echo "Configuration file not found: $config" >&2; exit 1;
}

# Strict YAML schema and value validation; never overwrites user config.
python3 "$package_dir/scripts/pi5_verify.py" config --config "$config" --serial "$device"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=76
cd "$workspace"
colcon build --packages-select amr_hardware --symlink-install
source install/setup.bash
colcon test --packages-select amr_hardware --event-handlers console_direct+
colcon test-result --verbose
echo "Prepared and verified config: $config (ROS_DOMAIN_ID=76; no hardware node started)"
