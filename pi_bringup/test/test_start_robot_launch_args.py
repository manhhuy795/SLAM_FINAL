"""start_robot.sh must never hand ros2 launch an empty "name:=" argument.

ros2 launch (Jazzy ros2launch.api.parse_launch_arguments) raises
RuntimeError("malformed launch argument 'x:=' ...") for it, and the node never starts:
2026-12-12, firmware_ramp_mps2:="$FW_RAMP_MPS2" with an unset variable killed amr_hardware
(no /odom, /imu/data, /hardware/status, TF).
"""
import re
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "start_robot.sh"


def test_every_launch_argument_variable_has_a_non_empty_default():
    text = SCRIPT.read_text(encoding="utf-8")
    used = set()
    for line in text.splitlines():
        found = re.findall(r'[A-Za-z_][A-Za-z0-9_]*:="?\$\{?([A-Za-z_][A-Za-z0-9_]*)', line)
        # Allowed when the same line only adds the argument after an explicit non-empty check.
        used |= {v for v in found if f'[[ -n "${v}" ]]' not in line}
    assert used, "no name:=$VAR launch arguments found: update the test"
    missing = []
    for var in sorted(used):
        # VAR="${VAR:-default}" with a non-empty default, or a plain non-empty assignment
        # anywhere on a line (also "then VAR=true; else VAR=false").
        defaults = re.findall(rf'(?:^|[\s;]){var}="?\$\{{{var}:-([^}}]*)\}}', text, re.M)
        plain = re.findall(rf'(?:^|[\s;]){var}=(?!"?\$\{{{var}:-)("[^"]+"|[^"\s;()]+)', text, re.M)
        if not any(d.strip() for d in defaults) and not plain:
            missing.append(var)
    assert not missing, f"may expand to an empty 'name:=' launch argument: {missing}"


def test_optional_firmware_ramp_overrides_are_added_only_when_set():
    text = SCRIPT.read_text(encoding="utf-8")
    assert 'firmware_ramp_mps2:="$FW_RAMP_MPS2"' not in text
    assert 'if [[ -n "$FW_RAMP_MPS2" ]]; then HW_FW_ARGS+=' in text
    assert 'if [[ -n "$FW_BREAKAWAY" ]]; then HW_FW_ARGS+=' in text
    assert text.count('"${HW_FW_ARGS[@]}"') == 2


def test_start_robot_autoloads_backend_env_without_overwriting_caller_vars():
    text = SCRIPT.read_text(encoding="utf-8")
    assert 'if [[ -r "$SCRIPT_DIR/backend.env" ]]; then' in text
    assert 'if [[ -z "${!_env_key+x}" ]]; then' in text
    assert text.index('backend.env') < text.index('BACKEND_URL=')
