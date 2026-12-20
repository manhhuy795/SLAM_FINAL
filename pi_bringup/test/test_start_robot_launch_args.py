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


def test_backend_env_allowlist_blocks_dangerous_loader_and_cmd_keys():
    text = SCRIPT.read_text(encoding="utf-8")
    m = re.search(r"_BACKEND_ENV_ALLOWLIST='([^']+)'", text)
    assert m, "_BACKEND_ENV_ALLOWLIST must be defined in start_robot.sh"
    pattern = re.compile(m.group(1))
    assert '[[ "$_env_key" =~ $_BACKEND_ENV_ALLOWLIST ]] || continue' in text

    for allowed in (
        "WRMS_ROS_BRIDGE_TOKEN",
        "WRMS_FLEET_API_TOKEN",
        "AGV_DEVICE_TOKEN",
        "BACKEND_URL",
        "MAP_NAME",
        "SLAM_MODE",
        "USE_EKF",
        "SLIP_AWARE",
        "LIDAR_FIX_YAW_DEG",
        "SCAN_MIN_RANGE",
        "FW_RAMP_MPS2",
        "CAMERA_PORT",
        "CAMERA_ROTATE",
        "AMR_ROBOT_ID",
        "ROS_DOMAIN_ID",
    ):
        assert pattern.match(allowed), f"Legitimate key unexpectedly blocked: {allowed}"

    for dangerous in (
        "LD_PRELOAD",
        "LD_LIBRARY_PATH",
        "PYTHONPATH",
        "PYTHONSTARTUP",
        "BASH_ENV",
        "PATH",
        "IFS",
        "ENV",
        "SHELLOPTS",
        "PS4",
        "HOME",
        "USER",
        "LIDAR_LAUNCH_CMD",
        "LIDAR_NODE_CHECK_CMD",
    ):
        assert not pattern.match(dangerous), f"Dangerous key unexpectedly allowed: {dangerous}"

    # Also execute the real bash loader block if bash is available (Linux CI & Git Bash).
    import os
    import shutil
    import subprocess
    import tempfile

    bash = (
        r"C:\Program Files\Git\bin\bash.exe"
        if os.name == "nt" and os.path.exists(r"C:\Program Files\Git\bin\bash.exe")
        else (None if os.name == "nt" else shutil.which("bash"))
    )
    if bash:
        m_block = re.search(r"(_BACKEND_ENV_ALLOWLIST=.*?\nfi)\b", text, re.S)
        assert m_block, "Could not extract backend.env loader block from start_robot.sh"
        with tempfile.TemporaryDirectory() as tmp:
            env_path = Path(tmp) / "backend.env"
            env_path.write_text(
                "LD_PRELOAD=/tmp/evil.so\n"
                "PYTHONPATH=/tmp/evil_py\n"
                "LIDAR_LAUNCH_CMD=evil_cmd\n"
                'WRMS_ROS_BRIDGE_TOKEN="safe_tok"\n'
                "MAP_NAME=from_file\n",
                encoding="utf-8",
            )
            probe = (
                "set -e\n"
                f'SCRIPT_DIR="{Path(tmp).as_posix()}"\n'
                "export MAP_NAME=from_cli\n"
                "unset LD_PRELOAD PYTHONPATH LIDAR_LAUNCH_CMD WRMS_ROS_BRIDGE_TOKEN\n"
                + m_block.group(1)
                + "\n"
                'printf "%s|%s|%s|%s|%s" '
                '"${LD_PRELOAD:-UNSET}" "${PYTHONPATH:-UNSET}" "${LIDAR_LAUNCH_CMD:-UNSET}" '
                '"${WRMS_ROS_BRIDGE_TOKEN:-UNSET}" "${MAP_NAME:-UNSET}"\n'
            )
            res = subprocess.run([bash, "-c", probe], capture_output=True, text=True, check=True)
            assert res.stdout == "UNSET|UNSET|UNSET|safe_tok|from_cli", f"Unexpected loader output: {res.stdout!r}"
