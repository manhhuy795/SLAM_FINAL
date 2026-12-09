"""Static checks: LD14 driver runs under lidar_watchdog.sh on the stable by-id port."""

from pathlib import Path

BRINGUP = Path(__file__).resolve().parents[1]
BY_ID = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def test_scripts_are_lf_only():
    for name in ("lidar_watchdog.sh", "start_robot.sh"):
        assert b"\r\n" not in (BRINGUP / name).read_bytes(), name


def test_watchdog_uses_by_id_and_term_shutdown():
    text = (BRINGUP / "lidar_watchdog.sh").read_text(encoding="utf-8")
    assert BY_ID in text
    assert 'port_name:="$LIDAR_DEV"' in text
    # Background jobs of a non-interactive bash ignore SIGINT; TERM stops ros2 launch cleanly.
    assert 'kill -TERM "$child"' in text and "kill -INT" not in text
    assert "stat -L -c '%t:%T:%i'" in text
    # Driver death must be detected even though the launch (static TF) keeps running.
    assert "pgrep -f ldlidar_ros2_node" in text


def test_start_robot_runs_lidar_under_watchdog_and_cleans_it_up():
    text = (BRINGUP / "start_robot.sh").read_text(encoding="utf-8")
    assert 'LIDAR_WATCHDOG="${LIDAR_WATCHDOG:-1}"' in text
    assert 'bash "$SCRIPT_DIR/lidar_watchdog.sh" "${LIDAR_MOUNT_ARGS[@]}" &' in text
    assert text.count('pkill -f "lidar_watchdog\\.sh|real_lidar\\.launch|') == 2
