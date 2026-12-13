"""Static checks for the AMR-01 Nav2 recovery BT and behavior_server limits (no ROS)."""

import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROOT / "pi_bringup"
HALF_TRACK = 0.125
WHEEL_MIN, WHEEL_MAX = 0.125, 0.24


def _nav2():
    return yaml.safe_load((BRINGUP / "nav2_real.yaml").read_text(encoding="utf-8"))


def _bt():
    return ET.parse(BRINGUP / "nav2_amr_bt.xml").getroot()


def test_bringup_files_are_lf_only():
    for name in ("nav2_real.yaml", "nav2_amr_bt.xml"):
        assert b"\r\n" not in (BRINGUP / name).read_bytes(), name


def test_bt_navigator_uses_custom_tree():
    bt = _nav2()["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"]
    assert bt.endswith("pi_bringup/nav2_amr_bt.xml")


def test_recovery_round_robin_backs_up_first_and_never_spins():
    round_robin = _bt().find(".//RoundRobin[@name='RecoveryActions']")
    children = [child.get("name") or child.tag for child in round_robin]
    assert children == ["ClearThenBackUp", "ClearingActions", "Wait"]
    assert _bt().find(".//Spin") is None
    first = round_robin.find("Sequence[@name='ClearThenBackUp']")
    # Jazzy BackUp also checks the current pose: clear the local costmap right before it.
    assert [c.tag for c in first] == ["ClearEntireCostmap", "BackUp"]
    assert first[0].get("service_name") == "local_costmap/clear_entirely_local_costmap"
    backup = first.find("BackUp")
    assert WHEEL_MIN <= float(backup.get("backup_speed")) <= WHEEL_MAX
    assert 0.10 <= float(backup.get("backup_dist")) <= 0.20


def test_follow_path_has_no_local_costmap_clear_retry():
    pipeline = _bt().find(".//PipelineSequence[@name='NavigateWithReplanning']")
    assert pipeline.find("FollowPath") is not None
    assert pipeline.find(".//ClearEntireCostmap[@name='ClearLocalCostmap-Context']") is None


def test_behavior_server_rotation_floor_meets_wheel_deadband():
    behavior = _nav2()["behavior_server"]["ros__parameters"]
    assert behavior["min_rotational_vel"] * HALF_TRACK >= WHEEL_MIN - 1e-9
    assert behavior["max_rotational_vel"] * HALF_TRACK <= WHEEL_MAX
    assert {"spin", "backup"} <= set(behavior["behavior_plugins"])


def test_recovery_budget_survives_a_nose_to_wall_departure():
    root = _bt().find(".//RecoveryNode[@name='NavigateRecovery']")
    assert int(root.get("number_of_retries")) >= 10


def _smooth(params, start, target, ticks=6):
    """Port of Nav2 Jazzy VelocitySmoother::smootherTimer (OPEN_LOOP, x and angular z)."""
    f = float(params["smoothing_frequency"])
    acc = (params["max_accel"][0], params["max_accel"][2])
    dec = (params["max_decel"][0], params["max_decel"][2])
    db = (params["deadband_velocity"][0], params["deadband_velocity"][2])

    def limits(c, cmd, i):
        if abs(cmd) >= abs(c) and c * cmd >= 0.0:
            return -acc[i] / f, acc[i] / f
        return dec[i] / f, -dec[i] / f

    last, out = list(start), []
    for _ in range(ticks):
        eta = 1.0
        if params["scale_velocities"]:
            for i in range(2):
                lo, hi = limits(last[i], target[i], i)
                dv = target[i] - last[i]
                e = hi / dv if dv > hi else lo / dv if dv < lo else -1.0
                if e > 0.0 and abs(1.0 - e) > abs(1.0 - eta):
                    eta = e
        nxt = []
        for i in range(2):
            lo, hi = limits(last[i], target[i], i)
            nxt.append(last[i] + min(max(eta * (target[i] - last[i]), lo), hi))
        last = nxt
        out.append(tuple(0.0 if abs(x) < db[i] else x for i, x in enumerate(nxt)))
    return out


def test_smoother_never_turns_a_drive_or_a_stop_into_a_pure_spin():
    # amr_hardware shapes |v| < 0.02 with |w| >= 0.15 as an in-place spin (inner wheel backward).
    # Field 2026-12-11: the linear deadband zeroed v while w passed -> 987 / 109 such ticks.
    p = _nav2()["velocity_smoother"]["ros__parameters"]
    cases = {
        "curve start": ((0.0, 0.0), (0.16, 1.0)),
        "spin -> drive": ((0.0, 1.35), (0.16, 0.5)),
        "stop from a curve": ((0.16, 1.0), (0.0, 0.0)),
        "stop from a tight curve": ((0.20, 1.4), (0.0, 0.0)),
    }
    for name, (start, target) in cases.items():
        for v, w in _smooth(p, start, target):
            assert not (abs(v) < 0.02 and abs(w) >= 0.15), (name, v, w)
