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
