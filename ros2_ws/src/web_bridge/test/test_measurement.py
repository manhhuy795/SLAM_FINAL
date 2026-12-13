"""Arrival measurement: SE(2) BaseJump, decomposition, timezone, config flags, recovery tracker."""

from datetime import datetime, timezone
import hashlib
import math

import pytest

from web_bridge.measurement import (
    HCM_TZ,
    imu_health,
    MapOdomHistory,
    RecoveryReasonTracker,
    SettleDetector,
    build_arrival,
    collect_run_config,
    consistent_map_pose,
    decompose_map_displacement,
    evaluate_config_flags,
    format_iso_hcm,
    is_yaw_controlled,
    make_snapshot,
    normalize_iso_hcm,
    se2_base_jump,
    se2_compose,
    se2_inverse,
    se2_jump,
    wrap_angle,
)


def run(detector, samples, dt=0.05):
    """samples: list of (vx, wz); returns (result, time of decision)."""
    t = detector.start
    for vx, wz in samples:
        result = detector.update(t, vx, wz)
        if result is not None:
            return result, t
        t += dt
    return None, t


def test_settles_after_half_second_of_stillness():
    det = SettleDetector(10.0)
    result, t = run(det, [(0.15, 0.0)] * 6 + [(0.005, 0.01)] * 20)
    assert result == "settled"
    assert t == pytest.approx(10.80)
    assert det.elapsed() == pytest.approx(0.80)


def test_motion_restarts_the_still_window():
    det = SettleDetector(0.0)
    samples = [(0.0, 0.0)] * 8 + [(0.0, 0.05)] + [(0.0, 0.0)] * 11
    result, t = run(det, samples)
    assert result == "settled"
    assert t == pytest.approx(0.95)


@pytest.mark.parametrize("vx, wz", [(0.01, 0.0), (-0.012, 0.0), (0.0, 0.02), (0.0, -0.03)])
def test_thresholds_are_strict(vx, wz):
    det = SettleDetector(0.0)
    result, _ = run(det, [(vx, wz)] * 80)
    assert result == "timeout"
    assert det.elapsed() == pytest.approx(3.0, abs=0.06)


def test_stale_odom_never_counts_as_still():
    det = SettleDetector(0.0)
    t = 0.0
    while det.update(t, 0.0, 0.0, fresh=False) is None:
        t += 0.1
    assert det.result == "timeout"
    assert det.update(t + 1.0, 0.0, 0.0) == "timeout"


def test_missing_odom_is_not_still():
    det = SettleDetector(0.0, timeout_s=0.3)
    assert run(det, [(None, None)] * 10)[0] == "timeout"


def test_wrap_angle_and_se2_compose_inverse():
    assert wrap_angle(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    assert wrap_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)

    a = (1.25, -0.75, 0.85)
    b = (-0.4, 0.9, -2.1)
    ident = se2_compose(a, se2_inverse(a))
    assert ident[0] == pytest.approx(0.0, abs=1e-12)
    assert ident[1] == pytest.approx(0.0, abs=1e-12)
    assert ident[2] == pytest.approx(0.0, abs=1e-12)
    recovered_b = se2_compose(se2_inverse(a), se2_compose(a, b))
    assert recovered_b[0] == pytest.approx(b[0], abs=1e-12)
    assert recovered_b[1] == pytest.approx(b[1], abs=1e-12)
    assert recovered_b[2] == pytest.approx(b[2], abs=1e-12)


def test_se2_jump_pure_translation_and_rotation():
    assert se2_jump((1.0, 2.0, 0.3), (1.03, 2.04, 0.3))[0] == pytest.approx(5.0)
    cm, deg = se2_jump((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(10)))
    assert cm == pytest.approx(0.0, abs=1e-9)
    assert deg == pytest.approx(10.0)


def test_se2_jump_wraps_across_pi():
    cm, deg = se2_jump((0.5, 0.5, math.radians(179)), (0.5, 0.5, math.radians(-179)))
    assert cm == pytest.approx(0.0, abs=1e-9)
    assert deg == pytest.approx(2.0)


def test_se2_base_jump_analytical_rotation_around_odom_origin():
    # map->odom rotates 10 deg around odom origin while robot is at (1.7, -0.3) in odom.
    # Analytical displacement = chord 2 * r * sin(theta/2)
    t_old = (0.0, 0.0, 0.0)
    theta = math.radians(10.0)
    t_new = (0.0, 0.0, theta)
    p_odom = (1.7, -0.3, 0.4)

    expected_cm = 2.0 * math.hypot(1.7, -0.3) * math.sin(theta / 2.0) * 100.0
    jump_cm, jump_deg = se2_base_jump(t_old, t_new, p_odom)
    assert jump_cm == pytest.approx(expected_cm, abs=1e-9)
    assert jump_deg == pytest.approx(10.0, abs=1e-9)


def test_se2_base_jump_zero_when_robot_at_odom_origin():
    # Pure rotation around odom origin when p_odom is at origin -> BaseJump_cm == 0
    jump_cm, jump_deg = se2_base_jump((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(10.0)), (0.0, 0.0, 1.2))
    assert jump_cm == pytest.approx(0.0, abs=1e-12)
    assert jump_deg == pytest.approx(10.0, abs=1e-9)


def test_se2_base_jump_zero_when_tf_rotates_around_robot_even_with_large_tf_jump():
    # Rotate map->odom by 10 deg around the robot's map position (1.7, -0.3):
    # base_link in map stays fixed (BaseJump == 0) while map->odom origin moves ~30.1 cm (TfJump)!
    p_odom = (1.7, -0.3, 0.2)
    t_old = (0.0, 0.0, 0.0)
    theta = math.radians(10.0)
    # Choose t_new so T_new o p_odom == (1.7, -0.3, 0.2 + theta)
    c, s = math.cos(theta), math.sin(theta)
    tx = 1.7 - (c * 1.7 - s * (-0.3))
    ty = -0.3 - (s * 1.7 + c * (-0.3))
    t_new = (tx, ty, theta)

    tf_cm, tf_deg = se2_jump(t_old, t_new)
    base_cm, base_deg = se2_base_jump(t_old, t_new, p_odom)
    assert tf_cm > 29.0
    assert tf_deg == pytest.approx(10.0, abs=1e-9)
    assert base_cm == pytest.approx(0.0, abs=1e-9)
    assert base_deg == pytest.approx(10.0, abs=1e-9)


def test_decomposition_residual_is_zero_with_combined_odom_motion_and_slam_rotation():
    t_old = (0.2, -0.1, math.radians(5.0))
    t_new = (0.24, -0.07, math.radians(15.0))  # +10 deg + translation
    p_odom_succ = (1.70, -0.30, 0.5)
    p_odom_settled = (1.73, -0.26, 0.55)  # 5.0 cm real odom travel

    succ_map = se2_compose(t_old, p_odom_succ)
    settled_map = se2_compose(t_new, p_odom_settled)

    decomp = decompose_map_displacement(
        succ_map, settled_map, t_old, t_new, p_odom_succ, p_odom_settled
    )
    assert decomp["odom_travel_cm"] == pytest.approx(5.0, abs=1e-9)
    assert decomp["decomp_residual_cm"] == pytest.approx(0.0, abs=1e-9)
    expected_base_cm, expected_base_deg = se2_base_jump(t_old, t_new, p_odom_settled)
    assert decomp["map_odom_base_jump_cm"] == pytest.approx(expected_base_cm, abs=1e-9)
    assert decomp["map_odom_base_jump_deg"] == pytest.approx(expected_base_deg, abs=1e-9)


def test_history_tf_and_base_drift_over_window():
    hist = MapOdomHistory(horizon_s=5.0)
    hist.add(0.0, (0.10, 0.0, 0.0))  # dropped by horizon
    theta = math.radians(10.0)
    for i in range(1, 81):
        t = i * 0.1
        pose = (0.0, 0.0, 0.0) if t < 7.0 else (0.0, 0.0, theta)
        hist.add(t, pose)
    p_odom = (1.7, -0.3, 0.0)
    expected_cm = 2.0 * math.hypot(1.7, -0.3) * math.sin(theta / 2.0) * 100.0
    assert hist.drift_cm(8.0) == pytest.approx(0.0, abs=1e-9)  # pure rotation -> 0 TF-origin shift
    assert hist.base_drift_cm(8.0, p_odom) == pytest.approx(expected_cm, abs=1e-9)
    assert hist.base_drift_cm(8.0, (0.0, 0.0, 0.0)) == pytest.approx(0.0, abs=1e-9)
    assert hist.base_drift_cm(8.0, p_odom, window_s=0.5) == pytest.approx(0.0, abs=1e-9)
    assert MapOdomHistory().base_drift_cm(1.0, p_odom) is None


def test_build_arrival_reports_base_jump_odom_travel_residual_and_yaw_change():
    t_old = (0.0, 0.0, 0.0)
    t_new = (0.03, -0.04, math.radians(2.0))
    p_odom_succ = (1.0, 0.5, 0.1)
    p_odom_settled = (1.03, 0.54, 0.15)
    succ = make_snapshot(
        se2_compose(t_old, p_odom_succ), t_old, 0.12, 0.0, 100.0, "2026-12-09T23:50:00.000+07:00",
        odom_pose=p_odom_succ,
    )
    settled = make_snapshot(
        se2_compose(t_new, p_odom_settled), t_new, 0.0, 0.0, 101.0, "2026-12-09T23:50:01.000+07:00",
        odom_pose=p_odom_settled,
    )
    arrival = build_arrival(
        succ, settled, settle_s=0.9, settle_timeout=False,
        drift_2s_cm=1.5, base_drift_2s_cm=2.2, recovery_reasons="behaviors=[backup(1)]; last_err=controller_server: collision",
    )
    assert arrival["map_odom_tf_jump_cm"] == pytest.approx(5.0)
    assert arrival["map_odom_tf_jump_deg"] == pytest.approx(2.0)
    assert arrival["map_odom_base_drift_2s_cm"] == pytest.approx(2.2)
    assert arrival["odom_travel_cm"] == pytest.approx(5.0, abs=1e-9)
    assert arrival["decomp_residual_cm"] == pytest.approx(0.0, abs=1e-9)
    assert arrival["settle_yaw_change_deg"] == pytest.approx(math.degrees(0.05) + 2.0, abs=1e-6)
    assert arrival["recovery_reasons"].startswith("behaviors=[backup(1)]")


def test_timezone_hcm_formatting():
    utc_dt = datetime(2026, 12, 9, 17, 15, 1, 123000, tzinfo=timezone.utc)
    assert format_iso_hcm(utc_dt, timespec="milliseconds") == "2026-12-10T00:15:01.123+07:00"
    assert normalize_iso_hcm("2026-12-09T17:15:01.963Z", timespec="seconds") == "2026-12-10T00:15:01+07:00"
    assert normalize_iso_hcm("2026-12-09T23:50:02", timespec="seconds") == "2026-12-09T23:50:02+07:00"
    now_str = format_iso_hcm(datetime.now(HCM_TZ), timespec="seconds")
    assert now_str.endswith("+07:00")


def test_yaw_controlled_threshold():
    assert is_yaw_controlled(3.14) is False
    assert is_yaw_controlled(math.pi) is False
    assert is_yaw_controlled(0.25) is True
    assert is_yaw_controlled(None) is False


def test_config_flags_warnings_and_labels():
    # USE_EKF=0 + SLIP_AWARE=1 -> warning + slip_aware_effective=False -> A_baseline
    res = evaluate_config_flags(use_ekf="0", slip_aware="1", auto_reloc="0")
    assert res["slip_aware_effective"] is False
    assert res["config_label"] == "A_baseline"
    assert any("SLIP_AWARE=1" in w for w in res["config_warnings"])

    assert evaluate_config_flags("0", "0", "0")["config_label"] == "A_baseline"
    assert evaluate_config_flags("0", "0", "0")["config_warnings"] == []
    assert evaluate_config_flags("1", "0", "0")["config_label"] == "B_ekf"
    assert evaluate_config_flags("1", "1", "0")["config_label"] == "C_ekf_slip"
    assert evaluate_config_flags("1", "1", "1")["config_label"] == "custom"

    # Runtime topic check catches dead EKF pipeline
    bad_rt = evaluate_config_flags(
        "1", "1", "0",
        runtime_topics={"odom_slip_aware_publishers": 1, "odom_slip_aware_subscribers": 0},
    )
    assert bad_rt["use_ekf_effective"] is False
    assert bad_rt["slip_aware_effective"] is False
    assert bad_rt["config_label"] == "A_baseline"
    assert any("/odom_slip_aware" in w for w in bad_rt["config_warnings"])


def test_silent_imu_flags_ekf_runs_as_custom():
    ok_rt = {"odom_slip_aware_publishers": 1, "odom_slip_aware_subscribers": 1}
    good = evaluate_config_flags("1", "1", "0", runtime_topics=dict(ok_rt, imu_age_s=0.02))
    assert good["config_label"] == "C_ekf_slip" and good["imu_ok"] is True
    assert good["config_warnings"] == []
    # firmware never streamed IMU (MPU6050 calibration failed at ESP32 boot)
    never = evaluate_config_flags("1", "1", "0", runtime_topics=dict(ok_rt, imu_age_s=None))
    assert never["imu_ok"] is False and never["config_label"] == "custom"
    assert never["slip_aware_effective"] is False
    assert any("/imu/data is silent (never received)" in w for w in never["config_warnings"])
    stale = evaluate_config_flags("1", "0", "0", runtime_topics=dict(ok_rt, imu_age_s=4.2))
    assert stale["config_label"] == "custom" and any("4.2 s" in w for w in stale["config_warnings"])
    # the IMU is not used without the EKF, and old callers without imu_age_s are unchanged
    assert evaluate_config_flags("0", "0", "0", runtime_topics={"imu_age_s": None})["config_label"] == "A_baseline"
    assert evaluate_config_flags("1", "1", "0", runtime_topics=ok_rt)["imu_ok"] is None


def test_imu_health_heartbeat_fields():
    assert imu_health(None, 10.0, True) == {"imu_required": True, "imu_status": "OFFLINE", "imu_age_ms": None}
    assert imu_health(9.98, 10.0, True)["imu_status"] == "ONLINE"
    late = imu_health(8.0, 10.0, False)
    assert late == {"imu_required": False, "imu_status": "OFFLINE", "imu_age_ms": 2000.0}


def test_recovery_reason_tracker_filters_and_truncates():
    tracker = RecoveryReasonTracker(max_len=120)
    tracker.record("/unrelated_node", 40, "should be ignored")
    tracker.record("/controller_server", 30, "RegulatedPurePursuitController detected collision ahead!")
    tracker.record("/behavior_server", 20, "Running backup")
    tracker.record("/behavior_server", 20, "Running spin")
    tracker.record("/local_costmap.local_costmap", 20, "Received request to clear entirely the local_costmap")
    tracker.record("/bt_navigator", 40, "Goal failed because " + "x" * 150)

    out = tracker.summary()
    assert out is not None
    assert len(out) <= 120
    assert "backup(1)" in out and "spin(1)" in out and "clear_costmap(1)" in out
    assert "bt_navigator: Goal failed" in out
    assert "unrelated_node" not in out

    tracker.reset()
    assert tracker.summary() is None


def test_collect_run_config_reads_yaml_and_never_leaves_git_sha_null(tmp_path):
    (tmp_path / "nav2_real.yaml").write_text(
        "controller_server:\n"
        "  ros__parameters:\n"
        "    goal_checker_plugins: ['general_goal_checker']\n"
        "    controller_plugins: ['FollowPath']\n"
        "    general_goal_checker:\n"
        "      plugin: 'nav2_controller::SimpleGoalChecker'\n"
        "      xy_goal_tolerance: 0.06\n"
        "      yaw_goal_tolerance: 3.14\n"
        "      stateful: true\n"
        "    FollowPath:\n"
        "      plugin: 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'\n"
        "      min_approach_linear_velocity: 0.16\n"
        "      desired_linear_vel: 0.20\n",
        encoding="utf-8",
    )
    (tmp_path / "slam_localization.yaml").write_text(
        "slam_toolbox:\n"
        "  ros__parameters:\n"
        "    mode: localization\n"
        "    minimum_travel_distance: 0.20\n"
        "    minimum_travel_heading: 0.55\n"
        "    do_loop_closing: true\n",
        encoding="utf-8",
    )
    env = {"SLAM_MODE": "localization", "USE_EKF": "0", "SLIP_AWARE": "1", "AUTO_RELOC": "0"}
    config = collect_run_config(env, bringup_dir=str(tmp_path))
    assert config["git_sha"] == "unknown"
    assert config["git_reason"]
    assert config["config_label"] == "A_baseline"
    assert config["slip_aware_effective"] is False
    assert len(config["config_warnings"]) == 1
    assert config["yaw_controlled"] is False
    assert config["nav2_params"]["xy_goal_tolerance"] == 0.06
    assert config["nav2_params"]["yaw_goal_tolerance"] == 3.14
    assert config["slam_params"]["mode"] == "localization"
    assert config["config_sha256"]["nav2_real.yaml"] == hashlib.sha256(
        (tmp_path / "nav2_real.yaml").read_bytes()
    ).hexdigest()


# --- P0: future-stamped map->odom (slam_toolbox transform_timeout) -----------------------------

def _chain_vs_composed(t_before, t_after, p_odom_succ, p_odom_settled):
    """SUCCEEDED right after a correction: the chain lookup still resolves the pre-correction
    map->odom (future stamp), the direct lookup already returns the corrected one."""
    chain_succ = se2_compose(t_before, p_odom_succ)
    composed_succ, source = consistent_map_pose(t_after, p_odom_succ, chain_succ)
    assert source == "composed"
    settled_pose = se2_compose(t_after, p_odom_settled)
    return chain_succ, composed_succ, settled_pose


def test_composed_pose_removes_decomp_residual_after_10cm_correction():
    t_before = (0.00, 0.00, 0.0)
    t_after = (0.06, -0.08, math.radians(1.5))  # 10 cm SLAM correction just before SUCCEEDED
    p_succ = (1.00, 0.50, 0.3)
    p_settled = (1.03, 0.51, 0.35)  # robot coasted 3 cm in odom
    chain_succ, composed_succ, settled_pose = _chain_vs_composed(t_before, t_after, p_succ, p_settled)

    old = decompose_map_displacement(chain_succ, settled_pose, t_after, t_after, p_succ, p_settled)
    # The bug as seen in the B/C runs: residual == the correction's BaseJump at base_link
    # (equal to MapOdom_BaseDrift_2s_cm), not the 10 cm map->odom origin shift.
    expected_cm = se2_base_jump(t_before, t_after, p_succ)[0]
    assert old["decomp_residual_cm"] == pytest.approx(expected_cm, abs=1e-6)
    assert old["decomp_residual_cm"] > 5.0

    new = decompose_map_displacement(composed_succ, settled_pose, t_after, t_after, p_succ, p_settled)
    assert new["decomp_residual_cm"] <= 1e-6
    assert new["map_odom_base_jump_cm"] == pytest.approx(0.0, abs=1e-9)
    assert new["odom_travel_cm"] == pytest.approx(math.hypot(0.03, 0.01) * 100.0)


@pytest.mark.parametrize("seed", range(20))
def test_composed_pose_residual_is_zero_for_random_jumps(seed):
    import random

    rng = random.Random(seed)
    rnd = lambda a: rng.uniform(-a, a)  # noqa: E731
    t_old = (rnd(0.2), rnd(0.2), rnd(math.pi))
    t_new = (t_old[0] + rnd(0.1), t_old[1] + rnd(0.1), t_old[2] + rnd(0.2))
    p_succ = (rnd(2.0), rnd(2.0), rnd(math.pi))
    p_settled = (p_succ[0] + rnd(0.1), p_succ[1] + rnd(0.1), p_succ[2] + rnd(0.6))
    succ = make_snapshot(consistent_map_pose(t_old, p_succ)[0], t_old, 0.1, 0.0, 1.0, "w",
                         odom_pose=p_succ)
    settled = make_snapshot(consistent_map_pose(t_new, p_settled)[0], t_new, 0.0, 0.0, 2.0, "w",
                            odom_pose=p_settled)
    arrival = build_arrival(succ, settled)
    assert arrival["decomp_residual_cm"] <= 1e-6


def test_consistent_map_pose_falls_back_to_chain():
    assert consistent_map_pose(None, (1, 2, 0), (5.0, 6.0, 0.1)) == ((5.0, 6.0, 0.1), "chain")
    assert consistent_map_pose((0, 0, 0), None, None) == (None, None)


def test_snapshot_reports_map_odom_stamp_lead():
    snap = make_snapshot((1, 0, 0), (0, 0, 0), 0.1, 0.0, 100.0, "w", odom_pose=(1, 0, 0),
                         map_odom_stamp_s=100.47, odom_stamp_s=99.97, tf_source="composed")
    assert snap["map_odom_stamp_lead_s"] == pytest.approx(0.50)
    arrival = build_arrival(snap, last_map_odom_corr_age_s=0.3)
    assert arrival["map_odom_stamp_s"] == pytest.approx(100.47)
    assert arrival["map_odom_stamp_lead_s"] == pytest.approx(0.50)
    assert arrival["last_map_odom_corr_age_s"] == 0.3
    assert arrival["tf_pose_source"] == "composed"
    assert make_snapshot(None, None, None, None, 0.0, "w")["map_odom_stamp_lead_s"] is None


def test_last_correction_age_from_history():
    hist = MapOdomHistory(horizon_s=5.0)
    for i in range(30):  # 10 Hz, 3 s
        t = i * 0.1
        x = 0.0 if t < 1.0 else (0.05 if t < 2.2 else 0.0502)
        hist.add(t, (x, 0.0, 0.0))
    # 5 cm jump observed at t=1.0, then a 0.02 cm wobble at 2.2 (below the 0.1 cm noise floor)
    assert hist.last_correction_age_s(2.9) == pytest.approx(1.9)
    # a rotation-only correction above 0.05 deg counts
    hist.add(3.0, (0.0502, 0.0, math.radians(0.1)))
    assert hist.last_correction_age_s(3.2) == pytest.approx(0.2)
    # samples after `now` are ignored
    assert hist.last_correction_age_s(2.95) == pytest.approx(1.95)


def test_last_correction_age_none_without_correction():
    hist = MapOdomHistory()
    for i in range(10):
        hist.add(i * 0.1, (0.1, 0.2, 0.3))
    assert hist.last_correction_age_s(1.0) is None
    assert MapOdomHistory().last_correction_age_s(1.0) is None
