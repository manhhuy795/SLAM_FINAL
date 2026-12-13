"""Synthetic-log checks for tools/motion_report.py (py -3.11 -m pytest tools -q)."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import motion_report as mr  # noqa: E402


def tick(t, nav=(0, 0), smooth=None, out=None, vel=(0, 0), odom=(0, 0, 0), counts=None):
    d = {"type": "tick", "t": t, "cmd_nav": list(nav), "cmd_smooth": list(smooth or nav),
         "cmd_out": list(out or smooth or nav), "odom_vel": list(vel), "odom_pose": list(odom),
         "map_pose": None, "map_odom": None}
    if counts is not None:
        d["smooth_counts"] = counts
    return d


def write(tmp_path, records, name="flight.jsonl"):
    p = tmp_path / name
    p.write_text("\n".join(json.dumps(r) for r in records) + "\n{partial", encoding="utf-8")
    return str(p)


def test_one_acceleration_sample_per_drive_start(tmp_path):
    recs = [tick(0.0), tick(0.2)]
    # Command rises at t=0.4; still for two samples, >= 0.15 at t=1.2 -> one sample of 0.8 s
    # (the old loop also counted t=0.6 as a start: median 0.7).
    for k, v in enumerate((0.0, 0.0, 0.08, 0.13, 0.16, 0.18)):
        recs.append(tick(0.4 + 0.2 * k, nav=(0.2, 0), vel=(v, 0)))
    m = mr.metrics(*mr.load(write(tmp_path, recs)))
    assert abs(m["t_rest_to_0.15_s"] - 0.8) < 1e-9


def test_false_spin_uses_recorder_counts_and_is_missing_on_old_logs(tmp_path):
    old = mr.metrics(*mr.load(write(tmp_path, [tick(0.0), tick(0.2)], "old.jsonl")))
    assert old["false_spin_per_1000"] is None
    assert mr.verdict(old["false_spin_per_1000"], "<=", 2) == "THIEU DU LIEU"
    new = mr.metrics(*mr.load(write(tmp_path, [tick(0.0, counts=[0, 0]), tick(0.2, counts=[2000, 3])])))
    assert new["false_spin_per_1000"] == 1.5


def test_spin_drift_is_measured_in_odom_frame(tmp_path):
    recs = [tick(0.2 * k, out=(0.0, 1.35), odom=(0.01 * k, 0.0, 0)) for k in range(5)]
    recs.append(tick(1.0))
    m = mr.metrics(*mr.load(write(tmp_path, recs)))
    assert abs(m["spin_drift_median_cm"] - 4.0) < 1e-6


def test_steering_ratio_uses_the_host_shaped_yaw_rate():
    # v=0.16, w=1.0: inner lifted to 0.125, outer capped at 0.24 -> host sends 0.46 rad/s.
    left, right = mr.host_wheels(0.16, 1.0)
    assert (round(left, 3), round(right, 3)) == (0.125, 0.24)
    assert abs((right - left) / 0.25 - 0.46) < 1e-9


def test_hw_status_ramp_and_faults(tmp_path):
    recs = [tick(0.0),
            {"type": "hw_status", "t": 0.1, "firmware_ramp_cfg": "accepted",
             "spin_sync_holds_total": "4", "spin_sync_timeouts_total": "1"},
            {"type": "event", "t": 0.2, "msg": "firmware rejected CFG RAMP"},
            {"type": "event", "t": 0.3, "msg": "Goal REJECTED by bt_navigator"}]
    m = mr.metrics(*mr.load(write(tmp_path, recs)))
    assert m["ramp_cfg_accepted"] == 1 and m["spin_sync_timeout_pct"] == 25.0
    assert m["faults"] == 1  # a goal rejection is not a firmware fault


def test_bench_missing_or_empty_is_not_a_pass(tmp_path):
    assert mr.bench_metrics(str(tmp_path / "nope"))["arrivals"] == 0
    csv_path = tmp_path / "arrivals.csv"
    csv_path.write_text("State,Odom_Travel_cm,Settled_Err_cm\nFAILED,9,12\nSUCCEEDED,2,5\n"
                        "SUCCEEDED,1,7\n", encoding="utf-8")
    for path in (str(tmp_path), str(csv_path)):
        b = mr.bench_metrics(path)
        assert b["arrivals"] == 2 and b["settled_over_6cm_pct"] == 50.0 and b["coast_median_cm"] == 1.5
    empty = tmp_path / "e"
    empty.mkdir()
    (empty / "arrivals.csv").write_text("State,Odom_Travel_cm,Settled_Err_cm\n", encoding="utf-8")
    assert mr.verdict(mr.bench_metrics(str(empty)).get("settled_over_6cm_pct"), "<=", 20) == "THIEU DU LIEU"


def test_time_cost_metrics_and_in_run_spin_sync_split(tmp_path):
    ev = lambda t: {"type": "event", "t": t, "msg": "Goal succeeded"}
    hw = lambda t, hold: {"type": "hw_status", "t": t, "spin_sync_max_hold_sec": hold,
                          "coast_guard_lifts_total": "4"}
    recs = [hw(0.0, "0.80"), tick(0.0)]
    # Part A: spin command at t=0.2, real rotation from t=1.2 -> 1.0 s dead time.
    for k in range(8):
        recs.append(tick(0.2 + 0.2 * k, nav=(0, 1.35), vel=(0, 0.5 if k >= 5 else 0.0)))
    recs.append(ev(2.0))
    recs.append(hw(3.0, "0.00"))
    recs.append(tick(3.0))
    # Part B: spin at t=3.2, rotating from the next sample -> 0.2 s; then a curve with the
    # inner (left) wheel stopped for 2 of its 5 established samples (>= 1.6 s into the drive).
    for k in range(4):
        recs.append(tick(3.2 + 0.2 * k, nav=(0, 1.35), vel=(0, 0.5 if k >= 1 else 0.0)))
    for k in range(13):
        stopped = k in (10, 11)
        recs.append(tick(4.0 + 0.2 * k, nav=(0.2, 0.5),
                         vel=(0.0625, 0.5) if stopped else (0.18, 0.4)))
    recs.append(ev(6.8))
    ticks, events, hws = mr.load(write(tmp_path, recs))
    m = mr.metrics(ticks, events, hws)
    assert m["coast_guard_lifts"] == 4
    assert abs(m["moving_s_per_goal"] - (8 + 4 + 13) * 0.2 / 2) < 1e-9
    assert abs(m["inner_stopped_pct"] - 40.0) < 1e-9
    parts = mr.split_by_spin_sync(ticks, events, hws)
    assert [p[0].split(" ")[0] for p in parts] == ["spin_sync_max_hold_sec=0.80",
                                                    "spin_sync_max_hold_sec=0.00"]
    a, b = (mr.metrics(t, e, h) for _, t, e, h in parts)
    assert abs(a["spin_dead_s"] - 1.0) < 1e-9 and abs(b["spin_dead_s"] - 0.2) < 1e-9
    assert a["goals"] == 1 and b["goals"] == 1
