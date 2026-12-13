"""Motion-logic report for one AMR-01 flight log, compared with a baseline log.

Usage (Windows):
  py -3.11 tools/motion_report.py logs/flight_<new>.jsonl --bench logs/benchmarks/nav_<run>
  py -3.11 tools/motion_report.py NEW.jsonl --baseline logs/flight_20261211_212751.jsonl

Each check maps to one change of 2026-12-11, so a single run attributes every fix:
  firmware RAMP CFG        -> hw_status firmware_ramp_cfg == accepted (flight recorder record)
  smoother deadband 0      -> smoothed (v=0, w!=0) while Nav2 drives forward ("false spin"),
                              counted at 20 Hz by the flight recorder (smooth_counts)
  spin sync                -> "Failed to make progress", base drift during in-place spins (odom frame)
  firmware RAMP 0.40 prop  -> time 0 -> 0.15 m/s, executed / host-shaped yaw rate while driving
  approach 0.13            -> coast after "Reached the goal", settled > 6 cm (needs --bench)
Safety: firmware faults, CFG rejects, ESP32 resets and goal failures must stay at 0.
A required metric without data is reported as THIEU DU LIEU and counts as a failure.
"""
import argparse
import csv
import json
import math
import os
import statistics as st

B = 0.125  # half track (m)
W_MIN, W_MAX = 0.125, 0.24  # amr_hardware wheel envelope
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_BASELINE = os.path.join(REPO_ROOT, "logs", "flight_20261211_212751.jsonl")
DEFAULT_BASELINE_BENCH = os.path.join(REPO_ROOT, "logs", "benchmarks", "nav_20261211_203848_SUITE_ALL_X3")
FAULT_WORDS = ("OVERSPEED", "WHEEL_STALL", "ENCODER_SIGN", "REVERSAL_NOT_STOPPED",
               "CFG_REJECTED", "rejected CFG", "ESP32 reset detected")


def load(path):
    ticks, events, hw = [], [], []
    with open(path, encoding="utf-8") as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue  # partial line at the end of a live log
            kind = d.get("type")
            if kind == "tick":
                if all(d.get(k) is not None for k in ("cmd_nav", "cmd_smooth", "cmd_out", "odom_vel")):
                    ticks.append(d)
            elif kind == "hw_status":
                hw.append(d)
            elif kind == "event":
                events.append(d)
    return ticks, events, hw


def q(values, p):
    values = sorted(values)
    return values[min(len(values) - 1, int(p * len(values)))] if values else None


def med(values):
    return st.median(values) if values else None


def host_wheels(v, w):
    """amr_hardware._on_cmd_vel shaping (without the encoder guards and spin sync)."""
    w = max(-1.45, min(1.45, w))
    left, right = v - w * B, v + w * B
    peak = max(abs(left), abs(right))
    if peak > W_MAX:
        left, right = left * W_MAX / peak, right * W_MAX / peak
    if abs(v) < 0.02 and abs(w) >= 0.15 and left * right < 0:
        return (math.copysign(max(abs(left), W_MIN), left), math.copysign(max(abs(right), W_MIN), right))
    s = 1.0 if v >= 0 else -1.0
    inner = min(left * s, right * s)
    if abs(v) >= W_MIN and inner < W_MIN:
        lift = W_MIN - inner
        return (s * min(W_MAX, max(W_MIN, left * s + lift)), s * min(W_MAX, max(W_MIN, right * s + lift)))
    return (0.0 if abs(left) < W_MIN else left, 0.0 if abs(right) < W_MIN else right)


def odom_pose(tick):
    """base_link in the odom frame: wheel/EKF odometry only, no SLAM map->odom corrections."""
    if tick.get("odom_pose") is not None:
        x, y, _ = tick["odom_pose"]
        return x, y
    mp, mo = tick.get("map_pose"), tick.get("map_odom")
    if mp is None or mo is None:
        return None
    yaw = math.radians(mo[2])
    dx, dy = mp[0] - mo[0], mp[1] - mo[1]
    return (math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy)


def is_spin(cmd):
    return abs(cmd[0]) < 0.02 and abs(cmd[1]) >= 0.15


def metrics(ticks, events, hw):
    m = {}
    msgs = [str(e.get("msg", "")) for e in events]
    goals = sum("Goal succeeded" in s for s in msgs)
    m["goals"] = goals
    m["goal_failed"] = sum("Goal failed" in s for s in msgs)
    m["no_progress_per_goal"] = sum("Failed to make progress" in s for s in msgs) / goals if goals else None
    m["backup_per_goal"] = sum("Running backup" in s for s in msgs) / goals if goals else None
    m["faults"] = sum(any(k in s for k in FAULT_WORDS) for s in msgs)

    last_hw = hw[-1] if hw else {}
    m["ramp_cfg_accepted"] = (None if not hw else int(last_hw.get("firmware_ramp_cfg") == "accepted"))
    holds = int(last_hw.get("spin_sync_holds_total", 0) or 0) if hw else None
    timeouts = int(last_hw.get("spin_sync_timeouts_total", 0) or 0) if hw else None
    m["spin_sync_timeout_pct"] = 100.0 * timeouts / holds if holds else None

    # Smoother output (v=0, w>=0.15) while Nav2 drives forward, counted by the flight recorder
    # at 20 Hz (a false spin lasts 50-150 ms: the 5 Hz tick cannot see it). Older logs: n/a.
    counts = [t["smooth_counts"] for t in ticks if t.get("smooth_counts")]
    drive, false_spin = counts[-1] if counts else (0, 0)
    m["false_spin_per_1000"] = 1000.0 * false_spin / drive if drive else None

    # In-place spin episodes: base translation in the odom frame (pivot drift).
    drift, i = [], 0
    while i < len(ticks):
        if abs(ticks[i]["cmd_out"][0]) < 0.02 and abs(ticks[i]["cmd_out"][1]) >= 1.0:
            j = i
            while j < len(ticks) and abs(ticks[j]["cmd_out"][0]) < 0.02 and abs(ticks[j]["cmd_out"][1]) >= 0.5:
                j += 1
            a, b = odom_pose(ticks[i]), odom_pose(ticks[j - 1])
            if j - i >= 3 and a is not None and b is not None:
                drift.append(100 * math.hypot(b[0] - a[0], b[1] - a[1]))
            i = max(j, i + 1)
        else:
            i += 1
    m["spin_drift_median_cm"] = med(drift)
    m["spin_drift_p90_cm"] = q(drift, 0.9)
    m["spins_per_goal"] = len(drift) / goals if goals else None

    # Acceleration from rest: one sample per drive start (rising edge of the command).
    t15 = []
    for i in range(1, len(ticks)):
        if not (ticks[i]["cmd_out"][0] >= 0.15 and ticks[i - 1]["cmd_out"][0] < 0.1
                and abs(ticks[i - 1]["odom_vel"][0]) < 0.01):
            continue
        for j in range(i, min(len(ticks), i + 16)):
            if ticks[j]["cmd_out"][0] < 0.1:
                break  # command dropped before the robot got there: no sample
            if ticks[j]["odom_vel"][0] >= 0.15:
                t15.append(ticks[j]["t"] - ticks[i]["t"])
                break
    m["t_rest_to_0.15_s"] = med(t15)

    # Steering while driving: executed yaw rate (next sample) / yaw rate amr_hardware really
    # sends after its envelope (inner wheel >= 0.125, outer <= 0.24 caps it near 0.46 rad/s).
    ratio = []
    for i in range(len(ticks) - 1):
        v, w = ticks[i]["cmd_out"]
        if v < W_MIN:
            continue
        left, right = host_wheels(v, w)
        w_host = (right - left) / (2 * B)
        if abs(w_host) >= 0.2:
            nw = ticks[i + 1]["odom_vel"][1]
            ratio.append(abs(nw) / abs(w_host) if nw * w_host > 0 else 0.0)
    m["steer_exec_ratio"] = med(ratio)

    # Time cost. Moving time = ticks with a non-zero command (idle between suites excluded).
    dt = 0.2
    moving = sum(1 for t in ticks if abs(t["cmd_out"][0]) >= 0.02 or abs(t["cmd_out"][1]) >= 0.05)
    m["moving_s_per_goal"] = moving * dt / goals if goals else None
    # Spin dead time: from the pure-spin command to the first real rotation (|w| > 0.3).
    dead = []
    for i in range(1, len(ticks)):
        if is_spin(ticks[i]["cmd_out"]) and not is_spin(ticks[i - 1]["cmd_out"]):
            for j in range(i, min(len(ticks), i + 20)):
                if not is_spin(ticks[j]["cmd_out"]):
                    break
                if abs(ticks[j]["odom_vel"][1]) > 0.3:
                    dead.append(ticks[j]["t"] - ticks[i]["t"])
                    break
    m["spin_dead_s"] = med(dead)
    # Inner wheel stopped in an established curve (>= 1.6 s into the drive): the base pivots.
    run, curve, stopped = 0, 0, 0
    for t in ticks:
        v, w = t["cmd_out"]
        run = run + 1 if v >= 0.02 else 0
        if run > 8 and abs(w) >= 0.25:
            curve += 1
            ov, ow = t["odom_vel"]
            stopped += (ov - math.copysign(B, w) * ow) < 0.03
    m["inner_stopped_pct"] = 100.0 * stopped / curve if curve else None
    m["coast_guard_lifts"] = (int(last_hw.get("coast_guard_lifts_total", 0) or 0)
                              if hw and "coast_guard_lifts_total" in last_hw else None)
    return m


def split_by_spin_sync(ticks, events, hw):
    """In-run A/B: one (label, ticks, events, hw) part per spin_sync_max_hold_sec value."""
    cuts, last = [], None
    for h in hw:
        val = h.get("spin_sync_max_hold_sec")
        if val is not None and val != last:
            cuts.append((h["t"], val))
            last = val
    parts = []
    for k, (start, val) in enumerate(cuts):
        end = cuts[k + 1][0] if k + 1 < len(cuts) else math.inf
        inside = lambda r: start <= r["t"] < end
        parts.append((f"spin_sync_max_hold_sec={val} (t {start:.0f}..{end:.0f})",
                      [t for t in ticks if inside(t)], [e for e in events if inside(e)],
                      [h for h in hw if inside(h)]))
    return parts


def bench_metrics(path):
    csv_path = path if path.lower().endswith(".csv") else os.path.join(path, "arrivals.csv")
    if not os.path.isfile(csv_path):
        return {"arrivals": 0}
    with open(csv_path, encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if (r.get("State") or "").upper() == "SUCCEEDED"]

    def num(r, k):
        try:
            x = float(r.get(k))
        except (TypeError, ValueError):
            return None
        return x if math.isfinite(x) else None

    coast = [x for x in (num(r, "Odom_Travel_cm") for r in rows) if x is not None]
    settled = [x for x in (num(r, "Settled_Err_cm") for r in rows) if x is not None]
    return {
        "arrivals": len(rows),
        "coast_median_cm": med(coast),
        "settled_over_6cm_pct": 100.0 * sum(x > 6 for x in settled) / len(settled) if settled else None,
        "settled_err_median_cm": med(settled),
    }


# key, label, operator (None = reference only), limit, unit
CHECKS = [
    ("ramp_cfg_accepted", "Firmware nhan CFG RAMP + RAMP_PROP (1 = co)", ">=", 1, ""),
    ("false_spin_per_1000", "Xoay gia khi Nav2 chay toi / 1000 lenh 20 Hz", "<=", 2, ""),
    ("no_progress_per_goal", "Failed to make progress / goal", "<=", 0.30, ""),
    ("backup_per_goal", "Backup / goal", "<=", 0.35, ""),
    ("spin_drift_median_cm", "Truot than xe khi xoay tai cho, trung vi (odom)", "<=", 2.0, "cm"),
    ("spin_drift_p90_cm", "Truot than xe khi xoay tai cho, p90 (odom)", "<=", 8.0, "cm"),
    ("t_rest_to_0.15_s", "Tu dung yen len 0.15 m/s (RAMP 0.40)", "<=", 0.70, "s"),
    ("steer_exec_ratio", "w thuc / w driver gui khi dang chay (RAMP_PROP)", ">=", 0.50, ""),
    ("moving_s_per_goal", "Thoi gian chay (lenh khac 0) / goal", "<=", 18.0, "s"),
    ("spin_dead_s", "Lenh xoay -> bat dau quay that, trung vi", "<=", 0.8, "s"),
    ("inner_stopped_pct", "Banh trong dung han giua khuc cua", "<=", 10.0, "%"),
    ("coast_guard_lifts", "Lan nang banh thay vi dung (tham khao)", None, None, ""),
    ("spin_sync_timeout_pct", "Spin sync het gio / lan giu (tham khao)", None, None, "%"),
    ("spins_per_goal", "Xoay tai cho / goal (tham khao)", None, None, ""),
    ("faults", "Loi firmware / CFG bi tu choi / ESP32 reset", "<=", 0, ""),
    ("goal_failed", "Goal failed", "<=", 0, ""),
]
BENCH_CHECKS = [
    ("coast_median_cm", "Troi sau 'Reached the goal' (approach 0.13)", "<=", 3.0, "cm"),
    ("settled_over_6cm_pct", "Arrival settled > 6 cm", "<=", 20, "%"),
    ("settled_err_median_cm", "Sai so settled trung vi (tham khao)", None, None, "cm"),
]


def verdict(value, op, limit):
    if op is None:
        return "-"
    if value is None:
        return "THIEU DU LIEU"
    return "DAT" if (value <= limit if op == "<=" else value >= limit) else "KHONG DAT"


def fmt(v):
    if v is None:
        return "n/a"
    return f"{v:.2f}" if isinstance(v, float) else str(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--baseline", default=DEFAULT_BASELINE)
    ap.add_argument("--bench", help="benchmark dir or its arrivals.csv (logs/benchmarks/nav_...)")
    ap.add_argument("--baseline-bench", default=DEFAULT_BASELINE_BENCH)
    ap.add_argument("--split-spin-sync", action="store_true",
                    help="A/B in one run: metrics per live spin_sync_max_hold_sec value")
    a = ap.parse_args()

    if a.split_spin_sync:
        parts = split_by_spin_sync(*load(a.log))
        if len(parts) < 2:
            print("Log chi co 1 gia tri spin_sync_max_hold_sec: khong tach duoc.")
            return 1
        keys = ("goals", "moving_s_per_goal", "spin_dead_s", "no_progress_per_goal",
                "spin_drift_median_cm", "spin_drift_p90_cm", "spins_per_goal", "backup_per_goal")
        res = [(label, metrics(t, e, h)) for label, t, e, h in parts]
        print(f"{'':24s}" + "".join(f"{label[:30]:>32s}" for label, _ in res))
        for k in keys:
            print(f"{k:24s}" + "".join(f"{fmt(m.get(k)):>32s}" for _, m in res))
        return 0

    new = metrics(*load(a.log))
    base = metrics(*load(a.baseline)) if os.path.exists(a.baseline) else {}
    print(f"Log moi : {a.log}  ({new['goals']} goal)")
    print(f"Moc     : {a.baseline if base else '(khong co)'}  ({base.get('goals', 0)} goal)")
    rows = [(c, new, base) for c in CHECKS]
    if a.bench:
        nb, bb = bench_metrics(a.bench), bench_metrics(a.baseline_bench)
        print(f"Arrivals SUCCEEDED: moi {nb['arrivals']}, moc {bb['arrivals']}")
        rows += [(c, nb, bb) for c in BENCH_CHECKS]
    print(f"\n{'Chi so':50s} {'Moc':>9s} {'Moi':>9s} {'Muc tieu':>10s}  Ket qua")
    failed = 0
    for (key, label, op, limit, unit), cur, ref in rows:
        res = verdict(cur.get(key), op, limit)
        failed += res in ("KHONG DAT", "THIEU DU LIEU")
        target = f"{op}{limit}{unit}" if op else "-"
        print(f"{label:50s} {fmt(ref.get(key)):>9s} {fmt(cur.get(key)):>9s} {target:>10s}  {res}")
    if not a.bench:
        print("\n(them --bench logs/benchmarks/nav_<run> de kiem tra muc approach 0.13)")
    print(f"\nTong: {'TAT CA DAT' if not failed else f'{failed} muc KHONG DAT / THIEU DU LIEU'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
