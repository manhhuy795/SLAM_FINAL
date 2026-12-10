#!/usr/bin/env python3
"""A/B/C ablation analysis for the SUITE_ALL_X3 navigation benchmark (read-only).

Table 1 (arrivals.csv): Settled_Err_cm split by whether SLAM corrected map->odom near the arrival
  (2 s before SUCCEEDED or between SUCCEEDED and SETTLED), with Fisher exact test (correction vs
  > tolerance) and Mann-Whitney U (within run: corrected vs not; between configs: per group).
Table 2 (flight_*.jsonl, 5 Hz, cut to each run's [started_at, ended_at]): distance travelled and the
  map->odom correction rate at base_link (SE(2) BaseJump, cm/m, deg/m, corrections/m), plus
  slip_e_w statistics for EKF runs.

Usage (from the repo root):
  py -3.11 tools/analyze_ablation_abc.py                      # default runs and folders
  py -3.11 tools/analyze_ablation_abc.py --flight-dir D:/flight_logs --out logs/ablation_abc.md
  py -3.11 tools/analyze_ablation_abc.py --run A_baseline=nav_20261210_003433_SUITE_ALL_X3 ...
  py -3.11 tools/analyze_ablation_abc.py --flight A_baseline=flight_20261210_003138.jsonl ...

Notes
- Poses are self-estimated (SLAM + odometry), not ground truth.
- The correction flag uses MapOdom_BaseDrift_2s_cm / MapOdom_BaseJump_cm (42-column CSVs) or the
  older TF-origin columns (MapOdom_TfDrift_2s_cm / MapOdom_Drift_2s_cm, MapOdom_TfJump_cm /
  MapOdom_Jump_cm, *_deg) when a run predates the BaseJump split (A_baseline 003433).
- In flight logs, map_pose is a chain lookup map->base_link (it lags a future-stamped map->odom),
  while map_odom is a direct lookup; corrections are therefore taken from the map_odom series.
  Logs without map_odom fall back to an approximate method (map_pose step minus odometry
  prediction) that is flagged in the output.
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import re
import statistics as st
import sys

try:
    from scipy.stats import fisher_exact, mannwhitneyu
except ImportError:  # pragma: no cover
    fisher_exact = mannwhitneyu = None

REPO = Path(__file__).resolve().parents[1]
DEFAULT_RUNS = {
    "A_baseline": "nav_20261210_003433_SUITE_ALL_X3",
    "B_ekf": "nav_20261210_030654_SUITE_ALL_X3",
    "C_ekf_slip_1": "nav_20261210_015524_SUITE_ALL_X3",
    "C_ekf_slip_2": "nav_20261210_022418_SUITE_ALL_X3",
}
DEFAULT_FLIGHTS = {
    "A_baseline": "flight_20261210_003138.jsonl",
    "C_ekf_slip_1": "flight_20261210_015451.jsonl",
    "C_ekf_slip_2": "flight_20261210_022334.jsonl",
    # B_ekf: newest flight log that started before the run (auto-selected)
}
HCM_TZ = timezone(timedelta(hours=7))
TOL_CM = 6.0
CORR_EPS_CM = 0.05      # arrivals.csv values are rounded to 0.01 cm
FLIGHT_CORR_MIN_CM = 0.1  # flight log poses are rounded to 1 mm
FLIGHT_CORR_MIN_DEG = 0.1  # ... and yaw to 0.1 deg
SLIP_THRESHOLD = 0.18   # rad/s
MAX_TICK_DT = 0.6       # s; larger gaps are not integrated


# ---------------------------------------------------------------------------------------------
# small helpers
# ---------------------------------------------------------------------------------------------

def fnum(value):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def pct(values, q):
    if not values:
        return None
    s = sorted(values)
    k = (len(s) - 1) * q / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def fmt(v, d=2):
    return "–" if v is None else f"{v:.{d}f}"


def fmt_p(p):
    if p is None:
        return "–"
    return f"{p:.2e}" if p < 1e-3 else f"{p:.4f}"


def mwu(a, b):
    if mannwhitneyu is None or len(a) < 2 or len(b) < 2:
        return None
    return float(mannwhitneyu(a, b, alternative="two-sided").pvalue)


def fisher(table):
    if fisher_exact is None:
        return None
    return float(fisher_exact(table, alternative="two-sided")[1])


def parse_iso(text):
    if not text:
        return None
    dt = datetime.fromisoformat(str(text).replace("Z", "+00:00"))
    return dt if dt.tzinfo else dt.replace(tzinfo=HCM_TZ)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def se2_compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def se2_inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-c * p[0] - s * p[1], s * p[0] - c * p[1], -p[2])


def base_jump(t_old, t_new, p_odom):
    a = se2_compose(t_old, p_odom)
    b = se2_compose(t_new, p_odom)
    return math.hypot(b[0] - a[0], b[1] - a[1]) * 100.0, abs(math.degrees(wrap(t_new[2] - t_old[2])))


def pose3(value, yaw_in_deg=True):
    """flight_recorder stores [x, y, yaw_deg]."""
    if not value or len(value) < 3 or any(v is None for v in value[:3]):
        return None
    yaw = math.radians(value[2]) if yaw_in_deg else value[2]
    return (float(value[0]), float(value[1]), yaw)


# ---------------------------------------------------------------------------------------------
# Table 1: arrivals.csv
# ---------------------------------------------------------------------------------------------

def first(row, *names):
    for name in names:
        v = fnum(row.get(name))
        if v is not None:
            return v
    return None


def load_run(bench_dir: Path, run_name: str):
    d = bench_dir / run_name
    rows = list(csv.DictReader((d / "arrivals.csv").open(encoding="utf-8", newline="")))
    summary = json.loads((d / "summary.json").read_text(encoding="utf-8"))
    legs = []
    for r in rows:
        if (r.get("State") or "SUCCEEDED") != "SUCCEEDED":
            continue
        err = first(r, "Settled_Err_cm", "Err_cm")
        if err is None:
            continue
        has_base = "MapOdom_BaseDrift_2s_cm" in r
        if has_base:
            drift = first(r, "MapOdom_BaseDrift_2s_cm")
            jump = first(r, "MapOdom_BaseJump_cm")
            jump_deg = first(r, "MapOdom_BaseJump_deg")
        else:
            drift = first(r, "MapOdom_TfDrift_2s_cm", "MapOdom_Drift_2s_cm")
            jump = first(r, "MapOdom_TfJump_cm", "MapOdom_Jump_cm")
            jump_deg = first(r, "MapOdom_TfJump_deg", "MapOdom_Jump_deg")
        corrected = any((v or 0.0) > CORR_EPS_CM for v in (drift, jump)) or (jump_deg or 0.0) > CORR_EPS_CM
        legs.append({
            "index": r.get("Index"),
            "station": r.get("Station"),
            "err": err,
            "corrected": corrected,
            "residual": first(r, "Decomp_Residual_cm"),
            "basis": "BaseJump" if has_base else "TF-origin",
        })
    return legs, summary


def group_stats(errs):
    if not errs:
        return {"n": 0}
    return {
        "n": len(errs),
        "mean": st.mean(errs),
        "sd": st.stdev(errs) if len(errs) > 1 else None,
        "med": st.median(errs),
        "p95": pct(errs, 95),
        "over": sum(e > TOL_CM for e in errs),
    }


def table1(runs):
    out = ["## Table 1 — Settled_Err_cm by SLAM correction near arrival (arrivals.csv)", ""]
    out.append("| Run | basis | n | mean ± SD | med / P95 | >6 cm | "
               "**no correction**: n, mean, >6 | **correction**: n, mean, >6 | Fisher p | MWU p (corr vs none) |")
    out.append("|---|---|---:|---|---|---:|---|---|---:|---:|")
    groups = {}
    pooled_c = []
    for label, legs in runs.items():
        if label.startswith("C_"):
            pooled_c += legs
    rows = list(runs.items())
    if pooled_c:
        rows.append(("C_pooled", pooled_c))
    for label, legs in rows:
        allv = [l["err"] for l in legs]
        none = [l["err"] for l in legs if not l["corrected"]]
        corr = [l["err"] for l in legs if l["corrected"]]
        groups[label] = (none, corr)
        a, n0, n1 = group_stats(allv), group_stats(none), group_stats(corr)
        table = [[n1.get("over", 0), n1["n"] - n1.get("over", 0)],
                 [n0.get("over", 0), n0["n"] - n0.get("over", 0)]]
        basis = ",".join(sorted({l["basis"] for l in legs}))
        out.append(
            f"| {label} | {basis} | {a['n']} | {fmt(a.get('mean'))} ± {fmt(a.get('sd'))} | "
            f"{fmt(a.get('med'))} / {fmt(a.get('p95'))} | {a.get('over', 0)} | "
            f"{n0['n']}, {fmt(n0.get('mean'))}, {n0.get('over', 0)} | "
            f"{n1['n']}, {fmt(n1.get('mean'))}, {n1.get('over', 0)} | "
            f"{fmt_p(fisher(table))} | {fmt_p(mwu(corr, none))} |"
        )
    out += ["", "Between configs, per group (Mann-Whitney U, two-sided):", "",
            "| Pair | no-correction legs (means) | p | correction legs (means) | p |",
            "|---|---|---:|---|---:|"]
    pairs = [("A_baseline", "B_ekf"), ("A_baseline", "C_pooled"), ("B_ekf", "C_pooled"),
             ("C_ekf_slip_1", "C_ekf_slip_2")]
    for x, y in pairs:
        if x in groups and y in groups:
            (nx, cx), (ny, cy) = groups[x], groups[y]
            out.append(
                f"| {x} vs {y} | {fmt(st.mean(nx) if nx else None)} vs {fmt(st.mean(ny) if ny else None)} | "
                f"{fmt_p(mwu(nx, ny))} | {fmt(st.mean(cx) if cx else None)} vs "
                f"{fmt(st.mean(cy) if cy else None)} | {fmt_p(mwu(cx, cy))} |"
            )
    total_corr = sum(len(c) for k, (n, c) in groups.items() if k != "C_pooled")
    out += ["", f"Pooled over all runs: legs with correction = {total_corr}; "
            "see per-run Fisher p for the association between a correction and > 6 cm.",
            "Legs are not independent within a run (same session/battery); treat p-values as descriptive."]
    return out


# ---------------------------------------------------------------------------------------------
# Table 2: flight logs
# ---------------------------------------------------------------------------------------------

FLIGHT_NAME_RE = re.compile(r"flight_(\d{8}_\d{6})\.jsonl$")


def flight_start_from_name(path: Path):
    m = FLIGHT_NAME_RE.search(path.name)
    if not m:
        return None
    return datetime.strptime(m.group(1), "%Y%m%d_%H%M%S").replace(tzinfo=HCM_TZ)


def pick_flight(flight_dir: Path, started: datetime):
    best = None
    for p in flight_dir.glob("flight_*.jsonl"):
        t = flight_start_from_name(p)
        if t is not None and t <= started and (best is None or t > best[0]):
            best = (t, p)
    return None if best is None else best[1]


def read_flight(path: Path, started: datetime, ended: datetime):
    header_wall = None
    ticks = []
    with path.open(encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if rec.get("type") == "header":
                header_wall = parse_iso(rec.get("wall_time"))
            elif rec.get("type") == "tick":
                ticks.append(rec)
    t0_wall = header_wall or flight_start_from_name(path)
    clock = "header" if header_wall else "filename (approx. ±1 s)"
    lo = (started - t0_wall).total_seconds()
    hi = (ended - t0_wall).total_seconds()
    window = [t for t in ticks if lo <= float(t.get("t", -1)) <= hi]
    return window, clock, len(ticks)


def analyze_flight(ticks):
    dist_m = 0.0
    rot_rad = 0.0
    events_cm, events_deg = [], []
    approx = not any(t.get("map_odom") for t in ticks)
    slip, slip_moving = [], []
    prev = None
    for t in ticks:
        v, w = (t.get("odom_vel") or [None, None])[:2]
        e_w = fnum(t.get("slip_e_w"))
        if e_w is not None:
            slip.append(abs(e_w))
            if v is not None and abs(v) > 0.02:
                slip_moving.append(abs(e_w))
        if prev is not None:
            dt = float(t["t"]) - float(prev["t"])
            pv, pw = (prev.get("odom_vel") or [None, None])[:2]
            if 0.0 < dt <= MAX_TICK_DT and v is not None and pv is not None:
                dist_m += 0.5 * (abs(v) + abs(pv)) * dt
                rot_rad += 0.5 * (abs(w or 0.0) + abs(pw or 0.0)) * dt
            if not approx:
                mo_a, mo_b = pose3(prev.get("map_odom")), pose3(t.get("map_odom"))
                mp_b = pose3(t.get("map_pose"))
                if mo_a and mo_b and mp_b:
                    # p_odom from the newest map_pose with the old map->odom (map_pose lags map_odom);
                    # the lever-arm error of a few cm changes BaseJump by << 0.1 cm.
                    p_odom = se2_compose(se2_inverse(mo_a), mp_b)
                    cm, deg = base_jump(mo_a, mo_b, p_odom)
                    if cm > FLIGHT_CORR_MIN_CM or deg >= FLIGHT_CORR_MIN_DEG:
                        events_cm.append(cm)
                        events_deg.append(deg)
            else:
                mp_a, mp_b = pose3(prev.get("map_pose")), pose3(t.get("map_pose"))
                if mp_a and mp_b and 0.0 < dt <= MAX_TICK_DT and v is not None:
                    pred = (mp_a[0] + v * dt * math.cos(mp_a[2]), mp_a[1] + v * dt * math.sin(mp_a[2]))
                    cm = math.hypot(mp_b[0] - pred[0], mp_b[1] - pred[1]) * 100.0
                    if cm > 1.0:  # coarse: velocity changes within a 0.2 s tick give < 1 cm
                        events_cm.append(cm)
                        events_deg.append(abs(math.degrees(wrap(mp_b[2] - mp_a[2] - (w or 0.0) * dt))))
        prev = t
    return {
        "ticks": len(ticks),
        "dist_m": dist_m,
        "rot_rad": rot_rad,
        "events_cm": events_cm,
        "events_deg": events_deg,
        "approx": approx,
        "slip": slip,
        "slip_moving": slip_moving,
    }


def table2(flights):
    out = ["## Table 2 — map->odom correction rate over the whole run (flight logs, 5 Hz)", ""]
    out.append("| Run | flight log (clock) | ticks | D_total m | rotation rad | corrections | /m | "
               "Σ BaseJump cm | **cm/m** | Σ deg | **deg/m** | med / P95 / max cm per corr | method |")
    out.append("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|")
    for label, info in flights.items():
        r = info.get("result")
        if r is None:
            out.append(f"| {label} | {info.get('note', 'missing')} | | | | | | | | | | | |")
            continue
        ev, evd, d = r["events_cm"], r["events_deg"], r["dist_m"]
        out.append(
            f"| {label} | {info['file']} ({info['clock']}) | {r['ticks']} | {d:.2f} | {r['rot_rad']:.1f} | "
            f"{len(ev)} | {fmt(len(ev) / d if d else None)} | {fmt(sum(ev))} | {fmt(sum(ev) / d if d else None)} | "
            f"{fmt(sum(evd))} | {fmt(sum(evd) / d if d else None)} | "
            f"{fmt(st.median(ev) if ev else None)} / {fmt(pct(ev, 95))} / {fmt(max(ev) if ev else None)} | "
            f"{'approx (no map_odom)' if r['approx'] else 'map_odom BaseJump'} |"
        )
    out += ["", "Correction magnitudes, Mann-Whitney U (two-sided):", "",
            "| Pair | median cm | p (cm) | median deg | p (deg) |", "|---|---|---:|---|---:|"]
    res = {k: v["result"] for k, v in flights.items() if v.get("result")}
    pooled = [k for k in res if k.startswith("C_")]
    if pooled:
        res["C_pooled"] = {
            "events_cm": sum((res[k]["events_cm"] for k in pooled), []),
            "events_deg": sum((res[k]["events_deg"] for k in pooled), []),
        }
    for x, y in [("A_baseline", "B_ekf"), ("A_baseline", "C_pooled"), ("B_ekf", "C_pooled"),
                 ("C_ekf_slip_1", "C_ekf_slip_2")]:
        if x in res and y in res:
            a, b = res[x], res[y]
            out.append(
                f"| {x} vs {y} | {fmt(st.median(a['events_cm']) if a['events_cm'] else None)} vs "
                f"{fmt(st.median(b['events_cm']) if b['events_cm'] else None)} | "
                f"{fmt_p(mwu(a['events_cm'], b['events_cm']))} | "
                f"{fmt(st.median(a['events_deg']) if a['events_deg'] else None)} vs "
                f"{fmt(st.median(b['events_deg']) if b['events_deg'] else None)} | "
                f"{fmt_p(mwu(a['events_deg'], b['events_deg']))} |"
            )
    out += ["", f"slip_e_w (|e_w|, rad/s; threshold {SLIP_THRESHOLD}):", "",
            "| Run | samples | > thr % | P90 | max | moving samples | moving > thr % | moving P90 |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for label, info in flights.items():
        r = info.get("result")
        if not r:
            continue
        s, m = r["slip"], r["slip_moving"]
        if not s:
            out.append(f"| {label} | 0 | – | – | – | – | – | – |")
            continue
        out.append(
            f"| {label} | {len(s)} | {100.0 * sum(v > SLIP_THRESHOLD for v in s) / len(s):.2f} | "
            f"{fmt(pct(s, 90), 3)} | {fmt(max(s), 3)} | {len(m)} | "
            f"{fmt(100.0 * sum(v > SLIP_THRESHOLD for v in m) / len(m) if m else None)} | {fmt(pct(m, 90), 3)} |"
        )
    return out


# ---------------------------------------------------------------------------------------------

def parse_pairs(items):
    out = {}
    for item in items or []:
        key, _, value = item.partition("=")
        if not value:
            raise SystemExit(f"expected LABEL=VALUE, got {item!r}")
        out[key] = value
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bench-dir", default=str(REPO / "logs" / "benchmarks"))
    ap.add_argument("--flight-dir", default=str(REPO / "logs" / "flight_abc"))
    ap.add_argument("--run", action="append", help="LABEL=benchmark folder (repeatable)")
    ap.add_argument("--flight", action="append", help="LABEL=flight_*.jsonl (repeatable)")
    ap.add_argument("--out", help="also write the markdown report to this file")
    args = ap.parse_args(argv)

    run_names = {**DEFAULT_RUNS, **parse_pairs(args.run)}
    flight_names = {**DEFAULT_FLIGHTS, **parse_pairs(args.flight)}
    bench_dir, flight_dir = Path(args.bench_dir), Path(args.flight_dir)

    runs, summaries = {}, {}
    for label, name in run_names.items():
        try:
            runs[label], summaries[label] = load_run(bench_dir, name)
        except FileNotFoundError as error:
            print(f"[warn] {label}: {error}", file=sys.stderr)

    lines = ["# A/B/C ablation — SUITE_ALL_X3", "",
             "Self-estimated poses (SLAM + odometry), not ground truth.", ""]
    for label, s in summaries.items():
        rc = s.get("run_config") or {}
        lines.append(f"- **{label}**: `{run_names[label]}` {s.get('started_at')} → {s.get('ended_at')}, "
                     f"USE_EKF={rc.get('USE_EKF')}, SLIP_AWARE_EFFECTIVE={rc.get('SLIP_AWARE_EFFECTIVE', rc.get('slip_aware_effective'))}, "
                     f"git={str(rc.get('git_sha'))[:8]} dirty={rc.get('git_dirty')}")
    lines.append("")
    lines += table1(runs)
    lines.append("")

    flights = {}
    for label, s in summaries.items():
        started, ended = parse_iso(s.get("started_at")), parse_iso(s.get("ended_at"))
        if not (started and ended):
            flights[label] = {"note": "run has no started_at/ended_at"}
            continue
        path = flight_dir / flight_names[label] if label in flight_names else None
        if path is None or not path.is_file():
            path = pick_flight(flight_dir, started) if flight_dir.is_dir() else None
        if path is None or not path.is_file():
            flights[label] = {"note": f"flight log not found in {flight_dir}"}
            continue
        ticks, clock, total = read_flight(path, started, ended)
        if not ticks:
            flights[label] = {"note": f"{path.name}: 0 of {total} ticks inside the run window"}
            continue
        flights[label] = {"file": path.name, "clock": clock, "result": analyze_flight(ticks)}
    lines += table2(flights)

    report = "\n".join(lines) + "\n"
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # Windows consoles default to a legacy code page
    sys.stdout.write(report)
    if args.out:
        Path(args.out).write_text(report, encoding="utf-8", newline="\n")
        print(f"\n[written] {args.out}", file=sys.stderr)


if __name__ == "__main__":
    main()
