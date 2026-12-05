#!/usr/bin/env python3
"""Read-only audit of RIGHT adaptive V2 P-only CSV; never opens a serial port.

Usage: python3 right_v2_offline_audit.py path/to/right_adaptive_p010_ram_...csv
"""
import argparse
import csv
import math
import statistics
import sys
from collections import Counter
from pathlib import Path


def audit(path: Path, target: float = 0.10, tail_seconds: float = 1.0):
    if not (0 < target < 1 and 0.5 <= tail_seconds <= 10):
        raise ValueError("Invalid target/tail range")
    with path.open(newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        required = {"event", "side", "control_stage", "time_s", "raw", "filtered", "pwm_logical", "delta", "fault", "max_pwm", "min_pwm"}
        if not reader.fieldnames or not required.issubset(reader.fieldnames):
            raise ValueError("Missing required fields: " + str(sorted(required - set(reader.fieldnames or []))))
        records = list(reader)
    samples = [r for r in records if r.get("event") == "sample" and r.get("side") == "right"]
    fb = [r for r in samples if r.get("control_stage") == "FEEDBACK"]
    if not fb:
        raise ValueError("No RIGHT FEEDBACK samples")
    parsed = []
    for row in fb:
        entry = {k: float(row[k]) for k in ("time_s", "raw", "filtered", "pwm_logical", "delta", "min_pwm", "max_pwm")}
        if not all(math.isfinite(x) for x in entry.values()):
            raise ValueError("Nonfinite sample")
        if row.get("fault") != "NONE":
            raise ValueError("Fault in FEEDBACK: " + row.get("fault", ""))
        if row.get("side") != "right":
            raise ValueError("Unexpected side")
        parsed.append(entry)
    parsed.sort(key=lambda x: x["time_s"])
    times = [r["time_s"] for r in parsed]
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Duplicate/backwards sample times")
    if any(not (0 <= r["pwm_logical"] <= 45 and r["max_pwm"] <= 45) for r in parsed):
        raise ValueError("FEEDBACK output/config exceeds the PWM45 cap")
    tail = [r for r in parsed if r["time_s"] >= times[-1] - tail_seconds]
    speeds = [r["raw"] for r in tail]
    filters = [r["filtered"] for r in tail]
    pwm_counts = Counter(int(r["pwm_logical"]) for r in tail)
    floor_rows = [r for r in tail if r["pwm_logical"] == 40]
    error_rows = [r for r in floor_rows if r["filtered"] > target]
    tail_duration = tail[-1]["time_s"] - tail[0]["time_s"] if len(tail) >= 2 else 0
    gaps = [round(b-a, 3) for a,b in zip([r["time_s"] for r in tail], [r["time_s"] for r in tail][1:]) if b-a > 0.12]
    stop_evidence = any(r.get("event") == "STOP" and all(r.get(f) == "1" for f in ("stop_command", "driver_ack", "mechanical_stop")) for r in records)
    return {
        "file": str(path), "feedback_samples": len(parsed), "tail_samples": len(tail),
        "tail_duration_s": round(tail_duration, 3), "tail_time_gaps_gt120ms": gaps,
        "target_mps": target,
        "tail_mean_filtered_mps": round(statistics.mean(filters), 5),
        "tail_mean_raw_mps": round(statistics.mean(speeds), 5),
        "tail_last_filtered_mps": round(filters[-1], 5),
        "tail_last_raw_mps": round(speeds[-1], 5),
        "tail_mean_filtered_error_pct": round((statistics.mean(filters)/target-1)*100, 2),
        "tail_last_filtered_error_pct": round((filters[-1]/target-1)*100, 2),
        "feedback_peak_raw_mps": round(max(r["raw"] for r in parsed), 5),
        "feedback_overshoot_raw_pct": round((max(r["raw"] for r in parsed)/target-1)*100, 2),
        "tail_pwm_histogram": dict(sorted(pwm_counts.items())),
        "floor40_share_pct": round(100*len(floor_rows)/len(tail), 1),
        "floor40_and_filtered_above_target": len(error_rows),
        "v2_floor_limited_evidence": bool(len(tail) >= 6 and len(error_rows) >= len(tail)*0.6),
        "stop_evidence": stop_evidence,
        "all_other_faults": sorted({r.get("fault", "") for r in records if r.get("fault") not in ("", "NONE")}),
        "comment": "No below-PWM40 observations: cannot infer whether 35-39 sustains RIGHT. A new separately guarded bench profile would be required."
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--tail", type=float, default=1.0, help="Tail window in seconds (default 1.0)")
    args = parser.parse_args()
    try:
        report = audit(args.csv, tail_seconds=args.tail)
    except (ValueError, OSError, KeyError, TypeError) as e:
        print("FAIL:", e, file=sys.stderr)
        return 2
    import json
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
