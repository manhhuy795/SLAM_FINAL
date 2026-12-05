"""Offline analysis of forward, wheels-lifted SysId captures. No serial I/O."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import statistics

from motor_calibrate import assess_long_hold, long_hold_window


CAPTURE = re.compile(r"sysid_(left|right)_(breakaway|sustain)_s(\d+)_p(\d+)_(3s_)?(?:long_)?(START|HOLD)_\d+_\d+\.csv")


def capture_point(path, side, mode, start, pwm, phase, hold_ms=1500):
    point = dict(file=path.name, side=side, mode=mode, pwm=pwm, hold_ms=hold_ms if mode=="sustain" else 0,
                 result="INCONCLUSIVE", reason="")
    cap = 50 if side == "left" else 60
    try:
        if not 1 <= pwm <= start <= cap or start != (pwm if mode == "breakaway" else cap):
            raise ValueError("Invalid START/HOLD PWM metadata")
        with path.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        if not rows or any(row["phase"] != phase for row in rows):
            raise ValueError("Missing or inconsistent phase")
        terminal = rows[-1]
        if any(terminal[key] != "1" for key in ("stop_command", "driver_ack", "mechanical_stop")):
            return dict(point, result="FAIL", reason="STOP not confirmed")
        if terminal["event"] == "ERROR":
            result = "NO_START" if mode == "breakaway" and "PROFILE_NOT_STARTED" in terminal["fault"] else (
                "NO_SUSTAIN" if mode == "sustain" and "PROFILE_HOLD_NO_PROGRESS" in terminal["fault"] else "FAIL")
            return dict(point, result=result, reason=terminal["fault"])
        if terminal["event"] != "STOP" or terminal["fault"] != "NONE":
            raise ValueError("Missing successful terminal STOP")
        samples = rows[:-1]
        for row in samples:
            raw, filtered, vin = (float(row[key]) for key in ("raw_mps", "filtered_mps", "vin"))
            if (row["event"] != "sample" or row["fault"] != "NONE" or int(row["i2c"]) or
                    not all(map(math.isfinite, (raw, filtered, vin))) or not 8 <= vin <= 12.6 or
                    not -.025 <= raw < .30 or not 1 <= int(row["dt_ms"]) <= 200 or
                    int(row["pwm_command"]) != (pwm if phase == "HOLD" else start)):
                return dict(point, result="FAIL", reason="Invalid or faulted sample")
        if mode == "breakaway":
            if (terminal["state"]!="DONE" or terminal["estop"]!="1" or
                    not 200<=int(terminal["elapsed_ms"])<=250 or int(terminal["ticks"])<24 or
                    sum(int(r["delta"])>=3 and float(r["raw_mps"])>0 for r in samples)<2):
                return dict(point, reason="Missing forward START evidence")
            return dict(point, result="PASS", reason="Qualified forward START with confirmed STOP")
        if terminal["state"] != "DONE" or terminal["estop"] != "1":
            return dict(point, result="FAIL", reason="Missing firmware DONE/ESTOP")
        if hold_ms==3000 and not 3000<=int(terminal["elapsed_ms"])-int(terminal["hold_start_ms"])<=3025:
            return dict(point, result="FAIL", reason="HOLD duration does not match 3000 ms profile")
        stats = assess_long_hold(samples,hold_ms)
        if stats["result"] != "PASS":
            return dict(point, result=stats["result"], reason=stats["reason"])
        vin = [float(r["vin"]) for r in long_hold_window(samples,hold_ms)]
        return dict(point, **{k:stats[k] for k in ("mean_mps", "slope_mps2", "stddev_mps", "peak_to_peak_mps","covered_ms")},
                    result="PASS", reason=stats["reason"], vin_min=min(vin), vin_max=max(vin))
    except (KeyError, TypeError, ValueError) as exc:
        return dict(point, result="FAIL", reason=f"Invalid capture: {exc}")


def fit_side(points):
    groups = {}
    for point in points:
        groups.setdefault((point["mode"], point["pwm"]), []).append(point)
    levels = []
    breakaway = []
    no_start = []
    no_sustain = []
    for (mode, pwm), runs in sorted(groups.items()):
        if len(runs) < 3:
            continue
        if mode == "breakaway":
            if all(r["result"] == "PASS" for r in runs):
                breakaway.append(pwm)
            elif all(r["result"] == "NO_START" for r in runs):
                no_start.append(pwm)
        elif all(r["result"] == "NO_SUSTAIN" for r in runs):
            no_sustain.append(pwm)
        elif all(r["result"] == "PASS" for r in runs):
            speeds = [r["mean_mps"] for r in runs]
            mean = statistics.mean(speeds)
            if max(speeds)-min(speeds) <= max(.008, .10*mean):
                levels.append((mean, pwm, runs))
    info = dict(result="INCONCLUSIVE", eligible_levels=len(levels),
                breakaway_lowest_repeated_pwm=min(breakaway, default=None),
                breakaway_highest_repeated_no_start_pwm=max(no_start, default=None),
                sustained_lowest_tested_pwm=levels[0][1] if levels else None,
                sustained_speed_at_lowest_pwm=levels[0][0] if levels else None,
                confirmed_no_sustain_pwm=no_sustain)
    if len(levels) < 3 or levels[-1][0]-levels[0][0] < .02:
        return dict(info, reason="Need three repeatable PWM levels spanning at least .02 m/s")
    if any(a[0] >= b[0] for a,b in zip(levels,levels[1:])):
        return dict(info, reason="Speed means are not strictly increasing across tested PWM levels")
    measurements = [r for _,_,runs in levels for r in runs]
    vin_min = min(r["vin_min"] for r in measurements)
    vin_max = max(r["vin_max"] for r in measurements)
    if vin_max-vin_min > .30:
        return dict(info, reason="VIN spread exceeds .30 V; separate or repeat the measurements")
    xs, ys = zip(*((speed,pwm) for speed,pwm,_ in levels))
    kv, ks = statistics.linear_regression(xs, ys)
    if kv <= 0 or ks < 0:
        return dict(info, reason="Unphysical intercept or slope; review deadband and selected range")
    residuals = [p-ks-kv*v for v,p in zip(xs,ys)]
    heldout = []
    for i, (speed,pwm) in enumerate(zip(xs,ys)):
        slope, offset = statistics.linear_regression(xs[:i]+xs[i+1:], ys[:i]+ys[i+1:])
        heldout.append(abs((pwm-offset)/slope-speed))
    return dict(info, result="FIT_CANDIDATE", kS_pwm=ks, kV_pwm_per_mps=kv,
                rmse_pwm=math.sqrt(statistics.mean(x*x for x in residuals)), max_heldout_error_mps=max(heldout),
                vin_min=vin_min, vin_max=vin_max,
                speed_min_mps=min(xs), speed_max_mps=max(xs), targets_in_range=[v for v in (.08,.10) if min(xs)<=v<=max(xs)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--hold-ms",type=int,choices=(1500,3000),default=1500)
    args = parser.parse_args()
    points = []
    for path in sorted(args.captures.glob("sysid_*.csv")):
        match = CAPTURE.fullmatch(path.name)
        if not match:
            continue
        side, mode, start, pwm, three_seconds, phase = match.groups()
        if bool(three_seconds)!=(args.hold_ms==3000) or (three_seconds and mode!="sustain"):
            continue
        if phase == ("START" if mode == "breakaway" else "HOLD"):
            points.append(capture_point(path,side,mode,int(start),int(pwm),phase,args.hold_ms))
    if not points:
        parser.error(f"No SysId captures for --hold-ms {args.hold_ms}")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    args.output.mkdir(parents=True, exist_ok=False)
    summary={}
    for side in ("left","right"):
        runs=[p for p in points if p["side"]==side]
        if args.hold_ms==1500:
            summary[side]=fit_side(runs)
        else:
            summary[side]={"hold_ms":3000,"runs":len(runs),"stable_runs":sum(p["result"]=="PASS" for p in runs)}
    with (args.output/"points.csv").open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(dict.fromkeys(k for p in points for k in p)))
        writer.writeheader()
        writer.writerows(points)
    (args.output/("summary.json" if args.hold_ms==3000 else "fit.json")).write_text(
        json.dumps(summary, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
    for axis, (side, fit) in zip(axes, summary.items()):
        measured = [p for p in points if p["side"]==side and "mean_mps" in p]
        axis.scatter([p["mean_mps"] for p in measured], [p["pwm"] for p in measured], label="Stable HOLD captures")
        if fit.get("result") == "FIT_CANDIDATE":
            speeds = [fit["speed_min_mps"], fit["speed_max_mps"]]
            axis.plot(speeds, [fit["kS_pwm"]+fit["kV_pwm_per_mps"]*v for v in speeds], label="Fit candidate")
        axis.set(title=side.upper(), xlabel="Forward speed (m/s)", ylabel="Commanded PWM")
        axis.grid(alpha=.3)
        axis.legend()
    fig.savefig(args.output/"pwm_velocity.png", dpi=160)
    print(json.dumps(summary, indent=2, allow_nan=False))
    if args.hold_ms==3000:
        return 1 if any(p["result"] in ("FAIL","NO_SUSTAIN") for p in points) else 2 if any(p["result"]!="PASS" for p in points) else 0
    return 0 if all(f["result"]=="FIT_CANDIDATE" for f in summary.values()) else 2


if __name__ == "__main__":
    raise SystemExit(main())
