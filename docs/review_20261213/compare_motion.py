"""Motion measures used in REVIEW.md. Run from the repository root: py -3.11 docs/review_20261213/compare_motion.py

motor records are ~4 Hz, so every duration has a resolution of about 0.25 s.
"""
import json

import numpy as np

L = "logs/flight_20261212_"
RUNS = [  # name, file, time window in the log (None = whole file)
    ("R1 165636 0 kg, old fw", L + "165537.jsonl", None),
    ("R2 170640 1.3 kg, old fw, CANCELLED", L + "170602.jsonl", None),
    ("R3 213713 1.3 kg, old fw", L + "213620_partial.jsonl", None),
    ("R4 221843 label 1.3 kg, assist v1", L + "221737_partial.jsonl", (0, 480)),
    ("R5 222644 1.3 kg, assist v1, CANCELLED", L + "221737_partial.jsonl", (510, 771)),
    ("R6 224542 1.3 kg, assist v1", L + "224443_partial.jsonl", None),
]
SIDES = ("left", "right")


def load(path, window):
    out = []
    for line in open(path, encoding="utf-8", errors="replace"):
        try:
            r = json.loads(line)
        except ValueError:
            continue
        if r["type"] != "header" and (window is None or window[0] <= r["t"] <= window[1]):
            out.append(r)
    return out


for name, path, window in RUNS:
    R = load(path, window)
    ev = [r for r in R if r["type"] == "event"]
    goals = [r["t"] for r in ev if "Received a goal" in r["msg"]]
    done = [r["t"] for r in ev if r["msg"] == "Goal succeeded"]
    mot = [r for r in R if r["type"] == "mot"]
    fault = next((r["t"] for r in mot if "STALL" in str(r["firmware_fault"]) and r["t"] > goals[0]), None)
    M = [m for m in mot if goals[0] <= m["t"] <= max(done[-1], fault or 0)]
    cmd = still = partial = 0
    stalls, start = [], None
    rolling, released, stuck_high = {"left": [], "right": []}, [], 0
    for i, m in enumerate(M):
        tg = [m[s + "_target_mps"] for s in SIDES]
        v = [m[s + "_raw_mps"] for s in SIDES]
        active = max(map(abs, tg)) > .08
        stop = active and all(abs(x) < .015 for x in v)
        cmd += active
        still += stop
        partial += active and any(abs(a) > .08 and abs(b) < .015 for a, b in zip(tg, v))
        if stop and start is None:
            start = m["t"]
        if not stop and start is not None:
            stalls.append(m["t"] - start)
            start = None
        for s, target, speed in zip(SIDES, tg, v):
            if abs(target) < .08 or i == 0:
                continue
            k = np.sign(target)
            pwm, speed, before = m[s + "_pwm"] * k, speed * k, M[i - 1][s + "_raw_mps"] * k
            stuck_high += pwm >= 125 and abs(speed) < .02
            if min(speed, before) > .5 * abs(target) and abs(speed - before) < .03:
                rolling[s].append(pwm)
            if M[i - 1][s + "_pwm"] * k >= 118 and before < .03 <= speed and i + 3 < len(M):
                nxt = M[i:i + 4]
                r = [x[s + "_raw_mps"] * k / abs(target) for x in nxt]
                released.append((min(r[1:]) < .15, max(r) > 1.45, any(abs(x[s + "_target_mps"]) < .01 for x in nxt)))
    both = np.array(rolling["left"] + rolling["right"])
    print(f"{name}\n  legs done {len(done)} | both wheels still {100 * still / cmd:.0f}% of commanded time, at least one "
          f"{100 * partial / cmd:.0f}% | stalls >=0.6 s per leg {sum(x >= .6 for x in stalls) / len(done):.2f}, >=2 s "
          f"{sum(x >= 2 for x in stalls)}, longest {max(stalls):.1f} s | Vin {np.median([m['vin'] for m in M]):.2f}")
    print(f"  steady rolling PWM: left p50 {np.median(rolling['left']):.0f}, right p50 {np.median(rolling['right']):.0f}, both "
          + " ".join(f"p{q} {np.percentile(both, q):.0f}" for q in (50, 75, 90, 97)) + f" | samples >=125 PWM and <0.02 m/s: {stuck_high}")
    if released:
        a = 100 * np.mean(released, axis=0)
        print(f"  after breaking away from >=118 PWM (n={len(released)}), next 0.75 s: stops again {a[0]:.0f}%, "
              f"over 1.45x target {a[1]:.0f}%, host zeroed the target {a[2]:.0f}%")
    if fault:
        print(f"  first STALL fault at t={fault}")
