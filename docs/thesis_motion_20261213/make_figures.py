"""Thesis figures and metrics: AMR-01 navigation, no load vs 1.3 kg payload (2026-12-13).

Run from the repo root:  py -3.11 docs/thesis_motion_20261213/make_figures.py
Needs the two benchmark folders in logs/benchmarks/ and the two flight logs in logs/.
"""
import csv
import datetime as dt
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.ticker  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import calibrate_lidar_mount as lidar  # noqa: E402

RUNS = [
    {"key": "noload", "label": "Không tải", "color": "#257de0",
     "bench": "nav_20261213_131006_SUITE_ALL_X3",
     "flight": "flight_20261213_130852_partial.jsonl", "window": ("13:10:06", "13:30:08")},
    {"key": "load", "label": "Tải 1,3 kg", "color": "#f47230",
     "bench": "nav_20261213_194037_SUITE_ALL_X3",
     "flight": "flight_20261213_192828_partial.jsonl", "window": ("19:40:37", "20:01:52")},
]
STATIONS = ["HOME", "CENTER", "DE_DO_1", "DE_DO_2", "DE_DO_3"]
TOL_CM = 6.0  # Nav2 xy_goal_tolerance
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def vn(value, digits=1):
    """Vietnamese decimal comma."""
    return f"{value:.{digits}f}".replace(".", ",")

plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9, "axes.edgecolor": "#bdbdbd",
    "axes.labelcolor": TEXT2, "xtick.color": TEXT2, "ytick.color": TEXT2,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.6, "axes.axisbelow": True,
    "savefig.dpi": 220, "savefig.bbox": "tight", "legend.frameon": False,
})


def load_arrivals(run):
    path = os.path.join(ROOT, "logs", "benchmarks", run["bench"], "arrivals.csv")
    with open(path, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def load_flight(run):
    recs = []
    with open(os.path.join(ROOT, "logs", run["flight"]), encoding="utf-8", errors="replace") as f:
        for line in f:
            try:
                recs.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    w0 = dt.datetime.fromisoformat(recs[0]["wall_time"])
    day = w0.strftime("%Y-%m-%d")
    t = [(dt.datetime.fromisoformat(f"{day}T{s}{w0.strftime('%z')[:3]}:{w0.strftime('%z')[3:]}") - w0).total_seconds()
         for s in run["window"]]
    return [r for r in recs if "t" in r and t[0] <= r["t"] <= t[1]]


def motion_stats(recs):
    mot = [m for m in recs if m["type"] == "mot"]
    driven = [m for m in mot if max(abs(m["left_target_mps"]), abs(m["right_target_mps"])) > 0.08]

    def stopped(m, side):
        return abs(m[side + "_measured_mps"]) < 0.02 and abs(m[side + "_target_mps"]) > 0.08

    longest = run = 0.0
    prev = None
    for m in mot:
        s = stopped(m, "left") or stopped(m, "right")
        run = run + (m["t"] - prev) if (s and prev is not None) else (run if s else 0.0)
        longest, prev = max(longest, run), m["t"]
    vin = [m["vin"] for m in driven if m["vin"] > 1]
    ticks = [(r["map_pose"], r["map_odom"]) for r in recs
             if r["type"] == "tick" and r.get("map_pose") and r.get("map_odom")]
    yaw = lidar.fit(lidar.hops(ticks))[0]
    return {
        "both_stopped_pct": 100 * np.mean([stopped(m, "left") and stopped(m, "right") for m in driven]),
        "one_stopped_pct": 100 * np.mean([stopped(m, "left") or stopped(m, "right") for m in driven]),
        "longest_stall_s": longest,
        "vin_start_v": float(np.median(vin[:300])), "vin_end_v": float(np.median(vin[-300:])),
        "firmware_faults": sum(m["firmware_fault"] not in ("NONE", "") for m in mot),
        "lidar_residual_deg": math.degrees(yaw),
    }


def summarize(run, rows, mot):
    err = np.array([float(r["Err_cm"]) for r in rows if r["State"] == "SUCCEEDED"])
    rec = [int(float(r["Recoveries"] or 0)) for r in rows]
    laps = [np.mean([float(r["Err_cm"]) for r in rows[i:i + 26]]) for i in range(0, len(rows), 26)]
    return {
        "condition": run["label"], "legs": len(rows), "succeeded": int(len(err)),
        "mean_err_cm": err.mean(), "median_err_cm": float(np.median(err)),
        "p95_err_cm": float(np.percentile(err, 95)), "max_err_cm": err.max(),
        "within_6cm_pct": 100 * np.mean(err <= TOL_CM), "within_3cm_pct": 100 * np.mean(err <= 3.0),
        "mean_time_s": np.mean([float(r["Time_s"]) for r in rows]),
        "recoveries": sum(rec), "legs_with_recovery": sum(x > 0 for x in rec),
        **{f"lap{i + 1}_mean_err_cm": v for i, v in enumerate(laps)},
        **mot,
    }


COMMA = matplotlib.ticker.FuncFormatter(lambda v, _: f"{v:g}".replace(".", ","))


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), facecolor="white")
    plt.close(fig)


def fig_ecdf(data):
    fig, ax = plt.subplots(figsize=(6.3, 3.4))
    for run, rows, s in data:
        e = np.sort([float(r["Err_cm"]) for r in rows])
        y = np.arange(1, len(e) + 1) / len(e) * 100
        ax.step(np.r_[0, e], np.r_[0, y], where="post", color=run["color"], lw=2)
        ax.annotate(f"{run['label']}: {vn(s['within_6cm_pct'])}% ≤ 6 cm",
                    xy=(e[-1], 100), xytext=(e[-1] + 0.15, 100 - (8 if run["key"] == "load" else 0)),
                    color=TEXT, fontsize=8.5, va="center")
    ax.axvline(TOL_CM, color=TEXT2, lw=1, ls="--")
    ax.text(TOL_CM + 0.08, 4, "dung sai 6 cm", color=TEXT2, fontsize=8)
    ax.xaxis.set_major_formatter(COMMA)
    ax.set(xlabel="Sai số khi dừng (cm)", ylabel="Tỷ lệ chặng (%)", xlim=(0, 10.5), ylim=(0, 104))
    ax.set_title("Phân bố tích lũy sai số dừng (78 chặng mỗi điều kiện)", loc="left", color=TEXT, fontsize=10)
    save(fig, "fig1_ecdf_sai_so.png")


def grouped_bars(data, value, ylabel, title, name, fmt):
    fig, ax = plt.subplots(figsize=(6.3, 3.2))
    x = np.arange(len(STATIONS))
    w = 0.36
    for i, (run, rows, _) in enumerate(data):
        vals = [np.mean([float(r[value]) for r in rows if r["Station"] == st]) for st in STATIONS]
        bars = ax.bar(x + (i - 0.5) * (w + 0.02), vals, w, color=run["color"], label=run["label"])
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v, vn(v), ha="center", va="bottom",
                    fontsize=7.5, color=TEXT)
    ax.set_xticks(x, STATIONS)
    ax.yaxis.set_major_formatter(COMMA)
    ax.grid(axis="x", visible=False)
    ax.set(ylabel=ylabel)
    ax.legend(loc="upper left", ncols=2, bbox_to_anchor=(0, 1.02))
    ax.set_ylim(0, ax.get_ylim()[1] * 1.15)
    ax.set_title(title, loc="left", color=TEXT, fontsize=10, pad=18)
    save(fig, name)


def fig_sequence(data):
    fig, axes = plt.subplots(2, 1, figsize=(6.3, 4.2), sharex=True, sharey=True)
    for ax, (run, rows, s) in zip(axes, data):
        e = [float(r["Err_cm"]) for r in rows]
        ax.plot(range(1, len(e) + 1), e, "o", ms=3.2, color=run["color"], mec="white", mew=0.5)
        ax.axhline(TOL_CM, color=TEXT2, lw=1, ls="--")
        for lap in (26.5, 52.5):
            ax.axvline(lap, color="#bdbdbd", lw=0.8)
        ax.text(0.01, 0.92, f"{run['label']}  ·  trung bình {vn(s['mean_err_cm'], 2)} cm",
                transform=ax.transAxes, color=TEXT, fontsize=8.5, va="top")
        ax.set(ylabel="Sai số (cm)", ylim=(0, 8))
    for i, xc in enumerate((13.5, 39.5, 65.5)):
        axes[0].text(xc, 8.05, f"Vòng {i + 1}", ha="center", va="bottom", color=TEXT2, fontsize=8)
    axes[1].set_xlabel("Thứ tự chặng")
    fig.suptitle("Sai số dừng theo từng chặng (3 vòng × 26 chặng)", x=0.07, ha="left", color=TEXT, fontsize=10)
    save(fig, "fig3_sai_so_theo_chang.png")


def fig_motion(data):
    fig, ax = plt.subplots(figsize=(6.3, 2.8))
    labels = ["Cả hai bánh đứng yên", "Ít nhất một bánh đứng yên"]
    keys = ["both_stopped_pct", "one_stopped_pct"]
    y = np.arange(len(labels))
    h = 0.34
    for i, (run, _, s) in enumerate(data):
        vals = [s[k] for k in keys]
        bars = ax.barh(y + (i - 0.5) * (h + 0.02), vals, h, color=run["color"], label=run["label"])
        for b, v in zip(bars, vals):
            ax.text(v + 0.3, b.get_y() + b.get_height() / 2, f"{vn(v, 0)}%", va="center", fontsize=8, color=TEXT)
    ax.set_yticks(y, labels)
    ax.invert_yaxis()
    ax.grid(axis="y", visible=False)
    ax.set(xlabel="% thời gian có lệnh chạy", xlim=(0, 25))
    ax.legend(loc="upper right")
    ax.set_title("Bánh xe không quay dù có lệnh chạy", loc="left", color=TEXT, fontsize=10)
    save(fig, "fig5_banh_dung_yen.png")


def write_tables(summaries):
    keys = list(summaries[0].keys())
    with open(os.path.join(OUT, "metrics.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["metric"] + [s["condition"] for s in summaries])
        for k in keys[1:]:
            w.writerow([k] + [round(s[k], 3) if isinstance(s[k], float) else s[k] for s in summaries])


def main():
    data, summaries = [], []
    for run in RUNS:
        rows = load_arrivals(run)
        s = summarize(run, rows, motion_stats(load_flight(run)))
        data.append((run, rows, s))
        summaries.append(s)
    fig_ecdf(data)
    grouped_bars(data, "Err_cm", "Sai số trung bình (cm)", "Sai số dừng trung bình theo trạm",
                 "fig2_sai_so_theo_tram.png", "{:.1f}")
    fig_sequence(data)
    grouped_bars(data, "Time_s", "Thời gian trung bình (s)", "Thời gian mỗi chặng theo trạm đích",
                 "fig4_thoi_gian_theo_tram.png", "{:.1f}")
    fig_motion(data)
    write_tables(summaries)
    for s in summaries:
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in s.items()})


if __name__ == "__main__":
    main()
