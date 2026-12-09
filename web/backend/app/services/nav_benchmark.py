from __future__ import annotations

import csv
import json
import math
import os
import re
import sys
import threading
from datetime import datetime
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_BENCHMARK_DIR = Path(
    os.getenv("NAV_BENCHMARK_DIR", str(REPO_ROOT / "logs" / "benchmarks"))
)
RUN_ID_RE = re.compile(r"^[A-Za-z0-9_-]{4,96}$")
STATION_ORDER = ["HOME", "CENTER", "CENTER (+)", "DE_DO_1", "DE_DO_2", "DE_DO_3"]
STATION_COLORS = {
    "HOME": "#16a34a",
    "CENTER": "#2563eb",
    "CENTER (+)": "#2563eb",
    "DE_DO_1": "#ea580c",
    "DE_DO_2": "#ca8a04",
    "DE_DO_3": "#9333ea",
}
_PLOT_LOCK = threading.Lock()


def _safe_slug(value: str, fallback: str = "run") -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", str(value or "").strip()).strip("_")
    return (cleaned[:40] or fallback)


def _to_float(val: Any) -> float | None:
    if val is None or val == "":
        return None
    try:
        num = float(val)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _to_int(val: Any, default: int = 0) -> int:
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def _base_stage_name(stage: str | None) -> str | None:
    if not stage:
        return None
    return re.sub(r"\s*\(\d+/\d+\)\s*$", "", str(stage).strip()) or None


def _percentile(sorted_vals: list[float], pct: float) -> float | None:
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * (pct / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return sorted_vals[int(k)]
    return sorted_vals[f] * (c - k) + sorted_vals[c] * (k - f)


def _group_stats(rows: list[dict[str, Any]], tolerance_cm: float) -> dict[str, Any]:
    total = len(rows)
    succeeded = sum(1 for r in rows if str(r.get("state", "")).upper() == "SUCCEEDED")
    failed = total - succeeded
    ok_rows = [r for r in rows if str(r.get("state", "")).upper() == "SUCCEEDED"]
    # Accuracy only means something for legs that arrived: a FAILED leg's "error" is the
    # distance from where the robot gave up (e.g. 149.8 cm) and would swamp mean/RMSE.
    errs = [e for r in ok_rows if (e := _to_float(r.get("err_cm"))) is not None]
    times = [t for r in rows if (t := _to_float(r.get("time_s"))) is not None]
    ok_times = [t for r in ok_rows if (t := _to_float(r.get("time_s"))) is not None]
    recs = [_to_int(r.get("recoveries"), 0) for r in rows]

    sorted_errs = sorted(errs)
    mean_err = (sum(errs) / len(errs)) if errs else None
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else None
    std_err = (
        math.sqrt(sum((e - mean_err) ** 2 for e in errs) / (len(errs) - 1))  # sample std
        if len(errs) > 1 and mean_err is not None
        else None
    )
    within_tol = sum(1 for e in errs if e <= tolerance_cm)
    zero_rec = sum(1 for c in recs if c == 0)

    return {
        "total_legs": total,
        "succeeded": succeeded,
        "failed": failed,
        "success_rate_pct": round((succeeded / total) * 100.0, 2) if total else 0.0,
        "mean_err_cm": round(mean_err, 2) if mean_err is not None else None,
        "rmse_cm": round(rmse, 2) if rmse is not None else None,
        "std_err_cm": round(std_err, 2) if std_err is not None else None,
        "median_err_cm": (
            round(_percentile(sorted_errs, 50.0), 2) if sorted_errs else None
        ),
        "p95_err_cm": (
            round(_percentile(sorted_errs, 95.0), 2) if sorted_errs else None
        ),
        "max_err_cm": round(max(errs), 2) if errs else None,
        "within_tolerance_count": within_tol,
        "within_tolerance_pct": (
            round((within_tol / len(errs)) * 100.0, 2) if errs else 0.0
        ),
        "tolerance_cm": round(float(tolerance_cm), 2),
        "mean_time_s": round(sum(ok_times) / len(ok_times), 2) if ok_times else None,
        "total_time_s": round(sum(times), 2) if times else 0.0,
        "total_recoveries": sum(recs),
        "zero_recovery_legs": zero_rec,
        "zero_recovery_pct": round((zero_rec / total) * 100.0, 2) if total else 0.0,
    }


def compute_benchmark_metrics(
    rows: list[dict[str, Any]],
    tolerance_cm: float = 6.0,
) -> dict[str, Any]:
    overall = _group_stats(rows, tolerance_cm=tolerance_cm)

    station_buckets: dict[str, list[dict[str, Any]]] = {}
    stage_buckets: dict[str, list[dict[str, Any]]] = {}
    stage_order: list[str] = []

    for row in rows:
        st = str(row.get("station") or "UNKNOWN").strip() or "UNKNOWN"
        station_buckets.setdefault(st, []).append(row)
        base_stage = _base_stage_name(row.get("stage"))
        if base_stage:
            if base_stage not in stage_buckets:
                stage_order.append(base_stage)
            stage_buckets.setdefault(base_stage, []).append(row)

    ordered_stations = sorted(
        station_buckets.keys(),
        key=lambda s: (STATION_ORDER.index(s) if s in STATION_ORDER else 99, s),
    )
    by_station = [
        {"station": st, **_group_stats(station_buckets[st], tolerance_cm=tolerance_cm)}
        for st in ordered_stations
    ]
    by_stage = [
        {"stage": sg, **_group_stats(stage_buckets[sg], tolerance_cm=tolerance_cm)}
        for sg in stage_order
    ]

    return {
        "overall": overall,
        "by_station": by_station,
        "by_stage": by_stage,
    }


def render_benchmark_chart(
    rows: list[dict[str, Any]],
    metrics: dict[str, Any],
    route_label: str,
    out_png: Path,
    tolerance_cm: float = 6.0,
) -> Path:
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle

    overall = metrics["overall"]
    by_station = metrics["by_station"]
    by_stage = metrics["by_stage"]

    with _PLOT_LOCK:
        fig = Figure(figsize=(14, 9.2), dpi=200, facecolor="#ffffff")
        FigureCanvasAgg(fig)
        axes = fig.subplots(2, 2)
        ax1, ax2 = axes[0]
        ax3, ax4 = axes[1]

        title_stats = (
            f"Success {overall['succeeded']}/{overall['total_legs']} ({overall['success_rate_pct']:.1f}%) | "
            f"Mean {overall['mean_err_cm'] if overall['mean_err_cm'] is not None else '-'} cm | "
            f"RMSE {overall['rmse_cm'] if overall['rmse_cm'] is not None else '-'} cm | "
            f"P95 {overall['p95_err_cm'] if overall['p95_err_cm'] is not None else '-'} cm | "
            f"Max {overall['max_err_cm'] if overall['max_err_cm'] is not None else '-'} cm | "
            f"Rec {overall['total_recoveries']}"
        )
        fig.suptitle(
            f"AMR-01 Navigation Benchmark: {route_label}\n{title_stats}",
            fontsize=12.5,
            fontweight="bold",
            color="#0f172a",
            y=0.98,
        )

        # Panel 1: Per-leg goal error
        leg_indices = list(range(1, len(rows) + 1))
        errs = [_to_float(r.get("err_cm")) for r in rows]
        valid_x = [i for i, e in zip(leg_indices, errs) if e is not None]
        valid_y = [e for e in errs if e is not None]
        if valid_x:
            ax1.plot(valid_x, valid_y, color="#2563eb", linewidth=1.6, marker="o", markersize=4, label="Goal error (cm)")
            ax1.axhline(tolerance_cm, color="#16a34a", linestyle="--", linewidth=1.3, label=f"xy_goal_tolerance ({tolerance_cm:.0f} cm)")
            if overall["mean_err_cm"] is not None:
                ax1.axhline(overall["mean_err_cm"], color="#f59e0b", linestyle="-.", linewidth=1.3, label=f"Mean ({overall['mean_err_cm']:.2f} cm)")
            rec_x = [i for i, r, e in zip(leg_indices, rows, errs) if e is not None and _to_int(r.get("recoveries")) > 0]
            rec_y = [e for r, e in zip(rows, errs) if e is not None and _to_int(r.get("recoveries")) > 0]
            if rec_x:
                ax1.scatter(rec_x, rec_y, color="#ea580c", marker="*", s=95, zorder=5, label="Recovery leg")
            fail_x = [i for i, r, e in zip(leg_indices, rows, errs) if e is not None and str(r.get("state", "")).upper() != "SUCCEEDED"]
            fail_y = [e for r, e in zip(rows, errs) if e is not None and str(r.get("state", "")).upper() != "SUCCEEDED"]
            if fail_x:
                ax1.scatter(fail_x, fail_y, color="#dc2626", marker="x", s=70, zorder=6, label="Failed leg")
            ax1.set_ylim(0, max(10.0, max(valid_y) * 1.2))
            ax1.legend(loc="upper right", fontsize=8, framealpha=0.9)
        ax1.set_title("1. Sai so dung theo tung chang (cm)", fontsize=10.5, fontweight="bold")
        ax1.set_xlabel("Chang (Leg #)", fontsize=9)
        ax1.set_ylabel("Sai so Euclidean (cm)", fontsize=9)
        ax1.grid(True, linestyle=":", alpha=0.55)

        # Panel 2: Per-station mean +/- std and max
        st_labels = [s["station"] for s in by_station]
        st_means = [s["mean_err_cm"] or 0.0 for s in by_station]
        st_stds = [s["std_err_cm"] or 0.0 for s in by_station]
        st_maxs = [s["max_err_cm"] or 0.0 for s in by_station]
        if st_labels:
            x_pos = list(range(len(st_labels)))
            colors = [STATION_COLORS.get(lbl, "#3b82f6") for lbl in st_labels]
            bars = ax2.bar(x_pos, st_means, yerr=st_stds, capsize=4, color=colors, alpha=0.82, edgecolor="#1e293b", linewidth=0.7, label="Mean +/- SD")
            ax2.scatter(x_pos, st_maxs, color="#dc2626", marker="D", s=38, zorder=5, label="Max (cm)")
            ax2.axhline(tolerance_cm, color="#16a34a", linestyle="--", linewidth=1.2)
            for bar, mean_v, st in zip(bars, st_means, by_station):
                ax2.text(
                    bar.get_x() + bar.get_width() / 2.0,
                    mean_v + 0.35,
                    f"{mean_v:.1f}\n(n={st['total_legs']})",
                    ha="center",
                    va="bottom",
                    fontsize=8,
                    fontweight="bold",
                )
            ax2.set_xticks(x_pos)
            ax2.set_xticklabels(st_labels, fontsize=8.5)
            ax2.set_ylim(0, max(10.0, max(st_maxs + [tolerance_cm]) * 1.25))
            ax2.legend(loc="upper right", fontsize=8)
        ax2.set_title("2. Sai so theo tung tram (Mean +/- SD & Max)", fontsize=10.5, fontweight="bold")
        ax2.set_ylabel("Sai so (cm)", fontsize=9)
        ax2.grid(True, axis="y", linestyle=":", alpha=0.55)

        # Panel 3: 2D landing scatter (dX, dY)
        pts_dx = []
        pts_dy = []
        for st_info in by_station:
            st = st_info["station"]
            dx_list = []
            dy_list = []
            for r in rows:
                if str(r.get("station") or "UNKNOWN").strip() == st:
                    dx = _to_float(r.get("dx_cm"))
                    dy = _to_float(r.get("dy_cm"))
                    if dx is not None and dy is not None:
                        dx_list.append(dx)
                        dy_list.append(dy)
            if dx_list:
                pts_dx.extend(dx_list)
                pts_dy.extend(dy_list)
                ax3.scatter(
                    dx_list,
                    dy_list,
                    s=36,
                    alpha=0.85,
                    color=STATION_COLORS.get(st, "#3b82f6"),
                    edgecolors="#0f172a",
                    linewidths=0.4,
                    label=st,
                )
        lim = max(10.0, *(abs(v) * 1.25 for v in (pts_dx + pts_dy))) if (pts_dx or pts_dy) else 12.0
        ax3.add_patch(Circle((0, 0), tolerance_cm, fill=False, edgecolor="#16a34a", linestyle="--", linewidth=1.3, label=f"R={tolerance_cm:.0f} cm"))
        ax3.add_patch(Circle((0, 0), 10.0, fill=False, edgecolor="#f59e0b", linestyle=":", linewidth=1.1, label="R=10 cm"))
        ax3.axhline(0, color="#94a3b8", linewidth=0.8)
        ax3.axvline(0, color="#94a3b8", linewidth=0.8)
        ax3.set_xlim(-lim, lim)
        ax3.set_ylim(-lim, lim)
        ax3.set_aspect("equal", adjustable="box")
        ax3.legend(loc="upper right", fontsize=7.5, ncol=2, framealpha=0.9)
        ax3.set_title("3. Phan tan diem dung 2D (dX, dY quanh muc tieu)", fontsize=10.5, fontweight="bold")
        ax3.set_xlabel("dX (cm)", fontsize=9)
        ax3.set_ylabel("dY (cm)", fontsize=9)
        ax3.grid(True, linestyle=":", alpha=0.55)

        # Panel 4: Stage summary (if multi-stage suite) or per-leg time & recoveries
        if len(by_stage) >= 2:
            sg_labels = [s["stage"] for s in by_stage]
            sg_errs = [s["mean_err_cm"] or 0.0 for s in by_stage]
            sg_times = [s["mean_time_s"] or 0.0 for s in by_stage]
            x_sg = list(range(len(sg_labels)))
            w = 0.38
            b1 = ax4.bar([x - w / 2 for x in x_sg], sg_errs, width=w, color="#2563eb", alpha=0.85, label="Mean Err (cm)")
            ax4_t = ax4.twinx()
            b2 = ax4_t.bar([x + w / 2 for x in x_sg], sg_times, width=w, color="#f97316", alpha=0.78, label="Mean Time (s)")
            for bar, v in zip(b1, sg_errs):
                ax4.text(bar.get_x() + bar.get_width() / 2, v + 0.2, f"{v:.1f}", ha="center", va="bottom", fontsize=7.5, color="#1d4ed8")
            for bar, v in zip(b2, sg_times):
                ax4_t.text(bar.get_x() + bar.get_width() / 2, v + 0.4, f"{v:.1f}s", ha="center", va="bottom", fontsize=7.5, color="#c2410c")
            ax4.set_xticks(x_sg)
            ax4.set_xticklabels(sg_labels, rotation=18, ha="right", fontsize=8)
            ax4.set_ylabel("Mean Err (cm)", fontsize=9, color="#1d4ed8")
            ax4_t.set_ylabel("Mean Time (s)", fontsize=9, color="#c2410c")
            ax4.set_ylim(0, max(10.0, max(sg_errs) * 1.3))
            ax4_t.set_ylim(0, max(10.0, max(sg_times) * 1.3))
            ax4.set_title("4. So sanh tung kieu vong (Sai so TB & Thoi gian TB)", fontsize=10.5, fontweight="bold")
            ax4.grid(True, axis="y", linestyle=":", alpha=0.55)
        else:
            times = [_to_float(r.get("time_s")) or 0.0 for r in rows]
            recs = [_to_int(r.get("recoveries"), 0) for r in rows]
            bar_colors = ["#ea580c" if c > 0 else "#0ea5e9" for c in recs]
            ax4.bar(leg_indices, times, color=bar_colors, alpha=0.85, edgecolor="#0f172a", linewidth=0.5)
            if overall["mean_time_s"] is not None:
                ax4.axhline(overall["mean_time_s"], color="#0f172a", linestyle="--", linewidth=1.2, label=f"Mean {overall['mean_time_s']:.1f}s")
                ax4.legend(loc="upper right", fontsize=8)
            ax4.set_title("4. Thoi gian chay tung chang (cam = co recovery)", fontsize=10.5, fontweight="bold")
            ax4.set_xlabel("Chang (Leg #)", fontsize=9)
            ax4.set_ylabel("Thoi gian (s)", fontsize=9)
            ax4.grid(True, axis="y", linestyle=":", alpha=0.55)

        fig.tight_layout(rect=[0, 0, 1, 0.92])
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=200)

    return out_png


def save_benchmark_report(
    payload: dict[str, Any],
    base_dir: Path | None = None,
) -> dict[str, Any]:
    rows = list(payload.get("rows") or [])
    if not rows:
        raise ValueError("Benchmark report requires at least 1 arrival row.")

    route_id = str(payload.get("route_id") or "custom").strip() or "custom"
    route_label = str(payload.get("route_label") or route_id).strip() or route_id
    outcome = str(payload.get("outcome") or "COMPLETED").strip() or "COMPLETED"
    tolerance_cm = float(payload.get("tolerance_cm") or 6.0)

    root = Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR
    root.mkdir(parents=True, exist_ok=True)

    now = datetime.now()
    ts_str = now.strftime("%Y%m%d_%H%M%S")
    run_id = f"nav_{ts_str}_{_safe_slug(route_id, 'run')}"
    run_dir = root / run_id
    suffix = 1
    while True:
        try:
            run_dir.mkdir()  # atomic claim: two concurrent saves never share a run_id
            break
        except FileExistsError:
            run_id = f"nav_{ts_str}_{_safe_slug(route_id, 'run')}_{suffix}"
            run_dir = root / run_id
            suffix += 1

    metrics = compute_benchmark_metrics(rows, tolerance_cm=tolerance_cm)

    csv_path = run_dir / "arrivals.csv"
    fieldnames = [
        "Index",
        "Station",
        "Stage",
        "State",
        "Target_X",
        "Target_Y",
        "Actual_X",
        "Actual_Y",
        "dX_cm",
        "dY_cm",
        "Err_cm",
        "Time_s",
        "Recoveries",
    ]
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for idx, r in enumerate(rows, start=1):
            writer.writerow(
                {
                    "Index": idx,
                    "Station": r.get("station", ""),
                    "Stage": r.get("stage") or "",
                    "State": r.get("state", ""),
                    "Target_X": f"{_to_float(r.get('target_x')):.3f}" if _to_float(r.get("target_x")) is not None else "",
                    "Target_Y": f"{_to_float(r.get('target_y')):.3f}" if _to_float(r.get("target_y")) is not None else "",
                    "Actual_X": f"{_to_float(r.get('actual_x')):.3f}" if _to_float(r.get("actual_x")) is not None else "",
                    "Actual_Y": f"{_to_float(r.get('actual_y')):.3f}" if _to_float(r.get("actual_y")) is not None else "",
                    "dX_cm": f"{_to_float(r.get('dx_cm')):.2f}" if _to_float(r.get("dx_cm")) is not None else "",
                    "dY_cm": f"{_to_float(r.get('dy_cm')):.2f}" if _to_float(r.get("dy_cm")) is not None else "",
                    "Err_cm": f"{_to_float(r.get('err_cm')):.2f}" if _to_float(r.get("err_cm")) is not None else "",
                    "Time_s": f"{_to_float(r.get('time_s')):.2f}" if _to_float(r.get("time_s")) is not None else "",
                    "Recoveries": _to_int(r.get("recoveries"), 0),
                }
            )

    chart_path = run_dir / "benchmark_report.png"
    render_benchmark_chart(
        rows=rows,
        metrics=metrics,
        route_label=route_label,
        out_png=chart_path,
        tolerance_cm=tolerance_cm,
    )

    report = {
        "run_id": run_id,
        "created_at": now.isoformat(timespec="seconds"),
        "route_id": route_id,
        "route_label": route_label,
        "outcome": outcome,
        "output_dir": str(run_dir),
        "chart_url": f"/api/ros/navigation/benchmark-reports/{run_id}/chart.png",
        "csv_url": f"/api/ros/navigation/benchmark-reports/{run_id}/arrivals.csv",
        **metrics,
    }
    (run_dir / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return report


def resolve_benchmark_artifact(
    run_id: str,
    filename: str,
    base_dir: Path | None = None,
) -> Path:
    if not RUN_ID_RE.match(str(run_id or "")):
        raise ValueError("Invalid benchmark run_id")
    if filename not in {"benchmark_report.png", "arrivals.csv", "summary.json"}:
        raise ValueError("Unsupported artifact filename")
    root = (Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR).resolve()
    target = (root / run_id / filename).resolve()
    if root not in target.parents or not target.is_file():
        raise FileNotFoundError(f"Benchmark artifact not found: {run_id}/{filename}")
    return target


def list_benchmark_reports(
    limit: int = 12,
    base_dir: Path | None = None,
) -> list[dict[str, Any]]:
    root = Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR
    if not root.is_dir():
        return []
    reports: list[dict[str, Any]] = []
    for entry in sorted(root.iterdir(), key=lambda p: p.name, reverse=True):
        if not entry.is_dir():
            continue
        summary_file = entry / "summary.json"
        if not summary_file.is_file():
            continue
        try:
            data = json.loads(summary_file.read_text(encoding="utf-8"))
            reports.append(data)
        except Exception:
            continue
        if len(reports) >= limit:
            break
    return reports


def load_rows_from_csv(csv_path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for raw in reader:
            rows.append(
                {
                    "station": raw.get("Station") or raw.get("station") or "",
                    "stage": raw.get("Stage") or raw.get("stage") or None,
                    "state": raw.get("State") or raw.get("state") or "SUCCEEDED",
                    "target_x": _to_float(raw.get("Target_X") or raw.get("target_x")),
                    "target_y": _to_float(raw.get("Target_Y") or raw.get("target_y")),
                    "actual_x": _to_float(raw.get("Actual_X") or raw.get("actual_x")),
                    "actual_y": _to_float(raw.get("Actual_Y") or raw.get("actual_y")),
                    "dx_cm": _to_float(raw.get("dX_cm") or raw.get("dx_cm")),
                    "dy_cm": _to_float(raw.get("dY_cm") or raw.get("dy_cm")),
                    "err_cm": _to_float(raw.get("Err_cm") or raw.get("err_cm")),
                    "time_s": _to_float(raw.get("Time_s") or raw.get("time_s")),
                    "recoveries": _to_int(raw.get("Recoveries") or raw.get("recoveries"), 0),
                }
            )
    return rows


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python -m app.services.nav_benchmark <arrivals.csv> [route_label]")
        raise SystemExit(2)
    src_csv = Path(sys.argv[1])
    label = sys.argv[2] if len(sys.argv) > 2 else src_csv.stem
    loaded = load_rows_from_csv(src_csv)
    saved = save_benchmark_report(
        {"route_id": src_csv.stem, "route_label": label, "outcome": "OFFLINE_CSV", "rows": loaded}
    )
    print(json.dumps(saved, ensure_ascii=False, indent=2))
