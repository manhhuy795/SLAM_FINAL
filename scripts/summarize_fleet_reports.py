"""Summarize real-robot 2-robot fleet test reports into thesis-ready Markdown tables.

Usage:
    py -3.11 scripts/summarize_fleet_reports.py
    py -3.11 scripts/summarize_fleet_reports.py --since 20261216 --only-passed
"""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path
from statistics import mean
from typing import Any

DEFAULT_REPORTS_DIR = Path(__file__).resolve().parents[1] / "web" / "backend" / "data" / "fleet_test_reports"

SCENARIO_LABELS = {
    "station_lock": "Bài 1 · Khóa trạm hai chiều",
    "center_mutex": "Bài 2 · Chống cắt mặt ngã tư CENTER",
    "proximity_yield": "Bài 3 · Đổi chỗ đối đầu song song",
    "full_rotation_2robot": "Bài 4 · Xoay vòng 2 robot (Nhập + Lấy)",
    "bent_swap_90": "Bài 5 · Đổi chỗ rẽ 90° qua CENTER",
    "center_block_reverse": "Bài 6 · Khóa CENTER chiều ngược",
}


def load_reports(reports_dir: Path, since: str = "", only_passed: bool = False) -> list[dict[str, Any]]:
    if not reports_dir.is_dir():
        return []
    out: list[dict[str, Any]] = []
    for path in sorted(reports_dir.glob("fleet_test_*.json")):
        if since:
            parts = path.stem.split("_")
            date_part = parts[2] if len(parts) > 2 else ""
            if date_part < since:
                continue
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except Exception:
            continue
        if not isinstance(data, dict) or not data.get("run_id"):
            continue
        if only_passed and not data.get("passed"):
            continue
        out.append(data)
    return out


def format_markdown(reports: list[dict[str, Any]]) -> str:
    if not reports:
        return "Không tìm thấy file report nào phù hợp."

    by_scenario: dict[str, list[dict[str, Any]]] = defaultdict(list)
    brake_latencies: list[float] = []
    brake_coasts: list[float] = []
    offline_events = 0

    for rep in reports:
        m = rep.get("metrics") or {}
        offline_events += int(m.get("agv_offline_events") or 0)
        for sample in m.get("brake_samples") or []:
            if isinstance(sample.get("latency_ms"), (int, float)):
                brake_latencies.append(float(sample["latency_ms"]))
            if isinstance(sample.get("coast_m"), (int, float)):
                brake_coasts.append(float(sample["coast_m"]))
        for res in rep.get("results") or []:
            sc = str(res.get("scenario") or "")
            if sc:
                by_scenario[sc].append({
                    "passed": bool(res.get("passed")),
                    "duration_sec": res.get("duration_sec"),
                    "min_dist": res.get("min_peer_distance_m")
                    if res.get("min_peer_distance_m") is not None
                    else m.get("min_peer_distance_m"),
                    "yields": res.get("yield_events"),
                    "brakes": res.get("agv_brake_events"),
                })

    lines = [
        f"## Tổng hợp thực nghiệm điều phối 2 robot ({len(reports)} lượt chạy)",
        "",
        "| Kịch bản | Số lượt | Đạt | Tỷ lệ (%) | Min dist nhỏ nhất (m) | Min dist TB (m) | Thời gian TB (s) |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    order = [
        "station_lock",
        "center_mutex",
        "proximity_yield",
        "bent_swap_90",
        "center_block_reverse",
        "full_rotation_2robot",
    ]
    seen = set()
    for sc in order + [k for k in sorted(by_scenario) if k not in order]:
        rows = by_scenario.get(sc)
        if not rows or sc in seen:
            continue
        seen.add(sc)
        total = len(rows)
        passed = sum(1 for r in rows if r["passed"])
        pct = 100.0 * passed / total
        dists = [float(r["min_dist"]) for r in rows if isinstance(r["min_dist"], (int, float))]
        durs = [float(r["duration_sec"]) for r in rows if isinstance(r["duration_sec"], (int, float))]
        min_d_str = f"{min(dists):.3f}" if dists else "—"
        avg_d_str = f"{mean(dists):.3f}" if dists else "—"
        avg_t_str = f"{mean(durs):.1f}" if durs else "—"
        label = SCENARIO_LABELS.get(sc, sc)
        lines.append(f"| {label} | {total} | {passed} | {pct:.1f}% | {min_d_str} | {avg_d_str} | {avg_t_str} |")

    lines.append("")
    if brake_latencies:
        lines.append(
            f"- **Đo động học phanh `LINE-01` ({len(brake_latencies)} mẫu):** "
            f"độ trễ dừng TB `{mean(brake_latencies):.0f} ms` (max `{max(brake_latencies):.0f} ms`), "
            f"quãng trượt TB `{mean(brake_coasts):.3f} m` (max `{max(brake_coasts):.3f} m`)."
        )
    else:
        lines.append("- **Đo động học phanh `LINE-01`:** chưa có mẫu `brake_samples` (chạy lại test sau khi khởi động lại backend để tự động ghi nhận).")
    lines.append(f"- **Sự kiện mất vạch `LINE-01` (`DEAD_RECKONING`):** `{offline_events}` lần.")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Tổng hợp báo cáo thực nghiệm đội 2 robot thành bảng Markdown.")
    parser.add_argument("--dir", type=Path, default=DEFAULT_REPORTS_DIR, help="Thư mục chứa fleet_test_*.json")
    parser.add_argument("--since", type=str, default="", help="Chỉ lấy từ ngày YYYYMMDD trở đi")
    parser.add_argument("--only-passed", action="store_true", help="Chỉ tổng hợp các lượt chạy ĐẠT")
    args = parser.parse_args()
    reports = load_reports(args.dir, since=args.since, only_passed=args.only_passed)
    print(format_markdown(reports))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
