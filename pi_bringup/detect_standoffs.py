#!/usr/bin/env python3
"""Detect angular sectors & distances of chassis standoffs around LDLiDAR LD14.

Usage on Raspberry Pi 5 (place robot in open area > 0.45 m from walls):
    python3 ~/SLAM_KLTN_FINAL/pi_bringup/detect_standoffs.py
    python3 ~/SLAM_KLTN_FINAL/pi_bringup/detect_standoffs.py --scans 40 --max-dist 0.30 --pad-deg 3
"""

import argparse
import math
from typing import List, Tuple

import numpy as np

TWO_PI = 2.0 * math.pi


def find_standoff_clusters(
    scan_ranges_list: List[np.ndarray],
    angle_min: float,
    angle_increment: float,
    max_dist_m: float = 0.30,
    min_dist_m: float = 0.03,
    min_hit_ratio: float = 0.45,
    pad_deg: int = 3,
    merge_gap_deg: int = 2,
) -> List[dict]:
    """Aggregate raw scans into 360 deg bins and extract persistent near-field standoff clusters."""
    n = 360
    angle_inc_out = TWO_PI / n
    total_scans = len(scan_ranges_list)
    if total_scans == 0:
        return []

    hit_counts = np.zeros(n, dtype=np.int32)
    dist_buckets: List[List[float]] = [[] for _ in range(n)]

    for raw in scan_ranges_list:
        arr = np.asarray(raw, dtype=np.float64)
        if arr.size == 0:
            continue
        mask = np.isfinite(arr) & (arr >= min_dist_m) & (arr <= max_dist_m)
        idx = np.flatnonzero(mask)
        if idx.size == 0:
            continue
        ang = np.mod(float(angle_min) + idx * float(angle_increment), TWO_PI)
        bins = np.floor(ang / angle_inc_out + 0.5).astype(np.int64) % n
        # Per-scan closest hit per degree bin
        seen = {}
        for b, r in zip(bins.tolist(), arr[idx].tolist()):
            if b not in seen or r < seen[b]:
                seen[b] = r
        for b, r in seen.items():
            hit_counts[b] += 1
            dist_buckets[b].append(r)

    min_hits = max(1, int(math.ceil(total_scans * min_hit_ratio)))
    active = hit_counts >= min_hits
    if not np.any(active):
        return []

    # Bridge small 1..merge_gap_deg gaps inside the same standoff
    if merge_gap_deg > 0:
        bridged = active.copy()
        for i in range(n):
            if active[i]:
                continue
            left_ok = any(active[(i - k) % n] for k in range(1, merge_gap_deg + 1))
            right_ok = any(active[(i + k) % n] for k in range(1, merge_gap_deg + 1))
            if left_ok and right_ok:
                bridged[i] = True
        active = bridged

    # Extract contiguous runs on the 0..359 circle
    runs: List[List[int]] = []
    visited = np.zeros(n, dtype=bool)
    for start in range(n):
        if not active[start] or visited[start]:
            continue
        # Walk backwards to true start if wrapping
        s = start
        while active[(s - 1) % n] and not visited[(s - 1) % n] and ((s - 1) % n) != start:
            s = (s - 1) % n
        run = []
        cur = s
        while active[cur] and not visited[cur]:
            visited[cur] = True
            run.append(cur)
            cur = (cur + 1) % n
        if run:
            runs.append(run)

    clusters = []
    for run in runs:
        dists = [d for b in run for d in dist_buckets[b]]
        if not dists:
            continue
        # Circular mean angle
        rads = np.deg2rad(run)
        center_deg = math.degrees(math.atan2(float(np.mean(np.sin(rads))), float(np.mean(np.cos(rads))))) % 360.0
        start_deg = run[0]
        end_deg = run[-1]
        pad_start = (start_deg - pad_deg) % 360
        pad_end = (end_deg + pad_deg) % 360
        max_rate = float(np.max(hit_counts[run])) / total_scans * 100.0
        clusters.append({
            "start_deg": int(start_deg),
            "end_deg": int(end_deg),
            "pad_start_deg": int(pad_start),
            "pad_end_deg": int(pad_end),
            "center_deg": round(center_deg, 1),
            "width_deg": len(run),
            "median_dist_m": round(float(np.median(dists)), 3),
            "min_dist_m": round(float(np.min(dists)), 3),
            "max_dist_m": round(float(np.max(dists)), 3),
            "hit_rate_pct": round(max_rate, 1),
        })

    clusters.sort(key=lambda c: c["center_deg"])
    return clusters


def format_exclude_sectors(clusters: List[dict]) -> str:
    return ",".join(f"{c['pad_start_deg']}:{c['pad_end_deg']}" for c in clusters)


def main():
    parser = argparse.ArgumentParser(description="Xác định góc & khoảng cách 4 trụ đồng quanh LiDAR LD14.")
    parser.add_argument("--topic", default="/scan", help="Topic LaserScan thô (mặc định: /scan)")
    parser.add_argument("--scans", type=int, default=35, help="Số vòng quét thu thập (mặc định: 35 ~ 5 giây)")
    parser.add_argument("--max-dist", type=float, default=0.30, help="Bán kính tìm trụ đồng (m, mặc định: 0.30)")
    parser.add_argument("--min-dist", type=float, default=0.03, help="Ngưỡng lọc tối thiểu (m, mặc định: 0.03)")
    parser.add_argument("--hit-ratio", type=float, default=0.45, help="Tỉ lệ xuất hiện tối thiểu (0..1, mặc định: 0.45)")
    parser.add_argument("--pad-deg", type=int, default=3, help="Mở rộng lề an toàn mỗi bên (độ, mặc định: 3)")
    args = parser.parse_args()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    collected: List[np.ndarray] = []
    meta = {"angle_min": 0.0, "angle_increment": TWO_PI / 360.0}

    class StandoffDetector(Node):
        def __init__(self):
            super().__init__("standoff_detector")
            self.sub = self.create_subscription(
                LaserScan, args.topic, self.cb, qos_profile_sensor_data
            )
            self.get_logger().info(
                f"Đang thu thập {args.scans} vòng quét từ {args.topic} "
                f"(bán kính <= {args.max_dist:.2f} m)... Đặt robot cách tường > 0.45 m!"
            )

        def cb(self, msg: LaserScan):
            if len(collected) >= args.scans:
                return
            meta["angle_min"] = float(msg.angle_min)
            meta["angle_increment"] = float(msg.angle_increment)
            collected.append(np.asarray(msg.ranges, dtype=np.float64))
            if len(collected) % 10 == 0 or len(collected) == args.scans:
                self.get_logger().info(f"Đã thu {len(collected)}/{args.scans} vòng quét...")

    rclpy.init()
    node = StandoffDetector()
    try:
        while rclpy.ok() and len(collected) < args.scans:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if not collected:
        print("KHÔNG nhận được dữ liệu từ /scan! Hãy kiểm tra LD14 đã chạy chưa.")
        return

    clusters = find_standoff_clusters(
        collected,
        angle_min=meta["angle_min"],
        angle_increment=meta["angle_increment"],
        max_dist_m=args.max_dist,
        min_dist_m=args.min_dist,
        min_hit_ratio=args.hit_ratio,
        pad_deg=args.pad_deg,
    )

    print("\n" + "=" * 78)
    print(f"KẾT QUẢ DÒ TRỤ ĐỒNG QUANH LIDAR ({len(collected)} vòng quét, r <= {args.max_dist:.2f} m)")
    print("=" * 78)
    if not clusters:
        print("Không phát hiện vật cản cố định nào trong bán kính <= {:.2f} m!".format(args.max_dist))
        print("-> Tốt! Trụ đồng đang nằm ngoài vùng quét hoặc nhỏ hơn ngưỡng.")
        return

    print(
        f"{'Trụ':<5} {'Góc tâm':>9} {'Góc thô (độ)':>15} {'Vùng cắt (+lề)':>16} "
        f"{'Rộng':>6} {'Khoảng cách':>13} {'Ổn định':>9}"
    )
    print("-" * 78)
    for i, c in enumerate(clusters, 1):
        raw_span = f"{c['start_deg']}°..{c['end_deg']}°"
        pad_span = f"{c['pad_start_deg']}°..{c['pad_end_deg']}°"
        print(
            f"#{i:<4} {c['center_deg']:>8.1f}° {raw_span:>15} {pad_span:>16} "
            f"{c['width_deg']:>5}° {c['median_dist_m']:>8.3f} m    {c['hit_rate_pct']:>7.1f}%"
        )

    sectors_str = format_exclude_sectors(clusters)
    max_r = max(c["max_dist_m"] for c in clusters)
    print("-" * 78)
    print(f"Tổng số cụm phát hiện : {len(clusters)} (kỳ vọng: 4 trụ đồng)")
    print(f"Khoảng cách xa nhất   : {max_r:.3f} m")
    print(f"Chuỗi tham số cắt góc : {sectors_str}")
    print("\nCách áp dụng ngay vào scan_fix.py:")
    print(f'  python3 pi_bringup/scan_fix.py --ros-args -p exclude_sectors:="{sectors_str}"')
    print("=" * 78)


if __name__ == "__main__":
    main()
