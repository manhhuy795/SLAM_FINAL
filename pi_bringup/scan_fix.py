#!/usr/bin/env python3
"""Normalize LDLiDAR LD14 variable-length scans into fixed 360-beam /scan_fixed."""
import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TWO_PI = 2.0 * math.pi


def parse_exclude_sectors(spec: str):
    """Parse 'start:end,start:end' degree ranges (0..359, wrap-around supported)."""
    sectors = []
    if not spec:
        return sectors
    for part in str(spec).split(","):
        part = part.strip()
        if not part or ":" not in part:
            continue
        a_str, b_str = part.split(":", 1)
        try:
            a = int(round(float(a_str.strip()))) % 360
            b = int(round(float(b_str.strip()))) % 360
            sectors.append((a, b))
        except ValueError:
            continue
    return sectors


def normalize_scan_arrays(
    raw_ranges,
    raw_intensities,
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_range_m: float = 0.16,
    speckle_max_diff_m: float = 0.12,
    min_intensity: float = 15.0,
    n: int = 360,
    exclude_sectors=None,
):
    """Vectorized 360-beam binning + intensity gate + 1-2 beam phantom cluster filter."""
    eff_range_min = max(float(range_min), float(min_range_m))
    angle_inc_out = TWO_PI / n

    ranges = np.full(n, np.inf, dtype=np.float64)
    intens = np.zeros(n, dtype=np.float64)

    raw = np.asarray(raw_ranges, dtype=np.float64)
    raw_int = np.asarray(raw_intensities, dtype=np.float64)
    if raw.size > 0:
        valid_mask = np.isfinite(raw) & (raw >= eff_range_min) & (raw <= float(range_max))
        if min_intensity > 0.0 and raw_int.size >= raw.size and np.any(raw_int > 0.0):
            valid_mask &= raw_int[: raw.size] >= float(min_intensity)
        valid_idx = np.flatnonzero(valid_mask)
        if valid_idx.size > 0:
            r_valid = raw[valid_idx]
            ang = np.mod(float(angle_min) + valid_idx * float(angle_increment), TWO_PI)
            bins = np.floor(ang / angle_inc_out + 0.5).astype(np.int64) % n

            # Sort descending by (range, index) so smallest range (and earliest index on tie)
            # is written last and wins the bin, matching `if r < ranges[idx]:`.
            order = np.lexsort((-valid_idx, -r_valid))
            bins_ord = bins[order]
            ranges[bins_ord] = r_valid[order]

            if raw_int.size > 0:
                idx_ord = valid_idx[order]
                if raw_int.size >= raw.size:
                    intens[bins_ord] = raw_int[idx_ord]
                else:
                    in_bounds = idx_ord < raw_int.size
                    if np.any(in_bounds):
                        intens[bins_ord[in_bounds]] = raw_int[idx_ord[in_bounds]]

    # Drop isolated 1-beam and 2-beam phantom clusters (grazing-edge veiling / cable hits).
    # Any real surface >= 3 beams wide has at least 2 agreeing neighbors in {i-2, i-1, i+1, i+2},
    # including its two boundary endpoints.
    finite = np.isfinite(ranges)
    if np.any(finite):
        tol = float(speckle_max_diff_m)
        neighbor_count = np.zeros(n, dtype=np.int32)
        with np.errstate(invalid="ignore"):
            for shift in (-2, -1, 1, 2):
                shifted = np.roll(ranges, shift)
                ok = np.isfinite(shifted) & (np.abs(shifted - ranges) <= tol)
                neighbor_count += ok.astype(np.int32)
        drop = finite & (neighbor_count < 2)
        if np.any(drop):
            ranges[drop] = np.inf
            intens[drop] = 0.0

    # Mask fixed chassis standoff angular sectors (e.g. 4 brass pillars around LiDAR).
    if exclude_sectors:
        deg_bins = (np.arange(n, dtype=np.float64) * (360.0 / n)) % 360.0
        sector_mask = np.zeros(n, dtype=bool)
        for start_deg, end_deg in exclude_sectors:
            s = float(start_deg % 360)
            e = float(end_deg % 360)
            if s <= e:
                sector_mask |= (deg_bins >= s) & (deg_bins <= e)
            else:
                sector_mask |= (deg_bins >= s) | (deg_bins <= e)
        if np.any(sector_mask):
            ranges[sector_mask] = np.inf
            intens[sector_mask] = 0.0

    return eff_range_min, angle_inc_out, ranges.tolist(), intens.tolist()


class ScanFix(Node):
    def __init__(self):
        super().__init__("scan_fix")
        # Ignore self-reflections / chassis standoffs within 0.16 m and 1-2 beam phantom clusters.
        self.declare_parameter("min_range_m", 0.16)
        self.declare_parameter("speckle_max_diff_m", 0.12)
        self.declare_parameter("min_intensity", 15.0)
        self.declare_parameter("exclude_sectors", "")
        self.min_range_m = float(self.get_parameter("min_range_m").value)
        self.speckle_max_diff_m = float(self.get_parameter("speckle_max_diff_m").value)
        self.min_intensity = float(self.get_parameter("min_intensity").value)
        self.exclude_sectors_raw = str(self.get_parameter("exclude_sectors").value or "")
        self.exclude_sectors = parse_exclude_sectors(self.exclude_sectors_raw)
        # Keep RELIABLE depth=10 publisher so both slam_toolbox and Nav2 costmaps receive /scan_fixed.
        self.pub = self.create_publisher(LaserScan, "/scan_fixed", 10)
        self.sub = self.create_subscription(
            LaserScan, "/scan", self.cb, qos_profile_sensor_data
        )
        self.get_logger().info(
            f"scan_fix active: /scan -> /scan_fixed (360 beams, "
            f"min_range_m={self.min_range_m:.2f}, speckle_diff={self.speckle_max_diff_m:.2f}, "
            f"min_intensity={self.min_intensity:.0f}, "
            f"exclude_sectors={self.exclude_sectors_raw or 'none'})"
        )

    def cb(self, msg: LaserScan):
        n = 360
        eff_range_min, angle_inc_out, filtered, intens = normalize_scan_arrays(
            msg.ranges,
            msg.intensities,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            min_range_m=self.min_range_m,
            speckle_max_diff_m=self.speckle_max_diff_m,
            min_intensity=self.min_intensity,
            n=n,
            exclude_sectors=self.exclude_sectors,
        )
        out = LaserScan()
        out.header = msg.header
        out.angle_min = 0.0
        out.angle_increment = angle_inc_out
        out.angle_max = angle_inc_out * (n - 1)
        out.time_increment = msg.scan_time / n if msg.scan_time > 0 else 0.0
        out.scan_time = msg.scan_time
        out.range_min = eff_range_min
        out.range_max = msg.range_max
        out.ranges = filtered
        out.intensities = intens
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanFix()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
