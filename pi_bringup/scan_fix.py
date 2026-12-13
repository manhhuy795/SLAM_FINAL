#!/usr/bin/env python3
"""Normalize LDLiDAR LD14 variable-length scans into fixed 360-beam /scan_fixed."""
from __future__ import annotations

import math
import numpy as np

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
    mount_yaw_rad: float = 0.0,
    mount_x_m: float = 0.0,
    mount_y_m: float = 0.0,
):
    """Vectorized 360-beam binning + intensity gate + 1-2 beam phantom cluster filter.

    mount_*: where the LiDAR really sits relative to the pose declared in TF (start_robot.sh
    LIDAR_X/Y/YAW). Beams are re-projected to the declared pose, so /scan_fixed is correct in
    that frame. Do NOT change the TF instead: slam_toolbox applies a new laser offset to every
    scan of the saved posegraph and smears the map. exclude_sectors are output angles.
    """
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
            ang = float(angle_min) + valid_idx * float(angle_increment) + float(mount_yaw_rad)
            if mount_x_m or mount_y_m:
                px = r_valid * np.cos(ang) + float(mount_x_m)
                py = r_valid * np.sin(ang) + float(mount_y_m)
                r_valid, ang = np.hypot(px, py), np.arctan2(py, px)
            ang = np.mod(ang, TWO_PI)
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


def compute_corrected_stamp_ns(
    stamp_ns: int,
    scan_time: float,
    *,
    midpoint_fraction: float = 0.5,
    stamp_offset_sec: float = 0.0,
    max_scan_time_sec: float = 0.5,
    min_stamp_ns: int | None = None,
) -> int:
    """Shift an end-of-sweep LaserScan timestamp back to its sweep midpoint.

    ldlidar_ros2/src/demo.cpp stamps output.header.stamp with node->now() AFTER the full
    360-degree sweep completes (and after WallRate(10) sleep), placing the stamp ~0.09-0.10 s
    ahead of the true mean beam measurement time. During spins (1.0-1.5 rad/s), slam_toolbox
    and Nav2 costmaps look up odom->base_link at that late stamp, introducing 6-15 deg of
    yaw error opposite to omega.
    """
    st = float(scan_time) if scan_time is not None else 0.0
    if not math.isfinite(st) or st <= 0.0:
        st = 0.0
    else:
        st = min(st, max(0.0, float(max_scan_time_sec)))

    frac = float(midpoint_fraction) if math.isfinite(float(midpoint_fraction)) else 0.0
    frac = min(max(frac, 0.0), 1.0)
    extra = float(stamp_offset_sec) if math.isfinite(float(stamp_offset_sec)) else 0.0
    shift_ns = int(round((frac * st + extra) * 1e9))
    corrected = max(0, int(stamp_ns) - shift_ns)
    if min_stamp_ns is not None and corrected <= int(min_stamp_ns):
        corrected = int(min_stamp_ns) + 1
    return corrected


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanFix(Node):
        def __init__(self):
            super().__init__("scan_fix")
            # Ignore self-reflections / chassis standoffs within 0.16 m and 1-2 beam phantom clusters.
            self.declare_parameter("min_range_m", 0.16)
            self.declare_parameter("speckle_max_diff_m", 0.12)
            self.declare_parameter("min_intensity", 15.0)
            self.declare_parameter("exclude_sectors", "")
            # Compensate ldlidar_ros2 end-of-sweep stamping by shifting back to sweep midpoint.
            self.declare_parameter("stamp_midpoint_fraction", 0.5)
            self.declare_parameter("stamp_offset_sec", 0.0)
            # Measured LiDAR mounting error (tools/calibrate_lidar_mount.py); 0 = off.
            self.declare_parameter("mount_yaw_deg", 0.0)
            self.declare_parameter("mount_x_m", 0.0)
            self.declare_parameter("mount_y_m", 0.0)
            self.mount_yaw_deg = float(self.get_parameter("mount_yaw_deg").value)
            self.mount_x_m = float(self.get_parameter("mount_x_m").value)
            self.mount_y_m = float(self.get_parameter("mount_y_m").value)
            self.min_range_m = float(self.get_parameter("min_range_m").value)
            self.speckle_max_diff_m = float(self.get_parameter("speckle_max_diff_m").value)
            self.min_intensity = float(self.get_parameter("min_intensity").value)
            self.exclude_sectors_raw = str(self.get_parameter("exclude_sectors").value or "")
            self.exclude_sectors = parse_exclude_sectors(self.exclude_sectors_raw)
            self.stamp_midpoint_fraction = float(self.get_parameter("stamp_midpoint_fraction").value)
            self.stamp_offset_sec = float(self.get_parameter("stamp_offset_sec").value)
            self._last_stamp_ns = None
            # Keep RELIABLE depth=10 publisher so both slam_toolbox and Nav2 costmaps receive /scan_fixed.
            self.pub = self.create_publisher(LaserScan, "/scan_fixed", 10)
            self.sub = self.create_subscription(
                LaserScan, "/scan", self.cb, qos_profile_sensor_data
            )
            self.get_logger().info(
                f"scan_fix active: /scan -> /scan_fixed (360 beams, "
                f"min_range_m={self.min_range_m:.2f}, speckle_diff={self.speckle_max_diff_m:.2f}, "
                f"min_intensity={self.min_intensity:.0f}, "
                f"stamp_midpoint_fraction={self.stamp_midpoint_fraction:.2f}, "
                f"stamp_offset_sec={self.stamp_offset_sec:.3f}, "
                f"mount_fix=({self.mount_yaw_deg:+.1f} deg, {self.mount_x_m:+.3f}, {self.mount_y_m:+.3f} m), "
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
                mount_yaw_rad=math.radians(self.mount_yaw_deg),
                mount_x_m=self.mount_x_m,
                mount_y_m=self.mount_y_m,
            )
            out = LaserScan()
            out.header.frame_id = msg.header.frame_id
            raw_stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            corr_ns = compute_corrected_stamp_ns(
                raw_stamp_ns,
                msg.scan_time,
                midpoint_fraction=self.stamp_midpoint_fraction,
                stamp_offset_sec=self.stamp_offset_sec,
                min_stamp_ns=self._last_stamp_ns,
            )
            self._last_stamp_ns = corr_ns
            out.header.stamp.sec = corr_ns // 1_000_000_000
            out.header.stamp.nanosec = corr_ns % 1_000_000_000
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
