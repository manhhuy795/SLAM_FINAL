#!/usr/bin/env python3
"""Lightweight localization health monitor + bounded auto-relocalization for slam_toolbox.

1 Hz: scan-to-map match ratio = share of finite /scan_fixed endpoints (projected with TF
map->laser) landing within `match_tol_m` of an occupied /map cell. Degradation is flagged when
the ratio stays below `min_match_ratio` for `low_ticks_needed` ticks, or when map->odom jumps
more than `jump_xy_m` / `jump_yaw_rad` in one tick. Publishes /localization/health (JSON String).

Recovery (only with allow_relocalize=true, i.e. SLAM_MODE=localization): when degraded AND the
robot is stationary (cmd_vel == 0 and odom twist ~0 for `still_s`), run a bounded local grid
search (+-search_xy_m, +-search_yaw_rad) around the current pose; if it finds a clearly better
pose, publish it on /initialpose (slam_toolbox localization resets its matcher there). A cooldown
plus max_attempts keep it from oscillating.

Pure math (no ROS imports) sits at module level for Windows unit tests.
"""
from __future__ import annotations

import json
import math

import numpy as np


# ---------- pure SE2 / grid helpers ----------
def se2_compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return (ax + c * bx - s * by, ay + s * bx + c * by, math.atan2(math.sin(at + bt), math.cos(at + bt)))


def se2_inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, -t)


def occupied_mask(data, width, height, tol_cells=1, occ_thresh=65):
    """Occupied cells dilated by tol_cells (square), as a (height, width) bool array."""
    occ = np.asarray(data, dtype=np.int16).reshape(height, width) >= occ_thresh
    if tol_cells <= 0:
        return occ
    pad = np.pad(occ, tol_cells)
    out = np.zeros_like(occ)
    for dy in range(-tol_cells, tol_cells + 1):
        for dx in range(-tol_cells, tol_cells + 1):
            out |= pad[tol_cells + dy:tol_cells + dy + height, tol_cells + dx:tol_cells + dx + width]
    return out


def scan_points(ranges, angle_min, angle_inc, range_min, range_max):
    """Finite scan endpoints in the laser frame as (N, 2)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(r.size)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def _ratios(mask, res, ox, oy, pts, xs, ys, yaw):
    """Match ratio for every (x, y) candidate at one yaw. xs, ys: (K,) -> (K,)."""
    c, s = math.cos(yaw), math.sin(yaw)
    px = c * pts[:, 0] - s * pts[:, 1]
    py = s * pts[:, 0] + c * pts[:, 1]
    col = np.floor((xs[:, None] + px[None, :] - ox) / res).astype(np.int64)
    row = np.floor((ys[:, None] + py[None, :] - oy) / res).astype(np.int64)
    h, w = mask.shape
    inside = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    hit = np.zeros(col.shape, dtype=bool)
    hit[inside] = mask[row[inside], col[inside]]
    return hit.mean(axis=1)


def match_ratio(mask, res, ox, oy, pose, pts, min_points=30):
    """Share of endpoints near occupied cells for laser pose (x, y, yaw) in map; None if too few."""
    if len(pts) < min_points:
        return None
    return float(_ratios(mask, res, ox, oy, pts, np.array([pose[0]]), np.array([pose[1]]), pose[2])[0])


def local_search(mask, res, ox, oy, pose, pts, xy=0.35, xy_step=0.05, yaw=0.70, yaw_step=0.05):
    """Bounded two-stage (coarse-to-fine) grid search around pose; returns (best_pose, best_ratio).

    Default window (+-0.35 m, +-0.70 rad ~= +-40 deg) is wide enough to recover a 30-40 deg
    spin yaw loss while staying fast via coarse-to-fine refinement.
    """
    def _grid(center, r_xy, s_xy, r_yaw, s_yaw):
        offs = np.arange(-r_xy, r_xy + 1e-9, s_xy) if r_xy > 0 else np.array([0.0])
        gx, gy = np.meshgrid(center[0] + offs, center[1] + offs)
        xs, ys = gx.ravel(), gy.ravel()
        yaws = np.arange(-r_yaw, r_yaw + 1e-9, s_yaw) if r_yaw > 0 else np.array([0.0])
        best, best_r = tuple(center), -1.0
        for dyaw in yaws:
            r = _ratios(mask, res, ox, oy, pts, xs, ys, center[2] + dyaw)
            i = int(np.argmax(r))
            if r[i] > best_r + 1e-9 or (abs(r[i] - best_r) <= 1e-9 and abs(dyaw) < 1e-9):
                best, best_r = (float(xs[i]), float(ys[i]), float(center[2] + dyaw)), float(r[i])
        return best, best_r

    # Use coarse-to-fine when the search volume is large so runtime stays low on Raspberry Pi.
    if xy > 0.25 or yaw > 0.35:
        c_xy_step = max(float(xy_step), 0.07)
        c_yaw_step = max(float(yaw_step), 0.07)
        coarse, _ = _grid(pose, xy, c_xy_step, yaw, c_yaw_step)
        fine_xy = min(xy, c_xy_step)
        fine_yaw = min(yaw, c_yaw_step)
        return _grid(coarse, fine_xy, xy_step, fine_yaw, yaw_step)
    return _grid(pose, xy, xy_step, yaw, yaw_step)


def main():
    import time

    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    def tf_to_se2(tf):
        t, q = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    class RelocalizationMonitor(Node):
        def __init__(self):
            super().__init__("relocalization_monitor")
            p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
            self.allow_relocalize = bool(p("allow_relocalize", False))
            self.match_tol_m = float(p("match_tol_m", 0.06))
            self.min_match_ratio = float(p("min_match_ratio", 0.45))
            self.low_ticks_needed = int(p("low_ticks_needed", 3))
            self.jump_xy_m = float(p("jump_xy_m", 0.25))
            self.jump_yaw_rad = float(p("jump_yaw_rad", 0.35))
            self.still_s = float(p("still_s", 1.5))
            self.cooldown_s = float(p("cooldown_s", 30.0))
            self.max_attempts = int(p("max_attempts", 5))
            self.reloc_min_ratio = float(p("reloc_min_ratio", 0.60))
            self.reloc_min_gain = float(p("reloc_min_gain", 0.15))
            self.search_xy_m = float(p("search_xy_m", 0.35))
            self.search_yaw_rad = float(p("search_yaw_rad", 0.70))

            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.map = None  # (mask, res, ox, oy)
            self.scan = None
            self.last_motion = time.monotonic()
            self.prev_map_odom = None
            self.low_ticks = 0
            self.attempts = 0
            self.last_reloc = -1e9

            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
            self.create_subscription(LaserScan, "/scan_fixed", self._on_scan, qos_profile_sensor_data)
            self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
            self.create_subscription(Odometry, "/odom", self._on_odom, 10)
            self.health_pub = self.create_publisher(String, "/localization/health", 10)
            self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
            self.create_timer(1.0, self._tick)

        def _on_map(self, msg):
            res = float(msg.info.resolution)
            if res <= 0.0:
                return
            tol = max(1, int(round(self.match_tol_m / res)))
            mask = occupied_mask(msg.data, msg.info.width, msg.info.height, tol)
            self.map = (mask, res, msg.info.origin.position.x, msg.info.origin.position.y)

        def _on_scan(self, msg):
            self.scan = msg

        def _on_cmd(self, msg):
            if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
                self.last_motion = time.monotonic()

        def _on_odom(self, msg):
            if abs(msg.twist.twist.linear.x) > 0.01 or abs(msg.twist.twist.angular.z) > 0.02:
                self.last_motion = time.monotonic()

        def _lookup(self, target, source):
            try:
                return tf_to_se2(self.tf_buffer.lookup_transform(target, source, Time()))
            except TransformException:
                return None

        def _tick(self):
            now = time.monotonic()
            health = {"match_ratio": None, "low_ticks": self.low_ticks, "degraded": False,
                      "tf_jump": False, "stationary": now - self.last_motion >= self.still_s,
                      "reloc_attempts": self.attempts, "action": "none"}
            map_odom = self._lookup("map", "odom")
            if map_odom is not None and self.prev_map_odom is not None:
                d = se2_compose(se2_inverse(self.prev_map_odom), map_odom)
                health["tf_jump"] = math.hypot(d[0], d[1]) > self.jump_xy_m or abs(d[2]) > self.jump_yaw_rad
            self.prev_map_odom = map_odom

            scan = self.scan
            laser = self._lookup("map", scan.header.frame_id) if scan is not None else None
            if self.map is None or laser is None:
                self._publish(health)
                return
            mask, res, ox, oy = self.map
            pts = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
            ratio = match_ratio(mask, res, ox, oy, laser, pts)
            health["match_ratio"] = None if ratio is None else round(ratio, 3)
            if ratio is not None:
                self.low_ticks = self.low_ticks + 1 if ratio < self.min_match_ratio else 0
            health["low_ticks"] = self.low_ticks
            health["degraded"] = self.low_ticks >= self.low_ticks_needed or health["tf_jump"]
            if health["degraded"]:
                self.get_logger().warn(f"Localization degraded: {health}")

            if (health["degraded"] and ratio is not None and self.allow_relocalize and health["stationary"]
                    and now - self.last_reloc >= self.cooldown_s and self.attempts < self.max_attempts):
                self.last_reloc = now
                self.attempts += 1
                best, best_r = local_search(
                    mask, res, ox, oy, laser, pts,
                    xy=self.search_xy_m, yaw=self.search_yaw_rad,
                )
                health["reloc_attempts"] = self.attempts
                health["reloc_best_ratio"] = round(best_r, 3)
                base = self._lookup("map", "base_link")
                if base is not None and best_r >= self.reloc_min_ratio and best_r - ratio >= self.reloc_min_gain:
                    # Map-frame correction that moves the laser to `best`, applied to base_link.
                    corr = se2_compose(best, se2_inverse(laser))
                    self._publish_initialpose(se2_compose(corr, base))
                    self.low_ticks = 0
                    health["action"] = "relocalized"
                    self.get_logger().warn(f"Auto-relocalized: ratio {ratio:.2f} -> {best_r:.2f}, corr={corr}")
                else:
                    health["action"] = "search_rejected"
            if not health["degraded"] and ratio is not None and ratio >= self.reloc_min_ratio:
                self.attempts = 0  # healthy again: re-arm the attempt budget
            self._publish(health)

        def _publish_initialpose(self, pose):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(pose[0]), float(pose[1])
            msg.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
            msg.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
            msg.pose.covariance[35] = 0.02
            self.pose_pub.publish(msg)

        def _publish(self, health):
            self.health_pub.publish(String(data=json.dumps(health)))

    rclpy.init()
    node = RelocalizationMonitor()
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
