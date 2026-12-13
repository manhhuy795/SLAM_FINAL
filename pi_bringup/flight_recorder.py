#!/usr/bin/env python3
"""Lightweight 5 Hz black-box flight recorder for AMR SLAM + Nav2 diagnostics.

Records synchronized JSONL frames to inspect WHY the robot slowed, rotated, backed up, or failed:
- TF map->base_link pose (x, y, yaw_deg) & /odom actual velocity
- Nav2 velocity pipeline: /cmd_vel_nav -> /cmd_vel_smoothed -> /cmd_vel -> wheel (v_l, v_r)
- /plan waypoint count, goal target, and initial path heading error (deg)
- 4-sector min LiDAR range (front/left/right/rear) from /scan_fixed
- Local costmap value at robot base_link and front nose (+0.17 m)
- Localization A/B metrics: slip residual e_w (/localization/slip_status) & scan-to-map match ratio
  (/localization/health), both null when those optional nodes are not running
- /rosout events from controller_server, planner_server, bt_navigator, behavior_server, slam_toolbox
- amr_hardware /hardware/status (firmware wheel-ramp CFG handshake, spin-sync counters, ESP32
  reboots) as "hw_status" records whenever one of those values changes. The recorder starts
  15-30 s after amr_hardware, so the connect-time /rosout lines are gone by then.
- amr_hardware /hardware/motor_telemetry (firmware TEL, 5 Hz) as "mot" records: per-wheel firmware
  target, measured and raw speed, PWM and battery Vin. PWM 0 with a non-zero target = the wheel is
  coasting (firmware overspeed coast or host guard), which the cmd/odom ticks cannot show.
"""
from __future__ import annotations

from datetime import datetime

import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

try:
    from diagnostic_msgs.msg import DiagnosticArray
except ImportError:  # optional: without it only the hw_status records are missing
    DiagnosticArray = None
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

WHEEL_SEPARATION = 0.250
HW_STATUS_KEYS = (
    "firmware_ramp_mps2", "firmware_ramp_proportional", "firmware_ramp_cfg",
    "firmware_breakaway_assist", "firmware_breakaway_hold_pwm", "firmware_breakaway_cfg",
    "spin_sync_max_hold_sec", "spin_sync_holds_total", "spin_sync_timeouts_total",
    "boot_change_total", "coast_guard_lifts_total", "imu_online", "imu_recalibrations_total",
)
NOSE_OFFSET_X = 0.17
MOT_KEYS = (
    "left_target_mps", "right_target_mps", "left_measured_mps", "right_measured_mps",
    "left_raw_mps", "right_raw_mps", "left_pwm", "right_pwm", "vin", "firmware_fault",
)


def motor_record(payload: str, t: float):
    """Compact "mot" record from one /hardware/motor_telemetry JSON message (None if unusable)."""
    try:
        data = json.loads(payload)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    record = {"type": "mot", "t": t}
    for key in MOT_KEYS:
        value = data.get(key)
        record[key] = round(value, 4) if isinstance(value, float) else value
    return record


def quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class FlightRecorder(Node):
    def __init__(self, out_path: Path):
        super().__init__("flight_recorder")
        self.out_path = out_path
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self.out_path.open("a", encoding="utf-8", buffering=1)
        self._t0 = time.monotonic()
        # Header: wall clock at t0, so tick/event "t" (s since t0) lines up with the
        # benchmark CSV Wall_Time column.
        self._write_record({
            "type": "header",
            "wall_time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "t0_monotonic": round(self._t0, 3),
            "frames": {"map_pose": "map->base_link", "map_odom": "map->odom"},
        })

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_nav = (0.0, 0.0)
        self.cmd_smooth = (0.0, 0.0)
        self.cmd_out = (0.0, 0.0)
        self.odom_vel = (0.0, 0.0)
        self.odom_xy = (0.0, 0.0, 0.0)
        self.sectors = {"front": None, "left": None, "back": None, "right": None}
        self.plan_info = None
        self.local_costmap = None
        self.cm_state = ""
        self.slip_e_w = None
        self.match_ratio = None
        self.hw_status = None
        # Counted in the callbacks at the smoother's own 20 Hz: a false spin lasts 50-150 ms,
        # far below the 5 Hz tick. Drive = Nav2 commands v >= 0.1; false spin = the smoothed
        # command is (|v| < 0.02, |w| >= 0.15), which amr_hardware shapes as a pure spin.
        self.smooth_drive_n = 0
        self.smooth_false_spin_n = 0
        self._cmd_nav_t = None

        self.create_subscription(Twist, "/cmd_vel_nav", self._on_cmd_nav, 10)
        self.create_subscription(Twist, "/cmd_vel_smoothed", self._on_cmd_smooth, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_out, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan_fixed", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(NavPath, "/plan", self._on_plan, 10)
        self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_costmap, 5)
        self.create_subscription(Log, "/rosout", self._on_rosout, 50)
        self.create_subscription(String, "/localization/slip_status", self._on_slip, 10)
        self.create_subscription(String, "/localization/health", self._on_health, 10)
        self.create_subscription(String, "/hardware/motor_telemetry", self._on_motor_telemetry, 20)
        if DiagnosticArray is not None:
            self.create_subscription(DiagnosticArray, "/hardware/status", self._on_hw_status, 10)
        else:
            self.get_logger().warning("diagnostic_msgs missing: hw_status records disabled")

        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.2, self._tick, clock=wall_clock)
        self.get_logger().info(f"Recording 5 Hz flight telemetry -> {self.out_path}")

    def _on_cmd_nav(self, msg: Twist):
        self.cmd_nav = (round(float(msg.linear.x), 3), round(float(msg.angular.z), 3))
        self._cmd_nav_t = time.monotonic()

    def _on_cmd_smooth(self, msg: Twist):
        self.cmd_smooth = (round(float(msg.linear.x), 3), round(float(msg.angular.z), 3))
        # Count only against a fresh Nav2 command: < 20 ms old may still be racing the smoother
        # (10 Hz vs 20 Hz DDS delivery); > 0.30 s means the controller stopped / aborted or a
        # behavior_server action owns the base, so cmd_nav no longer says "drive".
        age = None if self._cmd_nav_t is None else time.monotonic() - self._cmd_nav_t
        if age is not None and 0.02 <= age <= 0.30 and self.cmd_nav[0] >= 0.1:
            self.smooth_drive_n += 1
            if abs(msg.linear.x) < 0.02 and abs(msg.angular.z) >= 0.15:
                self.smooth_false_spin_n += 1

    def _on_cmd_out(self, msg: Twist):
        self.cmd_out = (round(float(msg.linear.x), 3), round(float(msg.angular.z), 3))

    def _on_odom(self, msg: Twist | Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom_xy = (round(float(p.x), 3), round(float(p.y), 3), round(math.degrees(yaw), 1))
        self.odom_vel = (
            round(float(msg.twist.twist.linear.x), 3),
            round(float(msg.twist.twist.angular.z), 3),
        )

    def _on_hw_status(self, msg: DiagnosticArray):
        for status in msg.status:
            if status.name != "amr_hardware/base":
                continue
            values = {kv.key: kv.value for kv in status.values if kv.key in HW_STATUS_KEYS}
            if values and values != self.hw_status:
                self.hw_status = values
                self._write_record({"type": "hw_status", "t": round(time.monotonic() - self._t0, 2),
                                    **values})

    def _on_motor_telemetry(self, msg: String):
        record = motor_record(msg.data, round(time.monotonic() - self._t0, 2))
        if record is not None:
            self._write_record(record)

    def _on_slip(self, msg: String):
        try:
            self.slip_e_w = json.loads(msg.data).get("e_w")
        except (ValueError, AttributeError):
            pass

    def _on_health(self, msg: String):
        try:
            health = json.loads(msg.data)
        except ValueError:
            return
        self.match_ratio = health.get("match_ratio")
        if health.get("degraded") or health.get("action", "none") != "none":
            self._write_record({"type": "localization", "t": round(time.monotonic() - self._t0, 2), **health})

    def _on_scan(self, msg: LaserScan):
        arr = np.asarray(msg.ranges, dtype=np.float32)
        if arr.size != 360:
            return

        def min_sector(indices):
            vals = arr[indices]
            finite = vals[np.isfinite(vals) & (vals >= msg.range_min)]
            return round(float(np.min(finite)), 3) if finite.size > 0 else None

        front_idx = np.r_[330:360, 0:31]
        left_idx = np.arange(60, 121)
        back_idx = np.arange(150, 211)
        right_idx = np.arange(240, 301)
        self.sectors = {
            "front": min_sector(front_idx),
            "left": min_sector(left_idx),
            "back": min_sector(back_idx),
            "right": min_sector(right_idx),
        }

    def _on_plan(self, msg: NavPath):
        n = len(msg.poses)
        if n == 0:
            self.plan_info = None
            return
        goal_p = msg.poses[-1].pose.position
        look_idx = min(n - 1, 8)
        look_p = msg.poses[look_idx].pose.position
        start_p = msg.poses[0].pose.position
        path_yaw_deg = math.degrees(math.atan2(look_p.y - start_p.y, look_p.x - start_p.x))
        self.plan_info = {
            "poses": n,
            "goal": [round(float(goal_p.x), 3), round(float(goal_p.y), 3)],
            "look_xy": [round(float(look_p.x), 3), round(float(look_p.y), 3)],
            "path_yaw_deg": round(path_yaw_deg, 1),
        }
        self._write_record({
            "type": "plan",
            "t": round(time.monotonic() - self._t0, 2),
            **self.plan_info,
        })

    def _on_costmap(self, msg: OccupancyGrid):
        self.local_costmap = msg

    def _sample_local_cost(self, wx: float, wy: float):
        cm = self.local_costmap
        if cm is None:
            return None
        res = float(cm.info.resolution)
        if res <= 0.0:
            return None
        ox = float(cm.info.origin.position.x)
        oy = float(cm.info.origin.position.y)
        col = int(math.floor((wx - ox) / res))
        row = int(math.floor((wy - oy) / res))
        w = int(cm.info.width)
        h = int(cm.info.height)
        if 0 <= col < w and 0 <= row < h:
            return int(cm.data[row * w + col])
        return None

    def _on_rosout(self, msg: Log):
        if msg.name == "flight_recorder":
            return
        is_warn_or_err = int(msg.level) >= 30
        keywords = (
            "NavigateToPose", "Spin", "BackUp", "Collision", "progress",
            "Failed", "Goal", "abort", "cancel", "timeout", "ESTOP", "fault",
            "RAMP", "CFG", "ESP32 reset",
        )
        if is_warn_or_err or any(k.lower() in msg.msg.lower() for k in keywords):
            self._write_record({
                "type": "event",
                "t": round(time.monotonic() - self._t0, 2),
                "level": int(msg.level),
                "node": msg.name,
                "msg": msg.msg,
            })

    def _lookup_map_pose(self, child="base_link"):
        try:
            tf = self.tf_buffer.lookup_transform("map", child, Time())
            t = tf.transform.translation
            yaw = quat_to_yaw(tf.transform.rotation)
            return round(float(t.x), 3), round(float(t.y), 3), round(math.degrees(yaw), 1)
        except TransformException:
            return None

    def _tick(self):
        map_pose = self._lookup_map_pose()
        ox, oy, oyaw_deg = self.odom_xy
        oyaw_rad = math.radians(oyaw_deg)
        base_cost = self._sample_local_cost(ox, oy)
        nose_cost = self._sample_local_cost(
            ox + NOSE_OFFSET_X * math.cos(oyaw_rad),
            oy + NOSE_OFFSET_X * math.sin(oyaw_rad),
        )

        heading_err_deg = None
        if map_pose is not None and self.plan_info is not None:
            lx, ly = self.plan_info["look_xy"]
            desired_deg = math.degrees(math.atan2(ly - map_pose[1], lx - map_pose[0]))
            heading_err_deg = round(wrap_deg(desired_deg - map_pose[2]), 1)

        v, w = self.cmd_out
        wl = round(v - 0.5 * WHEEL_SEPARATION * w, 3)
        wr = round(v + 0.5 * WHEEL_SEPARATION * w, 3)

        self._write_record({
            "type": "tick",
            "t": round(time.monotonic() - self._t0, 2),
            "map_pose": map_pose,
            "map_odom": self._lookup_map_pose("odom"),
            "odom_pose": list(self.odom_xy),
            "odom_vel": list(self.odom_vel),
            "cmd_nav": list(self.cmd_nav),
            "cmd_smooth": list(self.cmd_smooth),
            "cmd_out": list(self.cmd_out),
            "smooth_counts": [self.smooth_drive_n, self.smooth_false_spin_n],
            "wheels": [wl, wr],
            "heading_err_deg": heading_err_deg,
            "cost_base_nose": [base_cost, nose_cost],
            "lidar_m": self.sectors,
            "slip_e_w": self.slip_e_w,
            "match_ratio": self.match_ratio,
        })

    def _write_record(self, obj: dict):
        try:
            self._fp.write(json.dumps(obj, ensure_ascii=False) + "\n")
        except Exception:
            pass

    def close(self):
        try:
            self._fp.flush()
            self._fp.close()
        except Exception:
            pass


def main():
    default_file = Path.home() / "SLAM_KLTN_FINAL" / "logs" / f"flight_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else default_file
    rclpy.init()
    node = FlightRecorder(out_path)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
