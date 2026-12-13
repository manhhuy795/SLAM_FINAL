#!/usr/bin/env python3
"""Measure the LiDAR mounting error (yaw, x, y) from the SLAM corrections of one flight log.

A LiDAR turned by d relative to its TF makes SLAM pull the robot sideways by d * distance on
every hop; one shifted by l makes it pull by (R(turn) - I) * l on every turn. A least-squares
fit over all map->odom corrections separates both. Offline: needs a benchmark log (about 100+
corrections, straight runs and turns), no robot.

    py -3.11 tools/calibrate_lidar_mount.py logs/flight_YYYYMMDD_HHMMSS.jsonl [--from-sec 700]

If the log was recorded with a correction already active, pass it with --yaw-deg/--x/--y: the
printed values are the new totals for LIDAR_FIX_YAW_DEG / LIDAR_FIX_X / LIDAR_FIX_Y.
"""
import argparse
import json
import math

import numpy as np

MAX_JUMP_M = 0.16  # larger corrections are relocalizations, not mounting error


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def read_ticks(path, from_sec=0.0):
    ticks = []
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            try:
                d = json.loads(line)
            except json.JSONDecodeError:
                continue  # last line of a log copied while recording
            if d.get("type") == "tick" and d.get("map_odom") and d.get("map_pose") and d["t"] >= from_sec:
                ticks.append((d["map_pose"], d["map_odom"]))
    return ticks


def hops(ticks):
    """(odometry move, turn, SLAM correction) between corrections, in the robot frame."""
    out, prev = [], None
    for (_, before), (pose, after) in zip(ticks, ticks[1:]):
        if abs(wrap_deg(after[2] - before[2])) < 0.05 and math.dist(after[:2], before[:2]) < 0.003:
            continue
        odom_xy = rot(-math.radians(after[2])) @ (np.array(pose[:2]) - after[:2])
        odom_yaw = wrap_deg(pose[2] - after[2])
        shift = np.array(pose[:2]) - (np.array(before[:2]) + rot(math.radians(before[2])) @ odom_xy)
        if prev is not None:
            yaw0 = math.radians(prev[1])
            move = rot(-yaw0) @ (odom_xy - prev[0])
            turn = math.radians(wrap_deg(odom_yaw - prev[1]))
            corr = rot(-(yaw0 + math.radians(before[2]))) @ shift
            if np.hypot(*corr) < MAX_JUMP_M and np.hypot(*move) < 1.0:
                out.append((move, turn, corr))
        prev = (odom_xy, odom_yaw)
    return out


def fit(data):
    """Return (yaw_rad, xy_m, yaw_std_rad, rms_before_m, rms_after_m)."""
    rows, rhs = [], []
    for move, turn, corr in data:
        rows += [[move[1], math.cos(turn) - 1.0, -math.sin(turn)],
                 [-move[0], math.sin(turn), math.cos(turn) - 1.0]]
        rhs += list(corr)
    rows, rhs = np.array(rows), np.array(rhs)
    sol = np.linalg.lstsq(rows, rhs, rcond=None)[0]
    res = rhs - rows @ sol
    cov = res @ res / (len(rhs) - 3) * np.linalg.inv(rows.T @ rows)
    rms = lambda v: float(np.sqrt(np.mean(v * v)))  # noqa: E731
    return float(sol[0]), rot(sol[0]) @ sol[1:], float(math.sqrt(cov[0, 0])), rms(rhs), rms(res)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--from-sec", type=float, default=0.0, help="ignore the log before this time")
    ap.add_argument("--yaw-deg", type=float, default=0.0, help="LIDAR_FIX_YAW_DEG active in the log")
    ap.add_argument("--x", type=float, default=0.0, help="LIDAR_FIX_X active in the log")
    ap.add_argument("--y", type=float, default=0.0, help="LIDAR_FIX_Y active in the log")
    args = ap.parse_args()
    data = hops(read_ticks(args.log, args.from_sec))
    if len(data) < 60:
        raise SystemExit(f"Only {len(data)} SLAM corrections: use a longer benchmark log (60+).")
    yaw, xy, yaw_std, before, after = fit(data)
    total_xy = rot(yaw) @ np.array([args.x, args.y]) + xy
    halves = [math.degrees(fit(h)[0]) for h in (data[: len(data) // 2], data[len(data) // 2:])]
    print(f"{len(data)} corrections, rms {100 * before:.1f} cm -> {100 * after:.1f} cm once corrected")
    print(f"Remaining error: yaw {math.degrees(yaw):+.1f} +/- {math.degrees(yaw_std):.1f} deg, "
          f"x {100 * xy[0]:+.1f} cm, y {100 * xy[1]:+.1f} cm")
    if abs(halves[0] - halves[1]) > 2.5:
        print(f"WARNING: yaw differs between log halves ({halves[0]:+.1f} / {halves[1]:+.1f} deg): "
              "the LiDAR may be loose.")
    print(f"LIDAR_FIX_YAW_DEG={args.yaw_deg + math.degrees(yaw):.1f}")
    print(f"LIDAR_FIX_X={total_xy[0]:.3f}")
    print(f"LIDAR_FIX_Y={total_xy[1]:.3f}")


if __name__ == "__main__":
    main()
