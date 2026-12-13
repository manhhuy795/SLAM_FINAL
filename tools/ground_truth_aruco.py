#!/usr/bin/env python3
"""Overhead-camera ground truth (ArUco) for the AMR-01 navigation benchmark.

A phone on a tripod films the arena from above while SUITE_ALL_X3 runs. Four reference markers
(ID 0..3) sit just outside the arena corners, raised to the SAME height as the robot marker
(ID 10, on the 3rd-tier mica plate), so one homography maps image -> that plane without parallax.

Pipeline
  1. detect markers in the video (sampled, default 10 Hz) -> cache (re-runs are fast)
  2. homography image -> arena plane from the median centres of markers 0..3
  3. robot marker -> base_link pose in the arena frame (marker offset (dx, dy) removed)
  4. clock sync: video time -> Pi wall clock. A rough start comes from the video metadata
     (or --video-start); the exact offset is searched so the robot is still right after every
     SUCCEEDED in arrivals.csv (Wall_Time + Settle_s) and moving just before it.
  5. per leg: GT pose = median over [settled, settled + 0.5 s]
  6. rigid SE(2) alignment arena -> map (least squares on GT vs Settled_X/Y, no scale), as in
     ATE evaluation; reports a mirrored-fit check (corner numbering must be clockwise from above)
Outputs (next to arrivals.csv, which is never modified):
  arrivals_gt.csv        all columns + GT_X/GT_Y filled (map frame), GT_Yaw, GT_Err_cm (to the
                         target, i.e. true arrival error), Loc_Err_cm (GT vs SLAM settled pose),
                         GT_Samples, GT_Marker_mm (apparent marker size: parallax check)
  ground_truth.json      config, sync offset, alignment, statistics
  gt_trajectory_tum.txt  whole GT trajectory in the map frame (TUM format, for evo)

Usage
  py -3.11 tools/ground_truth_aruco.py --video D:/gt/run1.mp4 \
      --run logs/benchmarks/nav_20261211_090000_SUITE_ALL_X3 --config docs/ground_truth/gt_config.yaml
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None

HCM_TZ = timezone(timedelta(hours=7))
ARUCO_DICT = cv2.aruco.DICT_4X4_50
CORNER_IDS = (0, 1, 2, 3)


# ---------------------------------------------------------------------------------------------
# configuration
# ---------------------------------------------------------------------------------------------

def corners_from_distances(d):
    """Corner marker centres (m) from tape distances (mm) between marker centres.

    Frame: marker 0 at the origin, marker 1 on +x, markers numbered CLOCKWISE seen from above,
    so 2 and 3 have y < 0 (right-handed frame, z up). Keys: "01", "12", "23", "30", "02", "13".
    Returns ({id: (x, y)}, closure_error_mm) where the error is |p2 - p3| - d23.
    """
    g = {k: float(v) / 1000.0 for k, v in d.items()}
    missing = [k for k in ("01", "12", "23", "30", "02", "13") if g.get(k, 0.0) <= 0.0]
    if missing:
        raise SystemExit(f"corner_distances_mm: fill in the measured distances {missing} (gt_config.yaml)")
    d01 = g["01"]

    def place(d0, d1):
        x = (d0 ** 2 - d1 ** 2 + d01 ** 2) / (2.0 * d01)
        return x, -math.sqrt(max(d0 ** 2 - x ** 2, 0.0))

    p2 = place(g["02"], g["12"])
    p3 = place(g["30"], g["13"])
    closure = (math.hypot(p2[0] - p3[0], p2[1] - p3[1]) - g["23"]) * 1000.0
    return {0: (0.0, 0.0), 1: (d01, 0.0), 2: p2, 3: p3}, closure


def load_config(path):
    text = Path(path).read_text(encoding="utf-8")
    cfg = yaml.safe_load(text) if yaml is not None else json.loads(text)
    cfg.setdefault("marker_size_mm", 100.0)
    cfg.setdefault("robot_marker_id", 10)
    cfg.setdefault("robot_marker_offset_mm", [0.0, 0.0])
    if cfg.get("corner_distances_mm"):
        corners, closure = corners_from_distances({str(k): v for k, v in cfg["corner_distances_mm"].items()})
        cfg["_corner_closure_mm"] = closure
    else:
        corners = {int(k): (float(v[0]) / 1000.0, float(v[1]) / 1000.0) for k, v in cfg["corners_mm"].items()}
    cfg["_corners_m"] = corners
    return cfg


# ---------------------------------------------------------------------------------------------
# geometry
# ---------------------------------------------------------------------------------------------

def make_detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT), params)


def detect(detector, gray, scale=1.0):
    """{id: 4x2 image corners in full-resolution pixels} (OpenCV order: TL, TR, BR, BL)."""
    corners, ids, _ = detector.detectMarkers(gray)
    out = {}
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            out[int(i)] = c.reshape(4, 2).astype(np.float64) / scale
    return out


def plane_homography(image_centres, arena_centres):
    ids = [i for i in CORNER_IDS if i in image_centres and i in arena_centres]
    if len(ids) < 4:
        raise ValueError(f"need the 4 corner markers 0..3, have {ids}")
    src = np.array([image_centres[i] for i in ids], dtype=np.float64)
    dst = np.array([arena_centres[i] for i in ids], dtype=np.float64)
    H, _ = cv2.findHomography(src, dst, 0)
    return H


def to_plane(H, pts):
    return cv2.perspectiveTransform(np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2), H).reshape(-1, 2)


def robot_pose(H, marker_corners, offset_m):
    """base_link (x, y, yaw) in the arena frame and the apparent marker side (m)."""
    p = to_plane(H, marker_corners)
    centre = p.mean(axis=0)
    xaxis = (p[1] - p[0]) + (p[2] - p[3])  # marker +x = printed left -> right = robot nose
    yaw = math.atan2(xaxis[1], xaxis[0])
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = offset_m
    base = centre - np.array([c * dx - s * dy, s * dx + c * dy])
    side = float(np.mean([np.linalg.norm(p[k] - p[(k + 1) % 4]) for k in range(4)]))
    return float(base[0]), float(base[1]), yaw, side


def fit_se2(src, dst, allow_reflection=False):
    """Least-squares rigid transform dst ~ R src + t (Umeyama, no scale). Returns (R, t, rms)."""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    ms, md = src.mean(0), dst.mean(0)
    U, _, Vt = np.linalg.svd((dst - md).T @ (src - ms))
    D = np.eye(2)
    if not allow_reflection and np.linalg.det(U @ Vt) < 0:
        D[1, 1] = -1.0
    R = U @ D @ Vt
    t = md - R @ ms
    rms = float(np.sqrt(np.mean(np.sum((src @ R.T + t - dst) ** 2, axis=1))))
    return R, t, rms


# ---------------------------------------------------------------------------------------------
# video -> detections -> track
# ---------------------------------------------------------------------------------------------

def video_creation_time(path):
    """Recording start from container metadata (ffprobe), or None."""
    try:
        out = subprocess.run(
            ["ffprobe", "-v", "quiet", "-print_format", "json", "-show_format", str(path)],
            capture_output=True, text=True, timeout=30, check=False,
        ).stdout
        tag = json.loads(out)["format"]["tags"]["creation_time"]
        return datetime.fromisoformat(tag.replace("Z", "+00:00"))
    except Exception:
        return None


def scan_video(path, sample_hz=10.0, max_width=1920, robot_id=10, progress=True):
    """Detections per sampled frame: [(t_video_s, {id: corners})]."""
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise SystemExit(f"cannot open video {path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    det = make_detector()
    frames, next_t, idx = [], 0.0, -1
    while cap.grab():
        idx += 1
        pos = cap.get(cv2.CAP_PROP_POS_MSEC)
        t = pos / 1000.0 if pos and pos > 0 else idx / fps
        if t + 1e-6 < next_t:
            continue
        next_t = t + 1.0 / sample_hz
        ok, frame = cap.retrieve()
        if not ok:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        scale = min(1.0, max_width / gray.shape[1])
        small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
        found = detect(det, small, scale)
        keep = {i: c.tolist() for i, c in found.items() if i in CORNER_IDS or i == robot_id}
        frames.append((t, keep))
        if progress and len(frames) % 500 == 0:
            print(f"  {idx}/{total} frames, t={t:.0f} s", file=sys.stderr)
    cap.release()
    return frames


def build_track(frames, cfg):
    arena = cfg["_corners_m"]
    rid = int(cfg["robot_marker_id"])
    obs = {i: [] for i in CORNER_IDS}
    for _t, found in frames:
        for i in CORNER_IDS:
            if i in found:
                obs[i].append(np.asarray(found[i]).mean(axis=0))
    missing = [i for i in CORNER_IDS if not obs[i]]
    if missing:
        raise SystemExit(f"corner markers never detected: {missing}")
    centres = {i: np.median(np.array(v), axis=0) for i, v in obs.items()}
    camera_motion_px = max(float(np.max(np.linalg.norm(np.array(v) - centres[i], axis=1))) for i, v in obs.items())
    H = plane_homography(centres, arena)
    offset = (cfg["robot_marker_offset_mm"][0] / 1000.0, cfg["robot_marker_offset_mm"][1] / 1000.0)
    track = []
    for t, found in frames:
        if rid in found:
            x, y, yaw, side = robot_pose(H, np.asarray(found[rid]), offset)
            track.append((t, x, y, yaw, side))
    info = {
        "corner_centres_px": {i: [round(float(v), 2) for v in c] for i, c in centres.items()},
        "camera_motion_max_px": round(camera_motion_px, 2),
        "frames": len(frames),
        "robot_detections": len(track),
    }
    return np.array(track, dtype=np.float64).reshape(-1, 5), H, info


def speed_profile(track, smooth_s=0.4):
    """|v| (m/s) at each track sample, central difference over ~smooth_s."""
    t, xy = track[:, 0], track[:, 1:3]
    v = np.zeros(len(t))
    j0 = j1 = 0
    for k in range(len(t)):
        while t[j0] < t[k] - smooth_s / 2:
            j0 += 1
        while j1 + 1 < len(t) and t[j1 + 1] <= t[k] + smooth_s / 2:
            j1 += 1
        if t[j1] > t[j0]:
            v[k] = np.linalg.norm(xy[j1] - xy[j0]) / (t[j1] - t[j0])
    return v


# ---------------------------------------------------------------------------------------------
# sync and per-leg ground truth
# ---------------------------------------------------------------------------------------------

def parse_wall(text):
    dt = datetime.fromisoformat(str(text).replace("Z", "+00:00"))
    return dt if dt.tzinfo else dt.replace(tzinfo=HCM_TZ)


def leg_events(rows):
    """[(row_index, succ_epoch_s, settled_epoch_s)] for legs with Wall_Time."""
    out = []
    for k, r in enumerate(rows):
        if not r.get("Wall_Time"):
            continue
        succ = parse_wall(r["Wall_Time"]).timestamp()
        settle = float(r.get("Settle_s") or 0.0)
        out.append((k, succ, succ + settle))
    return out


def window_means(t, csum, lo, hi):
    """Mean of the sampled values in [lo, hi] for arrays of windows (NaN when empty)."""
    i0 = np.searchsorted(t, lo, side="left")
    i1 = np.searchsorted(t, hi, side="right")
    n = i1 - i0
    return np.where(n > 0, (csum[i1] - csum[i0]) / np.maximum(n, 1), np.nan)


def estimate_offset(track, speed, events, video_start_epoch, search_s=180.0, step_s=0.1):
    """Offset (s) to add to video_start so the robot is still after each SUCCEEDED+settle and
    moving before SUCCEEDED. Returns (offset, score, legs_used)."""
    t = track[:, 0]
    csum = np.concatenate([[0.0], np.cumsum(speed)])
    succ = np.array([e[1] for e in events]) - video_start_epoch
    settled = np.array([e[2] for e in events]) - video_start_epoch
    need = min(len(events), max(5, len(events) // 2))
    best = (0.0, float("inf"), 0)
    for off in np.arange(-search_s, search_s + step_s / 2, step_s):
        still = window_means(t, csum, settled - off + 0.05, settled - off + 0.55)
        moving = window_means(t, csum, succ - off - 1.2, succ - off - 0.3)
        ok = ~np.isnan(still) & ~np.isnan(moving)
        if np.count_nonzero(ok) < need or need == 0:
            continue
        score = float(np.median(still[ok]) - np.median(moving[ok]))
        if score < best[1]:
            best = (float(off), score, int(np.count_nonzero(ok)))
    return best


def leg_ground_truth(track, events, video_start_epoch, offset, hold_s=0.5):
    t = track[:, 0]
    out = {}
    for k, _succ, settled in events:
        tv = settled - video_start_epoch - offset
        m = (t >= tv + 0.05) & (t <= tv + 0.05 + hold_s)
        if np.count_nonzero(m) < 2:
            continue
        sel = track[m]
        yaw = math.atan2(np.mean(np.sin(sel[:, 3])), np.mean(np.cos(sel[:, 3])))
        out[k] = {
            "x": float(np.median(sel[:, 1])), "y": float(np.median(sel[:, 2])), "yaw": yaw,
            "n": int(np.count_nonzero(m)), "side_m": float(np.median(sel[:, 4])),
        }
    return out


# ---------------------------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------------------------

def fnum(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def stats(values):
    v = sorted(x for x in values if x is not None)
    if not v:
        return None
    return {
        "n": len(v), "mean": round(float(np.mean(v)), 2), "rmse": round(float(np.sqrt(np.mean(np.square(v)))), 2),
        "median": round(float(np.median(v)), 2), "p95": round(float(np.percentile(v, 95)), 2),
        "max": round(v[-1], 2), "over_6cm": int(sum(x > 6.0 for x in v)),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--video", required=True)
    ap.add_argument("--run", required=True, help="benchmark folder with arrivals.csv")
    ap.add_argument("--config", required=True, help="gt_config.yaml")
    ap.add_argument("--video-start", help="ISO time recording started (default: video metadata)")
    ap.add_argument("--offset", type=float, help="fix the clock offset (s) instead of searching")
    ap.add_argument("--search-s", type=float, default=180.0)
    ap.add_argument("--sample-hz", type=float, default=10.0)
    ap.add_argument("--max-width", type=int, default=1920)
    ap.add_argument("--rescan", action="store_true", help="ignore the detection cache")
    args = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")

    cfg = load_config(args.config)
    run = Path(args.run)
    rows = list(csv.DictReader((run / "arrivals.csv").open(encoding="utf-8", newline="")))
    fieldnames = list(rows[0].keys()) if rows else []

    video = Path(args.video)
    cache = video.with_suffix(video.suffix + f".aruco{int(args.sample_hz)}hz.json")
    if cache.is_file() and not args.rescan:
        frames = [(t, f) for t, f in json.loads(cache.read_text(encoding="utf-8"))]
        print(f"[cache] {cache.name}: {len(frames)} frames", file=sys.stderr)
    else:
        print(f"[scan] {video.name} @ {args.sample_hz} Hz ...", file=sys.stderr)
        frames = scan_video(video, args.sample_hz, args.max_width, int(cfg["robot_marker_id"]))
        cache.write_text(json.dumps(frames), encoding="utf-8")

    track, H, info = build_track(frames, cfg)
    if len(track) < 10:
        raise SystemExit("robot marker (ID %s) detected in < 10 frames" % cfg["robot_marker_id"])
    speed = speed_profile(track)

    start = parse_wall(args.video_start) if args.video_start else video_creation_time(video)
    if start is None:
        raise SystemExit("no --video-start and no creation_time in the video metadata")
    start_epoch = start.timestamp()
    events = leg_events(rows)
    if args.offset is not None:
        offset, score, used = args.offset, None, len(events)
    else:
        offset, score, used = estimate_offset(track, speed, events, start_epoch, args.search_s)
        if not math.isfinite(score):
            raise SystemExit("clock sync failed: widen --search-s or pass --video-start/--offset")
    gt = leg_ground_truth(track, events, start_epoch, offset)

    # arena -> map alignment on legs with both GT and a settled SLAM pose
    pairs = [(k, (g["x"], g["y"]), (fnum(rows[k].get("Settled_X") or rows[k].get("Actual_X")),
                                     fnum(rows[k].get("Settled_Y") or rows[k].get("Actual_Y"))))
             for k, g in gt.items()]
    pairs = [(k, a, b) for k, a, b in pairs if b[0] is not None and b[1] is not None]
    if len(pairs) < 3:
        raise SystemExit("fewer than 3 legs with ground truth: check sync / marker visibility")
    R, tvec, rms = fit_se2([a for _k, a, _b in pairs], [b for _k, _a, b in pairs])
    _Rm, _tm, rms_mirror = fit_se2([a for _k, a, _b in pairs], [b for _k, _a, b in pairs], allow_reflection=True)
    theta = math.atan2(R[1, 0], R[0, 0])

    def to_map(x, y, yaw=None):
        p = R @ np.array([x, y]) + tvec
        return float(p[0]), float(p[1]), None if yaw is None else math.atan2(math.sin(yaw + theta), math.cos(yaw + theta))

    extra = ["GT_Yaw", "GT_Err_cm", "Loc_Err_cm", "GT_Samples", "GT_Marker_mm"]
    out_fields = fieldnames + [c for c in ("GT_X", "GT_Y") + tuple(extra) if c not in fieldnames]
    gt_err, loc_err, sides = [], [], []
    for k, r in enumerate(rows):
        g = gt.get(k)
        if g is None:
            continue
        mx, my, myaw = to_map(g["x"], g["y"], g["yaw"])
        r["GT_X"], r["GT_Y"], r["GT_Yaw"] = f"{mx:.3f}", f"{my:.3f}", f"{myaw:.3f}"
        tx, ty = fnum(r.get("Target_X")), fnum(r.get("Target_Y"))
        sx, sy = fnum(r.get("Settled_X") or r.get("Actual_X")), fnum(r.get("Settled_Y") or r.get("Actual_Y"))
        if tx is not None and ty is not None:
            e = math.hypot(mx - tx, my - ty) * 100.0
            r["GT_Err_cm"] = f"{e:.2f}"
            if r.get("State", "SUCCEEDED") == "SUCCEEDED":
                gt_err.append(e)
        if sx is not None and sy is not None:
            e = math.hypot(mx - sx, my - sy) * 100.0
            r["Loc_Err_cm"] = f"{e:.2f}"
            loc_err.append(e)
        r["GT_Samples"] = g["n"]
        r["GT_Marker_mm"] = f"{g['side_m'] * 1000.0:.1f}"
        sides.append(g["side_m"] * 1000.0)

    with (run / "arrivals_gt.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=out_fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    with (run / "gt_trajectory_tum.txt").open("w", encoding="utf-8", newline="\n") as f:
        for t, x, y, yaw, _side in track:
            mx, my, myaw = to_map(x, y, yaw)
            f.write(f"{start_epoch + offset + t:.3f} {mx:.4f} {my:.4f} 0 0 0 "
                    f"{math.sin(myaw / 2):.6f} {math.cos(myaw / 2):.6f}\n")

    marker_mm = float(cfg["marker_size_mm"])
    report = {
        "video": str(video), "run": run.name,
        "video_start": start.isoformat(), "clock_offset_s": round(offset, 2),
        "sync_score": None if score is None else round(score, 4), "sync_legs": used,
        "legs_with_gt": len(gt), "legs_total": len(rows),
        "alignment_arena_to_map": {"theta_deg": round(math.degrees(theta), 3),
                                   "tx_m": round(float(tvec[0]), 4), "ty_m": round(float(tvec[1]), 4),
                                   "rms_cm": round(rms * 100.0, 2),
                                   "rms_if_mirrored_cm": round(rms_mirror * 100.0, 2)},
        "gt_err_to_target_cm": stats(gt_err),
        "loc_err_gt_vs_slam_cm": stats(loc_err),
        "marker_apparent_mm": {"expected": marker_mm,
                               "median": round(float(np.median(sides)), 1) if sides else None},
        "camera": info,
        "corner_closure_mm": cfg.get("_corner_closure_mm"),
    }
    (run / "ground_truth.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

    print(json.dumps(report, ensure_ascii=False, indent=2))
    warn = []
    if rms_mirror < 0.5 * rms:
        warn.append("mirrored fit is much better: corner markers are probably numbered counter-clockwise")
    if sides and abs(np.median(sides) - marker_mm) > 0.03 * marker_mm:
        warn.append("robot marker looks %.0f mm instead of %.0f mm: corner markers are not at the robot "
                    "marker's height (parallax) or marker_size_mm is wrong" % (np.median(sides), marker_mm))
    if info["camera_motion_max_px"] > 3.0:
        warn.append(f"camera moved up to {info['camera_motion_max_px']} px during the video")
    if cfg.get("_corner_closure_mm") is not None and abs(cfg["_corner_closure_mm"]) > 10:
        warn.append(f"tape distances do not close ({cfg['_corner_closure_mm']:.1f} mm): re-measure")
    for line in warn:
        print("[WARN]", line, file=sys.stderr)
    print(f"[written] {run / 'arrivals_gt.csv'}, ground_truth.json, gt_trajectory_tum.txt", file=sys.stderr)


if __name__ == "__main__":
    main()
