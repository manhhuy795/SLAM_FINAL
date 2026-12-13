"""Phase 1 slip-aware EKF + relocalization tests. Pure Python/numpy, no ROS needed:
    py -3.11 -m pytest -q pi_bringup/test
"""
import glob
import math
import os
import sys

import numpy as np
import pytest
import yaml

BRINGUP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, BRINGUP)

from relocalization_monitor import (  # noqa: E402
    local_search, match_ratio, occupied_mask, scan_points, se2_compose, se2_inverse,
)
from scan_fix import compute_corrected_stamp_ns  # noqa: E402
from slip_aware_odom import SlipEstimator  # noqa: E402


# (a) covariance inflation
def test_no_slip_keeps_baseline_covariance():
    est = SlipEstimator()
    for i in range(20):
        est.on_imu(0.50, i * 0.05)
        vx, wz, st = est.update(0.52, i * 0.05, 0.005, 0.05)
    assert (vx, wz) == (0.005, 0.05)
    assert st["slip_active"] is False and st["cov_scale"] == 1.0


def test_high_slip_inflates_covariance():
    est = SlipEstimator(slip_threshold=0.18)
    for i in range(20):  # wheels spin 1.0 rad/s, gyro sees 0.2 -> e_w ~ 0.8
        est.on_imu(0.2, i * 0.05)
        vx, wz, st = est.update(1.0, i * 0.05, 0.005, 0.05)
    assert st["slip_active"] is True
    assert st["cov_scale"] > 10.0
    assert vx == pytest.approx(0.005 * st["cov_scale"], rel=1e-2)
    assert wz == pytest.approx(0.05 * st["cov_scale"], rel=1e-2)
    assert st["e_w"] == pytest.approx(0.8, abs=0.01)


def test_inflation_disabled_for_standard_ekf_baseline():
    est = SlipEstimator(enable_inflation=False)
    for i in range(20):
        est.on_imu(0.2, i * 0.05)
        vx, wz, st = est.update(1.0, i * 0.05, 0.005, 0.05)
    assert st["slip_active"] is True and (vx, wz) == (0.005, 0.05)


def test_zero_input_covariance_gets_floor():
    est = SlipEstimator()
    est.on_imu(0.0, 0.0)
    vx, wz, _ = est.update(0.0, 0.0, 0.0, 0.0)
    assert vx > 0.0 and wz > 0.0


# (b) IMU stale fallback
def test_imu_stale_falls_back_to_baseline():
    est = SlipEstimator(imu_timeout=0.3)
    vx, wz, st = est.update(1.0, 0.0, 0.005, 0.05)  # no IMU yet
    assert st["imu_stale"] is True and st["e_w"] is None and (vx, wz) == (0.005, 0.05)
    for i in range(20):
        est.on_imu(0.0, i * 0.05)
        est.update(1.0, i * 0.05)
    vx, wz, st = est.update(1.0, 0.95 + 0.5)  # IMU silent for 0.5 s during heavy "slip"
    assert st["imu_stale"] is True and st["slip_active"] is False and st["cov_scale"] == 1.0


# (c) scan-to-map match ratio
RES, OX, OY, W, H = 0.03, -1.5, -1.5, 100, 100


def _square_room():
    """3 m x 3 m map with walls at x,y = +-1.2 m."""
    data = np.zeros((H, W), dtype=np.int16)
    for v in (-1.2, 1.2):
        k = int((v - OX) / RES)
        data[k, :] = 100
        data[:, k] = 100
    return data.ravel().tolist()


def _ideal_scan(pose):
    """Ray-cast 360 beams from pose against the square room walls."""
    x, y, t = pose
    ranges = []
    for i in range(360):
        a = t + math.radians(i)
        c, s = math.cos(a), math.sin(a)
        ds = [d for d in (
            (1.2 - x) / c if c > 1e-9 else math.inf, (-1.2 - x) / c if c < -1e-9 else math.inf,
            (1.2 - y) / s if s > 1e-9 else math.inf, (-1.2 - y) / s if s < -1e-9 else math.inf,
        ) if d > 0]
        ranges.append(min(ds))
    return scan_points(ranges, 0.0, math.radians(1.0), 0.16, 5.0)


def test_match_ratio_aligned_vs_shifted():
    mask = occupied_mask(_square_room(), W, H, tol_cells=2)
    true_pose = (0.1, -0.2, 0.3)
    pts = _ideal_scan(true_pose)
    aligned = match_ratio(mask, RES, OX, OY, true_pose, pts)
    shifted = match_ratio(mask, RES, OX, OY, (0.35, 0.05, 0.3), pts)
    rotated = match_ratio(mask, RES, OX, OY, (0.1, -0.2, 0.6), pts)
    assert aligned > 0.95
    assert shifted < 0.45 and rotated < 0.45


def test_match_ratio_too_few_points():
    mask = occupied_mask(_square_room(), W, H)
    assert match_ratio(mask, RES, OX, OY, (0, 0, 0), np.zeros((5, 2))) is None


def test_local_search_recovers_shifted_pose():
    mask = occupied_mask(_square_room(), W, H, tol_cells=2)
    true_pose = (0.1, -0.2, 0.3)
    pts = _ideal_scan(true_pose)
    best, r = local_search(mask, RES, OX, OY, (0.25, -0.1, 0.4), pts)
    assert r > 0.9
    assert math.hypot(best[0] - 0.1, best[1] + 0.2) <= 0.05 and abs(best[2] - 0.3) <= 0.05


def test_local_search_recovers_large_spin_yaw_loss():
    """Default coarse-to-fine search must recover a ~35 deg yaw + 25 cm XY loss."""
    mask = occupied_mask(_square_room(), W, H, tol_cells=2)
    true_pose = (0.1, -0.2, 0.3)
    pts = _ideal_scan(true_pose)
    corrupted = (true_pose[0] + 0.20, true_pose[1] - 0.15, true_pose[2] - math.radians(35.0))
    best, r = local_search(mask, RES, OX, OY, corrupted, pts)
    assert r > 0.9
    assert math.hypot(best[0] - true_pose[0], best[1] - true_pose[1]) <= 0.06
    assert abs(best[2] - true_pose[2]) <= 0.06


def test_scan_fix_midpoint_stamp_and_monotonicity():
    # LD14 WallRate(10) pattern: 0.200s, 0.200s, 0.100s at end-of-sweep.
    base = 1_797_061_000_000_000_000
    raw = [
        (base + 0, 0.200),
        (base + 200_000_000, 0.200),
        (base + 400_000_000, 0.200),
        (base + 500_000_000, 0.100),
        (base + 700_000_000, 0.200),
    ]
    prev = None
    out = []
    for ts, st in raw:
        c = compute_corrected_stamp_ns(ts, st, midpoint_fraction=0.5, stamp_offset_sec=0.0, min_stamp_ns=prev)
        if prev is not None:
            assert c > prev
        prev = c
        out.append(c)
    assert out[0] == base - 100_000_000
    assert out[3] == base + 500_000_000 - 50_000_000

    # Out-of-order edge case: tiny scan_time followed by sudden larger scan_time stays monotonic.
    c1 = compute_corrected_stamp_ns(base + 100_000_000, 0.02, min_stamp_ns=None)
    c2 = compute_corrected_stamp_ns(base + 110_000_000, 0.20, min_stamp_ns=c1)
    assert c2 == c1 + 1

    # Invalid / huge scan_time is clamped safely; midpoint_fraction=0.0 disables midpoint shift.
    assert compute_corrected_stamp_ns(base, float("nan"), midpoint_fraction=0.5) == base
    assert compute_corrected_stamp_ns(base, -1.0, midpoint_fraction=0.5) == base
    assert compute_corrected_stamp_ns(base, 5.0, midpoint_fraction=0.5, max_scan_time_sec=0.5) == base - 250_000_000
    assert compute_corrected_stamp_ns(base, 0.20, midpoint_fraction=0.0, stamp_offset_sec=0.02) == base - 20_000_000


def test_slam_localization_heading_and_search_window():
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, "slam_localization.yaml"), encoding="utf-8"))[
        "slam_toolbox"
    ]["ros__parameters"]
    # Tight search window + disabled response expansion prevents +-20..35 deg false jumps
    # in the small 1.5x1.6 m arena when EKF+IMU yaw drift per step is < 2 deg.
    assert cfg["do_loop_closing"] is True
    assert cfg["use_response_expansion"] is False
    assert cfg["coarse_search_angle_offset"] <= 0.25
    assert cfg["correlation_search_space_dimension"] <= 0.35
    assert cfg["loop_search_space_dimension"] <= 2.5
    assert cfg["loop_match_minimum_response_fine"] >= 0.60


def test_se2_inverse_roundtrip():
    a = (0.4, -0.3, 1.0)
    i = se2_compose(a, se2_inverse(a))
    assert all(abs(v) < 1e-9 for v in i)


# (d) YAML syntax + LF endings
BRINGUP_FILES = [f for ext in ("*.sh", "*.py", "*.yaml") for f in glob.glob(os.path.join(BRINGUP, ext))]


@pytest.mark.parametrize("path", BRINGUP_FILES, ids=os.path.basename)
def test_bringup_file_lf_and_yaml(path):
    raw = open(path, "rb").read()
    assert b"\r\n" not in raw
    if path.endswith(".yaml"):
        yaml.safe_load(raw.decode("utf-8"))


def test_ekf_fuses_slip_aware_twist_in_2d():
    cfg = yaml.safe_load(open(os.path.join(BRINGUP, "ekf.yaml"), encoding="utf-8"))["ekf_filter_node"]["ros__parameters"]
    assert cfg["two_d_mode"] is True and cfg["publish_tf"] is True
    assert cfg["odom0"] == "/odom_slip_aware" and cfg["imu0"] == "/imu/data"
    assert cfg["odom0_config"][6] and cfg["odom0_config"][11] and not cfg["odom0_config"][0]
