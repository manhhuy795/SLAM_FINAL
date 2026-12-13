"""Closed loop: simulated mounting error -> calibration tool -> scan_fix must cancel it."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "pi_bringup")]
from calibrate_lidar_mount import fit, hops, rot  # noqa: E402
from scan_fix import normalize_scan_arrays  # noqa: E402


def _ticks(yaw, xy, n=300, noise=0.01):
    """SLAM localizes the LiDAR exactly; the base pose it reports carries the mounting error."""
    rng, ticks = np.random.default_rng(1), []
    pos, th, o_pos, o_th = np.zeros(2), 0.2, np.zeros(2), 0.0
    odom_map = None
    for _ in range(n):
        move, turn = np.array([rng.uniform(0, 0.3), 0.0]), rng.normal(0, 0.9)
        pos, o_pos = pos + rot(th) @ move, o_pos + rot(o_th) @ move
        th, o_th = th + turn, o_th + turn
        est = np.append(pos + rot(th) @ xy + rng.normal(0, noise, 2), th + yaw)
        new_yaw = est[2] - o_th
        new = [*(est[:2] - rot(new_yaw) @ o_pos), math.degrees(new_yaw) + rng.normal(0, 0.3)]
        for m in ([odom_map] if odom_map else []) + [new]:
            p = np.array(m[:2]) + rot(math.radians(m[2])) @ o_pos
            ticks.append(([*p, math.degrees(o_th) + m[2]], m))
        odom_map = new
    return ticks


@pytest.mark.parametrize("yaw_deg,x,y", [(9.3, -0.028, 0.013), (-6.0, 0.03, -0.02), (0.0, 0.0, 0.0)])
def test_calibration_recovers_mounting_error(yaw_deg, x, y):
    yaw, xy, _, _, _ = fit(hops(_ticks(math.radians(yaw_deg), np.array([x, y]))))
    assert math.degrees(yaw) == pytest.approx(yaw_deg, abs=1.0)
    assert xy == pytest.approx([x, y], abs=0.004)


def test_scan_fix_reprojects_beams_to_the_declared_pose():
    """Walls of a 3 x 2 m room seen by a misplaced LiDAR land where the declared one sees them."""
    yaw, x, y = math.radians(9.3), -0.028, 0.013

    def room(ox, oy, oyaw, n):
        a = oyaw + np.arange(n) * 2 * math.pi / n
        with np.errstate(divide="ignore"):
            tx = np.where(np.cos(a) > 0, (2.0 - ox), (-1.0 - ox)) / np.cos(a)
            ty = np.where(np.sin(a) > 0, (1.2 - oy), (-0.8 - oy)) / np.sin(a)
        return np.minimum(tx, ty)

    raw = room(x, y, yaw, 385)
    args = (raw, np.full(385, 200.0), 0.0, 2 * math.pi / 385, 0.1, 8.0)
    want = room(0.0, 0.0, 0.0, 360)
    fixed = np.array(normalize_scan_arrays(*args, mount_yaw_rad=yaw, mount_x_m=x, mount_y_m=y)[2])
    plain = np.array(normalize_scan_arrays(*args)[2])
    ok = np.isfinite(fixed)
    assert ok.sum() > 340
    assert np.median(np.abs(fixed[ok] - want[ok])) < 0.01
    assert np.median(np.abs(plain - want)[np.isfinite(plain)]) > 0.03  # the error being fixed


def test_zero_mount_correction_changes_nothing():
    raw = np.linspace(0.5, 3.0, 385)
    args = (raw, np.full(385, 200.0), 0.0, 2 * math.pi / 384, 0.1, 8.0)
    assert normalize_scan_arrays(*args) == normalize_scan_arrays(*args, mount_yaw_rad=0.0)
