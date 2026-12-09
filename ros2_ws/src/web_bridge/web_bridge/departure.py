"""Nose-to-wall departure: straight reverse before a new goal when the nose is boxed in.

Field 2026-12-09: a robot parked with the +0.21 m nose 1-4 cm from a wall cannot be helped
by Nav2 (RPP: "collision ahead"; BackUp: the current footprint is already on a lethal cell,
even right after ClearLocalCostmap, because the next scan re-marks it). web_bridge then backs
straight out on /cmd_vel_nav (velocity_smoother + collision_monitor still apply) before it
sends the NavigateToPose goal. Both wheels run at the same speed, so they never change sign
while moving; the start waits until odom is still (REVERSAL_NOT_STOPPED latch).
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class DepartureConfig:
    enabled: bool = False
    # Front-sector clearance (m, from the LiDAR centre) at goal start vs stuck legs, 152 field
    # legs 2026-12-09: <0.28 -> 47/50 stuck, 0.28-0.30 -> 9/15, 0.30-0.33 -> 3/20, >=0.33 -> 0/22.
    trigger_front: float = 0.32
    target_front: float = 0.36   # stop once the front clears this
    min_back_start: float = 0.40  # only start with this much free space behind
    stop_back: float = 0.28       # stop if the rear closes in (tail is at -0.06 m)
    max_distance: float = 0.15
    speed: float = 0.18
    sector_half_width: float = math.radians(30.0)
    time_allowance: float = 4.0

    def validate(self):
        if not 0.125 <= self.speed <= 0.24:
            raise ValueError("departure.speed must be within [0.125, 0.24] m/s")
        if not 0.0 < self.max_distance <= 0.30:
            raise ValueError("departure.max_distance must be within (0, 0.30] m")
        if not self.trigger_front < self.target_front:
            raise ValueError("departure.target_front must exceed trigger_front")
        if not self.stop_back < self.min_back_start:
            raise ValueError("departure.stop_back must be below min_back_start")
        return self


def sector_min(ranges, angle_min, angle_increment, center, half_width, range_min=0.0, range_max=float("inf")):
    """Minimum finite range whose beam angle lies within center +/- half_width (radians)."""
    best = None
    for index, value in enumerate(ranges):
        r = float(value)
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = float(angle_min) + index * float(angle_increment)
        offset = math.atan2(math.sin(angle - center), math.cos(angle - center))
        if abs(offset) <= half_width and (best is None or r < best):
            best = r
    return best


def scan_clearances(scan, cfg):
    """(front, back) sector minima from a LaserScan-like object (None = nothing seen)."""
    kwargs = dict(
        angle_min=scan.angle_min,
        angle_increment=scan.angle_increment,
        half_width=cfg.sector_half_width,
        range_min=max(float(getattr(scan, "range_min", 0.0) or 0.0), 0.05),
        range_max=float(getattr(scan, "range_max", float("inf")) or float("inf")),
    )
    return (
        sector_min(scan.ranges, center=0.0, **kwargs),
        sector_min(scan.ranges, center=math.pi, **kwargs),
    )


def _clear(value, limit):
    return value is None or value >= limit


def needs_departure(cfg, front, back):
    return bool(cfg.enabled) and front is not None and front < cfg.trigger_front and _clear(back, cfg.min_back_start)


def departure_command(cfg, travelled, front, back):
    """(v, done, reason) for one control tick of the straight reverse."""
    if _clear(front, cfg.target_front):
        return 0.0, True, "front clear"
    if travelled >= cfg.max_distance:
        return 0.0, True, "max distance"
    if not _clear(back, cfg.stop_back):
        return 0.0, True, "rear too close"
    return -cfg.speed, False, ""
