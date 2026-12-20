"""Lane-aware route planning for AMR-01 around LINE-01's line track (parallel 2-robot operation).

LINE-01 (AGV_Ver2) follows a '+' shaped line and cannot steer around anything, so it always has
right of way and is never made to wait for AMR-01's turn. AMR-01 (Nav2 + LiDAR) is the robot that
gives way: instead of queueing at a station until LINE-01 is done, it keeps driving in parallel,
routing through the four free corner pockets of the arena so it stays clear of the stretch of line
LINE-01 still has to drive. Only when every path to its goal would cut in front of LINE-01 does it
pause, at the last point that is still clear of that line, and go on as soon as LINE-01 has passed.

All geometry is in the AGV arena frame (metres): HOME (0.728, 0) ... DE_DO_1 (0.728, 1.625),
DE_DO_2 (0, 0.812) ... DE_DO_3 (1.455, 0.812); the line is x = 0.728 and y = 0.812.
"""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]

# Free corner pockets between the arms of the '+' (>= 0.548 m from both lines, 0.18 / 0.24 m from
# the walls). VIA_HOME_DE2 is the HOME_STANDBY parking spot already proven on the real arena.
POCKETS: Dict[str, Point] = {
    "VIA_HOME_DE2": (0.18, 0.24),
    "VIA_DE1_DE2": (0.18, 1.385),
    "VIA_HOME_DE3": (1.275, 0.24),
    "VIA_DE1_DE3": (1.275, 1.385),
    # Interior hub: blocked whenever LINE-01 uses the '+' arms, completely clear (>= 0.72 m)
    # whenever LINE-01 drives an outer perimeter edge (e.g. Bài 5 DE_DO_3 -> DE_DO_1).
    "VIA_CENTER": (0.728, 0.812),
}

# AMR-01 centre must stay this far from the line LINE-01 still has to drive:
# AMR nose 0.21 m + LINE-01 half width 0.145 m = 0.355 m, plus ~9 cm for pose error.
LANE_CLEAR_M = 0.45
# Where AMR-01 waits for LINE-01 to pass: just outside the clearance band.
HOLD_MARGIN_M = 0.03
SAMPLE_STEP_M = 0.04
HOLD_CODE = "HOLD"
EXIT_CODE = "EXIT"
# Arena (AGV frame) and the margin AMR-01's centre keeps from its walls (>= 0.135 m half-width;
# matches POCKETS minimum wall clearance already verified at HOME_STANDBY).
ARENA_W_M, ARENA_H_M, WALL_MARGIN_M = 1.455, 1.625, 0.18
# Leaving the band: distance to the line must grow by >= this fraction of every step travelled.
# On a 90 deg bent corridor the bisector maximum is cos(45 deg) ~= 0.707, so a slightly wider cone
# (0.50) lets AMR-01 escape an inner elbow diagonally to a corner pocket instead of freezing.
EXIT_MIN_RATE = 0.7
EXIT_MIN_RATE_BENT = 0.5
# Detour accepted over waiting beside the line only up to this x the straight-line length.
DETOUR_MAX_RATIO = 1.35
# While leaving the band AMR-01 must not close in on LINE-01 itself once nearer than this.
EXIT_AGV_MIN_M = 0.90
# A wait point this close to where AMR-01 already is: just stay put (no creeping re-dispatch).
HOLD_STAY_M = 0.12


def _dist_point_segment(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    seg2 = dx * dx + dy * dy
    if seg2 < 1e-12:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def dist_to_corridor(p: Point, corridor: Sequence[Point]) -> float:
    """Distance from ``p`` to LINE-01's remaining route polyline (inf when there is none)."""
    if not corridor:
        return math.inf
    if len(corridor) == 1:
        return math.hypot(p[0] - corridor[0][0], p[1] - corridor[0][1])
    return min(_dist_point_segment(p, a, b) for a, b in zip(corridor, corridor[1:]))


def _snap_plus_arm(pt: Point, center_xy: Point, tol_m: float = 0.15) -> Point:
    """Snap small optical/EKF cross-track drift (<= tol_m) onto the physical '+' tape centerline."""
    x, y = pt
    cx, cy = center_xy
    if abs(x - cx) <= tol_m and abs(y - cy) > tol_m:
        return (cx, y)
    if abs(y - cy) <= tol_m and abs(x - cx) > tol_m:
        return (x, cy)
    return pt


def agv_corridor(agv_xy: Point, target_xy: Optional[Point], center_xy: Point) -> List[Point]:
    """Remaining stretch of line LINE-01 will drive on WAREHOUSE_ROUNDED_1455_1625.

    - Opposite outer stations (HOME <-> DE_DO_1, DE_DO_2 <-> DE_DO_3) and trips to/from CENTER
      follow the inner '+' cross through CENTER.
    - Adjacent outer stations (HOME <-> DE_DO_2, HOME <-> DE_DO_3, DE_DO_1 <-> DE_DO_2,
      DE_DO_1 <-> DE_DO_3) follow the shorter 1.467 m outer rounded-rectangle perimeter
      (matching AGV_Ver2 firmware generated_map_config.h) when LINE-01 is on an outer wall/station,
      and fall back to CENTER if LINE-01 is already midway on an inner '+' arm.
    """
    if target_xy is None:
        return []
    ax, ay = agv_xy
    cx, cy = center_xy
    tx, ty = target_xy
    if math.hypot(tx - ax, ty - ay) < 0.03:
        return []
    vtx, vty, vax, vay = tx - cx, ty - cy, ax - cx, ay - cy
    nt, na = math.hypot(vtx, vty), math.hypot(vax, vay)
    if nt < 1e-6:
        return [_snap_plus_arm(agv_xy, center_xy), target_xy]
    if na < 0.05:
        return [center_xy, target_xy]

    edge_tol = 0.22
    target_vert_arm = abs(tx - cx) < 0.10  # HOME (y=0) or DE_DO_1 (y=ARENA_H_M)
    target_horiz_arm = abs(ty - cy) < 0.10  # DE_DO_2 (x=0) or DE_DO_3 (x=ARENA_W_M)
    if target_vert_arm and abs(ay - ty) <= edge_tol:
        if abs(ax - cx) <= 0.15 and abs(ay - ty) > abs(ax - cx):
            return [(cx, ay), target_xy]
        return [agv_xy, target_xy]
    if target_horiz_arm and abs(ax - tx) <= edge_tol:
        if abs(ay - cy) <= 0.15 and abs(ax - tx) > abs(ay - cy):
            return [(ax, cy), target_xy]
        return [agv_xy, target_xy]

    cos_ang = (vtx * vax + vty * vay) / (nt * na)
    if cos_ang > 0.7 and (
        (target_vert_arm and abs(ax - cx) <= edge_tol)
        or (target_horiz_arm and abs(ay - cy) <= edge_tol)
    ):
        # Snap small optical/EKF cross-track drift (<= 0.15 m) onto the physical '+' tape line so
        # a 6 cm wobble on LINE-01 never steals clearance from AMR-01's 0.55 m side bypass corridor.
        return [_snap_plus_arm(agv_xy, center_xy), target_xy]

    # Outer-perimeter rounded-rectangle trips (e.g. DE_DO_3 <-> DE_DO_1, HOME <-> DE_DO_2):
    # Handle BOTH the outer walls AND the 4 outer quadrants (where R=0.17 m corner arcs plus up to
    # 0.35 m dead-reckoning odometry lag can report LINE-01 inside the quadrant). There is no '+'
    # tape inside an outer quadrant, so LINE-01 must NEVER fall through and hallucinate a path back
    # through CENTER.
    if target_vert_arm:
        on_side_wall = ax <= edge_tol or ax >= ARENA_W_M - edge_tol
        in_target_outer_quadrant = (
            abs(ax - cx) > edge_tol
            and abs(ay - cy) > edge_tol
            and (ay - cy) * (ty - cy) > 0.0
        )
        if (on_side_wall and (abs(cos_ang) <= 0.7 or (ay - cy) * (ty - cy) > 0.0)) or in_target_outer_quadrant:
            corner_x = 0.0 if ax < cx else ARENA_W_M
            if in_target_outer_quadrant and abs(ax - corner_x) > abs(ay - ty):
                return [agv_xy, target_xy]
            return [agv_xy, (corner_x, ty), target_xy]

    if target_horiz_arm:
        on_end_wall = ay <= edge_tol or ay >= ARENA_H_M - edge_tol
        in_target_outer_quadrant = (
            abs(ay - cy) > edge_tol
            and abs(ax - cx) > edge_tol
            and (ax - cx) * (tx - cx) > 0.0
        )
        if (on_end_wall and (abs(cos_ang) <= 0.7 or (ax - cx) * (tx - cx) > 0.0)) or in_target_outer_quadrant:
            corner_y = 0.0 if ay < cy else ARENA_H_M
            if in_target_outer_quadrant and abs(ay - corner_y) > abs(ax - tx):
                return [agv_xy, target_xy]
            return [agv_xy, (tx, corner_y), target_xy]

    return [_snap_plus_arm(agv_xy, center_xy), center_xy, target_xy]


def _clamp_arena(x: float, y: float) -> Point:
    return (
        min(max(x, WALL_MARGIN_M), ARENA_W_M - WALL_MARGIN_M),
        min(max(y, WALL_MARGIN_M), ARENA_H_M - WALL_MARGIN_M),
    )


def _exit_candidates(p: Point, corridor: Sequence[Point]) -> List[Point]:
    """Candidate spots outside LINE-01's clearance band (segment normals, elbow diagonals, pockets)."""
    reach = LANE_CLEAR_M + HOLD_MARGIN_M + 0.02
    raw: List[Point] = []
    if len(corridor) == 1:
        cx, cy = corridor[0]
        dx, dy = p[0] - cx, p[1] - cy
        d = math.hypot(dx, dy)
        if d > 0.03:
            raw.append(_clamp_arena(cx + dx / d * reach, cy + dy / d * reach))
        else:
            for nx, ny in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                raw.append(_clamp_arena(cx + nx * reach, cy + ny * reach))
    else:
        for a, b in zip(corridor, corridor[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-12:
                continue
            t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / seg2))
            q = (a[0] + t * dx, a[1] + t * dy)
            d = math.hypot(p[0] - q[0], p[1] - q[1])
            n = math.sqrt(seg2)
            ux, uy = dx / n, dy / n
            if d > 0.03:
                raw.append(_clamp_arena(q[0] + (p[0] - q[0]) / d * reach, q[1] + (p[1] - q[1]) / d * reach))
            raw.append(_clamp_arena(q[0] - uy * reach, q[1] + ux * reach))
            raw.append(_clamp_arena(q[0] + uy * reach, q[1] - ux * reach))
        if len(corridor) >= 3:
            cx, cy = corridor[1]
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    raw.append(_clamp_arena(cx + sx * reach, cy + sy * reach))
    raw.extend(POCKETS.values())
    seen = set()
    clear: List[Point] = []
    for e in raw:
        key = (round(e[0], 3), round(e[1], 3))
        if key in seen:
            continue
        seen.add(key)
        if dist_to_corridor(e, corridor) >= LANE_CLEAR_M:
            clear.append(e)
    return clear


def _exit_point(p: Point, corridor: Sequence[Point], allow_fallback: bool = False) -> Optional[Point]:
    """Nearest spot clear of LINE-01's line, preferring valid exit legs away from LINE-01."""
    if not corridor:
        return None
    clear = _exit_candidates(p, corridor)
    if not clear:
        return None
    agv = corridor[0]

    def _score(e: Point) -> Tuple[float, float, float]:
        agv_d = math.hypot(e[0] - agv[0], e[1] - agv[1])
        travel = math.hypot(e[0] - p[0], e[1] - p[1])
        # Stay well away from LINE-01; break ties by shortest travel (same side of line as p).
        return (round(min(agv_d, EXIT_AGV_MIN_M), 3), round(agv_d, 3), -round(travel, 3))

    def _score_fallback(e: Point) -> Tuple[float, float, float]:
        # Never cut across LINE-01's position to reach a far pocket; maximize closest approach to
        # LINE-01 along the segment p -> e, then prefer the shortest sideways escape.
        min_agv_d = _dist_point_segment(agv, p, e)
        travel = math.hypot(e[0] - p[0], e[1] - p[1])
        return (round(min(min_agv_d, EXIT_AGV_MIN_M), 3), round(min_agv_d, 3), -round(travel, 3))

    valid = [e for e in clear if not leg_conflicts(p, e, corridor, exit_ok=True)]
    if valid:
        return max(valid, key=_score)
    if allow_fallback:
        return max(clear, key=_score_fallback)
    return None


def _samples(a: Point, b: Point) -> List[Point]:
    n = max(1, int(math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / SAMPLE_STEP_M)))
    return [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)]


def leg_conflicts(a: Point, b: Point, corridor: Sequence[Point], exit_ok: bool = False) -> bool:
    """True if driving straight a -> b cuts into LINE-01's clearance band.

    ``exit_ok``: AMR-01 starting inside the band may drive out of it, as long as every step takes it
    further from the line (it is leaving LINE-01's way, never crossing in front of it).
    """
    if not corridor:
        return False
    start_d = dist_to_corridor(a, corridor)
    exiting = exit_ok and start_d < LANE_CLEAR_M
    agv = corridor[0]  # LINE-01's current position
    start_agv = math.hypot(a[0] - agv[0], a[1] - agv[1])
    agv_floor = min(start_agv, EXIT_AGV_MIN_M)
    # Small clamping tolerance when LINE-01 is still > 0.55 m away (e.g. wall clamp at DE_DO_1);
    # tight when LINE-01 is already close.
    agv_tol = 0.03 if start_agv >= 0.55 else 0.005
    # When AMR-01 sits straddling the line (within ~8 cm, e.g. calibrated station offset) while
    # LINE-01 is > 0.55 m away, allow stepping across that <= 8 cm centerline offset at the very
    # start of an exit so it can escape on the side opposite to LINE-01.
    allow_straddle = start_d <= 0.08 and start_agv >= 0.55
    min_rate = EXIT_MIN_RATE_BENT if len(corridor) >= 3 else EXIT_MIN_RATE
    pts = _samples(a, b)
    step_m = math.hypot(b[0] - a[0], b[1] - a[1]) / max(1, len(pts) - 1)
    prev: Optional[float] = None
    for idx, p in enumerate(pts):
        d = dist_to_corridor(p, corridor)
        if exiting:
            if d >= LANE_CLEAR_M:
                exiting = False
                continue
            # ... and never towards LINE-01 when it is already near
            if math.hypot(p[0] - agv[0], p[1] - agv[1]) < agv_floor - agv_tol:
                return True
            if allow_straddle and idx * step_m <= 0.10:
                prev = d
                continue
            # each step must take AMR-01 clearly away from the line, scaled by the ACTUAL sample step
            if prev is not None and d < prev + min_rate * step_m - 1e-9:
                return True
            prev = d
            continue
        if d < LANE_CLEAR_M:
            return True
    if exiting and dist_to_corridor(b, corridor) < LANE_CLEAR_M:
        return True
    return False


def _hold_point(a: Point, b: Point, corridor: Sequence[Point]) -> Optional[Point]:
    """Furthest point on a -> b that is still safely outside the band (None if a itself is not)."""
    best: Optional[Point] = None
    for p in _samples(a, b):
        if dist_to_corridor(p, corridor) < LANE_CLEAR_M + HOLD_MARGIN_M:
            break
        best = p
    return best


def plan_amr_route(
    start: Point,
    goal_code: str,
    goal_xy: Point,
    corridor: Sequence[Point],
) -> Dict[str, object]:
    """Shortest AMR-01 route to ``goal_xy`` that never cuts into LINE-01's remaining line.

    Returns ``{"legs": [(code, (x, y)), ...], "hold": bool}``. With ``hold`` False the last leg is the
    goal itself. With ``hold`` True no clear route exists yet: the legs lead to the best place to
    wait (a corner pocket or a point just short of the line); re-plan from there as LINE-01 moves.
    """
    if not corridor or not leg_conflicts(start, goal_xy, corridor, exit_ok=True):
        return {"legs": [(goal_code, goal_xy)], "hold": False}

    nodes: Dict[str, Point] = {"__START__": start, **POCKETS, goal_code: goal_xy}
    if dist_to_corridor(start, corridor) < LANE_CLEAR_M:
        exit_pt = _exit_point(start, corridor)
        if exit_pt is not None and all(
            math.hypot(exit_pt[0] - px, exit_pt[1] - py) > 0.08 for px, py in POCKETS.values()
        ):
            nodes[EXIT_CODE] = exit_pt
    cost: Dict[str, float] = {"__START__": 0.0}
    prev: Dict[str, str] = {}
    heap: List[Tuple[float, str]] = [(0.0, "__START__")]
    done = set()
    while heap:
        c, u = heapq.heappop(heap)
        if u in done:
            continue
        done.add(u)
        if u == goal_code:
            break
        for v, pv in nodes.items():
            if v in done or v == "__START__":
                continue
            if leg_conflicts(nodes[u], pv, corridor, exit_ok=(u == "__START__")):
                continue
            nc = c + math.hypot(pv[0] - nodes[u][0], pv[1] - nodes[u][1])
            if nc < cost.get(v, math.inf):
                cost[v] = nc
                prev[v] = u
                heapq.heappush(heap, (nc, v))

    def _path_to(code: str) -> List[Tuple[str, Point]]:
        out: List[Tuple[str, Point]] = []
        while code != "__START__":
            out.append((code, nodes[code]))
            code = prev[code]
        return list(reversed(out))

    direct = math.hypot(goal_xy[0] - start[0], goal_xy[1] - start[1])
    start_is_safe = dist_to_corridor(start, corridor) >= LANE_CLEAR_M
    if goal_code in cost:
        # A long way round only beats waiting when AMR-01 has to get out of LINE-01's way anyway,
        # OR when avoiding a parked LINE-01 (len==1, which will never "pass by" on its own).
        if not start_is_safe or len(corridor) == 1 or cost[goal_code] <= DETOUR_MAX_RATIO * direct + 0.10:
            return {"legs": _path_to(goal_code), "hold": False}
        del cost[goal_code]

    # No clear route yet: wait where the rest of the trip is shortest once LINE-01 has passed.
    best: Optional[Tuple[float, float, List[Tuple[str, Point]]]] = None
    for code in cost:
        base = nodes[code]
        path = [] if code == "__START__" else _path_to(code)
        candidates = [(path, base)]
        hp = _hold_point(base, goal_xy, corridor)
        if hp is not None and math.hypot(hp[0] - base[0], hp[1] - base[1]) > 0.05:
            candidates.append((path + [(HOLD_CODE, hp)], hp))
        for legs, at in candidates:
            if dist_to_corridor(at, corridor) < LANE_CLEAR_M:
                continue  # never wait inside LINE-01's clearance band (including VIA_CENTER)
            rest = math.hypot(goal_xy[0] - at[0], goal_xy[1] - at[1])
            score = (cost[code] + math.hypot(at[0] - base[0], at[1] - base[1]) + rest, rest)
            if best is None or score < best[:2]:
                best = (score[0], score[1], legs)
    legs = best[2] if best else []
    if not legs and not start_is_safe:
        # Never park AMR-01 frozen inside LINE-01's lane: force the safest clear exit spot.
        fallback_ep = _exit_point(start, corridor, allow_fallback=True)
        if fallback_ep is not None:
            legs = [(EXIT_CODE, fallback_ep)]
    if legs and len(legs) == 1 and legs[0][0] == HOLD_CODE:
        hx, hy = legs[0][1]
        step_d = math.hypot(hx - start[0], hy - start[1])
        if step_d <= HOLD_STAY_M or (
            start_is_safe
            and step_d <= 0.22
            and dist_to_corridor((hx, hy), corridor) < dist_to_corridor(start, corridor)
        ):
            legs = []
    return {"legs": legs, "hold": True}
