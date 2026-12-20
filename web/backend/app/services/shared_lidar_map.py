"""Cooperative Shared LiDAR Static Obstacle Map (AMR-01 -> LINE-01 AGV).

Projects AMR-01's 2D LiDAR scans (``/api/ros/scan-points``, ROS ``map`` frame) and optional
SLAM OccupancyGrid (``/api/ros/map``) onto LINE-01's 5-station, 8-edge track graph
(``WAREHOUSE_ROUNDED_1455_1625``: inner '+' cross + outer rounded-rectangle perimeter).

Static obstacle filtering:
  - Rejects points outside the active arena track envelope (arena perimeter walls).
  - Excludes points inside a circular footprint around AMR-01 and LINE-01 so neither robot's
    own chassis is mistaken for an obstacle on an edge.
  - Uses temporal persistence (requires >= ``MIN_CONFIRM_SCANS`` consecutive detections)
    so brief sensor noise does not trigger a false block.
  - Retains confirmed static obstacles in memory across empty/degraded scans (e.g. LD14 USB
    dropout) and while either robot's exclusion disk masks the obstacle; only auto-clears an
    edge after ``CLEAR_SCANS_REQUIRED`` valid scans that confirm unobstructed rays passing past
    the remembered obstacle centroid (or when the operator explicitly clears obstacles).

Routing:
  - Runs Dijkstra over the 8 undirected edges of ``WAREHOUSE_ROUNDED_1455_1625`` skipping
    blocked edges, returning an ordered station waypoint chain (e.g. ``HOME -> DE_DO_2 -> DE_DO_1``
    when ``CENTER`` is blocked) so LINE-01 detours smoothly using existing ``GO_TO`` commands with
    zero AGV firmware modifications.
"""
from __future__ import annotations

import heapq
import math
import time
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

Point = Tuple[float, float]

# Exact match to F:/AGV_IoT/include/generated_map_config.h (WAREHOUSE_ROUNDED_1455_1625)
ARENA_W_M = 1.455
ARENA_H_M = 1.625

AGV_GRAPH_NODES: Dict[str, Point] = {
    "HOME": (0.728, 0.000),
    "CENTER": (0.728, 0.812),
    "DE_DO_1": (0.728, 1.625),
    "DE_DO_2": (0.000, 0.812),
    "DE_DO_3": (1.455, 0.812),
}

# 8 undirected edges: 4 inner '+' arms + 4 outer rounded-perimeter edges
AGV_GRAPH_EDGES: Tuple[Dict[str, Any], ...] = (
    {
        "id": "HOME-CENTER",
        "a": "HOME",
        "b": "CENTER",
        "weight_m": 0.812,
        "kind": "inner",
        "polyline": ((0.728, 0.000), (0.728, 0.812)),
    },
    {
        "id": "CENTER-DE_DO_1",
        "a": "CENTER",
        "b": "DE_DO_1",
        "weight_m": 0.813,
        "kind": "inner",
        "polyline": ((0.728, 0.812), (0.728, 1.625)),
    },
    {
        "id": "DE_DO_2-CENTER",
        "a": "DE_DO_2",
        "b": "CENTER",
        "weight_m": 0.728,
        "kind": "inner",
        "polyline": ((0.000, 0.812), (0.728, 0.812)),
    },
    {
        "id": "CENTER-DE_DO_3",
        "a": "CENTER",
        "b": "DE_DO_3",
        "weight_m": 0.727,
        "kind": "inner",
        "polyline": ((0.728, 0.812), (1.455, 0.812)),
    },
    {
        "id": "HOME-DE_DO_2",
        "a": "HOME",
        "b": "DE_DO_2",
        "weight_m": 1.467,
        "kind": "outer",
        "polyline": ((0.728, 0.000), (0.000, 0.000), (0.000, 0.812)),
    },
    {
        "id": "DE_DO_2-DE_DO_1",
        "a": "DE_DO_2",
        "b": "DE_DO_1",
        "weight_m": 1.467,
        "kind": "outer",
        "polyline": ((0.000, 0.812), (0.000, 1.625), (0.728, 1.625)),
    },
    {
        "id": "DE_DO_1-DE_DO_3",
        "a": "DE_DO_1",
        "b": "DE_DO_3",
        "weight_m": 1.467,
        "kind": "outer",
        "polyline": ((0.728, 1.625), (1.455, 1.625), (1.455, 0.812)),
    },
    {
        "id": "DE_DO_3-HOME",
        "a": "DE_DO_3",
        "b": "HOME",
        "weight_m": 1.467,
        "kind": "outer",
        "polyline": ((1.455, 0.812), (1.455, 0.000), (0.728, 0.000)),
    },
)

EDGE_BY_ID: Dict[str, Dict[str, Any]] = {e["id"]: e for e in AGV_GRAPH_EDGES}

# Static obstacle detection parameters (AGV arena frame, metres)
EDGE_BLOCK_HALF_WIDTH_M = 0.16     # obstacle hit within +-16 cm of line centerline blocks that edge
ROBOT_EXCLUSION_RADIUS_M = 0.28    # ignore LiDAR returns belonging to AMR-01 or LINE-01 chassis
OUTER_STATION_EXCLUSION_M = 0.12   # avoid false trips from station walls/props right behind outer stations
ENVELOPE_MARGIN_M = 0.02           # clip points outside [-0.02, W+0.02] x [-0.02, H+0.02] (arena walls)
MIN_CLUSTER_POINTS = 3             # minimum LiDAR hits on an edge in a single scan to count as blocked
MIN_CONFIRM_SCANS = 3              # consecutive hit scans needed to confirm a static obstacle
CLEAR_SCANS_REQUIRED = 5           # consecutive clear, unoccluded, unmasked scans needed to auto-clear
MIN_VALID_SCAN_POINTS = 5          # empty / degraded dropout scans never clear remembered obstacles
CLEAR_SECTOR_HALF_ANGLE_RAD = math.radians(4.0)   # narrow +-4 deg cone toward stored centroid
OCCLUSION_CONE_HALF_ANGLE_RAD = math.radians(5.0) # closer return inside +-5 deg or corridor flags occlusion
OCCLUSION_CORRIDOR_HALF_WIDTH_M = 0.08            # 8 cm half-width around line of sight catches thin 3 cm poles
OCCLUSION_STOP_BEFORE_TARGET_M = 0.10             # any hit > 10 cm closer than centroid occludes the line of sight
MIN_CLEAR_RAYS = 2                 # require >= 2 clear rays passing past centroid in +-4 deg cone
CLEAR_RAY_PASS_MARGIN_M = 0.08     # ray must reach at least (dist_to_centroid - margin) to prove no occlusion
CLEAR_ROBOT_MASK_RADIUS_M = ROBOT_EXCLUSION_RADIUS_M + EDGE_BLOCK_HALF_WIDTH_M  # 0.44 m around centroid
CLEAR_EDGE_MASK_RADIUS_M = ROBOT_EXCLUSION_RADIUS_M + 0.08                      # 0.36 m around edge polyline
LIDAR_OBSERVATION_RANGE_M = 2.50   # LD14 covers full 1.45x1.62 m arena diagonal (2.18 m) to auto-clear stale edges
MAX_DISPLAY_OBSTACLE_POINTS = 60   # capped sample of obstacle hits sent to Web UI


def _angle_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def _has_clear_ray_past_point(
    observer_xy: Point,
    target_xy: Point,
    scan_points: Sequence[Point],
) -> bool:
    """True iff the narrow line-of-sight cone toward ``target_xy`` is NOT occluded by any closer
    object (including narrow <= 3 cm poles) AND at least ``MIN_CLEAR_RAYS`` finite LiDAR returns
    inside ``+-CLEAR_SECTOR_HALF_ANGLE_RAD`` reach past ``target_xy``."""
    target_dx = target_xy[0] - observer_xy[0]
    target_dy = target_xy[1] - observer_xy[1]
    target_dist = math.hypot(target_dx, target_dy)
    if target_dist < 0.05:
        return False
    ux = target_dx / target_dist
    uy = target_dy / target_dist
    target_ang = math.atan2(target_dy, target_dx)
    min_pass_dist = max(0.0, target_dist - CLEAR_RAY_PASS_MARGIN_M)
    max_occluder_dist = target_dist - OCCLUSION_STOP_BEFORE_TARGET_M

    clear_rays = 0
    for px, py in scan_points:
        dx = px - observer_xy[0]
        dy = py - observer_xy[1]
        r = math.hypot(dx, dy)
        if r <= ROBOT_EXCLUSION_RADIUS_M:
            continue
        ang_err = _angle_diff(math.atan2(dy, dx), target_ang)
        # 1) Fail-closed on ANY closer occluder sitting on the line of sight (catches thin 3 cm poles)
        if r < max_occluder_dist:
            along = dx * ux + dy * uy
            if along > ROBOT_EXCLUSION_RADIUS_M:
                perp = abs(dx * uy - dy * ux)
                if ang_err <= OCCLUSION_CONE_HALF_ANGLE_RAD or perp <= OCCLUSION_CORRIDOR_HALF_WIDTH_M:
                    return False
        # 2) Count rays that genuinely pass beyond the remembered centroid within +-4 deg
        if r >= min_pass_dist and ang_err <= CLEAR_SECTOR_HALF_ANGLE_RAD:
            clear_rays += 1

    return clear_rays >= MIN_CLEAR_RAYS


def _dist_point_segment(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    seg2 = dx * dx + dy * dy
    if seg2 < 1e-12:
        return math.hypot(p[0] - ax, p[1] - ay)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def _dist_point_polyline(p: Point, poly: Sequence[Point]) -> float:
    if len(poly) < 2:
        return math.inf
    return min(_dist_point_segment(p, a, b) for a, b in zip(poly, poly[1:]))


def _edge_midpoint(edge: Dict[str, Any]) -> Point:
    poly = edge["polyline"]
    if len(poly) == 3:
        return poly[1]
    return ((poly[0][0] + poly[1][0]) * 0.5, (poly[0][1] + poly[1][1]) * 0.5)


def canonical_edge_id(u: str, v: str) -> Optional[str]:
    uu, vv = u.strip().upper(), v.strip().upper()
    for e in AGV_GRAPH_EDGES:
        if (e["a"] == uu and e["b"] == vv) or (e["a"] == vv and e["b"] == uu):
            return e["id"]
    return None


def _dijkstra_path(start: str, goal: str, blocked: Set[str]) -> Optional[Tuple[List[str], float]]:
    if start not in AGV_GRAPH_NODES or goal not in AGV_GRAPH_NODES:
        return None
    if start == goal:
        return [start], 0.0

    adj: Dict[str, List[Tuple[str, float, str]]] = {k: [] for k in AGV_GRAPH_NODES}
    for e in AGV_GRAPH_EDGES:
        if e["id"] in blocked:
            continue
        adj[e["a"]].append((e["b"], float(e["weight_m"]), e["id"]))
        adj[e["b"]].append((e["a"], float(e["weight_m"]), e["id"]))

    dist: Dict[str, float] = {start: 0.0}
    prev: Dict[str, str] = {}
    heap: List[Tuple[float, str]] = [(0.0, start)]
    done: Set[str] = set()
    while heap:
        cost, u = heapq.heappop(heap)
        if u in done:
            continue
        done.add(u)
        if u == goal:
            break
        for v, w, _eid in adj[u]:
            if v in done:
                continue
            nc = cost + w
            if nc < dist.get(v, math.inf):
                dist[v] = nc
                prev[v] = u
                heapq.heappush(heap, (nc, v))

    if goal not in dist:
        return None
    path: List[str] = []
    cur = goal
    while True:
        path.append(cur)
        if cur == start:
            break
        cur = prev[cur]
    path.reverse()
    return path, round(dist[goal], 3)


def _path_edges(path: Sequence[str]) -> List[str]:
    out: List[str] = []
    for u, v in zip(path, path[1:]):
        eid = canonical_edge_id(u, v)
        if eid:
            out.append(eid)
    return out


class SharedLidarObstacleMap:
    """Maintains static obstacle occupancy across LINE-01's 8-edge track from AMR-01 LiDAR."""

    def __init__(self) -> None:
        self.enabled: bool = True
        self._edge_hit_streak: Dict[str, int] = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._edge_clear_streak: Dict[str, int] = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._lidar_blocked: Dict[str, Dict[str, Any]] = {}
        self._manual_blocked: Set[str] = set()
        self._obstacle_points: List[Tuple[float, float]] = []
        self._last_scan_ts: float = 0.0
        self._scan_count: int = 0

    def reset(self, *, keep_enabled: bool = True) -> None:
        if not keep_enabled:
            self.enabled = True
        self._edge_hit_streak = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._edge_clear_streak = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._lidar_blocked.clear()
        self._manual_blocked.clear()
        self._obstacle_points.clear()
        self._last_scan_ts = 0.0
        self._scan_count = 0

    def set_enabled(self, enabled: bool) -> None:
        self.enabled = bool(enabled)

    def clear_obstacles(self) -> None:
        self._edge_hit_streak = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._edge_clear_streak = {e["id"]: 0 for e in AGV_GRAPH_EDGES}
        self._lidar_blocked.clear()
        self._manual_blocked.clear()
        self._obstacle_points.clear()

    def set_manual_edge_block(self, edge_id: str, blocked: bool) -> bool:
        eid = (edge_id or "").strip().upper()
        if eid not in EDGE_BY_ID:
            return False
        if blocked:
            self._manual_blocked.add(eid)
        else:
            self._manual_blocked.discard(eid)
            self._lidar_blocked.pop(eid, None)
            self._edge_hit_streak[eid] = 0
        return True

    def set_manual_center_block(self, blocked: bool) -> None:
        for e in AGV_GRAPH_EDGES:
            if e["kind"] == "inner":
                self.set_manual_edge_block(e["id"], blocked)

    def get_blocked_edges(self) -> Set[str]:
        if not self.enabled:
            return set()
        return set(self._lidar_blocked.keys()) | set(self._manual_blocked)

    def ingest_lidar_points_agv_frame(
        self,
        agv_points: Iterable[Point],
        *,
        amr_xy: Optional[Point] = None,
        agv_xy: Optional[Point] = None,
        now: Optional[float] = None,
    ) -> bool:
        """Ingest one LiDAR scan already converted to AGV arena frame.

        Returns True iff the set of blocked edges changed.
        """
        t_now = time.time() if now is None else float(now)
        self._last_scan_ts = t_now
        self._scan_count += 1
        before = self.get_blocked_edges()

        edge_hits: Dict[str, List[Point]] = {e["id"]: [] for e in AGV_GRAPH_EDGES}
        outer_stations = (
            AGV_GRAPH_NODES["HOME"],
            AGV_GRAPH_NODES["DE_DO_1"],
            AGV_GRAPH_NODES["DE_DO_2"],
            AGV_GRAPH_NODES["DE_DO_3"],
        )

        finite_points: List[Point] = []
        for px, py in agv_points:
            if not (math.isfinite(px) and math.isfinite(py)):
                continue
            finite_points.append((px, py))
            # 1) Clip exterior wall returns outside arena track envelope
            if (
                px < -ENVELOPE_MARGIN_M
                or px > ARENA_W_M + ENVELOPE_MARGIN_M
                or py < -ENVELOPE_MARGIN_M
                or py > ARENA_H_M + ENVELOPE_MARGIN_M
            ):
                continue
            # 2) Exclude returns on AMR-01 or LINE-01's own chassis
            if amr_xy is not None and math.hypot(px - amr_xy[0], py - amr_xy[1]) <= ROBOT_EXCLUSION_RADIUS_M:
                continue
            if agv_xy is not None and math.hypot(px - agv_xy[0], py - agv_xy[1]) <= ROBOT_EXCLUSION_RADIUS_M:
                continue
            # 3) Ignore returns tucked right behind outer station wall markers
            if any(math.hypot(px - sx, py - sy) <= OUTER_STATION_EXCLUSION_M for sx, sy in outer_stations):
                continue

            for edge in AGV_GRAPH_EDGES:
                if _dist_point_polyline((px, py), edge["polyline"]) <= EDGE_BLOCK_HALF_WIDTH_M:
                    edge_hits[edge["id"]].append((px, py))

        # Fail-safe: empty or severely degraded LiDAR scan (e.g. LD14 USB dropout) must NEVER
        # clear remembered static obstacles.
        scan_valid_for_clear = len(finite_points) >= MIN_VALID_SCAN_POINTS

        display_pts: List[Tuple[float, float]] = []
        for edge in AGV_GRAPH_EDGES:
            eid = edge["id"]
            hits = edge_hits[eid]
            if len(hits) >= MIN_CLUSTER_POINTS:
                self._edge_hit_streak[eid] += 1
                self._edge_clear_streak[eid] = 0
                if self._edge_hit_streak[eid] >= MIN_CONFIRM_SCANS:
                    cx = round(sum(p[0] for p in hits) / len(hits), 3)
                    cy = round(sum(p[1] for p in hits) / len(hits), 3)
                    self._lidar_blocked[eid] = {
                        "edge_id": eid,
                        "source": "LIDAR",
                        "hits": len(hits),
                        "centroid": [cx, cy],
                        "confirmed_at": self._lidar_blocked.get(eid, {}).get("confirmed_at", round(t_now, 2)),
                        "last_seen_at": round(t_now, 2),
                    }
                display_pts.extend(hits[:8])
            else:
                self._edge_hit_streak[eid] = 0
                # Fail-safe auto-clear: require a healthy non-empty scan, neither robot masking
                # the remembered obstacle with its exclusion disk, AND an unobstructed LiDAR ray
                # reaching past the remembered obstacle centroid.
                if eid in self._lidar_blocked:
                    if not scan_valid_for_clear:
                        self._edge_clear_streak[eid] = 0
                        continue
                    meta = self._lidar_blocked[eid]
                    c_xy = tuple(meta["centroid"]) if meta.get("centroid") else _edge_midpoint(edge)
                    agv_masks = agv_xy is not None and (
                        math.hypot(agv_xy[0] - c_xy[0], agv_xy[1] - c_xy[1]) <= CLEAR_ROBOT_MASK_RADIUS_M
                        or _dist_point_polyline(agv_xy, edge["polyline"]) <= CLEAR_EDGE_MASK_RADIUS_M
                    )
                    amr_masks = amr_xy is not None and (
                        math.hypot(amr_xy[0] - c_xy[0], amr_xy[1] - c_xy[1]) <= CLEAR_EDGE_MASK_RADIUS_M
                    )
                    in_range = amr_xy is not None and (
                        math.hypot(amr_xy[0] - c_xy[0], amr_xy[1] - c_xy[1]) <= LIDAR_OBSERVATION_RANGE_M
                    )
                    ray_clear = in_range and _has_clear_ray_past_point(amr_xy, c_xy, finite_points)
                    if ray_clear and not agv_masks and not amr_masks:
                        self._edge_clear_streak[eid] += 1
                        if self._edge_clear_streak[eid] >= CLEAR_SCANS_REQUIRED:
                            self._lidar_blocked.pop(eid, None)
                            self._edge_clear_streak[eid] = 0
                    else:
                        self._edge_clear_streak[eid] = 0

        if display_pts:
            step = max(1, len(display_pts) // MAX_DISPLAY_OBSTACLE_POINTS)
            self._obstacle_points = [
                (round(p[0], 3), round(p[1], 3)) for p in display_pts[::step][:MAX_DISPLAY_OBSTACLE_POINTS]
            ]
        elif not self._lidar_blocked:
            self._obstacle_points.clear()

        return self.get_blocked_edges() != before

    def ingest_ros_scan_points(
        self,
        ros_points: Sequence[Sequence[float]],
        *,
        ros_to_agv: Callable[[float, float], Tuple[float, float, float]],
        amr_xy: Optional[Point] = None,
        agv_xy: Optional[Point] = None,
        now: Optional[float] = None,
    ) -> bool:
        """Transform ROS ``map`` scan points into AGV arena frame and update static obstacle graph."""
        agv_pts: List[Point] = []
        for pt in ros_points:
            if len(pt) < 2:
                continue
            mx, my, _ = ros_to_agv(float(pt[0]), float(pt[1]))
            agv_pts.append((mx, my))
        return self.ingest_lidar_points_agv_frame(agv_pts, amr_xy=amr_xy, agv_xy=agv_xy, now=now)

    def plan_agv_route(self, start_station: str, goal_station: str) -> Dict[str, Any]:
        """Compute shortest clear AGV path around static obstacles on the 8-edge track."""
        src = (start_station or "").strip().upper()
        dst = (goal_station or "").strip().upper()
        blocked = self.get_blocked_edges()

        if src not in AGV_GRAPH_NODES or dst not in AGV_GRAPH_NODES:
            return {
                "reachable": True,
                "detoured": False,
                "path": [dst] if dst in AGV_GRAPH_NODES else [],
                "waypoints": [dst] if dst in AGV_GRAPH_NODES else [],
                "distance_m": 0.0,
                "blocked_edges": sorted(blocked),
                "avoided_edges": [],
            }
        if src == dst:
            return {
                "reachable": True,
                "detoured": False,
                "path": [src],
                "waypoints": [dst],
                "distance_m": 0.0,
                "blocked_edges": sorted(blocked),
                "avoided_edges": [],
            }

        nominal_res = _dijkstra_path(src, dst, set())
        nominal_path = nominal_res[0] if nominal_res else [src, dst]
        nominal_edges = _path_edges(nominal_path)

        # If sharing disabled or no blocked edge intersects the nominal path, use native single-hop GO_TO.
        avoided = [eid for eid in nominal_edges if eid in blocked]
        if not self.enabled or not avoided:
            return {
                "reachable": True,
                "detoured": False,
                "path": nominal_path,
                "waypoints": [dst],
                "distance_m": nominal_res[1] if nominal_res else 0.0,
                "blocked_edges": sorted(blocked),
                "avoided_edges": [],
            }

        alt_res = _dijkstra_path(src, dst, blocked)
        if alt_res is None:
            return {
                "reachable": False,
                "detoured": False,
                "path": [],
                "waypoints": [],
                "distance_m": None,
                "blocked_edges": sorted(blocked),
                "avoided_edges": avoided,
            }

        alt_path, alt_dist = alt_res
        # Send every hop explicitly (e.g. ["DE_DO_2", "DE_DO_1"]) so AGV_Ver2 firmware traverses
        # the exact unobstructed edges instead of cutting back through CENTER.
        return {
            "reachable": True,
            "detoured": True,
            "path": alt_path,
            "waypoints": alt_path[1:],
            "distance_m": alt_dist,
            "blocked_edges": sorted(blocked),
            "avoided_edges": avoided,
        }

    def get_snapshot(self) -> Dict[str, Any]:
        blocked = self.get_blocked_edges()
        edges_out: List[Dict[str, Any]] = []
        for e in AGV_GRAPH_EDGES:
            eid = e["id"]
            is_manual = eid in self._manual_blocked
            lidar_meta = self._lidar_blocked.get(eid)
            is_blocked = self.enabled and (is_manual or lidar_meta is not None)
            source = "MANUAL" if is_manual else ("LIDAR" if lidar_meta is not None else None)
            edges_out.append({
                "id": eid,
                "a": e["a"],
                "b": e["b"],
                "kind": e["kind"],
                "weight_m": e["weight_m"],
                "blocked": is_blocked,
                "source": source if is_blocked else None,
                "hits": int(lidar_meta.get("hits", 0)) if lidar_meta else 0,
                "centroid": lidar_meta.get("centroid") if lidar_meta else None,
            })
        return {
            "enabled": self.enabled,
            "blocked_edge_ids": sorted(blocked),
            "blocked_count": len(blocked),
            "edges": edges_out,
            "obstacle_points": [[p[0], p[1]] for p in self._obstacle_points],
            "scan_count": self._scan_count,
            "last_scan_ts": round(self._last_scan_ts, 2) if self._last_scan_ts > 0.0 else None,
        }
