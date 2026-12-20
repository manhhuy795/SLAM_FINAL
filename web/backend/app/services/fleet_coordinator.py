"""
4-Layer Multi-Robot Fleet Coordinator & Collision Avoidance (AMR_01 <-> AGV_Ver2)
running natively inside F:/SLAM_KLTN_FINAL FastAPI Backend (:8000).

Layers:
  1. Bidirectional Station Lock (blocks/queues destination conflicts both ways)
  2. Bidirectional CENTER (+) Intersection Mutex (R = 0.35 m, with deadlock prevention)
  3. Dynamic Proximity Guard:
     - 0.35 s sliding-window closing velocity filter (> 0.05 m/s)
     - AMR yields (CANCEL) at <= 0.46 m (closing) or <= 0.40 m
     - AGV emergency brake (STOP) at <= 0.40 m (AMR stopped) or <= 0.36 m (immediate)
     - Auto-Resume AMR at >= 0.54 m (or AGV parked elsewhere > 0.35 m) & LiDAR > 0.17 m
     - Watchdog (> 5.0 s): keeps AMR safely stopped if AGV drops offline while yielding
  4. Local Robot Protection (Nav2 costmap + LiDAR 360 + dual-robot E-STOP)

Parallel operation: LINE-01 follows its line and cannot steer, so it has right of way and is never
queued behind AMR-01's movement. AMR-01 is routed around the stretch of line LINE-01 still has to
drive (``fleet_routing``): it detours through the free corner pockets, or waits just clear of the
line until LINE-01 has passed, instead of waiting for its turn at a station.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from app.services.agv_iot_protocol import evaluate_battery_pct
from app.services.fleet_routing import (
    EXIT_CODE,
    HOLD_CODE,
    LANE_CLEAR_M,
    _dist_point_segment,
    agv_corridor,
    dist_to_corridor,
    leg_conflicts,
    plan_amr_route,
)
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state
from app.services.shared_lidar_map import SharedLidarObstacleMap


# Calibrated 5-station coordinates on AMR_01 ROS 2 `map` frame (2026-12-20, post LIDAR_FIX=-1.7 deg;
# matches physical '+' tape centers with <= 1.15 cm affine residual against AGV_CANONICAL_STATIONS)
AMR_STATION_COORDS: Dict[str, Dict[str, float]] = {
    "HOME": {"x": 0.06, "y": -0.04, "yaw": 0.0},
    "CENTER": {"x": 0.91, "y": -0.09, "yaw": 0.0},
    "DE_DO_1": {"x": 1.78, "y": -0.12, "yaw": 0.0},
    "DE_DO_2": {"x": 0.99, "y": 0.69, "yaw": 1.57},
    "DE_DO_3": {"x": 0.87, "y": -0.87, "yaw": -1.57},
}

# Standby parking spot for AMR-01 when LINE-01 is occupying HOME during 2-robot ops.
# AGV arena ~(0.18, 0.24), in the free HOME/DE_DO_2 quadrant of the "+" track:
#   0.60 m from LINE-01 at HOME and at DE_DO_2 (clear of the 0.54 m resume ring),
#   >= 0.55 m from both track arms (LINE-01 passing by never enters the 0.46 m yield ring),
#   28.2 cm from nearest static wall on warehouse_arena.pgm.
AMR_HOME_STANDBY_COORDS: Dict[str, float] = {"x": 0.36, "y": 0.53, "yaw": 0.0}

# Canonical 5-station coordinates on AGV_Ver2 1.455m x 1.625m arena frame
AGV_CANONICAL_STATIONS: Dict[str, Tuple[float, float]] = {
    "HOME": (0.728, 0.000),
    "CENTER": (0.728, 0.812),
    "DE_DO_1": (0.728, 1.625),
    "DE_DO_2": (0.000, 0.812),
    "DE_DO_3": (1.455, 0.812),
}

# 5-point least-squares 2D Affine transform: AMR ROS `map` -> AGV arena coordinates
# Residuals across all 5 stations: HOME 0.62 cm, CENTER 1.15 cm, DE_DO_1 0.64 cm, DE_DO_2 0.89 cm, DE_DO_3 0.88 cm.
AMR_TO_AGV_MAP_X = (-0.04325, -0.92927, 0.68776)
AMR_TO_AGV_MAP_Y = (0.94122, -0.07237, -0.06183)
AMR_TO_AGV_YAW_OFFSET_DEG = 92.6

WATCHDOG_TIMEOUT_SEC = 5.0
PROXIMITY_YIELD_M = 0.46
PROXIMITY_CRITICAL_M = 0.40
PROXIMITY_RESUME_M = 0.54
PROXIMITY_AGV_STOP_M = 0.40
PROXIMITY_AGV_IMMEDIATE_STOP_M = 0.36
# Early brake when AMR-01 is still physically inside LINE-01's lane ahead: head-on contact is
# ~0.36 m, real ESP32 telemetry + braking coast at 0.26-0.30 m/s is ~0.15-0.18 m, and AMR-01's
# _maybe_depart at DE_DO_1 can reverse ~10 cm down the line. Braking at <= 0.72 m stops LINE-01
# cleanly at ~0.44-0.52 m without touching bumpers or cancelling AMR-01's EXIT leg.
PROXIMITY_AGV_LANE_STOP_M = 0.72
# Outer-perimeter curves (e.g. DE_DO_3 -> DE_DO_1) are shorter (1.09 m chord) and AGV_Ver2's
# GO_TO resume only preserves progress within <= 0.35 m of the start station before the R=0.17 m
# corner arc (stopping past the curve causes GO_TO resume to spin back to start heading & lose the
# line, and corner dead-reckoning can lag ~0.35 m). Braking at <= 1.05 m holds LINE-01 on the
# initial straight segment (~0.15-0.30 m past start, <= 0.35 m) until AMR-01 clears the target lane.
PROXIMITY_AGV_CURVE_STOP_M = 1.05
# Physical lane half-width for braking & station-release checks: side-by-side contact is ~0.28 m
# (AMR 0.135 m + LINE-01 0.145 m). Keeping 0.42 m (+14 cm margin, combined with canonical '+'
# line snapping in agv_corridor) prevents false mid-leg LINE-01 stops when AMR-01 wobbles +-12 cm
# inside the 0.547 m side bypass corridor while preserving full 0.37+ m diagonal braking safety.
AGV_LANE_BLOCK_HALF_WIDTH_M = 0.42
CLOSING_SPEED_THRESHOLD_MPS = 0.05
CLOSING_WINDOW_SEC = 0.35
RESUME_MIN_OBSTACLE_M = 0.17
ESCAPE_MIN_DIST_M = 0.30  # above 0.28 m side-contact floor before bypassing LiDAR gate in lane-escape
CENTER_MUTEX_RADIUS_M = 0.35


def amr_to_map_coords(x: float, y: float, yaw_deg: float = 0.0) -> Tuple[float, float, float]:
    mx = AMR_TO_AGV_MAP_X[0] * x + AMR_TO_AGV_MAP_X[1] * y + AMR_TO_AGV_MAP_X[2]
    my = AMR_TO_AGV_MAP_Y[0] * x + AMR_TO_AGV_MAP_Y[1] * y + AMR_TO_AGV_MAP_Y[2]
    myaw = (yaw_deg + AMR_TO_AGV_YAW_OFFSET_DEG) % 360.0
    return round(mx, 3), round(my, 3), round(myaw, 1)


def agv_to_amr_map_coords(mx: float, my: float, yaw_deg: float = 90.0) -> Tuple[float, float, float]:
    """Inverse 2D affine transform: AGV arena (m, deg) -> AMR ROS `map` (m, rad)."""
    a11, a12, b1 = AMR_TO_AGV_MAP_X
    a21, a22, b2 = AMR_TO_AGV_MAP_Y
    det = a11 * a22 - a12 * a21
    dx = float(mx) - b1
    dy = float(my) - b2
    rx = (a22 * dx - a12 * dy) / det
    ry = (-a21 * dx + a11 * dy) / det
    ryaw = math.radians(float(yaw_deg) - AMR_TO_AGV_YAW_OFFSET_DEG)
    return round(rx, 3), round(ry, 3), round(ryaw, 4)


def _infer_nearest_amr_station(x: float, y: float, threshold_m: float = 0.22) -> str:
    best_name = ""
    best_dist = threshold_m
    for name, pos in AMR_STATION_COORDS.items():
        d = math.hypot(x - pos["x"], y - pos["y"])
        if d <= best_dist:
            best_dist = d
            best_name = name
    return best_name


AGV_STOPPED_STATES = frozenset({
    "IDLE",
    "STOPPED",
    "AT_STATION",
    "UNLOADING",
    "OFFLINE",
    "EMERGENCY_STOP",
    "GAP_TIMEOUT_STOP",
    "LOST_LINE_STOP",
    "PAUSED_TRANSIT",
    "PAUSED_LOOP",
    "CALIBRATING_GYRO",
    "OTA_UPDATING",
})
AGV_FAULT_STATES = frozenset({
    "GAP_TIMEOUT_STOP",
    "LOST_LINE_STOP",
    "LOST_LINE",
    "LINE_LOST",
    "OFF_LINE",
    "FAULT",
    "ERROR",
})
# AGV_Ver2 uses DEAD_RECKONING_BRIDGE routinely (~0.1-1.5 s) across tape seams, glare, and gaps.
# Only treat it as a true off-line fault when it lasts continuously >= 3.5 s OR drifts > 0.35 m
# off both arms of the '+' track (or firmware itself latches GAP_TIMEOUT_STOP / LOST_LINE_STOP).
AGV_DEAD_RECKONING_FAULT_SEC = 3.5
AGV_OFF_TRACK_MARGIN_M = 0.35


def _is_agv_physically_off_track(x: float, y: float) -> bool:
    """True when LINE-01's (x, y) is > 0.35 m off the full WAREHOUSE_ROUNDED_1455_1625 track.

    The real arena tape has BOTH the inner '+' cross AND the outer rounded rectangle perimeter
    (0..1.455 x 0..1.625, used for adjacent station legs such as DE_DO_3 -> DE_DO_1).
    """
    p = (x, y)
    w, h = 1.455, 1.625
    segments = (
        (AGV_CANONICAL_STATIONS["HOME"], AGV_CANONICAL_STATIONS["DE_DO_1"]),
        (AGV_CANONICAL_STATIONS["DE_DO_2"], AGV_CANONICAL_STATIONS["DE_DO_3"]),
        ((0.0, 0.0), (w, 0.0)),
        ((w, 0.0), (w, h)),
        ((w, h), (0.0, h)),
        ((0.0, h), (0.0, 0.0)),
    )
    return min(_dist_point_segment(p, a, b) for a, b in segments) > AGV_OFF_TRACK_MARGIN_M


class FleetCoordinator:
    """Central 4-layer collision avoidance coordinator for AMR_01 + AGV_Ver2 on FINAL backend."""

    def __init__(self, nav_state=navigation_state, current_ros_state=ros_state):
        self.navigation_state = nav_state
        self.ros_state = current_ros_state
        self._lock = threading.RLock()
        self.reset()
        if hasattr(self.navigation_state, "set_estop_checker"):
            self.navigation_state.set_estop_checker(self.is_estop_active)

    def is_estop_active(self) -> bool:
        """Authoritative latch check used by NavigationState and hardware/AGV routes."""
        return bool(self._estop_state.get("active"))

    def reset(self) -> None:
        with self._lock:
            self.proximity_guard_enabled: bool = True
            self.agv_id: str = "AGV_Ver2"
            self.amr_id: str = "AMR-01"

            # AGV_Ver2 live state
            self.agv_last_seen: float = 0.0
            self.agv_telemetry: Dict[str, Any] = {}
            self.agv_target_station: str = ""
            self.pending_agv_command: Optional[Dict[str, Any]] = None
            self.queued_agv_command: Optional[Dict[str, Any]] = None
            self.agv_detour_route: Optional[Dict[str, Any]] = None
            self.shared_map: SharedLidarObstacleMap = SharedLidarObstacleMap()
            self._agv_cmd_seq: int = 0
            self._last_agv_ack_id: int = 0
            self._unacked_stop_cmd_id: int = 0
            self._estop_state: Dict[str, Any] = {
                "active": False,
                "requested_at": None,
                "agv_cmd_id": None,
                "amr_cancel_requested": False,
            }

            # AMR_01 fleet coordination state
            self.queued_amr_command: Optional[Dict[str, Any]] = None
            self.yielding_for_agv: bool = False
            self.yield_resume_station: str = ""
            self._last_agv_stop_ts: float = 0.0
            self._last_agv_resume_ts: float = 0.0
            self._agv_proximity_stopped_at: float = 0.0
            self._agv_resume_station: str = ""
            self._agv_dr_since: float = 0.0
            self._prev_peer_dist: Optional[float] = None
            self._dist_history: List[Tuple[float, float]] = []
            # AMR-01 lane-aware route: {"goal", "legs": [{"code", "x", "y"}], "hold", "sig",
            # "active_code", "cancel_sent"} (AGV arena frame)
            self.amr_route: Optional[Dict[str, Any]] = None

    # ------------------------------------------------------------------
    # Live summaries
    # ------------------------------------------------------------------
    def is_agv_connected(self, now: Optional[float] = None) -> bool:
        t_now = time.time() if now is None else now
        return bool(self.agv_last_seen > 0.0 and (t_now - self.agv_last_seen) <= WATCHDOG_TIMEOUT_SEC)

    def get_agv_summary(self, now: Optional[float] = None) -> Dict[str, Any]:
        t_now = time.time() if now is None else now
        connected = self.is_agv_connected(t_now)
        t = dict(self.agv_telemetry)
        state = str(t.get("state", "IDLE" if connected else "OFFLINE") or "OFFLINE").upper()
        station = str(t.get("station", "") or "").strip().upper()
        target_station = str(t.get("target_station") or self.agv_target_station or "").strip().upper()

        agv_x = float(t.get("x", 0.0) or 0.0)
        agv_y = float(t.get("y", 0.0) or 0.0)
        if connected and state in ("AT_STATION", "UNLOADING") and station in AGV_CANONICAL_STATIONS:
            agv_x, agv_y = AGV_CANONICAL_STATIONS[station]

        dr_sustained = (
            state.startswith("DEAD_RECKONING")
            and self._agv_dr_since > 0.0
            and (t_now - self._agv_dr_since) >= AGV_DEAD_RECKONING_FAULT_SEC
        )
        dr_off_track = state.startswith("DEAD_RECKONING") and _is_agv_physically_off_track(agv_x, agv_y)
        agv_off_line = connected and (state in AGV_FAULT_STATES or dr_sustained or dr_off_track)
        agv_moving = connected and state not in AGV_STOPPED_STATES
        if connected and state in ("AT_STATION", "UNLOADING") and station == target_station:
            self.agv_target_station = ""
            target_station = ""

        occupied: List[str] = []
        if connected:
            if station in AMR_STATION_COORDS:
                still_at_station = True
                if agv_moving and station in AGV_CANONICAL_STATIONS and (agv_x != 0.0 or agv_y != 0.0):
                    sx, sy = AGV_CANONICAL_STATIONS[station]
                    still_at_station = math.hypot(agv_x - sx, agv_y - sy) <= 0.30
                if still_at_station:
                    occupied.append(station)
            if target_station in AMR_STATION_COORDS and target_station not in occupied:
                occupied.append(target_station)

        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        in_center = bool(
            connected
            and (
                math.hypot(agv_x - cx, agv_y - cy) <= CENTER_MUTEX_RADIUS_M
                or (agv_moving and target_station == "CENTER")
            )
        )

        voltage = round(float(t.get("voltage", 0.0) or 0.0), 2)
        battery_pct = evaluate_battery_pct(
            voltage,
            bat_cells=t.get("bat_cells"),
            explicit_pct=t.get("battery_pct"),
        )
        agv_yaw = float(t.get("yaw", 90.0) if t.get("yaw") is not None else 90.0)
        amr_map_x, amr_map_y, amr_map_yaw = agv_to_amr_map_coords(agv_x, agv_y, agv_yaw)

        return {
            "robot_id": str(t.get("robot_id") or self.agv_id),
            "connected": connected,
            "state": state if connected else "OFFLINE",
            "moving": agv_moving,
            "off_line": agv_off_line,
            "in_center": in_center,
            "station": station if connected else "",
            "target_station": target_station if connected else "",
            "leg": str(t.get("leg", "") or "") if connected else "",
            "occupied_stations": occupied,
            "x": round(agv_x, 3),
            "y": round(agv_y, 3),
            "yaw": round(agv_yaw, 1),
            "amr_map_x": amr_map_x,
            "amr_map_y": amr_map_y,
            "amr_map_yaw": amr_map_yaw,
            "speed": round(float(t.get("speed", 0.0) or 0.0), 1),
            "voltage": voltage,
            "current": round(float(t.get("current", 0.0) or 0.0), 3),
            "power": round(float(t.get("power", 0.0) or 0.0), 2),
            "energy_mah": round(float(t.get("energy_mah", 0.0) or 0.0), 1),
            "battery_pct": battery_pct,
            "fw_ver": str(t.get("fw_ver", "") or ""),
        }

    def get_amr_summary(self) -> Dict[str, Any]:
        ros_st = self.ros_state.get_status()
        pose = self.ros_state.get_pose()
        nav = self.navigation_state.get_status()
        amr_robot_id = int((pose or {}).get("robot_id") or 1)
        hw = self.ros_state.get_amr_telemetry(amr_robot_id, "HARDWARE")

        connected = bool(ros_st.get("bridge_online"))
        raw_x = float((pose or {}).get("x", 0.0) or 0.0)
        raw_y = float((pose or {}).get("y", 0.0) or 0.0)
        raw_yaw_deg = math.degrees(float((pose or {}).get("yaw", 0.0) or 0.0))
        map_x, map_y, map_yaw_deg = amr_to_map_coords(raw_x, raw_y, raw_yaw_deg)

        nav_state = str(nav.get("state", "IDLE") or "IDLE").upper() if connected else "OFFLINE"
        goal = nav.get("goal") or {}
        goal_loc = goal.get("location") or {}
        nav_goal_code = str(goal_loc.get("code", "") or "").strip().upper()
        target_st = nav_goal_code
        route = self.amr_route
        if route and connected:
            target_st = route["goal"]  # via / wait legs report the station AMR-01 is heading for
        cur_st = _infer_nearest_amr_station(raw_x, raw_y) if connected and pose is not None else ""

        hw_odom = (hw or {}).get("odometry") or {}
        hw_diag = (hw or {}).get("diagnostics") or {}
        linear_mps = float(
            hw_odom.get("linear_mps", (hw or {}).get("linear_velocity_mps", 0.0)) or 0.0
        )
        estop_active = bool(
            hw_diag.get("emergency_stop", (hw or {}).get("emergency_stop", False))
        )
        nearest_obs = ros_st.get("nearest_obstacle_m")

        occupied: List[str] = []
        if connected:
            if cur_st in AMR_STATION_COORDS:
                occupied.append(cur_st)
            heading = nav_state in ("SENDING", "NAVIGATING") or route is not None
            if heading and target_st in AMR_STATION_COORDS and target_st not in occupied:
                occupied.append(target_st)

        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        in_center = bool(
            connected
            and not self.yielding_for_agv
            and (
                math.hypot(map_x - cx, map_y - cy) <= CENTER_MUTEX_RADIUS_M
                or cur_st == "CENTER"
                or (nav_state in ("SENDING", "NAVIGATING") and nav_goal_code == "CENTER")
            )
        )

        return {
            "robot_id": self.amr_id,
            "connected": connected,
            "nav2_online": bool(ros_st.get("nav2_online")),
            "lidar_online": ros_st.get("lidar_online"),
            "lidar_status": ros_st.get("lidar_status"),
            "nav_state": nav_state,
            "estop_active": estop_active,
            "linear_mps": round(linear_mps, 3),
            "station": cur_st,
            "target_station": target_st,
            "nav_goal_code": nav_goal_code,
            "nav_command_id": nav.get("command_id"),
            "nav_cancel_requested": bool(nav.get("cancel_requested")),
            "route_active": route is not None,
            "occupied_stations": occupied,
            "in_center": in_center,
            "x": round(raw_x, 3),
            "y": round(raw_y, 3),
            "yaw_deg": round(raw_yaw_deg, 1),
            "map_x": map_x,
            "map_y": map_y,
            "map_yaw_deg": map_yaw_deg,
            "nearest_obstacle_m": nearest_obs,
        }

    # ------------------------------------------------------------------
    # Internal safety engine (Layer 3 + Queued Auto-Dispatch)
    # ------------------------------------------------------------------
    def _clear_yield_and_queue(self) -> None:
        self.queued_amr_command = None
        self.yielding_for_agv = False
        self.yield_resume_station = ""
        self.amr_route = None

    def note_external_agv_cmd_id(self, cmd_id: int) -> None:
        """Keep command sequence monotonic when commands are queued via /api/agv/*/command."""
        with self._lock:
            cid = int(cmd_id or 0)
            if 0 < cid < 2_000_000_000 and cid > self._agv_cmd_seq:
                self._agv_cmd_seq = cid

    def _queue_agv_cmd(
        self,
        cmd: str,
        station: str = "",
        reason: str = "",
        *,
        allow_override_stop: bool = False,
    ) -> Dict[str, Any]:
        # Protect an unconsumed emergency STOP (or latched fleet E-STOP) from being silently
        # overwritten by any non-STOP command before LINE-01 acknowledges STOP or E-STOP is released.
        pending = self.pending_agv_command
        is_stop = str(cmd or "").strip().upper() == "STOP"
        if not is_stop and not allow_override_stop:
            if self._estop_state.get("active"):
                if pending is not None and str(pending.get("cmd", "")).strip().upper() == "STOP":
                    return pending
                return self._queue_agv_cmd("STOP", reason="fleet_estop_latched")
            if (
                pending is not None
                and str(pending.get("cmd", "")).strip().upper() == "STOP"
                and int(pending.get("cmd_id", 0) or 0) > self._last_agv_ack_id
            ):
                agv_state = str(self.agv_telemetry.get("state", "IDLE") or "IDLE").upper()
                pending_reason = str(pending.get("reason", "") or "").lower()
                if (
                    "estop" in pending_reason
                    or (self.is_agv_connected() and agv_state not in AGV_STOPPED_STATES)
                ):
                    return pending

        # Keep cmd_id strictly within signed 32-bit int range for ESP32-S3 firmware
        # (net_telemetry.cpp parses cmd_id into `int` and accepts incomingId > lastAckId or incomingId == 1).
        self._agv_cmd_seq += 1
        if self._agv_cmd_seq >= 2_000_000_000:
            self._agv_cmd_seq = 1
        pkt = {
            "cmd_id": self._agv_cmd_seq,
            "cmd": cmd,
            "station": station,
            "route": "",
            "reason": reason,
            "ts": round(time.time(), 3),
        }
        if is_stop:
            pkt["priority"] = "EMERGENCY"
            self._unacked_stop_cmd_id = self._agv_cmd_seq
        self.pending_agv_command = pkt
        return pkt

    @staticmethod
    def _amr_goal_clearance_to_agv(station: str, agv: Dict[str, Any]) -> Optional[float]:
        """Distance (AGV arena frame) between AMR-01's goal station and LINE-01's current position."""
        st = (station or "").strip().upper()
        coords = AMR_HOME_STANDBY_COORDS if st == "HOME_STANDBY" else AMR_STATION_COORDS.get(st)
        if not coords:
            return None
        gx, gy, _ = amr_to_map_coords(coords["x"], coords["y"])
        return math.hypot(gx - float(agv.get("x", 0.0)), gy - float(agv.get("y", 0.0)))

    # ------------------------------------------------------------------
    # Lane-aware AMR-01 routing (parallel operation, LINE-01 has right of way)
    # ------------------------------------------------------------------
    def _agv_corridor_now(
        self,
        agv: Dict[str, Any],
        amr: Optional[Dict[str, Any]] = None,
        goal: Optional[str] = None,
    ) -> List[Tuple[float, float]]:
        """Stretch of line LINE-01 still has to drive (or a parked-AGV bubble when passing by)."""
        if not agv["connected"]:
            return []
        agv_xy = (float(agv["x"]), float(agv["y"]))
        tgt = agv["target_station"] or (
            self._agv_resume_station if self._agv_proximity_stopped_at > 0.0 else ""
        )
        if tgt in AGV_CANONICAL_STATIONS:
            corridor = agv_corridor(
                agv_xy,
                AGV_CANONICAL_STATIONS[tgt],
                AGV_CANONICAL_STATIONS["CENTER"],
            )
            if corridor:
                return corridor
        # LINE-01 parked (or within 3 cm of finishing its leg so agv_corridor returned []):
        # treat LINE-01's spot as a 1-point bubble so AMR-01 never sees LINE-01 "vanish" for one
        # tick right before stopping and lunge straight into the 0.40 m critical ring.
        if amr is not None and goal is not None and (goal in AMR_STATION_COORDS or goal == "HOME_STANDBY"):
            gx, gy = self._goal_xy(goal)
            start_to_agv = math.hypot(float(amr["map_x"]) - agv_xy[0], float(amr["map_y"]) - agv_xy[1])
            goal_to_agv = math.hypot(gx - agv_xy[0], gy - agv_xy[1])
            if start_to_agv >= 0.25 and goal_to_agv >= LANE_CLEAR_M:
                return [agv_xy]
        return []

    def _corridor_sig(self, agv: Dict[str, Any]) -> Tuple[str, str, bool]:
        if not agv["connected"]:
            return ("", "", False)
        tgt = agv["target_station"] or (
            self._agv_resume_station if self._agv_proximity_stopped_at > 0.0 else ""
        )
        return (tgt, agv["station"], bool(agv["moving"]))

    @staticmethod
    def _goal_xy(code: str) -> Tuple[float, float]:
        coords = AMR_HOME_STANDBY_COORDS if code == "HOME_STANDBY" else AMR_STATION_COORDS[code]
        gx, gy, _ = amr_to_map_coords(coords["x"], coords["y"])
        return gx, gy

    def _plan_route(self, goal: str, amr: Dict[str, Any], agv: Dict[str, Any]) -> Dict[str, Any]:
        plan = plan_amr_route(
            (float(amr["map_x"]), float(amr["map_y"])),
            goal,
            self._goal_xy(goal),
            self._agv_corridor_now(agv, amr=amr, goal=goal),
        )
        return {
            "goal": goal,
            "legs": [{"code": c, "x": round(p[0], 3), "y": round(p[1], 3)} for c, p in plan["legs"]],
            "hold": bool(plan["hold"]),
            "sig": self._corridor_sig(agv),
            "active_code": None,
            "active_command_id": None,
            "cancel_sent": False,
        }

    @staticmethod
    def _route_matches_nav(route: Dict[str, Any], amr: Dict[str, Any]) -> bool:
        """True iff Nav2's reported status belongs to the exact command_id this route sent."""
        if not route.get("active_code") or amr["nav_goal_code"] != route["active_code"]:
            return False
        active_cmd = route.get("active_command_id")
        return active_cmd is None or amr.get("nav_command_id") == active_cmd

    def _send_leg(self, route: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        leg = route["legs"][0]
        code = leg["code"]
        if code == route["goal"]:
            return self._dispatch_amr_nav_goal(code)
        mx, my, _ = agv_to_amr_map_coords(leg["x"], leg["y"])
        # face the next leg so AMR-01 does not spin on the via point
        nxt = route["legs"][1] if len(route["legs"]) > 1 else None
        nx, ny = self._goal_xy(route["goal"]) if nxt is None else (nxt["x"], nxt["y"])
        tx, ty, _ = agv_to_amr_map_coords(nx, ny)
        yaw = math.atan2(ty - my, tx - mx) if math.hypot(tx - mx, ty - my) > 0.05 else 0.0
        name = "Điểm chờ cạnh line" if code == HOLD_CODE else "Điểm né line"
        try:
            return self.navigation_state.create_goal(
                round(mx, 3), round(my, 3), round(yaw, 3),
                location={"id": None, "code": code, "name": name},
            )
        except ValueError:
            return None

    def _drive_route(self, amr: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """Send the route's next leg to Nav2 once it is free (cancelling a superseded leg first)."""
        route = self.amr_route
        if route is None or self.yielding_for_agv:
            return None
        nav_state = amr["nav_state"]
        if nav_state in ("SENDING", "NAVIGATING"):
            current = route["legs"][0]["code"] if route["legs"] else None
            if self._route_matches_nav(route, amr) and route["active_code"] == current:
                return None  # driving the right leg
            if amr["nav_cancel_requested"]:
                # a cancel (yield or an earlier re-plan) is already on its way to the bridge: a
                # second one makes NavigationState force-clear the goal locally while the robot is
                # still driving it, and the bridge then drops the next goal (stuck in SENDING)
                return None
            if not route["cancel_sent"]:
                route["cancel_sent"] = True
                try:
                    return self.navigation_state.create_cancel(force_clear=False)
                except ValueError:
                    return None
            return None
        route["cancel_sent"] = False
        if not route["legs"] or route["active_code"] == route["legs"][0]["code"]:
            return None  # waiting where it is, or leg already done and awaiting re-plan
        status = self._send_leg(route)
        if status is not None:
            route["active_code"] = route["legs"][0]["code"]
            route["active_command_id"] = status.get("command_id")
        return status

    def _start_amr_route(self, goal: str, amr: Dict[str, Any], agv: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        self.amr_route = self._plan_route(goal, amr, agv)
        return self._drive_route(amr)

    def _update_route(self, amr: Dict[str, Any], agv: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """Advance / re-plan AMR-01's route as LINE-01 moves. Called every safety tick."""
        route = self.amr_route
        if route is None or self.yielding_for_agv:
            return None
        nav_state, nav_code = amr["nav_state"], amr["nav_goal_code"]
        if self._route_matches_nav(route, amr) and not route["cancel_sent"]:
            if nav_state in ("FAILED", "CANCELLED", "REJECTED"):
                self.amr_route = None  # Nav2 gave up or the operator cancelled: stop managing it
                return None
            if nav_state == "SUCCEEDED":
                if nav_code == route["goal"]:
                    self.amr_route = None
                    return None
                if nav_code == HOLD_CODE:
                    route["legs"] = []  # at the wait point beside the line: wait for a clear route
                    route["active_code"] = None
                    route["active_command_id"] = None
                    return None
                route["legs"] = route["legs"][1:]
                route["active_code"] = None
                route["active_command_id"] = None
                self.amr_route = route = self._plan_route(route["goal"], amr, agv)
                return self._drive_route(amr)
        replanned_now = False
        if route["hold"] or route["sig"] != self._corridor_sig(agv):
            fresh = self._plan_route(route["goal"], amr, agv)
            replanned_now = True
            waiting_safely = (
                route["hold"]
                and not route["legs"]
                and fresh["hold"]
                and nav_state not in ("SENDING", "NAVIGATING")
                and dist_to_corridor(
                    (float(amr["map_x"]), float(amr["map_y"])),
                    self._agv_corridor_now(agv, amr=amr, goal=route["goal"]),
                )
                >= LANE_CLEAR_M
            )
            if waiting_safely:
                # already parked clear of the line: stay put until a clear route opens, rather than
                # creeping after a wait point that moves as LINE-01 drives on
                route["sig"] = fresh["sig"]
                route["legs"] = []
                return None
            # Do not cancel an in-flight HOLD or EXIT goal just because AMR-01 entered HOLD_STAY_M
            # (12 cm) or just crossed the 0.45 m band edge while finishing its 0.50 m exit buffer.
            finishing_hold_or_exit = (
                nav_state in ("SENDING", "NAVIGATING")
                and route["active_code"] in (HOLD_CODE, EXIT_CODE)
                and fresh["hold"]
                and (not fresh["legs"] or fresh["legs"][0]["code"] == route["active_code"])
            )
            if finishing_hold_or_exit:
                route["sig"] = fresh["sig"]
                return None
            # Keep an already-running VIA_* / HOLD / EXIT leg whenever its target stays clear of
            # the updated corridor and the robot is not being pulled across LINE-01's physical
            # lane: prevents cancelling VIA_DE1_DE3 10 cm before arrival when LINE-01 starts
            # moving, and prevents bouncing VIA_HOME_DE3 -> VIA_DE1_DE3 -> VIA_HOME_DE3 on a 2 cm
            # lateral wobble in the side bypass corridor.
            fresh_corridor = self._agv_corridor_now(agv, amr=amr, goal=route["goal"])
            if (
                nav_state in ("SENDING", "NAVIGATING")
                and bool(fresh_corridor)
                and route["legs"]
                and route["legs"][0]["code"] != route["goal"]
                and route["active_code"] == route["legs"][0]["code"]
                and dist_to_corridor((route["legs"][0]["x"], route["legs"][0]["y"]), fresh_corridor) >= LANE_CLEAR_M
            ):
                amr_xy = (float(amr["map_x"]), float(amr["map_y"]))
                leg_xy = (route["legs"][0]["x"], route["legs"][0]["y"])
                amr_d = dist_to_corridor(amr_xy, fresh_corridor)
                seg_safe = all(
                    dist_to_corridor(
                        (
                            amr_xy[0] + (leg_xy[0] - amr_xy[0]) * (k / 10.0),
                            amr_xy[1] + (leg_xy[1] - amr_xy[1]) * (k / 10.0),
                        ),
                        fresh_corridor,
                    )
                    >= AGV_LANE_BLOCK_HALF_WIDTH_M
                    for k in range(11)
                )
                if (
                    (amr_d < LANE_CLEAR_M and self._driving_out_of_line(amr, fresh_corridor))
                    or (seg_safe and fresh["hold"])
                ):
                    route["sig"] = fresh["sig"]
                    return None
            if route["legs"] and fresh["legs"]:
                same_code = fresh["legs"][0]["code"] == route["legs"][0]["code"]
                same_spot = (
                    route["legs"][0]["code"] != route["goal"]
                    and fresh["legs"][0]["code"] != route["goal"]
                    and math.hypot(
                        fresh["legs"][0]["x"] - route["legs"][0]["x"],
                        fresh["legs"][0]["y"] - route["legs"][0]["y"],
                    )
                    <= 0.15
                )
                if same_code or same_spot:
                    if same_spot and not same_code:
                        fresh["legs"][0] = dict(route["legs"][0])
                    fresh["active_code"] = route["active_code"]  # same next leg: keep driving it
                    fresh["active_command_id"] = route.get("active_command_id")
                    fresh["cancel_sent"] = route["cancel_sent"]
            if (
                nav_state in ("SENDING", "NAVIGATING")
                and route["cancel_sent"]
                and fresh["active_code"] is None
            ):
                # Preserve pending cancel flag across re-plans while Nav2 is still cancelling the old leg.
                fresh["cancel_sent"] = True
            self.amr_route = route = fresh
        if (
            not replanned_now
            and nav_state not in ("SENDING", "NAVIGATING")
            and route["active_code"] is None
            and route["legs"]
        ):
            # AMR-01 may have travelled 15-30 cm (or reached the old via point) during cancel latency;
            # always re-plan from its actual current pose right before dispatching the next leg.
            self.amr_route = route = self._plan_route(route["goal"], amr, agv)
        return self._drive_route(amr)

    def _driving_out_of_line(
        self, amr: Dict[str, Any], corridor: List[Tuple[float, float]], agv_stopped: bool = False
    ) -> bool:
        """AMR-01's current Nav2 leg is a route leg that takes it straight out of LINE-01's way."""
        route = self.amr_route
        if not route or not route["legs"] or route["active_code"] is None:
            return False
        leg = route["legs"][0]
        if not self._route_matches_nav(route, amr) or leg["code"] != route["active_code"]:
            return False
        leg_xy = (leg["x"], leg["y"])
        if agv_stopped and leg["code"] == EXIT_CODE and dist_to_corridor(leg_xy, corridor) >= LANE_CLEAR_M:
            return True
        start = (float(amr["map_x"]), float(amr["map_y"]))
        return not leg_conflicts(start, leg_xy, corridor, exit_ok=True)

    def _amr_leaving_station(self, amr: Dict[str, Any], station: str) -> bool:
        """AMR-01 sits on ``station`` but is healthy and already tasked elsewhere (route/queue/Nav2)."""
        if amr["station"] != station or not amr["nav2_online"] or amr["estop_active"]:
            return False
        if (
            self.amr_route is not None
            and self.amr_route["goal"] != station
            and (bool(self.amr_route["legs"]) or amr["nav_state"] in ("SENDING", "NAVIGATING"))
        ):
            return True
        queued = (self.queued_amr_command or {}).get("station")
        if queued and queued != station:
            return True
        return amr["nav_state"] in ("SENDING", "NAVIGATING") and amr["target_station"] not in ("", station)

    @staticmethod
    def _is_outer_curve_corridor(corridor: List[Tuple[float, float]]) -> bool:
        """True iff LINE-01's remaining corridor rounds one of the 4 outer perimeter corners."""
        if len(corridor) != 3:
            return False
        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        return math.hypot(corridor[1][0] - cx, corridor[1][1] - cy) > 0.25

    @staticmethod
    def _amr_ahead_in_agv_lane(amr: Dict[str, Any], agv: Dict[str, Any], agv_target: str) -> bool:
        """True if AMR-01 blocks any finite remaining segment ahead of LINE-01 on the '+' track."""
        target = AGV_CANONICAL_STATIONS.get((agv_target or "").strip().upper())
        if not target:
            return False
        ax, ay = float(agv.get("x", 0.0)), float(agv.get("y", 0.0))
        corridor = agv_corridor((ax, ay), target, AGV_CANONICAL_STATIONS["CENTER"])
        if len(corridor) < 2:
            return False
        amr_pt = (float(amr["map_x"]), float(amr["map_y"]))
        for p0, p1 in zip(corridor, corridor[1:]):
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            seg_len = math.hypot(dx, dy)
            if seg_len < 0.05:
                continue
            ux, uy = dx / seg_len, dy / seg_len
            along = (amr_pt[0] - p0[0]) * ux + (amr_pt[1] - p0[1]) * uy
            if along > 0.0 and _dist_point_segment(amr_pt, p0, p1) < AGV_LANE_BLOCK_HALF_WIDTH_M:
                return True
        return False

    def _dispatch_amr_nav_goal(self, station: str) -> Optional[Dict[str, Any]]:
        if station == "HOME_STANDBY":
            coords = AMR_HOME_STANDBY_COORDS
        else:
            coords = AMR_STATION_COORDS[station]
        try:
            return self.navigation_state.create_goal(
                coords["x"],
                coords["y"],
                coords["yaw"],
                location={"id": None, "code": station, "name": station},
            )
        except ValueError:
            return None

    def _compute_closing_metrics(self, now: float, dist: float) -> Tuple[bool, bool, float]:
        self._dist_history = [(ts, d) for ts, d in self._dist_history if (now - ts) <= 1.2]
        # Expire stale _prev_peer_dist once all history samples fell outside the 1.2 s window
        # (P0-01 gap fix: reconnect/resume after telemetry dropout must behave as cold-start).
        prev_dist = self._prev_peer_dist if self._dist_history else None

        ref_ts: Optional[float] = None
        ref_dist: Optional[float] = None
        for ts, d in self._dist_history:
            if (now - ts) >= CLOSING_WINDOW_SEC:
                ref_ts, ref_dist = ts, d
        if ref_dist is None and self._dist_history:
            ref_ts, ref_dist = self._dist_history[0]

        self._dist_history.append((now, dist))
        if len(self._dist_history) > 30:
            self._dist_history = self._dist_history[-30:]
        self._prev_peer_dist = dist

        if ref_dist is not None and ref_ts is not None and (now - ref_ts) >= 0.02:
            closing_speed = (ref_dist - dist) / (now - ref_ts)
            return (closing_speed >= -0.02), (closing_speed > CLOSING_SPEED_THRESHOLD_MPS), closing_speed

        if prev_dist is None:
            return True, False, 0.0
        delta = prev_dist - dist
        return (delta >= -0.005), (delta > 0.01), delta

    def _evaluate_safety(self) -> Dict[str, Any]:
        """Evaluate Layer 3 Proximity Guard + Queued AMR auto-dispatch. Returns side-effects."""
        effects: Dict[str, Any] = {"nav_status": None, "agv_cmd": None}
        if not self.proximity_guard_enabled:
            return effects

        with self._lock:
            now = time.time()
            reaped = self.navigation_state.reap_stale_cancel()
            if reaped is not None:
                effects["nav_status"] = reaped
            amr = self.get_amr_summary()
            agv = self.get_agv_summary(now)

            if self._estop_state.get("active"):
                # Fleet E-STOP is latched: never auto-resume, auto-release, or advance detours/routes.
                if agv["connected"] and agv["moving"] and (now - self._last_agv_stop_ts) >= 0.5:
                    self._last_agv_stop_ts = now
                    effects["agv_cmd"] = self._queue_agv_cmd("STOP", reason="fleet_estop_latched")
                return effects

            if not amr["connected"]:
                return effects

            if not agv["connected"]:
                self._prev_peer_dist = None
                self._dist_history.clear()
                self.queued_agv_command = None
                if self.yielding_for_agv:
                    # Watchdog: AGV dropped offline while yielding -> hold AMR safely, do not blind-resume
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                    return effects
                # If LINE-01 went offline while AMR-01 was mid-route (e.g. just finished EXIT/VIA),
                # advance AMR-01 to its final goal instead of leaving it stranded on the via point.
                if self.amr_route is not None:
                    nav = self._update_route(amr, agv)
                    if nav is not None:
                        effects["nav_status"] = nav
                return effects

            dist = math.hypot(amr["map_x"] - agv["x"], amr["map_y"] - agv["y"])
            closing_in, agv_approaching, _ = self._compute_closing_metrics(now, dist)

            nav_state = amr["nav_state"]
            # Only positive forward Nav2 translation counts as moving away; _maybe_depart reverses
            # backward (linear_mps < 0 during SENDING) and must never be mistaken for escaping.
            amr_actually_moving = nav_state == "NAVIGATING" and amr["linear_mps"] >= 0.03
            amr_stopped = not amr_actually_moving
            agv_moving = bool(agv["moving"])
            agv_braked_waiting = (not agv_moving) and self._agv_proximity_stopped_at > 0.0

            # Fail-safe for LINE-01 truly leaving its '+' track (GAP_TIMEOUT_STOP / LOST_LINE_STOP,
            # sustained >= 3.5 s DEAD_RECKONING, or drifted > 0.35 m off the track): pause AMR-01
            # safely until LINE-01 recovers. If LINE-01 is still moving off-track within 0.72 m, send
            # a one-shot emergency STOP WITHOUT arming proximity auto-resume (never ping-pong restart
            # an off-line robot).
            if agv.get("off_line"):
                if nav_state in ("SENDING", "NAVIGATING") and not self.yielding_for_agv:
                    cancelled = None
                    if not amr["nav_cancel_requested"]:
                        try:
                            cancelled = self.navigation_state.create_cancel(force_clear=False)
                        except ValueError:
                            cancelled = None
                    if cancelled is not None or amr["nav_cancel_requested"]:
                        self.yielding_for_agv = True
                        self.yield_resume_station = amr["target_station"]
                        if self.amr_route is not None:
                            self.amr_route["cancel_sent"] = True
                        if cancelled is not None:
                            effects["nav_status"] = cancelled
                if (
                    agv_moving
                    and dist <= PROXIMITY_AGV_LANE_STOP_M
                    and (now - self._last_agv_stop_ts) >= 2.0
                ):
                    self._last_agv_stop_ts = now
                    effects["agv_cmd"] = self._queue_agv_cmd("STOP", reason=f"agv_offline_guard_{dist:.2f}m")
                return effects

            nearest_obs = amr["nearest_obstacle_m"]
            lidar_online = amr.get("lidar_online")
            lidar_status = str(amr.get("lidar_status") or "").upper()
            if lidar_online is False or lidar_status in ("OFFLINE", "STALE"):
                obstacle_clear = False
            elif nearest_obs is None:
                # Fail closed whenever LiDAR status is reported (real Pi 5 bridge); only legacy
                # unit-test stubs that omit all LiDAR status fields (None / "") pass through.
                obstacle_clear = (lidar_online is None and lidar_status == "")
            else:
                try:
                    obs_val = float(nearest_obs)
                    obstacle_clear = math.isfinite(obs_val) and obs_val > RESUME_MIN_OBSTACLE_M
                except (TypeError, ValueError):
                    obstacle_clear = False

            # AMR-01 only driving past a parked LINE-01 towards a goal well clear of it: Nav2/LiDAR
            # handle the static obstacle, and the 0.40 m critical ring below still always stops AMR-01.
            # Without this, a stationary pair inside 0.40-0.46 m reads as "closing" forever and the
            # yield never releases (resume needs >= 0.54 m, which a parked AGV never provides).
            amr_goal_st = amr["target_station"] or self.yield_resume_station
            goal_clearance = self._amr_goal_clearance_to_agv(amr_goal_st, agv)
            passing_parked_agv = (
                not agv_moving
                and not agv_braked_waiting
                and goal_clearance is not None
                and goal_clearance >= PROXIMITY_RESUME_M
            )
            # LINE-01 can only drive along its line: an AMR-01 that is clear of the stretch still ahead
            # of LINE-01 (routing keeps it there) is never in its way, so stop-and-go is pointless.
            corridor = self._agv_corridor_now(agv)
            clear_of_line = bool(corridor) and dist_to_corridor(
                (float(amr["map_x"]), float(amr["map_y"])), corridor
            ) >= LANE_CLEAR_M
            # LINE-01 got a destination through where AMR-01 stands: the route is driving it out of
            # the way. While LINE-01 is still moving inside 0.40 m, only keep going if AMR-01 is
            # actually translating (> 0.36 m); once LINE-01 has already braked, never cancel AMR-01's
            # exit or both robots will lock up permanently.
            amr_exiting_line = (
                bool(corridor)
                and not clear_of_line
                and nav_state in ("SENDING", "NAVIGATING")
                and self._driving_out_of_line(amr, corridor, agv_stopped=agv_braked_waiting)
                and (
                    agv_braked_waiting
                    or dist > PROXIMITY_CRITICAL_M
                    or (dist > PROXIMITY_AGV_IMMEDIATE_STOP_M and amr_actually_moving)
                )
            )

            agv_parked_elsewhere = (
                not agv_moving
                and not agv_braked_waiting
                and dist > 0.35
                and bool(self.yield_resume_station)
                and not self._agv_holds_station(agv, self.yield_resume_station)
            )

            # 0a) Release station-held LINE-01 as soon as AMR-01 clears its upcoming lane so
            #     LINE-01 drives the entire leg non-stop (never forced into a mid-leg STOP past
            #     AGV_Ver2's 0.35 m useGlobalLineProgress resume limit).
            if self.queued_agv_command:
                q_agv_st = str(self.queued_agv_command.get("station", "")).upper()
                if (
                    agv_moving
                    or q_agv_st not in AMR_STATION_COORDS
                    or (agv["station"] == q_agv_st and not agv_moving)
                ):
                    self.queued_agv_command = None
                else:
                    q_corridor = agv_corridor(
                        (float(agv["x"]), float(agv["y"])),
                        AGV_CANONICAL_STATIONS[q_agv_st],
                        AGV_CANONICAL_STATIONS["CENTER"],
                    )
                    amr_pt = (float(amr["map_x"]), float(amr["map_y"]))
                    # Parallel head-start on long straight '+' swaps (Bài 1 / Bài 3 HOME<->DE_DO_1):
                    # once AMR-01 finishes spinning, steps >= 0.30 m off the '+' tape, and is actively
                    # cruising away (>= 0.06 m/s) while LINE-01 is still >= 1.15 m away (~4-5 s transit),
                    # launch LINE-01 immediately so both robots run smoothly in parallel instead of
                    # LINE-01 sitting frozen for extra seconds. Outer-perimeter curves (Bài 5) always
                    # wait for full 0.42 m lane clearance.
                    parallel_headstart = (
                        not self._is_outer_curve_corridor(q_corridor)
                        and dist >= 1.15
                        and amr_actually_moving
                        and amr["linear_mps"] >= 0.06
                        and bool(q_corridor)
                        and dist_to_corridor(amr_pt, q_corridor) >= 0.30
                        and self._driving_out_of_line(amr, q_corridor)
                    )
                    if not self._amr_ahead_in_agv_lane(amr, agv, q_agv_st) or parallel_headstart:
                        self.queued_agv_command = None
                        self.agv_target_station = q_agv_st
                        self._last_agv_resume_ts = now
                        effects["agv_cmd"] = self._queue_agv_cmd(
                            f"GO_TO:{q_agv_st}", station=q_agv_st, reason="lane_clear_release"
                        )

            # 0b) Advance multi-hop AGV detour route around static LiDAR obstacles once each hop completes
            if (
                self.agv_detour_route is not None
                and effects["agv_cmd"] is None
                and not agv_moving
                and self._agv_proximity_stopped_at == 0.0
                and self.queued_agv_command is None
            ):
                hop_cmd = self._advance_agv_detour_locked(agv)
                if hop_cmd is not None:
                    effects["agv_cmd"] = hop_cmd

            # 0) Early lane-ahead brake for LINE-01: if AMR-01 is still physically inside LINE-01's
            #    remaining lane ahead (e.g. departing/reversing/spinning off DE_DO_1 in Bài 3/Bài 5),
            #    brake LINE-01 early so it stops cleanly while AMR-01 finishes its EXIT leg.
            #    On an outer-perimeter curve (e.g. DE_DO_3 -> DE_DO_1), brake at <= 1.05 m regardless
            #    of Euclidean chord closing speed (which drops near 0 perpendicular to the corner) so
            #    LINE-01 stops on the initial straight segment (<= 0.30 m from start, before the arc)
            #    where odometry is accurate and AGV_Ver2 resumes straight without spinning off-line.
            agv_goal = agv["target_station"] or self.agv_target_station
            amr_in_lane_ahead = self._amr_ahead_in_agv_lane(amr, agv, agv_goal)
            outer_curve_ahead = self._is_outer_curve_corridor(corridor)
            early_lane_brake = (
                (outer_curve_ahead and dist <= PROXIMITY_AGV_CURVE_STOP_M)
                or (
                    dist <= PROXIMITY_AGV_LANE_STOP_M
                    and (agv_approaching or (dist <= PROXIMITY_RESUME_M and closing_in))
                )
            )
            if (
                agv_moving
                and amr_in_lane_ahead
                and early_lane_brake
                and (now - self._last_agv_stop_ts) >= 2.0
            ):
                self._last_agv_stop_ts = now
                self._agv_proximity_stopped_at = now
                self._agv_resume_station = agv_goal
                brake_tag = "lane_ahead_curve_stop" if outer_curve_ahead else "lane_ahead_stop"
                effects["agv_cmd"] = self._queue_agv_cmd("STOP", reason=f"{brake_tag}_{dist:.2f}m")
                # Let AMR-01 keep driving/updating its escape route instead of returning before step 5.

            # 1) Yield zone: <= 0.40 m (always) or <= 0.46 m (closing)
            if dist <= PROXIMITY_CRITICAL_M + 1e-9 or (
                dist <= PROXIMITY_YIELD_M + 1e-9 and closing_in and not passing_parked_agv and not clear_of_line
            ):
                if nav_state in ("SENDING", "NAVIGATING") and not self.yielding_for_agv and not amr_exiting_line:
                    cancelled = None
                    if not amr["nav_cancel_requested"]:  # never a second cancel (see _drive_route)
                        try:
                            cancelled = self.navigation_state.create_cancel(force_clear=False)
                        except ValueError:
                            cancelled = None
                    if cancelled is not None or amr["nav_cancel_requested"]:
                        self.yielding_for_agv = True
                        self.yield_resume_station = amr["target_station"]
                        if self.amr_route is not None:
                            self.amr_route["cancel_sent"] = True
                        if cancelled is not None:
                            effects["nav_status"] = cancelled

                # 2) AGV emergency brake: <= 0.36 m immediate, <= 0.40 m when AMR stopped or in lane.
                # When closing-speed history is still insufficient (< 2 telemetry samples), fail-safe
                # inside the <= 0.40 m stop band instead of waiting for a second sample.
                no_history = len(self._dist_history) < 2
                need_agv_stop = (
                    dist <= PROXIMITY_AGV_IMMEDIATE_STOP_M + 1e-9
                    or (dist <= PROXIMITY_AGV_STOP_M + 1e-9 and amr_stopped)
                    or (dist <= PROXIMITY_AGV_STOP_M + 1e-9 and amr_in_lane_ahead)
                )
                resume_grace_active = (
                    not amr_in_lane_ahead
                    and self._last_agv_resume_ts > 0.0
                    and (now - self._last_agv_resume_ts) < 2.5
                )
                imminent_contact = (
                    (
                        (dist <= 0.28 and closing_in)
                        or (
                            dist <= PROXIMITY_AGV_IMMEDIATE_STOP_M
                            and (agv_approaching or (no_history and closing_in))
                            and not resume_grace_active
                        )
                    )
                    and (now - self._last_agv_stop_ts) >= 0.5
                )
                normal_agv_stop = (
                    need_agv_stop
                    and (
                        agv_approaching
                        or (dist <= PROXIMITY_AGV_IMMEDIATE_STOP_M and closing_in)
                        or (no_history and closing_in)
                    )
                    and (now - self._last_agv_stop_ts) >= 2.0
                )
                if agv_moving and effects["agv_cmd"] is None and (imminent_contact or normal_agv_stop):
                    self._last_agv_stop_ts = now
                    self._agv_proximity_stopped_at = now
                    self._agv_resume_station = agv_goal
                    effects["agv_cmd"] = self._queue_agv_cmd("STOP", reason=f"proximity_stop_{dist:.2f}m")
                    return effects

                # 2b) Deadlock breaker: LINE-01 braked by proximity goes on after 2.5 s once AMR-01 is not
                # in its lane ahead (stopped beside / behind it, or already driving out of the way).
                cmd = self._maybe_resume_agv(now, dist, amr, agv, agv_moving)
                if cmd is not None:
                    effects["agv_cmd"] = cmd
                    return effects

                # 2b-escape) Mutual-stop deadlock breaker inside the yield zone.
                escape_nav = self._try_escape_agv_lane(now, dist, amr, agv, nav_state, agv_braked_waiting)
                if escape_nav is not None:
                    effects["nav_status"] = escape_nav
                    return effects

                # 2b-parked) LINE-01 is parked elsewhere (> 0.35 m) and AMR-01 has already finished
                # cancelling: allow falling through to step 3 to route around the parked LINE-01.
                if not (
                    agv_parked_elsewhere
                    and self.yielding_for_agv
                    and nav_state not in ("SENDING", "NAVIGATING")
                    and obstacle_clear
                ):
                    return effects

            # 2c) LINE-01 braked earlier and AMR-01 has since moved off: let it go on (was only
            #     checked inside the yield zone, so a LINE-01 left behind > 0.46 m stayed stopped).
            cmd = self._maybe_resume_agv(now, dist, amr, agv, agv_moving)
            if cmd is not None:
                effects["agv_cmd"] = cmd

            # 2d) Mutual-stop escape outside the yield zone too (e.g. LINE-01 braked early at
            #     <= 0.72 m while AMR-01 stopped/yielded at 0.41-0.53 m inside LINE-01's lane).
            escape_nav = self._try_escape_agv_lane(now, dist, amr, agv, nav_state, agv_braked_waiting)
            if escape_nav is not None:
                effects["nav_status"] = escape_nav
                return effects

            # 3) Auto-Resume AMR when distance clear & LiDAR not blocked
            if self.yielding_for_agv and obstacle_clear and (dist >= PROXIMITY_RESUME_M or agv_parked_elsewhere):
                resume_st = self.yield_resume_station
                if resume_st not in AMR_STATION_COORDS and resume_st != "HOME_STANDBY":
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                elif not amr["estop_active"] and amr["nav2_online"]:
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                    if self._agv_holds_station(agv, resume_st):
                        self.amr_route = None
                        self.queued_amr_command = {
                            "station": resume_st,
                            "waiting_for": agv["robot_id"],
                            "queued_at": round(now, 3),
                        }
                    else:
                        effects["nav_status"] = self._start_amr_route(resume_st, amr, agv)
                        return effects

            # 4) Release queued AMR station command once LINE-01 no longer holds that station.
            #    No waiting for LINE-01 to finish crossing CENTER: the route keeps AMR-01 off its line.
            if self.queued_amr_command:
                target_st = str(self.queued_amr_command.get("station", "")).upper()
                if (
                    (target_st in AMR_STATION_COORDS or target_st == "HOME_STANDBY")
                    and not self._agv_holds_station(agv, target_st)
                    and amr["nav2_online"]
                    and not amr["estop_active"]
                ):
                    self.queued_amr_command = None
                    effects["nav_status"] = self._start_amr_route(target_st, amr, agv)
                    return effects

            # 5) Lane-aware route: advance via points, re-plan when LINE-01 gets a new destination
            nav = self._update_route(amr, agv)
            if nav is not None:
                effects["nav_status"] = nav
            return effects

    def _maybe_resume_agv(
        self, now: float, dist: float, amr: Dict[str, Any], agv: Dict[str, Any], agv_moving: bool
    ) -> Optional[Dict[str, Any]]:
        """Re-send LINE-01's GO_TO after a proximity STOP once AMR-01 is out of its lane ahead.

        Clear and >= 0.54 m apart: at once. Closer (but >= 0.28 m, e.g. AMR-01 stopped beside it):
        after 2.5 s. Never while AMR-01 stands in LINE-01's lane ahead: a hold beats a crash.
        """
        st = self._agv_resume_station
        if agv_moving or self._agv_proximity_stopped_at <= 0.0 or st not in AMR_STATION_COORDS:
            return None
        if self._amr_ahead_in_agv_lane(amr, agv, st):
            return None
        waited = (now - self._agv_proximity_stopped_at) >= 2.5
        if not (dist >= PROXIMITY_RESUME_M or (waited and dist >= 0.28)):
            return None
        self._agv_proximity_stopped_at = 0.0
        self._agv_resume_station = ""
        self._last_agv_stop_ts = now  # 2.0 s cooldown (0.5 s debounce for <= 0.36 m approaching or <= 0.28 m)
        self._last_agv_resume_ts = now
        self.agv_target_station = st
        return self._queue_agv_cmd(f"GO_TO:{st}", station=st, reason="proximity_deadlock_resume")

    def _try_escape_agv_lane(
        self,
        now: float,
        dist: float,
        amr: Dict[str, Any],
        agv: Dict[str, Any],
        nav_state: str,
        agv_braked_waiting: bool,
    ) -> Optional[Dict[str, Any]]:
        """Mutual-stop deadlock breaker: LINE-01 is braked AND AMR-01 is stopped inside its lane.

        Only AMR-01 can steer out of the way; plan/resume its EXIT leg while LINE-01 waits.
        Requires ``dist >= ESCAPE_MIN_DIST_M`` (0.30 m, safely above 0.28 m side-contact floor)
        before bypassing ``nearest_obstacle_m > 0.17``, because the stopped LINE-01 itself is the
        360-deg LiDAR return at 0.30-0.36 m while EXIT steers away from it.
        """
        if not (
            agv_braked_waiting
            and nav_state not in ("SENDING", "NAVIGATING")
            and dist >= ESCAPE_MIN_DIST_M
            and amr["nav2_online"]
            and not amr["estop_active"]
            and self._amr_ahead_in_agv_lane(amr, agv, self._agv_resume_station)
        ):
            return None

        if self.yielding_for_agv:
            resume_st = self.yield_resume_station
            self.yielding_for_agv = False
            self.yield_resume_station = ""
            if resume_st in AMR_STATION_COORDS or resume_st == "HOME_STANDBY":
                if self._agv_holds_station(agv, resume_st):
                    self.queued_amr_command = {
                        "station": resume_st,
                        "waiting_for": agv["robot_id"],
                        "queued_at": round(now, 3),
                    }
                    return self._start_amr_route("HOME_STANDBY", amr, agv)
                return self._start_amr_route(resume_st, amr, agv)
            return None

        if self.amr_route is not None:
            return self._update_route(amr, agv)

        if self.queued_amr_command:
            target_st = str(self.queued_amr_command.get("station", "")).upper()
            if target_st in AMR_STATION_COORDS or target_st == "HOME_STANDBY":
                if not self._agv_holds_station(agv, target_st):
                    self.queued_amr_command = None
                    return self._start_amr_route(target_st, amr, agv)
                # LINE-01 is heading to target_st and blocked by AMR-01: step off the line first.
                return self._start_amr_route("HOME_STANDBY", amr, agv)
        return None

    @staticmethod
    def _agv_holds_station(agv: Dict[str, Any], station: str) -> bool:
        """LINE-01 is parked on ``station`` or heading for it (not just leaving it)."""
        if station == "HOME_STANDBY" or not agv["connected"] or station not in agv["occupied_stations"]:
            return False
        leaving = agv["station"] == station and agv["target_station"] not in ("", station)
        return not leaving

    # ------------------------------------------------------------------
    # Shared LiDAR static obstacle map (AMR-01 -> LINE-01 AGV detour)
    # ------------------------------------------------------------------
    def ingest_lidar_scan_points(self, ros_points: List[List[float]]) -> bool:
        """Project AMR-01's live ROS ``map`` scan points onto LINE-01's 8-edge track graph."""
        with self._lock:
            amr = self.get_amr_summary()
            agv = self.get_agv_summary()
            amr_xy = (float(amr["map_x"]), float(amr["map_y"])) if amr.get("connected") else None
            agv_xy = (float(agv["x"]), float(agv["y"])) if agv.get("connected") else None
            return self.shared_map.ingest_ros_scan_points(
                ros_points,
                ros_to_agv=amr_to_map_coords,
                amr_xy=amr_xy,
                agv_xy=agv_xy,
            )

    def get_shared_map_state(self) -> Dict[str, Any]:
        with self._lock:
            snap = self.shared_map.get_snapshot()
            snap["agv_detour_route"] = (
                dict(self.agv_detour_route) if self.agv_detour_route is not None else None
            )
            return snap

    def configure_shared_map(
        self,
        *,
        enabled: Optional[bool] = None,
        clear: bool = False,
        edge_id: Optional[str] = None,
        edge_blocked: Optional[bool] = None,
        block_center: Optional[bool] = None,
    ) -> Dict[str, Any]:
        with self._lock:
            if enabled is not None:
                self.shared_map.set_enabled(bool(enabled))
                if not enabled:
                    self.agv_detour_route = None
            if clear:
                self.shared_map.clear_obstacles()
                self.agv_detour_route = None
            if block_center is not None:
                self.shared_map.set_manual_center_block(bool(block_center))
            if edge_id is not None and edge_blocked is not None:
                if not self.shared_map.set_manual_edge_block(edge_id, bool(edge_blocked)):
                    raise ValueError(f"Cạnh bản đồ AGV không hợp lệ: '{edge_id}'")
            return self.get_shared_map_state()

    def _advance_agv_detour_locked(self, agv: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        route = self.agv_detour_route
        if not route:
            return None
        waypoints = route.get("waypoints") or []
        if not waypoints:
            self.agv_detour_route = None
            return None
        if agv.get("station") != waypoints[0]:
            return None
        remaining = list(waypoints[1:])
        if not remaining:
            self.agv_detour_route = None
            return None
        next_hop = remaining[0]
        route["waypoints"] = remaining
        code, body = self._dispatch_agv_goto_locked(next_hop, force=False, _from_detour=True)
        if code == 200 and body.get("status") == "success":
            return body.get("command")
        # Next hop is temporarily blocked by AMR-01 conflict -> restore waypoint so next tick retries
        route["waypoints"] = [agv.get("station"), *remaining]
        return None

    # ------------------------------------------------------------------
    # Public hooks & commands
    # ------------------------------------------------------------------
    def on_amr_ros_update(self) -> Dict[str, Any]:
        """Called when AMR_01 updates pose/state via /api/ros/*."""
        with self._lock:
            agv_online = self.is_agv_connected()
            if not agv_online and self.amr_route is None and not self.yielding_for_agv:
                return {"nav_status": None, "agv_cmd": None, "fleet_active": False}
        effects = self._evaluate_safety()
        effects["fleet_active"] = agv_online or effects.get("nav_status") is not None
        return effects

    def handle_agv_telemetry(self, payload: Dict[str, Any]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        """Ingest live AGV_Ver2 telemetry, run 4-layer safety check, return response + effects."""
        with self._lock:
            now = time.time()
            self.agv_last_seen = now
            self.agv_telemetry = dict(payload)
            st_upper = str(payload.get("state") or "").strip().upper()
            if st_upper.startswith("DEAD_RECKONING"):
                if self._agv_dr_since == 0.0:
                    self._agv_dr_since = now
            else:
                self._agv_dr_since = 0.0
            raw_ack = payload.get("ack_cmd_id")
            if raw_ack is None:
                raw_ack = payload.get("ack_id", 0)
            ack_id = int(raw_ack or 0)
            if 0 < ack_id < 2_000_000_000:
                if ack_id > self._last_agv_ack_id:
                    self._last_agv_ack_id = ack_id
                if ack_id > self._agv_cmd_seq:
                    self._agv_cmd_seq = ack_id
                if self._unacked_stop_cmd_id > 0 and ack_id >= self._unacked_stop_cmd_id:
                    self._unacked_stop_cmd_id = 0
            if ack_id > 0 and self.pending_agv_command and int(self.pending_agv_command.get("cmd_id", 0)) <= ack_id:
                self.pending_agv_command = None
            effects = self._evaluate_safety()
            pending = self.pending_agv_command
            amr = self.get_amr_summary()
            return (
                {
                    "status": "ok",
                    "robot_id": self.agv_id,
                    "pending_command": pending,
                    "peer_amr": {
                        "connected": amr["connected"],
                        "station": amr["station"],
                        "nav_state": amr["nav_state"],
                        "map_x": amr["map_x"],
                        "map_y": amr["map_y"],
                    },
                },
                effects,
            )

    def claim_agv_command(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            cmd = self.pending_agv_command
            self.pending_agv_command = None
            return cmd

    def dispatch_amr_command(self, action: str, station: str = "", force: bool = False) -> Tuple[int, Dict[str, Any], Optional[Dict[str, Any]]]:
        act = (action or "").strip().lower()
        with self._lock:
            if act in ("goto_station", "goto", "dispatch"):
                if self._estop_state.get("active"):
                    return 409, {
                        "status": "blocked_estop",
                        "blocked": True,
                        "message": "E-STOP toàn đội đang chốt khóa — không thể vượt qua kể cả với force=true; hãy mở khóa qua /api/fleet/estop/release.",
                    }, None
                st = (station or "").strip().upper()
                if st not in AMR_STATION_COORDS and st != "HOME_STANDBY":
                    return 400, {"status": "error", "message": f"Trạm không hợp lệ: '{st}'"}, None
                agv = self.get_agv_summary()
                amr = self.get_amr_summary()
                # Only a station LINE-01 is parked on / heading for makes AMR-01 queue; LINE-01 crossing
                # CENTER does not: the lane-aware route keeps AMR-01 moving clear of its line.
                if not force and agv["connected"] and agv.get("off_line"):
                    reason_who = agv["robot_id"]
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                    self.queued_amr_command = {
                        "station": st,
                        "waiting_for": reason_who,
                        "queued_at": round(time.time(), 3),
                    }
                    return 200, {
                        "status": "queued_conflict",
                        "message": f"{reason_who} đang mất vạch ({agv['state']}) — tạm xếp hàng AMR-01 cho tới khi bám lại line.",
                        "queued_command": self.queued_amr_command,
                    }, None
                if not force and self._agv_holds_station(agv, st):
                    reason_who = agv["robot_id"]
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                    self.queued_amr_command = {
                        "station": st,
                        "waiting_for": reason_who,
                        "queued_at": round(time.time(), 3),
                    }
                    return 200, {
                        "status": "queued_conflict",
                        "message": f"Đang nhường {reason_who} (trạm {st}) — AMR sẽ tự chạy ngay khi thoáng đường.",
                        "queued_command": self.queued_amr_command,
                    }, None

                self._clear_yield_and_queue()
                bridge = self.ros_state.get_status()
                if not bridge.get("bridge_online") or not bridge.get("nav2_online"):
                    return 409, {"status": "error", "message": "ROS bridge hoặc Nav2 của AMR-01 đang offline"}, None
                nav_status = self._start_amr_route(st, amr, agv)
                route = self.amr_route or {}
                if nav_status is None and not route.get("hold"):
                    self.amr_route = None
                    return 409, {"status": "error", "message": "Không thể gửi mục tiêu Nav2 cho AMR-01"}, None
                vias = [leg["code"] for leg in route.get("legs", []) if leg["code"] != st]
                if route.get("hold"):
                    message = f"AMR-01 → {st}: đi tới chỗ chờ cạnh line, tự đi tiếp ngay khi LINE-01 chạy qua"
                elif vias:
                    message = f"Đã gửi lệnh AMR-01 → {st} (đi vòng ngoài line của LINE-01)"
                else:
                    message = f"Đã gửi lệnh điều hướng AMR-01 → {st}"
                return 200, {
                    "status": "success",
                    "message": message,
                    "navigation": nav_status,
                    "route": self._route_public(),
                }, nav_status

            if act in ("cancel", "stop"):
                self._clear_yield_and_queue()
                nav_status = None
                try:
                    nav_status = self.navigation_state.create_cancel(force_clear=False)
                except ValueError:
                    pass
                return 200, {"status": "success", "message": "Đã gửi lệnh hủy điều hướng AMR-01"}, nav_status

            if act in ("estop", "engage_estop"):
                self._clear_yield_and_queue()
                nav_status = None
                try:
                    nav_status = self.navigation_state.create_cancel(force_clear=False)
                except ValueError:
                    pass
                self.ros_state.enqueue_hardware_command({"action": "ENGAGE_ESTOP"})
                return 200, {
                    "status": "success",
                    "delivery_state": "QUEUED",
                    "confirmed": False,
                    "message": "Đã xếp hàng lệnh khóa E-STOP AMR-01 (chờ xác nhận từ phần cứng)",
                }, nav_status

            if act in ("release_estop", "unlock"):
                if self._estop_state.get("active"):
                    return 409, {
                        "status": "blocked_estop",
                        "blocked": True,
                        "message": "E-STOP toàn đội đang chốt khóa — hãy mở khóa bằng /api/fleet/estop/release (lệnh mở riêng từng robot không thể gỡ chốt toàn đội).",
                    }, None
                self.ros_state.enqueue_hardware_command({"action": "RELEASE_ESTOP"})
                return 200, {"status": "success", "message": "Đã gửi lệnh mở khóa E-STOP AMR-01"}, None

            return 400, {"status": "error", "message": f"Lệnh AMR không được hỗ trợ: '{act}'"}, None

    def dispatch_agv_command(self, action: str, station: str = "", force: bool = False) -> Tuple[int, Dict[str, Any]]:
        act = (action or "").strip().lower()
        with self._lock:
            if act in ("stop", "estop"):
                self.agv_target_station = ""
                self.queued_agv_command = None
                self.agv_detour_route = None
                self._agv_proximity_stopped_at = 0.0
                self._agv_resume_station = ""
                cmd = self._queue_agv_cmd("STOP", reason="operator_stop")
                return 200, {"status": "success", "message": "Đã gửi lệnh dừng khẩn cấp AGV_Ver2", "command": cmd}

            if self._estop_state.get("active"):
                return 409, {
                    "status": "blocked_estop",
                    "blocked": True,
                    "message": "E-STOP toàn đội đang chốt khóa — không thể phát lệnh AGV_Ver2 (kể cả force=true) cho tới khi mở khóa qua /api/fleet/estop/release.",
                    "pending_command": self.pending_agv_command,
                }

            if act == "start":
                cmd = self._queue_agv_cmd("START", reason="operator_start", allow_override_stop=True)
                return 200, {"status": "success", "message": "Đã gửi lệnh START cho AGV_Ver2", "command": cmd}

            direct_cmds = {
                "reset_odom": ("RESET_ODOM", "Đã gửi lệnh đặt lại Odometry AGV_Ver2"),
                "calibrate_gyro": ("CALIBRATE_GYRO", "Đã gửi lệnh hiệu chuẩn Gyro AGV_Ver2"),
                "reset_energy": ("RESET_ENERGY", "Đã gửi lệnh đặt lại năng lượng AGV_Ver2"),
                "turn_left_90": ("TURN_LEFT_90", "Đã gửi lệnh xoay trái 90° cho AGV_Ver2"),
                "turn_right_90": ("TURN_RIGHT_90", "Đã gửi lệnh xoay phải 90° cho AGV_Ver2"),
                "turn_180": ("TURN_180", "Đã gửi lệnh quay đầu 180° cho AGV_Ver2"),
                "auto_loop_on": ("AUTO_LOOP:ON", "Đã bật vòng lặp tự động cho AGV_Ver2"),
                "auto_loop_off": ("AUTO_LOOP:OFF", "Đã tắt vòng lặp tự động cho AGV_Ver2"),
                "auto_loop_reverse": ("AUTO_LOOP:REVERSE", "Đã bật vòng lặp đảo chiều cho AGV_Ver2"),
            }
            if act in direct_cmds:
                fw_cmd, msg = direct_cmds[act]
                if fw_cmd == "RESET_ODOM":
                    self.agv_target_station = ""
                    self.queued_agv_command = None
                    self.agv_detour_route = None
                cmd = self._queue_agv_cmd(fw_cmd, reason=f"operator_{act}")
                return 200, {"status": "success", "message": msg, "command": cmd}

            if act in ("go_to", "goto_station", "return_home"):
                st = "HOME" if act == "return_home" else (station or "HOME").strip().upper()
                return self._dispatch_agv_goto_locked(st, force=force, _from_detour=False)

            return 400, {"status": "error", "message": f"Lệnh AGV không được hỗ trợ: '{act}'"}

    def _dispatch_agv_goto_locked(
        self,
        st: str,
        *,
        force: bool = False,
        _from_detour: bool = False,
    ) -> Tuple[int, Dict[str, Any]]:
        if st not in AMR_STATION_COORDS:
            return 400, {"status": "error", "message": f"Trạm không hợp lệ: '{st}'"}

        amr = self.get_amr_summary()
        agv = self.get_agv_summary()
        cur_st = agv["station"] or None

        detour_info: Optional[Dict[str, Any]] = None
        if not _from_detour:
            if (
                not force
                and self.shared_map.enabled
                and cur_st in AGV_CANONICAL_STATIONS
                and cur_st != st
            ):
                plan = self.shared_map.plan_agv_route(cur_st, st)
                if not plan["reachable"]:
                    self.agv_detour_route = None
                    return 200, {
                        "status": "blocked_obstacle",
                        "blocked": True,
                        "station": st,
                        "blocked_edges": plan["blocked_edges"],
                        "message": (
                            f"⚠️ Không có đường vòng tới {st} — các cạnh line bị vật cản cố định chắn "
                            f"(phát hiện từ LiDAR AMR-01: {', '.join(plan['blocked_edges'])})."
                        ),
                    }
                if plan["detoured"] and len(plan["waypoints"]) > 1:
                    detour_info = {
                        "goal": st,
                        "waypoints": list(plan["waypoints"]),
                        "full_path": list(plan["path"]),
                        "avoided_edges": list(plan["avoided_edges"]),
                        "distance_m": plan["distance_m"],
                    }
                    st = plan["waypoints"][0]
                else:
                    self.agv_detour_route = None
            else:
                self.agv_detour_route = None

        exiting_center = (cur_st == "CENTER" and st != "CENTER")
        if not force and amr["connected"]:
            if st in amr["occupied_stations"] and not self._amr_leaving_station(amr, st):
                return 200, {
                    "status": "blocked_conflict",
                    "blocked": True,
                    "station": st,
                    "conflict_robot": amr["robot_id"],
                    "message": f"⚠️ Trạm {st} đang được {amr['robot_id']} chiếm — chặn lệnh AGV chống va chạm!",
                }
            # On the '+' track, every trip between two distinct outer stations (straight OR
            # 90 deg turn) passes through CENTER; only exiting CENTER is never blocked.
            crosses_center = (
                not exiting_center
                and (st == "CENTER" or cur_st is None or cur_st != st)
            )
            # AMR-01 parked or immobilized in the crossing blocks the line; one actively
            # driving out of it re-routes off the line.
            amr_can_move = amr["nav2_online"] and not amr["estop_active"]
            q_st = str((self.queued_amr_command or {}).get("station", "")).upper()
            agv_after_preview = dict(
                agv,
                target_station=st,
                occupied_stations=[x for x in (cur_st, st) if x],
            )
            amr_queued_would_release = (
                (q_st in AMR_STATION_COORDS or q_st == "HOME_STANDBY")
                and q_st != "CENTER"
                and not self._agv_holds_station(agv_after_preview, q_st)
            )
            amr_on_the_move = amr_can_move and (
                bool(self.amr_route and self.amr_route.get("legs"))
                or amr["nav_state"] in ("SENDING", "NAVIGATING")
                or amr_queued_would_release
            )
            if crosses_center and amr["in_center"] and not amr_on_the_move:
                return 200, {
                    "status": "blocked_conflict",
                    "blocked": True,
                    "station": st,
                    "conflict_robot": amr["robot_id"],
                    "message": f"⚠️ Ngã tư CENTER đang có {amr['robot_id']} đi qua — giữ AGV đứng chờ chống cắt mặt!",
                }

        if detour_info is not None:
            self.agv_detour_route = detour_info
        self.agv_target_station = st
        self._agv_proximity_stopped_at = 0.0
        self._agv_resume_station = ""
        self.queued_agv_command = None
        # Immediately release a queued AMR command waiting on the station LINE-01 is
        # leaving (e.g. Bài 3: AMR at DE_DO_1 queued for HOME; Bài 5: AMR at DE_DO_1
        # queued for DE_DO_3) so AMR-01 starts exiting at t=0.
        amr_nav_status = None
        if self.queued_amr_command and amr["connected"] and amr["nav2_online"] and not amr["estop_active"]:
            agv_after = self.get_agv_summary()
            q_st = str(self.queued_amr_command.get("station", "")).upper()
            if (q_st in AMR_STATION_COORDS or q_st == "HOME_STANDBY") and not self._agv_holds_station(agv_after, q_st):
                self.queued_amr_command = None
                amr_nav_status = self._start_amr_route(q_st, amr, agv_after)
                amr = self.get_amr_summary()
        # If LINE-01 is still cleanly parked at a station and AMR-01 is actively leaving
        # LINE-01's upcoming lane (e.g. reversing/spinning off DE_DO_1), hold LINE-01 at
        # its start station until AMR-01 steps >= 0.45 m clear. That lets LINE-01 drive
        # the entire leg non-stop instead of hitting a mid-leg STOP past AGV_Ver2's 0.35 m
        # useGlobalLineProgress resume limit.
        amr_actively_clearing = (
            amr["connected"]
            and amr["nav2_online"]
            and not amr["estop_active"]
            and (
                bool(self.amr_route and self.amr_route.get("legs"))
                or amr["nav_state"] in ("SENDING", "NAVIGATING")
            )
        )
        hold_at_station = (
            not force
            and agv["connected"]
            and not agv["moving"]
            and not exiting_center
            and amr_actively_clearing
            and self._amr_ahead_in_agv_lane(amr, agv, st)
        )
        if hold_at_station:
            self.queued_agv_command = {
                "station": st,
                "waiting_for": amr["robot_id"],
                "queued_at": round(time.time(), 3),
            }
            cmd = None
            msg = f"Đã nhận lệnh AGV_Ver2 → {st} (chờ AMR-01 bước khỏi làn rồi chạy thẳng không phanh giữa đường)"
        else:
            cmd = self._queue_agv_cmd(f"GO_TO:{st}", station=st, reason="shared_map_detour" if detour_info or _from_detour else "operator_goto")
            if cmd.get("cmd") == "STOP":
                self.agv_target_station = ""
                self.agv_detour_route = None
                return 409, {
                    "status": "blocked_unacked_stop",
                    "blocked": True,
                    "message": "Lệnh dừng khẩn cấp STOP trước đó chưa được AGV_Ver2 xác nhận ACK — từ chối lệnh di chuyển mới.",
                    "command": cmd,
                }
            if detour_info is not None:
                route_str = " → ".join(detour_info["full_path"])
                msg = f"Né vật cản LiDAR ({', '.join(detour_info['avoided_edges'])}) — AGV_Ver2 tự đi vòng: {route_str}"
            else:
                msg = f"Đã phát lệnh AGV_Ver2 → {st}"
        res_body: Dict[str, Any] = {
            "status": "success",
            "message": msg,
            "command": cmd,
        }
        if detour_info is not None:
            res_body["detoured"] = True
            res_body["agv_detour_route"] = dict(detour_info)
        if hold_at_station:
            res_body["queued"] = True
        if amr_nav_status is not None:
            res_body["amr_nav_status"] = amr_nav_status
        return 200, res_body

    def _build_estop_status_locked(self, amr: Dict[str, Any], agv: Dict[str, Any]) -> Dict[str, Any]:
        es = self._estop_state
        if not es.get("active"):
            return {
                "active": False,
                "delivery_state": "IDLE",
                "confirmed": False,
                "requested_at": None,
            }
        agv_cmd_id = int(es.get("agv_cmd_id") or 0)
        agv_acked = bool(agv_cmd_id > 0 and self._last_agv_ack_id >= agv_cmd_id)
        agv_stopped = bool(agv["connected"] and not agv["moving"])
        if not agv["connected"]:
            agv_delivery = "OFFLINE_UNCONFIRMED"
        elif agv_acked and agv_stopped:
            agv_delivery = "CONFIRMED_STOPPED"
        elif agv_acked:
            agv_delivery = "ACKED_WAITING_STOP"
        else:
            agv_delivery = "QUEUED"

        amr_stopped = bool(
            amr["connected"]
            and amr["estop_active"]
            and abs(float(amr.get("linear_mps") or 0.0)) < 0.02
            and amr["nav_state"] not in ("SENDING", "NAVIGATING")
        )
        if not amr["connected"]:
            amr_delivery = "OFFLINE_UNCONFIRMED"
        elif amr_stopped:
            amr_delivery = "CONFIRMED_STOPPED"
        elif amr["estop_active"]:
            amr_delivery = "ACKED_WAITING_STOP"
        else:
            amr_delivery = "QUEUED"

        online_states = [s for s in (amr_delivery, agv_delivery) if s != "OFFLINE_UNCONFIRMED"]
        if not online_states:
            overall = "OFFLINE_UNCONFIRMED"
            confirmed = False
        elif all(s == "CONFIRMED_STOPPED" for s in online_states) and len(online_states) == 2:
            overall = "CONFIRMED_STOPPED"
            confirmed = True
        elif all(s in ("CONFIRMED_STOPPED", "ACKED_WAITING_STOP") for s in online_states):
            overall = "ACKED_WAITING_STOP"
            confirmed = False
        else:
            overall = "QUEUED"
            confirmed = False

        return {
            "active": True,
            "delivery_state": overall,
            "confirmed": confirmed,
            "requested_at": es.get("requested_at"),
            "amr": {
                "connected": amr["connected"],
                "delivery_state": amr_delivery,
                "hardware_estop_active": bool(amr["estop_active"]),
                "physically_stopped": amr_stopped,
            },
            "agv": {
                "connected": agv["connected"],
                "delivery_state": agv_delivery,
                "cmd_id": agv_cmd_id or None,
                "acked": agv_acked,
                "physically_stopped": agv_stopped,
            },
        }

    def engage_fleet_estop(self) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
        with self._lock:
            now = round(time.time(), 3)
            self._clear_yield_and_queue()
            self.agv_target_station = ""
            self.queued_agv_command = None
            self.agv_detour_route = None
            self._agv_proximity_stopped_at = 0.0
            self._agv_resume_station = ""
            agv_cmd = self._queue_agv_cmd("STOP", reason="fleet_estop")
            from app.services.agv_runtime import agv_runtime
            agv_runtime.force_stop_all()
            nav_status = None
            try:
                nav_status = self.navigation_state.create_cancel(force_clear=False)
            except ValueError:
                pass
            self.ros_state.enqueue_hardware_command({"action": "ENGAGE_ESTOP"})
            self._estop_state = {
                "active": True,
                "requested_at": now,
                "agv_cmd_id": int(agv_cmd["cmd_id"]),
                "amr_cancel_requested": nav_status is not None,
            }
            amr = self.get_amr_summary()
            agv = self.get_agv_summary(now)
            estop_status = self._build_estop_status_locked(amr, agv)
            return (
                {
                    "status": "success",
                    "delivery_state": estop_status["delivery_state"],
                    "confirmed": estop_status["confirmed"],
                    "estop_status": estop_status,
                    "message": "Đã phát lệnh E-STOP toàn đội (AMR-01 + AGV_Ver2) — chờ xác nhận dừng vật lý",
                    "agv_command": agv_cmd,
                },
                nav_status,
            )

    def release_fleet_estop(self) -> Dict[str, Any]:
        """Explicitly release latched fleet E-STOP for both AMR-01 and LINE-01."""
        with self._lock:
            self._estop_state = {
                "active": False,
                "requested_at": None,
                "agv_cmd_id": None,
                "amr_cancel_requested": False,
            }
            self.ros_state.enqueue_hardware_command({"action": "RELEASE_ESTOP"})
            amr = self.get_amr_summary()
            agv = self.get_agv_summary()
            estop_status = self._build_estop_status_locked(amr, agv)
            return {
                "status": "success",
                "estop_status": estop_status,
                "message": "Đã mở khóa E-STOP toàn đội (AMR-01 + AGV_Ver2).",
            }

    def _route_public(self) -> Optional[Dict[str, Any]]:
        route = self.amr_route
        if not route:
            return None
        return {
            "goal": route["goal"],
            "legs": [dict(leg) for leg in route["legs"]],
            "hold": route["hold"],
            "active_code": route["active_code"],
        }

    def get_state(self) -> Dict[str, Any]:
        with self._lock:
            now = time.time()
            amr = self.get_amr_summary()
            agv = self.get_agv_summary(now)

            station_locks: Dict[str, str] = {}
            for st in agv["occupied_stations"]:
                station_locks[st] = agv["robot_id"]
            for st in amr["occupied_stations"]:
                if st not in station_locks:
                    station_locks[st] = amr["robot_id"]

            peer_distance_m: Optional[float] = None
            if amr["connected"] and agv["connected"]:
                peer_distance_m = round(math.hypot(amr["map_x"] - agv["x"], amr["map_y"] - agv["y"]), 2)

            alert_level = "ok"
            alert_message = ""
            if self._estop_state.get("active"):
                alert_level = "danger"
                alert_message = "E-STOP toàn đội đang chốt khóa — cần mở khóa E-STOP trước khi chạy lại"
            elif amr["connected"] and amr["estop_active"]:
                alert_level = "danger"
                alert_message = "AMR-01 đang khóa E-STOP"
            elif agv["connected"] and agv.get("off_line"):
                alert_level = "danger"
                alert_message = (
                    f"{agv['robot_id']} đang mất vạch ({agv['state']}) — tạm giữ AMR-01 an toàn cho tới khi bám lại line"
                )
            elif self.yielding_for_agv:
                alert_level = "warning"
                alert_message = (
                    f"AMR-01 tự dừng nhường đường cho {agv['robot_id']} "
                    f"(cách {peer_distance_m:.2f} m) — tự chạy tiếp khi ≥ {PROXIMITY_RESUME_M:.2f} m"
                    if peer_distance_m is not None
                    else "AMR-01 đang tạm dừng nhường đường cho AGV_Ver2"
                )
            elif peer_distance_m is not None and peer_distance_m <= PROXIMITY_AGV_IMMEDIATE_STOP_M:
                alert_level = "danger"
                alert_message = f"Nguy cơ va chạm: AMR-01 ↔ {agv['robot_id']} chỉ cách {peer_distance_m:.2f} m"
            elif peer_distance_m is not None and peer_distance_m <= PROXIMITY_YIELD_M:
                alert_level = "warning"
                alert_message = f"Cảnh báo gần nhau: AMR-01 ↔ {agv['robot_id']} cách {peer_distance_m:.2f} m"
            elif self.amr_route and self.amr_route.get("hold"):
                alert_level = "warning"
                if self.amr_route.get("legs"):
                    alert_message = f"AMR-01 đang tới điểm chờ cạnh line cho {agv['robot_id']} chạy qua, rồi tự đi tiếp tới {self.amr_route['goal']}"
                else:
                    alert_message = f"AMR-01 chờ cạnh line cho {agv['robot_id']} chạy qua, rồi tự đi tiếp tới {self.amr_route['goal']}"
            elif self.queued_agv_command:
                alert_level = "warning"
                alert_message = (
                    f"LINE-01 chờ AMR-01 bước khỏi làn rồi chạy thẳng tới "
                    f"{self.queued_agv_command.get('station', '')}"
                )
            elif self.queued_amr_command:
                alert_level = "warning"
                alert_message = (
                    f"AMR-01 đang xếp hàng chờ {self.queued_amr_command.get('waiting_for', 'AGV')} "
                    f"rời trạm {self.queued_amr_command.get('station', '')}"
                )

            return {
                "amr": amr,
                "agv": agv,
                "peer_distance_m": peer_distance_m,
                "yielding_for_agv": self.yielding_for_agv,
                "yield_resume_station": self.yield_resume_station,
                "queued_amr_command": self.queued_amr_command,
                "queued_agv_command": self.queued_agv_command,
                "amr_route": self._route_public(),
                "agv_detour_route": dict(self.agv_detour_route) if self.agv_detour_route else None,
                "shared_lidar_map": self.shared_map.get_snapshot(),
                "pending_agv_command": self.pending_agv_command,
                "station_locks": station_locks,
                "estop_status": self._build_estop_status_locked(amr, agv),
                "alert_level": alert_level,
                "alert_message": alert_message,
                "thresholds": {
                    "yield_m": PROXIMITY_YIELD_M,
                    "critical_m": PROXIMITY_CRITICAL_M,
                    "agv_immediate_stop_m": PROXIMITY_AGV_IMMEDIATE_STOP_M,
                    "agv_lane_stop_m": PROXIMITY_AGV_LANE_STOP_M,
                    "agv_curve_stop_m": PROXIMITY_AGV_CURVE_STOP_M,
                    "resume_m": PROXIMITY_RESUME_M,
                    "center_mutex_m": CENTER_MUTEX_RADIUS_M,
                    "lidar_min_obstacle_m": RESUME_MIN_OBSTACLE_M,
                },
                "stations": AMR_STATION_COORDS,
            }


fleet_coordinator = FleetCoordinator()
