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
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from app.services.agv_iot_protocol import evaluate_battery_pct
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state


# Calibrated 5-station coordinates on AMR_01 ROS 2 `map` frame
AMR_STATION_COORDS: Dict[str, Dict[str, float]] = {
    "HOME": {"x": 0.00, "y": 0.00, "yaw": 0.0},
    "CENTER": {"x": 0.80, "y": 0.06, "yaw": 0.0},
    "DE_DO_1": {"x": 1.74, "y": -0.28, "yaw": 0.0},
    "DE_DO_2": {"x": 1.06, "y": 0.66, "yaw": 1.57},
    "DE_DO_3": {"x": 0.82, "y": -0.82, "yaw": -1.57},
}

# Canonical 5-station coordinates on AGV_Ver2 1.455m x 1.625m arena frame
AGV_CANONICAL_STATIONS: Dict[str, Tuple[float, float]] = {
    "HOME": (0.728, 0.000),
    "CENTER": (0.728, 0.812),
    "DE_DO_1": (0.728, 1.625),
    "DE_DO_2": (0.000, 0.812),
    "DE_DO_3": (1.455, 0.812),
}

# 5-point least-squares 2D Affine transform: AMR ROS `map` -> AGV arena coordinates
AMR_TO_AGV_MAP_X = (-0.15806, -0.93765, 0.79626)
AMR_TO_AGV_MAP_Y = (0.90169, -0.13691, 0.00470)
AMR_TO_AGV_YAW_OFFSET_DEG = 80.5

WATCHDOG_TIMEOUT_SEC = 5.0
PROXIMITY_YIELD_M = 0.46
PROXIMITY_CRITICAL_M = 0.40
PROXIMITY_RESUME_M = 0.54
PROXIMITY_AGV_STOP_M = 0.40
PROXIMITY_AGV_IMMEDIATE_STOP_M = 0.36
CLOSING_SPEED_THRESHOLD_MPS = 0.05
CLOSING_WINDOW_SEC = 0.35
RESUME_MIN_OBSTACLE_M = 0.17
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


class FleetCoordinator:
    """Central 4-layer collision avoidance coordinator for AMR_01 + AGV_Ver2 on FINAL backend."""

    def __init__(self, nav_state=navigation_state, current_ros_state=ros_state):
        self.navigation_state = nav_state
        self.ros_state = current_ros_state
        self._lock = threading.RLock()
        self.reset()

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
            self._agv_cmd_seq: int = 0

            # AMR_01 fleet coordination state
            self.queued_amr_command: Optional[Dict[str, Any]] = None
            self.yielding_for_agv: bool = False
            self.yield_resume_station: str = ""
            self._last_agv_stop_ts: float = 0.0
            self._prev_peer_dist: Optional[float] = None
            self._dist_history: List[Tuple[float, float]] = []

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

        agv_moving = connected and state not in (
            "IDLE", "STOPPED", "AT_STATION", "UNLOADING", "OFFLINE", "EMERGENCY_STOP"
        )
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
        target_st = str(goal_loc.get("code", "") or "").strip().upper()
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
            if nav_state in ("SENDING", "NAVIGATING") and target_st in AMR_STATION_COORDS and target_st not in occupied:
                occupied.append(target_st)

        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        in_center = bool(
            connected
            and not self.yielding_for_agv
            and (
                math.hypot(map_x - cx, map_y - cy) <= CENTER_MUTEX_RADIUS_M
                or cur_st == "CENTER"
                or (nav_state in ("SENDING", "NAVIGATING") and target_st == "CENTER")
            )
        )

        return {
            "robot_id": self.amr_id,
            "connected": connected,
            "nav2_online": bool(ros_st.get("nav2_online")),
            "nav_state": nav_state,
            "estop_active": estop_active,
            "linear_mps": round(linear_mps, 3),
            "station": cur_st,
            "target_station": target_st,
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

    def note_external_agv_cmd_id(self, cmd_id: int) -> None:
        """Keep command sequence monotonic when commands are queued via /api/agv/*/command."""
        with self._lock:
            cid = int(cmd_id or 0)
            if 0 < cid < 2_000_000_000 and cid > self._agv_cmd_seq:
                self._agv_cmd_seq = cid

    def _queue_agv_cmd(self, cmd: str, station: str = "", reason: str = "") -> Dict[str, Any]:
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
        self.pending_agv_command = pkt
        return pkt

    def _dispatch_amr_nav_goal(self, station: str) -> Optional[Dict[str, Any]]:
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
        prev_dist = self._prev_peer_dist
        self._dist_history = [(ts, d) for ts, d in self._dist_history if (now - ts) <= 1.2]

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
            amr = self.get_amr_summary()
            agv = self.get_agv_summary(now)

            if not amr["connected"]:
                return effects

            if not agv["connected"]:
                self._prev_peer_dist = None
                self._dist_history.clear()
                if self.yielding_for_agv:
                    # Watchdog: AGV dropped offline while yielding -> hold AMR safely, do not blind-resume
                    self.yielding_for_agv = False
                    self.yield_resume_station = ""
                return effects

            dist = math.hypot(amr["map_x"] - agv["x"], amr["map_y"] - agv["y"])
            closing_in, agv_approaching, _ = self._compute_closing_metrics(now, dist)

            nav_state = amr["nav_state"]
            amr_stopped = abs(amr["linear_mps"]) < 0.03 or nav_state not in ("SENDING", "NAVIGATING")
            agv_moving = bool(agv["moving"])

            # 1) Yield zone: <= 0.40 m (always) or <= 0.46 m (closing)
            if dist <= PROXIMITY_CRITICAL_M or (dist <= PROXIMITY_YIELD_M and closing_in):
                if nav_state in ("SENDING", "NAVIGATING") and not self.yielding_for_agv:
                    self.yielding_for_agv = True
                    self.yield_resume_station = amr["target_station"]
                    try:
                        effects["nav_status"] = self.navigation_state.create_cancel()
                    except ValueError:
                        pass

                # 2) AGV emergency brake: <= 0.36 m immediate, <= 0.40 m when AMR stopped
                need_agv_stop = (
                    dist <= PROXIMITY_AGV_IMMEDIATE_STOP_M
                    or (dist <= PROXIMITY_AGV_STOP_M and amr_stopped)
                )
                if need_agv_stop and agv_approaching and agv_moving and (now - self._last_agv_stop_ts) >= 2.0:
                    self._last_agv_stop_ts = now
                    effects["agv_cmd"] = self._queue_agv_cmd("STOP", reason=f"proximity_stop_{dist:.2f}m")
                return effects

            # 3) Auto-Resume AMR when distance clear & LiDAR not blocked
            nearest_obs = amr["nearest_obstacle_m"]
            try:
                obstacle_clear = (nearest_obs is None) or (float(nearest_obs) > RESUME_MIN_OBSTACLE_M)
            except (TypeError, ValueError):
                obstacle_clear = True

            agv_parked_elsewhere = (
                not agv_moving
                and dist > 0.35
                and bool(self.yield_resume_station)
                and self.yield_resume_station not in agv["occupied_stations"]
            )
            if self.yielding_for_agv and obstacle_clear and (dist >= PROXIMITY_RESUME_M or agv_parked_elsewhere):
                resume_st = self.yield_resume_station
                self.yielding_for_agv = False
                self.yield_resume_station = ""
                if (
                    resume_st in AMR_STATION_COORDS
                    and resume_st not in agv["occupied_stations"]
                    and not amr["estop_active"]
                    and amr["nav2_online"]
                ):
                    effects["nav_status"] = self._dispatch_amr_nav_goal(resume_st)

            # 4) Release queued AMR station command once AGV clears station & CENTER
            if self.queued_amr_command:
                target_st = str(self.queued_amr_command.get("station", "")).upper()
                if (
                    target_st in AMR_STATION_COORDS
                    and target_st not in agv["occupied_stations"]
                    and not (agv["moving"] and agv["in_center"])
                    and amr["nav2_online"]
                    and not amr["estop_active"]
                ):
                    self.queued_amr_command = None
                    effects["nav_status"] = self._dispatch_amr_nav_goal(target_st)

            return effects

    # ------------------------------------------------------------------
    # Public hooks & commands
    # ------------------------------------------------------------------
    def on_amr_ros_update(self) -> Dict[str, Any]:
        """Called when AMR_01 updates pose/state via /api/ros/*."""
        if not self.is_agv_connected():
            return {"nav_status": None, "agv_cmd": None, "fleet_active": False}
        effects = self._evaluate_safety()
        effects["fleet_active"] = True
        return effects

    def handle_agv_telemetry(self, payload: Dict[str, Any]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        """Ingest live AGV_Ver2 telemetry, run 4-layer safety check, return response + effects."""
        with self._lock:
            self.agv_last_seen = time.time()
            self.agv_telemetry = dict(payload)
            raw_ack = payload.get("ack_cmd_id")
            if raw_ack is None:
                raw_ack = payload.get("ack_id", 0)
            ack_id = int(raw_ack or 0)
            if 0 < ack_id < 2_000_000_000 and ack_id > self._agv_cmd_seq:
                self._agv_cmd_seq = ack_id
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
                st = (station or "").strip().upper()
                if st not in AMR_STATION_COORDS:
                    return 400, {"status": "error", "message": f"Trạm không hợp lệ: '{st}'"}, None
                agv = self.get_agv_summary()
                if not force and agv["connected"] and (
                    st in agv["occupied_stations"] or (agv["moving"] and agv["in_center"])
                ):
                    reason_who = (
                        f"{agv['robot_id']} (đang qua CENTER)"
                        if (st not in agv["occupied_stations"] and agv["in_center"])
                        else agv["robot_id"]
                    )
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
                nav_status = self._dispatch_amr_nav_goal(st)
                if nav_status is None:
                    return 409, {"status": "error", "message": "Không thể gửi mục tiêu Nav2 cho AMR-01"}, None
                return 200, {
                    "status": "success",
                    "message": f"Đã gửi lệnh điều hướng AMR-01 → {st}",
                    "navigation": nav_status,
                }, nav_status

            if act in ("cancel", "stop"):
                self._clear_yield_and_queue()
                nav_status = None
                try:
                    nav_status = self.navigation_state.create_cancel()
                except ValueError:
                    pass
                return 200, {"status": "success", "message": "Đã gửi lệnh hủy điều hướng AMR-01"}, nav_status

            if act in ("estop", "engage_estop"):
                self._clear_yield_and_queue()
                nav_status = None
                try:
                    nav_status = self.navigation_state.create_cancel()
                except ValueError:
                    pass
                self.ros_state.enqueue_hardware_command({"action": "ENGAGE_ESTOP"})
                return 200, {"status": "success", "message": "Đã gửi lệnh khóa E-STOP AMR-01"}, nav_status

            if act in ("release_estop", "unlock"):
                self.ros_state.enqueue_hardware_command({"action": "RELEASE_ESTOP"})
                return 200, {"status": "success", "message": "Đã gửi lệnh mở khóa E-STOP AMR-01"}, None

            return 400, {"status": "error", "message": f"Lệnh AMR không được hỗ trợ: '{act}'"}, None

    def dispatch_agv_command(self, action: str, station: str = "", force: bool = False) -> Tuple[int, Dict[str, Any]]:
        act = (action or "").strip().lower()
        with self._lock:
            if act in ("stop", "estop"):
                self.agv_target_station = ""
                cmd = self._queue_agv_cmd("STOP", reason="operator_stop")
                return 200, {"status": "success", "message": "Đã gửi lệnh dừng khẩn cấp AGV_Ver2", "command": cmd}

            if act == "start":
                cmd = self._queue_agv_cmd("START", reason="operator_start")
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
                cmd = self._queue_agv_cmd(fw_cmd, reason=f"operator_{act}")
                return 200, {"status": "success", "message": msg, "command": cmd}

            if act in ("go_to", "goto_station", "return_home"):
                st = "HOME" if act == "return_home" else (station or "HOME").strip().upper()
                if st not in AMR_STATION_COORDS:
                    return 400, {"status": "error", "message": f"Trạm không hợp lệ: '{st}'"}

                amr = self.get_amr_summary()
                agv = self.get_agv_summary()
                cur_st = agv["station"] or None
                if not force and amr["connected"]:
                    if st in amr["occupied_stations"]:
                        return 200, {
                            "status": "blocked_conflict",
                            "blocked": True,
                            "station": st,
                            "conflict_robot": amr["robot_id"],
                            "message": f"⚠️ Trạm {st} đang được {amr['robot_id']} chiếm — chặn lệnh AGV chống va chạm!",
                        }
                    exiting_center = (cur_st == "CENTER" and st != "CENTER")
                    crosses_center = (
                        not exiting_center
                        and (
                            st == "CENTER"
                            or cur_st is None
                            or {cur_st, st} in ({"DE_DO_2", "DE_DO_3"}, {"HOME", "DE_DO_1"})
                        )
                    )
                    if crosses_center and amr["in_center"]:
                        return 200, {
                            "status": "blocked_conflict",
                            "blocked": True,
                            "station": st,
                            "conflict_robot": amr["robot_id"],
                            "message": f"⚠️ Ngã tư CENTER đang có {amr['robot_id']} đi qua — giữ AGV đứng chờ chống cắt mặt!",
                        }

                self.agv_target_station = st
                cmd = self._queue_agv_cmd(f"GO_TO:{st}", station=st, reason="operator_goto")
                return 200, {
                    "status": "success",
                    "message": f"Đã phát lệnh AGV_Ver2 → {st}",
                    "command": cmd,
                }

            return 400, {"status": "error", "message": f"Lệnh AGV không được hỗ trợ: '{act}'"}

    def engage_fleet_estop(self) -> Tuple[Dict[str, Any], Optional[Dict[str, Any]]]:
        with self._lock:
            self._clear_yield_and_queue()
            self.agv_target_station = ""
            agv_cmd = self._queue_agv_cmd("STOP", reason="fleet_estop")
            nav_status = None
            try:
                nav_status = self.navigation_state.create_cancel()
            except ValueError:
                pass
            self.ros_state.enqueue_hardware_command({"action": "ENGAGE_ESTOP"})
            return (
                {
                    "status": "success",
                    "message": "Đã kích hoạt E-STOP toàn đội (AMR-01 + AGV_Ver2)",
                    "agv_command": agv_cmd,
                },
                nav_status,
            )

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
            if amr["connected"] and amr["estop_active"]:
                alert_level = "danger"
                alert_message = "AMR-01 đang khóa E-STOP"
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
                "pending_agv_command": self.pending_agv_command,
                "station_locks": station_locks,
                "alert_level": alert_level,
                "alert_message": alert_message,
                "thresholds": {
                    "yield_m": PROXIMITY_YIELD_M,
                    "critical_m": PROXIMITY_CRITICAL_M,
                    "agv_immediate_stop_m": PROXIMITY_AGV_IMMEDIATE_STOP_M,
                    "resume_m": PROXIMITY_RESUME_M,
                    "center_mutex_m": CENTER_MUTEX_RADIUS_M,
                    "lidar_min_obstacle_m": RESUME_MIN_OBSTACLE_M,
                },
                "stations": AMR_STATION_COORDS,
            }


fleet_coordinator = FleetCoordinator()
