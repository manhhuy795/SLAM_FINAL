"""Unified 2-way warehouse operations manager (PUTAWAY & multi-stop PICKING)
for both AMR-01 (ROS 2 Nav2) and LINE-01 (AGV_Ver2 ESP32-S3).

All robot movements are routed through ``fleet_coordinator`` so the 4-layer
anti-collision system (station locks, CENTER mutex, proximity yield, E-STOP)
remains active for every operational trip.
"""
from __future__ import annotations

import threading
import time
from collections import Counter
from datetime import datetime, timezone
from typing import Any, Literal

from sqlalchemy import select
from sqlalchemy.orm import Session

from app.models.location import Location
from app.services.cv_recognition import BASE_CLASSES
from app.services.event_logger import add_event
from app.services.fleet_coordinator import AMR_STATION_COORDS, FleetCoordinator, fleet_coordinator
from app.services.inventory import (
    CV_CLASS_RACK_MAP,
    RACK_CODE_TO_CV_CLASS,
    sync_arena_stations_and_products,
)

REQUIRED_VERIFY_FRAMES = 2
MAX_RECENT_TRIPS = 20

CLASS_VI_LABEL = {
    "cylinder": "Hình trụ",
    "rectangular_box": "Hộp chữ nhật",
    "triangular_prism": "Lăng trụ tam giác",
}

RACK_ORDER = ("DE_DO_1", "DE_DO_2", "DE_DO_3")


class WarehouseOpsError(Exception):
    def __init__(self, message: str, status_code: int = 409):
        super().__init__(message)
        self.status_code = status_code


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _normalize_robot_code(robot: str | None) -> Literal["auto", "AMR-01", "LINE-01"]:
    raw = (robot or "auto").strip().upper()
    if raw in ("", "AUTO"):
        return "auto"
    if raw in ("AMR-01", "AMR_01", "AMR"):
        return "AMR-01"
    if raw in ("LINE-01", "AGV_VER2", "AGV-01", "AGV"):
        return "LINE-01"
    raise WarehouseOpsError(f"Robot không hợp lệ: '{robot}'. Chọn auto, AMR-01 hoặc LINE-01.", 400)


def _class_label(cls_name: str) -> str:
    return CLASS_VI_LABEL.get(cls_name, cls_name)


def _extract_detected_classes(recognition: dict[str, Any]) -> tuple[list[str], int, list[dict[str, Any]]]:
    """Return (known_classes, ood_count, raw_objects) from a CV predict_image() payload."""
    objs = list(recognition.get("detected_objects") or [])
    known: list[str] = []
    ood_count = 0
    for obj in objs:
        cls_name = str(obj.get("class_name") or "").strip().lower()
        if cls_name in BASE_CLASSES:
            known.append(cls_name)
        else:
            ood_count += 1
    return known, ood_count, objs


def evaluate_tray_verification(
    mode: str,
    phase: str,
    expected_classes: list[str],
    collected_classes: list[str],
    target_class: str | None,
    recognition: dict[str, Any],
) -> dict[str, Any]:
    """Evaluate a single CV frame against expected tray contents for PICKING or PUTAWAY."""
    detected_known, ood_count, _ = _extract_detected_classes(recognition)
    det_counter = Counter(detected_known)
    exp_counter = Counter(expected_classes)

    checklist: list[dict[str, Any]] = []
    if phase == "WAITING_PICK_VERIFY":
        # Show already-collected items + current target item
        seen_for_checklist = Counter(det_counter)
        for cls_name in collected_classes:
            present = seen_for_checklist[cls_name] > 0
            if present:
                seen_for_checklist[cls_name] -= 1
            checklist.append({
                "class_name": cls_name,
                "label": _class_label(cls_name),
                "role": "collected",
                "status": "present" if present else "missing",
                "detail": "Đã lấy ở chặng trước — đang có trên khay" if present else "Thiếu kiện đã lấy ở chặng trước",
            })
        if target_class:
            present = seen_for_checklist[target_class] > 0
            if present:
                seen_for_checklist[target_class] -= 1
            checklist.append({
                "class_name": target_class,
                "label": _class_label(target_class),
                "role": "target",
                "status": "present" if present else "pending",
                "detail": "Đã đặt đúng kiện lên khay" if present else "Chờ đặt lên khay tại kệ này",
            })
    elif phase == "WAITING_UNLOAD_VERIFY":
        # Target item should be REMOVED; remaining items should still be PRESENT
        target_still_on_tray = det_counter[target_class] > exp_counter[target_class] if target_class else False
        if target_class:
            checklist.append({
                "class_name": target_class,
                "label": _class_label(target_class),
                "role": "unload_target",
                "status": "pending" if target_still_on_tray else "present",
                "detail": "Vẫn còn trên khay — hãy dỡ xuống kệ" if target_still_on_tray else "Đã dỡ khỏi khay",
            })
        seen_rem = Counter(det_counter)
        for cls_name in expected_classes:
            present = seen_rem[cls_name] > 0
            if present:
                seen_rem[cls_name] -= 1
            checklist.append({
                "class_name": cls_name,
                "label": _class_label(cls_name),
                "role": "remaining",
                "status": "present" if present else "missing",
                "detail": "Kiện cho chặng sau — còn nguyên trên khay" if present else "Cảnh báo: bị lấy nhầm kiện của kệ khác!",
            })
    elif phase == "WAITING_HOME_UNLOAD":
        checklist.append({
            "class_name": "empty_tray",
            "label": "Khay hàng trống tại HOME",
            "role": "home_unload",
            "status": "present" if (len(detected_known) == 0 and ood_count == 0) else "pending",
            "detail": (
                "Khay đã trống hoàn toàn"
                if (len(detected_known) == 0 and ood_count == 0)
                else f"Còn {len(detected_known)} kiện trên khay — hãy lấy hết xuống trạm HOME"
            ),
        })

    checklist.append({
        "class_name": "ood",
        "label": "Không có vật thể lạ (OOD)",
        "role": "ood_guard",
        "status": "present" if ood_count == 0 else "error",
        "detail": "Không có vật thể lạ" if ood_count == 0 else f"Phát hiện {ood_count} vật thể lạ trên khay!",
    })

    if ood_count > 0:
        return {
            "frame_ok": False,
            "reason_code": "OOD_DETECTED",
            "message": f"Phát hiện {ood_count} vật thể lạ (OOD) trên khay! Hãy lấy vật lạ ra khỏi khay trước khi tiếp tục.",
            "detected_classes": detected_known,
            "expected_classes": list(expected_classes),
            "ood_count": ood_count,
            "checklist": checklist,
        }

    if det_counter == exp_counter:
        return {
            "frame_ok": True,
            "reason_code": "MATCH",
            "message": "Khay hàng khớp chính xác với yêu cầu.",
            "detected_classes": detected_known,
            "expected_classes": list(expected_classes),
            "ood_count": 0,
            "checklist": checklist,
        }

    # Detailed mismatch explanation
    missing = exp_counter - det_counter
    extra = det_counter - exp_counter

    if phase == "WAITING_HOME_UNLOAD":
        extra_labels = ", ".join(_class_label(c) for c in extra.elements())
        return {
            "frame_ok": False,
            "reason_code": "HOME_TRAY_NOT_EMPTY",
            "message": f"Chưa dỡ hết hàng tại HOME (còn {extra_labels}). Hãy lấy hàng xuống rồi quét lại.",
            "detected_classes": detected_known,
            "expected_classes": [],
            "ood_count": 0,
            "checklist": checklist,
        }

    if phase == "WAITING_PICK_VERIFY":
        if extra and missing:
            extra_lbl = ", ".join(_class_label(c) for c in extra.elements())
            miss_lbl = ", ".join(_class_label(c) for c in missing.elements())
            msg = f"Đặt nhầm hàng: phát hiện {extra_lbl} thay vì {miss_lbl}. Hãy đổi lại đúng kiện."
            code = "WRONG_ITEM"
        elif extra:
            extra_lbl = ", ".join(_class_label(c) for c in extra.elements())
            msg = f"Dư hàng trên khay: phát hiện thêm {extra_lbl} không nằm trong đơn lấy hàng."
            code = "EXTRA_ITEM"
        else:
            miss_lbl = ", ".join(_class_label(c) for c in missing.elements())
            if target_class and missing[target_class] > 0 and len(list(missing.elements())) == 1:
                msg = f"Chưa thấy {_class_label(target_class)} trên khay — hãy đặt hàng lên khay robot."
                code = "TARGET_NOT_LOADED"
            else:
                msg = f"Thiếu hàng trên khay: cần có {miss_lbl}."
                code = "MISSING_COLLECTED_ITEM"
        return {
            "frame_ok": False,
            "reason_code": code,
            "message": msg,
            "detected_classes": detected_known,
            "expected_classes": list(expected_classes),
            "ood_count": 0,
            "checklist": checklist,
        }

    # WAITING_UNLOAD_VERIFY (PUTAWAY)
    if target_class and extra[target_class] > 0:
        msg = f"Vẫn còn {_class_label(target_class)} trên khay — hãy dỡ xuống đúng kệ trước khi robot rời đi."
        code = "TARGET_STILL_ON_TRAY"
    elif missing:
        miss_lbl = ", ".join(_class_label(c) for c in missing.elements())
        msg = f"Cảnh báo lấy nhầm hàng! Thiếu {miss_lbl} (thuộc chặng tiếp theo) trên khay."
        code = "WRONG_ITEM_REMOVED"
    else:
        extra_lbl = ", ".join(_class_label(c) for c in extra.elements())
        msg = f"Khay hàng chưa khớp (còn dư {extra_lbl})."
        code = "EXTRA_ITEM"

    return {
        "frame_ok": False,
        "reason_code": code,
        "message": msg,
        "detected_classes": detected_known,
        "expected_classes": list(expected_classes),
        "ood_count": 0,
        "checklist": checklist,
    }


class WarehouseOpsManager:
    """Thread-safe coordinator for 2-way PUTAWAY and PICKING trips on AMR-01 and LINE-01."""

    def __init__(self, coordinator: FleetCoordinator | None = None):
        self._coordinator = coordinator or fleet_coordinator
        self._lock = threading.RLock()
        self._seq = 0
        self._active_by_robot: dict[str, dict[str, Any]] = {}
        self._recent_trips: list[dict[str, Any]] = []
        self._pending_ws_agv_cmd: dict[str, Any] | None = None

    def reset_for_tests(self) -> None:
        with self._lock:
            self._seq = 0
            self._active_by_robot.clear()
            self._recent_trips.clear()
            self._pending_ws_agv_cmd = None

    def pop_pending_ws_agv_cmd(self) -> dict[str, Any] | None:
        """Atomically consume the latest AGV retry command queued during on_amr_nav_status."""
        with self._lock:
            cmd = self._pending_ws_agv_cmd
            self._pending_ws_agv_cmd = None
            return cmd

    def _next_trip_id(self, mode: str) -> str:
        self._seq += 1
        prefix = "PK" if mode == "PICKING" else "PA"
        return f"{prefix}-{self._seq:04d}"

    def _select_robot(self, requested: Literal["auto", "AMR-01", "LINE-01"]) -> str:
        amr = self._coordinator.get_amr_summary()
        agv = self._coordinator.get_agv_summary()
        amr_online = bool(amr.get("nav2_online"))
        agv_online = bool(agv.get("connected"))
        amr_busy = "AMR-01" in self._active_by_robot
        agv_busy = "LINE-01" in self._active_by_robot

        if requested == "auto":
            if amr_online and not amr_busy:
                return "AMR-01"
            if agv_online and not agv_busy:
                return "LINE-01"
            if amr_busy and agv_busy:
                raise WarehouseOpsError("Cả AMR-01 và LINE-01 đều đang thực hiện chuyến vận hành.", 409)
            raise WarehouseOpsError(
                "Chưa có robot nào trực tuyến sẵn sàng (AMR-01 Nav2 và LINE-01 đều đang ngoại tuyến).",
                409,
            )

        if requested in self._active_by_robot:
            active_id = self._active_by_robot[requested]["trip_id"]
            raise WarehouseOpsError(
                f"{requested} đang bận thực hiện chuyến {active_id}. Hãy hoàn tất hoặc hủy chuyến hiện tại trước.",
                409,
            )

        if requested == "AMR-01" and not amr_online:
            raise WarehouseOpsError("AMR-01 (ROS 2 Nav2) đang ngoại tuyến — không thể phát lệnh chạy.", 409)
        if requested == "LINE-01" and not agv_online:
            raise WarehouseOpsError("LINE-01 (AGV_Ver2) đang ngoại tuyến — bật nguồn xe dò line rồi thử lại.", 409)

        return requested

    def _dispatch_robot_to_station(self, robot_code: str, station: str) -> dict[str, Any]:
        """Dispatch AMR-01 or LINE-01 to ``station`` through fleet_coordinator."""
        if robot_code == "AMR-01":
            code, body, nav_status = self._coordinator.dispatch_amr_command("goto_station", station=station)
            if code >= 400:
                raise WarehouseOpsError(body.get("message", f"Không thể điều hướng AMR-01 tới {station}"), code)
            return {
                "dispatch_status": body.get("status", "success"),
                "dispatch_message": body.get("message", ""),
                "nav_status": nav_status,
                "agv_cmd": None,
            }

        code, body = self._coordinator.dispatch_agv_command("go_to", station=station)
        if code >= 400:
            raise WarehouseOpsError(body.get("message", f"Không thể gửi lệnh LINE-01 tới {station}"), code)
        return {
            "dispatch_status": body.get("status", "success"),
            "dispatch_message": body.get("message", ""),
            "nav_status": body.get("amr_nav_status"),
            "agv_cmd": body.get("command"),
        }

    def _expected_classes_for_trip(self, trip: dict[str, Any]) -> list[str]:
        phase = trip["phase"]
        mode = trip["mode"]
        if phase == "WAITING_HOME_UNLOAD":
            return []
        if mode == "PICKING" and phase == "WAITING_PICK_VERIFY":
            cur_stop = trip["stops"][trip["current_stop_index"]]
            return list(trip["collected_classes"]) + [cur_stop["cargo_class"]]
        if mode == "PUTAWAY" and phase == "WAITING_UNLOAD_VERIFY":
            remaining = [
                s["cargo_class"]
                for idx, s in enumerate(trip["stops"])
                if idx > trip["current_stop_index"]
            ]
            return remaining
        return list(trip["collected_classes"])

    def _current_target_station(self, trip: dict[str, Any]) -> str:
        if trip["phase"] in ("RETURNING_HOME", "WAITING_HOME_UNLOAD"):
            return str(trip.get("return_station") or "HOME")
        idx = trip["current_stop_index"]
        if 0 <= idx < len(trip["stops"]):
            return trip["stops"][idx]["station"]
        return "HOME"

    def _snapshot_trip(self, trip: dict[str, Any]) -> dict[str, Any]:
        stops = [dict(s) for s in trip["stops"]]
        cur_idx = trip["current_stop_index"]
        cur_stop = stops[cur_idx] if 0 <= cur_idx < len(stops) else None
        expected = self._expected_classes_for_trip(trip)
        waiting_verify = trip["phase"] in (
            "WAITING_PICK_VERIFY",
            "WAITING_UNLOAD_VERIFY",
            "WAITING_HOME_UNLOAD",
        )
        ret_st = str(trip.get("return_station") or "HOME")
        route_stations = ["HOME"] + [s["station"] for s in stops] + [ret_st]
        return {
            "trip_id": trip["trip_id"],
            "mode": trip["mode"],
            "robot_code": trip["robot_code"],
            "phase": trip["phase"],
            "waiting_verify": waiting_verify,
            "target_station": self._current_target_station(trip),
            "current_stop_index": cur_idx,
            "total_stops": len(stops),
            "current_stop": cur_stop,
            "stops": stops,
            "route_stations": route_stations,
            "collected_classes": list(trip["collected_classes"]),
            "expected_classes": expected,
            "verify_streak": int(trip["verify_streak"]),
            "required_verify_frames": REQUIRED_VERIFY_FRAMES,
            "dispatch_status": trip["dispatch_status"],
            "dispatch_message": trip["dispatch_message"],
            "last_verify": trip.get("last_verify"),
            "created_at": trip["created_at"],
            "updated_at": trip["updated_at"],
            "completed_at": trip.get("completed_at"),
        }

    def _archive_trip(self, trip: dict[str, Any]) -> None:
        robot_code = trip["robot_code"]
        if self._active_by_robot.get(robot_code) is trip:
            del self._active_by_robot[robot_code]
        self._recent_trips.insert(0, self._snapshot_trip(trip))
        del self._recent_trips[MAX_RECENT_TRIPS:]

    def _find_active_trip(self, trip_id: str) -> dict[str, Any]:
        for trip in self._active_by_robot.values():
            if trip["trip_id"] == trip_id:
                return trip
        raise WarehouseOpsError(f"Không tìm thấy chuyến vận hành đang hoạt động '{trip_id}'.", 404)

    def _adjust_rack_stock(self, db: Session, station_code: str, delta: int) -> int:
        sync_arena_stations_and_products(db)
        loc = db.scalar(select(Location).where(Location.code == station_code))
        if loc is None:
            return 0
        current = max(0, int(loc.stock_qty or 0))
        capacity = max(1, int(loc.capacity or 10))
        if delta > 0:
            loc.stock_qty = min(capacity, current + delta)
        else:
            loc.stock_qty = max(0, current + delta)
        return int(loc.stock_qty)

    # ------------------------------------------------------------------
    # Start trips (PICKING & PUTAWAY)
    # ------------------------------------------------------------------
    def start_picking_trip(
        self,
        db: Session,
        stations: list[str],
        robot: str = "auto",
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        """Start a multi-stop Order Picking trip: HOME -> DE_DO_x [-> DE_DO_y] -> HOME."""
        cleaned: list[str] = []
        for raw in stations:
            st = (raw or "").strip().upper()
            if st not in RACK_CODE_TO_CV_CLASS:
                raise WarehouseOpsError(
                    f"Kệ '{raw}' không hợp lệ để lấy hàng. Chọn trong {', '.join(RACK_ORDER)}.",
                    400,
                )
            if st not in cleaned:
                cleaned.append(st)
        if not cleaned:
            raise WarehouseOpsError("Hãy chọn ít nhất 1 kệ hàng cần lấy.", 400)

        requested_robot = _normalize_robot_code(robot)
        with self._lock:
            robot_code = self._select_robot(requested_robot)
            stops = [
                {
                    "station": st,
                    "cargo_class": RACK_CODE_TO_CV_CLASS[st],
                    "label": _class_label(RACK_CODE_TO_CV_CLASS[st]),
                    "status": "DRIVING" if idx == 0 else "PENDING",
                }
                for idx, st in enumerate(cleaned)
            ]

            first_station = stops[0]["station"]
            dispatch = self._dispatch_robot_to_station(robot_code, first_station)
            now = _now_iso()
            trip: dict[str, Any] = {
                "trip_id": self._next_trip_id("PICKING"),
                "mode": "PICKING",
                "robot_code": robot_code,
                "phase": "DRIVING_TO_STOP",
                "stops": stops,
                "current_stop_index": 0,
                "collected_classes": [],
                "verify_streak": 0,
                "dispatch_status": dispatch["dispatch_status"],
                "dispatch_message": dispatch["dispatch_message"],
                "last_verify": None,
                "dispatched_at": time.monotonic(),
                "created_at": now,
                "updated_at": now,
                "completed_at": None,
            }
            self._active_by_robot[robot_code] = trip

            # If LINE-01 is already parked & idle at first_station, enter verify immediately
            if robot_code == "LINE-01":
                agv = self._coordinator.get_agv_summary()
                if agv.get("station") == first_station and not agv.get("moving") and dispatch["dispatch_status"] == "success":
                    trip["phase"] = "WAITING_PICK_VERIFY"
                    trip["stops"][0]["status"] = "WAITING_VERIFY"

            route_txt = " → ".join(["HOME", *cleaned, "HOME"])
            ev = add_event(
                db,
                event_type="OPS_TRIP_STARTED",
                source="WAREHOUSE_OPS",
                message=f"[{trip['trip_id']}] {robot_code} bắt đầu lấy hàng: {route_txt}",
            )
            db.commit()

            return self._snapshot_trip(trip), {
                "nav_status": dispatch["nav_status"],
                "agv_cmd": dispatch["agv_cmd"],
                "event": ev,
            }

    def start_putaway_trip(
        self,
        db: Session,
        predicted_classes: list[str],
        robot: str = "auto",
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        """Start a 1–3 stop Put-away trip from HOME: HOME -> DE_DO_x [-> DE_DO_y] -> HOME."""
        cleaned: list[str] = []
        for raw in predicted_classes:
            cls_key = (raw or "").strip().lower()
            if cls_key not in CV_CLASS_RACK_MAP:
                raise WarehouseOpsError(f"Loại hàng '{raw}' không hợp lệ để nhập kệ.", 400)
            if cls_key not in cleaned:
                cleaned.append(cls_key)
        if not cleaned:
            raise WarehouseOpsError("Chưa có kiện hàng hợp lệ trên khay để xuất phát.", 400)

        requested_robot = _normalize_robot_code(robot)

        with self._lock:
            robot_code = self._select_robot(requested_robot)
            # Smart anti-conflict ordering: visit racks NOT currently occupied/targeted by the peer robot first,
            # so two robots carrying the same multi-rack cargo (e.g. DE_DO_1 + DE_DO_2) run in parallel instead of waiting.
            peer_code = "LINE-01" if robot_code == "AMR-01" else "AMR-01"
            peer_active_target: str = ""
            peer_occupied_stations: set[str] = set()
            peer_trip = self._active_by_robot.get(peer_code)
            if peer_trip is not None:
                peer_active_target = self._current_target_station(peer_trip)
            peer_summary = (
                self._coordinator.get_agv_summary()
                if peer_code == "LINE-01"
                else self._coordinator.get_amr_summary()
            )
            if peer_summary.get("connected"):
                peer_occupied_stations.update(peer_summary.get("occupied_stations") or [])

            cleaned.sort(
                key=lambda c: (
                    2
                    if CV_CLASS_RACK_MAP[c]["rack_code"] == peer_active_target
                    else (1 if CV_CLASS_RACK_MAP[c]["rack_code"] in peer_occupied_stations else 0),
                    RACK_ORDER.index(CV_CLASS_RACK_MAP[c]["rack_code"]),
                )
            )
            stops = [
                {
                    "station": CV_CLASS_RACK_MAP[cls_key]["rack_code"],
                    "cargo_class": cls_key,
                    "label": _class_label(cls_key),
                    "status": "DRIVING" if idx == 0 else "PENDING",
                }
                for idx, cls_key in enumerate(cleaned)
            ]
            first_station = stops[0]["station"]
            dispatch = self._dispatch_robot_to_station(robot_code, first_station)
            now = _now_iso()
            trip: dict[str, Any] = {
                "trip_id": self._next_trip_id("PUTAWAY"),
                "mode": "PUTAWAY",
                "robot_code": robot_code,
                "phase": "DRIVING_TO_STOP",
                "stops": stops,
                "current_stop_index": 0,
                "collected_classes": list(cleaned),
                "verify_streak": 0,
                "dispatch_status": dispatch["dispatch_status"],
                "dispatch_message": dispatch["dispatch_message"],
                "last_verify": None,
                "dispatched_at": time.monotonic(),
                "created_at": now,
                "updated_at": now,
                "completed_at": None,
            }
            self._active_by_robot[robot_code] = trip

            if robot_code == "LINE-01":
                agv = self._coordinator.get_agv_summary()
                if agv.get("station") == first_station and not agv.get("moving") and dispatch["dispatch_status"] == "success":
                    trip["phase"] = "WAITING_UNLOAD_VERIFY"
                    trip["stops"][0]["status"] = "WAITING_VERIFY"

            route_txt = " → ".join(["HOME", *[s["station"] for s in stops], "HOME"])
            ev = add_event(
                db,
                event_type="OPS_TRIP_STARTED",
                source="WAREHOUSE_OPS",
                message=f"[{trip['trip_id']}] {robot_code} bắt đầu nhập kệ: {route_txt}",
            )
            db.commit()

            return self._snapshot_trip(trip), {
                "nav_status": dispatch["nav_status"],
                "agv_cmd": dispatch["agv_cmd"],
                "event": ev,
            }

    # ------------------------------------------------------------------
    # Telemetry arrival hooks
    # ------------------------------------------------------------------
    def _mark_arrived_locked(self, trip: dict[str, Any]) -> bool:
        """Advance trip from DRIVING_TO_STOP or RETURNING_HOME when robot reaches target."""
        now = _now_iso()
        if trip["phase"] == "DRIVING_TO_STOP":
            idx = trip["current_stop_index"]
            trip["stops"][idx]["status"] = "WAITING_VERIFY"
            trip["phase"] = "WAITING_PICK_VERIFY" if trip["mode"] == "PICKING" else "WAITING_UNLOAD_VERIFY"
            trip["verify_streak"] = 0
            trip["last_verify"] = None
            trip["updated_at"] = now
            return True

        if trip["phase"] == "RETURNING_HOME":
            if trip["mode"] == "PICKING":
                trip["phase"] = "WAITING_HOME_UNLOAD"
                trip["verify_streak"] = 0
                trip["last_verify"] = None
                trip["updated_at"] = now
            else:
                trip["phase"] = "COMPLETED"
                trip["updated_at"] = now
                trip["completed_at"] = now
                self._archive_trip(trip)
            return True

        return False

    def _try_break_swap_deadlock_locked(self) -> bool:
        """Break circular 2-robot station swap deadlock by having free-nav AMR-01 step aside to HOME_STANDBY."""
        amr_trip = self._active_by_robot.get("AMR-01")
        agv_trip = self._active_by_robot.get("LINE-01")
        if amr_trip is None or agv_trip is None:
            return False
        if amr_trip["phase"] not in ("DRIVING_TO_STOP", "RETURNING_HOME"):
            return False
        if agv_trip["phase"] not in ("DRIVING_TO_STOP", "RETURNING_HOME"):
            return False
        if amr_trip.get("yield_sidestep"):
            return False

        amr_sum = self._coordinator.get_amr_summary()
        agv_sum = self._coordinator.get_agv_summary()
        amr_target = self._current_target_station(amr_trip)
        agv_target = self._current_target_station(agv_trip)

        # Circular wait: AMR wants AGV's station AND AGV wants AMR's station
        amr_wants_agv = amr_target in (agv_sum.get("occupied_stations") or [])
        agv_wants_amr = agv_target in (amr_sum.get("occupied_stations") or [])
        if not (amr_wants_agv and agv_wants_amr):
            return False

        # Step AMR-01 aside to HOME_STANDBY so LINE-01 can immediately enter AMR's vacated station
        code, body, nav_status = self._coordinator.dispatch_amr_command("goto_station", station="HOME_STANDBY")
        if code == 200 and nav_status is not None:
            amr_trip["yield_sidestep"] = True
            amr_trip["dispatch_status"] = "sidestep_yield"
            amr_trip["dispatch_message"] = (
                f"Phá deadlock đổi kệ: AMR-01 tạm lùi ra HOME_STANDBY nhường {agv_target} cho LINE-01."
            )
            amr_trip["updated_at"] = _now_iso()
            return True
        return False

    def on_amr_nav_status(self, nav_status: dict[str, Any]) -> bool:
        """Hook called when AMR-01 Nav2 status updates. Returns True if ops state changed."""
        if not isinstance(nav_status, dict):
            return False
        state = str(nav_status.get("state") or "").upper()
        if state != "SUCCEEDED":
            return False
        goal_obj = nav_status.get("goal") if isinstance(nav_status.get("goal"), dict) else {}
        goal_loc = goal_obj.get("location") if isinstance(goal_obj.get("location"), dict) else {}
        goal_code = str(
            nav_status.get("location_code")
            or goal_loc.get("code")
            or self._coordinator.get_amr_summary().get("nav_goal_code")
            or ""
        ).upper()
        if goal_code.startswith("VIA_") or goal_code in ("HOLD", "EXIT"):
            return False  # a via point of AMR-01's lane-aware route, not an arrival
        with self._lock:
            agv_changed = False
            agv_trip = self._active_by_robot.get("LINE-01")
            if agv_trip is not None and agv_trip.get("dispatch_status") == "blocked_conflict":
                # AMR-01 reaching a goal may have freed the station / CENTER crossing LINE-01 waits for.
                agv_changed, retry_cmd = self.on_agv_telemetry()
                if retry_cmd is not None:
                    self._pending_ws_agv_cmd = retry_cmd
            trip = self._active_by_robot.get("AMR-01")
            if trip is None or trip["phase"] not in ("DRIVING_TO_STOP", "RETURNING_HOME"):
                return agv_changed
            # If AMR just finished stepping aside to HOME_STANDBY, let LINE-01 retry first, then re-queue AMR!
            if trip.get("yield_sidestep"):
                trip["yield_sidestep"] = False
                _, retry_cmd = self.on_agv_telemetry()
                if retry_cmd is not None:
                    self._pending_ws_agv_cmd = retry_cmd
                orig_target = self._current_target_station(trip)
                dispatch = self._dispatch_robot_to_station("AMR-01", orig_target)
                trip["dispatch_status"] = dispatch["dispatch_status"]
                trip["dispatch_message"] = dispatch["dispatch_message"]
                trip["updated_at"] = _now_iso()
                return True
            # Confirm AMR is actually near target station (or nav_status target matches)
            target_st = self._current_target_station(trip)
            amr = self._coordinator.get_amr_summary()
            if goal_code and goal_code != target_st and amr.get("station") != target_st:
                return agv_changed
            return self._mark_arrived_locked(trip) or agv_changed

    def on_agv_telemetry(self) -> tuple[bool, dict[str, Any] | None]:
        """Hook called on LINE-01 telemetry. Returns (changed, retry_agv_cmd)."""
        with self._lock:
            trip = self._active_by_robot.get("LINE-01")
            if trip is None or trip["phase"] not in ("DRIVING_TO_STOP", "RETURNING_HOME"):
                return False, None

            target_st = self._current_target_station(trip)

            # Retry dispatch if previously blocked by fleet_coordinator anti-collision
            if trip["dispatch_status"] == "blocked_conflict":
                code, body = self._coordinator.dispatch_agv_command("go_to", station=target_st)
                if code == 200 and body.get("status") == "success":
                    trip["dispatch_status"] = "success"
                    trip["dispatch_message"] = body.get("message", "")
                    trip["dispatched_at"] = time.monotonic()
                    trip["updated_at"] = _now_iso()
                    return True, body.get("command")
                # Check if circular swap deadlock occurred while waiting
                if self._try_break_swap_deadlock_locked():
                    return True, None
                return False, None

            agv = self._coordinator.get_agv_summary()
            if agv.get("station") == target_st and not agv.get("moving"):
                changed = self._mark_arrived_locked(trip)
                return changed, None
            return False, None

    # ------------------------------------------------------------------
    # AI verification, manual override, cancel
    # ------------------------------------------------------------------
    def _advance_after_verified_locked(
        self,
        db: Session,
        trip: dict[str, Any],
        via_override: bool,
        reason: str | None = None,
    ) -> dict[str, Any]:
        """Commit stock delta for current verified stop and dispatch next leg."""
        now = _now_iso()
        phase = trip["phase"]
        mode = trip["mode"]
        robot_code = trip["robot_code"]
        inventory_changed = False
        nav_status = None
        agv_cmd = None
        suffix = f" (thủ công: {reason})" if via_override and reason else (" (xác nhận thủ công)" if via_override else " (AI xác nhận 2/2)")

        if phase == "WAITING_HOME_UNLOAD":
            trip["phase"] = "COMPLETED"
            trip["updated_at"] = now
            trip["completed_at"] = now
            trip["verify_streak"] = 0
            ev = add_event(
                db,
                event_type="OPS_TRIP_COMPLETED",
                source="WAREHOUSE_OPS",
                message=f"[{trip['trip_id']}] {robot_code} đã giao hàng về HOME và dỡ khay xong{suffix}.",
            )
            self._archive_trip(trip)
            db.commit()
            return {
                "completed": True,
                "inventory_changed": False,
                "nav_status": None,
                "agv_cmd": None,
                "event": ev,
                "message": f"Hoàn tất chuyến {trip['trip_id']} tại HOME{suffix}.",
            }

        idx = trip["current_stop_index"]
        stop = trip["stops"][idx]
        station = stop["station"]
        cargo_class = stop["cargo_class"]
        stop["status"] = "DONE"
        trip["verify_streak"] = 0
        trip["last_verify"] = None

        if mode == "PICKING":
            new_qty = self._adjust_rack_stock(db, station, delta=-1)
            inventory_changed = True
            trip["collected_classes"].append(cargo_class)
            action_msg = f"đã lấy {_class_label(cargo_class)} tại {station} (tồn kệ còn {new_qty})"
        else:
            new_qty = self._adjust_rack_stock(db, station, delta=+1)
            inventory_changed = True
            if cargo_class in trip["collected_classes"]:
                trip["collected_classes"].remove(cargo_class)
            action_msg = f"đã nhập {_class_label(cargo_class)} vào {station} (tồn kệ = {new_qty})"

        next_idx = idx + 1
        if next_idx < len(trip["stops"]):
            trip["current_stop_index"] = next_idx
            trip["stops"][next_idx]["status"] = "DRIVING"
            trip["phase"] = "DRIVING_TO_STOP"
            next_station = trip["stops"][next_idx]["station"]
            dispatch = self._dispatch_robot_to_station(robot_code, next_station)
            trip["dispatch_status"] = dispatch["dispatch_status"]
            trip["dispatch_message"] = dispatch["dispatch_message"]
            trip["dispatched_at"] = time.monotonic()
            trip["updated_at"] = now
            nav_status = dispatch["nav_status"]
            agv_cmd = dispatch["agv_cmd"]
            next_msg = f"→ tiếp tục sang {next_station}"
        else:
            trip["phase"] = "RETURNING_HOME"
            return_station = "HOME"
            if robot_code == "AMR-01":
                agv_sum = self._coordinator.get_agv_summary()
                agv_trip = self._active_by_robot.get("LINE-01")
                # Every LINE-01 trip ends on HOME and LINE-01 cannot drive around a parked AMR-01:
                # while it still has a trip running, AMR-01 parks beside HOME instead of on it.
                agv_heading_home = agv_trip is not None
                if agv_sum.get("connected") and (
                    "HOME" in (agv_sum.get("occupied_stations") or []) or agv_heading_home
                ):
                    return_station = "HOME_STANDBY"
            trip["return_station"] = return_station
            dispatch = self._dispatch_robot_to_station(robot_code, return_station)
            trip["dispatch_status"] = dispatch["dispatch_status"]
            trip["dispatch_message"] = dispatch["dispatch_message"]
            trip["dispatched_at"] = time.monotonic()
            trip["updated_at"] = now
            nav_status = dispatch["nav_status"]
            agv_cmd = dispatch["agv_cmd"]
            next_msg = (
                "→ về vị trí chờ cạnh HOME (LINE-01 đang đỗ HOME)"
                if return_station == "HOME_STANDBY"
                else "→ tự động quay về HOME"
            )

        # Check for 2-robot circular station swap deadlock (both after next_stop and returning home)
        if self._try_break_swap_deadlock_locked():
            nav_status = self._coordinator.navigation_state.get_status()

        ev = add_event(
            db,
            event_type="OPS_STOP_VERIFIED",
            source="WAREHOUSE_OPS",
            message=f"[{trip['trip_id']}] {robot_code} {action_msg}{suffix} {next_msg}.",
        )
        db.commit()
        return {
            "completed": False,
            "inventory_changed": inventory_changed,
            "nav_status": nav_status,
            "agv_cmd": agv_cmd,
            "event": ev,
            "message": f"Đã xác nhận tại {station}{suffix} {next_msg}.",
        }

    def apply_verification_result(
        self,
        db: Session,
        trip_id: str,
        recognition: dict[str, Any],
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        """Process a CV predict_image() result for a trip currently waiting for AI verification."""
        with self._lock:
            trip = self._find_active_trip(trip_id)
            if trip["phase"] not in ("WAITING_PICK_VERIFY", "WAITING_UNLOAD_VERIFY", "WAITING_HOME_UNLOAD"):
                raise WarehouseOpsError(
                    f"Chuyến {trip_id} đang ở trạng thái {trip['phase']}, chưa dừng tại điểm chờ xác nhận AI.",
                    409,
                )

            expected = self._expected_classes_for_trip(trip)
            cur_stop = (
                trip["stops"][trip["current_stop_index"]]
                if 0 <= trip["current_stop_index"] < len(trip["stops"])
                else None
            )
            target_cls = cur_stop["cargo_class"] if cur_stop else None

            eval_res = evaluate_tray_verification(
                mode=trip["mode"],
                phase=trip["phase"],
                expected_classes=expected,
                collected_classes=list(trip["collected_classes"]),
                target_class=target_cls,
                recognition=recognition,
            )

            if eval_res["frame_ok"]:
                trip["verify_streak"] += 1
            else:
                trip["verify_streak"] = 0

            eval_res["verify_streak"] = trip["verify_streak"]
            eval_res["required_verify_frames"] = REQUIRED_VERIFY_FRAMES
            trip["last_verify"] = eval_res
            trip["updated_at"] = _now_iso()

            if eval_res["frame_ok"] and trip["verify_streak"] >= REQUIRED_VERIFY_FRAMES:
                effects = self._advance_after_verified_locked(db, trip, via_override=False)
                return {
                    "verified": True,
                    "advanced": True,
                    "completed": effects["completed"],
                    "verify_streak": REQUIRED_VERIFY_FRAMES,
                    "required_verify_frames": REQUIRED_VERIFY_FRAMES,
                    "message": effects["message"],
                    "evaluation": eval_res,
                    "trip": self._snapshot_trip(trip),
                    "recognition": recognition,
                }, effects

            msg = eval_res["message"]
            if eval_res["frame_ok"]:
                msg = (
                    f"Khung hình 1/{REQUIRED_VERIFY_FRAMES} khớp yêu cầu — "
                    "quét thêm 1 khung hình nữa để xác nhận và tự động di chuyển."
                )

            return {
                "verified": False,
                "advanced": False,
                "completed": False,
                "verify_streak": trip["verify_streak"],
                "required_verify_frames": REQUIRED_VERIFY_FRAMES,
                "message": msg,
                "evaluation": eval_res,
                "trip": self._snapshot_trip(trip),
                "recognition": recognition,
            }, {
                "inventory_changed": False,
                "nav_status": None,
                "agv_cmd": None,
                "event": None,
            }

    def override_current_step(
        self,
        db: Session,
        trip_id: str,
        reason: str | None = None,
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        """Operator escape hatch: manually verify the waiting step and advance."""
        with self._lock:
            trip = self._find_active_trip(trip_id)
            if trip["phase"] not in ("WAITING_PICK_VERIFY", "WAITING_UNLOAD_VERIFY", "WAITING_HOME_UNLOAD"):
                raise WarehouseOpsError(
                    f"Chuyến {trip_id} đang ở trạng thái {trip['phase']}, không thể xác nhận thủ công lúc này.",
                    409,
                )
            effects = self._advance_after_verified_locked(db, trip, via_override=True, reason=reason)
            return {
                "verified": True,
                "overridden": True,
                "advanced": True,
                "completed": effects["completed"],
                "message": effects["message"],
                "trip": self._snapshot_trip(trip),
            }, effects

    def cancel_trip(
        self,
        db: Session,
        trip_id: str,
        reason: str | None = None,
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        with self._lock:
            trip = self._find_active_trip(trip_id)
            robot_code = trip["robot_code"]
            nav_status = None
            agv_cmd = None
            if robot_code == "AMR-01":
                _, _, nav_status = self._coordinator.dispatch_amr_command("cancel")
            else:
                _, body = self._coordinator.dispatch_agv_command("stop")
                agv_cmd = body.get("command")

            now = _now_iso()
            trip["phase"] = "CANCELLED"
            trip["updated_at"] = now
            trip["completed_at"] = now
            trip["verify_streak"] = 0
            reason_txt = f" ({reason})" if reason else ""
            ev = add_event(
                db,
                event_type="OPS_TRIP_CANCELLED",
                source="WAREHOUSE_OPS",
                message=f"[{trip['trip_id']}] Đã hủy chuyến của {robot_code}{reason_txt}.",
            )
            self._archive_trip(trip)
            db.commit()
            return {
                "cancelled": True,
                "message": f"Đã hủy chuyến {trip['trip_id']} và dừng {robot_code}.",
                "trip": self._snapshot_trip(trip),
            }, {
                "nav_status": nav_status,
                "agv_cmd": agv_cmd,
                "event": ev,
            }

    # ------------------------------------------------------------------
    # State snapshot
    # ------------------------------------------------------------------
    def get_active_trip_for_robot(self, robot_code: str) -> dict[str, Any] | None:
        with self._lock:
            trip = self._active_by_robot.get(robot_code)
            return self._snapshot_trip(trip) if trip else None

    def get_state(self) -> dict[str, Any]:
        with self._lock:
            amr = self._coordinator.get_amr_summary()
            agv = self._coordinator.get_agv_summary()
            active_trips = [self._snapshot_trip(t) for t in self._active_by_robot.values()]
            return {
                "active_trips": active_trips,
                "active_by_robot": {
                    code: self._snapshot_trip(trip)
                    for code, trip in self._active_by_robot.items()
                },
                "recent_trips": list(self._recent_trips),
                "robots": {
                    "AMR-01": {
                        "connected": bool(amr.get("nav2_online")),
                        "station": amr.get("station"),
                        "nav_state": amr.get("nav_state"),
                        "battery_pct": amr.get("battery_pct"),
                        "busy": "AMR-01" in self._active_by_robot,
                    },
                    "LINE-01": {
                        "connected": bool(agv.get("connected")),
                        "station": agv.get("station"),
                        "state": agv.get("state"),
                        "battery_pct": agv.get("battery_pct"),
                        "busy": "LINE-01" in self._active_by_robot,
                    },
                },
                "stations": list(AMR_STATION_COORDS.keys()),
            }


warehouse_ops = WarehouseOpsManager()
