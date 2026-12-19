"""1-Click Automated 2-Robot Collision Avoidance & Full Rotation Test Suite.

Runs real-robot test scenarios on AMR-01 (Nav2) + LINE-01 (AGV_Ver2) through
FleetCoordinator and WarehouseOpsManager, sampling 5 Hz safety metrics
(min_peer_distance_m, yields, station locks, CENTER mutex, AGV brakes) and
saving JSON/CSV reports for thesis benchmarking.
"""
from __future__ import annotations

import csv
import io
import json
import math
import subprocess
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Literal, Optional

from app.db.database import SessionLocal
from app.services.fleet_coordinator import (
    AMR_HOME_STANDBY_COORDS,
    AMR_STATION_COORDS,
    FleetCoordinator,
    fleet_coordinator,
)
from app.services.warehouse_ops import WarehouseOpsError, WarehouseOpsManager, warehouse_ops

ScenarioId = Literal[
    "station_lock",
    "center_mutex",
    "proximity_yield",
    "bent_swap_90",
    "center_block_reverse",
    "full_rotation_2robot",
    "collision_suite",
    "all_suite",
]

SCENARIO_META: dict[str, dict[str, str]] = {
    "station_lock": {
        "title": "Bài 1 · Khóa trạm cùng đích (DE_DO_1)",
        "description": "LINE-01 vào DE_DO_1 trước, AMR-01 cùng gọi DE_DO_1 phải tự xếp hàng chờ rồi tự chạy khi LINE-01 rời kệ.",
    },
    "center_mutex": {
        "title": "Bài 2 · Cắt mặt ngã tư CENTER",
        "description": "LINE-01 chạy HOME → DE_DO_1 đồng thời AMR-01 chạy DE_DO_2 → DE_DO_3, kiểm tra chống cắt mặt và khoảng cách tối thiểu.",
    },
    "proximity_yield": {
        "title": "Bài 3 · Đổi chỗ thẳng HOME ↔ DE_DO_1",
        "description": "2 xe đổi chỗ cùng lúc: LINE-01 chạy thẳng HOME → DE_DO_1, AMR-01 né khỏi line và đi vòng ngoài về HOME.",
    },
    "bent_swap_90": {
        "title": "Bài 5 · Đổi chỗ rẽ 90° qua CENTER (DE_DO_1 ↔ DE_DO_3)",
        "description": "LINE-01 chạy gập góc DE_DO_3 → CENTER → DE_DO_1 đồng thời AMR-01 đi DE_DO_1 → DE_DO_3, kiểm tra né khúc rẽ 90° không kẹt góc khuỷu.",
    },
    "center_block_reverse": {
        "title": "Bài 6 · Khóa CENTER chiều ngược (chặn rẽ 90°)",
        "description": "AMR-01 đỗ yên tại CENTER, thử gửi LINE-01 rẽ 90° HOME → DE_DO_2 phải bị chặn blocked_conflict rồi tự mở khi AMR-01 rời CENTER.",
    },
    "full_rotation_2robot": {
        "title": "Bài 4 · Full Rotation 2 Robot (2 chiều)",
        "description": "2 xe cùng chở Hình trụ + Hộp chữ nhật tự chia kệ song song, về HOME/HOME_STANDBY rồi chạy tiếp đơn lấy hàng đa kệ.",
    },
    "collision_suite": {
        "title": "Chạy trọn bộ chống va chạm (5 bài: 1→2→3→5→6)",
        "description": "Chạy lần lượt tất cả 5 bài kiểm thử chống va chạm (bỏ qua Bài 4 vận hành kho) và xuất báo cáo tổng hợp.",
    },
    "all_suite": {
        "title": "Chạy trọn bộ 6 bài liên tiếp (Full Suite)",
        "description": "Tự động chạy lần lượt Bài 1 → 2 → 3 → 5 → 6 → Bài 4 và xuất bảng báo cáo tổng hợp ĐẠT / KHÔNG ĐẠT.",
    },
}

REPORTS_DIR = Path(__file__).resolve().parents[2] / "data" / "fleet_test_reports"
# Centre-to-centre floor for "no collision". Side contact is ~0.28 m (half widths 0.145 + 0.135) and
# head-on contact ~0.36 m (AMR nose 0.21 + AGV half 0.15); the 16/12 CENTER crash logged 0.29 m and
# still passed at the old 0.24 m. 0.32 m flags that while leaving ~4 cm for pose noise.
SAFE_COLLISION_FLOOR_M = 0.32
SUITE_VERSION = "2.1"


def _resolve_git_sha() -> str:
    try:
        repo_root = Path(__file__).resolve().parents[4]
        out = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=str(repo_root),
            stderr=subprocess.DEVNULL,
            timeout=2.0,
            text=True,
        ).strip()
        return out or "unknown"
    except Exception:
        return "unknown"


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _clock_hms() -> str:
    return datetime.now().strftime("%H:%M:%S")


class FleetTestError(Exception):
    def __init__(self, message: str, status_code: int = 409):
        super().__init__(message)
        self.status_code = status_code


class FleetTestRunner:
    """Thread-safe 1-click test orchestrator for AMR-01 + LINE-01."""

    def __init__(
        self,
        coordinator: Optional[FleetCoordinator] = None,
        ops: Optional[WarehouseOpsManager] = None,
        reports_dir: Optional[Path] = None,
    ):
        self._coord = coordinator or fleet_coordinator
        self._ops = ops or warehouse_ops
        self._reports_dir = reports_dir or REPORTS_DIR
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._dispatch_hook: Optional[Callable[[dict[str, Any]], None]] = None

        self._active_run: Optional[dict[str, Any]] = None
        self._recent_reports: list[dict[str, Any]] = []
        self._poll_interval_sec: float = 0.2
        self._load_recent_reports()

    def reset_for_tests(self, reports_dir: Optional[Path] = None, poll_interval_sec: float = 0.05) -> None:
        self.stop(engage_estop=False)
        with self._lock:
            if reports_dir is not None:
                self._reports_dir = reports_dir
            self._poll_interval_sec = poll_interval_sec
            self._active_run = None
            self._recent_reports = []
            self._dispatch_hook = None

    def _load_recent_reports(self) -> None:
        if not self._reports_dir.is_dir():
            return
        items: list[dict[str, Any]] = []
        for f in sorted(self._reports_dir.glob("fleet_test_*.json"), reverse=True)[:15]:
            try:
                data = json.loads(f.read_text(encoding="utf-8"))
                if isinstance(data, dict) and data.get("run_id"):
                    items.append(data)
            except Exception:
                continue
        self._recent_reports = items

    def _emit(self, payload: dict[str, Any]) -> None:
        hook = self._dispatch_hook
        if hook is not None:
            try:
                hook(payload)
            except Exception:
                pass

    def _sample_metrics_locked(self, run: dict[str, Any]) -> dict[str, Any]:
        st = self._coord.get_state()
        dist = st.get("peer_distance_m")
        m = run["metrics"]
        if isinstance(dist, (int, float)) and math.isfinite(dist):
            d_val = round(float(dist), 3)
            m["last_peer_distance_m"] = d_val
            if m["min_peer_distance_m"] is None or d_val < m["min_peer_distance_m"]:
                m["min_peer_distance_m"] = d_val
            if run.get("_sub_min_dist") is None or d_val < run["_sub_min_dist"]:
                run["_sub_min_dist"] = d_val

        yielding_now = bool(st.get("yielding_for_agv"))
        if yielding_now and not run["_prev_yielding"]:
            m["yield_events"] += 1
            run["_sub_yields"] = int(run.get("_sub_yields", 0)) + 1
        run["_prev_yielding"] = yielding_now

        queued_now = bool(st.get("queued_amr_command"))
        if queued_now and not run["_prev_queued"]:
            m["station_lock_events"] += 1
        run["_prev_queued"] = queued_now

        agv_info = st.get("agv") or {}
        agv_moving = bool(agv_info.get("moving"))
        agv_off_line = bool(agv_info.get("off_line"))
        if agv_off_line and not run.get("_prev_agv_off_line"):
            m["agv_offline_events"] = int(m.get("agv_offline_events", 0)) + 1
            run["steps"].append({
                "ts": _clock_hms(),
                "step": "Cảnh báo line",
                "status": "WARN",
                "detail": (
                    f"LINE-01 mất vạch ({agv_info.get('state', 'DEAD_RECKONING')}) — "
                    "đã kích hoạt giữ AMR-01 an toàn cho tới khi bám lại line."
                ),
                "peer_distance_m": st.get("peer_distance_m"),
            })
        run["_prev_agv_off_line"] = agv_off_line

        pending_agv = st.get("pending_agv_command") or {}
        reason_str = str(pending_agv.get("reason", ""))
        if str(pending_agv.get("cmd", "")).upper() == "STOP" and (
            "proximity" in reason_str or "lane_ahead" in reason_str or "offline_guard" in reason_str
        ):
            cmd_id = int(pending_agv.get("cmd_id") or 0)
            if cmd_id > run["_last_agv_brake_id"]:
                run["_last_agv_brake_id"] = cmd_id
                m["agv_brake_events"] += 1
                run["_sub_agv_brakes"] = int(run.get("_sub_agv_brakes", 0)) + 1
                if agv_moving:
                    run["_pending_brake_probe"] = {
                        "cmd_id": cmd_id,
                        "reason": reason_str,
                        "ts": time.monotonic(),
                        "x": float(agv_info.get("x", 0.0) or 0.0),
                        "y": float(agv_info.get("y", 0.0) or 0.0),
                    }

        probe = run.get("_pending_brake_probe")
        if probe is not None:
            elapsed_s = time.monotonic() - probe["ts"]
            if not agv_moving:
                latency_ms = round(elapsed_s * 1000.0, 1)
                coast_m = round(
                    math.hypot(
                        float(agv_info.get("x", 0.0) or 0.0) - probe["x"],
                        float(agv_info.get("y", 0.0) or 0.0) - probe["y"],
                    ),
                    3,
                )
                samples = m.setdefault("brake_samples", [])
                samples.append({
                    "cmd_id": probe["cmd_id"],
                    "reason": probe["reason"],
                    "latency_ms": latency_ms,
                    "coast_m": coast_m,
                })
                if m.get("max_agv_stop_latency_ms") is None or latency_ms > m["max_agv_stop_latency_ms"]:
                    m["max_agv_stop_latency_ms"] = latency_ms
                if m.get("max_agv_brake_coast_m") is None or coast_m > m["max_agv_brake_coast_m"]:
                    m["max_agv_brake_coast_m"] = coast_m
                run["_pending_brake_probe"] = None
            elif elapsed_s > 4.0:
                run["_pending_brake_probe"] = None

        return st

    def _log_step(self, run: dict[str, Any], step: str, detail: str, status: str = "INFO") -> None:
        with self._lock:
            st = self._sample_metrics_locked(run)
            entry = {
                "ts": _clock_hms(),
                "step": step,
                "status": status,
                "detail": detail,
                "peer_distance_m": st.get("peer_distance_m"),
            }
            run["steps"].append(entry)
            run["current_step"] = f"{step}: {detail}"
            run["updated_at"] = _now_iso()
        self._emit({"ops_update": False, "test_update": True})

    def _sleep_and_sample(self, run: dict[str, Any], duration_sec: float) -> bool:
        """Sleep up to ``duration_sec`` while sampling 5 Hz metrics. Returns False if stopped."""
        deadline = time.monotonic() + max(0.0, duration_sec)
        while time.monotonic() < deadline:
            if self._stop_event.is_set():
                return False
            with self._lock:
                self._sample_metrics_locked(run)
            time.sleep(min(self._poll_interval_sec, max(0.01, deadline - time.monotonic())))
        return not self._stop_event.is_set()

    def _is_amr_at(self, station: str) -> bool:
        amr = self._coord.get_amr_summary()
        if not amr.get("connected"):
            return False
        nav_state = str(amr.get("nav_state") or "").upper()
        if nav_state in ("SENDING", "NAVIGATING"):
            return False
        if station == "HOME_STANDBY":
            # Check raw ROS pose distance to AMR_HOME_STANDBY_COORDS, or a completed HOME_STANDBY goal
            pose = self._coord.ros_state.get_pose() or {}
            dx = float(pose.get("x", 99.0)) - AMR_HOME_STANDBY_COORDS["x"]
            dy = float(pose.get("y", 99.0)) - AMR_HOME_STANDBY_COORDS["y"]
            goal_done = (
                nav_state == "SUCCEEDED"
                and amr.get("nav_goal_code") == "HOME_STANDBY"
                and not amr.get("route_active")
            )
            return math.hypot(dx, dy) <= 0.25 or goal_done
        return amr.get("station") == station

    def _is_agv_at(self, station: str) -> bool:
        agv = self._coord.get_agv_summary()
        return bool(agv.get("connected") and agv.get("station") == station and not agv.get("moving"))

    def _wait_until(
        self,
        run: dict[str, Any],
        predicate: Callable[[], bool],
        timeout_sec: float,
        label: str,
    ) -> bool:
        deadline = time.monotonic() + max(1.0, timeout_sec)
        while time.monotonic() < deadline:
            if self._stop_event.is_set():
                return False
            with self._lock:
                self._sample_metrics_locked(run)
            if predicate():
                return True
            time.sleep(self._poll_interval_sec)
        self._log_step(
            run,
            "Timeout",
            f"Quá thời gian ({timeout_sec:.0f}s) khi chờ: {label} — {self._robots_snapshot()}",
            "FAIL",
        )
        return False

    def _robots_snapshot(self) -> str:
        """What the arrival checks saw at the moment of a timeout (to tell which robot blocked it)."""
        amr = self._coord.get_amr_summary()
        agv = self._coord.get_agv_summary()
        return (
            f"AMR-01: {'online' if amr.get('connected') else 'OFFLINE'}, nav={amr.get('nav_state')}, "
            f"trạm={amr.get('station') or '—'}, đích={amr.get('target_station') or '—'}; "
            f"LINE-01: {'online' if agv.get('connected') else 'OFFLINE'}, state={agv.get('state')}, "
            f"trạm={agv.get('station') or '—'}, đích={agv.get('target_station') or '—'}, "
            f"đang chạy={'có' if agv.get('moving') else 'không'}"
        )

    def _send_amr(self, station: str) -> tuple[int, dict[str, Any]]:
        code, body, nav_status = self._coord.dispatch_amr_command("goto_station", station=station)
        if nav_status is not None:
            self._emit({"nav_status": nav_status})
        return code, body

    def _send_agv(self, station: str) -> tuple[int, dict[str, Any]]:
        code, body = self._coord.dispatch_agv_command("go_to", station=station)
        if body.get("command") is not None or body.get("amr_nav_status") is not None:
            self._emit({
                "agv_cmd": body.get("command"),
                "nav_status": body.get("amr_nav_status"),
            })
        return code, body

    def _agv_goal_check(
        self,
        run: dict[str, Any],
        step: str,
        station: str,
        accepted: bool = False,
    ) -> Callable[[], bool]:
        """Predicate "LINE-01 is at ``station``" that keeps re-sending a go_to the coordinator blocked.

        The 4-layer coordinator rejects (never queues) an AGV command into a station or CENTER that
        AMR-01 still holds; without a retry LINE-01 would wait at its old station until the timeout.
        """
        state = {"accepted": accepted, "last_try": 0.0, "logged_block": False}

        def _check() -> bool:
            if self._is_agv_at(station):
                state["accepted"] = True
                return True
            if state["accepted"]:
                return False
            now = time.monotonic()
            if now - state["last_try"] < 0.5:
                return False
            state["last_try"] = now
            _, res = self._send_agv(station)
            if res.get("status") == "success":
                state["accepted"] = True
                if state["logged_block"]:
                    self._log_step(run, step, f"Đường đã thoáng — LINE-01 nhận lệnh → {station}.")
            elif not state["logged_block"]:
                state["logged_block"] = True
                self._log_step(run, step, f"LINE-01 chờ đường thoáng để đi {station}: {res.get('message', res.get('status'))}")
            return False

        return _check

    # ------------------------------------------------------------------
    # Scenarios
    # ------------------------------------------------------------------
    def _run_station_lock(self, run: dict[str, Any], timeout_sec: float) -> dict[str, Any]:
        self._log_step(run, "Bài 1", "Gửi LINE-01 tới DE_DO_1 để giữ khóa trạm.")
        _, agv_res = self._send_agv("DE_DO_1")
        if agv_res.get("status") == "blocked_conflict":
            # AMR might already be sitting on DE_DO_1 — clear AMR to HOME_STANDBY first
            self._log_step(run, "Bài 1", "AMR-01 đang ở DE_DO_1 — di chuyển AMR-01 ra HOME_STANDBY trước.")
            self._send_amr("HOME_STANDBY")
            if not self._wait_until(run, lambda: self._is_amr_at("HOME_STANDBY"), timeout_sec, "AMR-01 về HOME_STANDBY"):
                return {"scenario": "station_lock", "passed": False, "summary": "AMR-01 không rời được DE_DO_1"}
            self._send_agv("DE_DO_1")

        if not self._sleep_and_sample(run, min(0.8, timeout_sec * 0.1)):
            return {"scenario": "station_lock", "passed": False, "summary": "Đã dừng bởi người dùng"}

        self._log_step(run, "Bài 1", "Cùng lúc gửi AMR-01 tới DE_DO_1 — kiểm tra khóa trạm xếp hàng.")
        _, amr_res = self._send_amr("DE_DO_1")
        lock_triggered = amr_res.get("status") == "queued_conflict"
        if lock_triggered:
            with self._lock:
                run["metrics"]["station_lock_events"] = max(1, run["metrics"]["station_lock_events"])
            self._log_step(run, "Bài 1", f"ĐẠT khóa trạm: {amr_res.get('message', 'AMR đang xếp hàng chờ')}", "PASS")
        else:
            self._log_step(run, "Bài 1", f"Cảnh báo: AMR không vào queued_conflict (status={amr_res.get('status')})", "WARN")

        if not self._wait_until(run, lambda: self._is_agv_at("DE_DO_1"), timeout_sec, "LINE-01 tới DE_DO_1"):
            return {"scenario": "station_lock", "passed": False, "summary": "LINE-01 không tới kịp DE_DO_1"}

        self._log_step(run, "Bài 1", "LINE-01 đã tới DE_DO_1 → cho LINE-01 quay về HOME để giải phóng khóa.")
        self._send_agv("HOME")

        if not self._wait_until(run, lambda: self._is_amr_at("DE_DO_1"), timeout_sec, "AMR-01 tự thoát hàng đợi tới DE_DO_1"):
            return {"scenario": "station_lock", "passed": False, "summary": "AMR-01 không tự chạy tới DE_DO_1 sau khi mở khóa"}

        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        safe = min_d is None or min_d >= SAFE_COLLISION_FLOOR_M
        passed = lock_triggered and safe
        self._log_step(
            run,
            "Bài 1",
            f"Hoàn tất Bài 1 ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "station_lock",
            "passed": passed,
            "summary": f"Khóa trạm={'OK' if lock_triggered else 'MISS'}, min_dist={min_d} m",
        }

    def _run_center_mutex(self, run: dict[str, Any], timeout_sec: float) -> dict[str, Any]:
        self._log_step(run, "Bài 2", "Chuẩn bị vị trí: đưa LINE-01 → HOME và AMR-01 → DE_DO_2.")
        self._send_amr("DE_DO_2")
        agv_home = self._agv_goal_check(run, "Bài 2", "HOME")
        if not self._wait_until(
            run,
            lambda: all([agv_home(), self._is_amr_at("DE_DO_2")]),
            timeout_sec,
            "LINE-01 ở HOME và AMR-01 ở DE_DO_2",
        ):
            return {"scenario": "center_mutex", "passed": False, "summary": "Không vào được vị trí chuẩn bị"}

        self._log_step(run, "Bài 2", "Phát lệnh cắt mặt đồng thời: LINE-01 → DE_DO_1 và AMR-01 → DE_DO_3 (qua CENTER).")
        _, agv_res = self._send_agv("DE_DO_1")
        _, amr_res = self._send_amr("DE_DO_3")
        amr_route = amr_res.get("route") or {}
        route_avoids_line = bool(
            amr_route.get("hold")
            or any(leg.get("code") != "DE_DO_3" for leg in (amr_route.get("legs") or []))
        )
        if (
            agv_res.get("status") == "blocked_conflict"
            or amr_res.get("status") == "queued_conflict"
            or route_avoids_line
        ):
            with self._lock:
                run["metrics"]["center_mutex_events"] += 1
            self._log_step(
                run,
                "Bài 2",
                "Bộ chống cắt mặt CENTER đã kích hoạt: AMR-01 tự chờ cạnh line hoặc đi vòng ngoài an toàn.",
                "PASS",
            )

        agv_de_do_1 = self._agv_goal_check(
            run, "Bài 2", "DE_DO_1", accepted=agv_res.get("status") == "success",
        )
        if not self._wait_until(
            run,
            lambda: all([agv_de_do_1(), self._is_amr_at("DE_DO_3")]),
            timeout_sec,
            "LINE-01 tới DE_DO_1 và AMR-01 tới DE_DO_3",
        ):
            return {"scenario": "center_mutex", "passed": False, "summary": "1 trong 2 xe không về tới đích"}

        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        passed = min_d is None or min_d >= SAFE_COLLISION_FLOOR_M
        self._log_step(
            run,
            "Bài 2",
            f"Hoàn tất Bài 2 ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "center_mutex",
            "passed": passed,
            "summary": f"Cả 2 xe qua ngã tư an toàn · min_dist={min_d} m",
        }

    def _run_proximity_yield(self, run: dict[str, Any], timeout_sec: float) -> dict[str, Any]:
        self._log_step(run, "Bài 3", "Chuẩn bị đối đầu: đưa LINE-01 → HOME và AMR-01 → DE_DO_1.")
        self._send_amr("DE_DO_1")
        agv_home = self._agv_goal_check(run, "Bài 3", "HOME")
        if not self._wait_until(
            run,
            lambda: all([agv_home(), self._is_amr_at("DE_DO_1")]),
            timeout_sec,
            "LINE-01 ở HOME và AMR-01 ở DE_DO_1",
        ):
            return {"scenario": "proximity_yield", "passed": False, "summary": "Không vào được vị trí đối đầu"}

        yields_before = run["metrics"]["yield_events"]
        self._log_step(
            run,
            "Bài 3",
            "Cho 2 xe đổi chỗ cùng lúc: LINE-01 → DE_DO_1 chạy thẳng, AMR-01 → HOME né khỏi line và đi vòng ngoài.",
        )
        # Parallel swap: AMR-01's HOME is queued only until LINE-01 leaves it; LINE-01 is not held
        # because AMR-01 is on its way out of DE_DO_1 (lane-aware route keeps AMR-01 off its line).
        self._send_amr("HOME")
        agv_de_do_1 = self._agv_goal_check(run, "Bài 3", "DE_DO_1")
        if not self._wait_until(run, agv_de_do_1, timeout_sec, "LINE-01 tới DE_DO_1"):
            return {"scenario": "proximity_yield", "passed": False, "summary": "LINE-01 không tới được DE_DO_1"}
        self._log_step(run, "Bài 3", "LINE-01 đã tới DE_DO_1 — AMR-01 đang vòng ngoài về HOME.")
        if not self._wait_until(run, lambda: self._is_amr_at("HOME"), timeout_sec, "AMR-01 về HOME"):
            return {"scenario": "proximity_yield", "passed": False, "summary": "AMR-01 không về được HOME"}

        yields_delta = run["metrics"]["yield_events"] - yields_before
        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        passed = min_d is None or min_d >= SAFE_COLLISION_FLOOR_M
        self._log_step(
            run,
            "Bài 3",
            f"Hoàn tất Bài 3 ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · yields={yields_delta}, min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "proximity_yield",
            "passed": passed,
            "summary": f"yield_events={yields_delta}, min_dist={min_d} m",
        }

    def _run_bent_swap_90(self, run: dict[str, Any], timeout_sec: float) -> dict[str, Any]:
        self._log_step(run, "Bài 5", "Chuẩn bị rẽ 90°: đưa AMR-01 → DE_DO_1 và LINE-01 → DE_DO_3.")
        self._send_amr("DE_DO_1")
        agv_de_do_3 = self._agv_goal_check(run, "Bài 5", "DE_DO_3")
        if not self._wait_until(
            run,
            lambda: all([agv_de_do_3(), self._is_amr_at("DE_DO_1")]),
            timeout_sec,
            "AMR-01 ở DE_DO_1 và LINE-01 ở DE_DO_3",
        ):
            return {"scenario": "bent_swap_90", "passed": False, "summary": "Không vào được vị trí chuẩn bị DE_DO_1 / DE_DO_3"}

        self._log_step(
            run,
            "Bài 5",
            "Cho 2 xe đổi chỗ rẽ 90° qua CENTER: LINE-01 (DE_DO_3 → CENTER → DE_DO_1) và AMR-01 (DE_DO_1 → DE_DO_3).",
        )
        self._send_amr("DE_DO_3")
        agv_de_do_1 = self._agv_goal_check(run, "Bài 5", "DE_DO_1")
        if not self._wait_until(run, agv_de_do_1, timeout_sec, "LINE-01 rẽ 90° tới DE_DO_1"):
            return {"scenario": "bent_swap_90", "passed": False, "summary": "LINE-01 không rẽ 90° tới được DE_DO_1"}
        self._log_step(run, "Bài 5", "LINE-01 đã qua khúc rẽ CENTER tới DE_DO_1 — AMR-01 đang vòng sang DE_DO_3.")
        if not self._wait_until(run, lambda: self._is_amr_at("DE_DO_3"), timeout_sec, "AMR-01 tới DE_DO_3"):
            return {"scenario": "bent_swap_90", "passed": False, "summary": "AMR-01 không tới được DE_DO_3"}

        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        passed = min_d is None or min_d >= SAFE_COLLISION_FLOOR_M
        self._log_step(
            run,
            "Bài 5",
            f"Hoàn tất Bài 5 ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "bent_swap_90",
            "passed": passed,
            "summary": f"Đổi chỗ rẽ 90° qua CENTER · min_dist={min_d} m",
        }

    def _run_center_block_reverse(self, run: dict[str, Any], timeout_sec: float) -> dict[str, Any]:
        self._log_step(run, "Bài 6", "Chuẩn bị khóa chiều ngược: đưa LINE-01 → HOME và AMR-01 → CENTER.")
        agv_home = self._agv_goal_check(run, "Bài 6", "HOME")
        self._send_amr("CENTER")
        if not self._wait_until(
            run,
            lambda: all([agv_home(), self._is_amr_at("CENTER")]),
            timeout_sec,
            "LINE-01 ở HOME và AMR-01 đỗ yên tại CENTER",
        ):
            return {"scenario": "center_block_reverse", "passed": False, "summary": "Không vào được vị trí HOME / CENTER"}

        if not self._sleep_and_sample(run, min(0.4, timeout_sec * 0.05)):
            return {"scenario": "center_block_reverse", "passed": False, "summary": "Đã dừng bởi người dùng"}

        self._log_step(
            run,
            "Bài 6",
            "Thử gửi LINE-01 rẽ 90° HOME → DE_DO_2 qua CENTER khi AMR-01 đang đỗ yên tại CENTER.",
        )
        _, agv_res = self._send_agv("DE_DO_2")
        blocked_ok = agv_res.get("status") == "blocked_conflict"
        if blocked_ok:
            with self._lock:
                run["metrics"]["center_mutex_events"] += 1
            self._log_step(
                run,
                "Bài 6",
                f"ĐẠT khóa CENTER chiều ngược: chặn lệnh rẽ 90° của LINE-01 ({agv_res.get('message', 'blocked_conflict')}).",
                "PASS",
            )
        else:
            self._coord.dispatch_agv_command("stop")
            self._log_step(
                run,
                "Bài 6",
                f"KHÔNG ĐẠT: LINE-01 không bị chặn khi AMR-01 đỗ tại CENTER (status={agv_res.get('status')}).",
                "FAIL",
            )
            return {
                "scenario": "center_block_reverse",
                "passed": False,
                "summary": f"Chặn rẽ 90°=MISS (status={agv_res.get('status')})",
            }

        self._log_step(run, "Bài 6", "Đưa AMR-01 rời CENTER ra DE_DO_3 để mở khóa cho LINE-01 đi DE_DO_2.")
        self._send_amr("DE_DO_3")
        if not self._wait_until(run, lambda: self._is_amr_at("DE_DO_3"), timeout_sec, "AMR-01 rời CENTER ra DE_DO_3"):
            return {"scenario": "center_block_reverse", "passed": False, "summary": "AMR-01 không rời được CENTER"}

        agv_de_do_2 = self._agv_goal_check(run, "Bài 6", "DE_DO_2")
        if not self._wait_until(run, agv_de_do_2, timeout_sec, "LINE-01 mở khóa đi DE_DO_2"):
            return {"scenario": "center_block_reverse", "passed": False, "summary": "LINE-01 không tới được DE_DO_2 sau khi mở khóa"}

        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        passed = blocked_ok and (min_d is None or min_d >= SAFE_COLLISION_FLOOR_M)
        self._log_step(
            run,
            "Bài 6",
            f"Hoàn tất Bài 6 ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · chặn_rẽ_90=OK, min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "center_block_reverse",
            "passed": passed,
            "summary": f"Chặn rẽ 90°=OK, mở khóa=OK · min_dist={min_d} m",
        }

    def _cancel_ops_trips(self, trip_ids: list[str], reason: str) -> None:
        if not trip_ids:
            return
        db = SessionLocal()
        cancelled_any = False
        try:
            for tid in trip_ids:
                try:
                    self._ops.cancel_trip(db, tid, reason=reason)
                    cancelled_any = True
                except WarehouseOpsError:
                    continue
        finally:
            db.close()
        if cancelled_any:
            self._emit({"ops_update": True})

    def _drive_ops_trip_to_completion(
        self,
        run: dict[str, Any],
        trip_ids: list[str],
        auto_confirm_ai: bool,
        timeout_sec: float,
    ) -> bool:
        deadline = time.monotonic() + max(10.0, timeout_sec)
        while time.monotonic() < deadline:
            if self._stop_event.is_set():
                self._cancel_ops_trips(trip_ids, reason="fleet_test_aborted")
                return False
            with self._lock:
                self._sample_metrics_locked(run)

            state = self._ops.get_state()
            active_map = {t["trip_id"]: t for t in state.get("active_trips", [])}
            remaining = [tid for tid in trip_ids if tid in active_map]
            if not remaining:
                return True

            if auto_confirm_ai:
                for tid in remaining:
                    trip = active_map[tid]
                    if trip.get("waiting_verify"):
                        self._log_step(
                            run,
                            f"Chuyến {tid}",
                            f"{trip['robot_code']} đã tới {trip['target_station']} → tự xác nhận AI để test tiếp.",
                        )
                        db = SessionLocal()
                        try:
                            _, eff = self._ops.override_current_step(db, tid, reason="auto_suite_fast_mode")
                            self._emit({
                                "nav_status": eff.get("nav_status"),
                                "agv_cmd": eff.get("agv_cmd"),
                                "ops_update": True,
                            })
                        except WarehouseOpsError:
                            pass
                        finally:
                            db.close()

            time.sleep(self._poll_interval_sec)

        state = self._ops.get_state()
        active_map = {t["trip_id"]: t for t in state.get("active_trips", [])}
        trip_diag = ", ".join(
            f"{tid}({active_map[tid]['robot_code']}:{active_map[tid]['phase']}→{active_map[tid]['target_station']},{active_map[tid]['dispatch_status']})"
            for tid in trip_ids
            if tid in active_map
        )
        self._log_step(
            run,
            "Timeout",
            f"Quá thời gian ({timeout_sec:.0f}s) hoàn tất các chuyến [{trip_diag or ', '.join(trip_ids)}] — {self._robots_snapshot()}",
            "FAIL",
        )
        self._cancel_ops_trips(trip_ids, reason="fleet_test_timeout")
        return False

    def _run_full_rotation(
        self,
        run: dict[str, Any],
        auto_confirm_ai: bool,
        timeout_sec: float,
    ) -> dict[str, Any]:
        # Phase A: Parallel 2-robot PUTAWAY with identical [cylinder, rectangular_box] cargo
        self._log_step(
            run,
            "Bài 4A · Nhập kệ song song",
            "Phát cùng lúc 2 chuyến nhập kệ (Hình trụ + Hộp chữ nhật) cho LINE-01 và AMR-01.",
        )
        db = SessionLocal()
        try:
            t_agv, eff1 = self._ops.start_putaway_trip(db, ["cylinder", "rectangular_box"], robot="LINE-01")
            self._emit({"nav_status": eff1.get("nav_status"), "agv_cmd": eff1.get("agv_cmd"), "ops_update": True})
            try:
                t_amr, eff2 = self._ops.start_putaway_trip(db, ["cylinder", "rectangular_box"], robot="AMR-01")
                self._emit({"nav_status": eff2.get("nav_status"), "agv_cmd": eff2.get("agv_cmd"), "ops_update": True})
            except WarehouseOpsError:
                self._cancel_ops_trips([t_agv["trip_id"]], reason="fleet_test_start_failed")
                raise
        except WarehouseOpsError as exc:
            self._log_step(run, "Bài 4A", f"Không khởi tạo được chuyến nhập kệ: {exc}", "FAIL")
            return {"scenario": "full_rotation_2robot", "passed": False, "summary": str(exc)}
        finally:
            db.close()

        phase_a_ids = [t_agv["trip_id"], t_amr["trip_id"]]
        with self._lock:
            run.setdefault("_ops_trip_ids", []).extend(phase_a_ids)

        split_ok = t_agv["target_station"] != t_amr["target_station"]
        self._log_step(
            run,
            "Bài 4A",
            f"Lộ trình tự chia kệ: LINE-01={'→'.join(t_agv['route_stations'])} | AMR-01={'→'.join(t_amr['route_stations'])}",
            "PASS" if split_ok else "WARN",
        )

        if not self._drive_ops_trip_to_completion(
            run,
            phase_a_ids,
            auto_confirm_ai=auto_confirm_ai,
            timeout_sec=timeout_sec * 3.0,
        ):
            return {"scenario": "full_rotation_2robot", "passed": False, "summary": "Chuyến nhập kệ 2 xe quá thời gian"}

        # Phase B: Multi-stop ORDER PICKING (DE_DO_1 -> DE_DO_3 -> HOME)
        self._log_step(run, "Bài 4B · Lấy hàng đa kệ", "Phát đơn lấy hàng DE_DO_1 → DE_DO_3 → HOME (auto robot).")
        db = SessionLocal()
        try:
            t_pick, eff3 = self._ops.start_picking_trip(db, ["DE_DO_1", "DE_DO_3"], robot="auto")
            self._emit({"nav_status": eff3.get("nav_status"), "agv_cmd": eff3.get("agv_cmd"), "ops_update": True})
        except WarehouseOpsError as exc:
            self._log_step(run, "Bài 4B", f"Không khởi tạo được đơn lấy hàng: {exc}", "FAIL")
            return {"scenario": "full_rotation_2robot", "passed": False, "summary": str(exc)}
        finally:
            db.close()

        with self._lock:
            run.setdefault("_ops_trip_ids", []).append(t_pick["trip_id"])

        if not self._drive_ops_trip_to_completion(
            run,
            [t_pick["trip_id"]],
            auto_confirm_ai=auto_confirm_ai,
            timeout_sec=timeout_sec * 2.0,
        ):
            return {"scenario": "full_rotation_2robot", "passed": False, "summary": "Đơn lấy hàng đa kệ quá thời gian"}

        min_d = run.get("_sub_min_dist")
        if min_d is None:
            min_d = run["metrics"]["min_peer_distance_m"]
        passed = split_ok and (min_d is None or min_d >= SAFE_COLLISION_FLOOR_M)
        self._log_step(
            run,
            "Bài 4",
            f"Hoàn tất Full Rotation ({'ĐẠT' if passed else 'KHÔNG ĐẠT'}) · chia kệ={'OK' if split_ok else 'NO'}, min_dist={min_d} m",
            "PASS" if passed else "FAIL",
        )
        return {
            "scenario": "full_rotation_2robot",
            "passed": passed,
            "summary": f"Nhập kệ 2 xe song song + Lấy hàng đa kệ OK · min_dist={min_d} m",
        }

    # ------------------------------------------------------------------
    # Lifecycle: start / stop / report
    # ------------------------------------------------------------------
    def _save_report_locked(self, run: dict[str, Any]) -> dict[str, Any]:
        report = self._public_snapshot(run)
        self._recent_reports.insert(0, report)
        del self._recent_reports[15:]
        try:
            self._reports_dir.mkdir(parents=True, exist_ok=True)
            out_file = self._reports_dir / f"{report['run_id']}.json"
            out_file.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        except OSError:
            pass
        return report

    def _public_snapshot(self, run: dict[str, Any]) -> dict[str, Any]:
        return {
            "run_id": run["run_id"],
            "git_sha": run.get("git_sha", "unknown"),
            "suite_version": run.get("suite_version", SUITE_VERSION),
            "scenario": run["scenario"],
            "title": SCENARIO_META.get(run["scenario"], {}).get("title", run["scenario"]),
            "status": run["status"],
            "passed": run["passed"],
            "auto_confirm_ai": run["auto_confirm_ai"],
            "current_step": run["current_step"],
            "started_at": run["started_at"],
            "updated_at": run["updated_at"],
            "finished_at": run["finished_at"],
            "duration_sec": round(run["duration_sec"], 1) if run["duration_sec"] is not None else round(time.monotonic() - run["_started_mono"], 1),
            "metrics": dict(run["metrics"]),
            "results": list(run["results"]),
            "steps": list(run["steps"][-60:]),
        }

    def start(
        self,
        scenario: ScenarioId,
        auto_confirm_ai: bool = True,
        step_timeout_sec: float = 45.0,
        dispatch_hook: Optional[Callable[[dict[str, Any]], None]] = None,
    ) -> dict[str, Any]:
        if scenario not in SCENARIO_META:
            raise FleetTestError(f"Kịch bản test không hợp lệ: '{scenario}'.", 400)

        with self._lock:
            if self._active_run is not None and self._active_run["status"] == "RUNNING":
                raise FleetTestError(
                    f"Đang chạy bài test {self._active_run['run_id']}. Hãy dừng trước khi chạy bài mới.",
                    409,
                )

            amr = self._coord.get_amr_summary()
            agv = self._coord.get_agv_summary()
            if not amr.get("nav2_online") or not agv.get("connected"):
                missing = []
                if not amr.get("nav2_online"):
                    missing.append("AMR-01 (ROS 2 Nav2)")
                if not agv.get("connected"):
                    missing.append("LINE-01 (AGV_Ver2)")
                raise FleetTestError(
                    f"Cần cả 2 robot trực tuyến để chạy bài test 2 xe. Hiện đang ngoại tuyến: {', '.join(missing)}.",
                    409,
                )
            if amr.get("estop_active"):
                raise FleetTestError(
                    "AMR-01 đang khóa E-STOP — hãy bấm 'Mở E-STOP' (hoặc kiểm tra công tắc dừng khẩn) trước khi chạy bài test.",
                    409,
                )

            run_id = f"fleet_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}_{scenario}"
            now = _now_iso()
            run: dict[str, Any] = {
                "run_id": run_id,
                "git_sha": _resolve_git_sha(),
                "suite_version": SUITE_VERSION,
                "scenario": scenario,
                "status": "RUNNING",
                "passed": None,
                "auto_confirm_ai": bool(auto_confirm_ai),
                "current_step": "Khởi tạo kịch bản kiểm thử...",
                "started_at": now,
                "updated_at": now,
                "finished_at": None,
                "duration_sec": None,
                "_started_mono": time.monotonic(),
                "_prev_yielding": False,
                "_prev_queued": False,
                "_prev_agv_off_line": False,
                "_last_agv_brake_id": 0,
                "_pending_brake_probe": None,
                "_sub_min_dist": None,
                "_sub_yields": 0,
                "_sub_agv_brakes": 0,
                "_ops_trip_ids": [],
                "metrics": {
                    "min_peer_distance_m": None,
                    "last_peer_distance_m": None,
                    "yield_events": 0,
                    "station_lock_events": 0,
                    "center_mutex_events": 0,
                    "agv_brake_events": 0,
                    "agv_offline_events": 0,
                    "max_agv_stop_latency_ms": None,
                    "max_agv_brake_coast_m": None,
                    "brake_samples": [],
                },
                "results": [],
                "steps": [],
            }
            self._active_run = run
            self._dispatch_hook = dispatch_hook
            self._stop_event.clear()

            def _worker():
                results: list[dict[str, Any]] = []
                try:
                    if scenario == "all_suite":
                        sub_list = [
                            "station_lock",
                            "center_mutex",
                            "proximity_yield",
                            "bent_swap_90",
                            "center_block_reverse",
                            "full_rotation_2robot",
                        ]
                    elif scenario == "collision_suite":
                        sub_list = [
                            "station_lock",
                            "center_mutex",
                            "proximity_yield",
                            "bent_swap_90",
                            "center_block_reverse",
                        ]
                    else:
                        sub_list = [scenario]
                    for sub in sub_list:
                        if self._stop_event.is_set():
                            break
                        sub_t0 = time.monotonic()
                        with self._lock:
                            run["_sub_min_dist"] = None
                            run["_sub_yields"] = 0
                            run["_sub_agv_brakes"] = 0
                        if sub == "station_lock":
                            res = self._run_station_lock(run, step_timeout_sec)
                        elif sub == "center_mutex":
                            res = self._run_center_mutex(run, step_timeout_sec)
                        elif sub == "proximity_yield":
                            res = self._run_proximity_yield(run, step_timeout_sec)
                        elif sub == "bent_swap_90":
                            res = self._run_bent_swap_90(run, step_timeout_sec)
                        elif sub == "center_block_reverse":
                            res = self._run_center_block_reverse(run, step_timeout_sec)
                        else:
                            res = self._run_full_rotation(run, auto_confirm_ai, step_timeout_sec)
                        with self._lock:
                            res = dict(res)
                            res["duration_sec"] = round(time.monotonic() - sub_t0, 1)
                            res["min_peer_distance_m"] = run.get("_sub_min_dist")
                            res["yield_events"] = int(run.get("_sub_yields", 0))
                            res["agv_brake_events"] = int(run.get("_sub_agv_brakes", 0))
                            results.append(res)
                            run["results"] = list(results)
                        if not res.get("passed"):
                            break

                    with self._lock:
                        run["duration_sec"] = time.monotonic() - run["_started_mono"]
                        run["finished_at"] = _now_iso()
                        run["updated_at"] = run["finished_at"]
                        if self._stop_event.is_set():
                            run["status"] = "ABORTED"
                            run["passed"] = False
                            run["current_step"] = "Đã dừng khẩn cấp bởi người vận hành."
                        else:
                            all_ok = bool(results) and all(r.get("passed") for r in results)
                            run["status"] = "PASSED" if all_ok else "FAILED"
                            run["passed"] = all_ok
                            run["current_step"] = (
                                f"Hoàn tất — ĐẠT ({len(results)}/{len(sub_list)} bài)"
                                if all_ok
                                else "Kết thúc — CÓ BÀI KHÔNG ĐẠT"
                            )
                        self._save_report_locked(run)
                except Exception as exc:
                    with self._lock:
                        run["duration_sec"] = time.monotonic() - run["_started_mono"]
                        run["finished_at"] = _now_iso()
                        run["status"] = "FAILED"
                        run["passed"] = False
                        run["current_step"] = f"Lỗi khi chạy test: {exc}"
                        self._save_report_locked(run)
                finally:
                    self._emit({"test_update": True})

            self._thread = threading.Thread(target=_worker, name=f"fleet-test-{scenario}", daemon=True)
            self._thread.start()
            return self._public_snapshot(run)

    def stop(self, engage_estop: bool = True) -> dict[str, Any]:
        self._stop_event.set()
        thread = None
        with self._lock:
            thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)

        estop_body = None
        nav_status = None
        if engage_estop:
            estop_body, nav_status = self._coord.engage_fleet_estop()
            self._emit({
                "nav_status": nav_status,
                "agv_cmd": (estop_body or {}).get("agv_command"),
                "test_update": True,
            })

        with self._lock:
            leaked_trips = list((self._active_run or {}).get("_ops_trip_ids") or [])
            if self._active_run and self._active_run["status"] == "RUNNING":
                self._active_run["status"] = "ABORTED"
                self._active_run["passed"] = False
                self._active_run["finished_at"] = _now_iso()
                self._active_run["duration_sec"] = time.monotonic() - self._active_run["_started_mono"]
                self._save_report_locked(self._active_run)
        if leaked_trips:
            self._cancel_ops_trips(leaked_trips, reason="fleet_test_stopped")
        with self._lock:
            return {
                "stopped": True,
                "estop_engaged": engage_estop,
                "state": self.get_state(),
            }

    def get_state(self) -> dict[str, Any]:
        with self._lock:
            active = self._public_snapshot(self._active_run) if self._active_run else None
            return {
                "running": bool(active and active["status"] == "RUNNING"),
                "active_run": active,
                "recent_reports": list(self._recent_reports),
                "scenarios": [
                    {"id": sid, **meta}
                    for sid, meta in SCENARIO_META.items()
                ],
            }

    def export_report_csv(self, run_id: str) -> Optional[str]:
        report = None
        with self._lock:
            if self._active_run and self._active_run["run_id"] == run_id:
                report = self._public_snapshot(self._active_run)
            else:
                report = next((r for r in self._recent_reports if r["run_id"] == run_id), None)
        if report is None:
            return None

        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow(["run_id", report["run_id"]])
        writer.writerow(["scenario", report["scenario"]])
        writer.writerow(["status", report["status"]])
        writer.writerow(["duration_sec", report["duration_sec"]])
        m = report.get("metrics") or {}
        writer.writerow(["min_peer_distance_m", m.get("min_peer_distance_m")])
        writer.writerow(["yield_events", m.get("yield_events", 0)])
        writer.writerow(["station_lock_events", m.get("station_lock_events", 0)])
        writer.writerow(["center_mutex_events", m.get("center_mutex_events", 0)])
        writer.writerow(["agv_brake_events", m.get("agv_brake_events", 0)])
        writer.writerow(["agv_offline_events", m.get("agv_offline_events", 0)])
        writer.writerow(["max_agv_stop_latency_ms", m.get("max_agv_stop_latency_ms")])
        writer.writerow(["max_agv_brake_coast_m", m.get("max_agv_brake_coast_m")])
        if report.get("results"):
            writer.writerow([])
            writer.writerow(["scenario", "passed", "duration_sec", "min_peer_distance_m", "yield_events", "agv_brake_events", "summary"])
            for r in report["results"]:
                writer.writerow([
                    r.get("scenario"),
                    r.get("passed"),
                    r.get("duration_sec"),
                    r.get("min_peer_distance_m"),
                    r.get("yield_events"),
                    r.get("agv_brake_events"),
                    r.get("summary"),
                ])
        writer.writerow([])
        writer.writerow(["time", "step", "status", "peer_distance_m", "detail"])
        for s in report.get("steps") or []:
            writer.writerow([s.get("ts"), s.get("step"), s.get("status"), s.get("peer_distance_m"), s.get("detail")])
        return buf.getvalue()


fleet_test_runner = FleetTestRunner()
