"""Unit tests for the 1-Click Automated 2-Robot Test Suite (fleet_test_runner)."""
from __future__ import annotations

import math
import shutil
import sys
import threading
import time
import unittest
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from fastapi.testclient import TestClient

from app.main import app
from app.services.fleet_coordinator import (
    AGV_CANONICAL_STATIONS,
    AMR_HOME_STANDBY_COORDS,
    AMR_STATION_COORDS,
    fleet_coordinator,
)
from app.services.fleet_test_runner import fleet_test_runner
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state
from app.services.warehouse_ops import warehouse_ops


def _set_agv_at(station: str, state: str = "IDLE"):
    x, y = AGV_CANONICAL_STATIONS[station]
    fleet_coordinator.handle_agv_telemetry({
        "robot_id": "AGV_Ver2",
        "state": state,
        "station": station,
        "x": x,
        "y": y,
        "voltage": 11.8,
        "battery_pct": 85,
    })
    warehouse_ops.on_agv_telemetry()


def _set_amr_at(station: str, succeed_nav: bool = True):
    coords = AMR_HOME_STANDBY_COORDS if station == "HOME_STANDBY" else AMR_STATION_COORDS[station]
    ros_state.set_pose({"x": coords["x"], "y": coords["y"], "yaw": coords["yaw"], "robot_id": 1})
    if succeed_nav:
        nav = navigation_state.get_status()
        cmd_id = nav.get("command_id")
        if cmd_id and nav.get("state") in ("SENDING", "NAVIGATING"):
            updated = navigation_state.set_status(cmd_id, {"state": "SUCCEEDED", "distance_remaining": 0.0})
            warehouse_ops.on_amr_nav_status(updated)
    fleet_coordinator.on_amr_ros_update()


def _agv_path(src: str, dst: str):
    """Points LINE-01 drives through on WAREHOUSE_ROUNDED_1455_1625 (outer edges for adjacent stations)."""
    from app.services.fleet_routing import agv_corridor

    corr = agv_corridor(AGV_CANONICAL_STATIONS[src], AGV_CANONICAL_STATIONS[dst], AGV_CANONICAL_STATIONS["CENTER"])
    return corr[1:] if len(corr) >= 2 else [AGV_CANONICAL_STATIONS[dst]]


def _arena_sim(stop: threading.Event, agv_step_sec: float = 0.04, amr_leg_sec: float = 0.1):
    """Drive both robots at the same time, like the real arena: every tick LINE-01 moves ~8 cm along
    its line (it never jumps onto its target) and AMR-01 finishes a Nav2 goal - stations and route
    via points alike - after ``amr_leg_sec``."""
    agv_station = fleet_coordinator.get_agv_summary()["station"] or "HOME"
    agv_xy = AGV_CANONICAL_STATIONS[agv_station]
    agv_steps: list = []
    agv_target, agv_cmd, done_cmd = "", 0, 0
    amr_goal_since: dict = {}
    while not stop.is_set():
        p_agv = fleet_coordinator.get_state().get("pending_agv_command") or {}
        cmd_id = int(p_agv.get("cmd_id", 0) or 0)
        if cmd_id > done_cmd and str(p_agv.get("cmd", "")).startswith("GO_TO:"):
            done_cmd = agv_cmd = cmd_id
            agv_target = str(p_agv["cmd"]).split(":", 1)[1]
            agv_steps, (x, y) = [], agv_xy
            for wx, wy in _agv_path(agv_station, agv_target):
                n = max(2, int(math.hypot(wx - x, wy - y) / 0.08))
                agv_steps += [(x + (wx - x) * i / n, y + (wy - y) * i / n) for i in range(1, n + 1)]
                x, y = wx, wy
        elif cmd_id > done_cmd and p_agv.get("cmd") == "STOP":
            done_cmd = agv_cmd = cmd_id
            agv_steps = []
        if agv_steps:
            agv_xy = agv_steps.pop(0)
            fleet_coordinator.handle_agv_telemetry({
                "robot_id": "AGV_Ver2", "state": "MOVING", "station": agv_station,
                "target_station": agv_target, "x": agv_xy[0], "y": agv_xy[1], "ack_cmd_id": agv_cmd,
            })
            if not agv_steps:
                agv_station = agv_target
                _set_agv_at(agv_station, state="IDLE")
            else:
                warehouse_ops.on_agv_telemetry()
        else:
            fleet_coordinator.handle_agv_telemetry({
                "robot_id": "AGV_Ver2", "state": "IDLE" if agv_xy == AGV_CANONICAL_STATIONS.get(agv_station) else "STOPPED",
                "station": agv_station, "x": agv_xy[0], "y": agv_xy[1], "ack_cmd_id": agv_cmd,
                "voltage": 11.8, "battery_pct": 85,
            })
            warehouse_ops.on_agv_telemetry()

        nav = navigation_state.get_status()
        if nav.get("state") in ("SENDING", "NAVIGATING"):
            if nav.get("cancel_requested"):
                navigation_state.set_status(nav["command_id"], {"state": "CANCELLED"})
            elif time.time() - amr_goal_since.setdefault(nav["command_id"], time.time()) >= amr_leg_sec:
                goal = nav.get("goal") or {}
                ros_state.set_pose({"x": goal["x"], "y": goal["y"], "yaw": goal.get("yaw", 0.0), "robot_id": 1})
                updated = navigation_state.set_status(nav["command_id"], {"state": "SUCCEEDED", "distance_remaining": 0.0})
                warehouse_ops.on_amr_nav_status(updated)
        ros_state.set_status({"bridge_online": True, "nav2_online": True})  # bridge heartbeat
        fleet_coordinator.on_amr_ros_update()
        time.sleep(agv_step_sec)


class TestFleetTestRunner(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(app)
        self._tmp_reports = BACKEND_DIR / "data" / "_test_fleet_reports"
        if self._tmp_reports.exists():
            shutil.rmtree(self._tmp_reports)
        fleet_test_runner.reset_for_tests(reports_dir=self._tmp_reports, poll_interval_sec=0.03)
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()
        ros_state.set_status({"bridge_online": False, "nav2_online": False})
        navigation_state.set_nav2_online(False)

    def tearDown(self):
        fleet_test_runner.reset_for_tests()
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()
        if self._tmp_reports.exists():
            shutil.rmtree(self._tmp_reports)

    def _bring_both_online(self):
        ros_state.set_status({"bridge_online": True, "nav2_online": True})
        navigation_state.set_nav2_online(True)
        _set_amr_at("HOME_STANDBY", succeed_nav=False)
        _set_agv_at("HOME", state="IDLE")

    def _run_until_done(self, deadline_sec: float):
        """Drive both robots like the station_lock test sim until the active run finishes."""
        stop_sim = threading.Event()

        def _sim():
            _arena_sim(stop_sim)

        sim_t = threading.Thread(target=_sim, daemon=True)
        sim_t.start()
        state = None
        try:
            deadline = time.time() + deadline_sec
            while time.time() < deadline:
                state = self.client.get("/api/fleet/tests/state").json()
                if not state["running"]:
                    break
                time.sleep(0.05)
        finally:
            stop_sim.set()
            sim_t.join(timeout=1.0)
        return state

    def test_proximity_yield_retries_line01_after_amr_frees_de_do_1(self):
        # Field failure 16/12: Bài 3 sent LINE-01 -> DE_DO_1 while AMR-01 still held DE_DO_1;
        # the blocked command was never retried and LINE-01 sat at HOME until the 45 s timeout.
        self._bring_both_online()
        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "proximity_yield", "step_timeout_sec": 8.0},
        )
        self.assertEqual(res.status_code, 200, res.text)

        state = self._run_until_done(10.0)

        self.assertIsNotNone(state)
        run = state["active_run"]
        self.assertEqual(run["status"], "PASSED", run)
        self.assertEqual(fleet_coordinator.get_agv_summary()["station"], "DE_DO_1")
        # The swap ends with AMR-01 on HOME, not parked on HOME_STANDBY.
        self.assertEqual(fleet_coordinator.get_amr_summary()["station"], "HOME")
        self.assertTrue(any("về HOME" in s["detail"] for s in run["steps"]), run["steps"])

    def test_center_mutex_scenario_logs_protection_and_counts_event(self):
        self._bring_both_online()
        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "center_mutex", "step_timeout_sec": 10.0},
        )
        self.assertEqual(res.status_code, 200, res.text)
        state = self._run_until_done(10.0)
        self.assertIsNotNone(state)
        run = state["active_run"]
        self.assertEqual(run["status"], "PASSED", run)
        self.assertGreaterEqual(run["metrics"]["center_mutex_events"], 1)
        self.assertTrue(
            any("Bộ chống cắt mặt CENTER" in s["detail"] for s in run["steps"]),
            run["steps"],
        )

    def test_bent_swap_90_scenario_passes_safely(self):
        self._bring_both_online()
        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "bent_swap_90", "step_timeout_sec": 10.0},
        )
        self.assertEqual(res.status_code, 200, res.text)
        state = self._run_until_done(12.0)
        self.assertIsNotNone(state)
        run = state["active_run"]
        self.assertEqual(run["status"], "PASSED", run)
        self.assertEqual(fleet_coordinator.get_agv_summary()["station"], "DE_DO_1")
        self.assertEqual(fleet_coordinator.get_amr_summary()["station"], "DE_DO_3")
        self.assertTrue(any("Hoàn tất Bài 5 (ĐẠT)" in s["detail"] for s in run["steps"]), run["steps"])

    def test_center_block_reverse_blocks_90_deg_turn_then_unblocks(self):
        self._bring_both_online()
        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "center_block_reverse", "step_timeout_sec": 10.0},
        )
        self.assertEqual(res.status_code, 200, res.text)
        state = self._run_until_done(12.0)
        self.assertIsNotNone(state)
        run = state["active_run"]
        self.assertEqual(run["status"], "PASSED", run)
        self.assertGreaterEqual(run["metrics"]["center_mutex_events"], 1)
        self.assertEqual(fleet_coordinator.get_agv_summary()["station"], "DE_DO_2")
        self.assertTrue(
            any("ĐẠT khóa CENTER chiều ngược" in s["detail"] for s in run["steps"]),
            run["steps"],
        )

    def test_collision_suite_runs_all_5_anti_collision_scenarios(self):
        self._bring_both_online()
        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "collision_suite", "step_timeout_sec": 10.0},
        )
        self.assertEqual(res.status_code, 200, res.text)
        state = self._run_until_done(25.0)
        self.assertIsNotNone(state)
        run = state["active_run"]
        self.assertEqual(run["status"], "PASSED", run)
        self.assertEqual(
            [r["scenario"] for r in run["results"]],
            ["station_lock", "center_mutex", "proximity_yield", "bent_swap_90", "center_block_reverse"],
        )

    def test_is_amr_at_home_standby_ignores_stale_succeeded_from_other_station(self):
        from app.services.fleet_test_runner import fleet_test_runner
        self._bring_both_online()
        _set_amr_at("DE_DO_1", succeed_nav=False)
        goal = navigation_state.create_goal(1.74, -0.28, 0.0, location={"id": None, "code": "DE_DO_1", "name": "DE_DO_1"})
        navigation_state.claim_pending()
        navigation_state.set_status(goal["command_id"], {"state": "SUCCEEDED"})
        self.assertFalse(fleet_test_runner._is_amr_at("HOME_STANDBY"))

    def test_requires_both_robots_online(self):
        res = self.client.post("/api/fleet/tests/start", json={"scenario": "station_lock"})
        self.assertEqual(res.status_code, 409)
        self.assertIn("AMR-01", res.json()["detail"])
        self.assertIn("LINE-01", res.json()["detail"])

    def test_station_lock_scenario_passes_and_exports_csv(self):
        self._bring_both_online()

        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "station_lock", "step_timeout_sec": 10.0},
        )
        self.assertEqual(res.status_code, 200, res.text)
        run_id = res.json()["run"]["run_id"]

        # Simulate LINE-01 & AMR-01 completing dispatched commands
        stop_sim = threading.Event()

        def _sim():
            _arena_sim(stop_sim)

        sim_t = threading.Thread(target=_sim, daemon=True)
        sim_t.start()
        try:
            deadline = time.time() + 8.0
            state = None
            while time.time() < deadline:
                state = self.client.get("/api/fleet/tests/state").json()
                if not state["running"]:
                    break
                time.sleep(0.05)
        finally:
            stop_sim.set()
            sim_t.join(timeout=1.0)

        self.assertIsNotNone(state)
        self.assertEqual(state["active_run"]["status"], "PASSED", state["active_run"])
        self.assertGreaterEqual(state["active_run"]["metrics"]["station_lock_events"], 1)
        r0 = state["active_run"]["results"][0]
        self.assertIn("duration_sec", r0)
        self.assertIn("min_peer_distance_m", r0)
        self.assertIn("yield_events", r0)
        self.assertIn("agv_brake_events", r0)

        csv_resp = self.client.get(f"/api/fleet/tests/reports/{run_id}/csv")
        self.assertEqual(csv_resp.status_code, 200)
        self.assertIn("station_lock", csv_resp.text)
        self.assertIn("PASSED", csv_resp.text)
        self.assertIn("max_agv_stop_latency_ms", csv_resp.text)
        self.assertIn("duration_sec", csv_resp.text)

    def test_full_rotation_2robot_auto_splits_racks_and_uses_home_standby(self):
        self._bring_both_online()

        res = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "full_rotation_2robot", "auto_confirm_ai": True, "step_timeout_sec": 12.0},
        )
        self.assertEqual(res.status_code, 200, res.text)

        stop_sim = threading.Event()

        def _sim():
            _arena_sim(stop_sim, agv_step_sec=0.02, amr_leg_sec=0.08)

        sim_t = threading.Thread(target=_sim, daemon=True)
        sim_t.start()
        try:
            deadline = time.time() + 10.0
            state = None
            while time.time() < deadline:
                state = self.client.get("/api/fleet/tests/state").json()
                if not state["running"]:
                    break
                time.sleep(0.05)
        finally:
            stop_sim.set()
            sim_t.join(timeout=1.0)

        self.assertIsNotNone(state)
        self.assertEqual(state["active_run"]["status"], "PASSED", state["active_run"])

    def test_full_rotation_abort_cleans_up_active_ops_trips(self):
        self._bring_both_online()
        start = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "full_rotation_2robot", "auto_confirm_ai": True, "step_timeout_sec": 30.0},
        )
        self.assertEqual(start.status_code, 200, start.text)
        # Wait briefly until Phase A creates active trips
        deadline = time.time() + 3.0
        while time.time() < deadline and not warehouse_ops.get_state().get("active_trips"):
            time.sleep(0.05)
        self.assertGreaterEqual(len(warehouse_ops.get_state().get("active_trips", [])), 1)

        stop = self.client.post("/api/fleet/tests/stop", json={"engage_estop": False})
        self.assertEqual(stop.status_code, 200)
        self.assertEqual(warehouse_ops.get_state().get("active_trips"), [])

    def test_metrics_sampler_records_brake_coast_and_agv_offline_warning(self):
        self._bring_both_online()
        run = {
            "_prev_yielding": False,
            "_prev_queued": False,
            "_prev_agv_off_line": False,
            "_last_agv_brake_id": 0,
            "_pending_brake_probe": None,
            "_sub_min_dist": None,
            "_sub_yields": 0,
            "_sub_agv_brakes": 0,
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
            "steps": [],
        }
        # LINE-01 moving and receives lane_ahead STOP at (0.728, 0.50)
        fleet_coordinator.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "DE_DO_1", "x": 0.728, "y": 0.50,
        })
        fleet_coordinator._queue_agv_cmd("STOP", reason="lane_ahead_stop_0.65m")
        fleet_test_runner._sample_metrics_locked(run)
        self.assertEqual(run["metrics"]["agv_brake_events"], 1)
        self.assertIsNotNone(run["_pending_brake_probe"])

        # LINE-01 coasts 0.15 m and stops
        fleet_coordinator.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 0.65,
        })
        fleet_test_runner._sample_metrics_locked(run)
        self.assertEqual(len(run["metrics"]["brake_samples"]), 1)
        self.assertAlmostEqual(run["metrics"]["max_agv_brake_coast_m"], 0.15, places=2)
        self.assertIsNotNone(run["metrics"]["max_agv_stop_latency_ms"])

        # LINE-01 reports real lost-line halt GAP_TIMEOUT_STOP -> warning step + offline counter
        fleet_coordinator.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "GAP_TIMEOUT_STOP", "station": "DE_DO_3",
            "target_station": "DE_DO_1", "x": 1.10, "y": 0.85,
        })
        fleet_test_runner._sample_metrics_locked(run)
        self.assertEqual(run["metrics"]["agv_offline_events"], 1)
        self.assertTrue(any(s["status"] == "WARN" and "GAP_TIMEOUT_STOP" in s["detail"] for s in run["steps"]))

    def test_emergency_stop_aborts_running_test(self):
        self._bring_both_online()
        start = self.client.post(
            "/api/fleet/tests/start",
            json={"scenario": "center_mutex", "step_timeout_sec": 30.0},
        )
        self.assertEqual(start.status_code, 200)
        stop = self.client.post("/api/fleet/tests/stop", json={"engage_estop": True})
        self.assertEqual(stop.status_code, 200)
        self.assertTrue(stop.json()["stopped"])
        self.assertTrue(stop.json()["estop_engaged"])
        self.assertFalse(stop.json()["state"]["running"])


if __name__ == "__main__":
    unittest.main()
