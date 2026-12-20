"""Regression tests for P0/P1 safety, security, and runner audit fixes."""
from __future__ import annotations

import os
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from fastapi.testclient import TestClient
from pydantic import ValidationError
from starlette.websockets import WebSocketDisconnect

from app.main import app
from app.schemas.task import TaskProofCreate
from app.services.fleet_coordinator import FleetCoordinator, fleet_coordinator
from app.services.fleet_test_runner import FleetTestRunner
from app.services.navigation import NavigationState
from app.services.ros_state import RosState


def _make_ros(lidar_online=True, lidar_status="ONLINE", nearest_obstacle_m=1.2, nav2_online=True):
    ros = RosState()
    ros.set_status({
        "bridge_online": True,
        "nav2_online": nav2_online,
        "lidar_online": lidar_online,
        "lidar_status": lidar_status,
        "nearest_obstacle_m": nearest_obstacle_m,
    })
    ros.set_pose({"x": 0.80, "y": 0.06, "yaw": 0.0, "robot_id": 1})
    return ros


class P0SafetyAndSecurityTests(unittest.TestCase):
    def setUp(self):
        fleet_coordinator.reset()

    def tearDown(self):
        fleet_coordinator.reset()

    # --- P0-01: First telemetry sample inside <= 0.40 m stop zone ---
    def test_first_telemetry_sample_in_stop_zone_without_target_triggers_stop(self):
        for test_dist in (0.33, 0.36, 0.38, 0.40):
            with self.subTest(dist=test_dist):
                nav = NavigationState()
                nav.set_nav2_online(True)
                ros = _make_ros()
                fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
                amr = fc.get_amr_summary()
                _, eff = fc.handle_agv_telemetry({
                    "robot_id": "AGV_Ver2",
                    "state": "MOVING",
                    "station": "HOME",
                    "target_station": "",
                    "x": amr["map_x"],
                    "y": amr["map_y"] - test_dist,
                })
                cmd = eff.get("agv_cmd")
                self.assertIsNotNone(cmd, f"Expected immediate STOP at dist={test_dist} m on first telemetry")
                self.assertEqual(cmd["cmd"], "STOP")

    def test_receding_agv_at_038m_does_not_spam_stop(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        amr = fc.get_amr_summary()
        # Sample 1: safe distance 0.60 m -> no STOP
        _, eff1 = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "", "x": amr["map_x"], "y": amr["map_y"] - 0.60,
        })
        self.assertIsNone(eff1.get("agv_cmd"))
        # Sample 2: live receding sample within the 1.2 s window (0.37 -> 0.39 m) -> no STOP
        import time
        fc._prev_peer_dist = 0.37
        fc._dist_history = [(time.time() - 0.2, 0.37)]
        _, eff2 = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "", "x": amr["map_x"], "y": amr["map_y"] - 0.39,
        })
        self.assertIsNone(eff2.get("agv_cmd"))

    def test_stale_telemetry_gap_over_1200ms_triggers_cold_start_stop_at_038m(self):
        import time
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        amr = fc.get_amr_summary()
        # Simulate prior close sample that is now stale (> 1.2 s old)
        fc._prev_peer_dist = 0.35
        fc._dist_history = [(time.time() - 2.0, 0.35)]
        _, eff = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "", "x": amr["map_x"], "y": amr["map_y"] - 0.38,
        })
        cmd = eff.get("agv_cmd")
        self.assertIsNotNone(cmd, "Stale >1.2 s telemetry gap inside <=0.40 m must fail-safe STOP")
        self.assertEqual(cmd["cmd"], "STOP")

    def test_fleet_estop_latches_and_blocks_agv_and_amr_motion_until_released(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        # Park AMR-01 at DE_DO_2 (clear of CENTER) so post-release HOME -> DE_DO_1 isn't center-blocked
        ros.set_pose({"x": 0.99, "y": 0.69, "yaw": 0.0, "robot_id": 1})
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 0.0, "ack_cmd_id": 0,
        })
        body, _ = fc.engage_fleet_estop()
        stop_id = body["agv_command"]["cmd_id"]
        self.assertTrue(fc.get_state()["estop_status"]["active"])

        # Reproducing audit probe: AGV reports IDLE with ack_cmd_id=0 -> GO_TO MUST be rejected (409)
        # and pending STOP MUST remain intact!
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 0.0, "ack_cmd_id": 0,
        })
        code, res = fc.dispatch_agv_command("go_to", station="DE_DO_1")
        self.assertEqual(code, 409)
        self.assertEqual(res["status"], "blocked_estop")
        self.assertEqual(fc.pending_agv_command["cmd"], "STOP")
        self.assertEqual(fc.pending_agv_command["cmd_id"], stop_id)

        # AMR goto must also be blocked while fleet E-STOP is latched (even with force=True!)
        amr_code, amr_res, _ = fc.dispatch_amr_command("goto_station", station="DE_DO_1")
        self.assertEqual(amr_code, 409)
        self.assertEqual(amr_res["status"], "blocked_estop")

        amr_force_code, amr_force_res, _ = fc.dispatch_amr_command("goto_station", station="DE_DO_1", force=True)
        self.assertEqual(amr_force_code, 409)
        self.assertEqual(amr_force_res["status"], "blocked_estop")
        self.assertEqual(nav.get_status()["state"], "IDLE")

        # AGV force=True must ALSO return 409 (never lie with 200 while keeping STOP!)
        agv_force_code, agv_force_res = fc.dispatch_agv_command("go_to", station="DE_DO_1", force=True)
        self.assertEqual(agv_force_code, 409)
        self.assertEqual(agv_force_res["status"], "blocked_estop")
        self.assertEqual(fc.pending_agv_command["cmd"], "STOP")

        # Per-robot release/unlock/start must NEVER clear the fleet-wide E-STOP latch
        self.assertEqual(fc.dispatch_amr_command("release_estop")[0], 409)
        self.assertEqual(fc.dispatch_agv_command("start")[0], 409)
        self.assertTrue(fc.get_state()["estop_status"]["active"])

        # After explicit fleet E-STOP release + AGV STOP ACK, motion commands succeed again
        fc.release_fleet_estop()
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 0.0, "ack_cmd_id": stop_id,
        })
        code_ok, res_ok = fc.dispatch_agv_command("go_to", station="DE_DO_1")
        self.assertEqual(code_ok, 200)
        self.assertEqual(res_ok["command"]["cmd"], "GO_TO:DE_DO_1")

    def test_unacked_proximity_stop_rejects_agv_goto_with_409_never_lies_200(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        ros.set_pose({"x": 0.99, "y": 0.69, "yaw": 0.0, "robot_id": 1})
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "DE_DO_1", "x": 0.728, "y": 0.40,
        })
        stop_pkt = fc._queue_agv_cmd("STOP", reason="proximity_stop_0.35m")
        code, body = fc.dispatch_agv_command("go_to", station="DE_DO_1")
        self.assertEqual(code, 409)
        self.assertEqual(body["status"], "blocked_unacked_stop")
        self.assertEqual(fc.pending_agv_command["cmd_id"], stop_pkt["cmd_id"])

    # --- P0-04A: Non-STOP command cannot silently overwrite unacked emergency STOP ---
    def test_unacked_emergency_stop_is_not_overwritten_while_agv_moving(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "DE_DO_1", "x": 0.728, "y": 1.20,
        })
        stop_pkt = fc._queue_agv_cmd("STOP", reason="fleet_estop")
        self.assertEqual(stop_pkt["cmd"], "STOP")
        self.assertEqual(stop_pkt.get("priority"), "EMERGENCY")

        # Attempting to queue GO_TO before STOP is ACKed while AGV is still MOVING preserves STOP
        kept = fc._queue_agv_cmd("GO_TO:DE_DO_1", station="DE_DO_1", reason="operator_goto")
        self.assertEqual(kept["cmd"], "STOP")
        self.assertEqual(fc.pending_agv_command["cmd"], "STOP")
        self.assertEqual(fc.pending_agv_command["cmd_id"], stop_pkt["cmd_id"])

        # Once AGV ACKs the STOP cmd_id and stops moving, subsequent GO_TO succeeds
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 1.20, "ack_cmd_id": stop_pkt["cmd_id"],
        })
        goto_pkt = fc._queue_agv_cmd("GO_TO:DE_DO_1", station="DE_DO_1", reason="operator_goto")
        self.assertEqual(goto_pkt["cmd"], "GO_TO:DE_DO_1")

    # --- P0-04C: LiDAR offline / stale / invalid nearest_obstacle_m must fail closed ---
    def test_lidar_offline_blocks_yield_auto_resume(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros(lidar_online=False, lidar_status="OFFLINE", nearest_obstacle_m=None)
        ros.set_pose({"x": 0.0, "y": 0.0, "yaw": 0.0, "robot_id": 1})
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        fc.yielding_for_agv = True
        fc.yield_resume_station = "DE_DO_1"

        # AGV is far away at DE_DO_3 (> 0.54 m), but LiDAR is OFFLINE -> MUST NOT resume
        _, eff = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": "DE_DO_3",
            "target_station": "", "x": 1.455, "y": 0.812,
        })
        self.assertIsNone(eff.get("nav_status"))
        self.assertTrue(fc.yielding_for_agv)

        # NaN nearest_obstacle_m must also fail closed
        ros.set_status({
            "bridge_online": True, "nav2_online": True,
            "lidar_online": True, "lidar_status": "ONLINE",
            "nearest_obstacle_m": float("nan"),
        })
        _, eff_nan = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": "DE_DO_3",
            "target_station": "", "x": 1.455, "y": 0.812,
        })
        self.assertIsNone(eff_nan.get("nav_status"))
        self.assertTrue(fc.yielding_for_agv)

        # nearest_obstacle_m=None while lidar_online=True must ALSO fail closed
        ros.set_status({
            "bridge_online": True, "nav2_online": True,
            "lidar_online": True, "lidar_status": "ONLINE",
            "nearest_obstacle_m": None,
        })
        _, eff_none = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": "DE_DO_3",
            "target_station": "", "x": 1.455, "y": 0.812,
        })
        self.assertIsNone(eff_none.get("nav_status"))
        self.assertTrue(fc.yielding_for_agv)

        # Once LiDAR is ONLINE with clear obstacle reading -> resumes cleanly
        ros.set_status({
            "bridge_online": True, "nav2_online": True,
            "lidar_online": True, "lidar_status": "ONLINE",
            "nearest_obstacle_m": 0.85,
        })
        _, eff_ok = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": "DE_DO_3",
            "target_station": "", "x": 1.455, "y": 0.812,
        })
        self.assertIsNotNone(eff_ok.get("nav_status"))
        self.assertFalse(fc.yielding_for_agv)

    # --- P0-04G: E-STOP delivery vs physical stop confirmation lifecycle ---
    def test_fleet_estop_lifecycle_distinguishes_queued_from_confirmed_stopped(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = _make_ros()
        ros.set_amr_telemetry({
            "robot_id": 1, "source": "HARDWARE", "status_age_ms": 50, "odom_age_ms": 50,
            "diagnostics": {"emergency_stop": False, "encoder_online": True},
            "odometry": {"linear_mps": 0.18},
        })
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME",
            "target_station": "DE_DO_1", "x": 0.728, "y": 0.40,
        })

        body, _ = fc.engage_fleet_estop()
        self.assertEqual(body["status"], "success")
        self.assertEqual(body["delivery_state"], "QUEUED")
        self.assertFalse(body["confirmed"])
        stop_cmd_id = body["agv_command"]["cmd_id"]

        # Step 2: AGV ACKs STOP and stops, AMR not yet confirmed -> ACKED_WAITING_STOP / QUEUED
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME",
            "target_station": "", "x": 0.728, "y": 0.45, "ack_cmd_id": stop_cmd_id,
        })
        st_mid = fc.get_state()["estop_status"]
        self.assertFalse(st_mid["confirmed"])
        self.assertEqual(st_mid["agv"]["delivery_state"], "CONFIRMED_STOPPED")
        self.assertEqual(st_mid["amr"]["delivery_state"], "QUEUED")

        # Step 3: AMR hardware confirms emergency_stop=True and 0 velocity -> CONFIRMED_STOPPED
        ros.set_amr_telemetry({
            "robot_id": 1, "source": "HARDWARE", "status_age_ms": 50, "odom_age_ms": 50,
            "diagnostics": {"emergency_stop": True, "encoder_online": True},
            "odometry": {"linear_mps": 0.0},
        })
        st_final = fc.get_state()["estop_status"]
        self.assertTrue(st_final["confirmed"])
        self.assertEqual(st_final["delivery_state"], "CONFIRMED_STOPPED")

    # --- Fleet API & WebSocket optional token enforcement ---
    def test_fleet_api_and_ws_enforce_tokens_when_configured(self):
        client = TestClient(app)
        with patch.dict(os.environ, {"WRMS_FLEET_API_TOKEN": "op-secret", "WRMS_ADMIN_TOKEN": "adm-secret"}):
            # Missing token -> 401
            r1 = client.post("/api/fleet/estop")
            self.assertEqual(r1.status_code, 401)
            r2 = client.post("/api/fleet/agv/telemetry", json={"robot_id": "AGV_Ver2", "state": "IDLE"})
            self.assertEqual(r2.status_code, 401)

            # Valid operator token -> 200 for estop, 403 for force=True
            r3 = client.post("/api/fleet/estop", headers={"X-Fleet-Token": "op-secret"})
            self.assertEqual(r3.status_code, 200)
            r4 = client.post(
                "/api/fleet/agv/command",
                json={"action": "stop", "force": True},
                headers={"X-Fleet-Token": "op-secret"},
            )
            self.assertEqual(r4.status_code, 403)

            # Admin token allows force=True
            r5 = client.post(
                "/api/fleet/agv/command",
                json={"action": "stop", "force": True},
                headers={"Authorization": "Bearer adm-secret"},
            )
            self.assertEqual(r5.status_code, 200)

            # ROS write routes & fleet test routes also enforce token when configured
            self.assertEqual(client.post("/api/ros/scan-points", json={"frame_id": "map", "points": []}).status_code, 401)
            self.assertEqual(client.post("/api/ros/pose", json={"x": 0.0, "y": 0.0, "yaw": 0.0}).status_code, 401)
            self.assertEqual(client.post("/api/ros/navigation/goal", json={"x": 0.0, "y": 0.0, "yaw": 0.0}).status_code, 401)
            self.assertEqual(client.post("/api/ros/navigation/cancel").status_code, 401)
            self.assertEqual(client.post("/api/ros/navigation/cancel?force=true").status_code, 401)
            self.assertEqual(client.post("/api/fleet/tests/start", json={"scenario": "station_lock"}).status_code, 401)

            # Bridge claim & status routes must enforce auth so attacker CANNOT steal ENGAGE_ESTOP / CANCEL!
            self.assertEqual(client.get("/api/ros/hardware/command").status_code, 401)
            self.assertEqual(client.get("/api/ros/navigation/command").status_code, 401)
            self.assertEqual(client.post("/api/ros/navigation/command/1/status", json={}).status_code, 401)
            self.assertEqual(client.post("/api/ros/navigation/path", json={}).status_code, 401)
            self.assertEqual(client.get("/api/ros/real-maps/command").status_code, 401)
            self.assertEqual(client.post("/api/ros/real-maps/command/1/result", json={}).status_code, 401)
            self.assertEqual(client.get("/api/ros/map-session/command").status_code, 401)
            self.assertEqual(client.post("/api/ros/map-session/status", json={}).status_code, 401)

            # Verify ENGAGE_ESTOP queued by operator is NOT stolen by unauthenticated GET, then delivered via X-Ros-Token
            hw_cmd = client.get("/api/ros/hardware/command", headers={"X-Ros-Token": "op-secret"})
            self.assertEqual(hw_cmd.status_code, 200)
            self.assertEqual((hw_cmd.json() or {}).get("action"), "ENGAGE_ESTOP")

            # Global operator write middleware blocks ALL operational write routes with 401 BEFORE 422
            for method, path in (
                ("POST", "/api/fleet/agv/command"),
                ("POST", "/api/ops/picking/start"),
                ("POST", "/api/tasks"),
                ("POST", "/api/phone-camera/pairing-code"),
                ("PUT", "/api/cv/agv-camera/config"),
                ("POST", "/api/robots/safe-stop"),
                ("POST", "/api/cv/dispatch"),
                ("POST", "/api/locations"),
            ):
                resp = client.request(method, path, json={})
                self.assertEqual(resp.status_code, 401, f"Expected 401 on {method} {path}, got {resp.status_code}")

            # Read-only ROS telemetry polling for the dashboard remains accessible (200)
            self.assertEqual(client.get("/api/ros/state").status_code, 200)
            self.assertEqual(client.get("/api/ros/pose").status_code, 200)

            # Operator token rejected for force=true cancel (403); admin token passes auth check
            self.assertEqual(
                client.post("/api/ros/navigation/cancel?force=true", headers={"X-Fleet-Token": "op-secret"}).status_code,
                403,
            )
            self.assertEqual(
                client.post("/api/ros/scan-points", json={"frame_id": "map", "points": []}, headers={"X-Ros-Token": "op-secret"}).status_code,
                200,
            )
            # E-STOP release endpoint enforces token too
            self.assertEqual(client.post("/api/fleet/estop/release").status_code, 401)
            self.assertEqual(
                client.post("/api/fleet/estop/release", headers={"X-Fleet-Token": "op-secret"}).status_code,
                200,
            )

            # WS /ws/fleet/agv rejects missing token with 1008 and accepts valid token
            with self.assertRaises(WebSocketDisconnect):
                with client.websocket_connect("/ws/fleet/agv") as ws:
                    ws.receive_text()
            with client.websocket_connect("/ws/fleet/agv", headers={"X-Fleet-Token": "op-secret"}) as ws:
                ws.send_text('{"robot_id":"AGV_Ver2","state":"IDLE","station":"HOME","x":0.728,"y":0.0}')
                ack = ws.receive_json()
                self.assertEqual(ack["type"], "telemetry_ack")

    # --- TaskProofCreate input validation against path traversal ---
    def test_task_proof_create_rejects_traversal_paths(self):
        for bad in ("../server.key", "/proofs/../etc/passwd", "a\\b.jpg", "abc\x00.jpg", "   "):
            with self.subTest(bad=bad):
                with self.assertRaises(ValidationError):
                    TaskProofCreate(proof_type="PICKUP", image_path=bad)
        # Valid legacy metadata refs and stored basenames still accepted
        ok1 = TaskProofCreate(proof_type="PICKUP", image_path="/proofs/smoke-pickup.jpg")
        ok2 = TaskProofCreate(proof_type="DELIVERY", image_path="mock://delivery")
        ok3 = TaskProofCreate(proof_type="PICKUP", image_path="task_1_pickup_123.jpg")
        self.assertEqual(ok1.image_path, "/proofs/smoke-pickup.jpg")
        self.assertEqual(ok2.image_path, "mock://delivery")
        self.assertEqual(ok3.image_path, "task_1_pickup_123.jpg")

    # --- CV upload size guard ---
    def test_cv_predict_rejects_oversize_upload(self):
        client = TestClient(app)
        oversize = b"\xff" * (10 * 1024 * 1024 + 16)
        resp = client.post("/api/cv/predict", files={"file": ("huge.jpg", oversize, "image/jpeg")})
        self.assertEqual(resp.status_code, 413)

    # --- FleetTestRunner git_sha metadata ---
    def test_fleet_test_runner_snapshot_includes_git_sha_and_suite_version(self):
        runner = FleetTestRunner(coordinator=fleet_coordinator)
        snap = runner._public_snapshot({
            "run_id": "fleet_test_unit",
            "git_sha": "abc1234",
            "suite_version": "2.1",
            "scenario": "station_lock",
            "status": "PASSED",
            "passed": True,
            "auto_confirm_ai": True,
            "current_step": "done",
            "started_at": "2026-12-20T00:00:00+00:00",
            "updated_at": "2026-12-20T00:00:01+00:00",
            "finished_at": "2026-12-20T00:00:01+00:00",
            "duration_sec": 1.0,
            "_started_mono": 0.0,
            "metrics": {},
            "results": [],
            "steps": [],
        })
        self.assertEqual(snap["git_sha"], "abc1234")
        self.assertEqual(snap["suite_version"], "2.1")

    # --- P0-03: Calibrated 5-station AMR<->AGV alignment (<= 1.5 cm residual) ---
    def test_calibrated_amr_agv_affine_alignment_under_15mm(self):
        import math
        from app.services.fleet_coordinator import AGV_CANONICAL_STATIONS, AMR_STATION_COORDS, amr_to_map_coords

        for code, (gx, gy) in AGV_CANONICAL_STATIONS.items():
            ac = AMR_STATION_COORDS[code]
            mx, my, _ = amr_to_map_coords(ac["x"], ac["y"])
            err_cm = math.hypot(mx - gx, my - gy) * 100.0
            self.assertLessEqual(err_cm, 1.5, f"Station {code} affine residual {err_cm:.2f} cm > 1.5 cm")

    # --- Routing regression: never pick VIA_CENTER as hold spot inside LINE-01 corridor ---
    def test_plan_amr_route_never_holds_on_via_center_inside_corridor(self):
        from app.services.fleet_routing import LANE_CLEAR_M, dist_to_corridor, plan_amr_route

        corridor = [(0.728, 0.000), (0.728, 0.812)]
        route = plan_amr_route((0.732, 0.801), "HOME", (0.728, 0.000), corridor)
        self.assertTrue(route["legs"], "Expected AMR-01 to step out of LINE-01 corridor")
        last_code, last_xy = route["legs"][-1]
        self.assertNotEqual(last_code, "VIA_CENTER")
        self.assertGreaterEqual(dist_to_corridor(last_xy, corridor), LANE_CLEAR_M - 1e-6)

    # --- P0 Regression: Fleet E-STOP latch blocks non-coordinator motion & hardware-unlock routes ---
    def test_fleet_estop_latch_blocks_ros_goal_task_start_hw_unlock_and_legacy_agv(self):
        from app.db.database import SessionLocal
        from app.models.location import Location
        from app.models.product import Product
        from app.models.robot import Robot
        from app.models.task import Task
        from app.services.navigation import navigation_state
        from app.services.ros_state import ros_state

        client = TestClient(app)
        db = SessionLocal()
        task_id = None
        try:
            fleet_coordinator.reset()
            # Bring AMR bridge + Nav2 + localization online with valid pose
            amr = db.query(Robot).filter(Robot.robot_type == "AMR", Robot.is_active.is_(True)).first()
            agv = db.query(Robot).filter(Robot.robot_type == "LINE", Robot.is_active.is_(True)).first()
            if amr is None:
                amr = Robot(robot_code="AMR-01", name="AMR-01", robot_type="AMR", is_active=True)
                db.add(amr)
                db.flush()
            if agv is None:
                agv = Robot(robot_code="LINE-01", name="LINE-01", robot_type="LINE", is_active=True)
                db.add(agv)
                db.flush()
            locs = db.query(Location).filter(Location.is_active.is_(True)).limit(2).all()
            if len(locs) < 2:
                loc1 = Location(code="TEST_PICK", name="Test Pick", location_type="PICKUP", x=0.1, y=0.0, yaw=0.0, is_active=True)
                loc2 = Location(code="TEST_DROP", name="Test Drop", location_type="RACK", x=1.0, y=0.0, yaw=0.0, is_active=True)
                db.add_all([loc1, loc2])
                db.flush()
                locs = [loc1, loc2]
            prod = db.query(Product).first()
            if prod is None:
                prod = Product(sku="TEST-SKU", name="Test Cargo", is_active=True)
                db.add(prod)
                db.flush()
            task = Task(
                task_code="ESTOP-TEST-001",
                product_id=prod.id,
                robot_id=amr.id,
                pickup_location_id=locs[0].id,
                dropoff_location_id=locs[1].id,
                status="WAITING",
                progress=0,
                is_paused=False,
                cancel_requested=False,
            )
            db.add(task)
            db.commit()
            db.refresh(task)
            task_id = task.id

            ros_state.set_status({
                "bridge_online": True,
                "nav2_online": True,
                "slam_online": True,
                "map_status": "RECEIVED",
                "lidar_online": True,
                "localization_available": True,
                "tf_available": True,
            })
            ros_state.set_pose({"robot_id": amr.id, "frame_id": "map", "x": 0.0, "y": 0.0, "yaw": 0.0})
            navigation_state.set_nav2_online(True)
            # Clear any leftover active nav goal
            if navigation_state.get_status().get("state") in {"SENDING", "NAVIGATING"}:
                navigation_state.create_cancel(force_clear=True)

            with patch.dict(
                os.environ,
                {
                    "WRMS_FLEET_API_TOKEN": "op-secret",
                    "WRMS_ADMIN_TOKEN": "adm-secret",
                    "WRMS_AGV_ENABLE_COMMANDS": "1",
                },
            ):
                op_headers = {"X-Fleet-Token": "op-secret"}
                ros_headers = {"X-Ros-Token": "op-secret"}

                # Engage fleet E-STOP latch
                estop_resp = client.post("/api/fleet/estop", headers=op_headers)
                self.assertEqual(estop_resp.status_code, 200)
                self.assertTrue(fleet_coordinator.is_estop_active())
                # Drain the queued ENGAGE_ESTOP hardware command
                _ = client.get("/api/ros/hardware/command", headers=ros_headers)

                # 1. Direct Nav2 goal bypass MUST be blocked with 409
                r_goal = client.post(
                    "/api/ros/navigation/goal",
                    json={"x": 0.9, "y": 0.0, "yaw": 0.0},
                    headers=op_headers,
                )
                self.assertEqual(r_goal.status_code, 409)
                self.assertNotIn(navigation_state.get_status().get("state"), {"SENDING", "NAVIGATING"})
                self.assertIsNone(navigation_state.claim_pending())

                # 2. Task start bypass MUST be blocked with 409 and task stays WAITING
                r_task = client.patch(f"/api/tasks/{task_id}/start", headers=op_headers)
                self.assertEqual(r_task.status_code, 409)
                db.expire_all()
                self.assertEqual(db.get(Task, task_id).status, "WAITING")
                self.assertNotIn(navigation_state.get_status().get("state"), {"SENDING", "NAVIGATING"})

                # 3. Direct AMR hardware unlock/arm bypass MUST be blocked with 409; ENGAGE_ESTOP stays 200
                r_rel = client.post(
                    "/api/ros/hardware/control",
                    json={"action": "RELEASE_ESTOP"},
                    headers=op_headers,
                )
                self.assertEqual(r_rel.status_code, 409)
                r_arm = client.post(
                    "/api/ros/hardware/control",
                    json={"action": "CLEAR_FAULT_AND_ARM"},
                    headers=op_headers,
                )
                self.assertEqual(r_arm.status_code, 409)
                r_eng = client.post(
                    "/api/ros/hardware/control",
                    json={"action": "ENGAGE_ESTOP"},
                    headers=op_headers,
                )
                self.assertEqual(r_eng.status_code, 200)
                self.assertEqual(client.get("/api/ros/hardware/command", headers=ros_headers).json().get("action"), "ENGAGE_ESTOP")

                # 4. Legacy /api/agv/{code}/command motion bypass MUST be blocked with 409; stop stays allowed
                r_agv_start = client.post(
                    f"/api/agv/{agv.robot_code}/command",
                    json={"action": "start"},
                    headers=op_headers,
                )
                self.assertEqual(r_agv_start.status_code, 409)
                r_agv_stop = client.post(
                    f"/api/agv/{agv.robot_code}/command",
                    json={"action": "stop"},
                    headers=op_headers,
                )
                self.assertEqual(r_agv_stop.status_code, 200)

                # 5. Releasing via /api/fleet/estop/release restores normal goal dispatch
                r_unlatch = client.post("/api/fleet/estop/release", headers=op_headers)
                self.assertEqual(r_unlatch.status_code, 200)
                self.assertFalse(fleet_coordinator.is_estop_active())
                r_goal_ok = client.post(
                    "/api/ros/navigation/goal",
                    json={"x": 0.9, "y": 0.0, "yaw": 0.0},
                    headers=op_headers,
                )
                self.assertEqual(r_goal_ok.status_code, 200)
                self.assertEqual(r_goal_ok.json().get("state"), "SENDING")
        finally:
            if navigation_state.get_status().get("state") in {"SENDING", "NAVIGATING"}:
                navigation_state.create_cancel(force_clear=True)
            fleet_coordinator.reset()
            if task_id is not None:
                t_obj = db.get(Task, task_id)
                if t_obj is not None:
                    db.delete(t_obj)
                    db.commit()
            db.close()

    # --- F1 Regression: Pre-queued legacy /api/agv command replaced by STOP on fleet E-STOP ---
    def test_fleet_estop_replaces_prequeued_legacy_agv_command_with_stop(self):
        from app.services.agv_runtime import agv_runtime

        client = TestClient(app)
        telem = {
            "x": 0.728,
            "y": 0.0,
            "yaw": 0.0,
            "dist": 0.0,
            "speed": 0.0,
            "line_mask": 4,
            "line_err": 0.0,
            "ticks_l": 0,
            "ticks_r": 0,
            "pwm_l": 0,
            "pwm_r": 0,
            "ack_id": 0,
            "auto_loop": False,
            "state": "STOPPED",
        }
        try:
            fleet_coordinator.reset()
            with patch.dict(
                os.environ,
                {
                    "WRMS_FLEET_API_TOKEN": "op-secret",
                    "WRMS_AGV_ENABLE_COMMANDS": "1",
                    "WRMS_AGV_TOKEN": "agv-secret",
                },
            ):
                op_headers = {"X-Fleet-Token": "op-secret"}
                agv_headers = {"X-AGV-Token": "agv-secret"}

                for payload in ({"action": "start"}, {"action": "mission", "mission_id": "M2"}):
                    with self.subTest(payload=payload):
                        fleet_coordinator.reset()
                        with agv_runtime._lock:
                            agv_runtime._robots.clear()

                        t1 = client.post("/api/agv/LINE-01/telemetry", json=telem, headers=agv_headers)
                        self.assertEqual(t1.status_code, 200)

                        queued = client.post("/api/agv/LINE-01/command", json=payload, headers=op_headers)
                        self.assertEqual(queued.status_code, 200)
                        queued_id = queued.json()["cmd_id"]

                        estop = client.post("/api/fleet/estop", headers=op_headers)
                        self.assertEqual(estop.status_code, 200)

                        t2 = client.post("/api/agv/LINE-01/telemetry", json=telem, headers=agv_headers)
                        self.assertEqual(t2.status_code, 200)
                        body = t2.json()
                        self.assertEqual(body["cmd"], "STOP")
                        self.assertGreater(body["cmd_id"], queued_id)
        finally:
            fleet_coordinator.reset()
            with agv_runtime._lock:
                agv_runtime._robots.clear()

    # --- F12 Regression: RosMapPayload enforces dimension and cell count limits ---
    def test_ros_map_payload_enforces_dimension_and_cell_limits(self):
        from app.schemas.ros import RosMapOrigin, RosMapPayload

        ok = RosMapPayload(
            width=2,
            height=2,
            resolution=0.03,
            origin=RosMapOrigin(),
            map_hash="abc",
            data=[0, 100, -1, 0],
        )
        self.assertEqual(len(ok.data), 4)

        with self.assertRaises(ValidationError):
            RosMapPayload(
                width=5000,
                height=1,
                resolution=0.03,
                origin=RosMapOrigin(),
                map_hash="abc",
                data=[0],
            )
        with self.assertRaises(ValidationError):
            RosMapPayload(
                width=2500,
                height=2500,
                resolution=0.03,
                origin=RosMapOrigin(),
                map_hash="abc",
                data=[],
            )


if __name__ == "__main__":
    unittest.main()
