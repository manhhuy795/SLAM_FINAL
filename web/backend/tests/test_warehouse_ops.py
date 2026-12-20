"""Tests for 2-way warehouse operations (PUTAWAY & multi-stop PICKING)
and SSRF-safe LINE-01 Android IP Webcam CV integration.
"""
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
from sqlalchemy import select

from app.db.database import SessionLocal
from app.main import app
from app.models.location import Location
from app.services import agv_camera
from app.services.fleet_coordinator import fleet_coordinator
from app.services.inventory import sync_arena_stations_and_products
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state
from app.services.warehouse_ops import warehouse_ops


def _fake_recognition(classes: list[str]) -> dict:
    objs = [
        {
            "id": i + 1,
            "class_name": c,
            "confidence_percent": 96.0 if c in ("cylinder", "rectangular_box", "triangular_prism") else 40.0,
            "bbox_xyxy": [10, 10, 100, 100],
            "needs_review": c not in ("cylinder", "rectangular_box", "triangular_prism"),
        }
        for i, c in enumerate(classes)
    ]
    return {
        "predicted_class": classes[0] if len(classes) == 1 else (f"{len(classes)} vật thể" if classes else None),
        "confidence_percent": 96.0 if classes else 0.0,
        "decision_status": "CLASSIFIED" if len(classes) == 1 else ("MULTI_OBJECT_DETECTED" if classes else "NO_OBJECT"),
        "needs_review": False,
        "total_objects": len(objs),
        "detected_objects": objs,
    }


def _seed_racks(stock_each: int = 5) -> None:
    db = SessionLocal()
    try:
        res = sync_arena_stations_and_products(db)
        for code in ("DE_DO_1", "DE_DO_2", "DE_DO_3"):
            loc = res["locations"][code]
            loc.stock_qty = stock_each
        db.commit()
    finally:
        db.close()


def _get_stock(code: str) -> int:
    db = SessionLocal()
    try:
        loc = db.scalar(select(Location).where(Location.code == code))
        return int(loc.stock_qty or 0) if loc else -1
    finally:
        db.close()


class TestAgvCameraSsrf(unittest.TestCase):
    def test_validate_allows_private_ipv4_and_defaults_port(self):
        self.assertEqual(agv_camera.validate_agv_camera_url(""), "")
        self.assertEqual(agv_camera.validate_agv_camera_url("http://192.168.1.55:8080"), "http://192.168.1.55:8080")
        self.assertEqual(agv_camera.validate_agv_camera_url("192.168.1.55"), "http://192.168.1.55:8080")
        self.assertEqual(agv_camera.validate_agv_camera_url("http://10.0.0.12:8081/"), "http://10.0.0.12:8081")
        self.assertEqual(agv_camera.validate_agv_camera_url("http://172.16.5.4:8080"), "http://172.16.5.4:8080")
        # Loopback is blocked by default to prevent localhost blind SSRF
        with self.assertRaises(ValueError):
            agv_camera.validate_agv_camera_url("http://127.0.0.1:8080")
        with patch.dict(os.environ, {"WRMS_ALLOW_LOOPBACK_CAMERA": "1"}):
            self.assertEqual(agv_camera.validate_agv_camera_url("http://127.0.0.1:8080"), "http://127.0.0.1:8080")

    def test_validate_rejects_ssrf_vectors(self):
        bad_urls = [
            "https://192.168.1.55:8080",
            "file:///etc/passwd",
            "http://example.com:8080",
            "http://localhost:8080",
            "http://8.8.8.8:8080",
            "http://169.254.169.254:80",
            "http://user:pass@192.168.1.55:8080",
            "http://192.168.1.55:8080/shot.jpg",
            "http://192.168.1.55:8080?x=1",
            "http://0.0.0.0:8080",
        ]
        for url in bad_urls:
            with self.subTest(url=url):
                with self.assertRaises(ValueError):
                    agv_camera.validate_agv_camera_url(url)


class TestWarehouseOpsEndpoints(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(app)
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()
        ros_state.set_status({"bridge_online": False, "nav2_online": False})
        navigation_state.set_nav2_online(False)
        _seed_racks(stock_each=5)
        self._orig_cfg_path = agv_camera._CONFIG_PATH
        self._tmp_cfg = BACKEND_DIR / "data" / "_test_agv_camera.json"
        if self._tmp_cfg.exists():
            self._tmp_cfg.unlink()
        agv_camera._CONFIG_PATH = self._tmp_cfg
        agv_camera.reset_agv_camera_cache_for_tests()

    def tearDown(self):
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()
        agv_camera._CONFIG_PATH = self._orig_cfg_path
        agv_camera.reset_agv_camera_cache_for_tests()
        if self._tmp_cfg.exists():
            self._tmp_cfg.unlink()

    def _bring_agv_online(self, station: str = "HOME", state: str = "IDLE"):
        fleet_coordinator.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": state,
            "station": station,
            "x": 0.72,
            "y": 0.0,
            "voltage": 11.8,
            "battery_pct": 85,
        })

    def _bring_amr_online(self):
        ros_state.set_status({"bridge_online": True, "nav2_online": True})
        ros_state.set_pose({"x": 0.0, "y": 0.0, "yaw": 0.0, "robot_id": 1})
        navigation_state.set_nav2_online(True)

    def test_multistop_picking_line01_end_to_end(self):
        self._bring_agv_online(station="HOME", state="IDLE")

        # 1. Start multi-stop PICKING: DE_DO_1 (cylinder) -> DE_DO_2 (rectangular_box) -> HOME
        resp = self.client.post(
            "/api/ops/picking/start",
            json={"stations": ["DE_DO_1", "DE_DO_2"], "robot": "LINE-01"},
        )
        self.assertEqual(resp.status_code, 200, resp.text)
        trip = resp.json()["trip"]
        trip_id = trip["trip_id"]
        self.assertEqual(trip["mode"], "PICKING")
        self.assertEqual(trip["robot_code"], "LINE-01")
        self.assertEqual(trip["phase"], "DRIVING_TO_STOP")
        self.assertEqual(trip["target_station"], "DE_DO_1")
        self.assertEqual(trip["route_stations"], ["HOME", "DE_DO_1", "DE_DO_2", "HOME"])

        # 2. AGV arrives at DE_DO_1 via telemetry -> transitions to WAITING_PICK_VERIFY
        t_resp = self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "DE_DO_1", "x": 1.45, "y": 0.8},
        )
        self.assertEqual(t_resp.status_code, 200)
        st = self.client.get("/api/ops/state").json()
        self.assertEqual(st["active_by_robot"]["LINE-01"]["phase"], "WAITING_PICK_VERIFY")

        # 3. Verify wrong item (rectangular_box instead of cylinder) -> blocked
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["rectangular_box"])):
            v1 = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertEqual(v1.status_code, 200)
            self.assertFalse(v1.json()["verified"])
            self.assertEqual(v1.json()["evaluation"]["reason_code"], "WRONG_ITEM")

        # 4. Verify OOD -> blocked & streak 0
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["cylinder", "unknown_ood"])):
            v_ood = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertEqual(v_ood.status_code, 200)
            self.assertFalse(v_ood.json()["verified"])
            self.assertEqual(v_ood.json()["evaluation"]["reason_code"], "OOD_DETECTED")

        # 5. Two clean frames with cylinder -> stock DE_DO_1 decrements 5 -> 4, advances to DE_DO_2
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["cylinder"])):
            f1 = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertEqual(f1.status_code, 200)
            self.assertFalse(f1.json()["verified"])
            self.assertEqual(f1.json()["verify_streak"], 1)

            f2 = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertEqual(f2.status_code, 200)
            body = f2.json()
            self.assertTrue(body["verified"])
            self.assertTrue(body["advanced"])
            self.assertEqual(body["trip"]["phase"], "DRIVING_TO_STOP")
            self.assertEqual(body["trip"]["target_station"], "DE_DO_2")
            self.assertEqual(body["trip"]["collected_classes"], ["cylinder"])
        self.assertEqual(_get_stock("DE_DO_1"), 4)

        # 6. AGV arrives at DE_DO_2
        self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "DE_DO_2", "x": 0.72, "y": 1.62},
        )
        # Missing previously collected cylinder -> blocked!
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["rectangular_box"])):
            vm = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertFalse(vm.json()["verified"])
            self.assertEqual(vm.json()["evaluation"]["reason_code"], "MISSING_COLLECTED_ITEM")

        # Both cylinder + rectangular_box present (2 frames) -> stock DE_DO_2 5 -> 4, returns HOME
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["cylinder", "rectangular_box"])):
            self.client.post(f"/api/ops/trips/{trip_id}/verify")
            r2 = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertTrue(r2.json()["verified"])
            self.assertEqual(r2.json()["trip"]["phase"], "RETURNING_HOME")
            self.assertEqual(r2.json()["trip"]["target_station"], "HOME")
        self.assertEqual(_get_stock("DE_DO_2"), 4)

        # 7. AGV arrives at HOME -> WAITING_HOME_UNLOAD -> empty tray 2 frames -> COMPLETED
        self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME", "x": 0.72, "y": 0.0},
        )
        st_home = self.client.get("/api/ops/state").json()
        self.assertEqual(st_home["active_by_robot"]["LINE-01"]["phase"], "WAITING_HOME_UNLOAD")

        # Still holding items at HOME -> blocked
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["cylinder"])):
            vh = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertFalse(vh.json()["verified"])
            self.assertEqual(vh.json()["evaluation"]["reason_code"], "HOME_TRAY_NOT_EMPTY")

        # Empty tray 2 frames -> COMPLETED
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition([])):
            self.client.post(f"/api/ops/trips/{trip_id}/verify")
            done = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertTrue(done.json()["verified"])
            self.assertTrue(done.json()["completed"])
            self.assertEqual(done.json()["trip"]["phase"], "COMPLETED")

        final_state = self.client.get("/api/ops/state").json()
        self.assertEqual(final_state["active_trips"], [])
        self.assertEqual(final_state["recent_trips"][0]["trip_id"], trip_id)

    def test_putaway_line01_anti_wrong_removal_and_stock_increment(self):
        self._bring_agv_online(station="HOME", state="IDLE")
        resp = self.client.post(
            "/api/ops/putaway/start",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "robot": "LINE-01"},
        )
        self.assertEqual(resp.status_code, 200)
        trip_id = resp.json()["trip"]["trip_id"]

        # Arrive at DE_DO_1
        self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "DE_DO_1", "x": 1.45, "y": 0.8},
        )
        # Operator accidentally removes rectangular_box (leaves cylinder) -> blocked!
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["cylinder"])):
            wrong = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertFalse(wrong.json()["verified"])
            self.assertEqual(wrong.json()["evaluation"]["reason_code"], "TARGET_STILL_ON_TRAY")

        # Operator removes BOTH items (accidentally removed rectangular_box too!) -> blocked!
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition([])):
            both_gone = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertFalse(both_gone.json()["verified"])
            self.assertEqual(both_gone.json()["evaluation"]["reason_code"], "WRONG_ITEM_REMOVED")

        # Correct unload: only rectangular_box remains -> 2 frames -> DE_DO_1 stock 5 -> 6
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["rectangular_box"])):
            self.client.post(f"/api/ops/trips/{trip_id}/verify")
            ok1 = self.client.post(f"/api/ops/trips/{trip_id}/verify")
            self.assertTrue(ok1.json()["verified"])
            self.assertEqual(ok1.json()["trip"]["target_station"], "DE_DO_2")
        self.assertEqual(_get_stock("DE_DO_1"), 6)

        # Arrive at DE_DO_2 -> override -> DE_DO_2 stock 5 -> 6, returns HOME
        self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "DE_DO_2", "x": 0.72, "y": 1.62},
        )
        ov = self.client.post(f"/api/ops/trips/{trip_id}/override", json={"reason": "test_ok"})
        self.assertEqual(ov.status_code, 200)
        self.assertEqual(ov.json()["trip"]["phase"], "RETURNING_HOME")
        self.assertEqual(_get_stock("DE_DO_2"), 6)

        # Arrive HOME -> auto-completes PUTAWAY
        self.client.post(
            "/api/fleet/agv/telemetry",
            json={"robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME", "x": 0.72, "y": 0.0},
        )
        st = self.client.get("/api/ops/state").json()
        self.assertEqual(st["active_trips"], [])
        self.assertEqual(st["recent_trips"][0]["phase"], "COMPLETED")

    def test_auto_robot_selects_amr_and_cancel_works(self):
        self._bring_amr_online()
        resp = self.client.post(
            "/api/ops/picking/start",
            json={"stations": ["DE_DO_3"], "robot": "auto"},
        )
        self.assertEqual(resp.status_code, 200, resp.text)
        trip = resp.json()["trip"]
        self.assertEqual(trip["robot_code"], "AMR-01")
        self.assertEqual(trip["target_station"], "DE_DO_3")

        # Cancel trip
        c = self.client.post(f"/api/ops/trips/{trip['trip_id']}/cancel", json={"reason": "operator_cancel"})
        self.assertEqual(c.status_code, 200)
        self.assertTrue(c.json()["cancelled"])
        self.assertEqual(self.client.get("/api/ops/state").json()["active_trips"], [])

    def test_two_robots_same_cargo_auto_split_racks_to_avoid_conflict(self):
        # Both robots at/near HOME carrying identical [cylinder (DE_DO_1), rectangular_box (DE_DO_2)]
        self._bring_agv_online(station="HOME", state="IDLE")
        self._bring_amr_online()

        r1 = self.client.post(
            "/api/ops/putaway/start",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "robot": "LINE-01"},
        )
        self.assertEqual(r1.status_code, 200, r1.text)
        t1 = r1.json()["trip"]
        self.assertEqual(t1["route_stations"], ["HOME", "DE_DO_1", "DE_DO_2", "HOME"])

        # Second robot (AMR-01) sees DE_DO_1 is occupied/targeted by LINE-01 -> automatically goes DE_DO_2 first!
        r2 = self.client.post(
            "/api/ops/putaway/start",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "robot": "AMR-01"},
        )
        self.assertEqual(r2.status_code, 200, r2.text)
        t2 = r2.json()["trip"]
        self.assertEqual(t2["route_stations"], ["HOME", "DE_DO_2", "DE_DO_1", "HOME"])

    def test_agv_camera_config_and_capture_auto_dispatch(self):
        put_bad = self.client.put("/api/cv/agv-camera/config", json={"base_url": "http://169.254.169.254"})
        self.assertEqual(put_bad.status_code, 400)

        put_ok = self.client.put("/api/cv/agv-camera/config", json={"base_url": "http://192.168.1.77:8080"})
        self.assertEqual(put_ok.status_code, 200)
        self.assertEqual(put_ok.json()["video_url"], "http://192.168.1.77:8080/video")

        self._bring_agv_online(station="HOME", state="IDLE")
        with patch("app.api.routes.ops.fetch_agv_camera_snapshot", return_value=b"\xff\xd8fakejpeg"), \
             patch("app.api.routes.ops.predict_image", return_value=_fake_recognition(["triangular_prism"])):
            cap = self.client.post("/api/cv/agv-camera/capture-predict", json={"auto_dispatch": True})
            self.assertEqual(cap.status_code, 200)
            body = cap.json()
            self.assertTrue(body["dispatched"])
            self.assertEqual(body["trip"]["robot_code"], "LINE-01")
            self.assertEqual(body["trip"]["target_station"], "DE_DO_3")

    def test_on_amr_nav_status_ignores_mismatched_goal_location_code(self):
        self._bring_amr_online()
        resp = self.client.post("/api/ops/picking/start", json={"stations": ["DE_DO_1"], "robot": "AMR-01"})
        self.assertEqual(resp.status_code, 200, resp.text)
        # Move AMR physically to DE_DO_3 and complete a manual DE_DO_3 goal (real NavigationState payload)
        ros_state.set_pose({"robot_id": 1, "frame_id": "map", "x": 0.82, "y": -0.82, "yaw": -1.57})
        st = navigation_state.get_status()
        navigation_state.claim_pending()
        navigation_state.set_status(st["command_id"], {"state": "CANCELLED"})
        manual = navigation_state.create_goal(0.82, -0.82, -1.57, location={"id": None, "code": "DE_DO_3", "name": "DE_DO_3"})
        navigation_state.claim_pending()
        done = navigation_state.set_status(manual["command_id"], {"state": "SUCCEEDED"})
        self.assertFalse(warehouse_ops.on_amr_nav_status(done))
        trip = warehouse_ops.get_state()["active_trips"][0]
        self.assertEqual(trip["phase"], "DRIVING_TO_STOP")

    def test_parallel_putaway_splits_first_rack_even_when_agv_starts_at_de_do_2(self):
        # LINE-01 starts parked at DE_DO_2, receives [cylinder, rectangular_box] -> targets DE_DO_1 first.
        # AMR-01 receives the same cargo -> must prioritize avoiding LINE-01's active target (DE_DO_1)
        # over LINE-01's departing station (DE_DO_2), so the two robots still split racks cleanly.
        self._bring_agv_online(station="DE_DO_2", state="AT_STATION")
        self._bring_amr_online()
        r1 = self.client.post(
            "/api/ops/putaway/start",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "robot": "LINE-01"},
        )
        self.assertEqual(r1.status_code, 200, r1.text)
        t1 = r1.json()["trip"]
        self.assertEqual(t1["target_station"], "DE_DO_1")

        r2 = self.client.post(
            "/api/ops/putaway/start",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "robot": "AMR-01"},
        )
        self.assertEqual(r2.status_code, 200, r2.text)
        t2 = r2.json()["trip"]
        self.assertEqual(t2["target_station"], "DE_DO_2")


if __name__ == "__main__":
    unittest.main()
