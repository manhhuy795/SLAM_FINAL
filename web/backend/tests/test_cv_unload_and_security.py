import http.client
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from fastapi import HTTPException
from fastapi.testclient import TestClient
from sqlalchemy import create_engine
from sqlalchemy.orm import sessionmaker

from app.api.routes import cv as cv_routes
from app.db.base import Base
from app.db.deps import get_db
from app.main import app
from app.models.location import Location
from app.models.robot import Robot
from app.models.task import Task
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state
from app.services.task_executor import TaskExecutorError, task_executor


class _FakeHeaders(dict):
    def get(self, key, default=None):
        for k, v in self.items():
            if k.lower() == key.lower():
                return v
        return default


class _FakeHttpResponse:
    def __init__(self, body: bytes, content_type: str = "image/jpeg"):
        self._body = body
        self.headers = _FakeHeaders({"Content-Type": content_type})

    def read(self, n: int = -1) -> bytes:
        if n < 0:
            return self._body
        return self._body[:n]

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        return False


class TestCvSecurityAndUnloadGate(unittest.TestCase):
    def setUp(self):
        self._tmpdir = tempfile.TemporaryDirectory()
        db_path = Path(self._tmpdir.name) / "test_cv_gate.db"
        self.engine = create_engine(
            f"sqlite:///{db_path}", connect_args={"check_same_thread": False}
        )
        Base.metadata.create_all(bind=self.engine)
        self.SessionLocal = sessionmaker(
            autocommit=False, autoflush=False, bind=self.engine
        )
        with self.SessionLocal() as db:
            db.add(
                Robot(
                    robot_code="AMR-01",
                    name="AMR 01",
                    robot_type="AMR",
                    is_active=True,
                )
            )
            db.commit()

        def _override_get_db():
            db = self.SessionLocal()
            try:
                yield db
            finally:
                db.close()

        self._prev_override = app.dependency_overrides.get(get_db)
        app.dependency_overrides[get_db] = _override_get_db
        self.client = TestClient(app)
        navigation_state.__init__()
        ros_state.__init__()
        cv_routes.reset_unload_streaks()

    def tearDown(self):
        if self._prev_override is not None:
            app.dependency_overrides[get_db] = self._prev_override
        else:
            app.dependency_overrides.pop(get_db, None)
        navigation_state.__init__()
        ros_state.__init__()
        cv_routes.reset_unload_streaks()
        self.engine.dispose()
        self._tmpdir.cleanup()

    def _bring_nav2_online(self):
        ros_state.set_status(
            {
                "bridge_online": True,
                "nav2_online": True,
                "localization_available": True,
                "tf_available": True,
            }
        )
        ros_state.set_pose({"robot_id": 1, "x": 0.0, "y": 0.0, "yaw": 0.0})
        navigation_state.set_nav2_online(True)

    def _dispatch_and_arrive_at_rack(self, cls_name: str = "cylinder") -> int:
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch",
            json={
                "predicted_class": cls_name,
                "confidence_percent": 96.5,
                "auto_navigate": True,
                "require_unload_verification": True,
            },
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        body = disp.json()
        self.assertTrue(body["dispatched"])
        task_id = body["task"]["id"]

        nav = navigation_state.get_status()
        self.assertEqual(nav["goal"]["task"]["stage"], "DELIVERY")
        cmd = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd)
        cmd_id = cmd["id"]
        arrived = self.client.post(
            f"/api/ros/navigation/command/{cmd_id}/status",
            json={"command_id": cmd_id, "state": "SUCCEEDED"},
        )
        self.assertEqual(arrived.status_code, 200, arrived.text)
        return task_id

    def test_ssrf_ignores_client_url_and_blocks_redirects_bad_payloads_and_incomplete_read(self):
        captured_urls = []

        class _RecordingOpener:
            def open(self, req, timeout=4.0):
                captured_urls.append(req.full_url)
                return _FakeHttpResponse(b"\xff\xd8\xff\xd9", "image/jpeg")

        with patch.object(cv_routes, "build_opener", return_value=_RecordingOpener()):
            resp = self.client.get(
                "/api/cv/amr-camera/snapshot?camera_url=http://127.0.0.1:8000/api/robots"
            )
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.headers["content-type"], "image/jpeg")
        self.assertEqual(
            captured_urls,
            [f"{cv_routes.DEFAULT_AMR_CAMERA_URL}/snapshot.jpg"],
        )

        # Redirect must be blocked with 502 and no internal exception leak
        handler = cv_routes._NoRedirectHandler()
        with self.assertRaises(cv_routes._NoRedirectError):
            handler.redirect_request(None, None, 302, "Found", {}, "http://169.254.169.254/")

        class _RedirectOpener:
            def open(self, req, timeout=4.0):
                raise cv_routes._NoRedirectError("Blocked redirect (302)")

        with patch.object(cv_routes, "build_opener", return_value=_RedirectOpener()):
            with self.assertRaises(HTTPException) as ctx:
                cv_routes._fetch_camera_snapshot()
        self.assertEqual(ctx.exception.status_code, 502)
        self.assertNotIn("169.254", ctx.exception.detail)

        # Non-JPEG Content-Type must be rejected
        class _HtmlOpener:
            def open(self, req, timeout=4.0):
                return _FakeHttpResponse(b"<html>secret</html>", "text/html")

        with patch.object(cv_routes, "build_opener", return_value=_HtmlOpener()):
            with self.assertRaises(HTTPException) as ctx:
                cv_routes._fetch_camera_snapshot()
        self.assertEqual(ctx.exception.status_code, 502)

        # Oversized payload (> 5 MB) must be rejected
        class _HugeOpener:
            def open(self, req, timeout=4.0):
                return _FakeHttpResponse(
                    b"\xff\xd8" + (b"\x00" * (cv_routes.MAX_CAMERA_SNAPSHOT_BYTES + 10)),
                    "image/jpeg",
                )

        with patch.object(cv_routes, "build_opener", return_value=_HugeOpener()):
            with self.assertRaises(HTTPException) as ctx:
                cv_routes._fetch_camera_snapshot()
        self.assertEqual(ctx.exception.status_code, 502)

        # Mid-stream camera disconnect (IncompleteRead) must return 503, not 500
        class _IncompleteResp(_FakeHttpResponse):
            def read(self, n: int = -1) -> bytes:
                raise http.client.IncompleteRead(b"\xff\xd8", 1024)

        class _IncompleteOpener:
            def open(self, req, timeout=4.0):
                return _IncompleteResp(b"", "image/jpeg")

        with patch.object(cv_routes, "build_opener", return_value=_IncompleteOpener()):
            with self.assertRaises(HTTPException) as ctx:
                cv_routes._fetch_camera_snapshot()
        self.assertEqual(ctx.exception.status_code, 503)

    def test_resolve_dispatch_blocks_any_needs_review_object_even_with_high_conf_sibling(self):
        rec = {
            "needs_review": True,
            "detected_objects": [
                {"class_name": "cylinder", "confidence_percent": 94.0, "needs_review": False},
                {"class_name": "cylinder", "confidence_percent": 41.0, "needs_review": True},
            ],
        }
        cls_name, conf, reason = cv_routes._resolve_dispatch_class(rec)
        self.assertIsNone(cls_name)
        self.assertAlmostEqual(conf, 41.0, places=1)
        self.assertIsNotNone(reason)

        rec2 = {
            "needs_review": False,
            "detected_objects": [
                {"class_name": "cylinder", "confidence_percent": 92.0, "needs_review": False},
                {"class_name": "cylinder", "confidence_percent": 52.0, "needs_review": True},
            ],
        }
        cls_name2, _, reason2 = cv_routes._resolve_dispatch_class(rec2)
        self.assertIsNone(cls_name2)
        self.assertIsNotNone(reason2)

    def test_proof_of_unload_gate_rejects_client_bypass_requires_2_frames_and_returns_home(self):
        task_id = self._dispatch_and_arrive_at_rack("cylinder")

        task_after_arrival = self.client.get(f"/api/tasks/{task_id}").json()
        self.assertEqual(task_after_arrival["status"], "ARRIVED_AT_DELIVERY")

        # Stock must NOT be incremented yet and robot is LOCKED from new dispatch
        racks = {r["code"]: r for r in self.client.get("/api/inventory").json()["racks"]}
        self.assertEqual(racks["DE_DO_1"]["stock_qty"], 0)
        disp2 = self.client.post(
            "/api/cv/dispatch",
            json={
                "predicted_class": "rectangular_box",
                "confidence_percent": 92.0,
                "auto_navigate": True,
                "require_unload_verification": True,
            },
        )
        self.assertEqual(disp2.status_code, 201)
        self.assertFalse(disp2.json()["dispatched"])

        # 1. Client tries to bypass with expected_removed_from_count=20 while item is still on tray
        still_on_tray = {
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 93.0, "needs_review": False}
            ],
            "needs_review": False,
        }
        with patch.object(cv_routes, "predict_image", return_value=still_on_tray):
            res_bypass = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload",
                files={"file": ("tray.jpg", b"\xff\xd8\xff\xd9", "image/jpeg")},
                data={"expected_removed_from_count": "20", "auto_return_home": "true"},
            )
        self.assertEqual(res_bypass.status_code, 200, res_bypass.text)
        self.assertFalse(res_bypass.json()["verified"])
        self.assertEqual(res_bypass.json()["confirmations"], 0)
        self.assertEqual(res_bypass.json()["task"]["status"], "ARRIVED_AT_DELIVERY")

        # 2. Single empty uploaded frame is NOT enough (1/2) -> dirty frame resets streak to 0
        empty_tray = {"detected_objects": [], "needs_review": True}
        with patch.object(cv_routes, "predict_image", return_value=empty_tray):
            res_frame1 = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload",
                files={"file": ("tray1.jpg", b"\xff\xd8\xff\xd9", "image/jpeg")},
                data={"auto_return_home": "true"},
            )
        self.assertEqual(res_frame1.status_code, 200)
        self.assertFalse(res_frame1.json()["verified"])
        self.assertEqual(res_frame1.json()["confirmations"], 1)
        self.assertEqual(res_frame1.json()["task"]["status"], "ARRIVED_AT_DELIVERY")

        ood_on_tray = {
            "detected_objects": [
                {"id": 1, "class_name": "unknown", "confidence_percent": 80.0, "needs_review": True}
            ],
            "needs_review": True,
        }
        with patch.object(cv_routes, "predict_image", return_value=ood_on_tray):
            res_ood = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload",
                files={"file": ("tray_ood.jpg", b"\xff\xd8\xff\xd9", "image/jpeg")},
                data={"auto_return_home": "true"},
            )
        self.assertFalse(res_ood.json()["verified"])
        self.assertEqual(res_ood.json()["confirmations"], 0)

        # 3. Pi camera mode: frame 1 empty + frame 2 still has cylinder -> MUST NOT unlock!
        with (
            patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", side_effect=[empty_tray, still_on_tray]),
        ):
            res_flaky = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload",
                data={"auto_return_home": "true"},
            )
        self.assertEqual(res_flaky.status_code, 200)
        self.assertFalse(res_flaky.json()["verified"])
        self.assertEqual(res_flaky.json()["task"]["status"], "ARRIVED_AT_DELIVERY")

        # 4. Pi camera mode: 2 consecutive clean frames -> UNLOCKS, stock +1, returns HOME!
        with (
            patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", side_effect=[empty_tray, empty_tray]),
        ):
            res_ok = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload",
                data={"auto_return_home": "true"},
            )
        self.assertEqual(res_ok.status_code, 200, res_ok.text)
        ok_body = res_ok.json()
        self.assertTrue(ok_body["verified"])
        self.assertEqual(ok_body["confirmations"], 2)
        self.assertTrue(ok_body["returned_home"])
        self.assertEqual(ok_body["task"]["status"], "COMPLETED")

        racks_after = {r["code"]: r for r in self.client.get("/api/inventory").json()["racks"]}
        self.assertEqual(racks_after["DE_DO_1"]["stock_qty"], 1)

        home_nav = navigation_state.get_status()
        self.assertEqual(home_nav["state"], "SENDING")
        self.assertEqual(home_nav["goal"]["location"]["code"], "HOME")
        self.assertAlmostEqual(home_nav["goal"]["x"], 0.0, places=2)
        self.assertAlmostEqual(home_nav["goal"]["y"], 0.0, places=2)

    def test_concurrent_two_sessions_cannot_complete_and_increment_stock_twice(self):
        task_id = self._dispatch_and_arrive_at_rack("cylinder")

        # Simulate two separate request DB sessions loading the same ARRIVED_AT_DELIVERY row
        # before either commits.
        session_a = self.SessionLocal()
        session_b = self.SessionLocal()
        try:
            task_a = session_a.get(Task, task_id)
            task_b = session_b.get(Task, task_id)
            self.assertEqual(task_a.status, "ARRIVED_AT_DELIVERY")
            self.assertEqual(task_b.status, "ARRIVED_AT_DELIVERY")

            # Session A commits first
            task_executor.complete_verified_unload(session_a, task_a, message="Verified by A")

            # Session B still has stale ARRIVED_AT_DELIVERY in memory; db.refresh(task) inside
            # the lock must observe COMPLETED and reject without incrementing stock again.
            with self.assertRaises(TaskExecutorError):
                task_executor.complete_verified_unload(session_b, task_b, message="Verified by B")

            dropoff = session_a.get(Location, task_a.dropoff_location_id)
            session_a.refresh(dropoff)
            self.assertEqual(dropoff.stock_qty, 1)
        finally:
            session_a.close()
            session_b.close()

    def test_manual_delivery_confirmation_fallback_still_unlocks_stuck_task(self):
        task_id = self._dispatch_and_arrive_at_rack("rectangular_box")

        # Operator confirms delivery manually via existing WMS status endpoint
        step1 = self.client.patch(
            f"/api/tasks/{task_id}/status",
            json={"status": "DELIVERY_CONFIRMED"},
        )
        self.assertEqual(step1.status_code, 200, step1.text)
        self.assertEqual(step1.json()["status"], "DELIVERY_CONFIRMED")

        step2 = self.client.patch(
            f"/api/tasks/{task_id}/status",
            json={"status": "COMPLETED"},
        )
        self.assertEqual(step2.status_code, 200, step2.text)
        self.assertEqual(step2.json()["status"], "COMPLETED")

        racks = {r["code"]: r for r in self.client.get("/api/inventory").json()["racks"]}
        self.assertEqual(racks["DE_DO_2"]["stock_qty"], 1)

    def test_multi_item_sequential_dispatch_verifies_rack1_continues_rack2_then_returns_home(self):
        self._bring_nav2_online()

        # 1. Tray has BOTH cylinder (DE_DO_1: 1.74,-0.28) and rectangular_box (DE_DO_2: 1.06,0.66)
        #    From HOME (0,0), DE_DO_2 (~1.25m) is closer than DE_DO_1 (~1.76m), so route = DE_DO_2 -> DE_DO_1.
        two_items = {
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 98.0, "needs_review": False},
                {"id": 2, "class_name": "rectangular_box", "confidence_percent": 98.0, "needs_review": False},
            ],
            "needs_review": False,
        }
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", return_value=two_items),
        ):
            cap = self.client.post(
                "/api/cv/amr-camera/capture-predict",
                json={
                    "auto_dispatch": True,
                    "auto_navigate": True,
                    "require_unload_verification": True,
                },
            )
        self.assertEqual(cap.status_code, 200, cap.text)
        body = cap.json()
        self.assertIsNone(body["block_reason"])
        self.assertEqual(body["resolved_classes"], ["rectangular_box", "cylinder"])
        self.assertIsNotNone(body["dispatch"])
        self.assertTrue(body["dispatch"]["dispatched"])
        self.assertEqual(body["dispatch"]["queued_count"], 1)
        self.assertEqual(len(body["dispatch"]["tasks"]), 2)
        task1_id = body["dispatch"]["tasks"][0]["id"]
        task2_id = body["dispatch"]["tasks"][1]["id"]
        self.assertEqual(body["dispatch"]["tasks"][0]["status"], "TRANSPORTING")
        self.assertEqual(body["dispatch"]["tasks"][1]["status"], "WAITING")

        # 2. Robot arrives at Rack 1 (DE_DO_2) -> ARRIVED_AT_DELIVERY
        cmd1 = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd1)
        self.assertEqual(cmd1["location"]["code"], "DE_DO_2")
        self.client.post(
            f"/api/ros/navigation/command/{cmd1['id']}/status",
            json={"command_id": cmd1["id"], "state": "SUCCEEDED"},
        )
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "ARRIVED_AT_DELIVERY")

        # 3. Operator removes rectangular_box at DE_DO_2 (cylinder STILL on tray!) -> 2 clean frames verify Task 1
        #    Must NOT return HOME yet; must auto-dispatch Task 2 -> DE_DO_1!
        only_cylinder_left = {
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 98.0, "needs_review": False},
            ],
            "needs_review": False,
        }
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", side_effect=[only_cylinder_left, only_cylinder_left]),
        ):
            ver1 = self.client.post(
                f"/api/cv/tasks/{task1_id}/verify-unload",
                data={"auto_return_home": "true"},
            )
        self.assertEqual(ver1.status_code, 200, ver1.text)
        v1 = ver1.json()
        self.assertTrue(v1["verified"])
        self.assertFalse(v1["returned_home"])
        self.assertTrue(v1["dispatched_next"])
        self.assertEqual(v1["next_task"]["id"], task2_id)
        self.assertEqual(v1["next_task"]["status"], "TRANSPORTING")
        self.assertEqual(v1["task"]["status"], "COMPLETED")

        # 4. Robot arrives at Rack 2 (DE_DO_1) -> ARRIVED_AT_DELIVERY
        cmd2 = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd2)
        self.assertEqual(cmd2["location"]["code"], "DE_DO_1")
        self.client.post(
            f"/api/ros/navigation/command/{cmd2['id']}/status",
            json={"command_id": cmd2["id"], "state": "SUCCEEDED"},
        )
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "ARRIVED_AT_DELIVERY")

        # 5. Operator removes cylinder at DE_DO_1 (tray now empty) -> verifies Task 2 AND returns HOME!
        empty_tray = {"detected_objects": [], "needs_review": True}
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", side_effect=[empty_tray, empty_tray]),
        ):
            ver2 = self.client.post(
                f"/api/cv/tasks/{task2_id}/verify-unload",
                data={"auto_return_home": "true"},
            )
        self.assertEqual(ver2.status_code, 200, ver2.text)
        v2 = ver2.json()
        self.assertTrue(v2["verified"])
        self.assertFalse(v2["dispatched_next"])
        self.assertTrue(v2["returned_home"])
        self.assertEqual(v2["task"]["status"], "COMPLETED")

        # Both racks incremented by 1 and robot heading back to HOME
        racks = {r["code"]: r for r in self.client.get("/api/inventory").json()["racks"]}
        self.assertEqual(racks["DE_DO_2"]["stock_qty"], 1)
        self.assertEqual(racks["DE_DO_1"]["stock_qty"], 1)
        home_nav = navigation_state.get_status()
        self.assertEqual(home_nav["goal"]["location"]["code"], "HOME")

    def test_multi_item_with_foreign_object_still_blocks_dispatch(self):
        self._bring_nav2_online()
        mixed_ood = {
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 98.0, "needs_review": False},
                {"id": 2, "class_name": "unknown", "confidence_percent": 90.0, "needs_review": True},
            ],
            "needs_review": True,
        }
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", return_value=mixed_ood),
        ):
            cap = self.client.post(
                "/api/cv/amr-camera/capture-predict",
                json={"auto_dispatch": True, "auto_navigate": True, "require_unload_verification": True},
            )
        self.assertEqual(cap.status_code, 200, cap.text)
        body = cap.json()
        self.assertIsNotNone(body["block_reason"])
        self.assertEqual(body["resolved_classes"], [])
        self.assertIsNone(body["dispatch"])

    def _arrive(self):
        cmd = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd)
        self.client.post(
            f"/api/ros/navigation/command/{cmd['id']}/status",
            json={"command_id": cmd["id"], "state": "SUCCEEDED"},
        )
        return cmd

    def _verify(self, task_id, scene):
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", side_effect=[scene, scene]),
        ):
            resp = self.client.post(
                f"/api/cv/tasks/{task_id}/verify-unload", data={"auto_return_home": "true"},
            )
        self.assertEqual(resp.status_code, 200, resp.text)
        return resp.json()

    def test_multi_stop_batch_forces_unload_verification_so_next_stop_starts(self):
        # Without verification stop 1 would complete on arrival and nothing would start stop 2.
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={
                "predicted_classes": ["cylinder", "rectangular_box"],
                "auto_navigate": True,
                "require_unload_verification": False,
            },
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        body = disp.json()
        self.assertTrue(body["require_unload_verification"])
        self.assertEqual(body["queued_count"], 1)
        task1_id, task2_id = (t["id"] for t in body["tasks"])

        self._arrive()
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "ARRIVED_AT_DELIVERY")

        remaining = {"detected_objects": [
            {"id": 1, "class_name": body["predicted_classes"][1], "confidence_percent": 98.0,
             "needs_review": False},
        ], "needs_review": False}
        v1 = self._verify(task1_id, remaining)
        self.assertTrue(v1["verified"])
        self.assertTrue(v1["dispatched_next"])
        self.assertEqual(v1["next_task"]["id"], task2_id)

    def test_batch_queue_is_not_resumed_by_an_unrelated_task(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task1_id, task2_id = (t["id"] for t in disp.json()["tasks"])

        # Stop 1 fails: the batch is abandoned, stop 2 stays WAITING for the operator.
        with self.SessionLocal() as db:
            db.get(Task, task1_id).status = "FAILED"
            db.commit()
        navigation_state.__init__()

        other_id = self._dispatch_and_arrive_at_rack("triangular_prism")
        v = self._verify(other_id, {"detected_objects": [], "needs_review": True})
        self.assertTrue(v["verified"])
        self.assertFalse(v["dispatched_next"])
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "WAITING")

    def test_more_items_than_max_items_per_trip_block_dispatch(self):
        self._bring_nav2_online()
        three = {"detected_objects": [
            {"id": i, "class_name": c, "confidence_percent": 98.0, "needs_review": False}
            for i, c in enumerate(["cylinder", "rectangular_box", "triangular_prism"], start=1)
        ], "needs_review": False}
        with (
            patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"\xff\xd8\xff\xd9"),
            patch.object(cv_routes, "predict_image", return_value=three),
        ):
            cap = self.client.post(
                "/api/cv/amr-camera/capture-predict",
                json={"auto_dispatch": True, "auto_navigate": True, "require_unload_verification": True},
            )
        self.assertEqual(cap.status_code, 200, cap.text)
        self.assertIn("vượt giới hạn 2", cap.json()["block_reason"])
        self.assertIsNone(cap.json()["dispatch"])

        batch = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box", "triangular_prism"]},
        )
        self.assertEqual(batch.status_code, 400, batch.text)
        self.assertEqual(self.client.get("/api/tasks").json(), [])


if __name__ == "__main__":
    unittest.main()
