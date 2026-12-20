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
        from app.services import task_proof_storage
        self._prev_proofs_dir = task_proof_storage.TASK_PROOFS_DIR
        task_proof_storage.TASK_PROOFS_DIR = Path(self._tmpdir.name) / "task_proofs"
        self.client = TestClient(app)
        navigation_state.__init__()
        ros_state.__init__()
        cv_routes.reset_unload_streaks()

    def tearDown(self):
        from app.services import task_proof_storage
        task_proof_storage.TASK_PROOFS_DIR = self._prev_proofs_dir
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

    def test_amr_camera_stream_proxy_is_ssrf_safe_and_validates_mjpeg(self):
        captured_urls = []

        class _FakeStreamResp:
            def __init__(self, status_code, content_type, chunks=()):
                self.status_code = status_code
                self.is_redirect = 300 <= status_code < 400
                self.headers = {"content-type": content_type}
                self._chunks = list(chunks)
                self.closed = False

            async def aiter_bytes(self, chunk_size=16384):
                for c in self._chunks:
                    yield c

            async def aclose(self):
                self.closed = True

        class _FakeAsyncClient:
            def __init__(self, resp):
                self._resp = resp
                self.closed = False

            def build_request(self, method, url):
                captured_urls.append(url)
                return (method, url)

            async def send(self, req, stream=True):
                return self._resp

            async def aclose(self):
                self.closed = True

        # Valid MJPEG stream ignores client query params and streams bytes
        ok_resp = _FakeStreamResp(
            200,
            "multipart/x-mixed-replace; boundary=frame",
            [b"--frame\r\nContent-Type: image/jpeg\r\n\r\n\xff\xd8\xff\xd9\r\n"],
        )
        ok_client = _FakeAsyncClient(ok_resp)
        with patch.object(cv_routes.httpx, "AsyncClient", return_value=ok_client):
            resp = self.client.get(
                "/api/cv/amr-camera/stream?camera_url=http://169.254.169.254/latest/meta-data"
            )
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(resp.headers["content-type"].startswith("multipart/x-mixed-replace"))
        self.assertIn(b"\xff\xd8\xff\xd9", resp.content)
        self.assertEqual(captured_urls, [f"{cv_routes.DEFAULT_AMR_CAMERA_URL}/stream"])
        self.assertTrue(ok_resp.closed and ok_client.closed)

        # Redirect must be rejected with 502
        redir_resp = _FakeStreamResp(302, "text/plain")
        redir_client = _FakeAsyncClient(redir_resp)
        with patch.object(cv_routes.httpx, "AsyncClient", return_value=redir_client):
            resp_r = self.client.get("/api/cv/amr-camera/stream")
        self.assertEqual(resp_r.status_code, 502)
        self.assertTrue(redir_resp.closed and redir_client.closed)

        # Non-MJPEG Content-Type must be rejected with 502
        html_resp = _FakeStreamResp(200, "text/html")
        html_client = _FakeAsyncClient(html_resp)
        with patch.object(cv_routes.httpx, "AsyncClient", return_value=html_client):
            resp_h = self.client.get("/api/cv/amr-camera/stream")
        self.assertEqual(resp_h.status_code, 502)
        self.assertTrue(html_resp.closed and html_client.closed)

    def test_resolve_dispatch_blocks_any_needs_review_object_even_with_high_conf_sibling(self):
        rec = {
            "needs_review": True,
            "detected_objects": [
                {"class_name": "cylinder", "confidence_percent": 94.0, "needs_review": False},
                {"class_name": "cylinder", "confidence_percent": 41.0, "needs_review": True},
            ],
        }
        classes, confs, reason = cv_routes._resolve_dispatch_plan(rec)
        self.assertEqual(classes, [])
        self.assertEqual(confs, {})
        self.assertIn("41.0%", reason)

        rec2 = {
            "needs_review": False,
            "detected_objects": [
                {"class_name": "cylinder", "confidence_percent": 92.0, "needs_review": False},
                {"class_name": "cylinder", "confidence_percent": 52.0, "needs_review": True},
            ],
        }
        classes2, confs2, reason2 = cv_routes._resolve_dispatch_plan(rec2)
        self.assertEqual(classes2, [])
        self.assertEqual(confs2, {})
        self.assertIn("52.0%", reason2)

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
        self.assertAlmostEqual(home_nav["goal"]["x"], 0.06, places=2)
        self.assertAlmostEqual(home_nav["goal"]["y"], -0.04, places=2)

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

    def test_wrong_item_removed_at_rack1_locks_and_warns_even_if_tray_emptied(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        body = disp.json()
        # Route from HOME (0,0): DE_DO_2 (rectangular_box) -> DE_DO_1 (cylinder)
        self.assertEqual(body["predicted_classes"], ["rectangular_box", "cylinder"])
        task1_id, task2_id = (t["id"] for t in body["tasks"])
        self._arrive()

        # Case A: Operator took cylinder (wrong item for DE_DO_2) and left rectangular_box on tray
        only_box_left = {
            "detected_objects": [
                {"id": 1, "class_name": "rectangular_box", "confidence_percent": 96.0, "needs_review": False}
            ],
            "needs_review": False,
        }
        v_wrong_still = self._verify(task1_id, only_box_left)
        self.assertFalse(v_wrong_still["verified"])
        self.assertEqual(v_wrong_still["issue_code"], "WRONG_AND_STILL_PRESENT")
        self.assertEqual(v_wrong_still["missing_classes"], ["cylinder"])

        # Case B: Operator took BOTH items off at DE_DO_2 (empty tray) -> MUST stay locked!
        empty_tray = {"detected_objects": [], "needs_review": False}
        v_empty = self._verify(task1_id, empty_tray)
        self.assertFalse(v_empty["verified"])
        self.assertEqual(v_empty["issue_code"], "WRONG_ITEM_REMOVED")
        self.assertEqual(v_empty["missing_classes"], ["cylinder"])
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "ARRIVED_AT_DELIVERY")
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "WAITING")

        # Case C: Operator puts cylinder back on tray (only cylinder remains) -> unlocks & proceeds to DE_DO_1!
        only_cyl_left = {
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 96.0, "needs_review": False}
            ],
            "needs_review": False,
        }
        v_ok = self._verify(task1_id, only_cyl_left)
        self.assertTrue(v_ok["verified"])
        self.assertTrue(v_ok["dispatched_next"])
        self.assertEqual(v_ok["next_task"]["id"], task2_id)

    def test_unexpected_swapped_item_on_tray_at_final_rack_blocks_unload(self):
        task_id = self._dispatch_and_arrive_at_rack("cylinder")
        swapped_box = {
            "detected_objects": [
                {"id": 1, "class_name": "rectangular_box", "confidence_percent": 95.0, "needs_review": False}
            ],
            "needs_review": False,
        }
        v = self._verify(task_id, swapped_box)
        self.assertFalse(v["verified"])
        self.assertEqual(v["issue_code"], "UNEXPECTED_ITEM_ON_TRAY")
        self.assertEqual(v["unexpected_classes"], ["rectangular_box"])
        self.assertEqual(self.client.get(f"/api/tasks/{task_id}").json()["status"], "ARRIVED_AT_DELIVERY")

    def test_foreign_object_not_blocked_after_departure_when_confident_and_low_conf_still_blocks(self):
        task_id = self._dispatch_and_arrive_at_rack("cylinder")
        low_conf_hand = {
            "detected_objects": [
                {"id": 1, "class_name": "unknown", "confidence_percent": 45.0, "needs_review": True}
            ],
            "needs_review": True,
        }
        v_blur = self._verify(task_id, low_conf_hand)
        self.assertFalse(v_blur["verified"])
        self.assertEqual(v_blur["issue_code"], "LOW_CONFIDENCE")
        self.assertNotIn("vật thể lạ", v_blur["message"].lower())

        non_cargo_shadow = {
            "detected_objects": [
                {"id": 1, "class_name": "unknown", "confidence_percent": 90.0, "needs_review": False}
            ],
            "needs_review": False,
        }
        v_ok = self._verify(task_id, non_cargo_shadow)
        self.assertTrue(v_ok["verified"])
        self.assertTrue(v_ok["returned_home"])

    def test_batch_recovers_after_ram_reset_and_override_skips_missing_stop(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task1_id, task2_id = (t["id"] for t in disp.json()["tasks"])
        self._arrive()

        # Simulate backend restart wiping RAM batch queue
        cv_routes.reset_unload_streaks()

        ctx = self.client.get(f"/api/cv/tasks/{task1_id}/unload-context")
        self.assertEqual(ctx.status_code, 200, ctx.text)
        self.assertEqual(ctx.json()["expected_remaining_classes"], ["cylinder"])

        # Operator skips missing cylinder stop and returns HOME
        ov = self.client.post(
            f"/api/cv/tasks/{task1_id}/override-unload",
            json={
                "action": "skip_missing_and_continue",
                "missing_classes": ["cylinder"],
                "auto_return_home": True,
            },
        )
        self.assertEqual(ov.status_code, 200, ov.text)
        ov_body = ov.json()
        self.assertTrue(ov_body["verified"])
        self.assertTrue(ov_body["overridden"])
        self.assertTrue(ov_body["returned_home"])
        self.assertFalse(ov_body["dispatched_next"])
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "COMPLETED")
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "CANCELLED")

    def test_external_nav_cancel_unlocks_active_transporting_task(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch",
            json={"predicted_class": "cylinder", "auto_navigate": True, "require_unload_verification": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task_id = disp.json()["task"]["id"]
        cmd = self.client.get("/api/ros/navigation/command").json()
        res = self.client.post(
            f"/api/ros/navigation/command/{cmd['id']}/status",
            json={"command_id": cmd["id"], "state": "CANCELLED", "error_message": "RIGHT_WHEEL_STALL"},
        )
        self.assertEqual(res.status_code, 200, res.text)
        task = self.client.get(f"/api/tasks/{task_id}").json()
        self.assertEqual(task["status"], "CANCELLED")

    def test_cancel_batch_cancels_head_and_queued_stops_and_override_rejects_empty_missing(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task1_id, task2_id = (t["id"] for t in disp.json()["tasks"])
        self._arrive()

        # skip_missing_and_continue with empty missing_classes must return 400
        bad_ov = self.client.post(
            f"/api/cv/tasks/{task1_id}/override-unload",
            json={"action": "skip_missing_and_continue", "missing_classes": []},
        )
        self.assertEqual(bad_ov.status_code, 400, bad_ov.text)

        # cancel-batch cancels BOTH head stop and queued sibling stop
        cancel_res = self.client.post(f"/api/cv/tasks/{task1_id}/cancel-batch")
        self.assertEqual(cancel_res.status_code, 200, cancel_res.text)
        body = cancel_res.json()
        self.assertTrue(body["cancelled"])
        self.assertEqual(len(body["cancelled_queued_tasks"]), 1)
        self.assertEqual(body["cancelled_queued_tasks"][0]["task_id"], task2_id)
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "CANCELLED")
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "CANCELLED")

    def test_create_task_accepts_arena_rack_and_defaults_pickup_to_home(self):
        sync = self.client.post("/api/inventory/sync-arena")
        self.assertEqual(sync.status_code, 200, sync.text)
        products = self.client.get("/api/products").json()
        locations = self.client.get("/api/locations").json()
        cyl_product = next(p for p in products if p["product_code"] == "PRD-CYL")
        rack1 = next(loc for loc in locations if loc["code"] == "DE_DO_1")

        created = self.client.post(
            "/api/tasks",
            json={
                "product_id": cyl_product["id"],
                "dropoff_location_id": rack1["id"],
                "robot_id": 1,
            },
        )
        self.assertEqual(created.status_code, 201, created.text)
        body = created.json()
        self.assertEqual(body["pickup_location_code"], "HOME")
        self.assertEqual(body["dropoff_location_code"], "DE_DO_1")
        self.assertEqual(body["status"], "WAITING")

    def test_pickup_order_at_home_verifies_cargo_blocks_wrong_or_ood_and_dispatches(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/tasks/dispatch-pickup",
            json={"cargo_class": "cylinder", "pickup_code": "HOME", "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        body = disp.json()
        self.assertTrue(body["dispatched"])
        self.assertEqual(body["pickup_code"], "HOME")
        self.assertEqual(body["task"]["status"], "MOVING_TO_PICKUP")
        self.assertEqual(body["task"]["pickup_location_code"], "HOME")
        self.assertEqual(body["task"]["dropoff_location_code"], "DE_DO_1")
        task_id = body["task"]["id"]

        # Arrive at HOME -> status becomes ARRIVED_AT_PICKUP
        self._arrive()
        self.assertEqual(self.client.get(f"/api/tasks/{task_id}").json()["status"], "ARRIVED_AT_PICKUP")

        def verify_pickup_with(rec):
            with (
                patch.object(cv_routes, "_fetch_camera_snapshot", return_value=b"fake-jpg"),
                patch.object(cv_routes, "rotate_jpeg_bytes", side_effect=lambda b, _: b),
                patch.object(cv_routes, "predict_image", return_value=rec),
                patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0),
                patch.object(cv_routes, "_wait_capture_settle", return_value=None),
            ):
                res = self.client.post(f"/api/cv/tasks/{task_id}/verify-pickup")
            self.assertEqual(res.status_code, 200, res.text)
            return res.json()

        # 1. Empty tray -> stays locked
        v_empty = verify_pickup_with({"detected_objects": [], "needs_review": False})
        self.assertFalse(v_empty["verified"])
        self.assertEqual(v_empty["issue_code"], "EMPTY_TRAY")

        # 2. Foreign object (OOD) -> blocked pre-departure
        v_ood = verify_pickup_with({
            "detected_objects": [
                {"id": 1, "class_name": "unknown", "confidence_percent": 90.0, "needs_review": False}
            ],
            "needs_review": False,
        })
        self.assertFalse(v_ood["verified"])
        self.assertEqual(v_ood["issue_code"], "OOD_BLOCKED")

        # 3. Wrong cargo class (box instead of cylinder) -> blocked
        v_wrong = verify_pickup_with({
            "detected_objects": [
                {"id": 1, "class_name": "rectangular_box", "confidence_percent": 95.0, "needs_review": False}
            ],
            "needs_review": False,
        })
        self.assertFalse(v_wrong["verified"])
        self.assertEqual(v_wrong["issue_code"], "WRONG_ITEM_PLACED")

        # 4. Extra cargo item alongside cylinder -> blocked
        v_extra = verify_pickup_with({
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 96.0, "needs_review": False},
                {"id": 2, "class_name": "rectangular_box", "confidence_percent": 94.0, "needs_review": False},
            ],
            "needs_review": False,
        })
        self.assertFalse(v_extra["verified"])
        self.assertEqual(v_extra["issue_code"], "EXTRA_ITEM_PLACED")
        self.assertEqual(self.client.get(f"/api/tasks/{task_id}").json()["status"], "ARRIVED_AT_PICKUP")

        # 5. Exact ordered item (cylinder only) -> 2-frame pass -> dispatches to DE_DO_1!
        v_ok = verify_pickup_with({
            "detected_objects": [
                {"id": 1, "class_name": "cylinder", "confidence_percent": 97.5, "needs_review": False}
            ],
            "needs_review": False,
        })
        self.assertTrue(v_ok["verified"])
        self.assertTrue(v_ok["dispatched_delivery"])
        self.assertEqual(v_ok["task"]["status"], "TRANSPORTING")

        # Next Nav2 command should target DE_DO_1 with stage DELIVERY
        nav_status = self.client.get("/api/ros/navigation/status").json()
        self.assertEqual(nav_status["goal"]["location"]["code"], "DE_DO_1")
        self.assertEqual(nav_status["goal"]["task"]["stage"], "DELIVERY")
        cmd = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd["command"], "NAVIGATE_TO_POSE")

    def test_override_pickup_starts_delivery_from_arrived_at_pickup(self):
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/tasks/dispatch-pickup",
            json={"cargo_class": "triangular_prism", "pickup_code": "HOME", "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task_id = disp.json()["task"]["id"]
        self._arrive()

        ov = self.client.post(
            f"/api/cv/tasks/{task_id}/override-pickup",
            json={"require_unload_verification": True, "reason": "manual check"},
        )
        self.assertEqual(ov.status_code, 200, ov.text)
        body = ov.json()
        self.assertTrue(body["verified"])
        self.assertTrue(body["overridden"])
        self.assertTrue(body["dispatched_delivery"])
        self.assertEqual(body["task"]["status"], "TRANSPORTING")

    def test_cancel_endpoint_cancels_unassigned_waiting_and_batch_siblings(self):
        sync = self.client.post("/api/inventory/sync-arena")
        self.assertEqual(sync.status_code, 200, sync.text)
        products = self.client.get("/api/products").json()
        locations = self.client.get("/api/locations").json()
        cyl_product = next(p for p in products if p["product_code"] == "PRD-CYL")
        rack1 = next(loc for loc in locations if loc["code"] == "DE_DO_1")

        # 1. Unassigned WAITING task can be cancelled via PATCH /api/tasks/{id}/cancel
        unassigned = self.client.post(
            "/api/tasks",
            json={"product_id": cyl_product["id"], "dropoff_location_id": rack1["id"], "robot_id": None},
        )
        self.assertEqual(unassigned.status_code, 201, unassigned.text)
        uid = unassigned.json()["id"]
        c_res = self.client.patch(f"/api/tasks/{uid}/cancel")
        self.assertEqual(c_res.status_code, 200, c_res.text)
        self.assertEqual(c_res.json()["status"], "CANCELLED")

        # 2. Cancelling head of multi-rack batch via PATCH /api/tasks/{id}/cancel also cancels sibling
        self._bring_nav2_online()
        disp = self.client.post(
            "/api/cv/dispatch-batch",
            json={"predicted_classes": ["cylinder", "rectangular_box"], "auto_navigate": True},
        )
        self.assertEqual(disp.status_code, 201, disp.text)
        task1_id, task2_id = (t["id"] for t in disp.json()["tasks"])
        c_batch = self.client.patch(f"/api/tasks/{task1_id}/cancel")
        self.assertEqual(c_batch.status_code, 200, c_batch.text)
        self.assertEqual(self.client.get(f"/api/tasks/{task1_id}").json()["status"], "CANCELLED")
        self.assertEqual(self.client.get(f"/api/tasks/{task2_id}").json()["status"], "CANCELLED")

    def test_unload_verification_broadcasts_full_inventory_snapshot(self):
        captured = []
        orig_qb = cv_routes.queue_broadcast

        def spy_qb(bg, event_type, payload):
            if event_type == "INVENTORY_UPDATED":
                captured.append(payload)
            return orig_qb(bg, event_type, payload)

        task_id = self._dispatch_and_arrive_at_rack("cylinder")
        with patch.object(cv_routes, "queue_broadcast", side_effect=spy_qb):
            v = self._verify(task_id, {"detected_objects": [], "needs_review": False})
        self.assertTrue(v["verified"])
        self.assertEqual(len(captured), 1)
        self.assertIsInstance(captured[0].get("racks"), list)
        self.assertIn("total_stock", captured[0])
        self.assertEqual(captured[0]["total_stock"], 1)

    def test_pickup_and_delivery_proof_images_auto_saved_and_served(self):
        import tempfile
        from pathlib import Path
        from app.services import task_proof_storage

        pickup_jpeg = b"\xff\xd8\xff\xe0PICKUP_PROOF\xff\xd9"
        delivery_jpeg = b"\xff\xd8\xff\xe0DELIVERY_PROOF\xff\xd9"
        self._bring_nav2_online()

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp_path = Path(tmpdir)
            with patch.object(task_proof_storage, "TASK_PROOFS_DIR", tmp_path):
                # Path traversal must always be rejected
                self.assertIsNone(task_proof_storage.resolve_proof_image_file("../etc/passwd"))
                self.assertIsNone(task_proof_storage.resolve_proof_image_file("sub/proof.jpg"))

                # 1. Capture + auto_dispatch saves PICKUP proof image
                with patch.object(cv_routes, "_fetch_camera_snapshot", return_value=pickup_jpeg), \
                     patch.object(cv_routes, "_wait_capture_settle", return_value=None), \
                     patch.object(
                         cv_routes,
                         "predict_image",
                         return_value={
                             "detected_objects": [
                                 {"class_name": "rectangular_box", "confidence_percent": 94.0, "needs_review": False}
                             ],
                             "needs_review": False,
                         },
                     ):
                    cap = self.client.post(
                        "/api/cv/amr-camera/capture-predict",
                        json={"auto_dispatch": True, "auto_navigate": True, "require_unload_verification": True},
                    )
                self.assertEqual(cap.status_code, 200, cap.text)
                task_id = cap.json()["dispatch"]["task"]["id"]

                proofs_after_pickup = self.client.get(f"/api/tasks/{task_id}/proofs").json()
                pickup_proofs = [p for p in proofs_after_pickup if p["proof_type"] == "PICKUP"]
                self.assertEqual(len(pickup_proofs), 1)
                self.assertTrue(pickup_proofs[0]["image_url"])
                img_p = self.client.get(pickup_proofs[0]["image_url"])
                self.assertEqual(img_p.status_code, 200)
                self.assertEqual(img_p.headers["content-type"], "image/jpeg")
                self.assertEqual(img_p.content, pickup_jpeg)

                # 2. Arrive at rack & verify unload -> saves DELIVERY proof image
                cmd = self.client.get("/api/ros/navigation/command").json()
                self.assertIsNotNone(cmd)
                self.client.post(
                    f"/api/ros/navigation/command/{cmd['id']}/status",
                    json={"command_id": cmd["id"], "state": "SUCCEEDED"},
                )
                with patch.object(cv_routes, "_fetch_camera_snapshot", return_value=delivery_jpeg), \
                     patch.object(cv_routes, "_wait_capture_settle", return_value=None), \
                     patch.object(cv_routes, "UNLOAD_CONFIRM_DELAY_SEC", 0.0), \
                     patch.object(
                         cv_routes,
                         "predict_image",
                         return_value={"detected_objects": [], "needs_review": False},
                     ):
                    ver = self.client.post(f"/api/cv/tasks/{task_id}/verify-unload")
                self.assertEqual(ver.status_code, 200, ver.text)
                self.assertTrue(ver.json()["verified"])

                proofs_after_delivery = self.client.get(f"/api/tasks/{task_id}/proofs").json()
                delivery_proofs = [p for p in proofs_after_delivery if p["proof_type"] == "DELIVERY"]
                self.assertEqual(len(delivery_proofs), 1)
                self.assertTrue(delivery_proofs[0]["image_url"])
                img_d = self.client.get(delivery_proofs[0]["image_url"])
                self.assertEqual(img_d.status_code, 200)
                self.assertEqual(img_d.headers["content-type"], "image/jpeg")
                self.assertEqual(img_d.content, delivery_jpeg)


if __name__ == "__main__":
    unittest.main()
