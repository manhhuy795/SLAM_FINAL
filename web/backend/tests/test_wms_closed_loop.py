import os
import tempfile
import unittest
from pathlib import Path

from fastapi.testclient import TestClient
from sqlalchemy import create_engine
from sqlalchemy.orm import sessionmaker

from app.db.base import Base
from app.db.deps import get_db
from app.main import app
from app.models.robot import Robot
from app.services.navigation import navigation_state
from app.services.ros_state import ros_state


class TestWmsClosedLoop(unittest.TestCase):
    def setUp(self):
        self._tmpdir = tempfile.TemporaryDirectory()
        db_path = Path(self._tmpdir.name) / "test_wms.db"
        self.engine = create_engine(
            f"sqlite:///{db_path}", connect_args={"check_same_thread": False}
        )
        Base.metadata.create_all(bind=self.engine)
        self.SessionLocal = sessionmaker(
            autocommit=False, autoflush=False, bind=self.engine
        )

        # Seed active AMR-01 robot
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

    def tearDown(self):
        if self._prev_override is not None:
            app.dependency_overrides[get_db] = self._prev_override
        else:
            app.dependency_overrides.pop(get_db, None)
        navigation_state.__init__()
        ros_state.__init__()
        self.engine.dispose()
        self._tmpdir.cleanup()

    def test_sync_arena_and_inventory_adjust(self):
        resp = self.client.post("/api/inventory/sync-arena")
        self.assertEqual(resp.status_code, 200, resp.text)
        body = resp.json()
        self.assertEqual(body["created_locations"], 5)
        self.assertEqual(body["created_products"], 3)
        self.assertEqual(body["inventory"]["rack_count"], 3)
        self.assertEqual(body["inventory"]["total_stock"], 0)
        self.assertEqual(body["inventory"]["total_capacity"], 30)

        racks = {r["code"]: r for r in body["inventory"]["racks"]}
        self.assertIn("DE_DO_1", racks)
        self.assertAlmostEqual(racks["DE_DO_1"]["x"], 1.74, places=2)
        self.assertAlmostEqual(racks["DE_DO_1"]["y"], -0.28, places=2)
        self.assertEqual(racks["DE_DO_1"]["mapped_class"], "cylinder")

        # Adjust stock via delta
        rack_id = racks["DE_DO_1"]["id"]
        adj = self.client.patch(f"/api/inventory/{rack_id}", json={"delta": 2})
        self.assertEqual(adj.status_code, 200, adj.text)
        self.assertEqual(adj.json()["rack"]["stock_qty"], 2)
        self.assertEqual(adj.json()["inventory"]["total_stock"], 2)

        adj2 = self.client.patch(f"/api/inventory/{rack_id}", json={"delta": -1})
        self.assertEqual(adj2.status_code, 200)
        self.assertEqual(adj2.json()["rack"]["stock_qty"], 1)

    def test_cv_dispatch_offline_queues_waiting_task(self):
        resp = self.client.post(
            "/api/cv/dispatch",
            json={
                "predicted_class": "rectangular_box",
                "confidence_percent": 96.4,
                "auto_navigate": True,
            },
        )
        self.assertEqual(resp.status_code, 201, resp.text)
        data = resp.json()
        self.assertFalse(data["dispatched"])
        self.assertEqual(data["nav_mode"], "QUEUED_OFFLINE")
        self.assertEqual(data["target_rack"]["code"], "DE_DO_2")
        self.assertEqual(data["task"]["status"], "WAITING")
        self.assertEqual(data["task"]["dropoff_location_code"], "DE_DO_2")

    def test_cv_dispatch_live_nav2_auto_completes_and_increments_stock(self):
        # Bring ROS bridge + Nav2 + AMR-01 pose online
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

        resp = self.client.post(
            "/api/cv/dispatch",
            json={
                "predicted_class": "cylinder",
                "confidence_percent": 98.7,
                "auto_navigate": True,
            },
        )
        self.assertEqual(resp.status_code, 201, resp.text)
        data = resp.json()
        self.assertTrue(data["dispatched"])
        self.assertEqual(data["nav_mode"], "NAV2_LIVE")
        self.assertEqual(data["task"]["status"], "TRANSPORTING")
        self.assertEqual(data["target_rack"]["code"], "DE_DO_1")

        # Claim pending Nav2 command as web_bridge_node does
        cmd = self.client.get("/api/ros/navigation/command").json()
        self.assertIsNotNone(cmd)
        self.assertEqual(cmd["command"], "NAVIGATE_TO_POSE")
        cmd_id = cmd["id"]

        # Report Nav2 SUCCEEDED -> task should auto-complete and DE_DO_1 stock += 1
        nav_done = self.client.post(
            f"/api/ros/navigation/command/{cmd_id}/status",
            json={"command_id": cmd_id, "state": "SUCCEEDED"},
        )
        self.assertEqual(nav_done.status_code, 200, nav_done.text)

        task_id = data["task"]["id"]
        task_after = self.client.get(f"/api/tasks/{task_id}").json()
        self.assertEqual(task_after["status"], "COMPLETED")
        self.assertEqual(task_after["progress"], 100)

        inv_after = self.client.get("/api/inventory").json()
        racks = {r["code"]: r for r in inv_after["racks"]}
        self.assertEqual(racks["DE_DO_1"]["stock_qty"], 1)
        self.assertEqual(inv_after["total_stock"], 1)


if __name__ == "__main__":
    unittest.main()
