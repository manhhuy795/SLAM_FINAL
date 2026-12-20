import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient
from pydantic import ValidationError

from app.main import app
from app.schemas.ros import NavBenchmarkRequest, RosStatusPayload
from app.services.nav_benchmark import _benchmark_map_name
from app.services.navigation import NavigationState
from app.services.real_map_stations import (
    DEFAULT_STATIONS,
    MapStationStore,
    StationError,
)
from app.services.ros_state import RosState

HEARTBEAT = dict(bridge_online=True, nav2_online=True, slam_online=True, map_status="RECEIVED",
                 lidar_online=True, localization_available=True, tf_available=True)


class MapStationStoreTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name) / "map_stations.json"
        self.store = MapStationStore(self.path)

    def test_warehouse_arena_seed_is_unchanged_and_read_only(self):
        stations = self.store.list("warehouse_arena")
        self.assertEqual([s["name"] for s in stations],
                         ["HOME", "CENTER", "DE_DO_1", "DE_DO_2", "DE_DO_3"])
        by_name = {s["name"]: s for s in stations}
        self.assertEqual((by_name["DE_DO_1"]["x"], by_name["DE_DO_1"]["y"]), (1.78, -0.12))
        self.assertEqual((by_name["DE_DO_2"]["x"], by_name["DE_DO_2"]["y"]), (0.99, 0.69))
        self.assertEqual((by_name["DE_DO_3"]["x"], by_name["DE_DO_3"]["y"]), (0.87, -0.87))
        self.assertEqual((by_name["CENTER"]["x"], by_name["CENTER"]["y"]), (0.91, -0.09))
        self.assertEqual(by_name["DE_DO_1"]["cargo_class"], "cylinder")
        self.assertEqual(by_name["DE_DO_2"]["cargo_class"], "rectangular_box")
        self.assertEqual(by_name["DE_DO_3"]["cargo_class"], "triangular_prism")
        self.assertTrue(all(s["builtin"] for s in stations))
        self.assertFalse(self.path.exists())  # seed lives in code, not in the file
        for call in (lambda: self.store.delete("warehouse_arena", "HOME"),
                     lambda: self.store.update("warehouse_arena", "DE_DO_1",
                                               dict(name="DE_DO_1", x=0, y=0, yaw=0))):
            with self.assertRaises(StationError) as ctx:
                call()
            self.assertEqual(ctx.exception.status, 409)
        self.assertEqual(self.store.list("corridor_rooms"), [])

    def test_crud_per_map_with_uniqueness(self):
        phong1 = self.store.create("corridor_rooms", dict(name="phong_1", label="Phòng 1", x=2.5,
                                                          y=1.0, yaw=7.0, role="SHELF",
                                                          cargo_class="cylinder"))
        self.assertEqual(phong1["name"], "PHONG_1")
        self.assertAlmostEqual(phong1["yaw"], 0.7168, places=3)  # wrapped into [-pi, pi]
        self.assertFalse(phong1["builtin"])
        with self.assertRaises(StationError) as dup:
            self.store.create("corridor_rooms", dict(name="PHONG_1", x=0, y=0, yaw=0))
        self.assertEqual(dup.exception.status, 409)
        with self.assertRaises(StationError):
            self.store.create("corridor_rooms", dict(name="PHONG_2", x=0, y=0, yaw=0,
                                                     cargo_class="cylinder"))
        phong2 = self.store.create("corridor_rooms", dict(name="PHONG_2", x=3, y=-1, yaw=0,
                                                          role="SHELF",
                                                          cargo_class="rectangular_box"))
        updated = self.store.update("corridor_rooms", phong2["id"],
                                    dict(name="PHONG_2", x=3.2, y=-1, yaw=1.57, role="SHELF",
                                         cargo_class="rectangular_box"))
        self.assertEqual(updated["x"], 3.2)
        self.assertEqual(len(self.store.list("corridor_rooms")), 2)
        self.assertEqual(self.store.list("warehouse_arena")[0]["name"], "HOME")
        counts = self.store.counts()
        self.assertEqual(counts["corridor_rooms"], 2)
        self.assertEqual(counts["warehouse_arena"], 5)
        self.store.delete("corridor_rooms", phong1["id"])
        self.assertEqual([s["name"] for s in self.store.list("corridor_rooms")], ["PHONG_2"])
        with self.assertRaises(StationError) as missing:
            self.store.delete("corridor_rooms", phong1["id"])
        self.assertEqual(missing.exception.status, 404)
        saved = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertEqual(list(saved["maps"]), ["corridor_rooms"])

    def test_validation_and_traversal(self):
        bad = [dict(name="../x", x=0, y=0, yaw=0), dict(name="A", x=float("nan"), y=0, yaw=0),
               dict(name="A", x=0, y=float("inf"), yaw=0), dict(name="A", x=1e9, y=0, yaw=0),
               dict(name="A", x=0, y=0, yaw=0, role="ROOT"),
               dict(name="A", x=0, y=0, yaw=0, cargo_class="sphere"), dict(name="A", y=0, yaw=0)]
        for data in bad:
            with self.subTest(data=data), self.assertRaises(StationError):
                self.store.create("corridor_rooms", data)
        for name in ("../etc", "a/b", "", "x" * 65, "a.b"):
            with self.subTest(map_name=name), self.assertRaises(StationError):
                self.store.list(name)
        with self.assertRaises(StationError):
            self.store.delete("corridor_rooms", "../../x")


class RealMapRoutesTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.store = MapStationStore(Path(self.folder.name) / "stations.json")
        self.ros = RosState()
        self.nav = NavigationState()
        for target, value in (("app.api.routes.real_maps.map_station_store", self.store),
                              ("app.api.routes.real_maps.ros_state", self.ros),
                              ("app.api.routes.real_maps.navigation_state", self.nav)):
            patcher = patch(target, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.client = TestClient(app)

    def heartbeat(self, mode="localization", **extra):
        payload = RosStatusPayload(**HEARTBEAT, active_map_name="warehouse_arena", slam_mode=mode,
                                   available_maps=[{"name": "warehouse_arena", "updated_at": 1.0,
                                                    "size_bytes": 10, "has_grid": True},
                                                   {"name": "corridor_rooms", "has_grid": False}],
                                   **extra)
        self.ros.set_status(payload.model_dump())

    def test_status_lists_maps_with_station_counts(self):
        body = self.client.get("/api/ros/real-maps").json()
        self.assertFalse(body["bridge_online"])
        self.assertFalse(body["supported"])
        self.assertEqual(body["station_counts"]["warehouse_arena"], 5)
        self.heartbeat()
        body = self.client.get("/api/ros/real-maps").json()
        self.assertTrue(body["supported"])
        self.assertEqual(body["active_map_name"], "warehouse_arena")
        self.assertEqual(body["slam_mode"], "localization")
        counts = {m["name"]: m["station_count"] for m in body["available_maps"]}
        self.assertEqual(counts, {"warehouse_arena": 5, "corridor_rooms": 0})

    def test_commands_require_online_bridge_and_matching_mode(self):
        self.assertEqual(self.client.post("/api/ros/real-maps/save",
                                          json={"map_name": "corridor_rooms"}).status_code, 409)
        self.heartbeat("localization")
        response = self.client.post("/api/ros/real-maps/save", json={"map_name": "corridor_rooms"})
        self.assertEqual(response.status_code, 409)
        self.assertIn("mapping", response.json()["detail"])
        self.heartbeat("mapping")
        self.assertEqual(self.client.post("/api/ros/real-maps/load",
                                          json={"map_name": "corridor_rooms"}).status_code, 409)
        self.assertEqual(self.client.post("/api/ros/real-maps/initial-pose",
                                          json={"x": 0, "y": 0, "yaw": 0}).status_code, 409)

    def test_invalid_payloads_rejected(self):
        self.heartbeat("localization")
        for body in ({"map_name": "../etc"}, {"map_name": "a b"}, {"map_name": ""},
                     {"map_name": "x" * 65}):
            with self.subTest(body=body):
                self.assertEqual(self.client.post("/api/ros/real-maps/load", json=body).status_code, 422)
        self.assertEqual(self.client.post("/api/ros/real-maps/load",
                                          json={"map_name": "missing_map"}).status_code, 404)
        for pose in ({"x": "nan", "y": 0, "yaw": 0}, {"x": 0, "y": 1e6, "yaw": 0}, {"x": 0, "y": 0}):
            with self.subTest(pose=pose):
                self.assertEqual(self.client.post("/api/ros/real-maps/initial-pose",
                                                  json=pose).status_code, 422)

    def test_load_command_round_trip_through_bridge(self):
        self.heartbeat("localization")
        queued = self.client.post("/api/ros/real-maps/load", json={
            "map_name": "corridor_rooms", "initial_pose": {"x": 0.1, "y": 0.0, "yaw": 0.0}})
        self.assertEqual(queued.status_code, 202)
        command = queued.json()
        self.assertEqual((command["command"], command["state"]), ("LOAD_SLAM_MAP", "PENDING"))
        busy = self.client.post("/api/ros/real-maps/initial-pose", json={"x": 0, "y": 0, "yaw": 0})
        self.assertEqual(busy.status_code, 409)
        claimed = self.client.get("/api/ros/real-maps/command").json()
        self.assertEqual(claimed["id"], command["id"])
        self.assertEqual(claimed["initial_pose"], {"x": 0.1, "y": 0.0, "yaw": 0.0})
        self.assertIsNone(self.client.get("/api/ros/real-maps/command").json())
        result = self.client.post(f"/api/ros/real-maps/command/{command['id']}/result", json={
            "id": command["id"], "command": "LOAD_SLAM_MAP", "state": "SUCCEEDED",
            "message": "ok", "active_map_name": "corridor_rooms", "slam_mode": "localization"})
        self.assertEqual(result.status_code, 200)
        self.assertEqual(self.client.post("/api/ros/real-maps/command/999/result", json={
            "id": 999, "state": "FAILED"}).status_code, 404)
        body = self.client.get("/api/ros/real-maps").json()
        self.assertEqual(body["active_map_name"], "corridor_rooms")
        self.assertEqual(body["last_command"]["state"], "SUCCEEDED")
        # Next command allowed once the previous one finished.
        self.assertEqual(self.client.post("/api/ros/real-maps/initial-pose",
                                          json={"x": 1, "y": 2, "yaw": 0.5}).status_code, 202)

    def test_unclaimed_command_expires_and_is_never_delivered_late(self):
        self.heartbeat("localization")
        queued = self.client.post("/api/ros/real-maps/initial-pose", json={"x": 0, "y": 0, "yaw": 0}).json()
        self.ros._map_command["_queued_monotonic"] -= 11.0
        self.assertIsNone(self.client.get("/api/ros/real-maps/command").json())
        last = self.client.get("/api/ros/real-maps").json()["last_command"]
        self.assertEqual(last["state"], "EXPIRED")
        self.assertNotIn("_queued_monotonic", last)
        self.assertEqual(self.client.post(f"/api/ros/real-maps/command/{queued['id']}/result", json={
            "id": queued["id"], "state": "SUCCEEDED"}).status_code, 404)
        self.assertEqual(self.client.post("/api/ros/real-maps/initial-pose",
                                          json={"x": 0, "y": 0, "yaw": 0}).status_code, 202)

    def test_command_rejected_while_navigating(self):
        self.heartbeat("localization")
        self.nav.set_nav2_online(True)
        self.nav.create_goal(1.0, 0.0, 0.0)
        response = self.client.post("/api/ros/real-maps/initial-pose", json={"x": 0, "y": 0, "yaw": 0})
        self.assertEqual(response.status_code, 409)
        self.assertIn("Navigation", response.json()["detail"])

    def test_station_crud_routes(self):
        listed = self.client.get("/api/ros/real-maps/warehouse_arena/stations").json()
        self.assertEqual(len(listed["stations"]), 5)
        self.assertEqual(self.client.get("/api/ros/real-maps/..%2Fetc/stations").status_code, 404)
        self.assertEqual(self.client.get("/api/ros/real-maps/bad.name/stations").status_code, 422)
        created = self.client.post("/api/ros/real-maps/corridor_rooms/stations", json={
            "name": "PHONG_1", "label": "Phòng 1", "x": 2.0, "y": 1.0, "yaw": 1.57,
            "role": "SHELF", "cargo_class": "cylinder"})
        self.assertEqual(created.status_code, 201)
        station = created.json()
        self.assertEqual(self.client.post("/api/ros/real-maps/corridor_rooms/stations", json={
            "name": "PHONG_1", "x": 0, "y": 0}).status_code, 409)
        self.assertEqual(self.client.post("/api/ros/real-maps/corridor_rooms/stations", json={
            "name": "PHONG_9", "x": "nan", "y": 0}).status_code, 422)
        updated = self.client.put(f"/api/ros/real-maps/corridor_rooms/stations/{station['id']}",
                                  json={"name": "PHONG_1", "x": 2.2, "y": 1.0, "yaw": 0,
                                        "role": "SHELF", "cargo_class": "cylinder"})
        self.assertEqual(updated.json()["x"], 2.2)
        self.assertEqual(self.client.delete("/api/ros/real-maps/warehouse_arena/stations/HOME")
                         .status_code, 409)
        self.assertEqual(self.client.delete(f"/api/ros/real-maps/corridor_rooms/stations/{station['id']}")
                         .status_code, 200)
        self.assertEqual(self.client.get("/api/ros/real-maps/corridor_rooms/stations").json()["stations"], [])


class SchemaAndBenchmarkTest(unittest.TestCase):
    def test_heartbeat_fields_optional_and_validated(self):
        self.assertIsNone(RosStatusPayload(**HEARTBEAT).active_map_name)
        for extra in ({"active_map_name": "../x"}, {"slam_mode": "auto"},
                      {"available_maps": [{"name": "a/b"}]}, {"map_operation": "REBOOT"}):
            with self.subTest(extra=extra), self.assertRaises(ValidationError):
                RosStatusPayload(**HEARTBEAT, **extra)

    def test_benchmark_map_name_prefers_run_config(self):
        self.assertEqual(_benchmark_map_name("warehouse_arena", {"MAP_NAME": "corridor_rooms"}),
                         "corridor_rooms")
        self.assertEqual(_benchmark_map_name("corridor_rooms", None), "corridor_rooms")
        self.assertIsNone(_benchmark_map_name("../x", {"MAP_NAME": None}))
        with self.assertRaises(ValidationError) as ctx:
            NavBenchmarkRequest(rows=[{}], map_name="../x")
        self.assertIn("map_name", str(ctx.exception))

    def test_default_seed_constant_has_five_stations(self):
        self.assertEqual(len(DEFAULT_STATIONS["warehouse_arena"]), 5)


if __name__ == "__main__":
    unittest.main()
