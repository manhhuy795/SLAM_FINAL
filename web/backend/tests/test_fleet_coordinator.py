import time
import unittest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.api.routes.fleet import router as fleet_router, ws_router as fleet_ws_router
from app.services.fleet_coordinator import (
    AMR_STATION_COORDS,
    AGV_CANONICAL_STATIONS,
    FleetCoordinator,
    fleet_coordinator,
)
from app.services.navigation import NavigationState
from app.services.ros_state import RosState


def _make_ros_status(nav2_online=True, nearest_obstacle_m=1.2):
    return {
        "bridge_online": True,
        "nav2_online": nav2_online,
        "slam_online": True,
        "map_status": "RECEIVED",
        "lidar_online": True,
        "localization_available": True,
        "tf_available": True,
        "nearest_obstacle_m": nearest_obstacle_m,
    }


def _make_hw_telemetry(linear_mps=0.15, emergency_stop=False, robot_id=1):
    return {
        "robot_id": robot_id,
        "source": "HARDWARE",
        "diagnostics": {
            "serial_connected": True,
            "encoder_online": True,
            "emergency_stop": emergency_stop,
            "battery_voltage": 12.4,
            "battery_percent": 82.0,
            "fault_reason": "",
            "serial_error": "",
        },
        "odometry": {
            "frame_id": "odom",
            "child_frame_id": "base_link",
            "x": 0.0,
            "y": 0.0,
            "yaw": 0.0,
            "linear_mps": linear_mps,
            "angular_radps": 0.0,
        },
        "status_age_ms": 50.0,
        "odom_age_ms": 50.0,
    }


class FleetCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.ros = RosState(heartbeat_timeout_sec=30.0)
        self.nav = NavigationState()
        self.fc = FleetCoordinator(nav_state=self.nav, current_ros_state=self.ros)
        self.ros.set_status(_make_ros_status(nav2_online=True, nearest_obstacle_m=1.2))
        self.nav.set_nav2_online(True)
        self.ros.set_pose({
            "robot_id": 1,
            "frame_id": "map",
            "x": AMR_STATION_COORDS["HOME"]["x"],
            "y": AMR_STATION_COORDS["HOME"]["y"],
            "yaw": 0.0,
        })
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0, emergency_stop=False))

    def _agv_at(self, station: str, state: str = "AT_STATION", target_station: str = "", x=None, y=None):
        cx, cy = AGV_CANONICAL_STATIONS[station]
        return self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": state,
            "station": station,
            "target_station": target_station,
            "x": cx if x is None else x,
            "y": cy if y is None else y,
            "voltage": 12.2,
            "battery_pct": 78.0,
        })

    def test_standalone_amr_unaffected_when_agv_offline(self):
        effects = self.fc.on_amr_ros_update()
        self.assertFalse(effects["fleet_active"])
        code, body, nav_status = self.fc.dispatch_amr_command("goto_station", "DE_DO_1")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "success")
        self.assertIsNotNone(nav_status)
        self.assertEqual(nav_status["goal"]["location"]["code"], "DE_DO_1")

    def test_bidirectional_station_lock_and_auto_dispatch(self):
        # AGV occupies DE_DO_1 -> AMR command must queue
        self._agv_at("DE_DO_1", state="AT_STATION")
        code, body, nav_status = self.fc.dispatch_amr_command("goto_station", "DE_DO_1")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "queued_conflict")
        self.assertIsNone(nav_status)
        self.assertEqual(self.fc.queued_amr_command["station"], "DE_DO_1")

        # AGV moves away to DE_DO_3 -> queued AMR command auto-dispatches
        _, effects = self._agv_at("DE_DO_3", state="AT_STATION")
        self.assertIsNone(self.fc.queued_amr_command)
        self.assertIsNotNone(effects["nav_status"])
        self.assertEqual(effects["nav_status"]["goal"]["location"]["code"], "DE_DO_1")

        # Now AMR occupies HOME (pose) and targets DE_DO_1 -> AGV to DE_DO_1 must be blocked
        code2, body2 = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(code2, 200)
        self.assertEqual(body2["status"], "blocked_conflict")
        self.assertTrue(body2["blocked"])

    def test_center_mutex_and_deadlock_prevention(self):
        # AMR physically at CENTER -> AGV crossing DE_DO_2 -> DE_DO_3 is blocked
        self.ros.set_pose({
            "robot_id": 1,
            "frame_id": "map",
            "x": AMR_STATION_COORDS["CENTER"]["x"],
            "y": AMR_STATION_COORDS["CENTER"]["y"],
            "yaw": 0.0,
        })
        self._agv_at("DE_DO_2", state="AT_STATION")
        code, body = self.fc.dispatch_agv_command("go_to", "DE_DO_3")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "blocked_conflict")

        # Deadlock prevention 1: when AMR is yielding for AGV, CENTER lock is released
        self.fc.yielding_for_agv = True
        code_yield, body_yield = self.fc.dispatch_agv_command("go_to", "DE_DO_3")
        self.assertEqual(code_yield, 200)
        self.assertEqual(body_yield["status"], "success")

        # Deadlock prevention 2: AGV currently inside CENTER is always allowed to exit CENTER
        self.fc.yielding_for_agv = False
        self._agv_at("CENTER", state="AT_STATION")
        code_exit, body_exit = self.fc.dispatch_agv_command("go_to", "DE_DO_3")
        self.assertEqual(code_exit, 200)
        self.assertEqual(body_exit["status"], "success")

    def test_dynamic_proximity_yield_agv_stop_and_auto_resume(self):
        # AMR navigating to DE_DO_1, currently near CENTER (map coords ~ 0.613, 0.718)
        self.ros.set_pose({
            "robot_id": 1,
            "frame_id": "map",
            "x": AMR_STATION_COORDS["CENTER"]["x"],
            "y": AMR_STATION_COORDS["CENTER"]["y"],
            "yaw": 0.0,
        })
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18, emergency_stop=False))
        code, _, _ = self.fc.dispatch_amr_command("goto_station", "DE_DO_1")
        self.assertEqual(code, 200)

        amr = self.fc.get_amr_summary()
        mx, my = amr["map_x"], amr["map_y"]

        # Seed history at 0.65 m, then 0.43 m (closing -> AMR yields)
        self.fc._dist_history = [(time.time() - 0.5, 0.70)]
        self.fc._prev_peer_dist = 0.70
        _, eff1 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "MOVING",
            "station": "DE_DO_2",
            "target_station": "DE_DO_3",
            "x": mx - 0.43,
            "y": my,
        })
        self.assertTrue(self.fc.yielding_for_agv)
        self.assertEqual(self.fc.yield_resume_station, "DE_DO_1")
        self.assertIsNotNone(eff1["nav_status"])
        self.assertIsNone(eff1["agv_cmd"])

        # AGV keeps closing to 0.34 m -> AGV immediate emergency STOP
        self.fc._dist_history = [(time.time() - 0.45, 0.50)]
        _, eff2 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "MOVING",
            "station": "DE_DO_2",
            "target_station": "DE_DO_3",
            "x": mx - 0.34,
            "y": my,
        })
        self.assertIsNotNone(eff2["agv_cmd"])
        self.assertEqual(eff2["agv_cmd"]["cmd"], "STOP")

        # AGV clears to 0.70 m, but LiDAR still sees 0.14 m obstacle -> DO NOT resume yet
        self.ros.set_status(_make_ros_status(nav2_online=True, nearest_obstacle_m=0.14))
        _, eff3 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "AT_STATION",
            "station": "DE_DO_3",
            "x": AGV_CANONICAL_STATIONS["DE_DO_3"][0],
            "y": AGV_CANONICAL_STATIONS["DE_DO_3"][1],
        })
        self.assertTrue(self.fc.yielding_for_agv)
        self.assertIsNone(eff3["nav_status"])

        # LiDAR clears (> 0.17 m) -> Auto-Resume AMR to DE_DO_1
        self.ros.set_status(_make_ros_status(nav2_online=True, nearest_obstacle_m=0.95))
        eff4 = self.fc.on_amr_ros_update()
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff4["nav_status"])
        self.assertEqual(eff4["nav_status"]["goal"]["location"]["code"], "DE_DO_1")

    def test_watchdog_holds_amr_when_agv_drops_offline(self):
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "DE_DO_1"
        self.fc.agv_last_seen = time.time() - 10.0  # > WATCHDOG_TIMEOUT_SEC
        eff = self.fc._evaluate_safety()
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertEqual(self.fc.yield_resume_station, "")
        self.assertIsNone(eff["nav_status"])

    def test_fleet_estop_stops_both_robots(self):
        self._agv_at("DE_DO_3", state="MOVING")
        body, _ = self.fc.engage_fleet_estop()
        self.assertEqual(body["status"], "success")
        self.assertEqual(body["agv_command"]["cmd"], "STOP")
        hw_cmd = self.ros.claim_hardware_command()
        self.assertEqual(hw_cmd["action"], "ENGAGE_ESTOP")

    def test_fleet_http_and_websocket_routes(self):
        app = FastAPI()
        app.include_router(fleet_router, prefix="/api")
        app.include_router(fleet_ws_router)
        fleet_coordinator.reset()

        client = TestClient(app)
        res = client.post("/api/fleet/agv/telemetry", json={
            "robot_id": "AGV_Ver2",
            "state": "AT_STATION",
            "station": "HOME",
            "x": 0.728,
            "y": 0.0,
            "voltage": 12.1,
            "battery_pct": 75.0,
        })
        self.assertEqual(res.status_code, 200)
        self.assertEqual(res.json()["status"], "ok")

        state_res = client.get("/api/fleet/state")
        self.assertEqual(state_res.status_code, 200)
        data = state_res.json()
        self.assertTrue(data["agv"]["connected"])
        self.assertEqual(data["station_locks"].get("HOME"), "AGV_Ver2")

        estop_res = client.post("/api/fleet/estop")
        self.assertEqual(estop_res.status_code, 200)
        self.assertEqual(estop_res.json()["agv_command"]["cmd"], "STOP")

        with client.websocket_connect("/ws/fleet/agv") as ws:
            ws.send_json({"robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME"})
            msg = ws.receive_json()
            self.assertEqual(msg["type"], "telemetry_ack")
            self.assertEqual(msg["status"], "ok")

        fleet_coordinator.reset()


if __name__ == "__main__":
    unittest.main()
