import math
import time
import unittest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.api.routes.fleet import router as fleet_router, ws_router as fleet_ws_router
from app.services.fleet_coordinator import (
    AMR_HOME_STANDBY_COORDS,
    AMR_STATION_COORDS,
    AGV_CANONICAL_STATIONS,
    PROXIMITY_RESUME_M,
    PROXIMITY_YIELD_M,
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

        # LINE-01 drives forward (+x) from DE_DO_2 toward DE_DO_3 with AMR directly ahead in its
        # lane at 0.43 m -> AMR yields AND LINE-01 receives early lane_ahead_stop immediately.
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
        self.assertIsNotNone(eff1["agv_cmd"])
        self.assertEqual(eff1["agv_cmd"]["cmd"], "STOP")
        self.assertTrue(eff1["agv_cmd"]["reason"].startswith("lane_ahead_stop_"))

        # LINE-01 still coasts forward to 0.34 m (within 2.0 s cooldown, 0.6 s after prior STOP):
        # <= 0.36 m approaching is exempt from the 2.0 s cooldown and fires STOP again.
        self.fc._last_agv_stop_ts = time.time() - 0.6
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

        # AGV clears to DE_DO_3 (> 0.54 m), but LiDAR still sees 0.14 m obstacle -> DO NOT resume yet
        self.fc._agv_proximity_stopped_at = 0.0
        self.fc._agv_resume_station = ""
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

    def _nav_succeed(self):
        st = self.nav.get_status()
        self.nav.set_status(st["command_id"], {"state": "SUCCEEDED", "distance_remaining": 0.0})

    def _nav_goal_agv_xy(self):
        from app.services.fleet_coordinator import amr_to_map_coords
        g = self.nav.get_status()["goal"]
        x, y, _ = amr_to_map_coords(g["x"], g["y"])
        return x, y

    def test_amr_waits_beside_line_while_line01_crosses_then_continues(self):
        # Parallel op: LINE-01 HOME -> DE_DO_1 never waits; AMR-01 DE_DO_2 -> DE_DO_3 is not queued at
        # DE_DO_2 either: it drives up to the edge of the line, waits there and crosses behind LINE-01.
        from app.services.fleet_routing import LANE_CLEAR_M
        self._agv_at("HOME", state="IDLE")
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_2"])
        _, body_agv = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body_agv["status"], "success")

        _, body_amr, nav = self.fc.dispatch_amr_command("goto_station", "DE_DO_3")
        self.assertEqual(body_amr["status"], "success", body_amr)
        self.assertIsNotNone(nav)
        self.assertEqual(nav["goal"]["location"]["code"], "HOLD")
        hx, hy = self._nav_goal_agv_xy()
        self.assertGreaterEqual(abs(hx - AGV_CANONICAL_STATIONS["CENTER"][0]), LANE_CLEAR_M)

        # AMR-01 reaches the waiting point while LINE-01 is still below CENTER: it stays there.
        self._amr_at_agv_xy(hx, hy)
        self._nav_succeed()
        cx = AGV_CANONICAL_STATIONS["CENTER"][0]
        _, eff = self._agv_at("HOME", state="MOVING", target_station="DE_DO_1", x=cx, y=0.55)
        self.assertIsNone(eff["nav_status"])
        self.assertTrue(self.fc.amr_route["hold"])

        # LINE-01 is past the crossing: AMR-01 goes on to DE_DO_3 on its own.
        _, eff = self._agv_at("HOME", state="MOVING", target_station="DE_DO_1", x=cx, y=1.40)
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["goal"]["location"]["code"], "DE_DO_3")

    def _amr_at_agv_distance(self, agv_xy, dist_m):
        """Put AMR-01 on the HOME_STANDBY -> LINE-01 line, ``dist_m`` from LINE-01 (AGV frame)."""
        from app.services.fleet_coordinator import agv_to_amr_map_coords, amr_to_map_coords
        sx, sy, _ = amr_to_map_coords(AMR_HOME_STANDBY_COORDS["x"], AMR_HOME_STANDBY_COORDS["y"])
        ax, ay = agv_xy
        span = math.hypot(sx - ax, sy - ay)
        px, py = ax + (sx - ax) * dist_m / span, ay + (sy - ay) * dist_m / span
        mx, my, _ = agv_to_amr_map_coords(px, py)
        self.ros.set_pose({"robot_id": 1, "frame_id": "map", "x": mx, "y": my, "yaw": 0.0})

    def test_home_standby_is_clear_of_line01_and_its_track(self):
        from app.services.fleet_coordinator import amr_to_map_coords
        sx, sy, _ = amr_to_map_coords(AMR_HOME_STANDBY_COORDS["x"], AMR_HOME_STANDBY_COORDS["y"])
        for station in ("HOME", "DE_DO_2"):
            ax, ay = AGV_CANONICAL_STATIONS[station]
            self.assertGreaterEqual(math.hypot(sx - ax, sy - ay), PROXIMITY_RESUME_M + 0.05, station)
        # "+" track: vertical arm x = CENTER.x, horizontal arm y = CENTER.y
        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        self.assertGreater(abs(cx - sx), PROXIMITY_YIELD_M)
        self.assertGreater(abs(cy - sy), PROXIMITY_YIELD_M)

    def test_amr_passing_parked_line01_to_standby_does_not_deadlock(self):
        # Field failure 16/12: AMR-01 heading to HOME_STANDBY stopped 0.43 m from LINE-01 parked at HOME
        # and stayed "yielding" forever (stationary pair reads as closing; resume needs >= 0.54 m).
        self._agv_at("HOME", state="AT_STATION")
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        code, body, _ = self.fc.dispatch_amr_command("goto_station", "HOME_STANDBY")
        self.assertEqual(code, 200, body)
        self._amr_at_agv_distance(AGV_CANONICAL_STATIONS["HOME"], 0.43)
        # Approached from 0.60 m, then the pair sits still (a stationary pair reads as "closing").
        self.fc._dist_history = [(time.time() - 0.5, 0.60)]
        self.fc._prev_peer_dist = 0.60
        self.fc.on_amr_ros_update()
        time.sleep(0.4)
        self.fc.on_amr_ros_update()
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertEqual(self.nav.get_status()["state"], "SENDING")

    def test_yield_still_holds_inside_critical_ring_of_parked_line01(self):
        self._agv_at("HOME", state="AT_STATION")
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        self.fc.dispatch_amr_command("goto_station", "HOME_STANDBY")
        self._amr_at_agv_distance(AGV_CANONICAL_STATIONS["HOME"], 0.38)
        self.fc.on_amr_ros_update()
        self.assertTrue(self.fc.yielding_for_agv)

    def test_yield_still_holds_when_amr_goal_is_next_to_parked_line01(self):
        # LINE-01 parked right on AMR-01's goal ring: approaching it inside 0.46 m must still yield.
        from app.services.fleet_coordinator import amr_to_map_coords
        sx, sy, _ = amr_to_map_coords(AMR_HOME_STANDBY_COORDS["x"], AMR_HOME_STANDBY_COORDS["y"])
        self._agv_at("HOME", state="STOPPED", x=sx + 0.20, y=sy)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        self.fc.dispatch_amr_command("goto_station", "HOME_STANDBY")
        self._amr_at_agv_distance((sx + 0.20, sy), 0.44)
        self.fc._dist_history = [(time.time() - 0.5, 0.60)]
        self.fc.on_amr_ros_update()
        self.assertTrue(self.fc.yielding_for_agv)

    def test_auto_resume_redispatches_home_standby(self):
        self._agv_at("HOME", state="AT_STATION")
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._amr_at_agv_distance(AGV_CANONICAL_STATIONS["HOME"], 0.43)
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME_STANDBY"
        eff = self.fc.on_amr_ros_update()
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["goal"]["location"]["code"], "HOME_STANDBY")

    def test_mutual_stop_deadlock_resumes_agv_after_grace_period(self):
        # Reproduce real-robot 0.36 m mutual-stop deadlock: AMR yielded & stopped, AGV braked by proximity STOP
        from app.services.fleet_coordinator import amr_to_map_coords
        c = AMR_STATION_COORDS["CENTER"]
        self.ros.set_pose({"robot_id": 1, "frame_id": "map", "x": c["x"], "y": c["y"], "yaw": c["yaw"]})
        mx, my, _ = amr_to_map_coords(c["x"], c["y"], 0.0)
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "DE_DO_3"
        self.fc._agv_proximity_stopped_at = time.time() - 3.0  # > 2.5 s ago
        self.fc._agv_resume_station = "DE_DO_1"

        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "STOPPED",
            "station": "CENTER",
            "target_station": "DE_DO_1",
            # LINE-01 already through the crossing on the DE_DO_1 arm, driving away from AMR-01.
            # (A LINE-01 whose way to DE_DO_1 runs through AMR-01 is held: see the lane test below.)
            "x": mx,
            "y": my + 0.36,
        })
        self.assertIsNotNone(eff["agv_cmd"])
        self.assertEqual(eff["agv_cmd"]["cmd"], "GO_TO:DE_DO_1")
        self.assertEqual(eff["agv_cmd"]["reason"], "proximity_deadlock_resume")


    def _amr_at_agv_xy(self, x, y):
        from app.services.fleet_coordinator import agv_to_amr_map_coords
        mx, my, _ = agv_to_amr_map_coords(x, y)
        self.ros.set_pose({"robot_id": 1, "frame_id": "map", "x": mx, "y": my, "yaw": 0.0})

    def _amr_along_to_standby(self, start: str, frac: float):
        from app.services.fleet_coordinator import amr_to_map_coords
        sx, sy, _ = amr_to_map_coords(AMR_HOME_STANDBY_COORDS["x"], AMR_HOME_STANDBY_COORDS["y"])
        ax, ay = AGV_CANONICAL_STATIONS[start]
        self._amr_at_agv_xy(ax + (sx - ax) * frac, ay + (sy - ay) * frac)

    def test_swap_runs_in_parallel_line01_never_waits(self):
        # Bài 3 swap: LINE-01 HOME -> DE_DO_1 while AMR-01 DE_DO_1 -> HOME. LINE-01 leaves at once;
        # AMR-01 steps sideways off the line and comes back to HOME around the outside.
        from app.services.fleet_routing import LANE_CLEAR_M, POCKETS
        self._agv_at("HOME", state="AT_STATION")
        self._amr_along_to_standby("DE_DO_1", 0.0)
        _, body, _ = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(body["status"], "queued_conflict")  # LINE-01 still parked on HOME
        _, body = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body["status"], "success", body)  # AMR-01 is on its way out: no waiting
        # AMR-01's queued HOME command is released immediately (at t=0) so it starts exiting DE_DO_1 right away
        cx = AGV_CANONICAL_STATIONS["CENTER"][0]
        nav_out = body.get("amr_nav_status")
        if nav_out is None:
            _, eff = self._agv_at("HOME", state="MOVING", target_station="DE_DO_1", x=cx, y=0.15)
            nav_out = eff["nav_status"]
        self.assertIsNotNone(nav_out)
        first = nav_out["goal"]["location"]["code"]
        self.assertIn(first, POCKETS)  # off the line, never straight down it towards LINE-01
        px, py = self._nav_goal_agv_xy()
        self.assertGreaterEqual(abs(px - cx), LANE_CLEAR_M)

        # At the pocket, LINE-01 already parked on DE_DO_1: AMR-01 heads for HOME.
        self._amr_at_agv_xy(px, py)
        self._nav_succeed()
        _, eff = self._agv_at("DE_DO_1", state="AT_STATION")
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["goal"]["location"]["code"], "HOME")

    def test_amr_corner_cut_does_not_hold_line01(self):
        # DE_DO_2 -> HOME passes ~0.54 m from CENTER: LINE-01 may use the crossing meanwhile.
        self._agv_at("DE_DO_3", state="AT_STATION")
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_2"])
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        _, body, _ = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(body["status"], "success", body)
        _, body = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body["status"], "success", body)

    def test_yielding_amr_does_not_hold_line01_at_center(self):
        # AMR-01 already gave way: holding LINE-01 too would deadlock both robots.
        self._agv_at("HOME", state="AT_STATION")
        self._amr_along_to_standby("DE_DO_1", 0.0)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        self.fc.dispatch_amr_command("goto_station", "HOME_STANDBY")
        self._amr_along_to_standby("DE_DO_1", 0.25)
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME_STANDBY"
        _, body = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body["status"], "success", body)

    def test_mutual_stop_breaker_never_pushes_line01_into_amr_in_its_lane(self):
        # Head-on on the HOME -> CENTER arm: both stopped 0.36 m apart, AMR-01 right in front of LINE-01.
        cx, cy = AGV_CANONICAL_STATIONS["CENTER"]
        self._amr_at_agv_xy(cx, 0.76)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME_STANDBY"
        self.fc._agv_proximity_stopped_at = time.time() - 3.0
        self.fc._agv_resume_station = "DE_DO_1"
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME",
            "target_station": "DE_DO_1", "x": cx, "y": 0.40,
        })
        self.assertIsNone(eff["agv_cmd"])

    def test_resume_never_sends_a_second_cancel_while_the_first_is_in_flight(self):
        # Field failure 16/12 Bài 2: yield cancel + immediate route re-dispatch issued a 2nd cancel,
        # NavigationState force-cleared the goal while the robot still drove it, the bridge then
        # dropped the next goal and AMR-01 sat in SENDING until the 45 s timeout.
        self._agv_at("DE_DO_1", state="AT_STATION")
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_2"])
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.15))
        _, body, nav = self.fc.dispatch_amr_command("goto_station", "DE_DO_3")
        self.assertEqual(body["status"], "success", body)
        self.assertEqual(self.nav.claim_pending()["id"], nav["command_id"])  # bridge took it
        self.nav.set_status(nav["command_id"], {"state": "NAVIGATING"})
        # proximity yield sent the (only) cancel; LINE-01 is already far away again
        self.nav.create_cancel()
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "DE_DO_3"
        self.fc.on_amr_ros_update()
        st = self.nav.get_status()
        self.assertEqual(st["state"], "NAVIGATING")  # not force-cleared behind the bridge's back
        self.assertTrue(st["cancel_requested"])
        # bridge confirms the cancel -> the route goal goes out once, cleanly
        self.nav.set_status(nav["command_id"], {"state": "CANCELLED"})
        eff = self.fc.on_amr_ros_update()
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["state"], "SENDING")
        self.assertEqual(eff["nav_status"]["goal"]["location"]["code"], "DE_DO_3")

    def test_routing_never_freezes_inside_lane_and_handles_short_exit_steps(self):
        from app.services import fleet_routing as fr
        from app.services.fleet_coordinator import amr_to_map_coords

        # Wall margin must clear AMR-01's 0.135 m half-width
        self.assertGreaterEqual(fr.WALL_MARGIN_M, 0.18)

        # Short perpendicular exit steps must never fail leg_conflicts due to SAMPLE_STEP_M mismatch
        corr_v = [(0.728, 0.0), (0.728, 1.625)]
        for mm in range(0, 450, 5):
            start = (0.728 - mm / 1000.0, 0.812)
            ep = fr._exit_point(start, corr_v)
            self.assertIsNotNone(ep, f"d={mm}mm")
            self.assertFalse(fr.leg_conflicts(start, ep, corr_v, exit_ok=True), f"d={mm}mm ep={ep}")

        # Bent corridor inner elbow must still plan an escape (never hold=True, legs=[] inside band)
        corr_bent = fr.agv_corridor(AGV_CANONICAL_STATIONS["DE_DO_2"], AGV_CANONICAL_STATIONS["DE_DO_1"], AGV_CANONICAL_STATIONS["CENTER"])
        plan_elbow = fr.plan_amr_route((0.55, 1.15), "HOME", AGV_CANONICAL_STATIONS["HOME"], corr_bent)
        self.assertTrue(plan_elbow["legs"], plan_elbow)

        # Real calibrated DE_DO_1 while LINE-01 approaches from DE_DO_3 must escape immediately
        amr_d1 = amr_to_map_coords(AMR_STATION_COORDS["DE_DO_1"]["x"], AMR_STATION_COORDS["DE_DO_1"]["y"])[:2]
        goal_d3 = amr_to_map_coords(AMR_STATION_COORDS["DE_DO_3"]["x"], AMR_STATION_COORDS["DE_DO_3"]["y"])[:2]
        corr_d3 = fr.agv_corridor((1.40, 0.812), AGV_CANONICAL_STATIONS["DE_DO_1"], AGV_CANONICAL_STATIONS["CENTER"])
        plan_d1 = fr.plan_amr_route(amr_d1, "DE_DO_3", goal_d3, corr_d3)
        self.assertTrue(plan_d1["legs"], plan_d1)

        # Fallback exit when LINE-01 is close must never drive across LINE-01 to a far pocket
        corr_close = [(0.728, 1.25), (0.728, 1.625)]
        ep_fb = fr._exit_point(amr_d1, corr_close, allow_fallback=True)
        self.assertIsNotNone(ep_fb)
        self.assertGreaterEqual(fr._dist_point_segment((0.728, 1.25), amr_d1, ep_fb), 0.34)

    def test_center_mutex_blocks_90_deg_turns_and_stationary_hold_or_estop(self):
        # AMR parked at CENTER: all 8 90-deg turns through CENTER must be blocked
        self.ros.set_pose({
            "robot_id": 1, "frame_id": "map",
            "x": AMR_STATION_COORDS["CENTER"]["x"], "y": AMR_STATION_COORDS["CENTER"]["y"], "yaw": 0.0,
        })
        for src, dst in (("HOME", "DE_DO_2"), ("HOME", "DE_DO_3"), ("DE_DO_1", "DE_DO_2"), ("DE_DO_2", "DE_DO_1")):
            self._agv_at(src, state="AT_STATION")
            _, body = self.fc.dispatch_agv_command("go_to", dst)
            self.assertEqual(body["status"], "blocked_conflict", f"{src}->{dst}")

        # Stationary AMR at CENTER with empty hold route must still block straight crossing
        self._agv_at("HOME", state="AT_STATION")
        self.fc.amr_route = {"goal": "DE_DO_3", "legs": [], "hold": True, "sig": ("DE_DO_2", "HOME", True), "active_code": None, "cancel_sent": False}
        _, body_hold = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body_hold["status"], "blocked_conflict")

        # E-STOPPED AMR on DE_DO_1 with queued command is NOT leaving -> must block AGV
        self.fc.amr_route = None
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_1"])
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0, emergency_stop=True))
        self.fc.queued_amr_command = {"station": "HOME", "waiting_for": "AGV_Ver2", "queued_at": time.time()}
        _, body_estop = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(body_estop["status"], "blocked_conflict")

    def test_amr_ahead_in_agv_lane_is_finite_and_checks_post_turn_arm(self):
        # AMR parked at DE_DO_1 must NOT deadlock LINE-01 resuming HOME -> DE_DO_2 (turns at CENTER)
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_1"])
        self.fc._agv_proximity_stopped_at = time.time() - 5.0
        self.fc._agv_resume_station = "DE_DO_2"
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME", "x": 0.728, "y": 0.45,
        })
        self.assertIsNotNone(eff["agv_cmd"])
        self.assertEqual(eff["agv_cmd"]["cmd"], "GO_TO:DE_DO_2")

        # AMR sitting on post-turn DE_DO_2 arm right past CENTER MUST be seen as ahead in lane
        self._amr_at_agv_xy(0.45, 0.70)
        agv = {"x": 0.728, "y": 0.72}
        self.assertTrue(self.fc._amr_ahead_in_agv_lane(self.fc.get_amr_summary(), agv, "DE_DO_2"))

    def test_yield_auto_resume_requeues_when_target_held_by_agv(self):
        self._amr_at_agv_xy(0.55, 1.00)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        self._agv_at("HOME", state="AT_STATION")
        self.fc.dispatch_amr_command("goto_station", "DE_DO_1")
        cmd = self.nav.claim_pending()
        self.nav.set_status(cmd["id"], {"state": "NAVIGATING"})
        # Trigger yield at 0.35 m
        self.fc._dist_history = [(time.time() - 0.5, 0.65)]
        self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME", "target_station": "DE_DO_1",
            "x": 0.728, "y": 0.70,
        })
        self.assertTrue(self.fc.yielding_for_agv)
        cancel_cmd = self.nav.claim_pending()
        self.nav.set_status(cancel_cmd["id"], {"state": "CANCELLED"})
        # LINE-01 arrives at DE_DO_1 (> 0.54 m away): AMR mission must be re-queued, not dropped
        self._agv_at("DE_DO_1", state="AT_STATION")
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(self.fc.queued_amr_command)
        self.assertEqual(self.fc.queued_amr_command["station"], "DE_DO_1")

    def test_update_route_does_not_self_cancel_hold_within_stay_margin(self):
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["DE_DO_2"])
        self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME", "target_station": "DE_DO_1",
            "x": 0.728, "y": 0.10,
        })
        self.fc.dispatch_amr_command("goto_station", "DE_DO_3")
        cmd = self.nav.claim_pending()
        self.nav.set_status(cmd["id"], {"state": "NAVIGATING"})
        hx, hy = self.fc.amr_route["legs"][0]["x"], self.fc.amr_route["legs"][0]["y"]
        self._amr_at_agv_xy(hx - 0.10, hy)
        eff = self.fc.on_amr_ros_update()
        self.assertIsNone(eff["nav_status"])
        self.assertFalse(self.nav.get_status()["cancel_requested"])

    def test_stationary_exiting_amr_yields_inside_critical_ring_and_escapes_when_agv_brakes(self):
        # AMR on DE_DO_1 arm spinning in place (linear_mps=0) while LINE-01 closes to 0.37 m
        self._amr_at_agv_xy(0.728, 1.00)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME", "target_station": "DE_DO_1",
            "x": 0.728, "y": 0.40,
        })
        self.fc.dispatch_amr_command("goto_station", "HOME")
        cmd = self.nav.claim_pending()
        self.nav.set_status(cmd["id"], {"state": "NAVIGATING"})
        self.fc._dist_history = [(time.time() - 0.5, 0.60)]
        _, eff1 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "HOME", "target_station": "DE_DO_1",
            "x": 0.728, "y": 0.63,
        })
        self.assertTrue(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff1["agv_cmd"])
        self.assertEqual(eff1["agv_cmd"]["cmd"], "STOP")
        # Once cancel completes and LINE-01 is stopped at 0.34 m, AMR automatically escapes out of lane
        cancel_cmd = self.nav.claim_pending()
        self.nav.set_status(cancel_cmd["id"], {"state": "CANCELLED"})
        _, eff2 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "HOME", "target_station": "",
            "x": 0.728, "y": 0.66,
        })
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff2["nav_status"])
        self.assertEqual(eff2["nav_status"]["state"], "SENDING")

    def test_agv_brakes_early_when_amr_still_blocks_lane_ahead_in_bai3(self):
        # Real Bài 3 failure (16/12 04:21): AMR-01 at DE_DO_1 reversing during _maybe_depart
        # (linear_mps=-0.08, nav_state=SENDING) while LINE-01 approaches head-on. LINE-01 must
        # brake early at <= 0.72 m so it stops well clear of 0.36 m head-on contact, without
        # cancelling AMR-01's EXIT goal.
        self._amr_at_agv_xy(0.784, 1.56)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=-0.08))
        self._agv_at("HOME", state="MOVING", target_station="DE_DO_1", x=0.728, y=0.60)
        self.fc.dispatch_amr_command("goto_station", "HOME")
        self.fc._dist_history = [(time.time() - 0.5, 0.96)]
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "MOVING", "station": "CENTER", "target_station": "DE_DO_1",
            "x": 0.728, "y": 0.90,  # dist = 0.66 m <= PROXIMITY_AGV_LANE_STOP_M (0.72 m)
        })
        self.assertIsNotNone(eff["agv_cmd"])
        self.assertEqual(eff["agv_cmd"]["cmd"], "STOP")
        self.assertFalse(self.fc.yielding_for_agv)  # AMR-01 keeps finishing its EXIT leg

    def test_amr_route_advances_to_goal_if_agv_drops_offline_after_exit(self):
        self._agv_at("HOME", state="MOVING", target_station="DE_DO_1", x=0.728, y=0.80)
        self._amr_at_agv_xy(0.784, 1.612)
        self.fc.dispatch_amr_command("goto_station", "HOME")
        px, py = self._nav_goal_agv_xy()
        self._amr_at_agv_xy(px, py)
        self._nav_succeed()
        # LINE-01 turns off right after AMR-01 finished its via/exit leg
        self.fc.agv_last_seen = time.time() - 10.0
        eff = self.fc.on_amr_ros_update()
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["goal"]["location"]["code"], "HOME")

    def test_early_braked_agv_does_not_deadlock_yielding_amr_at_044m(self):
        # Reviewer Deadlock #1: LINE-01 braked early at <= 0.72 m while heading HOME->DE_DO_1;
        # AMR-01 yielded at dist=0.444 m inside LINE-01's lane with goal DE_DO_2 (> 0.54 m from AGV).
        # passing_parked_agv must NOT treat a braked AGV as parked, and escape runs outside 0.40 m.
        self._amr_at_agv_xy(0.345, 1.192)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("CENTER", state="STOPPED", target_station="", x=0.728, y=0.967)
        self.fc.agv_target_station = "DE_DO_1"
        self.fc._agv_proximity_stopped_at = time.time() - 0.5
        self.fc._agv_resume_station = "DE_DO_1"
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "DE_DO_2"
        self.fc._dist_history = [(time.time() - 0.5, 0.444)]
        self.fc._prev_peer_dist = 0.444

        eff = self.fc.on_amr_ros_update()
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["state"], "SENDING")

    def test_center_queued_amr_does_not_deadlock_agv_dispatch(self):
        # Reviewer Deadlock #2: AMR-01 parked at CENTER queued for HOME (where LINE-01 sits);
        # LINE-01 commanded HOME->DE_DO_1 must NOT be blocked by CENTER mutex because dispatching
        # LINE-01 immediately releases AMR-01 out of CENTER at t=0.
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["CENTER"])
        self._agv_at("HOME", state="AT_STATION")

        code_amr, body_amr, _ = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(code_amr, 200)
        self.assertEqual(body_amr["status"], "queued_conflict")
        self.assertIsNotNone(self.fc.queued_amr_command)

        code_agv, body_agv = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(code_agv, 200)
        self.assertEqual(body_agv["status"], "success")
        self.assertIsNone(self.fc.queued_amr_command)
        self.assertIsNotNone(body_agv.get("amr_nav_status"))
        self.assertEqual(body_agv["amr_nav_status"]["state"], "SENDING")

    def test_center_queued_amr_still_blocks_agv_when_agv_targets_same_queued_station(self):
        # Safety counterpart: if AMR-01 is at CENTER queued for DE_DO_1 and LINE-01 is commanded
        # HOME->DE_DO_1, AMR-01 would NOT be released, so CENTER mutex must still block LINE-01.
        self._amr_at_agv_xy(*AGV_CANONICAL_STATIONS["CENTER"])
        self._agv_at("HOME", state="AT_STATION")
        self.fc.queued_amr_command = {"station": "DE_DO_1", "waiting_for": "AGV_Ver2", "queued_at": time.time()}

        code_agv, body_agv = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(code_agv, 200)
        self.assertEqual(body_agv["status"], "blocked_conflict")

    def test_escape_lane_respects_030m_contact_floor(self):
        # Below 0.30 m (inside 0.28 m side-contact margin), escape must not bypass LiDAR gate.
        self._amr_at_agv_xy(0.728, 1.00)
        self.ros.set_status(_make_ros_status(nav2_online=True, nearest_obstacle_m=0.12))
        self._agv_at("CENTER", state="STOPPED", target_station="", x=0.728, y=0.75)  # dist = 0.25 m
        self.fc.agv_target_station = "DE_DO_1"
        self.fc._agv_proximity_stopped_at = time.time() - 1.0
        self.fc._agv_resume_station = "DE_DO_1"
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME"

        eff = self.fc.on_amr_ros_update()
        self.assertTrue(self.fc.yielding_for_agv)
        self.assertIsNone(eff["nav_status"])

    def test_resume_pulling_away_at_033m_is_not_falsely_restopped(self):
        # After _maybe_resume_agv releases LINE-01 beside AMR at 0.33 m, pulling away (closing_speed < 0)
        # must NOT trigger the 0.36 m immediate-stop cooldown bypass.
        self._amr_at_agv_xy(0.40, 0.812)  # 0.328 m beside CENTER, outside vertical corridor ahead
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self.fc._last_agv_stop_ts = time.time() - 0.7
        self.fc._dist_history = [(time.time() - 0.4, 0.328)]
        self.fc._prev_peer_dist = 0.328

        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "MOVING",
            "station": "CENTER",
            "target_station": "DE_DO_1",
            "x": 0.728,
            "y": 0.85,  # dist = 0.330 m, pulling away
        })
        self.assertIsNone(eff["agv_cmd"])

    def test_agv_within_3cm_of_target_does_not_vanish_from_amr_corridor(self):
        # Right before LINE-01 stops at CENTER (< 0.03 m away, agv_corridor returns []),
        # _agv_corridor_now must fall back to the 1-point bubble [agv_xy] instead of returning [],
        # so AMR-01 waiting at HOLD never launches straight through CENTER into LINE-01.
        self._amr_at_agv_xy(1.24, 0.86)
        self._agv_at("DE_DO_2", state="MOVING", target_station="CENTER", x=0.705, y=0.812)
        amr = self.fc.get_amr_summary()
        agv = self.fc.get_agv_summary()
        corridor = self.fc._agv_corridor_now(agv, amr=amr, goal="DE_DO_2")
        self.assertEqual(corridor, [(0.705, 0.812)])
        route = self.fc._plan_route("DE_DO_2", amr, agv)
        # Must detour via corner pockets, never straight to DE_DO_2 through CENTER
        self.assertNotEqual(route["legs"][0]["code"], "DE_DO_2")
        self.assertTrue(route["legs"][0]["code"].startswith("VIA_"))

    def test_resume_after_yield_on_same_via_code_preserves_amr_route(self):
        # Reviewer bug: AMR yields while on VIA_HOME_DE2 (Nav2 reports CANCELLED/VIA_HOME_DE2).
        # When step 3 auto-resumes to HOME with first leg also VIA_HOME_DE2, step 5 must NOT
        # misread the stale CANCELLED/VIA_HOME_DE2 summary and drop self.amr_route.
        self._amr_at_agv_xy(0.26, 0.80)
        self._agv_at("DE_DO_3", state="MOVING", target_station="CENTER", x=0.95, y=0.812)
        code, body, nav1 = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "success")
        self.assertIsNotNone(self.fc.amr_route)
        first_code = self.fc.amr_route["active_code"]
        self.assertEqual(first_code, "VIA_HOME_DE2")
        old_cmd_id = nav1["command_id"]

        # Simulate yield cancel completing while on VIA_HOME_DE2
        cmd1 = self.nav.claim_pending()
        self.nav.set_status(cmd1["id"], {"state": "NAVIGATING"})
        self.nav.create_cancel(force_clear=False)
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME"
        cancel_cmd = self.nav.claim_pending()
        self.nav.set_status(cancel_cmd["id"], {"state": "CANCELLED"})
        self.assertEqual(self.nav.get_status()["state"], "CANCELLED")
        self.assertEqual(self.nav.get_status()["goal"]["location"]["code"], first_code)

        # LINE-01 arrives & parks at CENTER (dist = 0.468 m > 0.35 m -> agv_parked_elsewhere=True):
        # Step 3 auto-resumes AMR-01 to HOME around the parked bubble, starting with VIA_HOME_DE2.
        self.ros.set_status(_make_ros_status(nav2_online=True, nearest_obstacle_m=0.90))
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "AT_STATION",
            "station": "CENTER",
            "target_station": "",
            "x": 0.728,
            "y": 0.812,
        })
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff["nav_status"])
        self.assertEqual(eff["nav_status"]["state"], "SENDING")
        self.assertIsNotNone(self.fc.amr_route)
        self.assertEqual(self.fc.amr_route["goal"], "HOME")
        self.assertEqual(self.fc.amr_route["active_code"], first_code)
        self.assertNotEqual(self.fc.amr_route["active_command_id"], old_cmd_id)

        # Even if _update_route receives a stale CANCELLED summary with the old command_id,
        # command_id matching must ignore it and preserve amr_route.
        stale_amr = self.fc.get_amr_summary()
        stale_amr["nav_state"] = "CANCELLED"
        stale_amr["nav_goal_code"] = first_code
        stale_amr["nav_command_id"] = old_cmd_id
        agv_now = self.fc.get_agv_summary()
        self.fc._update_route(stale_amr, agv_now)
        self.assertIsNotNone(self.fc.amr_route)
        self.assertEqual(self.fc.amr_route["goal"], "HOME")

    def test_brief_dead_reckoning_bridge_on_track_does_not_false_stop_or_cancel(self):
        # Field regression 16/12 23:23-23:40: AGV_Ver2 firmware emits DEAD_RECKONING_BRIDGE briefly
        # (~0.1-1.5 s) across tape seams/glare as normal driving. While on the '+' track and < 3.5 s,
        # coordinator must NOT flag off_line, must NOT fire agv_offline_guard STOP, and must NOT
        # cancel AMR-01's safe detour.
        self._amr_at_agv_xy(0.18, 0.24)  # HOME_STANDBY (0.55 m clear of vertical line)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        self._agv_at("HOME", state="RUNNING_FAST", target_station="DE_DO_1", x=0.728, y=0.20)
        code, _, _ = self.fc.dispatch_amr_command("goto_station", "DE_DO_2")
        self.assertEqual(code, 200)
        cmd1 = self.nav.claim_pending()
        self.nav.set_status(cmd1["id"], {"state": "NAVIGATING"})

        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "DEAD_RECKONING_BRIDGE",
            "station": "HOME",
            "target_station": "DE_DO_1",
            "x": 0.728,
            "y": 0.30,  # on vertical line, dist = 0.55 m <= 0.72 m
        })
        st = self.fc.get_state()
        self.assertFalse(st["agv"]["off_line"])
        self.assertTrue(st["agv"]["moving"])
        self.assertFalse(self.fc.yielding_for_agv)
        self.assertIsNone(eff["agv_cmd"])
        self.assertIsNone(eff["nav_status"])

    def test_gap_timeout_stop_is_stopped_and_off_line_until_recovered(self):
        # Real AGV_Ver2 lost-line halt state (main.cpp:199): GAP_TIMEOUT_STOP must report moving=False
        # and off_line=True, pause AMR-01 without sending redundant STOP, and auto-resume once cleared.
        self._amr_at_agv_xy(0.728, 1.40)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        self._agv_at("DE_DO_3", state="RUNNING_FAST", target_station="DE_DO_1", x=1.20, y=0.812)
        code, _, _ = self.fc.dispatch_amr_command("goto_station", "DE_DO_3")
        self.assertEqual(code, 200)
        cmd1 = self.nav.claim_pending()
        self.nav.set_status(cmd1["id"], {"state": "NAVIGATING"})

        _, eff1 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "GAP_TIMEOUT_STOP",
            "station": "DE_DO_3",
            "target_station": "DE_DO_1",
            "x": 0.90,
            "y": 0.85,
        })
        st = self.fc.get_state()
        self.assertTrue(st["agv"]["off_line"])
        self.assertFalse(st["agv"]["moving"])
        self.assertEqual(st["alert_level"], "danger")
        self.assertTrue(self.fc.yielding_for_agv)
        self.assertIsNotNone(eff1["nav_status"])
        self.assertIsNone(eff1["agv_cmd"])  # already stopped by firmware

        cancel_cmd = self.nav.claim_pending()
        self.nav.set_status(cancel_cmd["id"], {"state": "CANCELLED"})
        q_code, q_body, q_nav = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(q_code, 200)
        self.assertEqual(q_body["status"], "queued_conflict")
        self.assertIsNone(q_nav)
        self.assertFalse(self.fc.yielding_for_agv)

        _, eff_recover = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "AT_STATION",
            "station": "DE_DO_3",
            "target_station": "",
            "x": AGV_CANONICAL_STATIONS["DE_DO_3"][0],
            "y": AGV_CANONICAL_STATIONS["DE_DO_3"][1],
        })
        self.assertFalse(self.fc.get_agv_summary()["off_line"])
        self.assertIsNone(self.fc.queued_amr_command)
        self.assertIsNotNone(eff_recover["nav_status"])
        self.assertEqual(self.fc.get_amr_summary()["target_station"], "HOME")

    def test_sustained_or_drifted_dead_reckoning_triggers_one_shot_stop_without_ping_pong(self):
        # Sustained (>= 3.5 s) or physically off-track (> 0.35 m from full track) DEAD_RECKONING_BRIDGE
        # must pause AMR-01 and send one-shot STOP without arming proximity auto-resume ping-pong.
        self._amr_at_agv_xy(0.18, 0.24)  # clear of line
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        self._agv_at("DE_DO_3", state="RUNNING_FAST", target_station="DE_DO_1", x=1.20, y=0.812)
        self.fc.dispatch_amr_command("goto_station", "DE_DO_2")
        cmd1 = self.nav.claim_pending()
        self.nav.set_status(cmd1["id"], {"state": "NAVIGATING"})

        # LINE-01 running on the outer perimeter (DE_DO_3 -> DE_DO_1 at x=1.455, y=1.25) briefly
        # entering DEAD_RECKONING_BRIDGE is ON the WAREHOUSE_ROUNDED_1455_1625 track -> NOT off_line!
        _, eff_outer = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "DEAD_RECKONING_BRIDGE",
            "station": "DE_DO_3",
            "target_station": "DE_DO_1",
            "x": 1.455,
            "y": 1.25,
        })
        self.assertFalse(self.fc.get_agv_summary()["off_line"])
        self.assertIsNone(eff_outer["agv_cmd"])

        # LINE-01 drifted off arena (1.85, 1.85) -> off_line=True and pauses AMR-01
        self.fc._agv_dr_since = 0.0
        _, eff1 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "DEAD_RECKONING_BRIDGE",
            "station": "DE_DO_3",
            "target_station": "DE_DO_1",
            "x": 1.85,
            "y": 1.85,
        })
        self.assertTrue(self.fc.get_agv_summary()["off_line"])
        self.assertTrue(self.fc.yielding_for_agv)
        # If drifted into 0.72 m of AMR (inner quadrant off both '+' and outer loop): one-shot STOP
        self._amr_at_agv_xy(1.10, 1.20)
        _, eff2 = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "DEAD_RECKONING_BRIDGE",
            "station": "DE_DO_3",
            "target_station": "DE_DO_1",
            "x": 1.09,
            "y": 1.22,
        })
        self.assertTrue(self.fc.get_agv_summary()["off_line"])
        self.assertIsNotNone(eff2["agv_cmd"])
        self.assertEqual(eff2["agv_cmd"]["cmd"], "STOP")
        self.assertEqual(self.fc._agv_proximity_stopped_at, 0.0)  # must NOT auto-restart an off-track AGV!

    def test_agv_corridor_matches_outer_perimeter_for_adjacent_outer_stations(self):
        from app.services import fleet_routing as fr
        from app.services.fleet_coordinator import amr_to_map_coords

        c = AGV_CANONICAL_STATIONS["CENTER"]
        # Adjacent outer stations follow the 1.467 m outer perimeter corner (generated_map_config.h)
        self.assertEqual(
            fr.agv_corridor(AGV_CANONICAL_STATIONS["DE_DO_3"], AGV_CANONICAL_STATIONS["DE_DO_1"], c),
            [(1.455, 0.812), (1.455, 1.625), (0.728, 1.625)],
        )
        # Post-corner telemetry on top wall goes straight to DE_DO_1 (never back to the corner)
        self.assertEqual(
            fr.agv_corridor((1.10, 1.625), AGV_CANONICAL_STATIONS["DE_DO_1"], c),
            [(1.10, 1.625), (0.728, 1.625)],
        )
        # Opposite outer stations still cross straight through CENTER
        self.assertEqual(
            fr.agv_corridor(AGV_CANONICAL_STATIONS["HOME"], AGV_CANONICAL_STATIONS["DE_DO_1"], c),
            [(0.728, 0.0), c, (0.728, 1.625)],
        )
        # Bài 5: LINE-01 drives top-right outer perimeter DE_DO_3->DE_DO_1; AMR-01 at DE_DO_1->DE_DO_3
        # must stay clear of VIA_DE1_DE3 (outer corner) and use the wide-open interior instead.
        amr_d1 = amr_to_map_coords(AMR_STATION_COORDS["DE_DO_1"]["x"], AMR_STATION_COORDS["DE_DO_1"]["y"])[:2]
        goal_d3 = amr_to_map_coords(AMR_STATION_COORDS["DE_DO_3"]["x"], AMR_STATION_COORDS["DE_DO_3"]["y"])[:2]
        corr = fr.agv_corridor(AGV_CANONICAL_STATIONS["DE_DO_3"], AGV_CANONICAL_STATIONS["DE_DO_1"], c)
        plan = fr.plan_amr_route(amr_d1, "DE_DO_3", goal_d3, corr)
        self.assertTrue(plan["legs"], plan)
        self.assertNotIn("VIA_DE1_DE3", [code for code, _ in plan["legs"]])

    def test_outer_curve_early_brake_stops_agv_before_corner_and_resumes_cleanly(self):
        # Defense-in-depth when LINE-01 is ALREADY moving on an outer curve DE_DO_3 -> DE_DO_1
        # while AMR-01 is still on DE_DO_1 (agv 0.73, 1.49): brakes <= 1.05 m before the corner arc,
        # holds while AMR is in-lane, and resumes cleanly once AMR clears >= 0.45 m off y=1.625.
        self._amr_at_agv_xy(0.73, 1.49)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("DE_DO_3", state="AT_STATION", target_station="", x=1.455, y=0.812)
        self.fc.agv_target_station = "DE_DO_1"

        _, eff_stop = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "RUNNING_FAST",
            "station": "DE_DO_3",
            "target_station": "DE_DO_1",
            "x": 1.455,
            "y": 0.98,
        })
        self.assertIsNotNone(eff_stop["agv_cmd"])
        self.assertEqual(eff_stop["agv_cmd"]["cmd"], "STOP")
        self.assertIn("lane_ahead_curve_stop", eff_stop["agv_cmd"]["reason"])
        self.assertFalse(self.fc.yielding_for_agv)

        # LINE-01 stops at (1.455, 1.08); while AMR is still on DE_DO_1 (y=1.45), LINE-01 stays stopped
        self._amr_at_agv_xy(0.73, 1.45)
        _, eff_hold = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "STOPPED",
            "station": "DE_DO_3",
            "target_station": "",
            "x": 1.455,
            "y": 1.08,
        })
        self.assertIsNone(eff_hold["agv_cmd"])

        # Once AMR clears the top edge (>= 0.45 m from y=1.625 -> y=1.15), LINE-01 resumes immediately
        self._amr_at_agv_xy(0.72, 1.15)
        _, eff_resume = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "STOPPED",
            "station": "DE_DO_3",
            "target_station": "",
            "x": 1.455,
            "y": 1.08,
        })
        self.assertIsNotNone(eff_resume["agv_cmd"])
        self.assertEqual(eff_resume["agv_cmd"]["cmd"], "GO_TO:DE_DO_1")

    def test_swap_holds_parked_agv_at_station_until_amr_clears_lane_then_runs_nonstop(self):
        # Architectural fix for Bài 3 & Bài 5: when LINE-01 is parked at its start station and
        # AMR-01 is still on LINE-01's destination (DE_DO_1), release AMR-01 at t=0 and hold
        # LINE-01 at its start station until AMR-01 steps >= 0.45 m clear, avoiding mid-leg STOP.
        self._amr_at_agv_xy(0.73, 1.60)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("DE_DO_3", state="AT_STATION", target_station="", x=1.455, y=0.812)

        self.fc.dispatch_amr_command("goto_station", "DE_DO_3")
        code, body = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "success")
        self.assertTrue(body.get("queued"))
        self.assertIsNone(body.get("command"))
        self.assertIsNotNone(body.get("amr_nav_status"))
        self.assertIsNotNone(self.fc.queued_agv_command)

        # While AMR is still reversing/spinning on DE_DO_1 (y=1.48), LINE-01 stays calmly at DE_DO_3
        self._amr_at_agv_xy(0.73, 1.48)
        eff_wait = self.fc.on_amr_ros_update()
        self.assertIsNone(eff_wait["agv_cmd"])
        self.assertIsNotNone(self.fc.queued_agv_command)

        # The instant AMR clears >= 0.42 m below top edge (y=1.19), LINE-01 launches non-stop
        self._amr_at_agv_xy(0.72, 1.19)
        eff_go = self.fc.on_amr_ros_update()
        self.assertIsNone(self.fc.queued_agv_command)
        self.assertIsNotNone(eff_go["agv_cmd"])
        self.assertEqual(eff_go["agv_cmd"]["cmd"], "GO_TO:DE_DO_1")
        self.assertEqual(eff_go["agv_cmd"]["reason"], "lane_clear_release")

    def test_long_straight_swap_parallel_headstart_releases_agv_at_025m_while_amr_exits(self):
        # Bài 1 / Bài 3 UX + parallel fix: on a long straight '+' swap (HOME <-> DE_DO_1, dist >= 1.15 m),
        # LINE-01 holds at HOME while AMR spins on DE_DO_1, then launches immediately once AMR steps
        # >= 0.25 m off the tape and is actively translating away (no awkward extra wait).
        self._amr_at_agv_xy(0.79, 1.59)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("HOME", state="AT_STATION", target_station="", x=0.728, y=0.0)

        self.fc.dispatch_amr_command("goto_station", "HOME")
        code, body = self.fc.dispatch_agv_command("go_to", "DE_DO_1")
        self.assertEqual(code, 200)
        self.assertTrue(body.get("queued"))
        cmd = self.nav.claim_pending()
        self.assertIsNotNone(cmd)
        self.nav.set_status(cmd["id"], {"state": "NAVIGATING"})

        # While still spinning on DE_DO_1 (dx=0.07 m, v=0.0), LINE-01 stays held at HOME
        eff_spin = self.fc.on_amr_ros_update()
        self.assertIsNone(eff_spin["agv_cmd"])
        self.assertIsNotNone(self.fc.queued_agv_command)

        # Once AMR steps >= 0.30 m off the tape (x=1.04, y=1.52) and cruises forward toward VIA_DE1_DE3,
        # LINE-01 immediately launches in parallel (and AMR's VIA leg is NOT cancelled)
        self._amr_at_agv_xy(1.04, 1.52)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.14))
        eff_go = self.fc.on_amr_ros_update()
        self.assertIsNone(self.fc.queued_agv_command)
        self.assertIsNotNone(eff_go["agv_cmd"])
        self.assertEqual(eff_go["agv_cmd"]["cmd"], "GO_TO:DE_DO_1")
        self.assertEqual(eff_go["agv_cmd"]["reason"], "lane_clear_release")
        self.assertFalse(self.nav.get_status()["cancel_requested"])

    def test_outer_corner_odometry_lag_never_hallucinates_center_corridor(self):
        # Regression for Bài 5 real-hardware outer-corner odometry lag: while rounding the top-right
        # R=0.17 m corner on DE_DO_3 -> DE_DO_1, dead-reckoning lag can report LINE-01 inside the
        # top-right quadrant at (1.113, 1.369) (> 0.22 m from both walls). agv_corridor MUST stay
        # on the outer top-right perimeter and NEVER fall through to CENTER (0.728, 0.812), which
        # would false-brake LINE-01 mid-leg at s=1.31 m past AGV_Ver2's 0.35 m resume limit.
        from app.services import fleet_routing as fr
        from app.services.fleet_coordinator import amr_to_map_coords

        c = AGV_CANONICAL_STATIONS["CENTER"]
        # Past 45-deg corner diagonal -> direct outer-wall finish to DE_DO_1
        corr_late = fr.agv_corridor((1.113, 1.369), AGV_CANONICAL_STATIONS["DE_DO_1"], c)
        self.assertEqual(corr_late, [(1.113, 1.369), AGV_CANONICAL_STATIONS["DE_DO_1"]])
        self.assertNotIn(c, corr_late)
        # Before 45-deg corner diagonal -> outer corner polyline (1.455, 1.625)
        corr_early = fr.agv_corridor((1.30, 1.35), AGV_CANONICAL_STATIONS["DE_DO_1"], c)
        self.assertEqual(corr_early, [(1.30, 1.35), (1.455, 1.625), AGV_CANONICAL_STATIONS["DE_DO_1"]])
        self.assertNotIn(c, corr_early)
        # Symmetric horizontal target (DE_DO_1 -> DE_DO_3) with corner lag
        corr_horiz = fr.agv_corridor((1.22, 1.25), AGV_CANONICAL_STATIONS["DE_DO_3"], c)
        self.assertNotIn(c, corr_horiz)
        # Inner '+' horizontal arm (midway DE_DO_2 -> CENTER -> DE_DO_1) MUST still route via CENTER
        corr_inner = fr.agv_corridor((0.40, 0.812), AGV_CANONICAL_STATIONS["DE_DO_1"], c)
        self.assertEqual(corr_inner, [(0.40, 0.812), c, AGV_CANONICAL_STATIONS["DE_DO_1"]])

    def test_safe_corner_pocket_does_not_creep_inward_to_short_hold_point(self):
        # Regression for Bài 3 / Bài 5 smoothness: when AMR-01 is already safely clear at VIA_DE1_DE3
        # (1.275, 1.385, 0.547 m from x=0.728) while LINE-01 is still near HOME (y=0.44), plan_amr_route
        # must stay put (hold=True, legs=[]) instead of creeping 19 cm closer to the line at (1.21, 1.20)
        # only to get cancelled 0.5 s later.
        from app.services import fleet_routing as fr
        from app.services.fleet_coordinator import amr_to_map_coords

        c = AGV_CANONICAL_STATIONS["CENTER"]
        corr = fr.agv_corridor((0.728, 0.44), AGV_CANONICAL_STATIONS["DE_DO_1"], c)
        home_xy = amr_to_map_coords(AMR_STATION_COORDS["HOME"]["x"], AMR_STATION_COORDS["HOME"]["y"])[:2]
        plan = fr.plan_amr_route(fr.POCKETS["VIA_DE1_DE3"], "HOME", home_xy, corr)
        self.assertTrue(plan["hold"])
        self.assertEqual(plan["legs"], [])

    def test_post_cancel_replans_from_actual_pose_before_dispatching_next_leg(self):
        # Regression: if AMR-01 advances 18 cm during cancel latency (e.g. reaches VIA_DE1_DE3
        # while a cancel was pending), _update_route must re-plan from its actual current pose
        # instead of dispatching a stale direct HOME leg that passes < 0.36 m from parked DE_DO_3.
        self._agv_at("DE_DO_3", state="AT_STATION", target_station="", x=1.455, y=0.812)
        self._amr_at_agv_xy(1.10, 1.46)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        # Seed a pending post-cancel route planned earlier at (1.10, 1.46) pointing straight to HOME
        self.fc.amr_route = {
            "goal": "HOME",
            "legs": [{"code": "HOME", "x": 0.796, "y": 0.005}],
            "hold": False,
            "sig": ("DE_DO_3", "", False),
            "active_code": None,
            "active_command_id": None,
            "cancel_sent": True,
        }
        # By the time Nav2 finishes cancelling/succeeding the old leg, AMR actually sits at (1.28, 1.38)
        self._amr_at_agv_xy(1.28, 1.38)
        eff = self.fc.on_amr_ros_update()
        self.assertIsNotNone(eff["nav_status"])
        # Must NOT go straight to HOME (which cuts 0.358 m past DE_DO_3); must detour safely!
        self.assertNotEqual(self.fc.amr_route["active_code"], "HOME")

    def test_bypass_corridor_lateral_wobble_never_false_brakes_agv_or_bounces_amr_backwards(self):
        # Exact regression for 2026-12-17 02:37:58 Bài 3: AMR-01 driving south along the right
        # bypass corridor toward VIA_HOME_DE3 (1.275, 0.24) wobbles left to (1.19, 1.32) while
        # LINE-01 on CENTER->DE_DO_1 reports +6 cm optical wobble at (0.787, 1.05).
        # LINE-01 must NOT receive a false mid-leg STOP and AMR-01 must NOT be cancelled backwards
        # to VIA_DE1_DE3.
        self._agv_at("HOME", state="RUNNING_FAST", target_station="DE_DO_1", x=0.728, y=0.55)
        self._amr_at_agv_xy(1.275, 1.385)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.18))
        code, body, nav = self.fc.dispatch_amr_command("goto_station", "HOME")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "success")
        cmd = self.nav.claim_pending()
        self.assertIsNotNone(cmd)
        initial_code = self.fc.amr_route["active_code"]
        self.assertEqual(initial_code, "VIA_HOME_DE3")
        self.nav.set_status(cmd["id"], {"state": "NAVIGATING"})

        # Now AMR wobbles slightly left to (1.19, 1.32) while LINE-01 crosses CENTER with +6 cm drift
        self._amr_at_agv_xy(1.19, 1.32)
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "RUNNING_FAST", "station": "CENTER",
            "target_station": "DE_DO_1", "x": 0.787, "y": 1.05,
        })
        self.assertIsNone(eff["agv_cmd"])  # NO false mid-leg brake!
        self.assertIsNone(eff["nav_status"])  # NO backwards cancel to VIA_DE1_DE3!
        self.assertEqual(self.fc.amr_route["active_code"], initial_code)
        self.assertFalse(self.nav.get_status()["cancel_requested"])

    def test_side_by_side_resume_does_not_ping_pong_stop_at_05s(self):
        # Regression for 2026-12-17 02:20 Bài 3 ping-pong: after _maybe_resume_agv resumes LINE-01
        # at 0.30 m with AMR parked safely BESIDE the line (not in lane ahead), imminent_contact
        # must NOT immediately slam STOP again 0.5 s later during the 2.5 s resume grace window.
        self._amr_at_agv_xy(1.24, 1.35)  # beside x=0.728
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("CENTER", state="STOPPED", target_station="", x=0.94, y=1.35)
        # Simulate LINE-01 stopped at dist=0.30 m for >= 2.5 s (not in lane ahead: x=0.94 -> DE_DO_1)
        now = time.time()
        self.fc._agv_proximity_stopped_at = now - 3.0
        self.fc._agv_resume_station = "DE_DO_1"
        self.fc.yielding_for_agv = True
        self.fc.yield_resume_station = "HOME"

        _, eff_res = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "STOPPED", "station": "CENTER",
            "target_station": "", "x": 0.94, "y": 1.35,
        })
        self.assertIsNotNone(eff_res["agv_cmd"])
        self.assertEqual(eff_res["agv_cmd"]["cmd"], "GO_TO:DE_DO_1")

        # 0.6 s later LINE-01 begins moving/turning at dist=0.295 m (> 0.28 m) -> MUST NOT re-stop!
        self.fc._last_agv_stop_ts = time.time() - 0.6
        self.fc._last_agv_resume_ts = time.time() - 0.6
        self.fc._dist_history = [(time.time() - 0.4, 0.33)]
        _, eff_move = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "TURNING_STATION", "station": "CENTER",
            "target_station": "DE_DO_1", "x": 0.945, "y": 1.35,
        })
        self.assertIsNone(eff_move["agv_cmd"])

        # True imminent contact <= 0.28 m closing MUST still brake immediately even during grace!
        self.fc._dist_history = [(time.time() - 0.4, 0.31)]
        _, eff_contact = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "RUNNING_FAST", "station": "CENTER",
            "target_station": "DE_DO_1", "x": 0.97, "y": 1.35,  # dist = 0.27 m <= 0.28 m
        })
        self.assertIsNotNone(eff_contact["agv_cmd"])
        self.assertEqual(eff_contact["agv_cmd"]["cmd"], "STOP")

    def test_straight_cross_keeps_072m_lane_brake_not_105m_curve_brake(self):
        # Straight '+' cross (HOME -> DE_DO_1) at dist = 0.85 m must NOT brake early at 1.05 m.
        self._amr_at_agv_xy(0.728, 1.60)
        self.ros.set_amr_telemetry(_make_hw_telemetry(linear_mps=0.0))
        self._agv_at("HOME", state="RUNNING_FAST", target_station="DE_DO_1", x=0.728, y=0.60)
        _, eff = self.fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "RUNNING_FAST",
            "station": "HOME",
            "target_station": "DE_DO_1",
            "x": 0.728,
            "y": 0.75,  # dist = 0.85 m (> 0.72 m, <= 0.98 m)
        })
        self.assertIsNone(eff["agv_cmd"])


if __name__ == "__main__":
    unittest.main()
