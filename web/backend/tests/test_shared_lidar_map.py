"""Unit & integration tests for Shared LiDAR Static Obstacle Map (AMR-01 -> LINE-01 AGV detour)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from fastapi.testclient import TestClient

from app.main import app
from app.services.fleet_coordinator import (
    AGV_CANONICAL_STATIONS,
    AMR_STATION_COORDS,
    FleetCoordinator,
    agv_to_amr_map_coords,
    fleet_coordinator,
)
from app.services.navigation import NavigationState
from app.services.ros_state import RosState, ros_state
from app.services.shared_lidar_map import SharedLidarObstacleMap


def _cluster_around(x: float, y: float) -> list[tuple[float, float]]:
    return [(x - 0.03, y), (x, y), (x + 0.03, y), (x, y + 0.03), (x, y - 0.03)]


class SharedLidarMapTests(unittest.TestCase):
    def setUp(self):
        fleet_coordinator.reset()
        self._orig_ros_heartbeat = ros_state._last_heartbeat_monotonic
        self._orig_ros_pose = ros_state._pose
        self._orig_ros_scan = ros_state._scan_points

    def tearDown(self):
        fleet_coordinator.reset()
        ros_state._last_heartbeat_monotonic = self._orig_ros_heartbeat
        ros_state._pose = self._orig_ros_pose
        ros_state._scan_points = self._orig_ros_scan

    def test_requires_3_consecutive_scans_to_confirm_static_obstacle(self):
        smap = SharedLidarObstacleMap()
        pts = _cluster_around(0.728, 0.40)  # mid-segment HOME-CENTER
        # 1st and 2nd scans: transient -> must NOT block yet
        self.assertFalse(smap.ingest_lidar_points_agv_frame(pts, amr_xy=(0.18, 0.24), now=1.0))
        self.assertEqual(smap.get_blocked_edges(), set())
        self.assertFalse(smap.ingest_lidar_points_agv_frame(pts, amr_xy=(0.18, 0.24), now=1.3))
        self.assertEqual(smap.get_blocked_edges(), set())
        # 3rd consecutive scan -> confirmed static obstacle!
        self.assertTrue(smap.ingest_lidar_points_agv_frame(pts, amr_xy=(0.18, 0.24), now=1.6))
        self.assertEqual(smap.get_blocked_edges(), {"HOME-CENTER"})

    def test_excludes_robot_bodies_and_exterior_arena_walls(self):
        smap = SharedLidarObstacleMap()
        # Points right on AMR-01 at CENTER, LINE-01 at HOME-CENTER, and exterior walls
        amr_xy = (0.728, 0.812)
        agv_xy = (0.728, 0.40)
        pts = (
            _cluster_around(*amr_xy)
            + _cluster_around(*agv_xy)
            + [(-0.15, 0.812), (-0.12, 0.80), (-0.10, 0.82), (1.60, 0.812), (1.58, 0.82), (1.62, 0.80)]
        )
        for i in range(5):
            smap.ingest_lidar_points_agv_frame(pts, amr_xy=amr_xy, agv_xy=agv_xy, now=10.0 + i * 0.3)
        self.assertEqual(smap.get_blocked_edges(), set())

    def test_dijkstra_detours_around_center_and_outer_edges(self):
        smap = SharedLidarObstacleMap()
        # Obstacle right at CENTER blocks all 4 '+' arms
        pts_center = _cluster_around(0.728, 0.812)
        for i in range(3):
            smap.ingest_lidar_points_agv_frame(pts_center, amr_xy=(0.18, 0.24), now=20.0 + i * 0.3)
        self.assertEqual(
            smap.get_blocked_edges(),
            {"HOME-CENTER", "CENTER-DE_DO_1", "DE_DO_2-CENTER", "CENTER-DE_DO_3"},
        )

        # HOME -> DE_DO_1 must detour around the outer perimeter (via DE_DO_2 or DE_DO_3)
        plan = smap.plan_agv_route("HOME", "DE_DO_1")
        self.assertTrue(plan["reachable"])
        self.assertTrue(plan["detoured"])
        self.assertIn(plan["path"], (["HOME", "DE_DO_2", "DE_DO_1"], ["HOME", "DE_DO_3", "DE_DO_1"]))
        self.assertEqual(len(plan["waypoints"]), 2)
        self.assertEqual(plan["waypoints"][-1], "DE_DO_1")

        # If DE_DO_2 side is also blocked, must pick DE_DO_3 side
        smap.set_manual_edge_block("HOME-DE_DO_2", True)
        plan2 = smap.plan_agv_route("HOME", "DE_DO_1")
        self.assertTrue(plan2["reachable"])
        self.assertEqual(plan2["path"], ["HOME", "DE_DO_3", "DE_DO_1"])

        # Clear and block outer edge HOME-DE_DO_2 -> HOME -> DE_DO_2 detours through CENTER
        smap.clear_obstacles()
        smap.set_manual_edge_block("HOME-DE_DO_2", True)
        plan3 = smap.plan_agv_route("HOME", "DE_DO_2")
        self.assertTrue(plan3["reachable"])
        self.assertTrue(plan3["detoured"])
        self.assertEqual(plan3["path"], ["HOME", "CENTER", "DE_DO_2"])

        # Block all outgoing edges from HOME -> unreachable
        smap.set_manual_edge_block("HOME-CENTER", True)
        smap.set_manual_edge_block("DE_DO_3-HOME", True)
        plan4 = smap.plan_agv_route("HOME", "DE_DO_1")
        self.assertFalse(plan4["reachable"])

    def test_auto_clears_obstacle_after_5_clear_in_range_scans(self):
        smap = SharedLidarObstacleMap()
        pts = _cluster_around(0.728, 0.40)
        amr_xy = (0.18, 0.24)
        for i in range(3):
            smap.ingest_lidar_points_agv_frame(pts, amr_xy=amr_xy, now=1.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

        # Realistic clear scan: rays pass through former obstacle (0.728, 0.40) to far arena walls
        clear_wall_scan = [
            (1.52, 0.62), (1.52, 0.65), (1.52, 0.60),
            (1.52, 0.80), (1.52, 1.20), (-0.08, 0.50), (0.70, 1.70),
        ]
        for i in range(4):
            smap.ingest_lidar_points_agv_frame(clear_wall_scan, amr_xy=amr_xy, now=5.0 + i * 0.3)
            self.assertIn("HOME-CENTER", smap.get_blocked_edges())
        changed = smap.ingest_lidar_points_agv_frame(clear_wall_scan, amr_xy=amr_xy, now=6.5)
        self.assertTrue(changed)
        self.assertNotIn("HOME-CENTER", smap.get_blocked_edges())

    def test_empty_dropout_scans_never_clear_remembered_obstacles(self):
        smap = SharedLidarObstacleMap()
        amr_xy = (0.18, 0.24)
        for i in range(3):
            smap.ingest_lidar_points_agv_frame(_cluster_around(0.728, 0.40), amr_xy=amr_xy, now=1.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

        # 10 consecutive empty scans (LD14 USB dropout) must NEVER clear the obstacle
        for i in range(10):
            smap.ingest_lidar_points_agv_frame([], amr_xy=amr_xy, now=5.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

    def test_agv_exclusion_disk_near_obstacle_never_clears_blocked_edge(self):
        smap = SharedLidarObstacleMap()
        amr_xy = (0.18, 0.24)
        obstacle_xy = (0.728, 0.40)
        for i in range(3):
            smap.ingest_lidar_points_agv_frame(_cluster_around(*obstacle_xy), amr_xy=amr_xy, now=1.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

        # LINE-01 approaches within <= 0.28 m of obstacle -> exclusion radius suppresses obstacle points,
        # yet clear rays behind must NOT erase the obstacle while AGV is masking that edge.
        agv_near = (0.728, 0.22)
        clear_wall_scan = [
            (1.52, 0.62), (1.52, 0.65), (1.52, 0.60),
            (1.52, 0.80), (1.52, 1.20), (-0.08, 0.50),
        ] + _cluster_around(*obstacle_xy)
        for i in range(8):
            smap.ingest_lidar_points_agv_frame(clear_wall_scan, amr_xy=amr_xy, agv_xy=agv_near, now=5.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

    def test_occluded_sector_never_clears_remembered_obstacle(self):
        smap = SharedLidarObstacleMap()
        amr_xy = (0.18, 0.24)
        for i in range(3):
            smap.ingest_lidar_points_agv_frame(_cluster_around(0.728, 0.40), amr_xy=amr_xy, now=1.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

        # Only returns in opposite sectors (behind AMR) + closer occluder at 0.30 m -> no ray past (0.728, 0.40)
        occluded_scan = [
            (0.42, 0.31), (0.43, 0.32), (-0.08, 0.20), (-0.08, 0.40), (0.10, -0.05), (0.15, 1.70),
        ]
        for i in range(8):
            smap.ingest_lidar_points_agv_frame(occluded_scan, amr_xy=amr_xy, now=5.0 + i * 0.3)
        self.assertIn("HOME-CENTER", smap.get_blocked_edges())

    def test_narrow_3cm_pole_occluder_on_line_of_sight_never_false_clears(self):
        """Regression for 360-deg ray-cast probe with thin r=3cm, 8cm, 15cm occluders."""
        import math

        amr_xy = (0.18, 0.24)
        obstacle_xy = (0.728, 0.812)  # CENTER
        # Midpoint along line of sight from AMR to CENTER (~0.40 m from AMR)
        occ_xy = (0.454, 0.526)
        wall_r = 2.0

        for occ_radius in (0.03, 0.08, 0.15):
            with self.subTest(occ_radius_m=occ_radius):
                smap = SharedLidarObstacleMap()
                for i in range(3):
                    smap.ingest_lidar_points_agv_frame(_cluster_around(*obstacle_xy), amr_xy=amr_xy, now=1.0 + i * 0.3)
                self.assertIn("HOME-CENTER", smap.get_blocked_edges())

                # Full 360-deg 1-deg ray-cast where pole at occ_xy shadows CENTER (so CENTER returns 0 hits),
                # while rays right next to the pole pass through to the far arena wall!
                raycast_pts = []
                for deg in range(360):
                    rad = math.radians(deg)
                    dx, dy = math.cos(rad), math.sin(rad)
                    # Ray-circle intersection with occluder pole
                    fx, fy = amr_xy[0] - occ_xy[0], amr_xy[1] - occ_xy[1]
                    b = 2.0 * (fx * dx + fy * dy)
                    c = fx * fx + fy * fy - occ_radius * occ_radius
                    disc = b * b - 4.0 * c
                    hit_r = wall_r
                    if disc >= 0.0:
                        t = (-b - math.sqrt(disc)) / 2.0
                        if t > 0.05:
                            hit_r = min(hit_r, t)
                    raycast_pts.append((amr_xy[0] + hit_r * dx, amr_xy[1] + hit_r * dy))

                for i in range(8):
                    smap.ingest_lidar_points_agv_frame(raycast_pts, amr_xy=amr_xy, now=5.0 + i * 0.3)
                self.assertIn(
                    "HOME-CENTER",
                    smap.get_blocked_edges(),
                    f"Occluder r={occ_radius} m caused false-clear!",
                )

    def test_fleet_coordinator_chains_agv_detour_hops_end_to_end(self):
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = RosState()
        ros.set_status({"bridge_online": True, "nav2_online": True, "lidar_online": True, "nearest_obstacle_m": 1.2})
        # AMR-01 parked at HOME_STANDBY (out of the way)
        ros.set_pose({"x": 0.35, "y": 0.60, "yaw": 0.0, "robot_id": 1})
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)

        # LINE-01 at HOME
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "IDLE", "station": "HOME",
            "x": 0.728, "y": 0.0,
        })

        # AMR-01 scans a static box at CENTER (converted to ROS map coords as web_bridge sends)
        ros_pts = []
        for ax, ay in _cluster_around(0.728, 0.812):
            rx, ry, _ = agv_to_amr_map_coords(ax, ay)
            ros_pts.append([rx, ry])
        for _ in range(3):
            fc.ingest_lidar_scan_points(ros_pts)
        self.assertIn("HOME-CENTER", fc.shared_map.get_blocked_edges())

        # Dispatch LINE-01: HOME -> DE_DO_1 -> coordinator automatically sends hop 1 (DE_DO_2 or DE_DO_3)
        code, body = fc.dispatch_agv_command("go_to", station="DE_DO_1")
        self.assertEqual(code, 200)
        self.assertEqual(body["status"], "success")
        self.assertTrue(body.get("detoured"))
        hop1 = body["command"]["station"]
        self.assertIn(hop1, ("DE_DO_2", "DE_DO_3"))
        self.assertEqual(body["command"]["cmd"], f"GO_TO:{hop1}")
        self.assertEqual(fc.agv_detour_route["goal"], "DE_DO_1")

        # LINE-01 arrives at hop 1 -> coordinator automatically dispatches hop 2 (GO_TO:DE_DO_1)
        hx, hy = AGV_CANONICAL_STATIONS[hop1]
        _, eff = fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": hop1,
            "target_station": hop1, "x": hx, "y": hy, "ack_cmd_id": body["command"]["cmd_id"],
        })
        hop2_cmd = eff.get("agv_cmd")
        self.assertIsNotNone(hop2_cmd)
        self.assertEqual(hop2_cmd["cmd"], "GO_TO:DE_DO_1")

        # LINE-01 arrives at DE_DO_1 -> detour route completes and clears
        dx, dy = AGV_CANONICAL_STATIONS["DE_DO_1"]
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "AT_STATION", "station": "DE_DO_1",
            "target_station": "DE_DO_1", "x": dx, "y": dy, "ack_cmd_id": hop2_cmd["cmd_id"],
        })
        self.assertIsNone(fc.agv_detour_route)

    def test_rest_api_scan_points_and_shared_map_endpoints(self):
        client = TestClient(app)
        ros_state.set_status({"bridge_online": True, "nav2_online": True, "lidar_online": True, "nearest_obstacle_m": 1.2})
        ros_state.set_pose({"x": AMR_STATION_COORDS["DE_DO_3"]["x"], "y": AMR_STATION_COORDS["DE_DO_3"]["y"], "yaw": 0.0, "robot_id": 1})

        # Send 3 ROS scan-points frames showing static obstacle on HOME-CENTER
        ros_pts = []
        for ax, ay in _cluster_around(0.728, 0.40):
            rx, ry, _ = agv_to_amr_map_coords(ax, ay)
            ros_pts.append([rx, ry])
        for _ in range(3):
            r = client.post("/api/ros/scan-points", json={"frame_id": "map", "points": ros_pts})
            self.assertEqual(r.status_code, 200)

        snap = client.get("/api/fleet/shared-map").json()
        self.assertTrue(snap["enabled"])
        self.assertIn("HOME-CENTER", snap["blocked_edge_ids"])

        # Clear obstacles via config endpoint
        cleared = client.post("/api/fleet/shared-map/config", json={"clear": True}).json()
        self.assertEqual(cleared["blocked_edge_ids"], [])

        # Toggle manual CENTER block & disable
        blocked = client.post("/api/fleet/shared-map/config", json={"block_center": True}).json()
        self.assertEqual(blocked["blocked_count"], 4)
        disabled = client.post("/api/fleet/shared-map/config", json={"enabled": False}).json()
        self.assertFalse(disabled["enabled"])
        self.assertEqual(disabled["blocked_count"], 0)


if __name__ == "__main__":
    unittest.main()
