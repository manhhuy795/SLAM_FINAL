"""Reproducible adversarial simulator for the 2-robot FleetCoordinator (AMR-01 <-> LINE-01).

Exercises the REAL ``FleetCoordinator``, ``fleet_routing``, and ``NavigationState`` across:
  1. Moving-AGV matrix: all distinct station pairs (AMR src->dst, AGV src->dst) across 3 physical
     profiles (v_agv = 0.12 / 0.28 / 0.35 m/s, braking coast = 0.14-0.18 m, bridge cancel delay =
     0.3-1.0 s, Nav2 startup delay = 0.8 s, +-1 cm pose jitter).
  2. Parked-AGV bypass matrix: all 60 valid cases (5×4×3 distinct station triples) where LINE-01
     is parked on a station while AMR-01 navigates between two other stations.

Usage:
    py -3.11 scripts/simulate_fleet_adversarial.py
    py -3.11 scripts/simulate_fleet_adversarial.py --json-out sim_summary.json
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
BACKEND_DIR = REPO_ROOT / "web" / "backend"
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from app.services import fleet_coordinator as fc_mod
from app.services import navigation as nav_mod
from app.services.fleet_coordinator import (
    AGV_CANONICAL_STATIONS,
    AMR_STATION_COORDS,
    FleetCoordinator,
    agv_to_amr_map_coords,
    amr_to_map_coords,
)
from app.services.fleet_routing import agv_corridor
from app.services.navigation import NavigationState
from app.services.ros_state import RosState

STATIONS = ("HOME", "CENTER", "DE_DO_1", "DE_DO_2", "DE_DO_3")
PROFILES = (
    {"name": "slow_0.12", "v_agv": 0.12, "coast_m": 0.14, "cancel_delay_s": 0.3},
    {"name": "nom_0.28", "v_agv": 0.28, "coast_m": 0.16, "cancel_delay_s": 0.6},
    {"name": "fast_0.35", "v_agv": 0.35, "coast_m": 0.18, "cancel_delay_s": 1.0},
)
CONTACT_HEADON_M = 0.36
CONTACT_SIDE_M = 0.28


def _polyline_advance(pts: list[tuple[float, float]], step_m: float) -> tuple[tuple[float, float], list[tuple[float, float]]]:
    if not pts:
        return (0.0, 0.0), []
    cur = pts[0]
    rem = step_m
    idx = 1
    while idx < len(pts) and rem > 0.0:
        nxt = pts[idx]
        d = math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
        if d <= rem + 1e-9:
            cur = nxt
            rem -= d
            idx += 1
        else:
            r = rem / d
            cur = (cur[0] + (nxt[0] - cur[0]) * r, cur[1] + (nxt[1] - cur[1]) * r)
            return cur, [cur] + pts[idx:]
    return cur, [cur] if idx >= len(pts) else [cur] + pts[idx:]


def run_case(
    amr_src: str,
    amr_dst: str,
    agv_src: str,
    agv_dst: str | None,
    *,
    v_agv: float = 0.28,
    coast_m: float = 0.16,
    cancel_delay_s: float = 0.6,
    v_amr: float = 0.20,
    amr_start_delay_s: float = 0.8,
    noise_m: float = 0.01,
    seed: int = 7,
    max_t: float = 90.0,
    dt: float = 0.15,
) -> dict[str, Any]:
    rng = random.Random(seed)
    sim_t = [1000.0]

    def fake_time() -> float:
        return sim_t[0]

    orig_fc_time = fc_mod.time.time
    orig_nav_time = nav_mod.time
    fc_mod.time.time = fake_time  # type: ignore[assignment]
    nav_mod.time = fake_time  # type: ignore[assignment]
    try:
        nav = NavigationState()
        nav.set_nav2_online(True)
        ros = RosState(heartbeat_timeout_sec=9999.0)
        amr_pose = dict(AMR_STATION_COORDS[amr_src])
        ros.set_status({"bridge_online": True, "nav2_online": True, "lidar_online": True, "lidar_status": "ONLINE", "nearest_obstacle_m": 1.2})
        ros.set_pose({"x": amr_pose["x"], "y": amr_pose["y"], "yaw": amr_pose["yaw"], "robot_id": 1})
        fc = FleetCoordinator(nav_state=nav, current_ros_state=ros)

        agv_xy = AGV_CANONICAL_STATIONS[agv_src]
        agv_station = agv_src
        agv_target = ""
        agv_path: list[tuple[float, float]] = []
        agv_coasting = 0.0
        agv_state = "IDLE"
        agv_ack = 0
        agv_wait_s = 0.0

        # Seed initial AGV telemetry
        fc.handle_agv_telemetry({
            "robot_id": "AGV_Ver2", "state": "IDLE", "station": agv_station,
            "target_station": "", "x": agv_xy[0], "y": agv_xy[1], "ack_cmd_id": 0,
        })

        # Dispatch AMR and optional AGV
        _, amr_res, _ = fc.dispatch_amr_command("goto_station", station=amr_dst)
        agv_blocked = False
        if agv_dst is not None:
            _, agv_res = fc.dispatch_agv_command("go_to", station=agv_dst)
            if agv_res.get("status") == "blocked_conflict":
                agv_blocked = True

        # Simulated web_bridge state (single active goal, ignores new goal while busy, cancel delay)
        bridge_goal: dict[str, Any] | None = None
        bridge_goal_ready_at = 0.0
        bridge_cancel_due_at: float | None = None

        min_dist = math.inf
        amr_done_t: float | None = None
        agv_done_t: float | None = 0.0 if agv_dst is None else None
        same_dest = (agv_dst is not None and amr_dst == agv_dst)
        if same_dest:
            return {
                "outcome": "blocked_same_dest",
                "min_dist_m": None,
                "agv_wait_s": 0.0,
            }

        steps = int(max_t / dt)
        for _ in range(steps):
            sim_t[0] += dt

            # Retry initially blocked AGV every 0.45 s
            if agv_blocked and agv_dst is not None and agv_done_t is None:
                _, agv_res = fc.dispatch_agv_command("go_to", station=agv_dst)
                if agv_res.get("status") == "success":
                    agv_blocked = False

            # Process pending AGV command
            p_agv = fc.pending_agv_command
            if p_agv and int(p_agv.get("cmd_id", 0)) > agv_ack:
                agv_ack = int(p_agv["cmd_id"])
                cmd_str = str(p_agv.get("cmd", ""))
                if cmd_str.startswith("GO_TO:"):
                    agv_target = cmd_str.split(":", 1)[1]
                    agv_path = agv_corridor(agv_xy, AGV_CANONICAL_STATIONS[agv_target], AGV_CANONICAL_STATIONS["CENTER"])
                    agv_coasting = 0.0
                    agv_state = "MOVING"
                elif cmd_str == "STOP":
                    if agv_state == "MOVING":
                        agv_coasting = coast_m
                    agv_state = "STOPPED"

            # Advance AGV kinematics (including braking coast)
            if agv_state == "MOVING" and agv_path:
                agv_xy, agv_path = _polyline_advance(agv_path, v_agv * dt)
                if agv_target and math.hypot(agv_xy[0] - AGV_CANONICAL_STATIONS[agv_target][0], agv_xy[1] - AGV_CANONICAL_STATIONS[agv_target][1]) <= 0.03:
                    agv_xy = AGV_CANONICAL_STATIONS[agv_target]
                    agv_station = agv_target
                    agv_target = ""
                    agv_path = []
                    agv_state = "AT_STATION"
                    agv_done_t = sim_t[0] - 1000.0
            elif agv_coasting > 0.0 and agv_path:
                step_c = min(agv_coasting, v_agv * dt)
                agv_xy, agv_path = _polyline_advance(agv_path, step_c)
                agv_coasting = max(0.0, agv_coasting - step_c)
            elif agv_dst is not None and agv_done_t is None:
                agv_wait_s += dt

            # Web bridge claims navigation commands (realistic single-goal drop if busy)
            claimed = nav.claim_pending()
            if claimed:
                if claimed["command"] == "NAVIGATE_TO_POSE":
                    if bridge_goal is None:
                        bridge_goal = claimed
                        bridge_goal_ready_at = sim_t[0] + amr_start_delay_s
                        bridge_cancel_due_at = None
                        nav.set_status(claimed["id"], {"state": "NAVIGATING"})
                elif claimed["command"] == "CANCEL":
                    if bridge_goal is not None and claimed.get("navigation_command_id") == bridge_goal["id"]:
                        if bridge_cancel_due_at is None:
                            bridge_cancel_due_at = sim_t[0] + cancel_delay_s

            # Advance AMR Nav2 motion
            amr_lin = 0.0
            if bridge_goal is not None:
                if bridge_cancel_due_at is not None and sim_t[0] >= bridge_cancel_due_at:
                    nav.set_status(bridge_goal["id"], {"state": "CANCELLED"})
                    bridge_goal = None
                    bridge_cancel_due_at = None
                elif sim_t[0] >= bridge_goal_ready_at:
                    gx, gy = float(bridge_goal["x"]), float(bridge_goal["y"])
                    dx, dy = gx - amr_pose["x"], gy - amr_pose["y"]
                    d_goal = math.hypot(dx, dy)
                    step = v_amr * dt
                    if d_goal <= max(0.05, step):
                        amr_pose["x"], amr_pose["y"] = gx, gy
                        nav.set_status(bridge_goal["id"], {"state": "SUCCEEDED", "distance_remaining": 0.0})
                        bridge_goal = None
                        bridge_cancel_due_at = None
                    else:
                        amr_pose["x"] += dx / d_goal * step
                        amr_pose["y"] += dy / d_goal * step
                        amr_lin = v_amr

            # Publish noisy AMR pose + hardware telemetry & AGV telemetry
            nx = amr_pose["x"] + rng.uniform(-noise_m, noise_m)
            ny = amr_pose["y"] + rng.uniform(-noise_m, noise_m)
            ros.set_pose({"x": nx, "y": ny, "yaw": 0.0, "robot_id": 1})
            ros.set_amr_telemetry({
                "robot_id": 1, "source": "HARDWARE", "status_age_ms": 20, "odom_age_ms": 20,
                "diagnostics": {"emergency_stop": False, "encoder_online": True},
                "odometry": {"linear_mps": amr_lin},
            })
            amr_mx, amr_my, _ = amr_to_map_coords(amr_pose["x"], amr_pose["y"])
            true_dist = math.hypot(amr_mx - agv_xy[0], amr_my - agv_xy[1])
            if true_dist < min_dist:
                min_dist = true_dist

            ros.set_status({
                "bridge_online": True, "nav2_online": True,
                "lidar_online": True, "lidar_status": "ONLINE",
                "nearest_obstacle_m": max(0.05, true_dist - 0.14),
            })
            fc.handle_agv_telemetry({
                "robot_id": "AGV_Ver2", "state": agv_state, "station": agv_station,
                "target_station": agv_target, "x": agv_xy[0], "y": agv_xy[1], "ack_cmd_id": agv_ack,
            })
            fc.on_amr_ros_update()

            # Check AMR completion
            if amr_done_t is None:
                amr_s = fc.get_amr_summary()
                dst_c = AMR_STATION_COORDS[amr_dst]
                if (
                    math.hypot(amr_pose["x"] - dst_c["x"], amr_pose["y"] - dst_c["y"]) <= 0.12
                    and amr_s["nav_state"] not in ("SENDING", "NAVIGATING")
                    and fc.amr_route is None
                    and not fc.yielding_for_agv
                    and fc.queued_amr_command is None
                ):
                    amr_done_t = sim_t[0] - 1000.0

            if amr_done_t is not None and agv_done_t is not None:
                return {
                    "outcome": "completed",
                    "min_dist_m": round(min_dist, 4),
                    "amr_done_s": round(amr_done_t, 2),
                    "agv_done_s": round(agv_done_t, 2),
                    "agv_wait_s": round(agv_wait_s, 2),
                }

        return {
            "outcome": "timeout_deadlock",
            "min_dist_m": round(min_dist, 4),
            "amr_done": amr_done_t is not None,
            "agv_done": agv_done_t is not None,
            "agv_wait_s": round(agv_wait_s, 2),
            "amr_state": fc.get_amr_summary()["nav_state"],
            "yielding": fc.yielding_for_agv,
            "agv_state": agv_state,
            "case": f"AMR {amr_src}->{amr_dst} | AGV {agv_src}->{agv_dst}",
        }
    finally:
        fc_mod.time.time = orig_fc_time  # type: ignore[assignment]
        nav_mod.time = orig_nav_time  # type: ignore[assignment]


def run_suite() -> dict[str, Any]:
    moving_results: list[dict[str, Any]] = []
    for prof in PROFILES:
        for amr_src in STATIONS:
            for amr_dst in STATIONS:
                if amr_dst == amr_src:
                    continue
                for agv_src in STATIONS:
                    if agv_src == amr_src:
                        continue
                    for agv_dst in STATIONS:
                        if agv_dst == agv_src:
                            continue
                        res = run_case(
                            amr_src, amr_dst, agv_src, agv_dst,
                            v_agv=prof["v_agv"],
                            coast_m=prof["coast_m"],
                            cancel_delay_s=prof["cancel_delay_s"],
                        )
                        res["profile"] = prof["name"]
                        res["pair"] = f"AMR:{amr_src}->{amr_dst}|AGV:{agv_src}->{agv_dst}"
                        moving_results.append(res)

    parked_results: list[dict[str, Any]] = []
    for agv_src in STATIONS:
        for amr_src in STATIONS:
            if amr_src == agv_src:
                continue
            for amr_dst in STATIONS:
                if amr_dst in (amr_src, agv_src):
                    continue
                res = run_case(amr_src, amr_dst, agv_src, None)
                res["pair"] = f"AMR:{amr_src}->{amr_dst}|AGV_PARKED:{agv_src}"
                parked_results.append(res)

    def _summarize(rows: list[dict[str, Any]]) -> dict[str, Any]:
        completed = [r for r in rows if r["outcome"] == "completed"]
        blocked = [r for r in rows if r["outcome"] == "blocked_same_dest"]
        deadlocks = [r for r in rows if r["outcome"] == "timeout_deadlock"]
        dists = [r["min_dist_m"] for r in completed if r["min_dist_m"] is not None]
        below_headon = [r for r in completed if r["min_dist_m"] is not None and r["min_dist_m"] < CONTACT_HEADON_M]
        below_side = [r for r in completed if r["min_dist_m"] is not None and r["min_dist_m"] < CONTACT_SIDE_M]
        return {
            "total": len(rows),
            "completed": len(completed),
            "blocked_same_dest": len(blocked),
            "deadlocks": len(deadlocks),
            "below_0.36m": len(below_headon),
            "below_0.28m": len(below_side),
            "min_dist_m": min(dists) if dists else None,
            "max_agv_wait_s": max((r["agv_wait_s"] for r in completed), default=0.0),
            "deadlock_samples": [r.get("case") or r.get("pair") for r in deadlocks[:5]],
            "close_samples": [(r.get("pair"), r.get("profile"), r.get("min_dist_m")) for r in below_headon[:5]],
        }

    return {
        "moving_agv": _summarize(moving_results),
        "parked_agv": _summarize(parked_results),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Reproducible adversarial 2-robot fleet simulation.")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON output file")
    args = parser.parse_args()
    t0 = time.monotonic()
    summary = run_suite()
    summary["elapsed_sec"] = round(time.monotonic() - t0, 2)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    mv = summary["moving_agv"]
    pk = summary["parked_agv"]
    if mv["deadlocks"] > 0 or pk["deadlocks"] > 0 or mv["below_0.28m"] > 0 or pk["below_0.28m"] > 0:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
