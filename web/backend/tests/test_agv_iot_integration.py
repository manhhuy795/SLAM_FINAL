"""Integration tests for native F:/AGV_IoT ESP32-S3 support on SLAM_KLTN_FINAL backend."""

import hashlib
import hmac
import json
import os
import unittest
from unittest.mock import patch

from fastapi import FastAPI
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from app.api.routes.agv_iot import (
    _db_last_sync,
    router as agv_iot_router,
    ws_router as agv_iot_ws_router,
)
from app.api.routes.fleet import router as fleet_router, ws_router as fleet_ws_router
from app.services.agv_iot_protocol import (
    ACTIVE_MAP_HASH,
    ACTIVE_MAP_ID,
    compute_hmac_hex32,
    evaluate_battery_pct,
    replay_guard,
    sign_command,
)
from app.services.agv_runtime import agv_runtime
from app.services.fleet_coordinator import (
    AGV_CANONICAL_STATIONS,
    AMR_STATION_COORDS,
    agv_to_amr_map_coords,
    amr_to_map_coords,
    fleet_coordinator,
)
from app.services.ros_state import ros_state


TEST_TOKEN = "test_agv_device_token_12345"
TEST_SECRET = "test_agv_hmac_secret_67890"


def _esp32_payload(**overrides):
    data = {
        "boot_id": "a1b2c3d4e5f60708",
        "seq": 1,
        "map_id": ACTIVE_MAP_ID,
        "map_hash": ACTIVE_MAP_HASH,
        "x": 0.728,
        "y": 0.000,
        "yaw": 90.0,
        "dist": 0.0,
        "speed": 0.0,
        "line_mask": 4,
        "line_err": 0.0,
        "ticks_l": 0,
        "ticks_r": 0,
        "pwm_l": 0,
        "pwm_r": 0,
        "station": "HOME",
        "leg": "",
        "ack_id": 0,
        "auto_loop": False,
        "voltage": 15.0,
        "current": 0.65,
        "power": 9.75,
        "energy_mah": 12.4,
        "ina_ok": True,
        "bat_cells": 4,
        "fw_ver": "3.1.0-official",
        "state": "AT_STATION",
    }
    data.update(overrides)
    return data


def _sign_ws_frame(payload: dict, secret: str = TEST_SECRET) -> str:
    raw = json.dumps(payload, separators=(",", ":"))
    sig = compute_hmac_hex32(raw.encode("utf-8"), secret)
    return f"{sig}|{raw}"


def _verify_esp32_cmd_sig(pkt: dict, secret: str = TEST_SECRET) -> bool:
    canonical = f"{int(pkt['cmd_id'])}:{pkt['cmd']}:{pkt.get('route', '')}"
    expected = hmac.new(secret.encode("utf-8"), canonical.encode("utf-8"), hashlib.sha256).hexdigest()[:32]
    return hmac.compare_digest(expected, str(pkt.get("cmd_sig", "")))


class AgvIotIntegrationTests(unittest.TestCase):
    def setUp(self):
        fleet_coordinator.reset()
        replay_guard.reset()
        agv_runtime._robots.clear()
        _db_last_sync.clear()
        self._orig_ros_hb = ros_state._last_heartbeat_monotonic
        ros_state._last_heartbeat_monotonic = None

        self.app = FastAPI()
        self.app.include_router(fleet_router, prefix="/api")
        self.app.include_router(fleet_ws_router)
        self.app.include_router(agv_iot_router)
        self.app.include_router(agv_iot_ws_router)
        self.env = patch.dict(
            os.environ,
            {
                "AGV_DEVICE_TOKEN": TEST_TOKEN,
                "AGV_HMAC_SECRET": TEST_SECRET,
                "AGV_IOT_REQUIRE_AUTH": "1",
                "AGV_IOT_ROBOT_CODE": "LINE-01",
            },
            clear=False,
        )
        self.env.start()
        self.db_patch = patch("app.api.routes.agv_iot._sync_line_robot_db", return_value=None)
        self.db_patch.start()
        self.client = TestClient(self.app)

    def tearDown(self):
        self.db_patch.stop()
        self.env.stop()
        ros_state._last_heartbeat_monotonic = self._orig_ros_hb
        fleet_coordinator.reset()
        replay_guard.reset()
        agv_runtime._robots.clear()

    def test_4s_battery_and_inverse_affine_roundtrip(self):
        self.assertEqual(evaluate_battery_pct(15.0, bat_cells=4), 50.0)
        self.assertEqual(evaluate_battery_pct(16.8, bat_cells=4), 100.0)
        self.assertEqual(evaluate_battery_pct(13.2, bat_cells=4), 0.0)

        for st, coords in AMR_STATION_COORDS.items():
            mx, my, myaw = amr_to_map_coords(coords["x"], coords["y"], 0.0)
            rx, ry, _ = agv_to_amr_map_coords(mx, my, myaw)
            self.assertAlmostEqual(rx, coords["x"], places=2, msg=st)
            self.assertAlmostEqual(ry, coords["y"], places=2, msg=st)

    def test_ws_rejects_bad_token(self):
        with self.assertRaises(WebSocketDisconnect):
            with self.client.websocket_connect("/ws/agv", headers={"X-Device-Token": "wrong"}):
                pass

    def test_ws_signed_telemetry_commands_anti_replay_and_sync(self):
        with self.client.websocket_connect("/ws/agv", headers={"X-Device-Token": TEST_TOKEN}) as ws:
            # 1) Tampered signature rejected
            bad_frame = "0" * 32 + "|" + json.dumps(_esp32_payload(seq=1))
            ws.send_text(bad_frame)
            err = ws.receive_json()
            self.assertEqual(err["type"], "error")
            self.assertEqual(err["code"], 401)

            # 2) Valid signed frame accepted & synced to Fleet + AgvRuntime
            ws.send_text(_sign_ws_frame(_esp32_payload(seq=1, ack_id=0)))
            ack = ws.receive_json()
            self.assertEqual(ack["type"], "telemetry_ack")
            self.assertEqual(ack["code"], 200)
            self.assertEqual(ack["map_id"], ACTIVE_MAP_ID)
            self.assertEqual(ack["map_hash"], ACTIVE_MAP_HASH)
            self.assertEqual(ack["cmd_id"], 0)
            self.assertIsNone(ack["cmd"])

            # Verify FleetCoordinator state
            fleet = self.client.get("/api/fleet/state").json()
            self.assertTrue(fleet["agv"]["connected"])
            self.assertEqual(fleet["agv"]["station"], "HOME")
            self.assertEqual(fleet["agv"]["voltage"], 15.0)
            self.assertEqual(fleet["agv"]["battery_pct"], 50.0)
            self.assertIn("amr_map_x", fleet["agv"])

            # Verify AgvRuntime (LINE-01) state synced
            rt_state = agv_runtime.get("LINE-01")
            self.assertTrue(rt_state["connected"])
            self.assertEqual(rt_state["telemetry"]["voltage"], 15.0)
            self.assertEqual(rt_state["map"]["map_id"], ACTIVE_MAP_ID)
            self.assertEqual(rt_state["map"]["width"], 1.455)
            self.assertEqual(rt_state["map"]["height"], 1.625)

            # 3) Replay of seq=1 with same boot_id rejected
            ws.send_text(_sign_ws_frame(_esp32_payload(seq=1)))
            rep_err = ws.receive_json()
            self.assertEqual(rep_err["type"], "error")
            self.assertEqual(rep_err["code"], 401)

            # 4) Dispatch command from web -> immediate signed WS push with 32-bit cmd_id
            resp = self.client.post("/api/fleet/agv/command", json={"action": "go_to", "station": "DE_DO_1"})
            self.assertEqual(resp.status_code, 200)
            pushed = ws.receive_json()
            self.assertEqual(pushed["type"], "command")
            self.assertEqual(pushed["cmd"], "GO_TO:DE_DO_1")
            self.assertGreater(pushed["cmd_id"], 0)
            self.assertLess(pushed["cmd_id"], 2_000_000_000)
            self.assertTrue(_verify_esp32_cmd_sig(pushed))

            # 5) ESP32 reports ack_id == pushed cmd_id -> pending command cleared
            ws.send_text(_sign_ws_frame(_esp32_payload(seq=2, ack_id=pushed["cmd_id"], state="RUNNING_LINE")))
            ack2 = ws.receive_json()
            self.assertEqual(ack2["type"], "telemetry_ack")
            self.assertIsNone(ack2["cmd"])
            self.assertEqual(ack2["cmd_id"], 0)

            # 6) Reboot with new boot_id resets seq cleanly, and server catches up to higher ack_id
            ws.send_text(_sign_ws_frame(_esp32_payload(boot_id="ffffffff11111111", seq=1, ack_id=42)))
            ack3 = ws.receive_json()
            self.assertEqual(ack3["type"], "telemetry_ack")
            resp2 = self.client.post("/api/fleet/agv/command", json={"action": "stop"})
            self.assertEqual(resp2.status_code, 200)
            pushed2 = ws.receive_json()
            self.assertEqual(pushed2["cmd"], "STOP")
            self.assertEqual(pushed2["cmd_id"], 43)
            self.assertTrue(_verify_esp32_cmd_sig(pushed2))

    def test_http_telemetry_fallback_hmac_and_signed_command(self):
        # Queue a command after initial telemetry
        body1 = json.dumps(_esp32_payload(seq=1), separators=(",", ":")).encode("utf-8")
        sig1 = compute_hmac_hex32(body1, TEST_SECRET)

        # Missing signature -> 401
        r_bad = self.client.post(
            "/api/telemetry",
            content=body1,
            headers={"Content-Type": "application/json", "X-Device-Token": TEST_TOKEN},
        )
        self.assertEqual(r_bad.status_code, 401)

        # Valid HTTP POST /api/telemetry -> 200
        r_ok = self.client.post(
            "/api/telemetry",
            content=body1,
            headers={
                "Content-Type": "application/json",
                "X-Device-Token": TEST_TOKEN,
                "X-Payload-Signature": sig1,
            },
        )
        self.assertEqual(r_ok.status_code, 200)
        self.assertEqual(r_ok.json()["status"], "ok")

        # Queue command and fetch on next HTTP telemetry poll
        self.client.post("/api/fleet/agv/command", json={"action": "reset_odom"})
        body2 = json.dumps(_esp32_payload(seq=2), separators=(",", ":")).encode("utf-8")
        sig2 = compute_hmac_hex32(body2, TEST_SECRET)
        r_cmd = self.client.post(
            "/api/telemetry",
            content=body2,
            headers={
                "Content-Type": "application/json",
                "X-Device-Token": TEST_TOKEN,
                "X-Payload-Signature": sig2,
            },
        )
        self.assertEqual(r_cmd.status_code, 200)
        pkt = r_cmd.json()
        self.assertEqual(pkt["cmd"], "RESET_ODOM")
        self.assertGreater(pkt["cmd_id"], 0)
        self.assertTrue(_verify_esp32_cmd_sig(pkt))

    def test_monotonic_cmd_id_across_agv_runtime_and_fleet_estop(self):
        fleet_coordinator.note_external_agv_cmd_id(500_000_001)
        body, _ = fleet_coordinator.engage_fleet_estop()
        stop_cmd = body["agv_command"]
        self.assertEqual(stop_cmd["cmd"], "STOP")
        self.assertEqual(stop_cmd["cmd_id"], 500_000_002)
        self.assertEqual(len(sign_command(stop_cmd["cmd_id"], stop_cmd["cmd"])), 32)

    def test_startup_env_loader_reads_dotenv_and_header_without_overriding_env(self):
        import tempfile
        from pathlib import Path
        from app.services.agv_iot_protocol import load_agv_env_defaults_at_startup

        with tempfile.TemporaryDirectory() as tmp:
            dotenv = Path(tmp) / ".env"
            hdr = Path(tmp) / "secrets.h"
            hdr.write_text(
                '#define AGV_DEVICE_TOKEN_CFG "hdr_tok_123"\n'
                '#define AGV_HMAC_SECRET_CFG "hdr_sec_456"\n',
                encoding="utf-8",
            )
            dotenv.write_text('AGV_DEVICE_TOKEN=dotenv_tok_999\n', encoding="utf-8")

            with patch.dict(
                os.environ,
                {
                    "AGV_DEVICE_TOKEN": "",
                    "WRMS_AGV_TOKEN": "",
                    "AGV_HMAC_SECRET": "",
                    "WRMS_AGV_ENABLE_COMMANDS": "",
                },
                clear=False,
            ):
                os.environ.pop("AGV_DEVICE_TOKEN", None)
                os.environ.pop("WRMS_AGV_TOKEN", None)
                os.environ.pop("AGV_HMAC_SECRET", None)
                os.environ.pop("WRMS_AGV_ENABLE_COMMANDS", None)
                res = load_agv_env_defaults_at_startup(dotenv_path=dotenv, secrets_header_path=hdr)
                self.assertTrue(res["device_token_configured"])
                self.assertTrue(res["hmac_secret_configured"])
                self.assertTrue(res["commands_enabled"])
                self.assertEqual(os.environ.get("AGV_DEVICE_TOKEN"), "dotenv_tok_999")
                self.assertEqual(os.environ.get("AGV_HMAC_SECRET"), "hdr_sec_456")

    def test_robot_response_watchdog_marks_line_offline_when_stale(self):
        import time as _time
        from types import SimpleNamespace
        from app.api.routes.robots import build_robot_response

        robot = SimpleNamespace(
            id=2, robot_code="LINE-01", name="Line Robot 01",
            robot_type="LINE", model="AGV_Ver2", is_active=True,
        )
        status = SimpleNamespace(
            online=True, state="IDLE", battery_percent=80.0, voltage=15.0,
            x=0.728, y=0.0, yaw=90.0, line_segment_id=None, localization_quality=None,
        )
        fleet_coordinator.agv_last_seen = _time.time()
        fresh = build_robot_response(robot, status)
        self.assertTrue(fresh["status"]["online"])

        fleet_coordinator.agv_last_seen = _time.time() - 30.0
        stale = build_robot_response(robot, status)
        self.assertFalse(stale["status"]["online"])
        self.assertEqual(stale["status"]["state"], "OFFLINE")


if __name__ == "__main__":
    unittest.main()
