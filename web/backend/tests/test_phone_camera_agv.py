"""Unit tests for the standalone PhoneCameraAGV (app-debug.apk) backend integration."""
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

from app.main import app
from app.services.agv_iot_protocol import compute_hmac_hex32, sign_command
from app.services.fleet_coordinator import fleet_coordinator
from app.services.phone_camera_agv import phone_camera_service
from app.services.warehouse_ops import warehouse_ops


def _fake_rec(classes: list[str]) -> dict:
    return {
        "predicted_class": classes[0] if len(classes) == 1 else None,
        "confidence_percent": 95.0 if classes else 0.0,
        "decision_status": "CLASSIFIED" if len(classes) == 1 else "NO_OBJECT",
        "needs_review": False,
        "total_objects": len(classes),
        "detected_objects": [
            {
                "id": i + 1,
                "class_name": c,
                "confidence_percent": 95.0,
                "bbox_xyxy": [10, 10, 80, 80],
                "needs_review": False,
            }
            for i, c in enumerate(classes)
        ],
    }


class TestPhoneCameraAgv(unittest.TestCase):
    def setUp(self):
        self.client = TestClient(app)
        self._orig_secret = os.environ.get("AGV_HMAC_SECRET")
        os.environ["AGV_HMAC_SECRET"] = "test_phone_cam_hmac_secret_123456"
        self._tmp_store = BACKEND_DIR / "data" / "_test_phone_cam_devices.json"
        if self._tmp_store.exists():
            self._tmp_store.unlink()
        phone_camera_service.reset_for_tests(store_path=self._tmp_store)
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()

    def tearDown(self):
        phone_camera_service.reset_for_tests()
        warehouse_ops.reset_for_tests()
        fleet_coordinator.reset()
        if self._tmp_store.exists():
            self._tmp_store.unlink()
        if self._orig_secret is None:
            os.environ.pop("AGV_HMAC_SECRET", None)
        else:
            os.environ["AGV_HMAC_SECRET"] = self._orig_secret

    def test_health_returns_valid_hmac_server_sig(self):
        res = self.client.get("/api/camera/health")
        self.assertEqual(res.status_code, 200)
        body = res.json()
        self.assertEqual(body["service"], "AGV_SERVER")
        self.assertEqual(body["version"], "Ver2_WMS")
        self.assertEqual(body["server_sig"], sign_command(1, "AGV_SERVER", "Ver2_WMS"))

    def test_pairing_upload_ws_and_capture_auto_dispatch(self):
        # 1. Generate 1-time pairing code from WRMS Web UI
        code_resp = self.client.post("/api/phone-camera/pairing-code", json={"ttl_sec": 300})
        self.assertEqual(code_resp.status_code, 200)
        code = code_resp.json()["pairing_code"]
        self.assertTrue(code.startswith("AGV-"))

        # 2. Phone pairs with server -> receives per-device token + hmac_secret + server_sig
        pair_resp = self.client.post(
            "/api/devices/pair",
            json={"pairing_code": code, "device_id": "pixel_agv_01", "device_name": "Pixel AGV"},
        )
        self.assertEqual(pair_resp.status_code, 200, pair_resp.text)
        pair_body = pair_resp.json()
        dev_token = pair_body["device_token"]
        self.assertTrue(dev_token.startswith("cam_dev_"))
        self.assertEqual(pair_body["hmac_secret"], "test_phone_cam_hmac_secret_123456")

        # 3. Reusing the same single-use code is rejected
        reuse = self.client.post(
            "/api/devices/pair",
            json={"pairing_code": code, "device_id": "other_phone"},
        )
        self.assertEqual(reuse.status_code, 401)

        # 4. Poll /api/state requires valid token
        unauth = self.client.get("/api/state")
        self.assertEqual(unauth.status_code, 401)

        state_ok = self.client.get("/api/state", headers={"X-Device-Token": dev_token})
        self.assertEqual(state_ok.status_code, 200)
        self.assertTrue(state_ok.json()["camera"]["online"])

        # 5. Connect WS /ws/camera, push binary JPEG live frame, verify ping/pong
        fake_jpeg = b"\xff\xd8\xff\xe0" + b"\x00" * 128 + b"\xff\xd9"
        with self.client.websocket_connect("/ws/camera", headers={"X-Device-Token": dev_token}) as ws:
            init_msg = ws.receive_json()
            self.assertEqual(init_msg["type"], "state")
            ws.send_bytes(fake_jpeg)
            ws.send_json({"type": "ping"})
            pong = ws.receive_json()
            self.assertEqual(pong["type"], "pong")

        # 6. Live JPEG is available on /api/phone-camera/live.jpg & /api/camera/live.jpg
        live = self.client.get("/api/phone-camera/live.jpg")
        self.assertEqual(live.status_code, 200)
        self.assertEqual(live.content, fake_jpeg)

        # 7. Capture-predict auto-dispatches LINE-01 PUTAWAY using live PhoneCameraAGV frame
        fleet_coordinator.handle_agv_telemetry({
            "robot_id": "AGV_Ver2",
            "state": "IDLE",
            "station": "HOME",
            "x": 0.72,
            "y": 0.0,
        })
        with patch("app.api.routes.phone_camera_agv.predict_image", return_value=_fake_rec(["cylinder"])):
            cap = self.client.post("/api/phone-camera/capture-predict", json={"auto_dispatch": True})
            self.assertEqual(cap.status_code, 200, cap.text)
            body = cap.json()
            self.assertTrue(body["dispatched"])
            self.assertEqual(body["trip"]["robot_code"], "LINE-01")
            self.assertEqual(body["trip"]["target_station"], "DE_DO_1")

        # 8. HTTP multipart upload with valid HMAC signature also works
        raw_jpeg_2 = b"\xff\xd8\xff\xe0TEST2\xff\xd9"
        sig = compute_hmac_hex32(raw_jpeg_2, "test_phone_cam_hmac_secret_123456")
        up = self.client.post(
            "/api/camera/upload",
            content=raw_jpeg_2,
            headers={
                "Content-Type": "image/jpeg",
                "X-Device-Token": dev_token,
                "X-Payload-Signature": sig,
            },
        )
        self.assertEqual(up.status_code, 200, up.text)
        self.assertEqual(self.client.get("/api/camera/live.jpg").content, raw_jpeg_2)

        # 9. Revoking device invalidates its token immediately
        rev = self.client.delete("/api/phone-camera/devices/pixel_agv_01")
        self.assertEqual(rev.status_code, 200)
        self.assertEqual(
            self.client.get("/api/state", headers={"X-Device-Token": dev_token}).status_code,
            401,
        )


if __name__ == "__main__":
    unittest.main()
