"""Integration tests for the FastAPI Hybrid Vision WMS endpoints (`/vision/*`)."""

from __future__ import annotations

from pathlib import Path
import unittest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.api.routes import vision_test

_test_app = FastAPI()
_test_app.include_router(vision_test.router, prefix="/api")
_test_app.include_router(vision_test.router)


class HybridVisionApiTests(unittest.TestCase):
    def setUp(self) -> None:
        self.client = TestClient(_test_app)
        self.repo_root = Path(__file__).resolve().parents[3]
        self.val_dir = self.repo_root / "dataset_v5b" / "images" / "val"

    def test_get_vision_models_includes_hybrid_and_preserves_production_v4d(self) -> None:
        resp = self.client.get("/api/vision/models")
        if resp.status_code == 404:
            resp = self.client.get("/vision/models")
        self.assertEqual(resp.status_code, 200, resp.text)
        data = resp.json()
        self.assertTrue(data["dry_run_enforced"])
        self.assertEqual(data["model_name"], "yolo11n_v4d")
        self.assertIn("hybrid_engine", data)
        hybrid = data["hybrid_engine"]
        self.assertTrue(hybrid["dry_run_enforced"])
        self.assertEqual(
            hybrid["decision_statuses"],
            ["AUTO_ACCEPTED", "NEEDS_REVIEW", "REJECTED"],
        )

    def test_hybrid_inference_returns_required_wms_fields_and_enforces_dry_run(self) -> None:
        sample_img = self.val_dir / "cyl_OBJ001_001.jpg"
        if not sample_img.exists():
            self.skipTest(f"External validation dataset not present: {sample_img}")
        with sample_img.open("rb") as f:
            img_bytes = f.read()

        url = "/api/vision/test-inference"
        resp = self.client.post(
            url,
            files={"file": ("cyl_OBJ001_001.jpg", img_bytes, "image/jpeg")},
            data={"conf_threshold": "0.50", "iou_threshold": "0.45", "source_tag": "UNIT_TEST"},
        )
        if resp.status_code == 404:
            resp = self.client.post(
                "/vision/test-inference",
                files={"file": ("cyl_OBJ001_001.jpg", img_bytes, "image/jpeg")},
                data={"conf_threshold": "0.50", "iou_threshold": "0.45", "source_tag": "UNIT_TEST"},
            )
        self.assertEqual(resp.status_code, 200, resp.text)
        body = resp.json()

        # Verify required Section 4 fields
        for required_key in (
            "predicted_class",
            "model_predictions",
            "decision_status",
            "confidence",
            "needs_review",
            "inference_latency_ms",
            "dry_run",
        ):
            self.assertIn(required_key, body, f"Missing required key: {required_key}")

        self.assertTrue(body["dry_run"])
        self.assertEqual(body["predicted_class"], "cylinder")
        self.assertEqual(body["decision_status"], "AUTO_ACCEPTED")
        self.assertFalse(body["needs_review"])
        self.assertIn("yolo_v5b", body["model_predictions"])
        self.assertIn("yolo_v4d", body["model_predictions"])
        self.assertIn("mobilenet_v3_roi", body["model_predictions"])


if __name__ == "__main__":
    unittest.main()
