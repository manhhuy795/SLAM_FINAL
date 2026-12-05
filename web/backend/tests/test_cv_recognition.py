from pathlib import Path
import unittest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.api.routes.cv import router


app = FastAPI()
app.include_router(router, prefix="/api")


class CvRecognitionApiTests(unittest.TestCase):
    def test_real_checkpoint_api_prediction(self):
        repo_root = Path(__file__).resolve().parents[3]
        candidates = [
            repo_root / "dataset_v5b" / "images" / "val" / "cyl_OBJ001_001.jpg",
            repo_root / "cv_inference" / "samples" / "sample_cylinder.png",
        ]
        sample = next((p for p in candidates if p.is_file()), candidates[-1])
        self.assertTrue(sample.is_file(), f"Missing real image fixture: {sample}")

        mime = "image/png" if sample.suffix.lower() == ".png" else "image/jpeg"
        response = TestClient(app).post(
            "/api/cv/predict",
            files={"file": (sample.name, sample.read_bytes(), mime)},
        )

        self.assertEqual(response.status_code, 200, response.text)
        result = response.json()
        self.assertIn(result["predicted_class"], {"cylinder", "rectangular_box", "triangular_prism", "foreign_object", None})
        self.assertEqual(
            set(result["probabilities_percent"]),
            {"cylinder", "rectangular_box", "triangular_prism"},
        )
        self.assertGreater(result["inference_time_ms"], 0)

    def test_invalid_image_is_rejected(self):
        response = TestClient(app).post(
            "/api/cv/predict",
            files={"file": ("bad.jpg", b"not an image", "image/jpeg")},
        )
        self.assertEqual(response.status_code, 400)
