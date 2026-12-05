"""Unit and smoke tests for SLAM_KLTN Computer Vision inference module."""

import json
import tempfile
import unittest
from pathlib import Path

from PIL import Image, ImageDraw
import torch

from cv_inference.config import CLASSES, IMAGE_SIZE
from cv_inference.model import build_model, load_model
from cv_inference.predictor import ShapeClassifier
from cv_inference.preprocessing import letterbox_pad, preprocess_image


class TestCVInference(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Create a temp directory for test assets
        cls.temp_dir = tempfile.TemporaryDirectory()
        cls.test_dir = Path(cls.temp_dir.name)

        # 1. Valid test image (cylinder-like ellipse)
        cls.img_cyl = cls.test_dir / "test_cylinder.png"
        img1 = Image.new("RGB", (320, 240), color=(240, 240, 240))
        draw1 = ImageDraw.Draw(img1)
        draw1.ellipse([80, 40, 240, 200], fill=(50, 100, 200))
        img1.save(cls.img_cyl)

        # 2. Valid test image (box-like rectangle)
        cls.img_box = cls.test_dir / "test_box.jpg"
        img2 = Image.new("RGB", (224, 224), color=(220, 220, 220))
        draw2 = ImageDraw.Draw(img2)
        draw2.rectangle([40, 40, 180, 180], fill=(200, 50, 50))
        img2.save(cls.img_box)

        # 3. Corrupt image file
        cls.img_corrupt = cls.test_dir / "corrupted.jpg"
        with open(cls.img_corrupt, "wb") as f:
            f.write(b"NOT_A_REAL_JPEG_IMAGE_HEADER_DATA_12345")

    @classmethod
    def tearDownClass(cls):
        cls.temp_dir.cleanup()

    def test_01_model_architecture(self):
        """Verify MobileNetV3-Small architecture output dimension."""
        model = build_model(num_classes=3)
        dummy_input = torch.randn(2, 3, 224, 224)
        output = model(dummy_input)
        self.assertEqual(output.shape, (2, 3))

    def test_02_checkpoint_strict_load(self):
        """Verify strict loading of best_v3.pth using weights_only=True."""
        model, metadata = load_model(device="cpu")
        self.assertIsNotNone(model)
        self.assertIn("classes", metadata)
        self.assertEqual(list(metadata["classes"]), list(CLASSES))
        self.assertEqual(metadata["architecture"], "mobilenet_v3_small")
        self.assertEqual(metadata["image_size"], IMAGE_SIZE)
        self.assertAlmostEqual(metadata["validation_macro_f1"], 0.93825, places=4)

    def test_03_preprocessing_shapes_and_values(self):
        """Verify letterbox padding and tensor output format."""
        # Non-square image
        non_square = Image.new("RGB", (400, 200), color=(100, 150, 200))
        padded = letterbox_pad(non_square, target_size=224, pad_color=(128, 128, 128))
        self.assertEqual(padded.size, (224, 224))

        # Preprocess directly to tensor
        tensor = preprocess_image(padded, target_size=224)
        self.assertEqual(tensor.shape, (1, 3, 224, 224))
        self.assertEqual(tensor.dtype, torch.float32)

    def test_04_prediction_contract_and_probabilities(self):
        """Verify single image prediction matches contract and probabilities sum to 1."""
        classifier = ShapeClassifier(device="cpu")
        res = classifier.predict_image(self.img_cyl)

        self.assertTrue(res["success"])
        self.assertIn(res["predicted_class"], CLASSES)
        self.assertIsInstance(res["confidence"], float)
        self.assertGreaterEqual(res["confidence"], 0.0)
        self.assertLessEqual(res["confidence"], 1.0)

        # Check all classes exist in probabilities
        probs = res["class_probabilities"]
        for cls_name in CLASSES:
            self.assertIn(cls_name, probs)

        prob_sum = sum(probs.values())
        self.assertAlmostEqual(prob_sum, 1.0, places=3)
        self.assertIn("inference_time_ms", res)
        self.assertGreater(res["inference_time_ms"], 0.0)
        self.assertEqual(res["model_version"], "v3_3sources_cylinder200")

    def test_05_error_handling(self):
        """Verify missing and corrupt files are safely handled without crash."""
        classifier = ShapeClassifier(device="cpu")

        # Non-existent file
        res_missing = classifier.predict_image(self.test_dir / "non_existent.jpg")
        self.assertFalse(res_missing["success"])
        self.assertIsNone(res_missing["predicted_class"])
        self.assertIn("does not exist", res_missing["error"])

        # Corrupt file
        res_corrupt = classifier.predict_image(self.img_corrupt)
        self.assertFalse(res_corrupt["success"])
        self.assertIsNone(res_corrupt["predicted_class"])
        self.assertIsNotNone(res_corrupt["error"])

    def test_06_batch_and_directory(self):
        """Verify batch and directory inference."""
        classifier = ShapeClassifier(device="cpu")
        results = classifier.predict_directory(self.test_dir)
        # Should process test_cylinder.png, test_box.jpg, and corrupted.jpg
        self.assertEqual(len(results), 3)

        successes = [r for r in results if r["success"]]
        failures = [r for r in results if not r["success"]]
        self.assertEqual(len(successes), 2)
        self.assertEqual(len(failures), 1)

    def test_07_v4_checkpoint_compatibility(self):
        """Verify strict loading and ShapeClassifier compatibility of V4 baseline checkpoint."""
        v4_ckpt = Path(__file__).resolve().parent.parent.parent / "models" / "v4_baseline_exp01" / "best_v4.pth"
        if not v4_ckpt.is_file():
            self.skipTest("V4 baseline checkpoint not present")
        classifier = ShapeClassifier(checkpoint_path=v4_ckpt, device="cpu")
        self.assertEqual(list(classifier.classes), list(CLASSES))
        self.assertEqual(classifier.image_size, IMAGE_SIZE)
        self.assertEqual(classifier.pad_rgb, (128, 128, 128))
        self.assertEqual(classifier.model_version, "best_v4_production")
        res = classifier.predict_image(self.img_box)
        self.assertTrue(res["success"])
        self.assertIn(res["predicted_class"], CLASSES)


if __name__ == "__main__":
    unittest.main()
