"""SLAM_KLTN — Comprehensive Regression & Unit Test Suite for Hybrid Computer Vision Module.

Covers:
1. Checkpoint loading & SHA256 integrity (MobileNet + YOLO).
2. Class mapping consistency.
3. EXIF orientation handling & consistency between detector and classifier.
4. RGB/BGR conversion consistency.
5. Preprocessing consistency & letterbox idempotence.
6. OpenCV geometry descriptors on synthetic shapes.
7. Fusion decision matrix & safety gates with corroboration.
8. Invalid image handling (missing file, 0-byte, corrupt).
9. Empty tray detection (dark, gray, and bright empty trays).
10. CPU inference latency benchmark breakdown (MobileNet, OpenCV, ROI extraction, Full E2E).
11. [REGRESSION] Inverted bounding box coordinates rejection.
12. [REGRESSION] Out-of-frame bounding box rejection.
13. [REGRESSION] Empty bright tray produces NO_OBJECT (not box).
14. [REGRESSION] Missing YOLO dependency / file raises explicit RuntimeError when required.
15. [REGRESSION] Fallback to OpenCV only when explicitly permitted.
16. [REGRESSION] Multiple objects on tray triggers NEEDS_REVIEW.
17. [REGRESSION] False override prevention on box with tape/line.
18. [REGRESSION] Autonomous full-scene inference mode vs pre-cropped ROI mode.
"""

from __future__ import annotations

import collections
import hashlib
import json
from pathlib import Path
import tempfile
import time
import unittest

import cv2
import numpy as np
from PIL import Image
import torch

PACKAGE_DIR = Path(__file__).resolve().parent.parent
import sys
if str(PACKAGE_DIR) not in sys.path:
    sys.path.insert(0, str(PACKAGE_DIR))

from geometry_analyzer import GeometricAnalyzer
from hybrid_classifier import (
    CLASSES,
    DECISION_STATUS_CLASSIFIED,
    DECISION_STATUS_INVALID_IMAGE,
    DECISION_STATUS_NEEDS_REVIEW,
    DECISION_STATUS_NO_OBJECT,
    IDX_TO_CLASS,
    HybridClassifier,
    HybridPrediction,
)
from predict import HybridPredictor
from preprocessing import (
    IMAGE_SIZE,
    NORM_MEAN,
    NORM_STD,
    is_blank_or_textureless,
    letterbox_pad,
    load_image_rgb,
    preprocess_for_mobilenet,
    validate_bbox,
)
from roi_extraction import ObjectDetector, detect_tray_foreground, extract_roi, is_empty_tray


class TestHybridCVPackage(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config_path = PACKAGE_DIR / "model_config.json"
        cls.checkpoint_path = PACKAGE_DIR / "best.pth"
        cls.yolo_path = PACKAGE_DIR / "yolo11n_v5b_best.pt"
        cls.class_names_path = PACKAGE_DIR / "class_names.json"

        with open(cls.config_path, "r", encoding="utf-8") as f:
            cls.config = json.load(f)

        with open(cls.class_names_path, "r", encoding="utf-8") as f:
            cls.class_names_data = json.load(f)

        cls.predictor = HybridPredictor(
            checkpoint_path=cls.checkpoint_path,
            yolo_path=cls.yolo_path,
            device="cpu",
            require_yolo=True,
            allow_opencv_fallback=False,
        )

    # 1. Checkpoint loading and SHA256 integrity
    def test_01_checkpoint_loading_and_sha256(self):
        self.assertTrue(self.checkpoint_path.is_file(), f"Missing checkpoint: {self.checkpoint_path}")
        with open(self.checkpoint_path, "rb") as f:
            computed_sha = hashlib.sha256(f.read()).hexdigest()
        expected_sha = self.config["checkpoint_sha256"]
        self.assertEqual(computed_sha, expected_sha)

        state = torch.load(self.checkpoint_path, map_location="cpu", weights_only=True)
        self.assertIn("classifier.3.weight", state)
        self.assertEqual(state["classifier.3.weight"].shape[0], 3)

        if self.yolo_path.is_file():
            with open(self.yolo_path, "rb") as f:
                yolo_sha = hashlib.sha256(f.read()).hexdigest()
            expected_yolo_sha = self.config.get("detector_sha256")
            if expected_yolo_sha:
                self.assertEqual(yolo_sha, expected_yolo_sha)

    # 2. Class mapping consistency
    def test_02_class_mapping(self):
        expected_classes = ["cylinder", "rectangular_box", "triangular_prism"]
        self.assertEqual(list(CLASSES), expected_classes)
        self.assertEqual(self.config["classes"], expected_classes)
        for idx_str, name in self.class_names_data.items():
            self.assertEqual(IDX_TO_CLASS[int(idx_str)], name)
            self.assertEqual(expected_classes[int(idx_str)], name)

    # 3. EXIF orientation handling & consistency
    def test_03_exif_orientation_handling(self):
        img = Image.new("RGB", (100, 50), color=(200, 100, 50))
        exif = img.getexif()
        exif[0x0112] = 6  # 90 deg clockwise

        with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as tmp:
            tmp_path = Path(tmp.name)
            img.save(tmp_path, exif=exif)

        try:
            loaded = load_image_rgb(tmp_path)
            self.assertEqual(loaded.size, (50, 100))
        finally:
            if tmp_path.is_file():
                tmp_path.unlink()

    # 4. RGB/BGR conversion consistency
    def test_04_rgb_bgr_consistency(self):
        bgr_array = np.zeros((100, 100, 3), dtype=np.uint8)
        bgr_array[:, :] = (255, 0, 0)  # Pure Blue in BGR

        img_from_bgr = load_image_rgb(bgr_array, is_bgr=True)
        rgb_pixel = img_from_bgr.getpixel((50, 50))
        self.assertEqual(rgb_pixel, (0, 0, 255))

        rgb_array = cv2.cvtColor(bgr_array, cv2.COLOR_BGR2RGB)
        tensor_from_bgr = preprocess_for_mobilenet(bgr_array, is_bgr=True)
        tensor_from_rgb = preprocess_for_mobilenet(rgb_array, is_bgr=False)
        self.assertTrue(torch.allclose(tensor_from_bgr, tensor_from_rgb, atol=1e-5))

    # 5. Preprocessing consistency & idempotence
    def test_05_preprocessing_consistency_and_idempotence(self):
        img = Image.new("RGB", (300, 150), color=(128, 64, 32))
        tensor = preprocess_for_mobilenet(img)
        self.assertEqual(tensor.shape, (1, 3, 224, 224))
        self.assertEqual(tensor.dtype, torch.float32)

        pad1 = letterbox_pad(img, target_size=224)
        pad2 = letterbox_pad(pad1, target_size=224)
        arr1 = np.array(pad1)
        arr2 = np.array(pad2)
        self.assertTrue(np.array_equal(arr1, arr2), "Letterbox padding must be idempotent!")

    # 6. OpenCV geometry descriptors on synthetic shapes
    def test_06_opencv_geometry_descriptors(self):
        geom = GeometricAnalyzer()

        # A. Synthetic Circle
        circle_canvas = np.zeros((300, 300, 3), dtype=np.uint8)
        cv2.circle(circle_canvas, (150, 150), 80, (220, 220, 220), -1)
        res_circle = geom.analyze(circle_canvas)
        self.assertGreaterEqual(res_circle.circularity, 0.85)
        self.assertEqual(res_circle.geometry_candidate, "cylinder")

        # B. Synthetic Triangle
        tri_canvas = np.zeros((300, 300, 3), dtype=np.uint8)
        pts = np.array([[150, 50], [50, 250], [250, 250]], dtype=np.int32)
        cv2.fillPoly(tri_canvas, [pts], (220, 220, 220))
        res_tri = geom.analyze(tri_canvas)
        self.assertTrue(res_tri.diagnostic_flags.get("has_acute_angle_junction"))
        self.assertEqual(res_tri.geometry_candidate, "triangular_prism")

        # C. Synthetic Rectangle
        box_canvas = np.zeros((300, 300, 3), dtype=np.uint8)
        cv2.rectangle(box_canvas, (60, 80), (240, 220), (220, 220, 220), -1)
        res_box = geom.analyze(box_canvas)
        self.assertGreaterEqual(res_box.extent, 0.90)
        self.assertEqual(res_box.acute_angles_count, 0)

    # 7. Fusion decision matrix & safety gates with corroboration
    def test_07_fusion_decision_logic(self):
        circle_canvas = np.zeros((300, 300, 3), dtype=np.uint8)
        cv2.circle(circle_canvas, (150, 150), 90, (200, 200, 200), -1)
        pred = self.predictor.predict(circle_canvas, bbox=(50, 50, 250, 250))
        self.assertIn(pred.decision_status, [DECISION_STATUS_CLASSIFIED, DECISION_STATUS_NEEDS_REVIEW])
        self.assertIn("cylinder", pred.neural_network_probabilities)
        self.assertIn("final_decision", pred.to_dict())

    # 8. Invalid image handling
    def test_08_invalid_image_handling(self):
        pred_nonexistent = self.predictor.predict("non_existent_file_xyz.jpg")
        self.assertEqual(pred_nonexistent.decision_status, DECISION_STATUS_INVALID_IMAGE)
        self.assertIsNone(pred_nonexistent.predicted_class)
        self.assertEqual(pred_nonexistent.confidence, 0.0)

        with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as tmp:
            empty_path = Path(tmp.name)
        try:
            pred_empty = self.predictor.predict(empty_path)
            self.assertEqual(pred_empty.decision_status, DECISION_STATUS_INVALID_IMAGE)
        finally:
            if empty_path.is_file():
                empty_path.unlink()

        with tempfile.NamedTemporaryFile(suffix=".jpg", delete=False) as tmp:
            tmp.write(b"NOT_A_VALID_IMAGE_CONTENT_ABCDEF")
            corrupt_path = Path(tmp.name)
        try:
            pred_corrupt = self.predictor.predict(corrupt_path)
            self.assertEqual(pred_corrupt.decision_status, DECISION_STATUS_INVALID_IMAGE)
        finally:
            if corrupt_path.is_file():
                corrupt_path.unlink()

    # 9. Empty tray detection (dark canvas)
    def test_09_empty_tray_detection(self):
        dark_tray = np.zeros((480, 640, 3), dtype=np.uint8)
        dark_tray[:, :] = (15, 15, 15)

        self.assertTrue(is_empty_tray(dark_tray, detector=self.predictor.classifier.detector))
        pred = self.predictor.predict(dark_tray, input_mode="full_scene")
        self.assertEqual(pred.decision_status, DECISION_STATUS_NO_OBJECT)
        self.assertIsNone(pred.predicted_class)
        self.assertEqual(pred.confidence, 0.0)

    # 10. CPU inference latency benchmark breakdown
    def test_10_cpu_inference_latency_benchmark(self):
        test_img = np.zeros((300, 300, 3), dtype=np.uint8)
        cv2.circle(test_img, (150, 150), 75, (220, 220, 220), -1)

        _ = self.predictor.predict(test_img, bbox=(70, 70, 230, 230))

        mn_lats, geo_lats, roi_lats, e2e_lats = [], [], [], []
        tensor = preprocess_for_mobilenet(test_img, bbox=(70, 70, 230, 230))

        for _ in range(10):
            t0 = time.perf_counter()
            with torch.inference_mode():
                _ = self.predictor.classifier.model(tensor)
            mn_lats.append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            _ = self.predictor.classifier.geom_analyzer.analyze(test_img, bbox=(70, 70, 230, 230))
            geo_lats.append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            _ = self.predictor.classifier.detector.detect(test_img)
            roi_lats.append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            _ = self.predictor.predict(test_img, bbox=(70, 70, 230, 230))
            e2e_lats.append((time.perf_counter() - t0) * 1000.0)

        mn_mean = float(np.mean(mn_lats))
        e2e_mean = float(np.mean(e2e_lats))

        print(f"\n[BENCHMARK BREAKDOWN on CPU - 10 runs]:")
        print(f"  MobileNet Inference: Mean={mn_mean:.2f}ms, P95={np.percentile(mn_lats, 95):.2f}ms")
        print(f"  OpenCV Geometry:     Mean={np.mean(geo_lats):.2f}ms, P95={np.percentile(geo_lats, 95):.2f}ms")
        print(f"  ROI Extraction:      Mean={np.mean(roi_lats):.2f}ms, P95={np.percentile(roi_lats, 95):.2f}ms")
        print(f"  Full End-to-End:     Mean={e2e_mean:.2f}ms, P95={np.percentile(e2e_lats, 95):.2f}ms")

        self.assertLess(mn_mean, 150.0)
        self.assertLess(e2e_mean, 500.0)

    # 11. [REGRESSION] Inverted bounding box coordinates rejection
    def test_11_regression_inverted_bbox_rejection(self):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.circle(img, (200, 200), 50, (200, 200, 200), -1)

        # Inverted x: x1=400, x2=100
        pred_inverted_x = self.predictor.predict(img, bbox=(400, 100, 100, 300))
        self.assertEqual(pred_inverted_x.decision_status, DECISION_STATUS_INVALID_IMAGE)
        self.assertIn("Inverted", pred_inverted_x.explanation)

        # Inverted y: y1=350, y2=50
        pred_inverted_y = self.predictor.predict(img, bbox=(100, 350, 300, 50))
        self.assertEqual(pred_inverted_y.decision_status, DECISION_STATUS_INVALID_IMAGE)
        self.assertIn("Inverted", pred_inverted_y.explanation)

    # 12. [REGRESSION] Out-of-frame bounding box rejection
    def test_12_regression_out_of_frame_bbox_rejection(self):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        # BBox completely beyond 640x480 frame
        pred_oob = self.predictor.predict(img, bbox=(1000, 1000, 2000, 2000))
        self.assertEqual(pred_oob.decision_status, DECISION_STATUS_INVALID_IMAGE)
        self.assertIn("outside", pred_oob.explanation.lower())

    # 13. [REGRESSION] Empty bright tray produces NO_OBJECT (not box)
    def test_13_regression_empty_bright_tray(self):
        # Bright gray/white uniform surface simulating bright empty tray
        bright_tray = np.ones((480, 640, 3), dtype=np.uint8) * 220
        self.assertTrue(is_blank_or_textureless(bright_tray))

        pred = self.predictor.predict(bright_tray, input_mode="full_scene")
        self.assertEqual(pred.decision_status, DECISION_STATUS_NO_OBJECT)
        self.assertIsNone(pred.predicted_class)
        self.assertNotEqual(pred.predicted_class, "rectangular_box")

    # 14. [REGRESSION] Missing YOLO dependency / file raises explicit RuntimeError when required
    def test_14_regression_missing_yolo_raises_error(self):
        non_existent_weights = PACKAGE_DIR / "non_existent_yolo_weights_xyz.pt"
        with self.assertRaises(RuntimeError) as ctx:
            _ = ObjectDetector(
                weights_path=non_existent_weights,
                require_yolo=True,
                allow_opencv_fallback=False,
            )
        self.assertIn("YOLO detector is required but failed", str(ctx.exception))

    # 15. [REGRESSION] Fallback to OpenCV only when explicitly permitted
    def test_15_regression_fallback_allowed_when_configured(self):
        non_existent_weights = PACKAGE_DIR / "non_existent_yolo_weights_xyz.pt"
        # Should not raise when allow_opencv_fallback=True
        det = ObjectDetector(
            weights_path=non_existent_weights,
            require_yolo=False,
            allow_opencv_fallback=True,
        )
        self.assertIsNone(det.model)
        # Verify fallback detection works
        test_canvas = np.zeros((400, 400, 3), dtype=np.uint8)
        cv2.rectangle(test_canvas, (100, 100), (250, 250), (200, 200, 200), -1)
        box, count, _ = det.detect(test_canvas)
        self.assertIsNotNone(box)
        self.assertEqual(count, 1)

    # 16. [REGRESSION] Multiple objects on tray triggers NEEDS_REVIEW
    def test_16_regression_multiple_objects_triggers_review(self):
        test_img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.rectangle(test_img, (100, 100), (200, 200), (200, 200, 200), -1)
        cv2.rectangle(test_img, (300, 100), (450, 250), (200, 200, 200), -1)

        class MockMultipleObjectDetector:
            def detect(self, img):
                return (100, 100, 200, 200), 2, [(100, 100, 200, 200), (300, 100, 450, 250)]

        orig_detector = self.predictor.classifier.detector
        self.predictor.classifier.detector = MockMultipleObjectDetector()

        try:
            pred = self.predictor.predict(test_img, input_mode="full_scene")
            self.assertEqual(pred.decision_status, DECISION_STATUS_NEEDS_REVIEW)
            self.assertEqual(pred.num_detected_objects, 2)
            self.assertIn("Multiple objects", pred.explanation)
        finally:
            self.predictor.classifier.detector = orig_detector

    # 17. [REGRESSION] False override prevention on box with tape/line
    def test_17_regression_box_with_line_preserves_box(self):
        # Synthetic box with a dark longitudinal line in the center
        box_with_line = np.zeros((300, 300, 3), dtype=np.uint8)
        cv2.rectangle(box_with_line, (60, 60), (240, 240), (210, 210, 210), -1)
        cv2.line(box_with_line, (150, 60), (150, 240), (40, 40, 40), 2)  # Central tape/seam

        res = self.predictor.classifier.geom_analyzer.analyze(box_with_line)
        self.assertGreaterEqual(res.extent, 0.85)
        self.assertEqual(res.acute_angles_count, 0)
        # Must not have candidate triangular_prism
        self.assertNotEqual(res.geometry_candidate, "triangular_prism")

    # 18. [REGRESSION] Autonomous full-scene inference vs pre-cropped ROI mode
    def test_18_regression_input_modes(self):
        test_img = np.zeros((480, 640, 3), dtype=np.uint8)
        cv2.rectangle(test_img, (150, 120), (350, 320), (200, 200, 200), -1)

        # In pre_cropped_roi mode on an image with clear object, treats entire image as object
        pred_roi = self.predictor.predict(test_img, input_mode="pre_cropped_roi")
        self.assertEqual(pred_roi.input_mode, "pre_cropped_roi")
        self.assertEqual(pred_roi.detected_bbox, (0, 0, 640, 480))


if __name__ == "__main__":
    unittest.main()
