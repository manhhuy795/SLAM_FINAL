"""Unit tests for camera-independent object localization and two-stage inference."""

from pathlib import Path
import unittest

import cv2
import numpy as np
from PIL import Image

from cv_inference.localized_predictor import LocalizedShapeClassifier
from cv_inference.object_localizer import (
    CameraIndependentObjectLocalizer,
    LocalizationStatus,
    fixed_center_crop,
)


class TestCameraIndependentObjectLocalizer(unittest.TestCase):
    """Verify camera-independent object localization and all 5 rejection gates."""

    def setUp(self):
        self.localizer = CameraIndependentObjectLocalizer()

    def _make_textured_bg(self, size: int = 224) -> np.ndarray:
        rng = np.random.default_rng(42)
        bg = np.full((size, size, 3), (135, 130, 125), dtype=np.uint8)
        noise = rng.integers(-6, 7, size=(size, size, 3), dtype=np.int16)
        return np.clip(bg.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    def test_01_off_center_object_localized_correctly(self):
        """Object placed near top-right corner is localized without center assumption."""
        canvas = self._make_textured_bg(224)
        # Draw a saturated blue object in the top-right quadrant (x: 135..195, y: 25..85)
        cv2.rectangle(canvas, (135, 25), (195, 85), (30, 90, 230), thickness=-1)
        cv2.rectangle(canvas, (140, 30), (190, 80), (50, 120, 245), thickness=-1)
        pil_img = Image.fromarray(canvas)

        res = self.localizer.localize(pil_img)
        self.assertEqual(res.status, LocalizationStatus.OK)
        self.assertTrue(res.is_valid)
        self.assertIsNotNone(res.cropped_image)
        self.assertIsNotNone(res.raw_bbox_xyxy)
        x0, y0, x1, y1 = res.raw_bbox_xyxy
        self.assertGreaterEqual(x0, 125)
        self.assertLessEqual(y1, 95)

    def test_02_no_object_detected_on_empty_background(self):
        """Uniform or mildly textured empty background is rejected as NO_OBJECT_DETECTED."""
        canvas = self._make_textured_bg(224)
        pil_img = Image.fromarray(canvas)

        res = self.localizer.localize(pil_img)
        self.assertEqual(res.status, LocalizationStatus.NO_OBJECT_DETECTED)
        self.assertFalse(res.is_valid)
        self.assertIsNone(res.cropped_image)

    def test_03_multiple_objects_detected(self):
        """Two separated salient objects trigger MULTIPLE_OBJECTS_DETECTED."""
        canvas = self._make_textured_bg(224)
        cv2.rectangle(canvas, (25, 40), (75, 100), (220, 40, 40), thickness=-1)
        cv2.rectangle(canvas, (140, 120), (195, 180), (30, 190, 60), thickness=-1)
        pil_img = Image.fromarray(canvas)

        res = self.localizer.localize(pil_img)
        self.assertEqual(res.status, LocalizationStatus.MULTIPLE_OBJECTS_DETECTED)
        self.assertFalse(res.is_valid)
        self.assertIsNone(res.cropped_image)
        self.assertGreaterEqual(res.num_candidate_objects, 2)

    def test_04_incomplete_box_truncated_at_border(self):
        """Object cut off by the image border triggers INCOMPLETE_BOX_TRUNCATED."""
        canvas = self._make_textured_bg(224)
        cv2.rectangle(canvas, (0, 70), (65, 150), (230, 50, 40), thickness=-1)
        pil_img = Image.fromarray(canvas)

        res_strict = self.localizer.localize(pil_img, allow_truncated=False)
        self.assertEqual(res_strict.status, LocalizationStatus.INCOMPLETE_BOX_TRUNCATED)
        self.assertFalse(res_strict.is_valid)
        self.assertTrue(res_strict.touches_border)
        self.assertIsNone(res_strict.cropped_image)

        res_allow = self.localizer.localize(pil_img, allow_truncated=True)
        self.assertEqual(res_allow.status, LocalizationStatus.OK)
        self.assertTrue(res_allow.is_valid)
        self.assertIsNotNone(res_allow.cropped_image)

    def test_05_low_quality_image_rejected(self):
        """Tiny or under-exposed images trigger LOW_QUALITY_IMAGE."""
        tiny_img = Image.new("RGB", (32, 32), (120, 120, 120))
        res_tiny = self.localizer.localize(tiny_img)
        self.assertEqual(res_tiny.status, LocalizationStatus.LOW_QUALITY_IMAGE)
        self.assertFalse(res_tiny.is_valid)

        dark_img = Image.new("RGB", (224, 224), (5, 5, 5))
        res_dark = self.localizer.localize(dark_img)
        self.assertEqual(res_dark.status, LocalizationStatus.LOW_QUALITY_IMAGE)
        self.assertFalse(res_dark.is_valid)

    def test_06_uncertain_localization_on_low_solidity_shape(self):
        """Thin hollow/fragmented U-shape with low solidity triggers UNCERTAIN_LOCALIZATION."""
        canvas = self._make_textured_bg(224)
        # Thin U-shaped frame has low solidity (area / convex_hull_area < 0.55)
        cv2.rectangle(canvas, (50, 50), (170, 58), (220, 40, 40), thickness=-1)
        cv2.rectangle(canvas, (50, 50), (58, 170), (220, 40, 40), thickness=-1)
        cv2.rectangle(canvas, (50, 162), (170, 170), (220, 40, 40), thickness=-1)
        pil_img = Image.fromarray(canvas)

        res = self.localizer.localize(pil_img)
        self.assertEqual(res.status, LocalizationStatus.UNCERTAIN_LOCALIZATION)
        self.assertFalse(res.is_valid)
        self.assertIsNone(res.cropped_image)

    def test_07_localized_predictor_refuses_empty_background(self):
        """LocalizedShapeClassifier refuses to classify an empty background crop."""
        v4_ckpt = Path("models/v4_baseline_exp01/best_v4.pth")
        ckpt = v4_ckpt if v4_ckpt.is_file() else None
        pipeline = LocalizedShapeClassifier(checkpoint_path=ckpt)

        empty_pil = Image.fromarray(self._make_textured_bg(224))
        out_empty = pipeline.predict_image(empty_pil)
        self.assertFalse(out_empty["success"])
        self.assertIsNone(out_empty["predicted_class"])
        self.assertEqual(out_empty["classification_time_ms"], 0.0)
        self.assertEqual(
            out_empty["localization"]["status"],
            LocalizationStatus.NO_OBJECT_DETECTED.value,
        )

        # Valid off-center object succeeds through both stages
        canvas = self._make_textured_bg(224)
        cv2.rectangle(canvas, (120, 30), (190, 110), (30, 100, 230), thickness=-1)
        cv2.rectangle(canvas, (125, 35), (185, 105), (50, 130, 245), thickness=-1)
        out_valid = pipeline.predict_image(Image.fromarray(canvas))
        self.assertTrue(out_valid["success"])
        self.assertIn(
            out_valid["predicted_class"],
            ["cylinder", "rectangular_box", "triangular_prism"],
        )
        self.assertGreater(out_valid["localization_time_ms"], 0.0)
        self.assertGreater(out_valid["classification_time_ms"], 0.0)

    def test_08_fixed_center_crop_helper(self):
        """fixed_center_crop returns deterministic centered window."""
        img = Image.new("RGB", (224, 224), (100, 100, 100))
        cropped = fixed_center_crop(img, 0.55)
        self.assertEqual(cropped.size, (123, 123))


if __name__ == "__main__":
    unittest.main()
