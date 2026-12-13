import os
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from app.api.routes import cv as cv_routes
from app.services.cv_recognition import predict_image
from app.services.tray_config import (
    BORDER_WARNING_TEXT,
    PLACEMENT_WARNING_TEXT,
    evaluate_tray_framing,
    get_tray_config,
    ignored_by_regions,
    rotate_bgr_image,
)
from app.services.yolo_v2_classifier_adapter import YoloV2ClassifierAdapter

REPO_ROOT = Path(__file__).resolve().parents[3]
TRAY_4_SAMPLE = REPO_ROOT / "cv_inference" / "samples" / "tray_4_objects.jpg"
# 640x480 frame from the AMR-01 tray webcam: cylinder + box, camera mount post at the left edge
PI_MOUNT_SAMPLE = Path(__file__).resolve().parent / "fixtures" / "tray_pi_mount_post.jpg"


class TestCameraFramingRegression(unittest.TestCase):
    def test_tray_config_values_and_no_placement_zone(self):
        cfg = get_tray_config()
        self.assertAlmostEqual(cfg["TRAY_WIDTH_CM"], 25.0)
        self.assertAlmostEqual(cfg["TRAY_DEPTH_CM"], 21.0)
        self.assertAlmostEqual(cfg["LOWER_TIERS_CM"], 20.0)
        self.assertNotIn("ZONE_WIDTH_CM", cfg)
        self.assertNotIn("ZONE_DEPTH_CM", cfg)
        self.assertAlmostEqual(cfg["CAMERA_HEIGHT_CM"], 24.0)
        self.assertAlmostEqual(cfg["VIEW_WIDTH_CM"], 33.0)
        self.assertAlmostEqual(cfg["VIEW_DEPTH_CM"], 18.5)
        self.assertEqual(cfg["MAX_ITEMS_PER_TRIP"], 2)
        self.assertAlmostEqual(cfg["MIN_ITEM_GAP_CM"], 2.0)
        self.assertEqual(len(cfg["IGNORE_REGIONS"]), 1)

    def test_ignore_region_drops_mount_post_but_keeps_touching_cargo(self):
        cfg = get_tray_config()
        # mount post box (fully inside the left ignore region) -> dropped
        self.assertTrue(ignored_by_regions([1, 109, 116, 226], 640, 480, cfg))
        # cylinder overlapping the post by a small fraction -> kept
        self.assertFalse(ignored_by_regions([45, 72, 412, 445], 640, 480, cfg))
        # regions are image fractions, so they scale with resolution
        self.assertTrue(ignored_by_regions([2, 218, 232, 452], 1280, 960, cfg))
        self.assertFalse(ignored_by_regions([1, 109, 116, 226], 640, 480, dict(cfg, IGNORE_REGIONS=[])))

    def test_pi_frame_mount_post_ignored_only_for_robot_camera(self):
        raw = PI_MOUNT_SAMPLE.read_bytes()
        robot = predict_image(raw, rotate_deg=0, apply_ignore_regions=True)
        self.assertEqual(robot["object_counts"], {"cylinder": 1, "rectangular_box": 1})
        self.assertFalse(robot["needs_review"])
        self.assertEqual(len(robot["ignored_objects"]), 1)
        self.assertNotIn("placement_zone_px", robot)
        # uploads / laptop webcam never use the robot-specific ignore regions
        upload = predict_image(raw, rotate_deg=0)
        self.assertEqual(upload["ignored_objects"], [])
        self.assertGreater(upload["total_objects"], robot["total_objects"])

    def test_touches_border_and_placement_warnings_are_non_blocking(self):
        cfg = get_tray_config()
        # 1. Object touching left border (x1 <= 5): border warning only (no placement zone any more)
        objs_edge = [{"id": 1, "class_name": "cylinder", "bbox_xyxy": [3, 200, 180, 380]}]
        framing = evaluate_tray_framing(objs_edge, 1280, 720, cfg)
        self.assertTrue(framing["touches_border"])
        self.assertEqual(framing["border_warning"], BORDER_WARNING_TEXT)
        self.assertNotIn("outside_zone", framing)
        self.assertIsNone(framing["placement_warning"])
        self.assertTrue(objs_edge[0]["touches_border"])

        # 2. Two objects away from the border -> zero warnings
        objs_ok = [
            {"id": 1, "class_name": "cylinder", "bbox_xyxy": [350, 200, 520, 420]},
            {"id": 2, "class_name": "rectangular_box", "bbox_xyxy": [620, 200, 820, 420]},
        ]
        framing_ok = evaluate_tray_framing(objs_ok, 1280, 720, cfg)
        self.assertFalse(framing_ok["touches_border"])
        self.assertIsNone(framing_ok["border_warning"])
        self.assertFalse(framing_ok["too_many_items"])
        self.assertIsNone(framing_ok["placement_warning"])

        # 3. Three objects -> too_many_items warning
        objs_three = objs_ok + [
            {"id": 3, "class_name": "triangular_prism", "bbox_xyxy": [840, 200, 960, 420]},
        ]
        framing_three = evaluate_tray_framing(objs_three, 1280, 720, cfg)
        self.assertTrue(framing_three["too_many_items"])
        self.assertEqual(framing_three["placement_warning"], PLACEMENT_WARNING_TEXT)

    def test_camera_rotate_90_180_270(self):
        img = np.zeros((480, 640, 3), dtype=np.uint8)
        self.assertEqual(rotate_bgr_image(img, 0).shape[:2], (480, 640))
        self.assertEqual(rotate_bgr_image(img, 90).shape[:2], (640, 480))
        self.assertEqual(rotate_bgr_image(img, 180).shape[:2], (480, 640))
        self.assertEqual(rotate_bgr_image(img, 270).shape[:2], (640, 480))

    def test_yolo_v2_adapter_roi_margin_defaults_to_zero_and_respects_env(self):
        with patch.dict(os.environ, {}, clear=False):
            os.environ.pop("YOLO_V2_ROI_MARGIN", None)
            adapter = YoloV2ClassifierAdapter(weights_path="__nonexistent__.pt")
            self.assertEqual(adapter.roi_margin, 0.0)
        with patch.dict(os.environ, {"YOLO_V2_ROI_MARGIN": "0.10"}):
            adapter2 = YoloV2ClassifierAdapter(weights_path="__nonexistent__.pt")
            self.assertAlmostEqual(adapter2.roi_margin, 0.10)

    def test_capture_settle_and_flush_header_used_without_black_padding(self):
        captured_headers = []

        class _FakeResp:
            headers = {"Content-Type": "image/jpeg"}

            def read(self, n=-1):
                return b"\xff\xd8\xff\xd9"

            def __enter__(self):
                return self

            def __exit__(self, *args):
                return False

        class _RecordingOpener:
            def open(self, req, timeout=4.0):
                captured_headers.append(dict(req.header_items()))
                return _FakeResp()

        with patch.object(cv_routes, "build_opener", return_value=_RecordingOpener()):
            data = cv_routes._fetch_camera_snapshot(flush_frames=3)
        self.assertEqual(data, b"\xff\xd8\xff\xd9")
        self.assertEqual(captured_headers[0].get("X-flush-frames"), "3")

    def test_tray_4_objects_full_and_tight_crop_no_phantom_unknown(self):
        self.assertTrue(TRAY_4_SAMPLE.is_file(), f"Missing sample: {TRAY_4_SAMPLE}")
        raw_bytes = TRAY_4_SAMPLE.read_bytes()
        img = cv2.imdecode(np.frombuffer(raw_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
        self.assertIsNotNone(img)
        h, w = img.shape[:2]

        # (a) Original full frame -> 4 objects (cylinder, rectangular_box, triangular_prism + real OOD blue hexagon),
        #     exact original dimensions (no black border / zoom-out)
        res_full = predict_image(raw_bytes, rotate_deg=0)
        self.assertEqual(res_full["image_width"], w)
        self.assertEqual(res_full["image_height"], h)
        self.assertEqual(
            res_full["total_objects"],
            4,
            f"Expected 4 objects on full tray_4_objects.jpg, got {res_full['detected_objects']}",
        )
        full_classes = [o["class_name"] for o in res_full["detected_objects"]]
        self.assertEqual(
            set(full_classes),
            {"cylinder", "unknown", "rectangular_box", "triangular_prism"},
        )
        # More than MAX_ITEMS_PER_TRIP (2) -> non-blocking placement warning present
        self.assertTrue(res_full["too_many_items"])
        self.assertEqual(res_full["placement_warning"], PLACEMENT_WARNING_TEXT)

        # (b) Tight crop x=470:1005, y=200:715 -> exactly 2 objects: rectangular_box + triangular_prism
        # (c) Default pipeline has NO black border padding, so NO phantom "unknown" is generated
        crop = img[200:715, 470:1005]
        ok, crop_buf = cv2.imencode(".jpg", crop, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
        self.assertTrue(ok)
        res_crop = predict_image(crop_buf.tobytes(), rotate_deg=0)
        self.assertEqual(res_crop["image_width"], 1005 - 470)
        self.assertEqual(res_crop["image_height"], 715 - 200)
        crop_objs = res_crop["detected_objects"]
        crop_classes = [o["class_name"] for o in crop_objs]
        self.assertEqual(
            res_crop["total_objects"],
            2,
            f"Expected 2 objects on tight crop, got {crop_objs}",
        )
        self.assertEqual(set(crop_classes), {"rectangular_box", "triangular_prism"})
        self.assertNotIn("unknown", crop_classes)
        # Both cropped items touch the frame edges -> touches_border=True, classification unchanged
        self.assertTrue(res_crop["touches_border"])
        self.assertEqual(res_crop["border_warning"], BORDER_WARNING_TEXT)

        # Print summary for verification report
        print("\n[tray_4_objects FULL]:", [(o["class_name"], o["confidence_percent"]) for o in res_full["detected_objects"]])
        print("[tray_4_objects CROP 470:1005,200:715]:", [(o["class_name"], o["confidence_percent"]) for o in crop_objs])


if __name__ == "__main__":
    unittest.main()
