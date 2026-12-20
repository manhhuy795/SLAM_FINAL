from __future__ import annotations

from collections import Counter
from functools import lru_cache
from io import BytesIO
from pathlib import Path
import sys
import threading
import time
from typing import Any

from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[4]
CV_RECOGNIZER_DIR = REPO_ROOT / "cv_recognizer"

from app.services.tray_config import (
    evaluate_tray_framing,
    get_tray_config,
    ignored_by_regions,
    rotate_bgr_image,
)

LOW_CONFIDENCE_THRESHOLD = 0.85
BASE_CLASSES = ("cylinder", "rectangular_box", "triangular_prism")
_inference_lock = threading.Lock()


@lru_cache(maxsize=1)
def get_recognizer():
    for _p in (str(REPO_ROOT), str(CV_RECOGNIZER_DIR)):
        if _p not in sys.path:
            sys.path.insert(0, _p)
    from slam_cv_recognizer import SLAMCVRecognizer

    fastsam_file = CV_RECOGNIZER_DIR / "FastSAM-s.pt"
    return SLAMCVRecognizer(
        yolo_path=str(CV_RECOGNIZER_DIR / "yolo11n_v5b_best.pt"),
        mnv3_path=str(CV_RECOGNIZER_DIR / "best.pth"),
        fastsam_path=str(fastsam_file) if fastsam_file.is_file() else None,
    )


def _decode_rgb(image_bytes: bytes) -> Image.Image:
    try:
        with Image.open(BytesIO(image_bytes)) as image:
            image.load()
            return image.copy().convert("RGB")
    except Exception as exc:
        raise ValueError(f"Invalid image: {exc}") from exc


def predict_image(
    image_bytes: bytes,
    rotate_deg: int | None = None,
    apply_ignore_regions: bool = False,
) -> dict[str, Any]:
    """apply_ignore_regions: drop fixed clutter (tray_config IGNORE_REGIONS, e.g. the camera
    mount post). Only valid for frames from the robot's own tray camera."""
    import cv2
    import numpy as np

    cfg = get_tray_config()
    rgb_image = _decode_rgb(image_bytes)
    bgr_image = cv2.cvtColor(np.asarray(rgb_image), cv2.COLOR_RGB2BGR)
    rot = cfg["CAMERA_ROTATE"] if rotate_deg is None else rotate_deg
    bgr_image = rotate_bgr_image(bgr_image, rot)
    img_h, img_w = bgr_image.shape[:2]

    start = time.perf_counter()
    with _inference_lock:
        raw_dets, _, _ = get_recognizer().recognize_scene(bgr_image)
    elapsed_ms = round((time.perf_counter() - start) * 1000, 2)

    detected_objects: list[dict[str, Any]] = []
    ignored_objects: list[dict[str, Any]] = []
    for det in raw_dets:
        bbox = [int(v) for v in det["bbox"]]
        if apply_ignore_regions and ignored_by_regions(bbox, img_w, img_h, cfg):
            # fixed clutter such as the camera mount post: never counted or dispatched
            ignored_objects.append({"class_name": det["class_name"], "bbox_xyxy": bbox})
            continue
        conf = float(det.get("confidence", 0.0))
        conf_pct = round(conf * 100.0, 2)
        cls_name = det["class_name"]
        is_foreign = cls_name not in BASE_CLASSES
        detected_objects.append({
            "id": len(detected_objects) + 1,
            "class_name": cls_name,
            "confidence_percent": conf_pct,
            "bbox_xyxy": bbox,
            "source": "slam_cv_hybrid",
            "needs_review": is_foreign or (conf < 0.65),
            "explanation": det.get("explanation", ""),
            "probabilities": det.get("probabilities") or {},
        })

    framing = evaluate_tray_framing(detected_objects, img_w, img_h, cfg)
    framing["ignored_objects"] = ignored_objects
    counts = dict(Counter(obj["class_name"] for obj in detected_objects))

    if len(detected_objects) >= 2:
        any_review = any(obj["needs_review"] for obj in detected_objects)
        avg_conf = round(
            sum(obj["confidence_percent"] for obj in detected_objects) / len(detected_objects),
            2,
        )
        probabilities = {
            name: round(
                max(
                    (obj["confidence_percent"] for obj in detected_objects if obj["class_name"] == name),
                    default=0.0,
                ),
                2,
            )
            for name in BASE_CLASSES
        }
        return {
            "predicted_class": f"{len(detected_objects)} vật thể",
            "confidence_percent": avg_conf,
            "probabilities_percent": probabilities,
            "inference_time_ms": elapsed_ms,
            "decision_status": "MULTI_OBJECT_DETECTED",
            "needs_review": any_review,
            "image_width": img_w,
            "image_height": img_h,
            "total_objects": len(detected_objects),
            "object_counts": counts,
            "detected_objects": detected_objects,
            **framing,
        }

    if len(detected_objects) == 1:
        obj = detected_objects[0]
        raw_probs = obj.get("probabilities") or {}
        probabilities = {
            name: round(float(raw_probs.get(name, 0.0)) * 100.0, 2)
            for name in BASE_CLASSES
        }
        if obj["class_name"] in BASE_CLASSES and probabilities.get(obj["class_name"], 0.0) == 0.0:
            probabilities[obj["class_name"]] = obj["confidence_percent"]
        reliable = not obj["needs_review"] and obj["confidence_percent"] >= LOW_CONFIDENCE_THRESHOLD * 100.0
        return {
            "predicted_class": obj["class_name"],
            "confidence_percent": obj["confidence_percent"],
            "probabilities_percent": probabilities,
            "inference_time_ms": elapsed_ms,
            "decision_status": "CLASSIFIED" if reliable else "NEEDS_REVIEW",
            "needs_review": not reliable,
            "image_width": img_w,
            "image_height": img_h,
            "total_objects": 1,
            "object_counts": counts,
            "detected_objects": detected_objects,
            **framing,
        }

    return {
        "predicted_class": None,
        "confidence_percent": 0.0,
        "probabilities_percent": {name: 0.0 for name in BASE_CLASSES},
        "inference_time_ms": elapsed_ms,
        "decision_status": "NO_OBJECT",
        "needs_review": True,
        "image_width": img_w,
        "image_height": img_h,
        "total_objects": 0,
        "object_counts": {},
        "detected_objects": [],
        **framing,
    }
