"""Hybrid Vision Inference Service for SLAM_KLTN Web WMS.

Integrates `HybridCargoInferenceEngine` (`cv_inference/hybrid_engine.py`) into
FastAPI while strictly enforcing `DRY_RUN = True` and preserving full backward
compatibility with the existing `/vision/*` test endpoints.
"""

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
from PIL import Image
import torch

REPO_ROOT = Path(__file__).resolve().parents[4]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from cv_inference.config import IDX_TO_CLASS
from cv_inference.hybrid_engine import DecisionStatus, HybridCargoInferenceEngine
from cv_inference.preprocessing import safe_exif_transpose

ALLOWED_MIME_TYPES = {
    "image/jpeg",
    "image/jpg",
    "image/png",
    "image/webp",
}

MAX_FILE_SIZE_BYTES = 15 * 1024 * 1024  # 15 MB
MAX_IMAGE_DIMENSION = 5000  # 5000 x 5000 pixels

HYBRID_HISTORY_FILE = (
    REPO_ROOT
    / "cv_experiments"
    / "v4_inference_test"
    / "results"
    / "hybrid_inference_test_history.json"
)


class HybridVisionInferenceService:
    """Singleton service managing the Hybrid Multi-Model CV Engine in FastAPI."""

    _instance: Optional["HybridVisionInferenceService"] = None
    _lock = threading.Lock()

    def __init__(self) -> None:
        self.device = "cuda:0" if torch.cuda.is_available() else "cpu"
        self.engine: Optional[HybridCargoInferenceEngine] = None
        self.load_error: Optional[str] = None
        self._load_lock = threading.Lock()
        self.history: List[Dict[str, Any]] = []
        self._load_history_from_disk()

    @classmethod
    def get_instance(cls) -> "HybridVisionInferenceService":
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    cls._instance = cls()
        return cls._instance

    def load_engine(self) -> Tuple[bool, str]:
        with self._load_lock:
            if self.engine is not None:
                return True, "Hybrid engine already loaded"
            try:
                self.engine = HybridCargoInferenceEngine(
                    device=self.device, dry_run=True
                )
                self.load_error = None
                return True, "Hybrid engine loaded successfully"
            except Exception as exc:
                self.load_error = f"Failed to initialize HybridCargoInferenceEngine: {exc}"
                self.engine = None
                return False, self.load_error

    def get_model_info(self) -> Dict[str, Any]:
        yolo_v4d_path = REPO_ROOT / "models" / "yolo_v4" / "yolo11n_v4d_best.pt"
        yolo_v5b_path = REPO_ROOT / "models" / "yolo_v5" / "yolo11n_v5b_best.pt"
        mnv3_roi_path = REPO_ROOT / "models" / "mobilenet_v3_v5b_roi.pth"
        mnv3_v3_path = REPO_ROOT / "cv_inference" / "best_v3.pth"

        return {
            "model_name": "hybrid_v5b_v4d_mnv3_roi",
            "production_checkpoint_preserved": str(yolo_v4d_path),
            "exists": yolo_v4d_path.exists() and yolo_v5b_path.exists(),
            "is_loaded": self.engine is not None,
            "device": self.device,
            "cuda_available": torch.cuda.is_available(),
            "task": "hybrid_detect_classify_decision",
            "classes": IDX_TO_CLASS,
            "num_classes": len(IDX_TO_CLASS),
            "component_models": {
                "yolo_v5b": {
                    "path": str(yolo_v5b_path),
                    "exists": yolo_v5b_path.exists(),
                },
                "yolo_v4d": {
                    "path": str(yolo_v4d_path),
                    "exists": yolo_v4d_path.exists(),
                },
                "mobilenet_v3_roi": {
                    "path": str(mnv3_roi_path),
                    "exists": mnv3_roi_path.exists(),
                },
                "mobilenet_v3_v3_legacy": {
                    "path": str(mnv3_v3_path),
                    "exists": mnv3_v3_path.exists(),
                },
            },
            "decision_statuses": [
                DecisionStatus.AUTO_ACCEPTED.value,
                DecisionStatus.NEEDS_REVIEW.value,
                DecisionStatus.REJECTED.value,
            ],
            "load_error": self.load_error,
            "dry_run_enforced": True,
        }

    def predict_image_bytes(
        self,
        image_bytes: bytes,
        filename: str = "upload.jpg",
        content_type: str = "image/jpeg",
        conf_threshold: float = 0.50,
        iou_threshold: float = 0.45,
        source_tag: str = "UPLOAD_TEST",
    ) -> Dict[str, Any]:
        """Run Hybrid Inference & Decision Engine on uploaded image bytes (`DRY_RUN = True`)."""
        t0 = time.perf_counter()
        timestamp = datetime.utcnow().isoformat() + "Z"

        # 1. Validate file size
        if len(image_bytes) > MAX_FILE_SIZE_BYTES:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"File size ({len(image_bytes)/(1024*1024):.2f}MB) exceeds limit of 15MB",
                t0,
                filename,
                source_tag,
                timestamp,
            )

        # 2. Validate MIME type
        if content_type.lower() not in ALLOWED_MIME_TYPES:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Unsupported content type '{content_type}'. Allowed types: JPG, PNG, WebP",
                t0,
                filename,
                source_tag,
                timestamp,
            )

        # 3. Decode image (supporting EXIF transpose via PIL + OpenCV verification)
        try:
            import io

            with Image.open(io.BytesIO(image_bytes)) as raw_pil:
                img_pil = safe_exif_transpose(raw_pil).convert("RGB")
        except Exception as exc:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Image decoding failed: file is corrupt or not a valid image format ({exc})",
                t0,
                filename,
                source_tag,
                timestamp,
            )

        w, h = img_pil.size
        if w > MAX_IMAGE_DIMENSION or h > MAX_IMAGE_DIMENSION:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Image dimensions ({w}x{h}) exceed safety limit of {MAX_IMAGE_DIMENSION}x{MAX_IMAGE_DIMENSION}",
                t0,
                filename,
                source_tag,
                timestamp,
            )

        # 4. Ensure Hybrid Engine is loaded
        if self.engine is None:
            ok, err = self.load_engine()
            if not ok or self.engine is None:
                return self._build_error_response(
                    "INFERENCE_ERROR",
                    f"Hybrid engine load failure: {err}",
                    t0,
                    filename,
                    source_tag,
                    timestamp,
                )

        # 5. Run Hybrid Engine prediction
        try:
            hybrid_res = self.engine.predict(img_pil)
        except Exception as exc:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Hybrid inference failure: {exc}",
                t0,
                filename,
                source_tag,
                timestamp,
            )

        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        decision_status = hybrid_res["decision_status"]
        pred_cls = hybrid_res["predicted_class"]
        cls_id = hybrid_res["class_id"]
        conf = hybrid_res["confidence"]
        needs_review = hybrid_res["needs_review"]
        rule_id = hybrid_res["rule_id"]
        detections = hybrid_res.get("detections", [])
        primary_bbox = detections[0]["bbox_xyxy"] if detections else None

        # Map decision_status to legacy status for backward compatibility
        if decision_status == DecisionStatus.AUTO_ACCEPTED.value:
            legacy_status = "DETECTED"
        elif decision_status == DecisionStatus.NEEDS_REVIEW.value:
            legacy_status = "LOW_CONFIDENCE"
        else:
            if rule_id == "R2_MULTIPLE_OBJECTS_ON_TRAY":
                legacy_status = "MULTIPLE_DETECTIONS"
            else:
                legacy_status = "NO_VALID_DETECTION"

        response = {
            "model": "hybrid_v5b_v4d_mnv3_roi",
            # Required Section 4 WMS fields:
            "predicted_class": pred_cls,
            "model_predictions": hybrid_res["model_predictions"],
            "decision_status": decision_status,
            "confidence": conf,
            "needs_review": needs_review,
            "inference_latency_ms": elapsed_ms,
            # Additional decision metadata:
            "rule_id": rule_id,
            "reason": hybrid_res["reason"],
            "conflict_detected": hybrid_res["conflict_detected"],
            "conflict_summary": hybrid_res["conflict_summary"],
            "agreed_models": hybrid_res["agreed_models"],
            # Backward-compatible legacy fields:
            "status": legacy_status,
            "class_id": cls_id,
            "class_name": pred_cls,
            "bbox_xyxy": primary_bbox,
            "inference_ms": elapsed_ms,
            "image_width": w,
            "image_height": h,
            "total_detections": len(detections),
            "all_detections_count": len(detections),
            "detections": detections,
            "conf_threshold": conf_threshold,
            "iou_threshold": iou_threshold,
            "dry_run": True,
            "source_tag": source_tag,
            "filename": filename,
            "timestamp": timestamp,
            "message": hybrid_res["reason"],
        }

        self._record_history(response)
        return response

    def _build_error_response(
        self,
        status: str,
        message: str,
        start_time: float,
        filename: str,
        source_tag: str,
        timestamp: str,
    ) -> Dict[str, Any]:
        elapsed_ms = round((time.perf_counter() - start_time) * 1000.0, 2)
        resp = {
            "model": "hybrid_v5b_v4d_mnv3_roi",
            "predicted_class": None,
            "model_predictions": {},
            "decision_status": DecisionStatus.REJECTED.value,
            "confidence": 0.0,
            "needs_review": False,
            "inference_latency_ms": elapsed_ms,
            "rule_id": "R1_LOW_QUALITY_IMAGE",
            "reason": message,
            "conflict_detected": False,
            "conflict_summary": None,
            "agreed_models": [],
            "status": status,
            "class_id": None,
            "class_name": None,
            "bbox_xyxy": None,
            "inference_ms": elapsed_ms,
            "image_width": None,
            "image_height": None,
            "total_detections": 0,
            "all_detections_count": 0,
            "detections": [],
            "dry_run": True,
            "source_tag": source_tag,
            "filename": filename,
            "timestamp": timestamp,
            "error_detail": message,
            "message": message,
        }
        self._record_history(resp)
        return resp

    def _record_history(self, record: Dict[str, Any]) -> None:
        summary = {
            "id": len(self.history) + 1,
            "timestamp": record["timestamp"],
            "filename": record["filename"],
            "status": record["status"],
            "decision_status": record["decision_status"],
            "predicted_class": record["predicted_class"],
            "class_name": record["class_name"],
            "confidence": record["confidence"],
            "needs_review": record["needs_review"],
            "inference_latency_ms": record["inference_latency_ms"],
            "inference_ms": record["inference_ms"],
            "total_detections": record["total_detections"],
            "source_tag": record["source_tag"],
            "dry_run": True,
        }
        self.history.append(summary)
        if len(self.history) > 100:
            self.history.pop(0)

        try:
            HYBRID_HISTORY_FILE.parent.mkdir(parents=True, exist_ok=True)
            with open(HYBRID_HISTORY_FILE, "w", encoding="utf-8") as f:
                json.dump(self.history[-50:], f, indent=2)
        except Exception:
            pass

    def _load_history_from_disk(self) -> None:
        if HYBRID_HISTORY_FILE.exists():
            try:
                with open(HYBRID_HISTORY_FILE, "r", encoding="utf-8") as f:
                    self.history = json.load(f)
            except Exception:
                self.history = []

    def clear_history(self) -> None:
        self.history = []
        try:
            if HYBRID_HISTORY_FILE.exists():
                HYBRID_HISTORY_FILE.unlink()
        except Exception:
            pass


def get_hybrid_vision_service() -> HybridVisionInferenceService:
    return HybridVisionInferenceService.get_instance()
