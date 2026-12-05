"""
YOLO V4-D Inference Service for SLAM_KLTN Web WMS.
Author: CV Integration Engineering Team

Design & Safety Principles:
- Singleton lazy-loading (model loaded once into memory, never reloaded per request).
- Model path configurable via WRMS_YOLO_V4_PATH, fallback to models/yolo_v4/yolo11n_v4d_best.pt.
- Support CPU and CUDA auto-selection.
- Strict class mapping: {0: 'cylinder', 1: 'rectangular_box', 2: 'triangular_prism'}.
- Strictly DRY_RUN = True for all testing endpoints: zero task/mission creation, zero robot dispatch.
- Robust input validation: MIME type check, 15MB file size limit, 5000x5000 resolution limit, corrupt image recovery.
- Standardized response schema with statuses:
  DETECTED, NO_VALID_DETECTION, MULTIPLE_DETECTIONS, LOW_CONFIDENCE, INFERENCE_ERROR.
"""

import os
import time
import json
import threading
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import torch
from ultralytics import YOLO

SUPPORTED_CLASSES = {
    0: "cylinder",
    1: "rectangular_box",
    2: "triangular_prism"
}

ALLOWED_MIME_TYPES = {
    "image/jpeg",
    "image/jpg",
    "image/png",
    "image/webp"
}

MAX_FILE_SIZE_BYTES = 15 * 1024 * 1024  # 15 MB
MAX_IMAGE_DIMENSION = 5000  # 5000 x 5000 pixels

HISTORY_FILE = Path(__file__).resolve().parents[4] / "cv_experiments" / "v4_inference_test" / "results" / "inference_test_history.json"


class YoloV4InferenceService:
    _instance: Optional["YoloV4InferenceService"] = None
    _lock = threading.Lock()

    def __init__(self):
        # Resolve model path
        env_path = os.getenv("WRMS_YOLO_V4_PATH")
        if env_path:
            self.model_path = Path(env_path)
        else:
            base_dir = Path(__file__).resolve().parents[4]
            self.model_path = base_dir / "models" / "yolo_v4" / "yolo11n_v4d_best.pt"

        self.device = "cuda:0" if torch.cuda.is_available() else "cpu"
        self.model: Optional[YOLO] = None
        self.load_error: Optional[str] = None
        self._load_lock = threading.Lock()
        self.history: List[Dict[str, Any]] = []
        self._load_history_from_disk()

    @classmethod
    def get_instance(cls) -> "YoloV4InferenceService":
        if cls._instance is None:
            with cls._lock:
                if cls._instance is None:
                    cls._instance = cls()
        return cls._instance

    @property
    def is_loaded(self) -> bool:
        return self.model is not None

    def load_model(self) -> Tuple[bool, str]:
        with self._load_lock:
            if self.model is not None:
                return True, "Model already loaded"

            if not self.model_path.exists():
                self.load_error = f"Checkpoint not found at: {self.model_path}"
                return False, self.load_error

            try:
                print(f"[YoloV4Service] Loading checkpoint: {self.model_path} on device: {self.device}")
                self.model = YOLO(str(self.model_path))
                # Validate model task and names
                if self.model.task != "detect":
                    self.load_error = f"Invalid model task: {self.model.task}, expected 'detect'"
                    self.model = None
                    return False, self.load_error

                self.load_error = None
                print(f"[YoloV4Service] Checkpoint loaded successfully. Classes: {self.model.names}")
                return True, "Model loaded successfully"
            except Exception as e:
                self.load_error = f"Failed to load YOLO model: {str(e)}"
                self.model = None
                return False, self.load_error

    def get_model_info(self) -> Dict[str, Any]:
        is_loaded = self.model is not None
        return {
            "model_name": "yolo11n_v4d",
            "model_path": str(self.model_path),
            "exists": self.model_path.exists(),
            "is_loaded": is_loaded,
            "device": self.device,
            "cuda_available": torch.cuda.is_available(),
            "gpu_name": torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
            "task": "detect",
            "classes": SUPPORTED_CLASSES,
            "num_classes": len(SUPPORTED_CLASSES),
            "default_conf": 0.50,
            "default_iou": 0.45,
            "load_error": self.load_error,
            "dry_run_enforced": True
        }

    def predict_image_bytes(
        self,
        image_bytes: bytes,
        filename: str = "upload.jpg",
        content_type: str = "image/jpeg",
        conf_threshold: float = 0.50,
        iou_threshold: float = 0.45,
        source_tag: str = "UPLOAD_TEST"
    ) -> Dict[str, Any]:
        """
        Executes safe inference on image bytes under DRY_RUN = True.
        Never dispatches missions or robot commands.
        """
        start_time = time.perf_counter()
        timestamp = datetime.utcnow().isoformat() + "Z"

        # 1. Validation: File Size
        if len(image_bytes) > MAX_FILE_SIZE_BYTES:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"File size ({len(image_bytes)/(1024*1024):.2f}MB) exceeds limit of 15MB",
                start_time, filename, source_tag, timestamp
            )

        # 2. Validation: MIME Type
        if content_type.lower() not in ALLOWED_MIME_TYPES:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Unsupported content type '{content_type}'. Allowed types: JPG, PNG, WebP",
                start_time, filename, source_tag, timestamp
            )

        # 3. Validation: Decode Image
        try:
            nparr = np.frombuffer(image_bytes, np.uint8)
            img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            if img is None:
                return self._build_error_response(
                    "INFERENCE_ERROR",
                    "Image decoding failed: file is corrupt or not a valid image format",
                    start_time, filename, source_tag, timestamp
                )
        except Exception as e:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Corrupt image decoding error: {str(e)}",
                start_time, filename, source_tag, timestamp
            )

        h, w = img.shape[:2]
        if h > MAX_IMAGE_DIMENSION or w > MAX_IMAGE_DIMENSION:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Image dimensions ({w}x{h}) exceed safety limit of {MAX_IMAGE_DIMENSION}x{MAX_IMAGE_DIMENSION}",
                start_time, filename, source_tag, timestamp
            )

        # 4. Ensure Model is Loaded
        if self.model is None:
            ok, err = self.load_model()
            if not ok:
                return self._build_error_response(
                    "INFERENCE_ERROR",
                    f"Model load failure: {err}",
                    start_time, filename, source_tag, timestamp
                )

        # 5. Run Prediction
        try:
            # We predict at lower floor conf (e.g. 0.10) to distinguish NO_DETECTION from LOW_CONFIDENCE
            pred_conf_floor = min(0.10, conf_threshold)
            results = self.model.predict(
                img,
                conf=pred_conf_floor,
                iou=iou_threshold,
                device=self.device,
                verbose=False
            )[0]
        except Exception as e:
            return self._build_error_response(
                "INFERENCE_ERROR",
                f"Ultralytics inference failure: {str(e)}",
                start_time, filename, source_tag, timestamp
            )

        elapsed_ms = (time.perf_counter() - start_time) * 1000.0

        # 6. Parse Detections
        boxes = results.boxes
        all_detections = []
        for b in boxes:
            c_id = int(b.cls.item())
            conf_val = float(b.conf.item())
            xyxy = [round(float(v), 1) for v in b.xyxy[0].tolist()]
            xywhn = [round(float(v), 4) for v in b.xywhn[0].tolist()]
            all_detections.append({
                "class_id": c_id,
                "class_name": SUPPORTED_CLASSES.get(c_id, f"unknown_{c_id}"),
                "confidence": round(conf_val, 4),
                "bbox_xyxy": xyxy,
                "bbox_xywhn": xywhn
            })

        # Detections satisfying user conf_threshold
        high_conf_detections = [d for d in all_detections if d["confidence"] >= conf_threshold]

        if len(all_detections) == 0:
            status = "NO_VALID_DETECTION"
            primary_cls_id = None
            primary_cls_name = None
            primary_conf = 0.0
            primary_bbox = None
        elif len(high_conf_detections) == 0:
            status = "LOW_CONFIDENCE"
            # Return top floor detection for inspector feedback, but marked LOW_CONFIDENCE
            top_det = max(all_detections, key=lambda x: x["confidence"])
            primary_cls_id = top_det["class_id"]
            primary_cls_name = top_det["class_name"]
            primary_conf = top_det["confidence"]
            primary_bbox = top_det["bbox_xyxy"]
        elif len(high_conf_detections) == 1:
            status = "DETECTED"
            primary_det = high_conf_detections[0]
            primary_cls_id = primary_det["class_id"]
            primary_cls_name = primary_det["class_name"]
            primary_conf = primary_det["confidence"]
            primary_bbox = primary_det["bbox_xyxy"]
        else:
            status = "MULTIPLE_DETECTIONS"
            top_det = max(high_conf_detections, key=lambda x: x["confidence"])
            primary_cls_id = top_det["class_id"]
            primary_cls_name = top_det["class_name"]
            primary_conf = top_det["confidence"]
            primary_bbox = top_det["bbox_xyxy"]

        response = {
            "model": "yolo11n_v4d",
            "status": status,
            "class_id": primary_cls_id,
            "class_name": primary_cls_name,
            "confidence": primary_conf,
            "bbox_xyxy": primary_bbox,
            "inference_ms": round(elapsed_ms, 2),
            "image_width": w,
            "image_height": h,
            "total_detections": len(high_conf_detections),
            "all_detections_count": len(all_detections),
            "detections": high_conf_detections if high_conf_detections else all_detections,
            "conf_threshold": conf_threshold,
            "iou_threshold": iou_threshold,
            "dry_run": True,
            "source_tag": source_tag,
            "filename": filename,
            "timestamp": timestamp,
            "message": self._get_status_message(status, primary_cls_name, primary_conf, len(high_conf_detections))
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
        timestamp: str
    ) -> Dict[str, Any]:
        elapsed_ms = (time.perf_counter() - start_time) * 1000.0
        resp = {
            "model": "yolo11n_v4d",
            "status": status,
            "class_id": None,
            "class_name": None,
            "confidence": 0.0,
            "bbox_xyxy": None,
            "inference_ms": round(elapsed_ms, 2),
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
            "message": message
        }
        self._record_history(resp)
        return resp

    def _get_status_message(self, status: str, cls_name: Optional[str], conf: float, count: int) -> str:
        if status == "DETECTED":
            return f"Successfully detected {cls_name} with confidence {conf:.2f}"
        elif status in ["NO_VALID_DETECTION", "NO_DETECTION"]:
            return "Không có phát hiện hợp lệ trên ngưỡng tin cậy (No valid detection above confidence threshold)"
        elif status == "LOW_CONFIDENCE":
            return f"Detected candidate {cls_name} ({conf:.2f}) below confidence threshold"
        elif status == "MULTIPLE_DETECTIONS":
            return f"Ambiguity: {count} valid objects detected. Robotic pickup requires single item."
        return "Inference completed"

    def _record_history(self, record: Dict[str, Any]):
        # Keep in memory (last 100)
        summary = {
            "id": len(self.history) + 1,
            "timestamp": record["timestamp"],
            "filename": record["filename"],
            "status": record["status"],
            "class_name": record["class_name"],
            "confidence": record["confidence"],
            "inference_ms": record["inference_ms"],
            "total_detections": record["total_detections"],
            "source_tag": record["source_tag"],
            "dry_run": True
        }
        self.history.append(summary)
        if len(self.history) > 100:
            self.history.pop(0)

        # Persist to disk
        try:
            HISTORY_FILE.parent.mkdir(parents=True, exist_ok=True)
            with open(HISTORY_FILE, "w", encoding="utf-8") as f:
                json.dump(self.history[-50:], f, indent=2)
        except Exception:
            pass

    def _load_history_from_disk(self):
        if HISTORY_FILE.exists():
            try:
                with open(HISTORY_FILE, "r", encoding="utf-8") as f:
                    self.history = json.load(f)
            except Exception:
                self.history = []

    def clear_history(self):
        self.history = []
        try:
            if HISTORY_FILE.exists():
                HISTORY_FILE.unlink()
        except Exception:
            pass


# Singleton accessor
def get_yolo_v4_service() -> YoloV4InferenceService:
    return YoloV4InferenceService.get_instance()
