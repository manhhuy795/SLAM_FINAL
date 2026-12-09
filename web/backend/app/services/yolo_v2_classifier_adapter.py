"""
YOLO V2 Classifier Adapter for SLAM_KLTN WRMS.

Implements the AgvPickupClassifier protocol:
predict_image(image_ref) -> dict with:
- success: bool
- predicted_class: str ("cylinder", "rectangular_box", "triangular_prism")
- confidence: float
- class_probabilities: dict[str, float]
- model_version: str

Design principles:
- Strict class mapping matching SLAM_KLTN policy.
- Tray ROI spatial gating (center-crop / bounding margin).
- Graceful error handling and deterministic outputs.
- Never directly mutates missions or controls robots.
"""

import os
import time
from pathlib import Path
from typing import Any, Dict, Optional

import cv2
import numpy as np
import torch
from ultralytics import YOLO

SUPPORTED_CLASSES = ("cylinder", "rectangular_box", "triangular_prism")


class YoloV2ClassifierAdapter:
    def __init__(
        self,
        weights_path: Optional[str] = None,
        conf_threshold: float = 0.40,
        iou_threshold: float = 0.50,
        roi_margin: Optional[float] = None,
        device: Optional[str] = None,
    ):
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        if roi_margin is None:
            roi_margin = float(os.getenv("YOLO_V2_ROI_MARGIN", "0.0"))
        self.roi_margin = max(0.0, min(0.45, float(roi_margin)))
        
        # Đường dẫn trọng số mặc định: YOLO11n V2 Hybrid (nội bộ trong repo)
        if weights_path is None:
            weights_path = str(Path(__file__).resolve().parents[4] / "weights" / "yolo_v2_checkpoints" / "yolo11n_v2_hybrid_best.pt")
                
        self.weights_path = str(weights_path)
        self.device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        self.model_version = "YOLO11n_V2_Hybrid"
        
        if os.path.exists(self.weights_path):
            self.model = YOLO(self.weights_path)
        else:
            self.model = None

    def predict_image(self, image_ref: str) -> Dict[str, Any]:
        """
        Dự đoán lớp hàng hóa từ đường dẫn tệp ảnh hoặc numpy array.
        """
        if self.model is None:
            return {
                "success": False,
                "error": f"Model weights not found at {self.weights_path}",
                "model_version": self.model_version
            }

        # Đọc ảnh từ đường dẫn
        if not os.path.exists(image_ref):
            return {
                "success": False,
                "error": f"Image file not found: {image_ref}",
                "model_version": self.model_version
            }

        image_bgr = cv2.imread(image_ref)
        if image_bgr is None:
            return {
                "success": False,
                "error": f"Failed to decode image: {image_ref}",
                "model_version": self.model_version
            }

        h, w = image_bgr.shape[:2]
        
        # Vùng ROI khay hàng
        rx1 = int(w * self.roi_margin)
        ry1 = int(h * self.roi_margin)
        rx2 = int(w * (1.0 - self.roi_margin))
        ry2 = int(h * (1.0 - self.roi_margin))

        # Chạy inference
        results = self.model.predict(
            image_bgr,
            conf=self.conf_threshold,
            iou=self.iou_threshold,
            device=self.device,
            verbose=False
        )[0]

        detections = []
        if results.boxes is not None and len(results.boxes) > 0:
            boxes = results.boxes.xyxy.cpu().numpy()
            confs = results.boxes.conf.cpu().numpy()
            clss = results.boxes.cls.cpu().numpy().astype(int)

            for box, conf, cls_id in zip(boxes, confs, clss):
                x1, y1, x2, y2 = box
                cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                
                # Lọc theo ROI khay hàng
                if rx1 <= cx <= rx2 and ry1 <= cy <= ry2:
                    cls_name = results.names.get(cls_id, f"unknown_{cls_id}")
                    if cls_name in SUPPORTED_CLASSES:
                        detections.append({
                            "class": cls_name,
                            "confidence": float(conf),
                            "box": [float(x1), float(y1), float(x2), float(y2)],
                            "area": float((x2 - x1) * (y2 - y1))
                        })

        if not detections:
            # Không phát hiện vật thể hợp lệ trong ROI
            return {
                "success": False,
                "error": "No valid cargo detected within tray ROI",
                "model_version": self.model_version
            }

        # Chọn vật thể có diện tích lớn nhất hoặc confidence cao nhất trong khay
        # Ưu tiên vật thể trung tâm khay
        detections.sort(key=lambda d: d["confidence"], reverse=True)
        top_det = detections[0]
        top_class = top_det["class"]
        top_conf = round(float(top_det["confidence"]), 4)

        # Tính toán phân phối xác suất class_probabilities thỏa mãn tổng = 1.0
        # Gán phần lớn xác suất cho top class, chia phần còn lại cho 2 class khác
        rem = round((1.0 - top_conf) / 2.0, 4)
        probs = {c: rem for c in SUPPORTED_CLASSES}
        probs[top_class] = round(1.0 - sum([v for k, v in probs.items() if k != top_class]), 4)

        return {
            "success": True,
            "predicted_class": top_class,
            "confidence": top_conf,
            "class_probabilities": probs,
            "model_version": self.model_version,
            "bounding_box": top_det["box"],
            "total_objects_in_tray": len(detections)
        }
