"""Two-stage experimental inference wrapper: Object Localization + Shape Classification.

Keeps foreground localization (`CameraIndependentObjectLocalizer`) and MobileNetV3-Small
classification (`ShapeClassifier`) strictly decoupled so each stage can be timed,
tested, and audited independently without altering the production predictor.
"""

from pathlib import Path
import time
from typing import Any, Dict, Optional, Union

from PIL import Image
import torch

from cv_inference.object_localizer import (
    CameraIndependentObjectLocalizer,
    LocalizationResult,
    LocalizationStatus,
)
from cv_inference.predictor import ShapeClassifier


class LocalizedShapeClassifier:
    """Experimental two-stage pipeline combining OpenCV localization and MobileNetV3-Small."""

    def __init__(
        self,
        checkpoint_path: Optional[Union[str, Path]] = None,
        device: Optional[Union[str, torch.device]] = None,
        localizer: Optional[CameraIndependentObjectLocalizer] = None,
        allow_truncated: bool = False,
    ):
        self.classifier = ShapeClassifier(checkpoint_path=checkpoint_path, device=device)
        self.localizer = localizer or CameraIndependentObjectLocalizer()
        self.allow_truncated = allow_truncated

    def predict_image(
        self,
        image_input: Union[str, Path, Image.Image],
        use_letterbox: bool = True,
        allow_truncated: Optional[bool] = None,
    ) -> Dict[str, Any]:
        """Localize foreground object first, then classify the localized crop if valid.

        Never silently classifies an arbitrary background crop when localization fails.
        """
        t0 = time.perf_counter()
        image_path_str = (
            str(image_input) if isinstance(image_input, (str, Path)) else "<PIL.Image>"
        )
        trunc_flag = self.allow_truncated if allow_truncated is None else allow_truncated

        loc_result: LocalizationResult = self.localizer.localize(
            image_input, allow_truncated=trunc_flag
        )

        if not loc_result.is_valid or loc_result.cropped_image is None:
            total_ms = (time.perf_counter() - t0) * 1000.0
            return {
                "success": False,
                "image_path": image_path_str,
                "predicted_class": None,
                "predicted_index": None,
                "confidence": 0.0,
                "class_probabilities": {
                    cls_name: 0.0 for cls_name in self.classifier.classes
                },
                "logits": {cls_name: 0.0 for cls_name in self.classifier.classes},
                "model_version": self.classifier.model_version,
                "localization": loc_result.to_dict(),
                "localization_time_ms": round(loc_result.localization_time_ms, 3),
                "classification_time_ms": 0.0,
                "total_time_ms": round(total_ms, 3),
                "error": f"Localization rejected ({loc_result.status.value}): {loc_result.reason}",
            }

        cls_result = self.classifier.predict_image(
            loc_result.cropped_image, use_letterbox=use_letterbox
        )
        total_ms = (time.perf_counter() - t0) * 1000.0
        cls_ms = float(cls_result.get("inference_time_ms", 0.0))

        return {
            **cls_result,
            "image_path": image_path_str,
            "localization": loc_result.to_dict(),
            "localization_time_ms": round(loc_result.localization_time_ms, 3),
            "classification_time_ms": round(cls_ms, 3),
            "total_time_ms": round(total_ms, 3),
        }
