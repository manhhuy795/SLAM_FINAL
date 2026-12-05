"""Predictor class for shape classification using MobileNetV3-Small."""

import logging
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Union

from PIL import Image
import torch
import torch.nn.functional as F

from cv_inference.config import CLASSES, MODEL_VERSION
from cv_inference.model import load_model
from cv_inference.preprocessing import preprocess_image

logger = logging.getLogger(__name__)

SUPPORTED_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


class ShapeClassifier:
    """Production inference wrapper for SLAM_KLTN 3-class shape classifier."""

    def __init__(
        self,
        checkpoint_path: Optional[Union[str, Path]] = None,
        device: Optional[Union[str, torch.device]] = None,
    ):
        self.model, self.metadata = load_model(checkpoint_path, device)
        self.device = next(self.model.parameters()).device
        self.classes: Sequence[str] = self.metadata.get("classes", CLASSES)
        self.model_version: str = str(
            self.metadata.get("model_version")
            or self.metadata.get("data_version", MODEL_VERSION)
        )
        self.image_size: int = int(self.metadata.get("image_size", 224))
        self.pad_rgb = tuple(self.metadata.get("pad_rgb", (128, 128, 128)))
        self.mean = tuple(self.metadata.get("mean", (0.485, 0.456, 0.406)))
        self.std = tuple(self.metadata.get("std", (0.229, 0.224, 0.225)))

    def predict_image(
        self,
        image_input: Union[str, Path, Image.Image],
        use_letterbox: bool = True,
    ) -> Dict[str, Any]:
        """Perform classification on a single image.

        Returns standard dictionary with prediction, confidence, all class
        probabilities, model version, and timing.
        """
        image_path_str = str(image_input) if isinstance(image_input, (str, Path)) else "<PIL.Image>"
        start_time = time.perf_counter()

        try:
            tensor = preprocess_image(
                image_input,
                target_size=self.image_size,
                pad_rgb=self.pad_rgb,
                mean=self.mean,
                std=self.std,
                use_letterbox=use_letterbox,
            ).to(self.device)

            with torch.no_grad():
                logits_tensor = self.model(tensor)
                probs_tensor = F.softmax(logits_tensor, dim=1)

            elapsed_ms = (time.perf_counter() - start_time) * 1000.0

            logits_list = logits_tensor[0].cpu().tolist()
            probs_list = probs_tensor[0].cpu().tolist()

            top_idx = int(torch.argmax(probs_tensor, dim=1)[0].item())
            top_class = self.classes[top_idx]
            top_conf = float(probs_list[top_idx])

            class_probabilities = {
                cls_name: float(probs_list[i])
                for i, cls_name in enumerate(self.classes)
            }
            class_logits = {
                cls_name: float(logits_list[i])
                for i, cls_name in enumerate(self.classes)
            }

            return {
                "success": True,
                "image_path": image_path_str,
                "predicted_class": top_class,
                "predicted_index": top_idx,
                "confidence": round(top_conf, 4),
                "class_probabilities": {k: round(v, 4) for k, v in class_probabilities.items()},
                "logits": {k: round(v, 4) for k, v in class_logits.items()},
                "model_version": self.model_version,
                "inference_time_ms": round(elapsed_ms, 2),
                "error": None,
            }

        except Exception as exc:
            elapsed_ms = (time.perf_counter() - start_time) * 1000.0
            logger.error(f"Inference failed for {image_path_str}: {exc}")
            return {
                "success": False,
                "image_path": image_path_str,
                "predicted_class": None,
                "predicted_index": None,
                "confidence": 0.0,
                "class_probabilities": {cls_name: 0.0 for cls_name in self.classes},
                "logits": {cls_name: 0.0 for cls_name in self.classes},
                "model_version": self.model_version,
                "inference_time_ms": round(elapsed_ms, 2),
                "error": str(exc),
            }

    def predict_batch(
        self,
        image_paths: Sequence[Union[str, Path]],
        use_letterbox: bool = True,
    ) -> List[Dict[str, Any]]:
        """Predict on an ordered sequence of image paths."""
        return [self.predict_image(p, use_letterbox=use_letterbox) for p in image_paths]

    def predict_directory(
        self,
        dir_path: Union[str, Path],
        recursive: bool = False,
        use_letterbox: bool = True,
    ) -> List[Dict[str, Any]]:
        """Find and predict on all supported images in a directory."""
        directory = Path(dir_path)
        if not directory.is_dir():
            raise NotADirectoryError(f"Directory not found: {dir_path}")

        pattern = "**/*" if recursive else "*"
        all_files = [
            f for f in directory.glob(pattern)
            if f.is_file() and f.suffix.lower() in SUPPORTED_EXTENSIONS
        ]
        all_files.sort()
        return self.predict_batch(all_files, use_letterbox=use_letterbox)
