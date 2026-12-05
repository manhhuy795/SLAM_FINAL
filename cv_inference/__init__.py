"""SLAM_KLTN Computer Vision Image Classification Module."""

from cv_inference.config import CLASSES, MODEL_ARCHITECTURE, MODEL_VERSION
from cv_inference.model import build_model, load_model
from cv_inference.predictor import ShapeClassifier
from cv_inference.preprocessing import preprocess_image

__all__ = [
    "CLASSES",
    "MODEL_ARCHITECTURE",
    "MODEL_VERSION",
    "build_model",
    "load_model",
    "preprocess_image",
    "ShapeClassifier",
]
