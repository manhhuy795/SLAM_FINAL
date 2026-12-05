"""Configuration constants for MobileNetV3-Small CV inference."""

from pathlib import Path
from typing import List, Tuple

# Default paths
CV_DIR: Path = Path(__file__).resolve().parent
REPO_ROOT: Path = CV_DIR.parent
DEFAULT_CHECKPOINT_PATH: Path = CV_DIR / "best_v3.pth"
FALLBACK_CHECKPOINT_PATH: Path = REPO_ROOT / "models" / "best_v3.pth"

# Model architecture & classes verified from best_v3.pth checkpoint metadata
MODEL_ARCHITECTURE: str = "mobilenet_v3_small"
CLASSES: Tuple[str, ...] = ("cylinder", "rectangular_box", "triangular_prism")
NUM_CLASSES: int = len(CLASSES)
CLASS_TO_IDX: dict[str, int] = {cls_name: idx for idx, cls_name in enumerate(CLASSES)}
IDX_TO_CLASS: dict[int, str] = {idx: cls_name for idx, cls_name in enumerate(CLASSES)}

# Image preprocessing parameters verified from checkpoint
IMAGE_SIZE: int = 224
NORM_MEAN: Tuple[float, float, float] = (0.485, 0.456, 0.406)
NORM_STD: Tuple[float, float, float] = (0.229, 0.224, 0.225)
PAD_RGB: Tuple[int, int, int] = (128, 128, 128)

# Checkpoint metadata version
MODEL_VERSION: str = "v3_3sources_cylinder200_epoch6"
