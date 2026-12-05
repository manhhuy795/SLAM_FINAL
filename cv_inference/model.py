"""Model construction and safe checkpoint loading for MobileNetV3-Small."""

import logging
from pathlib import Path
from typing import Any, Dict, Optional, Tuple, Union

import torch
import torch.nn as nn
from torchvision.models import mobilenet_v3_small

from cv_inference.config import (
    DEFAULT_CHECKPOINT_PATH,
    FALLBACK_CHECKPOINT_PATH,
    MODEL_ARCHITECTURE,
    NUM_CLASSES,
)

logger = logging.getLogger(__name__)


def build_model(num_classes: int = NUM_CLASSES) -> nn.Module:
    """Build MobileNetV3-Small architecture with custom linear classification head."""
    model = mobilenet_v3_small(weights=None)
    in_features = model.classifier[3].in_features
    model.classifier[3] = nn.Linear(in_features, num_classes)
    return model


def resolve_checkpoint_path(custom_path: Optional[Union[str, Path]] = None) -> Path:
    """Locate checkpoint file, checking custom path, default, and fallback locations."""
    if custom_path:
        p = Path(custom_path)
        if p.is_file():
            return p
        raise FileNotFoundError(f"Specified checkpoint not found: {custom_path}")

    if DEFAULT_CHECKPOINT_PATH.is_file():
        return DEFAULT_CHECKPOINT_PATH

    if FALLBACK_CHECKPOINT_PATH.is_file():
        return FALLBACK_CHECKPOINT_PATH

    raise FileNotFoundError(
        f"Checkpoint best_v3.pth not found at '{DEFAULT_CHECKPOINT_PATH}' "
        f"or '{FALLBACK_CHECKPOINT_PATH}'."
    )


def load_model(
    checkpoint_path: Optional[Union[str, Path]] = None,
    device: Optional[Union[str, torch.device]] = None,
) -> Tuple[nn.Module, Dict[str, Any]]:
    """Safely load trained MobileNetV3-Small weights into reconstructed model.

    Enforces weights_only=True and strict=True state_dict matching.
    """
    if device is None:
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    else:
        device = torch.device(device)

    ckpt_path = resolve_checkpoint_path(checkpoint_path)
    logger.info(f"Loading checkpoint from: {ckpt_path} on {device}")

    # Safe loading with weights_only=True
    ckpt_data = torch.load(ckpt_path, map_location=device, weights_only=True)

    metadata: Dict[str, Any] = {}
    if isinstance(ckpt_data, dict) and "model_state_dict" in ckpt_data:
        state_dict = ckpt_data["model_state_dict"]
        for k, v in ckpt_data.items():
            if k != "model_state_dict":
                metadata[k] = v
    elif isinstance(ckpt_data, dict):
        state_dict = ckpt_data
    else:
        raise TypeError(f"Unexpected checkpoint payload type: {type(ckpt_data)}")

    # Verify architecture metadata if present
    arch = metadata.get("architecture")
    if arch and arch != MODEL_ARCHITECTURE:
        raise ValueError(
            f"Checkpoint architecture '{arch}' does not match expected '{MODEL_ARCHITECTURE}'"
        )

    num_classes = len(metadata.get("classes", [])) or NUM_CLASSES
    model = build_model(num_classes=num_classes)

    # Strictly load state dict
    model.load_state_dict(state_dict, strict=True)
    model.to(device)
    model.eval()

    logger.info(
        f"Model strictly loaded with {num_classes} classes: "
        f"{metadata.get('classes', 'default')}"
    )
    return model, metadata
