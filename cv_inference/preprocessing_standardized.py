"""SLAM_KLTN — Standardized Preprocessing Module for MobileNetV3-Small.

Guarantees:
1. Strict EXIF orientation transpose via ImageOps.exif_transpose().
2. RGB color space consistency (converts any BGR/RGBA/Grayscale inputs to RGB).
3. Context-aware ROI crop: expands bounding box to square with pad_ratio context.
4. Idempotent Letterbox Padding: pads to target_size x target_size with neutral gray (114, 114, 114).
5. ImageNet normalization: Mean [0.485, 0.456, 0.406], Std [0.229, 0.224, 0.225].
6. ZERO double-crop and ZERO double-padding:
   - If an image is pre-cropped, it is only letterboxed (no second crop).
   - If an image is already 224x224, letterbox is an exact identity (no padding added).
"""

from __future__ import annotations

from pathlib import Path
from typing import Optional, Union

import numpy as np
from PIL import Image, ImageOps
import torch

IMAGE_SIZE = 224
NORM_MEAN = [0.485, 0.456, 0.406]
NORM_STD = [0.229, 0.224, 0.225]
PAD_RGB = (114, 114, 114)


def load_image_rgb(image_input: Union[str, Path, Image.Image, np.ndarray]) -> Image.Image:
    """Load an image and apply EXIF orientation transpose, returning RGB PIL Image."""
    if isinstance(image_input, Image.Image):
        img = image_input.copy()
    elif isinstance(image_input, np.ndarray):
        if image_input.ndim == 2:
            img = Image.fromarray(image_input).convert("RGB")
        elif image_input.shape[2] == 3:
            img = Image.fromarray(image_input)
        elif image_input.shape[2] == 4:
            img = Image.fromarray(image_input[:, :, :3])
        else:
            raise ValueError(f"Unsupported array shape: {image_input.shape}")
    else:
        path = Path(image_input)
        if not path.is_file():
            raise FileNotFoundError(f"Image file does not exist: {path}")
        with Image.open(path) as raw_img:
            img = ImageOps.exif_transpose(raw_img)
            return img.convert("RGB")

    img = ImageOps.exif_transpose(img)
    return img.convert("RGB")


def letterbox_pad(
    img: Image.Image,
    target_size: int = IMAGE_SIZE,
    pad_color: tuple[int, int, int] = PAD_RGB,
) -> Image.Image:
    """Resize image maintaining aspect ratio and pad to target_size x target_size.

    Idempotent: If img is already target_size x target_size, returns copy unchanged.
    """
    w, h = img.size
    if w == target_size and h == target_size:
        return img.copy()

    scale = float(target_size) / float(max(w, h))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))

    resized = img.resize((nw, nh), Image.Resampling.BILINEAR)
    canvas = Image.new("RGB", (target_size, target_size), pad_color)
    paste_x = (target_size - nw) // 2
    paste_y = (target_size - nh) // 2
    canvas.paste(resized, (paste_x, paste_y))
    return canvas


def crop_roi_with_context(
    img: Image.Image,
    bbox: tuple[int, int, int, int],
    pad_ratio: float = 0.14,
    target_size: int = IMAGE_SIZE,
    pad_color: tuple[int, int, int] = PAD_RGB,
) -> Image.Image:
    """Crop bounding box with context margin expanded to a square, then letterbox pad."""
    x1, y1, x2, y2 = bbox
    w, h = img.size
    bw = max(1, x2 - x1)
    bh = max(1, y2 - y1)
    side = max(bw, bh) * (1.0 + 2.0 * pad_ratio)
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)

    nx1 = max(0, int(round(cx - 0.5 * side)))
    ny1 = max(0, int(round(cy - 0.5 * side)))
    nx2 = min(w, int(round(cx + 0.5 * side)))
    ny2 = min(h, int(round(cy + 0.5 * side)))

    if nx2 <= nx1 or ny2 <= ny1:
        crop = img
    else:
        crop = img.crop((nx1, ny1, nx2, ny2))

    return letterbox_pad(crop, target_size=target_size, pad_color=pad_color)


def preprocess_for_mobilenet(
    image_input: Union[str, Path, Image.Image, np.ndarray],
    bbox: Optional[tuple[int, int, int, int]] = None,
    pad_ratio: float = 0.14,
    target_size: int = IMAGE_SIZE,
) -> torch.Tensor:
    """Preprocess image into normalized NCHW torch.Tensor for MobileNetV3-Small.

    - If bbox is given: crops from full image with context margin and pads to square.
    - If bbox is None: treats image_input as pre-cropped ROI, applying only letterbox pad.
    - Strictly prevents double-cropping or double-padding.
    """
    img = load_image_rgb(image_input)

    if bbox is not None:
        padded = crop_roi_with_context(img, bbox=bbox, pad_ratio=pad_ratio, target_size=target_size)
    else:
        padded = letterbox_pad(img, target_size=target_size, pad_color=PAD_RGB)

    arr = np.array(padded, dtype=np.float32) / 255.0
    arr = (arr - np.array(NORM_MEAN, dtype=np.float32)) / np.array(NORM_STD, dtype=np.float32)
    tensor = torch.from_numpy(arr).permute(2, 0, 1).unsqueeze(0).float()
    return tensor
