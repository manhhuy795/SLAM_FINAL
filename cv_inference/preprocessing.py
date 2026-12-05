"""Image preprocessing pipeline matching checkpoint specifications."""

from pathlib import Path
from typing import Tuple, Union

import torch
from PIL import Image, ImageOps
import torchvision.transforms.functional as TF

from cv_inference.config import IMAGE_SIZE, NORM_MEAN, NORM_STD, PAD_RGB


ORIENTATION_MAP = {
    1: None,
    2: Image.Transpose.FLIP_LEFT_RIGHT,
    3: Image.Transpose.ROTATE_180,
    4: Image.Transpose.FLIP_TOP_BOTTOM,
    5: Image.Transpose.TRANSPOSE,
    6: Image.Transpose.ROTATE_270,
    7: Image.Transpose.TRANSVERSE,
    8: Image.Transpose.ROTATE_90,
}


def safe_exif_transpose(img: Image.Image) -> Image.Image:
    """Transpose image based on EXIF orientation without Pillow tobytes rational zero division."""
    try:
        return ImageOps.exif_transpose(img)
    except Exception:
        try:
            exif = img.getexif()
            orient = exif.get(274, 1)
            method = ORIENTATION_MAP.get(orient)
            if method is not None:
                return img.transpose(method)
        except Exception:
            pass
        return img


def load_image_rgb(image_path: Union[str, Path]) -> Image.Image:
    """Load an image file safely, resolve EXIF orientation, and convert to RGB."""
    path = Path(image_path)
    if not path.is_file():
        raise FileNotFoundError(f"Image file does not exist: {image_path}")

    with Image.open(path) as img:
        img_transposed = safe_exif_transpose(img)
        return img_transposed.convert("RGB")


def letterbox_pad(
    img: Image.Image,
    target_size: int = IMAGE_SIZE,
    pad_color: Tuple[int, int, int] = PAD_RGB,
) -> Image.Image:
    """Resize image preserving aspect ratio and pad to target_size x target_size."""
    w, h = img.size
    if w <= 0 or h <= 0:
        raise ValueError(f"Invalid image dimensions: {w}x{h}")

    scale = target_size / max(w, h)
    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))

    resized = img.resize((new_w, new_h), Image.Resampling.BILINEAR)

    # Create padded square canvas
    canvas = Image.new("RGB", (target_size, target_size), pad_color)
    paste_x = (target_size - new_w) // 2
    paste_y = (target_size - new_h) // 2
    canvas.paste(resized, (paste_x, paste_y))
    return canvas


def preprocess_image(
    image: Union[str, Path, Image.Image],
    target_size: int = IMAGE_SIZE,
    pad_rgb: Tuple[int, int, int] = PAD_RGB,
    mean: Tuple[float, float, float] = NORM_MEAN,
    std: Tuple[float, float, float] = NORM_STD,
    use_letterbox: bool = True,
) -> torch.Tensor:
    """Preprocess image into normalized PyTorch tensor with batch dimension (1, 3, H, W)."""
    if isinstance(image, (str, Path)):
        img = load_image_rgb(image)
    elif isinstance(image, Image.Image):
        img = image.convert("RGB")
    else:
        raise TypeError(f"Expected file path or PIL.Image, got {type(image)}")

    if use_letterbox:
        img_processed = letterbox_pad(img, target_size=target_size, pad_color=pad_rgb)
    else:
        img_processed = img.resize((target_size, target_size), Image.Resampling.BILINEAR)

    # Convert to Tensor (scales [0, 255] to [0.0, 1.0])
    tensor = TF.to_tensor(img_processed)

    # Normalize
    tensor = TF.normalize(tensor, mean=list(mean), std=list(std))

    # Add batch dimension: (3, H, W) -> (1, 3, H, W)
    return tensor.unsqueeze(0)
