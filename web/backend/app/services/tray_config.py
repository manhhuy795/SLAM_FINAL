from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

REPO_ROOT = Path(__file__).resolve().parents[4]
TRAY_CONFIG_PATH = REPO_ROOT / "cv_recognizer" / "tray_config.yaml"

BORDER_TOUCH_PX = 5
BORDER_WARNING_TEXT = "Vật nằm sát mép ảnh — dời vào giữa khay"
PLACEMENT_WARNING_TEXT = "Đặt tối đa 2 vật trên khay, cách nhau ≥ 2 cm"

_DEFAULTS: dict[str, Any] = {
    "TRAY_WIDTH_CM": 25.0,
    "TRAY_DEPTH_CM": 21.0,
    "LOWER_TIERS_CM": 20.0,
    "CAMERA_HEIGHT_CM": 24.0,
    "VIEW_WIDTH_CM": 33.0,
    "VIEW_DEPTH_CM": 18.5,
    "MAX_ITEMS_PER_TRIP": 2,
    "MIN_ITEM_GAP_CM": 2.0,
    "CAMERA_ROTATE": 0,
    "CAPTURE_SETTLE_SEC": 0.5,
    "CAPTURE_FLUSH_FRAMES": 3,
    "IGNORE_MIN_OVERLAP": 0.6,
}

_INT_KEYS = {"MAX_ITEMS_PER_TRIP", "CAMERA_ROTATE", "CAPTURE_FLUSH_FRAMES"}

_VALID_ROTATES = {0, 90, 180, 270}


def normalize_camera_rotate(value: Any) -> int:
    deg = int(value) % 360
    if deg not in _VALID_ROTATES:
        raise ValueError(f"Unsupported CAMERA_ROTATE={value}; expected one of 0, 90, 180, 270")
    return deg


def _parse_ignore_regions(value: Any) -> list[list[float]]:
    """IGNORE_REGIONS: list of [x1, y1, x2, y2] image fractions (0..1, after CAMERA_ROTATE)."""
    regions: list[list[float]] = []
    for item in value or []:
        if not isinstance(item, (list, tuple)) or len(item) != 4:
            raise ValueError(f"IGNORE_REGIONS entry must be [x1, y1, x2, y2] in 0..1, got {item!r}")
        x1, y1, x2, y2 = (min(1.0, max(0.0, float(v))) for v in item)
        if x2 <= x1 or y2 <= y1:
            raise ValueError(f"IGNORE_REGIONS entry has no area: {item!r}")
        regions.append([x1, y1, x2, y2])
    return regions


def get_tray_config(config_path: Path | None = None) -> dict[str, Any]:
    """Load Tier-3 tray & camera framing config from YAML with env-var overrides."""
    path = config_path or TRAY_CONFIG_PATH
    cfg = dict(_DEFAULTS)
    raw: Any = None
    if path.is_file():
        with path.open("r", encoding="utf-8") as fh:
            raw = yaml.safe_load(fh) or {}
        if isinstance(raw, dict):
            for key in _DEFAULTS:
                if key in raw and raw[key] is not None:
                    cfg[key] = int(raw[key]) if key in _INT_KEYS else float(raw[key])

    for key in _DEFAULTS:
        env_val = os.getenv(key)
        if env_val is not None and env_val.strip() != "":
            cfg[key] = int(env_val) if key in _INT_KEYS else float(env_val)

    cfg["IGNORE_REGIONS"] = _parse_ignore_regions(raw.get("IGNORE_REGIONS") if isinstance(raw, dict) else None)
    cfg["IGNORE_MIN_OVERLAP"] = min(1.0, max(0.0, float(cfg["IGNORE_MIN_OVERLAP"])))
    cfg["CAMERA_ROTATE"] = normalize_camera_rotate(cfg["CAMERA_ROTATE"])
    cfg["CAPTURE_SETTLE_SEC"] = max(0.0, float(cfg["CAPTURE_SETTLE_SEC"]))
    cfg["CAPTURE_FLUSH_FRAMES"] = max(0, min(5, int(cfg["CAPTURE_FLUSH_FRAMES"])))
    return cfg


def rotate_bgr_image(img_bgr: Any, rotate_deg: int) -> Any:
    deg = normalize_camera_rotate(rotate_deg)
    if deg == 0:
        return img_bgr
    import cv2

    rotate_codes = {
        90: cv2.ROTATE_90_CLOCKWISE,
        180: cv2.ROTATE_180,
        270: cv2.ROTATE_90_COUNTERCLOCKWISE,
    }
    return cv2.rotate(img_bgr, rotate_codes[deg])


def rotate_jpeg_bytes(jpeg_bytes: bytes, rotate_deg: int) -> bytes:
    deg = normalize_camera_rotate(rotate_deg)
    if deg == 0:
        return jpeg_bytes
    import cv2
    import numpy as np

    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None or img.size == 0:
        return jpeg_bytes
    rotated = rotate_bgr_image(img, deg)
    ok, buf = cv2.imencode(".jpg", rotated, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
    return buf.tobytes() if ok else jpeg_bytes


def ignored_by_regions(
    bbox_xyxy: list[float],
    image_width: int,
    image_height: int,
    cfg: dict[str, Any] | None = None,
) -> bool:
    """True when >= IGNORE_MIN_OVERLAP of the box lies inside one fixed ignore region
    (e.g. the camera mount post), so it is dropped before counting/dispatch."""
    c = cfg or get_tray_config()
    regions = c.get("IGNORE_REGIONS") or []
    if not regions or image_width <= 0 or image_height <= 0:
        return False
    x1, y1, x2, y2 = (float(v) for v in bbox_xyxy)
    area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    if area <= 0.0:
        return False
    for rx1, ry1, rx2, ry2 in regions:
        ix = min(x2, rx2 * image_width) - max(x1, rx1 * image_width)
        iy = min(y2, ry2 * image_height) - max(y1, ry1 * image_height)
        if ix > 0 and iy > 0 and (ix * iy) / area >= float(c["IGNORE_MIN_OVERLAP"]):
            return True
    return False


def evaluate_tray_framing(
    detected_objects: list[dict[str, Any]],
    image_width: int,
    image_height: int,
    cfg: dict[str, Any] | None = None,
    border_px: int = BORDER_TOUCH_PX,
) -> dict[str, Any]:
    """Attach non-blocking border / item-count flags and warnings without altering classification."""
    c = cfg or get_tray_config()

    any_border = False
    for obj in detected_objects:
        bbox = obj.get("bbox_xyxy") or [0, 0, 0, 0]
        x1, y1, x2, y2 = [float(v) for v in bbox]
        touches_border = (
            x1 <= border_px
            or y1 <= border_px
            or x2 >= (image_width - border_px)
            or y2 >= (image_height - border_px)
        )
        obj["touches_border"] = touches_border
        if touches_border:
            any_border = True

    too_many_items = len(detected_objects) > int(c["MAX_ITEMS_PER_TRIP"])
    return {
        "touches_border": any_border,
        "border_warning": BORDER_WARNING_TEXT if any_border else None,
        "too_many_items": too_many_items,
        "placement_warning": PLACEMENT_WARNING_TEXT if too_many_items else None,
    }
