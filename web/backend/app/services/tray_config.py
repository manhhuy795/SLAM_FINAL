from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[4]
TRAY_CONFIG_PATH = REPO_ROOT / "cv_recognizer" / "tray_config.yaml"

BORDER_TOUCH_PX = 5
BORDER_WARNING_TEXT = "Vật nằm sát mép ảnh — đặt lại vào giữa khung đỏ"
PLACEMENT_WARNING_TEXT = "Đặt tối đa 2 vật trong khung đỏ, cách nhau ≥ 2 cm"

_DEFAULTS: dict[str, Any] = {
    "TRAY_WIDTH_CM": 25.0,
    "TRAY_DEPTH_CM": 21.0,
    "LOWER_TIERS_CM": 20.0,
    "ZONE_WIDTH_CM": 21.0,
    "ZONE_DEPTH_CM": 14.0,
    "CAMERA_HEIGHT_CM": 24.0,
    "VIEW_WIDTH_CM": 33.0,
    "VIEW_DEPTH_CM": 18.5,
    "MAX_ITEMS_PER_TRIP": 2,
    "MIN_ITEM_GAP_CM": 2.0,
    "CAMERA_ROTATE": 0,
    "CAPTURE_SETTLE_SEC": 0.5,
    "CAPTURE_FLUSH_FRAMES": 3,
}

_INT_KEYS = {"MAX_ITEMS_PER_TRIP", "CAMERA_ROTATE", "CAPTURE_FLUSH_FRAMES"}

_ROTATE_CODES = {
    0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


def normalize_camera_rotate(value: Any) -> int:
    deg = int(value) % 360
    if deg not in _ROTATE_CODES:
        raise ValueError(f"Unsupported CAMERA_ROTATE={value}; expected one of 0, 90, 180, 270")
    return deg


def get_tray_config(config_path: Path | None = None) -> dict[str, Any]:
    """Load Tier-3 tray & camera framing config from YAML with env-var overrides."""
    path = config_path or TRAY_CONFIG_PATH
    cfg = dict(_DEFAULTS)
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

    cfg["CAMERA_ROTATE"] = normalize_camera_rotate(cfg["CAMERA_ROTATE"])
    cfg["CAPTURE_SETTLE_SEC"] = max(0.0, float(cfg["CAPTURE_SETTLE_SEC"]))
    cfg["CAPTURE_FLUSH_FRAMES"] = max(0, min(5, int(cfg["CAPTURE_FLUSH_FRAMES"])))
    return cfg


def rotate_bgr_image(img_bgr: np.ndarray, rotate_deg: int) -> np.ndarray:
    code = _ROTATE_CODES[normalize_camera_rotate(rotate_deg)]
    if code is None:
        return img_bgr
    return cv2.rotate(img_bgr, code)


def rotate_jpeg_bytes(jpeg_bytes: bytes, rotate_deg: int) -> bytes:
    deg = normalize_camera_rotate(rotate_deg)
    if deg == 0:
        return jpeg_bytes
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None or img.size == 0:
        return jpeg_bytes
    rotated = rotate_bgr_image(img, deg)
    ok, buf = cv2.imencode(".jpg", rotated, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
    return buf.tobytes() if ok else jpeg_bytes


def compute_placement_zone_px(
    image_width: int,
    image_height: int,
    cfg: dict[str, Any] | None = None,
) -> dict[str, int]:
    """Convert ZONE_WIDTH_CM x ZONE_DEPTH_CM to a centered pixel box using VIEW_WIDTH_CM x VIEW_DEPTH_CM."""
    c = cfg or get_tray_config()
    if image_width <= 0 or image_height <= 0:
        return {"x1": 0, "y1": 0, "x2": 0, "y2": 0, "width": 0, "height": 0}

    px_per_cm_x = float(image_width) / float(c["VIEW_WIDTH_CM"])
    px_per_cm_y = float(image_height) / float(c["VIEW_DEPTH_CM"])
    zone_w = min(image_width, max(1, int(round(float(c["ZONE_WIDTH_CM"]) * px_per_cm_x))))
    zone_h = min(image_height, max(1, int(round(float(c["ZONE_DEPTH_CM"]) * px_per_cm_y))))
    x1 = max(0, int(round((image_width - zone_w) / 2.0)))
    y1 = max(0, int(round((image_height - zone_h) / 2.0)))
    x2 = min(image_width, x1 + zone_w)
    y2 = min(image_height, y1 + zone_h)
    return {
        "x1": x1,
        "y1": y1,
        "x2": x2,
        "y2": y2,
        "width": x2 - x1,
        "height": y2 - y1,
    }


def evaluate_tray_framing(
    detected_objects: list[dict[str, Any]],
    image_width: int,
    image_height: int,
    cfg: dict[str, Any] | None = None,
    border_px: int = BORDER_TOUCH_PX,
) -> dict[str, Any]:
    """Attach non-blocking border and placement-zone flags/warnings without altering classification."""
    c = cfg or get_tray_config()
    zone = compute_placement_zone_px(image_width, image_height, c)

    any_border = False
    any_outside = False
    for obj in detected_objects:
        bbox = obj.get("bbox_xyxy") or [0, 0, 0, 0]
        x1, y1, x2, y2 = [float(v) for v in bbox]
        touches_border = (
            x1 <= border_px
            or y1 <= border_px
            or x2 >= (image_width - border_px)
            or y2 >= (image_height - border_px)
        )
        outside_zone = (
            x1 < zone["x1"]
            or y1 < zone["y1"]
            or x2 > zone["x2"]
            or y2 > zone["y2"]
        )
        obj["touches_border"] = touches_border
        obj["outside_zone"] = outside_zone
        if touches_border:
            any_border = True
        if outside_zone:
            any_outside = True

    too_many_items = len(detected_objects) > int(c["MAX_ITEMS_PER_TRIP"])
    return {
        "placement_zone_px": zone,
        "touches_border": any_border,
        "border_warning": BORDER_WARNING_TEXT if any_border else None,
        "too_many_items": too_many_items,
        "outside_zone": any_outside,
        "placement_warning": PLACEMENT_WARNING_TEXT if (too_many_items or any_outside) else None,
    }
