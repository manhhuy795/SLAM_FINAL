"""Shared constants, image preprocessing, and Vietnamese log formatting for SLAM_KLTN CV."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Tuple, Union

import cv2
import numpy as np
from PIL import Image, ImageOps
import torch

CLASSES = ["cylinder", "rectangular_box", "triangular_prism"]
IDX_TO_CLASS = {0: "cylinder", 1: "rectangular_box", 2: "triangular_prism"}

CLASS_DISPLAY_NAMES = {
    "rectangular_box": "Hop chu nhat",
    "triangular_prism": "Lang tru tam giac",
    "cylinder": "Hinh tru",
    "unknown": "Vat the la",
    "obstacle": "Chuong ngai vat",
}

CLASS_COLORS_BGR = {
    "rectangular_box": (113, 204, 46),   # Xanh ngọc lục bảo
    "triangular_prism": (155, 89, 182),  # Tím tím hồng
    "cylinder": (52, 140, 235),          # Cam vàng
    "unknown": (45, 45, 235),            # Đỏ cảnh báo vật thể lạ trên khay
    "obstacle": (0, 85, 255),            # Đỏ cam cảnh báo chướng ngại vật trên Line
}

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
PAD_RGB = (114, 114, 114)


def _safe_exif_transpose(raw_img: Image.Image) -> Image.Image:
    """Xoay ảnh theo EXIF tag 274 an toàn (tránh ZeroDivisionError trên thẻ rational lỗi)."""
    try:
        return ImageOps.exif_transpose(raw_img)
    except Exception:
        try:
            exif = raw_img.getexif()
            orientation = exif.get(274, 1) if exif else 1
            if orientation == 3:
                return raw_img.rotate(180, expand=True)
            if orientation == 6:
                return raw_img.rotate(270, expand=True)
            if orientation == 8:
                return raw_img.rotate(90, expand=True)
        except Exception:
            pass
        return raw_img.copy()

def load_image_rgb(image_input: Union[str, Path, Image.Image, np.ndarray], is_bgr: bool = True) -> Image.Image:
    """Nạp ảnh chuẩn sang PIL Image RGB (áp dụng exif_transpose an toàn)."""
    if isinstance(image_input, Image.Image):
        img = image_input.copy()
    elif isinstance(image_input, np.ndarray):
        arr = image_input
        if arr.size == 0:
            raise ValueError("Mảng numpy rỗng.")
        if arr.ndim == 2:
            img = Image.fromarray(arr).convert("RGB")
        elif arr.ndim == 3:
            if is_bgr and arr.shape[2] == 3:
                arr = cv2.cvtColor(arr, cv2.COLOR_BGR2RGB)
            elif is_bgr and arr.shape[2] == 4:
                arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2RGB)
            img = Image.fromarray(arr[:, :, :3] if arr.shape[2] >= 3 else arr)
        else:
            raise ValueError(f"Không hỗ trợ mảng {arr.ndim} chiều.")
    else:
        path = Path(image_input)
        if not path.is_file():
            raise FileNotFoundError(f"File ảnh không tồn tại: {path}")
        with Image.open(path) as raw_img:
            img = _safe_exif_transpose(raw_img)
            return img.convert("RGB")
    return _safe_exif_transpose(img).convert("RGB")

def letterbox_pad(
    img: Image.Image,
    target_size: int = 224,
    pad_color: Tuple[int, int, int] = PAD_RGB,
) -> Image.Image:
    """Thêm viền đệm xám trung tính (114,114,114) bảo toàn tỉ lệ hình học của vật thể."""
    w, h = img.size
    if w <= 0 or h <= 0:
        raise ValueError(f"Kích thước ảnh không hợp lệ: {w}x{h}")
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

def preprocess_for_mobilenet(
    img: Image.Image,
    device: str = "cpu",
    target_size: int = 224,
) -> torch.Tensor:
    """Chuẩn hóa ảnh thành Tensor NCHW cho MobileNetV3."""
    padded = letterbox_pad(img, target_size=target_size, pad_color=PAD_RGB)
    arr = np.array(padded, dtype=np.float32) / 255.0
    arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
    tensor = torch.from_numpy(arr).permute(2, 0, 1).unsqueeze(0).float().to(device)
    return tensor

def format_vietnamese_log(info: Dict[str, Any]) -> str:
    """Tạo chuỗi nhật ký chẩn đoán kỹ thuật bằng Tiếng Việt chi tiết cho 1 vật thể."""
    cname = info.get("class_name", "")
    dname = CLASS_DISPLAY_NAMES.get(cname, cname)
    conf = info.get("confidence", 0.0) * 100.0
    oid = info.get("object_id", 1)
    bbox = info.get("bbox", [])
    bw = bbox[2] - bbox[0] if len(bbox) == 4 else 0
    bh = bbox[3] - bbox[1] if len(bbox) == 4 else 0
    probs = info.get("probabilities", {})
    geo = info.get("geometry", {})
    proto_sim = info.get("proto_similarity")
    yolo_c = info.get("yolo_confidence")

    lines = []
    if cname == "obstacle":
        warn_prefix = "[CẢNH BÁO CHƯỚNG NGẠI VẬT TRÊN LINE] "
    elif cname == "unknown":
        warn_prefix = "[CẢNH BÁO VẬT THỂ LẠ] "
    else:
        warn_prefix = ""
    lines.append(f"{warn_prefix}Vật thể #{oid}: [{dname}] — Độ tin cậy: {conf:.1f}%")
    lines.append(f"  + Tọa độ (Bbox): {bbox} | Kích thước: {bw}x{bh} px")
    if probs:
        p_cyl = probs.get("cylinder", 0.0) * 100.0
        p_box = probs.get("rectangular_box", 0.0) * 100.0
        p_pri = probs.get("triangular_prism", 0.0) * 100.0
        lines.append(f"  + Xác suất MobileNetV3: [Hình trụ: {p_cyl:.1f}% | Hộp chữ nhật: {p_box:.1f}% | Lăng trụ tam giác: {p_pri:.1f}%]")
    if proto_sim is not None or yolo_c is not None:
        ps_txt = f"{proto_sim:.2f}" if proto_sim is not None else "N/A"
        yc_txt = f"{yolo_c*100:.1f}%" if yolo_c is not None else "N/A"
        lines.append(f"  + Kiểm định OOD: Độ tương đồng đặc trưng (Cosine)={ps_txt} | Độ tự tin YOLO={yc_txt}")
    if isinstance(geo, dict):
        ext = geo.get("extent", 0.0)
        circ = geo.get("circularity", 0.0)
        sol = geo.get("solidity", 0.0)
        hole = geo.get("hole_area_ratio", 0.0)
        min_a = geo.get("min_angle", 0.0)
        rt = geo.get("right_angles", 0)
        lines.append(
            f"  + Đo đạc hình học: Extent={ext:.2f} | Độ đặc (Solidity)={sol:.2f} | Độ tròn={circ:.2f} | Tỉ lệ lỗ={hole*100:.1f}% | Góc nhọn nhất={min_a:.1f}° | Góc vuông={rt}"
        )
    lines.append(f"  + Cơ chế quyết định: {info.get('decision_type', '')}")
    lines.append(f"  + Giải thích chi tiết: {info.get('explanation', '')}")
    return "\n".join(lines)
