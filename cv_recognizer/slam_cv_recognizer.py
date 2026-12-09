"""SLAM_KLTN — Unified Object Recognition Module (Modularized Facade).

Submodules:
- cv_common.py        : Constants, EXIF/letterbox preprocessing, Vietnamese log formatter
- cv_geometry.py      : LineSegment, GeometryAnalysisResult, reference_color_masks, GeometricAnalyzer
- cv_classifier.py    : HybridObjectClassifier (MobileNetV3 + OOD prototypes + geometry guard)
- cv_scene_helpers.py : _SceneHelperMixin (tray kit, nested box resolution, illumination)
- cv_open_set.py      : _OpenSetSegmentationMixin (FastSAM-s open-set & foreign object detection)
"""

from __future__ import annotations

from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple, Union

import cv2
import numpy as np
import torch
from ultralytics import FastSAM, YOLO

if __package__:
    from .cv_classifier import HybridObjectClassifier
    from .cv_common import (
        CLASSES,
        CLASS_COLORS_BGR,
        CLASS_DISPLAY_NAMES,
        IDX_TO_CLASS,
        IMAGENET_MEAN,
        IMAGENET_STD,
        PAD_RGB,
        _safe_exif_transpose,
        format_vietnamese_log,
        letterbox_pad,
        load_image_rgb,
        preprocess_for_mobilenet,
    )
    from .cv_geometry import (
        GeometricAnalyzer,
        GeometryAnalysisResult,
        LineSegment,
        reference_color_masks,
    )
    from .cv_open_set import _OpenSetSegmentationMixin
    from .cv_scene_helpers import _SceneHelperMixin
else:
    from cv_classifier import HybridObjectClassifier
    from cv_common import (
        CLASSES,
        CLASS_COLORS_BGR,
        CLASS_DISPLAY_NAMES,
        IDX_TO_CLASS,
        IMAGENET_MEAN,
        IMAGENET_STD,
        PAD_RGB,
        _safe_exif_transpose,
        format_vietnamese_log,
        letterbox_pad,
        load_image_rgb,
        preprocess_for_mobilenet,
    )
    from cv_geometry import (
        GeometricAnalyzer,
        GeometryAnalysisResult,
        LineSegment,
        reference_color_masks,
    )
    from cv_open_set import _OpenSetSegmentationMixin
    from cv_scene_helpers import _SceneHelperMixin


class SLAMCVRecognizer(_SceneHelperMixin, _OpenSetSegmentationMixin):
    """Unified multi-object scene recognizer: YOLO11n + MobileNetV3 + FastSAM-s + OOD + Geometry."""

    def __init__(
        self,
        yolo_path: Optional[Union[str, Path]] = None,
        mnv3_path: Optional[Union[str, Path]] = None,
        fastsam_path: Optional[Union[str, Path]] = None,
        device: Optional[str] = None,
        conf_threshold: float = 0.05,
    ):
        self.device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        self.conf_threshold = conf_threshold

        root = Path(__file__).resolve().parent
        search_dirs = [root, root / "cv_package", root.parent / "cv_package", root / "weights"]

        def find_file(name: str, explicit: Optional[Union[str, Path]]) -> Path:
            if explicit and Path(explicit).is_file():
                return Path(explicit).resolve()
            for d in search_dirs:
                cand = d / name
                if cand.is_file():
                    return cand.resolve()
            return root / name

        self.yolo_path = find_file("yolo11n_v5b_best.pt", yolo_path)
        self.mnv3_path = find_file("best.pth", mnv3_path)
        self.fastsam_path = find_file("FastSAM-s.pt", fastsam_path)

        print(f"[SLAMCVRecognizer] Khởi tạo trên thiết bị: {self.device}...")
        print(f"  - Trọng số YOLO11n: {self.yolo_path.name}")
        print(f"  - Trọng số MobileNetV3: {self.mnv3_path.name}")

        self.detector = YOLO(str(self.yolo_path))
        self.classifier = HybridObjectClassifier(self.mnv3_path, device=self.device)
        self.fastsam: Optional[FastSAM] = None
        if self.fastsam_path.is_file():
            try:
                self.fastsam = FastSAM(str(self.fastsam_path))
                print(f"  - Trọng số FastSAM-s (Open-Set): {self.fastsam_path.name}")
            except Exception as exc:
                print(f"  - [WARN] Không thể nạp FastSAM-s ({exc}), dùng chế độ dự phòng.")
        print("[SLAMCVRecognizer] Sẵn sàng nhận diện đa vật thể!\n")

    @staticmethod
    def _detect_uniform_padding_roi(img_bgr: np.ndarray) -> Tuple[int, int, int, int]:
        """Tự động phát hiện và tách khung ảnh thật khi đầu vào có viền đệm màu đơn sắc đồng nhất (zoom-out ảo / letterbox)."""
        h, w = img_bgr.shape[:2]
        if h < 80 or w < 80:
            return (0, 0, w, h)
        strips = np.concatenate([
            img_bgr[:2, :, :].reshape(-1, 3),
            img_bgr[-2:, :, :].reshape(-1, 3),
            img_bgr[:, :2, :].reshape(-1, 3),
            img_bgr[:, -2:, :].reshape(-1, 3),
        ], axis=0)
        pad_bgr = np.median(strips, axis=0).astype(np.int16)
        edge_match = np.mean(np.max(np.abs(strips.astype(np.int16) - pad_bgr), axis=1) <= 6)
        if edge_match < 0.92:
            return (0, 0, w, h)

        non_pad = np.max(np.abs(img_bgr.astype(np.int16) - pad_bgr), axis=2) > 8
        row_frac = non_pad.mean(axis=1)
        col_frac = non_pad.mean(axis=0)
        ys = np.where(row_frac >= 0.02)[0]
        xs = np.where(col_frac >= 0.02)[0]
        if len(ys) < 64 or len(xs) < 64:
            return (0, 0, w, h)

        ry1, ry2 = int(ys[0]), int(ys[-1]) + 1
        rx1, rx2 = int(xs[0]), int(xs[-1]) + 1
        rw, rh = rx2 - rx1, ry2 - ry1
        area_ratio = float(rw * rh) / float(w * h)
        if rw < 64 or rh < 64 or area_ratio > 0.88 or area_ratio < 0.08:
            return (0, 0, w, h)
        outer_mask = np.ones((h, w), dtype=bool)
        outer_mask[ry1:ry2, rx1:rx2] = False
        if float(np.mean(~non_pad[outer_mask])) < 0.96:
            return (0, 0, w, h)
        if float(non_pad[ry1:ry2, rx1:rx2].mean()) < 0.35:
            return (0, 0, w, h)
        inner_gray = cv2.cvtColor(img_bgr[ry1:ry2, rx1:rx2], cv2.COLOR_BGR2GRAY)
        if float(inner_gray.std()) < 12.0 or len(np.unique(inner_gray)) < 40:
            return (0, 0, w, h)
        return (rx1, ry1, rx2, ry2)

    def recognize_scene(
        self, img_bgr: np.ndarray, pad_ratio: float = 0.0, detect_foreign_objects: bool = True
    ) -> Tuple[List[Dict[str, Any]], np.ndarray, float]:
        """Nhận diện toàn bộ vật thể trên 1 khung cảnh khay hàng (bao gồm phát hiện vật thể lạ)."""
        t0 = time.perf_counter()
        img_bgr = self._normalize_bgr_frame(img_bgr)
        original = img_bgr
        rx1, ry1, rx2, ry2 = self._detect_uniform_padding_roi(original)
        orig_roi = original[ry1:ry2, rx1:rx2]
        img_bgr = orig_roi
        h_img, w_img = img_bgr.shape[:2]
        if max(w_img, h_img) > 1024:
            scale = 1024 / max(w_img, h_img)
            img_bgr = cv2.resize(orig_roi, (max(1, round(w_img * scale)), max(1, round(h_img * scale))),
                                 interpolation=cv2.INTER_AREA)
            h_img, w_img = img_bgr.shape[:2]
        balanced = self._balance_tray_illumination(img_bgr)
        # 1. Quét tìm vị trí vật thể bằng YOLO11n
        yolo_res = self.detector(
            img_bgr, conf=self.conf_threshold, agnostic_nms=True, iou=0.45, verbose=False
        )[0]
        raw_boxes_with_confs = []
        for b in yolo_res.boxes:
            xyxy = tuple(b.xyxy[0].cpu().numpy().astype(int))
            conf = float(b.conf[0])
            raw_boxes_with_confs.append((xyxy, conf))

        is_kit, _ = self._detect_physical_tray_kit(
            balanced, num_raw_boxes=len(raw_boxes_with_confs)
        )

        # 2. Xử lý phân rã Bbox gộp và lọc vách ma đối với khay thực tế
        refined_boxes_with_confs = []
        mx_in = max(12, int(round(w_img * 0.06)))
        my_in = max(12, int(round(h_img * 0.06)))
        for (x1, y1, x2, y2), conf in raw_boxes_with_confs:
            bw = x2 - x1
            bh = y2 - y1
            crop = balanced[y1:y2, x1:x2]
            if crop.size == 0:
                continue

            if is_kit:
                hsv_c = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
                fg_ratio = np.mean((hsv_c[:, :, 1] > 45) & (hsv_c[:, :, 2] > 40))
                in_safe_interior = (x1 > mx_in and y1 > my_in and x2 < w_img - mx_in and y2 < h_img - my_in)
                keep_achromatic_cand = bool(
                    in_safe_interior
                    and conf >= 0.35
                    and float(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY).std()) >= 25.0
                )
                if not keep_achromatic_cand:
                    if fg_ratio < 0.12 and min(bw, bh) < 300:
                        continue
                    if fg_ratio < 0.08:
                        continue

                sub_boxes = self._split_merged_box_by_color(balanced, (x1, y1, x2, y2))
                if sub_boxes is not None:
                    for s_box, _ in sub_boxes:
                        refined_boxes_with_confs.append((s_box, conf))
                    continue

            refined_boxes_with_confs.append(((x1, y1, x2, y2), conf))

        # 3. Bóc tách các hộp bị dính/lồng nhau bằng non-destructive NMS (giữ lại yolo_conf)
        resolved_with_confs = self._resolve_nested_boxes(
            refined_boxes_with_confs, h_img=h_img, w_img=w_img, return_confs=True
        )

        # 3B. Phát hiện vật thể lạ tổng quát trên khay (Open-Set, không phụ thuộc màu) bằng FastSAM-s
        if not detect_foreign_objects:
            candidate_items = [(box, conf, False, None) for box, conf in resolved_with_confs]
        elif self.fastsam is not None:
            candidate_items = self._segment_candidates(img_bgr, resolved_with_confs)
        else:
            extras, absorbed = self._detect_unmatched_foreign_objects(img_bgr, resolved_with_confs)
            candidate_items = [(box, conf, False, None) for i, (box, conf) in enumerate(resolved_with_confs)
                               if i not in absorbed]
            candidate_items.extend((box, conf, unmatched, None) for box, conf, unmatched in extras)

        candidate_items.sort(key=lambda item: (item[0][0], item[0][1]))

        detected_objects = []
        vis_img = original.copy()

        # 4. Phân loại từng vật thể trên khay (kèm kiểm định OOD / vật thể lạ)
        for (x1, y1, x2, y2), yconf, is_unmatched, mask in candidate_items:
            w_box = x2 - x1
            h_box = y2 - y1
            pad_x = int(w_box * pad_ratio)
            pad_y = int(h_box * pad_ratio)

            cx1 = max(0, x1 - pad_x)
            cy1 = max(0, y1 - pad_y)
            cx2 = min(w_img, x2 + pad_x)
            cy2 = min(h_img, y2 + pad_y)

            crop = balanced[cy1:cy2, cx1:cx2]
            if crop.size == 0 or crop.shape[0] < 12 or crop.shape[1] < 12:
                continue

            # Lọc nhiễu box ma trên mặt khay trống đồng nhất khi độ tự tin YOLO rất thấp
            if not is_unmatched and yconf < 0.35:
                crop_gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                if float(crop_gray.std()) < 10.0:
                    continue

            touches_border = (x1 <= 5 or y1 <= 5 or x2 >= w_img - 5 or y2 >= h_img - 5)
            info = self.classifier.classify_crop(
                crop,
                raw_crop=img_bgr[cy1:cy2, cx1:cx2],
                touches_border=touches_border,
                yolo_conf=yconf,
                unmatched_by_yolo=is_unmatched,
                foreground_mask=mask[cy1:cy2, cx1:cx2] if mask is not None else None,
                detect_foreign_objects=detect_foreign_objects,
            )

            # Chỉ áp dụng xác nhận màu bộ mẫu cho vật thể HỢP LỆ (không ghi đè vật thể lạ!)
            model_conf = max(info.get("probabilities", {}).values(), default=0.0)
            if (is_kit or (mask is not None and model_conf < 0.95)) and info.get("class_name") != "unknown":
                masks = reference_color_masks(crop)
                r_c = int(np.sum(masks["cylinder"]))
                y_c = int(np.sum(masks["triangular_prism"]))
                p_c = int(np.sum(masks["rectangular_box"]))

                dom_cls = None
                crop_px = max(1, crop.shape[0] * crop.shape[1])
                min_color_px = max(8000, int(0.22 * crop_px))
                if r_c > 1.5 * max(y_c, p_c) and r_c >= min_color_px:
                    dom_cls = "cylinder"
                elif y_c > 1.5 * max(r_c, p_c) and y_c >= min_color_px:
                    dom_cls = "triangular_prism"
                elif p_c > 1.5 * max(r_c, y_c) and p_c >= min_color_px:
                    dom_cls = "rectangular_box"

                if dom_cls:
                    info["class_name"] = dom_cls
                    info["confidence"] = 0.98
                    info["decision_type"] = f"COLOR_KIT_CONFIRMED_{dom_cls.upper()}"
                    info["explanation"] = f"Xác nhận qua quang phổ màu vật thể thực tế: {CLASS_DISPLAY_NAMES.get(dom_cls, dom_cls)}."
                    info["probabilities"] = {
                        "cylinder": 0.98 if dom_cls == "cylinder" else 0.01,
                        "rectangular_box": 0.98 if dom_cls == "rectangular_box" else 0.01,
                        "triangular_prism": 0.98 if dom_cls == "triangular_prism" else 0.01,
                    }

            info["object_id"] = len(detected_objects) + 1
            info["bbox"] = [int(x1), int(y1), int(x2), int(y2)]
            detected_objects.append(info)

        # 5. Điều phối và tối ưu hóa tính nhất quán toàn cục (bảo toàn vật thể lạ)

        # 6. Triệt tiêu trùng lặp đối với các lớp chuẩn trong khay thực tế
        # 6B. Gộp/loại bỏ các box vật thể lạ con nằm lọt hẳn bên trong 1 box vật thể lạ lớn hơn (như 2 miếng đệm chuột nằm trong thân chuột)
        if sum(1 for o in detected_objects if o.get("class_name") == "unknown") > 1:
            filtered_objs = []
            unk_boxes = [
                (i, o["bbox"], (o["bbox"][2] - o["bbox"][0]) * (o["bbox"][3] - o["bbox"][1]))
                for i, o in enumerate(detected_objects)
                if o.get("class_name") == "unknown"
            ]
            for i, o in enumerate(detected_objects):
                if o.get("class_name") != "unknown":
                    filtered_objs.append(o)
                    continue
                bx1, by1, bx2, by2 = o["bbox"]
                b_area = max(1, (bx2 - bx1) * (by2 - by1))
                is_inner = False
                for j, (ox1, oy1, ox2, oy2), o_area in unk_boxes:
                    if j == i or o_area <= b_area * 1.25:
                        continue
                    inter = max(0, min(bx2, ox2) - max(bx1, ox1)) * max(0, min(by2, oy2) - max(by1, oy1))
                    if inter / b_area >= 0.70:
                        is_inner = True
                        break
                if not is_inner:
                    filtered_objs.append(o)
            detected_objects = filtered_objs

        # Đánh lại số thứ tự và ghi log tiếng Việt chi tiết cho từng vật thể
        rh, rw = orig_roi.shape[:2]
        for i_obj, info in enumerate(detected_objects, 1):
            info["object_id"] = i_obj
            x1, y1, x2, y2 = info["bbox"]
            info["bbox"] = [
                rx1 + round(x1 * rw / w_img),
                ry1 + round(y1 * rh / h_img),
                rx1 + round(x2 * rw / w_img),
                ry1 + round(y2 * rh / h_img),
            ]
            info["vietnamese_log"] = format_vietnamese_log(info)

        # 7. Vẽ bounding box công nghệ cao lên ảnh kết quả
        for info in detected_objects:
            x1, y1, x2, y2 = info["bbox"]
            w_box = x2 - x1
            h_box = y2 - y1
            cname = info["class_name"]
            conf = info["confidence"]
            color = CLASS_COLORS_BGR.get(cname, (180, 180, 180))
            cv2.rectangle(vis_img, (x1, y1), (x2, y2), color, 2)

            # 4 góc nổi bật
            c_len = max(8, int(min(w_box, h_box) * 0.15))
            cv2.line(vis_img, (x1, y1), (x1 + c_len, y1), color, 3)
            cv2.line(vis_img, (x1, y1), (x1, y1 + c_len), color, 3)
            cv2.line(vis_img, (x2, y1), (x2 - c_len, y1), color, 3)
            cv2.line(vis_img, (x2, y1), (x2, y1 + c_len), color, 3)
            cv2.line(vis_img, (x1, y2), (x1 + c_len, y2), color, 3)
            cv2.line(vis_img, (x1, y2), (x1, y2 - c_len), color, 3)
            cv2.line(vis_img, (x2, y2), (x2 - c_len, y2), color, 3)
            cv2.line(vis_img, (x2, y2), (x2, y2 - c_len), color, 3)

            disp_name = CLASS_DISPLAY_NAMES.get(cname, cname)
            is_alert = cname in ("unknown", "obstacle")
            badge_text = f"[!] {disp_name} [{conf*100:.0f}%]" if is_alert else f"{disp_name} [{conf*100:.0f}%]"
            txt_color = (255, 255, 255) if is_alert else (0, 0, 0)
            (tw, th), _ = cv2.getTextSize(badge_text, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            ty1 = max(0, y1 - th - 8)
            cv2.rectangle(vis_img, (x1, ty1), (x1 + tw + 8, ty1 + th + 6), color, -1)
            cv2.putText(vis_img, badge_text, (x1 + 4, ty1 + th + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.45, txt_color, 1, cv2.LINE_AA)

        latency_ms = (time.perf_counter() - t0) * 1000.0
        return detected_objects, vis_img, latency_ms


__all__ = [
    "CLASSES",
    "IDX_TO_CLASS",
    "CLASS_DISPLAY_NAMES",
    "CLASS_COLORS_BGR",
    "IMAGENET_MEAN",
    "IMAGENET_STD",
    "PAD_RGB",
    "_safe_exif_transpose",
    "load_image_rgb",
    "letterbox_pad",
    "preprocess_for_mobilenet",
    "LineSegment",
    "GeometryAnalysisResult",
    "reference_color_masks",
    "GeometricAnalyzer",
    "HybridObjectClassifier",
    "format_vietnamese_log",
    "SLAMCVRecognizer",
]
