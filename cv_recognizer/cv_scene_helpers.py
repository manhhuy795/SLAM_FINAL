"""Tray illumination, box nesting/splitting, and rim helper mixin for SLAMCVRecognizer."""

from __future__ import annotations

from typing import List, Optional, Tuple

import cv2
import numpy as np

if __package__:
    from .cv_geometry import reference_color_masks
else:
    from cv_geometry import reference_color_masks


class _SceneHelperMixin:
    """Internal scene & tray geometry helpers mixed into SLAMCVRecognizer."""

    def _resolve_nested_boxes(
        self,
        raw_boxes: Union[List[Tuple[int, int, int, int]], List[Tuple[Tuple[int, int, int, int], float]]],
        h_img: int = 721,
        w_img: int = 1280,
        return_confs: bool = False,
    ) -> Union[List[Tuple[int, int, int, int]], List[Tuple[Tuple[int, int, int, int], float]]]:
        """Bóc tách các bounding box và loại bỏ nhiễu biên/nhiễu lồng nhau bằng non-destructive NMS."""
        if not raw_boxes:
            return []

        # Chuẩn hóa format: [(bbox, conf)]
        items = []
        for elem in raw_boxes:
            if len(elem) == 2 and isinstance(elem[0], (tuple, list)):
                items.append((tuple(int(v) for v in elem[0]), float(elem[1])))
            elif len(elem) == 4:
                items.append((tuple(int(v) for v in elem), 1.0))

        # Sắp xếp theo confidence giảm dần
        items.sort(key=lambda x: x[1], reverse=True)
        kept = []

        for b, conf in items:
            x1, y1, x2, y2 = b
            bw = x2 - x1
            bh = y2 - y1
            if bw < 40 or bh < 40:
                continue

            aspect = max(bw, bh) / max(1, min(bw, bh))
            touches_border = (x1 <= 5 or y1 <= 5 or x2 >= w_img - 5 or y2 >= h_img - 5)
            # Loại bỏ dải mép cạnh viền ảnh, thanh ray rác
            if aspect >= 2.5 and touches_border and min(bw, bh) < 180:
                continue
            if x1 <= 5 and y1 <= 5 and (bw < 180 or bh < 180):
                continue

            area_b = bw * bh
            # Loại bỏ box ảo bao trùm toàn bộ mặt khay trống (>85% hoặc >70% khi độ tin cậy yếu)
            if area_b > 0.85 * max(1, h_img * w_img) or (area_b > 0.70 * max(1, h_img * w_img) and conf < 0.40):
                continue
            overlap = False
            split_cand = None
            for k, _ in kept:
                kx1, ky1, kx2, ky2 = k
                ix1 = max(x1, kx1)
                iy1 = max(y1, ky1)
                ix2 = min(x2, kx2)
                iy2 = min(y2, ky2)
                iw = max(0, ix2 - ix1)
                ih = max(0, iy2 - iy1)
                inter = iw * ih
                area_k = (kx2 - kx1) * (ky2 - ky1)
                iou = inter / max(1, area_b + area_k - inter)
                containment = inter / max(1, min(area_b, area_k))

                # Kiểm tra trường hợp b bao trùm k và có phần dư độc lập đáng kể (như Panel 4)
                if area_b > 1.4 * area_k and (inter / max(1, area_k)) > 0.70:
                    if (y2 - ky2) >= 80 and bw >= 60:
                        rem_box = (x1, max(y1, ky2 - 10), x2, y2)
                        rw, rh = rem_box[2] - rem_box[0], rem_box[3] - rem_box[1]
                        if rw >= 40 and rh >= 40 and (max(rw, rh) / min(rw, rh)) < 2.5:
                            split_cand = rem_box
                            break
                    elif (ky1 - y1) >= 80 and bw >= 60:
                        rem_box = (x1, y1, x2, min(y2, ky1 + 10))
                        rw, rh = rem_box[2] - rem_box[0], rem_box[3] - rem_box[1]
                        if rw >= 40 and rh >= 40 and (max(rw, rh) / min(rw, rh)) < 2.5:
                            split_cand = rem_box
                            break

                if iou > 0.45 or containment > 0.85:
                    overlap = True
                    break

            if split_cand is not None:
                sc_overlap = False
                sc_area = (split_cand[2] - split_cand[0]) * (split_cand[3] - split_cand[1])
                for k, _ in kept:
                    kx1, ky1, kx2, ky2 = k
                    ix1 = max(split_cand[0], kx1)
                    iy1 = max(split_cand[1], ky1)
                    ix2 = min(split_cand[2], kx2)
                    iy2 = min(split_cand[3], ky2)
                    iw = max(0, ix2 - ix1)
                    ih = max(0, iy2 - iy1)
                    inter = iw * ih
                    area_k = (kx2 - kx1) * (ky2 - ky1)
                    if (inter / max(1, sc_area + area_k - inter)) > 0.40:
                        sc_overlap = True
                        break
                if not sc_overlap:
                    kept.append((split_cand, conf))
            elif not overlap:
                kept.append((b, conf))

        kept.sort(key=lambda x: (x[0][0], x[0][1]))
        if return_confs:
            return kept
        return [b for b, _ in kept]

    @staticmethod
    def _count_crop_lines(crop_bgr: np.ndarray) -> int:
        if crop_bgr.size == 0 or crop_bgr.shape[0] < 16 or crop_bgr.shape[1] < 16:
            return 0
        gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 30, 90)
        lines = cv2.HoughLinesP(edges, 1, np.pi / 180, 25, minLineLength=25, maxLineGap=10)
        return len(lines) if lines is not None else 0

    @staticmethod
    def _detect_physical_tray_kit(
        img_bgr: np.ndarray, num_raw_boxes: int = 2
    ) -> Tuple[bool, Dict[str, int]]:
        """Phát hiện xem ảnh có phải là khay vật thể thực tế với bộ 3 khối (Đỏ, Vàng, Hồng) hay không."""
        if num_raw_boxes < 2:
            return False, {}
        hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
        if float(np.mean(hsv[:, :, 2])) < 85:
            return False, {}
        total = img_bgr.shape[0] * img_bgr.shape[1]
        masks = reference_color_masks(img_bgr)
        red_count = int(np.sum(masks["cylinder"]))
        yellow_count = int(np.sum(masks["triangular_prism"]))
        pink_count = int(np.sum(masks["rectangular_box"]))
        r_pct = red_count / total
        y_pct = yellow_count / total
        p_pct = pink_count / total
        active_colors = sum([r_pct >= 0.035, y_pct >= 0.035, p_pct >= 0.025])
        is_kit = (active_colors >= 2) and (r_pct >= 0.035 or y_pct >= 0.035)
        return is_kit, {"red": red_count, "yellow": yellow_count, "pink": pink_count}

    @staticmethod
    def _split_merged_box_by_color(
        img_bgr: np.ndarray, bbox: Tuple[int, int, int, int]
    ) -> Optional[List[Tuple[Tuple[int, int, int, int], str]]]:
        """Tự động phân rã bounding box bị gộp nhiều vật thể bằng phân cụm màu sắc HSV."""
        x1, y1, x2, y2 = bbox
        crop = img_bgr[y1:y2, x1:x2]
        h_c, w_c = crop.shape[:2]
        area_c = h_c * w_c
        if area_c < 40000:
            return None

        masks = reference_color_masks(crop)

        counts = {cls: int(np.sum(m)) for cls, m in masks.items()}
        significant = [cls for cls, cnt in counts.items() if cnt > max(20000, int(area_c * 0.16))]

        if len(significant) < 2:
            return None

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (11, 11))
        sub_boxes = []
        for cls in significant:
            m = masks[cls].astype(np.uint8)
            m_clean = cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel)
            m_clean = cv2.morphologyEx(m_clean, cv2.MORPH_CLOSE, kernel)

            cnts, _ = cv2.findContours(m_clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not cnts:
                continue
            best_cnt = max(cnts, key=cv2.contourArea)
            if cv2.contourArea(best_cnt) < 5000:
                continue
            bx, by, bw, bh = cv2.boundingRect(best_cnt)
            if bw < 50 or bh < 50:
                continue

            gx1 = max(0, x1 + bx - 10)
            gy1 = max(0, y1 + by - 10)
            gx2 = min(img_bgr.shape[1], x1 + bx + bw + 10)
            gy2 = min(img_bgr.shape[0], y1 + by + bh + 10)
            sub_boxes.append(((gx1, gy1, gx2, gy2), cls))

        return sub_boxes if len(sub_boxes) >= 2 else None

    @staticmethod
    def _tray_outline(surfaces, candidates):
        """A tray floor borders the cargo silhouettes and extends between them."""
        anchors = [mask[::4, ::4].copy() for _, conf, _, mask in candidates
                   if mask is not None and conf >= 0.30 and cv2.countNonZero(mask) > 0.025 * mask.size]
        kernel = np.ones((5, 5), np.uint8)
        rims = [cv2.dilate(mask, kernel) - mask for mask in anchors]
        best_score, best_outline, best_surface = 0, None, None
        for surface, conf in surfaces:
            _, labels, stats, _ = cv2.connectedComponentsWithStats(surface)
            # Cargo can divide a visible floor into several disconnected regions.
            substantial = stats[:, cv2.CC_STAT_AREA] > 0.02 * surface.size
            substantial[0] = False
            surface = substantial[labels].astype(np.uint8)
            if not surface.any():
                continue
            if not anchors:
                contours, _ = cv2.findContours(surface, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                outer = max(contours, key=cv2.contourArea)
                quad = cv2.approxPolyDP(outer, 0.025 * cv2.arcLength(outer, True), True)
                x, y, w, h = cv2.boundingRect(quad)
                if (len(quad) == 4 and cv2.isContourConvex(quad) and cv2.contourArea(quad) > 0.32 * surface.size
                        and x > 0 and y > 0 and x+w < surface.shape[1] and y+h < surface.shape[0]
                        and conf > best_score):
                    best_score, best_outline, best_surface = conf, quad * 4, surface
                continue
            adjacent = []
            for anchor, rim in zip(anchors, rims):
                contact = cv2.countNonZero(surface & rim) / max(1, cv2.countNonZero(rim))
                overlap = cv2.countNonZero(surface & anchor) / cv2.countNonZero(anchor)
                if contact > 0.12 and overlap < 0.25:
                    adjacent.append((anchor, contact))
            score = sum(contact for _, contact in adjacent) * conf
            if len(adjacent) >= 2 and score > best_score:
                support = surface.copy()
                for anchor in anchors:
                    support |= anchor
                best_outline = cv2.convexHull(cv2.findNonZero(support)) * 4
                best_surface = surface
                best_score = score
        return best_outline, best_surface

    @staticmethod
    def _rear_rim(edges, candidates):
        """Find paired edges of the rear lip in the unobstructed part of a loaded tray."""
        cargo = [box for box, conf, _, _ in candidates if conf >= 0.30]
        if len(cargo) < 2:
            return None
        h, w = edges.shape
        free = edges.copy()
        for x, y, right, bottom in cargo:
            free[y:bottom, x:right] = 0
        lines = cv2.HoughLinesP(free, 1, np.pi/180, max(25, w//18),
                                minLineLength=0.16*w, maxLineGap=0.035*w)
        segments = []
        for x, y, right, bottom in (() if lines is None else lines[:, 0]):
            width = right - x
            if width < 0.16*w:
                continue
            slope = (bottom-y) / width
            intercept = y - slope*x
            inside = sum((b+d)/2 >= slope*(a+c)/2 + intercept for a,b,c,d in cargo)
            if abs(slope) > 0.30 or inside < max(2, len(cargo) - 1):
                continue
            segments.append((slope, intercept, x, right))
        best_score, rim = 0, None
        for slope, intercept, x, right in segments:
            for other, offset, left, end in segments:
                span = min(right,end) - max(x,left)
                mid = (max(x,left) + min(right,end))/2
                gap = (slope-other)*mid + intercept-offset
                if abs(slope-other) < 0.055 and 0.008*h < gap < 0.06*h and span > max(best_score, 0.14*w):
                    best_score, rim = span, (slope, intercept)
        return rim

    @staticmethod
    def _thin_foreground_candidates(img_bgr):
        """Recover narrow colored silhouettes that segmentation merges with the floor."""
        h, w = img_bgr.shape[:2]
        chroma = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB)[:, :, 1:].astype(np.int16)
        background = np.median(chroma[::8, ::8], axis=(0, 1)).astype(np.int16)
        foreground = np.max(np.abs(chroma - background), axis=2) >= 16
        foreground = cv2.morphologyEx(foreground.astype(np.uint8), cv2.MORPH_OPEN,
                                     np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(foreground, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        recovered = []
        for contour in contours:
            area = cv2.contourArea(contour)
            _, sides, _ = cv2.minAreaRect(contour)
            short, long = sorted(sides)
            if not (0.0008 * h * w <= area <= 0.06 * h * w and long >= 0.14 * min(h, w)
                    and 2 <= short <= 0.16 * long and area >= 0.50 * short * long):
                continue
            x, y, bw, bh = cv2.boundingRect(contour)
            # A clipped pencil is valid; long strips confined to a side wall or flat top/bottom border are not cargo.
            if x + bw / 2 < 0.05 * w or x + bw / 2 > 0.95 * w:
                continue
            if (y + bh / 2 < 0.035 * h or y + bh / 2 > 0.965 * h) and bh < 0.06 * h:
                continue
            mask = np.zeros((h, w), np.uint8)
            cv2.drawContours(mask, [contour], -1, 1, -1)
            recovered.append(((x, y, x + bw, y + bh), mask))
        return recovered

    @staticmethod
    def _balance_tray_illumination(img_bgr: np.ndarray) -> np.ndarray:
        """Estimate channel gains from bright neutral background, preserving luminance."""
        sample = cv2.resize(img_bgr, (128, 128), interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(sample, cv2.COLOR_BGR2HSV)
        neutral = (hsv[:, :, 1] < 95) & (hsv[:, :, 2] >= 60) & (hsv[:, :, 2] < 245)
        if np.count_nonzero(neutral) < 0.10 * neutral.size:
            return img_bgr
        neutral &= hsv[:, :, 1] <= np.percentile(hsv[:, :, 1][neutral], 40)
        border = neutral.copy()
        border[16:-16, 16:-16] = False
        if np.count_nonzero(border) < 0.02 * neutral.size:
            return img_bgr
        pixels = sample[neutral].astype(np.float32)
        brightness = pixels.mean(axis=1)
        pixels = pixels[brightness >= np.percentile(brightness, 65)]
        channels = np.median(pixels, axis=0)
        if channels.min() < 40:
            return img_bgr
        gains = np.clip(channels.mean() / channels, 0.75, 1.33)
        if gains.max() / gains.min() < 1.08:
            return img_bgr
        return np.clip(img_bgr.astype(np.float32) * gains, 0, 255).astype(np.uint8)

    @staticmethod
    def _normalize_bgr_frame(img_bgr: np.ndarray) -> np.ndarray:
        """Chuẩn hóa mảng đầu vào về ảnh màu BGR 3 kênh hợp lệ."""
        if img_bgr is None or not isinstance(img_bgr, np.ndarray) or img_bgr.size == 0:
            raise ValueError("Ảnh đầu vào rỗng hoặc không hợp lệ.")
        if img_bgr.ndim == 2:
            img_bgr = cv2.cvtColor(img_bgr, cv2.COLOR_GRAY2BGR)
        elif img_bgr.ndim == 3 and img_bgr.shape[2] == 4:
            img_bgr = cv2.cvtColor(img_bgr, cv2.COLOR_BGRA2BGR)
        elif img_bgr.ndim != 3 or img_bgr.shape[2] != 3:
            raise ValueError(f"Định dạng kênh ảnh không được hỗ trợ: {img_bgr.shape}")
        if img_bgr.shape[0] < 16 or img_bgr.shape[1] < 16:
            raise ValueError(f"Kích thước ảnh quá nhỏ: {img_bgr.shape[:2]}")
        return img_bgr
