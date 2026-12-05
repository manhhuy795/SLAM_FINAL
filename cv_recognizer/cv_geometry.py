"""Pure OpenCV geometric & color-mask analysis for cargo shape verification."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple, Union

import cv2
import numpy as np
from PIL import Image

if __package__:
    from .cv_common import load_image_rgb
else:
    from cv_common import load_image_rgb


@dataclass
class LineSegment:
    x1: int
    y1: int
    x2: int
    y2: int
    length: float
    angle_deg: float
    is_orthogonal: bool

@dataclass
class GeometryAnalysisResult:
    evidence_quality: str = "NO_SIGNAL"
    diagnostic_flags: Dict[str, bool] = field(default_factory=dict)
    contour_area: float = 0.0
    perimeter: float = 0.0
    circularity: float = 0.0
    solidity: float = 0.0
    extent: float = 0.0
    aspect_ratio: float = 0.0
    rot_aspect_ratio: float = 0.0
    hole_area_ratio: float = 0.0
    interior_clutter_ratio: float = 0.0
    min_corner_angle: float = 180.0
    acute_angles_count: int = 0
    right_angles_count: int = 0
    has_cylinder_arc: bool = False
    angles: List[float] = field(default_factory=list)
    total_lines: int = 0
    orthogonal_lines_count: int = 0
    slanted_lines_count: int = 0
    non_orthogonal_length_ratio: float = 0.0
    detected_lines: List[LineSegment] = field(default_factory=list)
    crop_size: Tuple[int, int] = (0, 0)

def reference_color_masks(img_bgr: np.ndarray) -> Dict[str, np.ndarray]:
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
    foreground = (hsv[:, :, 1] > 45) & (hsv[:, :, 2] > 40)
    hue = hsv[:, :, 0]
    blue = img_bgr[:, :, 0].astype(np.float32)
    red = img_bgr[:, :, 2].astype(np.float32)
    # shortcut: calibrated for the red/yellow/pink cargo kit; reassess for another palette.
    pink = foreground & (hue >= 120) & (blue > 0.65 * red)
    return {
        "cylinder": foreground & ((hue < 12) | (hue >= 165)) & ~pink,
        "rectangular_box": pink,
        "triangular_prism": foreground & ((hue >= 15) & (hue <= 45)),
    }

class GeometricAnalyzer:
    """Trích xuất và kiểm định các đặc trưng hình học 2D/3D thuần OpenCV."""

    def __init__(self, target_size: int = 256, canny_sigma: float = 0.33, ortho_tolerance_deg: float = 12.0):
        self.target_size = target_size
        self.canny_sigma = canny_sigma
        self.ortho_tolerance_deg = ortho_tolerance_deg

    def analyze(
        self,
        image_input: Union[str, Path, Image.Image, np.ndarray],
        bbox: Optional[Tuple[int, int, int, int]] = None,
        pad_ratio: float = 0.14,
        is_bgr: bool = True,
        foreground_mask: Optional[np.ndarray] = None,
    ) -> GeometryAnalysisResult:
        pil_img = load_image_rgb(image_input, is_bgr=is_bgr)
        rgb_img = np.array(pil_img)
        h_full, w_full = rgb_img.shape[:2]

        if bbox is not None:
            bx1, by1, bx2, by2 = bbox
            bw = max(1, bx2 - bx1)
            bh = max(1, by2 - by1)
            pad = int(round(max(bw, bh) * pad_ratio))
            cx1 = max(0, bx1 - pad)
            cy1 = max(0, by1 - pad)
            cx2 = min(w_full, bx2 + pad)
            cy2 = min(h_full, by2 + pad)
            crop_rgb = rgb_img[cy1:cy2, cx1:cx2]
            if foreground_mask is not None:
                foreground_mask = foreground_mask[cy1:cy2, cx1:cx2]
        else:
            crop_rgb = rgb_img.copy()

        ch, cw = crop_rgb.shape[:2]
        if ch < 16 or cw < 16:
            return GeometryAnalysisResult(evidence_quality="NO_SIGNAL", crop_size=(cw, ch))

        # Tiêu chuẩn hóa kích thước phân tích
        scale = float(self.target_size) / float(max(ch, cw))
        nw = max(1, int(round(cw * scale)))
        nh = max(1, int(round(ch * scale)))
        crop_std = cv2.resize(crop_rgb, (nw, nh), interpolation=cv2.INTER_AREA)

        # Tự động nhận diện màu nền khay (sáng/trắng hay đen mờ) qua so sánh tương phản viền và tâm
        h_s, w_s = crop_std.shape[:2]
        border_samples = [
            crop_std[0, 0], crop_std[0, w_s // 2], crop_std[0, -1],
            crop_std[-1, 0], crop_std[-1, w_s // 2], crop_std[-1, -1],
            crop_std[h_s // 2, 0], crop_std[h_s // 2, -1],
        ]
        border_lums = [0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2] for c in border_samples]
        bg_lum = float(np.median(border_lums))

        center_samples = [
            crop_std[h_s // 2, w_s // 2],
            crop_std[h_s // 3, w_s // 2],
            crop_std[2 * h_s // 3, w_s // 2],
            crop_std[h_s // 2, w_s // 3],
            crop_std[h_s // 2, 2 * w_s // 3],
        ]
        center_lums = [0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2] for c in center_samples]
        center_lum = float(np.median(center_lums))

        is_light_bg = (bg_lum >= center_lum) if abs(bg_lum - center_lum) > 5.0 else (bg_lum >= 45.0)
        pad_val = tuple(int(x) for x in np.median(border_samples, axis=0))

        pad_top = (self.target_size - nh) // 2
        pad_bottom = self.target_size - nh - pad_top
        pad_left = (self.target_size - nw) // 2
        pad_right = self.target_size - nw - pad_left
        crop_canvas = cv2.copyMakeBorder(crop_std, pad_top, pad_bottom, pad_left, pad_right, cv2.BORDER_CONSTANT, value=pad_val)

        gray = cv2.cvtColor(crop_canvas, cv2.COLOR_RGB2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        # Phân đoạn tiền cảnh bằng Otsu thích ứng
        thresh_mode = cv2.THRESH_BINARY_INV if is_light_bg else cv2.THRESH_BINARY
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        _, thresh = cv2.threshold(blurred, 0, 255, thresh_mode + cv2.THRESH_OTSU)
        if foreground_mask is None:
            thresh_clean = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel, iterations=2)
        else:
            silhouette = cv2.resize((foreground_mask != 0).astype(np.uint8), (nw, nh), interpolation=cv2.INTER_NEAREST)
            thresh_clean = cv2.copyMakeBorder(silhouette, pad_top, pad_bottom, pad_left, pad_right, cv2.BORDER_CONSTANT)

        cnts, _ = cv2.findContours(thresh_clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return GeometryAnalysisResult(evidence_quality="NO_SIGNAL", crop_size=(cw, ch))

        main_cnt = max(cnts, key=cv2.contourArea)
        area = float(cv2.contourArea(main_cnt))
        peri = float(cv2.arcLength(main_cnt, True))
        if area < 400.0 or peri < 50.0:
            return GeometryAnalysisResult(evidence_quality="LOW", crop_size=(cw, ch), contour_area=area, perimeter=peri)

        circularity = float((4.0 * np.pi * area) / (peri * peri)) if peri > 0 else 0.0
        rx, ry, rw, rh = cv2.boundingRect(main_cnt)
        axis_extent = float(area / (rw * rh)) if rw * rh > 0 else 0.0

        # Bất biến xoay Extent & tỉ lệ khung qua cv2.minAreaRect
        rect_min = cv2.minAreaRect(main_cnt)
        rot_w, rot_h = float(rect_min[1][0]), float(rect_min[1][1])
        min_rect_area = rot_w * rot_h
        rot_extent = float(area / min_rect_area) if min_rect_area > 0 else axis_extent
        extent = max(axis_extent, rot_extent)
        rot_aspect_ratio = float(min(rot_w, rot_h) / max(rot_w, rot_h)) if max(rot_w, rot_h) > 0 else aspect_ratio_fallback if (aspect_ratio_fallback := float(min(rw, rh) / max(rw, rh)) if max(rw, rh) > 0 else 0.0) >= 0 else 0.0

        hull = cv2.convexHull(main_cnt)
        hull_area = float(cv2.contourArea(hull))
        solidity = float(area / hull_area) if hull_area > 0 else 0.0
        aspect_ratio = float(min(rw, rh) / max(rw, rh)) if max(rw, rh) > 0 else 0.0

        # Kiểm tra lỗ thủng trung tâm bên trong vật thể (cuộn băng keo, vòng nhẫn, tay cầm kéo...)
        hole_area_ratio = 0.0
        cnts_ccomp, hier_ccomp = cv2.findContours(thresh_clean, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
        inferred_holes = foreground_mask is None
        if foreground_mask is not None and (hier_ccomp is None or not np.any(hier_ccomp[0, :, 3] >= 0)):
            # FastSAM sometimes fills the opening of a ring. Recover enclosed photometric holes only.
            cnts_ccomp, hier_ccomp = cv2.findContours(thresh & (thresh_clean * 255),
                                                      cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
            inferred_holes = True
        if cnts_ccomp and hier_ccomp is not None and area > 0:
            hier = hier_ccomp[0]
            best_outer_idx = max(
                (idx_c for idx_c in range(len(cnts_ccomp)) if hier[idx_c][3] == -1),
                key=lambda idx_c: cv2.contourArea(cnts_ccomp[idx_c]),
                default=-1,
            )
            if best_outer_idx >= 0:
                outer_cnt = cnts_ccomp[best_outer_idx]
                om = cv2.moments(outer_cnt)
                ocx = om["m10"] / om["m00"] if om["m00"] > 1e-5 else (rx + rw * 0.5)
                ocy = om["m01"] / om["m00"] if om["m00"] > 1e-5 else (ry + rh * 0.5)
                max_span = float(max(rw, rh, 1))
                hsv_canvas = cv2.cvtColor(crop_canvas, cv2.COLOR_RGB2HSV)
                hole_sum = 0.0
                child_idx = int(hier[best_outer_idx][2])
                while child_idx >= 0:
                    h_cnt = cnts_ccomp[child_idx]
                    h_area = float(cv2.contourArea(h_cnt))
                    if h_area >= 60.0:
                        hm = cv2.moments(h_cnt)
                        if hm["m00"] > 1e-5:
                            hcx = hm["m10"] / hm["m00"]
                            hcy = hm["m01"] / hm["m00"]
                            # Chỉ tính lỗ nằm gần tâm VÀ vùng bên trong lỗ không phải mặt khối có màu bão hòa cao
                            if np.hypot(hcx - ocx, hcy - ocy) <= 0.30 * max_span:
                                h_mask = np.zeros(gray.shape, dtype=np.uint8)
                                cv2.drawContours(h_mask, [h_cnt], -1, 255, -1)
                                hole_sats = hsv_canvas[:, :, 1][h_mask > 0]
                                if not inferred_holes or (len(hole_sats) > 0 and float(np.median(hole_sats)) < 65.0):
                                    hole_sum += h_area
                    child_idx = int(hier[child_idx][0])
                hole_area_ratio = float(hole_sum / area)

        # Phân tích đa giác & góc
        poly_004 = cv2.approxPolyDP(main_cnt, 0.04 * peri, True)
        poly_006 = cv2.approxPolyDP(main_cnt, 0.06 * peri, True)

        angles: List[float] = []
        pts = poly_004.reshape(-1, 2)
        if len(pts) >= 3:
            for i in range(len(pts)):
                p_prev = pts[i - 1].astype(float)
                p_curr = pts[i].astype(float)
                p_next = pts[(i + 1) % len(pts)].astype(float)
                v1 = p_prev - p_curr
                v2 = p_next - p_curr
                n1 = np.linalg.norm(v1)
                n2 = np.linalg.norm(v2)
                if n1 > 1e-3 and n2 > 1e-3:
                    cos_ang = np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0)
                    deg = float(np.degrees(np.arccos(cos_ang)))
                    angles.append(deg)

        # Lọc góc nhọn tam giác hợp lệ [5, 68] độ (loại trừ góc 70-75 độ do méo góc phối cảnh của hộp chữ nhật)
        acute_angles = [a for a in angles if 5.0 <= a <= 68.0]
        acute_angles_count = len(acute_angles)
        right_angles_count = sum(1 for a in angles if 75.0 <= a <= 105.0)
        has_arc_obtuse = any(112.0 <= a <= 155.0 for a in angles)
        has_cylinder_arc = has_arc_obtuse and circularity >= 0.65
        valid_angles = [a for a in angles if a >= 5.0]
        min_angle = float(min(valid_angles)) if valid_angles else 180.0

        # Dò cạnh Auto-Canny & HoughLinesP
        med = float(np.median(gray[thresh_clean > 0])) if np.any(thresh_clean > 0) else float(np.median(gray))
        t_low = int(max(15, (1.0 - self.canny_sigma) * med))
        t_high = int(min(240, (1.0 + self.canny_sigma) * med))
        edges = cv2.Canny(blurred, t_low, t_high)
        mask_cnt = np.zeros_like(gray)
        cv2.drawContours(mask_cnt, [main_cnt], -1, 255, -1)
        mask_dilated = cv2.dilate(mask_cnt, kernel, iterations=2)
        edges_masked = cv2.bitwise_and(edges, edges, mask=mask_dilated)

        hough_lines = cv2.HoughLinesP(edges_masked, rho=1, theta=np.pi / 180, threshold=18, minLineLength=20, maxLineGap=8)

        # Dò sống lưng apex ridge trên lăng trụ nằm
        native_ridge_lines_count = 0
        if min(cw, ch) >= 25:
            gray_native = cv2.cvtColor(crop_rgb, cv2.COLOR_RGB2GRAY)
            blurred_native = cv2.GaussianBlur(gray_native, (5, 5), 0)
            edges_native = cv2.Canny(blurred_native, 35, 105)

            min_line_nat = int(max(20, min(cw, ch) * 0.25))
            hough_native = cv2.HoughLinesP(
                edges_native, rho=1, theta=np.pi / 180, threshold=30, minLineLength=min_line_nat, maxLineGap=8
            )

            if hough_native is not None:
                for nl in hough_native:
                    nx1, ny1, nx2, ny2 = nl[0]
                    mid_x = (nx1 + nx2) / (2.0 * max(1, cw))
                    mid_y = (ny1 + ny2) / (2.0 * max(1, ch))
                    if 0.25 <= mid_x <= 0.75 and 0.25 <= mid_y <= 0.75:
                        native_ridge_lines_count += 1

        dom_angle = rect_min[2] % 90.0
        line_segments: List[LineSegment] = []
        total_len = 0.0
        slanted_len = 0.0
        ortho_count = 0
        slanted_count = 0

        if hough_lines is not None:
            for l in hough_lines:
                x1, y1, x2, y2 = l[0]
                length = float(np.hypot(x2 - x1, y2 - y1))
                if length < 10.0:
                    continue
                deg = float(np.degrees(np.arctan2(y2 - y1, x2 - x1))) % 180.0
                diff = abs(deg - dom_angle) % 90.0
                dev = min(diff, 90.0 - diff)
                is_ortho = (dev <= self.ortho_tolerance_deg)
                if is_ortho:
                    ortho_count += 1
                else:
                    slanted_count += 1
                    slanted_len += length
                total_len += length
                line_segments.append(LineSegment(int(x1), int(y1), int(x2), int(y2), round(length, 1), round(deg, 1), is_ortho))

        non_ortho_ratio = float(slanted_len / total_len) if total_len > 0 else 0.0

        # Đo mật độ chi tiết/hoa văn phức tạp bên trong lõi vật thể (nhãn in, vạch mã, mạch điện...)
        erode_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
        core_mask = cv2.erode(mask_cnt if foreground_mask is None else thresh_clean, erode_k, iterations=1)
        core_px = int(np.count_nonzero(core_mask))
        if core_px >= 200:
            core_edges = int(np.count_nonzero(edges[core_mask > 0]))
            interior_clutter_ratio = float(core_edges / core_px)
        else:
            interior_clutter_ratio = 0.0

        obtuse_poly_angles = sum(1 for a in angles if 108.0 <= a <= 142.0)
        is_foreign_polygon = bool(
            len(angles) >= 5
            and obtuse_poly_angles >= 3
            and right_angles_count == 0
            and native_ridge_lines_count < 2
            and circularity < 0.78
        )

        flags: Dict[str, bool] = {
            "is_highly_circular": (circularity >= 0.83 and extent >= 0.65),
            "has_cylinder_arc": has_cylinder_arc,
            "has_acute_angle_junction": (acute_angles_count >= 1 and 5.0 <= min_angle <= 70.0),
            "has_slanted_lines": (non_ortho_ratio >= 0.20 and slanted_count >= 2),
            "has_strictly_orthogonal_lines": (non_ortho_ratio <= 0.08 and ortho_count >= 3),
            "has_triangular_vertices": (len(poly_004) == 3 or len(poly_006) == 3),
            "has_central_ridge_lines": (native_ridge_lines_count >= 2),
            "high_solidity": (solidity >= 0.95),
            "elongated_extent": (extent <= 0.72 and aspect_ratio <= 0.75),
            "has_internal_hole": (hole_area_ratio >= 0.12),
            "is_extreme_elongated": (0.0 < rot_aspect_ratio < 0.17),
            "is_foreign_polygon": is_foreign_polygon,
        }

        if area >= 3000.0 and len(line_segments) >= 4 and peri >= 150.0:
            evidence_quality = "HIGH"
        elif area >= 1200.0 and len(line_segments) >= 2:
            evidence_quality = "MEDIUM"
        else:
            evidence_quality = "LOW"

        return GeometryAnalysisResult(
            evidence_quality=evidence_quality,
            diagnostic_flags=flags,
            contour_area=round(area, 1),
            perimeter=round(peri, 1),
            circularity=round(circularity, 3),
            solidity=round(solidity, 3),
            extent=round(extent, 3),
            aspect_ratio=round(aspect_ratio, 3),
            rot_aspect_ratio=round(rot_aspect_ratio, 3),
            hole_area_ratio=round(hole_area_ratio, 3),
            interior_clutter_ratio=round(interior_clutter_ratio, 3),
            min_corner_angle=round(min_angle, 1),
            acute_angles_count=acute_angles_count,
            right_angles_count=right_angles_count,
            has_cylinder_arc=has_cylinder_arc,
            angles=angles,
            total_lines=len(line_segments),
            orthogonal_lines_count=ortho_count,
            slanted_lines_count=slanted_count,
            non_orthogonal_length_ratio=round(non_ortho_ratio, 3),
            detected_lines=line_segments,
            crop_size=(cw, ch),
        )
