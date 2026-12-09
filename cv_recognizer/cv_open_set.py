"""Open-set FastSAM-s + foreground/color foreign-object candidate mixin for SLAMCVRecognizer."""

from __future__ import annotations

from typing import List, Optional, Tuple

import cv2
import numpy as np

if __package__:
    from .cv_geometry import reference_color_masks
else:
    from cv_geometry import reference_color_masks


class _OpenSetSegmentationMixin:
    """Internal open-set segmentation & foreign-object detection mixed into SLAMCVRecognizer."""

    @staticmethod
    def _detect_unmatched_foreign_objects(
        img_bgr: np.ndarray,
        existing_with_confs: List[Tuple[Tuple[int, int, int, int], float]],
    ) -> Tuple[List[Tuple[Tuple[int, int, int, int], float, bool]], set]:
        """Quét lòng khay bằng OpenCV để bắt vật lạ bị YOLO bỏ sót hoặc chỉ bắt trúng 1 mảnh yếu."""
        h_img, w_img = img_bgr.shape[:2]
        if h_img < 120 or w_img < 120:
            return [], set()

        max_dim = 640
        scale = min(1.0, float(max_dim) / float(max(h_img, w_img)))
        sw = max(64, int(round(w_img * scale)))
        sh = max(64, int(round(h_img * scale)))
        small_bgr = cv2.resize(img_bgr, (sw, sh), interpolation=cv2.INTER_AREA) if scale < 1.0 else img_bgr.copy()

        mx = max(5, int(round(sw * 0.08)))
        my = max(5, int(round(sh * 0.08)))

        excl_mask = np.zeros((sh, sw), dtype=np.uint8)
        bg_excl_mask = np.zeros((sh, sw), dtype=np.uint8)
        scaled_existing: List[Tuple[int, int, int, int, float, int, bool]] = []
        for idx_e, ((bx1, by1, bx2, by2), yconf) in enumerate(existing_with_confs):
            sx1 = int(round(bx1 * scale))
            sy1 = int(round(by1 * scale))
            sx2 = int(round(bx2 * scale))
            sy2 = int(round(by2 * scale))
            lock_box = yconf >= 0.30
            scaled_existing.append((sx1, sy1, sx2, sy2, yconf, idx_e, lock_box))
            pw = max(8, int(round((sx2 - sx1) * 0.18)))
            ph = max(8, int(round((sy2 - sy1) * 0.18)))
            cv2.rectangle(
                bg_excl_mask,
                (max(0, sx1 - pw), max(0, sy1 - ph)),
                (min(sw, sx2 + pw), min(sh, sy2 + ph)),
                255,
                -1,
            )
            if lock_box:
                cv2.rectangle(
                    excl_mask,
                    (max(0, sx1 - pw), max(0, sy1 - ph)),
                    (min(sw, sx2 + pw), min(sh, sy2 + ph)),
                    255,
                    -1,
                )

        cx1, cy1 = int(round(sw * 0.16)), int(round(sh * 0.16))
        cx2, cy2 = int(round(sw * 0.84)), int(round(sh * 0.84))
        lab = cv2.cvtColor(small_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        tray_roi_mask = np.zeros((sh, sw), dtype=np.uint8)
        tray_roi_mask[cy1:cy2, cx1:cx2] = 255
        tray_bg_pixels = lab[(tray_roi_mask > 0) & (bg_excl_mask == 0)]
        if len(tray_bg_pixels) < 200:
            tray_bg_pixels = lab[tray_roi_mask > 0]
        if len(tray_bg_pixels) < 200:
            return [], set()

        bg_med = np.median(tray_bg_pixels, axis=0)
        bg_l = float(bg_med[0])
        bg_mad = 1.4826 * float(np.median(np.abs(tray_bg_pixels[:, 0] - bg_l)))
        if bg_mad > 36.0:
            return [], set()

        dl = lab[:, :, 0] - bg_med[0]
        da = lab[:, :, 1] - bg_med[1]
        db = lab[:, :, 2] - bg_med[2]
        chroma_dist = np.hypot(da, db)
        delta_e = np.sqrt(dl * dl + da * da + db * db)

        if bg_l >= 110.0:
            fg = (chroma_dist >= 22.0) | (dl >= 38.0) | ((dl <= -48.0) & (chroma_dist >= 12.0)) | (dl <= -85.0)
        else:
            fg = (delta_e >= 34.0) & ((dl >= 26.0) | (chroma_dist >= 20.0))

        gray_s = cv2.cvtColor(small_bgr, cv2.COLOR_BGR2GRAY)
        # Bổ sung kênh cụm biên mật độ rất cao (>= 0.21) để bắt bo mạch điện tử ESP32/NodeMCU, linh kiện kim loại
        edges_s = cv2.Canny(cv2.GaussianBlur(gray_s, (3, 3), 0), 75, 175)
        edge_density = cv2.blur((edges_s > 0).astype(np.float32), (17, 17))
        fg_dense_edges = (edge_density >= 0.21)

        fg_u8 = ((fg | fg_dense_edges).astype(np.uint8) * 255)
        fg_u8[:my, :] = 0
        fg_u8[sh - my :, :] = 0
        fg_u8[:, :mx] = 0
        fg_u8[:, sw - mx :] = 0
        fg_u8[excl_mask > 0] = 0

        k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13))
        fg_clean = cv2.morphologyEx(fg_u8, cv2.MORPH_OPEN, k_open)
        fg_clean = cv2.morphologyEx(fg_clean, cv2.MORPH_CLOSE, k_close)

        gx = cv2.Sobel(gray_s, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray_s, cv2.CV_32F, 0, 1, ksize=3)
        grad_mag = cv2.magnitude(gx, gy)

        cnts, _ = cv2.findContours(fg_clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        frame_area = float(sh * sw)
        min_side = max(24, int(round(min(sh, sw) * 0.055)))
        extra_items: List[Tuple[Tuple[int, int, int, int], float, bool]] = []
        absorbed_indices: set = set()

        for cnt in cnts:
            c_area = float(cv2.contourArea(cnt))
            if c_area < frame_area * 0.0045 or c_area > frame_area * 0.25:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            if max(bw, bh) < min_side or (bw < min_side and bh < min_side):
                continue
            box_ratio = max(bw, bh) / max(1, min(bw, bh))
            if min(bw, bh) < 12 or box_ratio > 10.0:
                continue
            # Loại trừ dải khe/mép vách hộp mảnh màu xám không có sắc độ
            if box_ratio > 4.5 and float(np.median(chroma_dist[by:by+bh, bx:bx+bw])) < 18.0:
                continue
            if bx <= mx + 2 or by <= my + 2 or (bx + bw) >= sw - mx - 2 or (by + bh) >= sh - my - 2:
                continue
            if (c_area / float(bw * bh)) < 0.20:
                continue

            peri_mask = np.zeros((sh, sw), dtype=np.uint8)
            cv2.drawContours(peri_mask, [cnt], -1, 255, 2)
            peri_grads = grad_mag[peri_mask > 0]
            if len(peri_grads) == 0 or float(np.percentile(peri_grads, 75)) < 38.0:
                continue

            overlaps_strong = False
            weak_hits: List[Tuple[int, float]] = []
            for ex1, ey1, ex2, ey2, eyconf, eidx, elocked in scaled_existing:
                ix1, iy1 = max(bx, ex1), max(by, ey1)
                ix2, iy2 = min(bx + bw, ex2), min(by + bh, ey2)
                inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
                if inter <= 0:
                    continue
                e_area = max(1.0, float((ex2 - ex1) * (ey2 - ey1)))
                if elocked:
                    if inter / min(float(bw * bh), e_area) > 0.10:
                        overlaps_strong = True
                        break
                else:
                    # Mảnh YOLO yếu nằm gọn trong vật thể lớn hơn -> gộp thành 1 vật thể hoàn chỉnh
                    if float(bw * bh) >= 1.35 * e_area and (inter / e_area) >= 0.35:
                        weak_hits.append((eidx, eyconf))
                    elif inter / min(float(bw * bh), e_area) > 0.10:
                        overlaps_strong = True
                        break

            if overlaps_strong:
                continue

            ox1 = max(0, int(round(bx / scale)))
            oy1 = max(0, int(round(by / scale)))
            ox2 = min(w_img, int(round((bx + bw) / scale)))
            oy2 = min(h_img, int(round((by + bh) / scale)))
            if (ox2 - ox1) >= 36 and (oy2 - oy1) >= 16:
                merged_conf = max((c for _, c in weak_hits), default=0.0)
                for w_idx, _ in weak_hits:
                    absorbed_indices.add(w_idx)
                extra_items.append(((ox1, oy1, ox2, oy2), merged_conf, len(weak_hits) == 0))

        extra_items.sort(key=lambda it: (it[0][0], it[0][1]))
        return extra_items, absorbed_indices

    def _segment_candidates(self, img_bgr, detections):
        """Associate YOLO detections with individual silhouettes before mask suppression."""
        h, w = img_bgr.shape[:2]
        result = self.fastsam(img_bgr, device=self.device, imgsz=640, conf=0.25,
                              iou=0.90, retina_masks=True, verbose=False)[0]
        proposals = []
        surfaces = []
        # shortcut: wall geometry assumes this top-down tray view; recalibrate after moving the camera.
        wall_mask = np.zeros((h, w), np.uint8)
        balanced = self._balance_tray_illumination(img_bgr)
        balanced_hsv = cv2.cvtColor(balanced, cv2.COLOR_BGR2HSV)
        saturation = balanced_hsv[:, :, 1]
        brightness_v = balanced_hsv[:, :, 2]
        cargo_top = min((box[1] for box, conf in detections if conf >= 0.35), default=0)
        rear_limit = 0
        if result.masks is not None:
            for mask, conf in zip(result.masks.data.byte().cpu().numpy(), result.boxes.conf.tolist()):
                x, y, bw, bh = cv2.boundingRect(mask)
                area = cv2.countNonZero(mask)
                if conf >= 0.30 and area and np.median(saturation[mask > 0]) < 80:
                    side_wall = ((x < 0.025 * w or x + bw > 0.975 * w)
                                 and bh > 0.55 * h and bw < 0.35 * w)
                    top_wall = y < 0.025 * h and bw > 0.55 * w and bh < 0.40 * h
                    if side_wall or top_wall:
                        wall_mask |= mask
                    if bw > 0.70 * w and bh < 0.35 * h and y + bh < min(cargo_top, 0.50 * h):
                        rear_limit = max(rear_limit, y + bh)
                if area >= 0.18 * h * w:
                    surfaces.append((mask[::4, ::4].copy(), conf))
                if conf >= 0.50 and 0.002 * h * w <= area <= 0.60 * h * w and min(bw, bh) >= 0.025 * min(h, w):
                    proposals.append(((x, y, x + bw, y + bh), mask, conf, area))

        candidates = []
        occupied = np.zeros((h, w), np.uint8)
        for box, conf in detections:
            x, y, right, bottom = box
            box_area = (right - x) * (bottom - y)
            if conf < 0.35 and box_area > 0.40 * w * h:
                continue
            best_score, best_mask = 0.0, None
            for (a, b, c, d), mask, quality, area in proposals:
                intersection = max(0, min(right, c) - max(x, a)) * max(0, min(bottom, d) - max(y, b))
                iou = intersection / max(1, box_area + (c - a) * (d - b) - intersection)
                score = iou * quality ** 3
                if iou >= 0.37 and score > best_score:
                    best_score, best_mask = score, mask
            if best_mask is not None:
                if any(previous_mask is best_mask for _, _, _, previous_mask in candidates):
                    continue
                occupied |= best_mask
                a, b, bw, bh = cv2.boundingRect(best_mask)
                if bw * bh < 0.72 * box_area and conf >= 0.30:
                    box = (a, b, a + bw, b + bh)
            candidates.append((box, conf, False, best_mask))

        lab = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2LAB)
        gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 40, 100)
        radius = max(2, round(min(h, w) * 0.005))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1,) * 2)
        edge_band = cv2.dilate(edges, kernel)
        cargo_colors = np.logical_or.reduce(list(reference_color_masks(balanced).values()))
        floor_anchors = []
        for box, conf, unmatched, mask in candidates:
            # Weak colored cargo can support the floor; neutral foreign objects cannot.
            if (0.10 <= conf < 0.30 and mask is not None
                    and np.count_nonzero(cargo_colors & (mask > 0)) > 0.35 * cv2.countNonZero(mask)):
                conf = 0.30
            floor_anchors.append((box, conf, unmatched, mask))
        outline, floor = self._tray_outline(surfaces, floor_anchors)
        rear_rim = self._rear_rim(edges, candidates)
        parents = [(box, mask) for box, conf, _, mask in candidates if conf >= 0.35 and mask is not None]
        # Prefer whole silhouettes over higher-confidence masks of their individual parts.
        for box, mask, quality, area in sorted(proposals, key=lambda p: -p[3]):
            x, y, right, bottom = box
            bw, bh = right - x, bottom - y
            if bw * bh > 0.28 * w * h:
                continue
            if quality < 0.65:
                parts = sum(other_area < 0.5 * area and other_quality >= 0.65
                            and cv2.countNonZero(mask & other) > 0.80 * other_area
                            for _, other, other_quality, other_area in proposals)
                thin_interior = (max(bw, bh) >= 2 * min(bw, bh) and x > 0.05 * w
                                 and y > 0.05 * h and right < 0.95 * w and bottom < 0.95 * h)
                if parts < 2 and not thin_interior:
                    continue
            at_edge = x < 0.025 * w or right > 0.975 * w or y < 0.025 * h or bottom > 0.975 * h
            if at_edge and (area < 0.012 * w * h or max(bw / w, bh / h) > 0.55
                            or max(bw, bh) > 3 * min(bw, bh)):
                continue
            if cv2.countNonZero(mask & occupied) > 0.30 * area:
                continue
            if rear_rim is not None:
                slope, intercept = rear_rim
                my, mx = np.nonzero(mask[y:bottom, x:right])
                if np.mean(my + y >= slope * (mx + x) + intercept) < 0.40:
                    continue
            if floor is not None:
                small = mask[::4, ::4]
                floor_overlap = np.count_nonzero(small & floor) / max(1, np.count_nonzero(small))
                if floor_overlap > 0.85:
                    # Chỉ loại bỏ nếu mảng đó thực sự phẳng và cùng màu nền khay (không loại vật thể nổi rõ như túi/hộp xám)
                    floor_lab = np.asarray(cv2.mean(lab[::4, ::4], mask=floor)[:3])
                    cand_lab = np.asarray(cv2.mean(lab, mask=mask)[:3])
                    # Measure the segmented surface, not background pixels inside its bounding box.
                    cand_gray_std = float(cv2.meanStdDev(cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY), mask=mask)[1][0][0])
                    # A frame-connected floor fragment can contain stains or uneven lighting.
                    if (np.linalg.norm(cand_lab - floor_lab) < 16.0
                            and (cand_gray_std < 18.0 or (at_edge and cand_gray_std < 28.0)
                                 or (at_edge and floor_overlap > 0.95))):
                        continue
            rim = cv2.dilate(mask, kernel) - mask
            border = mask - cv2.erode(mask, kernel)
            if (quality < 0.90 and cv2.mean(edge_band, mask=border)[0] < 0.40 * 255) or not rim.any():
                continue
            inside = np.asarray(cv2.mean(lab, mask=mask)[:3])
            outside = np.asarray(cv2.mean(lab, mask=rim)[:3])
            if np.linalg.norm(inside - outside) < 12:
                continue
            core = cv2.erode(mask, kernel)
            if at_edge and cv2.countNonZero(rim & occupied) > 0.12 * cv2.countNonZero(rim):
                cand_s = float(np.median(saturation[mask > 0]))
                cand_v_vals = brightness_v[mask > 0]
                cand_v = float(np.median(cand_v_vals))
                cand_v75 = float(np.percentile(cand_v_vals, 75))
                if cand_s < 35.0 and cand_v >= 125.0 and cand_v75 >= 155.0:
                    # 1) Mảng nền mica chữ L/C ôm vòng quanh khối hàng đã khớp
                    if (area < 0.55 * bw * bh
                            and cv2.countNonZero(occupied[y:bottom, x:right]) >= 0.35 * bw * bh):
                        continue
                    # 2) Mảnh nền mica sáng + bóng đổ chéo/phản chiếu đèn bám mép/góc khung ngay cạnh hàng chuẩn
                    if area < 0.14 * w * h and (not core.any() or cv2.mean(edges, mask=core)[0] < 0.085 * 255):
                        continue
            if (area < 0.04 * w * h and cv2.countNonZero(rim & occupied) > 0.20 * cv2.countNonZero(rim)
                    and np.linalg.norm(inside[1:] - outside[1:]) < 6.0
                    and abs(inside[0] - outside[0]) < 45.0
                    and core.any() and cv2.mean(edges, mask=core)[0] < 0.005 * 255):
                continue
            # A thin shadow bordering a matched object can have one sharp side.
            if area < 0.01 * w * h and cv2.countNonZero(rim & occupied) > 0.15 * cv2.countNonZero(rim):
                core = cv2.erode(mask, kernel)
                if cv2.mean(edges, mask=core)[0] < 0.06 * 255:
                    continue
            # Replace weak YOLO fragments contained in a larger, segmented object.
            retained = []
            for candidate in candidates:
                (a, b, c, d), conf, unmatched, _ = candidate
                fragment_area = (c - a) * (d - b)
                if (not unmatched and conf < 0.30 and (right - x) * (bottom - y) > 1.35 * fragment_area
                        and cv2.countNonZero(mask[b:d, a:c]) > 0.35 * fragment_area):
                    continue
                retained.append(candidate)
            candidates = retained
            candidates.append((box, 0.0, True, mask))
            occupied |= mask
        for box, mask in self._thin_foreground_candidates(balanced):
            if cv2.countNonZero(mask & occupied) > 0.30 * cv2.countNonZero(mask):
                continue
            candidates.append((box, 0.0, True, mask))
            occupied |= mask
        kept = []
        for box, conf, unmatched, mask in candidates:
            x, y, right, bottom = box
            center = (float(x + right) / 2, float(y + bottom) / 2)
            if unmatched or conf < 0.35:
                if bottom <= rear_limit:
                    continue
                if mask is not None:
                    if cv2.countNonZero(mask & wall_mask) > 0.80 * cv2.countNonZero(mask):
                        continue
                elif cv2.countNonZero(wall_mask[y:bottom, x:right]) > 0.50 * (right-x) * (bottom-y):
                    continue
            # A confident closed-set detection can also lie entirely behind the lip.
            if rear_rim is not None and bottom < rear_rim[0] * center[0] + rear_rim[1]:
                continue
            if outline is not None and cv2.pointPolygonTest(outline, center, False) < 0:
                continue
            if mask is None and conf < 0.35:
                at_corner = ((x < 0.025 * w or right > 0.975 * w)
                             and (y < 0.025 * h or bottom > 0.975 * h))
                if conf < 0.10 and at_corner and max((right-x) / w, (bottom-y) / h) > 0.70:
                    continue
                # A weak box on a smooth wall/shadow has no independent object boundary.
                margin = max(4, round(min(right - x, bottom - y) * 0.10))
                local_edges = edges[max(0, y-margin):min(h, bottom+margin),
                                    max(0, x-margin):min(w, right+margin)]
                if local_edges.size and cv2.countNonZero(local_edges) < 0.001 * local_edges.size:
                    continue
            slim = min(right-x, bottom-y) < 0.25 * max(right-x, bottom-y)
            if mask is not None and (unmatched or conf < 0.35 or slim):
                area = cv2.countNonZero(mask)
                core = cv2.erode(mask, kernel)
                if area < 0.64 * (right-x) * (bottom-y) and cv2.mean(edges, mask=core)[0] < 0.025 * 255:
                    rim = cv2.dilate(mask, kernel) - mask
                    rim_area = cv2.countNonZero(rim)
                    if any(parent is not mask and cv2.countNonZero(mask[b:d, a:c]) > 0.45 * area
                           and cv2.countNonZero(rim & parent) > 0.16 * rim_area
                           for (a, b, c, d), parent in parents):
                        continue
            kept.append((box, conf, unmatched, mask))
        return kept
