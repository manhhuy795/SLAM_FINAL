"""Camera-independent foreground object localization for SLAM_KLTN CV inference.

This experimental module is intentionally decoupled from `cv_inference/preprocessing.py`
and `cv_inference/predictor.py` so that object localization and shape classification
can be evaluated, timed, and audited independently without modifying the production
inference pipeline.
"""

from dataclasses import dataclass, asdict
from enum import Enum
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple, Union

import cv2
import numpy as np
from PIL import Image

from cv_inference.preprocessing import load_image_rgb


class LocalizationStatus(str, Enum):
    """Explicit status codes for camera-independent object localization."""

    OK = "OK"
    NO_OBJECT_DETECTED = "NO_OBJECT_DETECTED"
    MULTIPLE_OBJECTS_DETECTED = "MULTIPLE_OBJECTS_DETECTED"
    INCOMPLETE_BOX_TRUNCATED = "INCOMPLETE_BOX_TRUNCATED"
    LOW_QUALITY_IMAGE = "LOW_QUALITY_IMAGE"
    UNCERTAIN_LOCALIZATION = "UNCERTAIN_LOCALIZATION"


@dataclass
class LocalizationResult:
    """Structured output from camera-independent foreground localization."""

    status: LocalizationStatus
    is_valid: bool
    confidence: float
    work_size: Tuple[int, int]
    original_size: Tuple[int, int]
    raw_bbox_xyxy: Optional[Tuple[int, int, int, int]]
    padded_crop_xyxy: Optional[Tuple[int, int, int, int]]
    object_area_ratio: float
    crop_area_ratio: float
    solidity: float
    saliency_score: float
    num_candidate_objects: int
    touches_border: bool
    quality_metrics: Dict[str, float]
    localization_time_ms: float
    reason: str
    cropped_image: Optional[Image.Image] = None

    def to_dict(self) -> Dict[str, Any]:
        """Serialize localization metadata (excluding PIL Image)."""
        data = asdict(self)
        data["status"] = self.status.value
        data.pop("cropped_image", None)
        return data


def fixed_center_crop(img: Image.Image, crop_fraction: float = 0.55) -> Image.Image:
    """Deterministic blind center crop used in the retrospective V4 diagnostic test.

    Assumes the object is centered at (W/2, H/2). Provided for comparative auditing only.
    """
    if not (0.1 <= crop_fraction <= 1.0):
        raise ValueError(f"crop_fraction must be in [0.1, 1.0], got {crop_fraction}")
    w, h = img.size
    cw = max(1, int(round(w * crop_fraction)))
    ch = max(1, int(round(h * crop_fraction)))
    x0 = (w - cw) // 2
    y0 = (h - ch) // 2
    return img.crop((x0, y0, x0 + cw, y0 + ch))


class CameraIndependentObjectLocalizer:
    """Classical OpenCV foreground object localizer without center-position assumptions.

    Algorithm Summary:
    1. Quality Gate: Checks minimum resolution, exposure range, and Laplacian sharpness.
    2. Border Background Modeling: Samples the outer perimeter strip in CIE LAB (a, b)
       and HSV (S) chromaticity space and clusters into K=3 background modes (handling
       multi-surface backgrounds such as wooden table + dark room floor/wall).
    3. Shadow-Invariant Foreground Masking: Computes pixel distance to the nearest
       border chromatic mode while explicitly suppressing dark low-saturation cast
       shadows (V < shadow_v_hard or (V < shadow_v_soft and S < shadow_s_max)).
    4. Connected Components & Contour Validation: Extracts candidate foreground blobs,
       merges nearby fragments of the same object, and checks for:
       - No object detected (`NO_OBJECT_DETECTED`)
       - Multiple separated objects (`MULTIPLE_OBJECTS_DETECTED`)
       - Border-truncated object (`INCOMPLETE_BOX_TRUNCATED`)
       - Low solidity / weak foreground saliency (`UNCERTAIN_LOCALIZATION`)
    5. Square Context-Preserving Crop: Expands the tight object bounding box by
       `pad_ratio` (default 0.30) into a square crop window clamped to image bounds.
    """

    def __init__(
        self,
        work_size: int = 224,
        border_strip: int = 14,
        num_bg_clusters: int = 3,
        min_chroma_dist: float = 22.0,
        shadow_v_hard: int = 55,
        shadow_v_soft: int = 85,
        shadow_s_max: int = 55,
        min_object_area_ratio: float = 0.012,
        max_object_area_ratio: float = 0.88,
        min_solidity: float = 0.55,
        min_saliency_score: float = 24.0,
        multi_object_area_ratio: float = 0.38,
        multi_object_min_gap_px: int = 18,
        pad_ratio: float = 0.30,
        min_crop_side_ratio: float = 0.38,
        min_image_side: int = 64,
        min_brightness: float = 18.0,
        max_brightness: float = 250.0,
        min_laplacian_var: float = 8.0,
        border_touch_margin: int = 2,
        core_refinement: bool = True,
    ):
        self.work_size = work_size
        self.border_strip = border_strip
        self.num_bg_clusters = num_bg_clusters
        self.min_chroma_dist = min_chroma_dist
        self.shadow_v_hard = shadow_v_hard
        self.shadow_v_soft = shadow_v_soft
        self.shadow_s_max = shadow_s_max
        self.min_object_area_ratio = min_object_area_ratio
        self.max_object_area_ratio = max_object_area_ratio
        self.min_solidity = min_solidity
        self.min_saliency_score = min_saliency_score
        self.multi_object_area_ratio = multi_object_area_ratio
        self.multi_object_min_gap_px = multi_object_min_gap_px
        self.pad_ratio = pad_ratio
        self.min_crop_side_ratio = min_crop_side_ratio
        self.min_image_side = min_image_side
        self.min_brightness = min_brightness
        self.max_brightness = max_brightness
        self.min_laplacian_var = min_laplacian_var
        self.border_touch_margin = border_touch_margin
        self.core_refinement = core_refinement

    def localize(
        self,
        image_input: Union[str, Path, Image.Image],
        allow_truncated: bool = False,
    ) -> LocalizationResult:
        """Localize foreground object and return crop + diagnostic status.

        Never silently returns an arbitrary background crop when localization fails.
        """
        t0 = time.perf_counter()

        try:
            if isinstance(image_input, (str, Path)):
                pil_img = load_image_rgb(image_input)
            elif isinstance(image_input, Image.Image):
                pil_img = image_input.convert("RGB")
            else:
                raise TypeError(f"Unsupported image input type: {type(image_input)}")
        except Exception as exc:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.LOW_QUALITY_IMAGE,
                is_valid=False,
                confidence=0.0,
                work_size=(self.work_size, self.work_size),
                original_size=(0, 0),
                raw_bbox_xyxy=None,
                padded_crop_xyxy=None,
                object_area_ratio=0.0,
                crop_area_ratio=0.0,
                solidity=0.0,
                saliency_score=0.0,
                num_candidate_objects=0,
                touches_border=False,
                quality_metrics={},
                localization_time_ms=round(elapsed, 3),
                reason=f"Image load error: {exc}",
                cropped_image=None,
            )

        orig_w, orig_h = pil_img.size
        if min(orig_w, orig_h) < self.min_image_side:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.LOW_QUALITY_IMAGE,
                is_valid=False,
                confidence=0.0,
                work_size=(self.work_size, self.work_size),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=None,
                padded_crop_xyxy=None,
                object_area_ratio=0.0,
                crop_area_ratio=0.0,
                solidity=0.0,
                saliency_score=0.0,
                num_candidate_objects=0,
                touches_border=False,
                quality_metrics={"min_side": float(min(orig_w, orig_h))},
                localization_time_ms=round(elapsed, 3),
                reason=f"Image dimensions ({orig_w}x{orig_h}) below minimum {self.min_image_side}px",
                cropped_image=None,
            )

        # Resize to fixed working resolution for deterministic, fast CPU localization
        work_pil = pil_img.resize(
            (self.work_size, self.work_size), Image.Resampling.BILINEAR
        )
        rgb = np.array(work_pil)
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)

        mean_brightness = float(gray.mean())
        std_brightness = float(gray.std())
        laplacian_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        quality_metrics = {
            "mean_brightness": round(mean_brightness, 2),
            "std_brightness": round(std_brightness, 2),
            "laplacian_var": round(laplacian_var, 2),
        }

        if mean_brightness < self.min_brightness or mean_brightness > self.max_brightness:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.LOW_QUALITY_IMAGE,
                is_valid=False,
                confidence=0.0,
                work_size=(self.work_size, self.work_size),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=None,
                padded_crop_xyxy=None,
                object_area_ratio=0.0,
                crop_area_ratio=0.0,
                solidity=0.0,
                saliency_score=0.0,
                num_candidate_objects=0,
                touches_border=False,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason=f"Extreme exposure (mean_brightness={mean_brightness:.1f})",
                cropped_image=None,
            )

        # Check if image is completely flat/empty before blur check so uniform empty images
        # report NO_OBJECT_DETECTED rather than blur failure
        lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV).astype(np.float32)
        L, A, B = lab[:, :, 0], lab[:, :, 1], lab[:, :, 2]
        H_chan, S, V = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

        W = self.work_size
        H = self.work_size
        b = self.border_strip

        border_mask = np.zeros((H, W), dtype=bool)
        border_mask[:b, :] = True
        border_mask[-b:, :] = True
        border_mask[:, :b] = True
        border_mask[:, -b:] = True

        # Feature vector: weighted chromaticity (a, b) and saturation (S)
        feat = np.stack([1.8 * A, 1.8 * B, 0.9 * S], axis=-1)
        border_feats = feat[border_mask]

        # Deterministic initialization + K-means for K=3 border background modes
        quantiles = np.linspace(0.15, 0.85, self.num_bg_clusters)
        init_idx = (quantiles * (len(border_feats) - 1)).astype(int)
        sort_order = np.argsort(border_feats[:, 0] + border_feats[:, 1] + border_feats[:, 2])
        centers = border_feats[sort_order[init_idx]].copy()

        for _ in range(8):
            dists_b = np.linalg.norm(border_feats[:, None, :] - centers[None, :, :], axis=-1)
            labels_b = np.argmin(dists_b, axis=-1)
            for k in range(self.num_bg_clusters):
                mask_k = labels_b == k
                if np.any(mask_k):
                    centers[k] = border_feats[mask_k].mean(axis=0)

        # Reject small, highly-saturated border clusters (< 16% of border and high chroma)
        # so a colorful foreground object touching one border edge is not absorbed as background
        dists_b = np.linalg.norm(border_feats[:, None, :] - centers[None, :, :], axis=-1)
        labels_b = np.argmin(dists_b, axis=-1)
        counts_b = np.bincount(labels_b, minlength=self.num_bg_clusters)
        majority_k = int(np.argmax(counts_b))
        valid_centers = []
        fg_border_mask = np.zeros(len(border_feats), dtype=bool)
        for k in range(self.num_bg_clusters):
            frac_k = counts_b[k] / float(len(border_feats))
            sat_k = centers[k][2] / 0.9  # recover HSV S
            if frac_k >= 0.16 or sat_k < 135.0:
                valid_centers.append(centers[k])
            else:
                fg_border_mask |= labels_b == k
        if not valid_centers:
            valid_centers = [centers[majority_k]]
        centers_arr = np.stack(valid_centers, axis=0)

        dists = np.linalg.norm(
            feat.reshape(-1, 1, 3) - centers_arr[None, :, :], axis=-1
        ).min(axis=-1).reshape(H, W)

        # Suppress dark cast shadows (wooden desk shadow or floor shadow)
        is_shadow = (V < self.shadow_v_hard) | (
            (V < self.shadow_v_soft) & (S < self.shadow_s_max)
        )
        dists_clean = np.where(is_shadow, 0.0, dists)

        # Compute 92nd-percentile background noise threshold on non-foreground border pixels
        border_dists = dists_clean[border_mask]
        bg_only_dists = (
            border_dists[~fg_border_mask]
            if np.any(~fg_border_mask)
            else border_dists
        )
        adaptive_thr = max(
            self.min_chroma_dist,
            float(np.percentile(bg_only_dists, 92)) + 6.0,
        )

        fg_mask = (dists_clean > adaptive_thr).astype(np.uint8) * 255
        kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_OPEN, kernel_open)
        fg_mask = cv2.morphologyEx(fg_mask, cv2.MORPH_CLOSE, kernel_close)

        num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(fg_mask)
        min_area_px = self.min_object_area_ratio * (W * H)

        candidates: List[Dict[str, Any]] = []
        for idx in range(1, num_labels):
            x, y, cw, ch, area = stats[idx]
            if area < min_area_px:
                continue
            comp_mask = (labels == idx).astype(np.uint8)
            if self.core_refinement and (cw > int(W * 0.86) or ch > int(H * 0.86)):
                comp_vals = dists_clean[labels == idx]
                core_thr = float(np.percentile(comp_vals, 45))
                core_mask = ((labels == idx) & (dists_clean > core_thr)).astype(np.uint8)
                ys, xs = np.where(core_mask > 0)
                if len(xs) >= min_area_px:
                    x = int(xs.min())
                    y = int(ys.min())
                    cw = int(xs.max() - x + 1)
                    ch = int(ys.max() - y + 1)
                    area = int(core_mask.sum())
                    comp_mask = core_mask
            contours, _ = cv2.findContours(
                comp_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            if not contours:
                continue
            hull = cv2.convexHull(contours[0])
            hull_area = max(float(cv2.contourArea(hull)), 1.0)
            solidity = float(area) / hull_area
            mean_saliency = float(dists_clean[labels == idx].mean())
            border_overlap = float((comp_mask & border_mask).sum()) / float(area)
            score = (
                float(area)
                * mean_saliency
                * max(solidity, 0.3)
                * max(0.15, 1.0 - 0.85 * border_overlap)
            )
            candidates.append(
                {
                    "idx": idx,
                    "bbox": (int(x), int(y), int(x + cw), int(y + ch)),
                    "area": float(area),
                    "solidity": solidity,
                    "saliency": mean_saliency,
                    "border_overlap": border_overlap,
                    "score": score,
                }
            )

        if not candidates:
            elapsed = (time.perf_counter() - t0) * 1000.0
            if laplacian_var < self.min_laplacian_var and std_brightness > 8.0:
                return LocalizationResult(
                    status=LocalizationStatus.LOW_QUALITY_IMAGE,
                    is_valid=False,
                    confidence=0.0,
                    work_size=(W, H),
                    original_size=(orig_w, orig_h),
                    raw_bbox_xyxy=None,
                    padded_crop_xyxy=None,
                    object_area_ratio=0.0,
                    crop_area_ratio=0.0,
                    solidity=0.0,
                    saliency_score=0.0,
                    num_candidate_objects=0,
                    touches_border=False,
                    quality_metrics=quality_metrics,
                    localization_time_ms=round(elapsed, 3),
                    reason=f"Severely blurred image (laplacian_var={laplacian_var:.2f})",
                    cropped_image=None,
                )
            return LocalizationResult(
                status=LocalizationStatus.NO_OBJECT_DETECTED,
                is_valid=False,
                confidence=0.0,
                work_size=(W, H),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=None,
                padded_crop_xyxy=None,
                object_area_ratio=0.0,
                crop_area_ratio=0.0,
                solidity=0.0,
                saliency_score=0.0,
                num_candidate_objects=0,
                touches_border=False,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason="No foreground connected component passed chromatic saliency threshold",
                cropped_image=None,
            )

        if laplacian_var < self.min_laplacian_var:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.LOW_QUALITY_IMAGE,
                is_valid=False,
                confidence=0.0,
                work_size=(W, H),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=None,
                padded_crop_xyxy=None,
                object_area_ratio=0.0,
                crop_area_ratio=0.0,
                solidity=0.0,
                saliency_score=0.0,
                num_candidate_objects=len(candidates),
                touches_border=False,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason=f"Severely blurred image (laplacian_var={laplacian_var:.2f})",
                cropped_image=None,
            )

        # Sort candidates by score descending
        candidates.sort(key=lambda c: c["score"], reverse=True)
        primary = candidates[0]

        # Merge nearby fragments that belong to the same physical object (e.g. specular split)
        # while keeping genuinely separated objects distinct
        px0, py0, px1, py1 = primary["bbox"]
        merged_indices = [primary["idx"]]
        distinct_secondary: List[Dict[str, Any]] = []

        for other in candidates[1:]:
            ox0, oy0, ox1, oy1 = other["bbox"]
            gap_x = max(0, max(px0 - ox1, ox0 - px1))
            gap_y = max(0, max(py0 - oy1, oy0 - py1))
            gap = float(np.hypot(gap_x, gap_y))
            if (
                gap < self.multi_object_min_gap_px
                and other["saliency"] >= primary["saliency"] * 0.70
                and other["border_overlap"] < 0.20
            ):
                px0 = min(px0, ox0)
                py0 = min(py0, oy0)
                px1 = max(px1, ox1)
                py1 = max(py1, oy1)
                merged_indices.append(other["idx"])
            elif (
                other["area"] >= primary["area"] * self.multi_object_area_ratio
                and other["saliency"] >= self.min_saliency_score
                and other["solidity"] >= self.min_solidity
                and other["border_overlap"] < 0.35
            ):
                distinct_secondary.append(other)

        merged_mask = np.isin(labels, merged_indices).astype(np.uint8)
        total_area = float(merged_mask.sum())
        obj_area_ratio = total_area / float(W * H)

        contours, _ = cv2.findContours(
            merged_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        all_pts = np.vstack(contours)
        hull = cv2.convexHull(all_pts)
        hull_area = max(float(cv2.contourArea(hull)), 1.0)
        solidity = float(total_area) / hull_area
        mean_saliency = float(dists_clean[merged_mask > 0].mean())

        # Check for multiple distinct objects
        if distinct_secondary:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.MULTIPLE_OBJECTS_DETECTED,
                is_valid=False,
                confidence=round(min(1.0, mean_saliency / 60.0), 4),
                work_size=(W, H),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=(px0, py0, px1, py1),
                padded_crop_xyxy=None,
                object_area_ratio=round(obj_area_ratio, 4),
                crop_area_ratio=0.0,
                solidity=round(solidity, 4),
                saliency_score=round(mean_saliency, 2),
                num_candidate_objects=1 + len(distinct_secondary),
                touches_border=False,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason=f"Detected {1 + len(distinct_secondary)} separated foreground objects",
                cropped_image=None,
            )

        # Check if object touches image border significantly (truncated object)
        m = self.border_touch_margin
        touches_left = px0 <= m and int(merged_mask[:, : m + 1].sum()) > (py1 - py0) * 0.35
        touches_right = px1 >= W - m and int(merged_mask[:, W - m - 1 :].sum()) > (py1 - py0) * 0.35
        touches_top = py0 <= m and int(merged_mask[: m + 1, :].sum()) > (px1 - px0) * 0.35
        touches_bottom = py1 >= H - m and int(merged_mask[H - m - 1 :, :].sum()) > (px1 - px0) * 0.35
        touches_border = bool(touches_left or touches_right or touches_top or touches_bottom)

        if touches_border and not allow_truncated:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.INCOMPLETE_BOX_TRUNCATED,
                is_valid=False,
                confidence=round(min(1.0, mean_saliency / 60.0), 4),
                work_size=(W, H),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=(px0, py0, px1, py1),
                padded_crop_xyxy=None,
                object_area_ratio=round(obj_area_ratio, 4),
                crop_area_ratio=0.0,
                solidity=round(solidity, 4),
                saliency_score=round(mean_saliency, 2),
                num_candidate_objects=1,
                touches_border=True,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason="Foreground object abuts image border (potentially truncated/incomplete)",
                cropped_image=None,
            )

        # Check uncertain localization (weak saliency, excessive area, or fragmented solidity)
        if (
            solidity < self.min_solidity
            or mean_saliency < self.min_saliency_score
            or obj_area_ratio > self.max_object_area_ratio
        ):
            elapsed = (time.perf_counter() - t0) * 1000.0
            return LocalizationResult(
                status=LocalizationStatus.UNCERTAIN_LOCALIZATION,
                is_valid=False,
                confidence=round(min(1.0, (mean_saliency / 60.0) * solidity), 4),
                work_size=(W, H),
                original_size=(orig_w, orig_h),
                raw_bbox_xyxy=(px0, py0, px1, py1),
                padded_crop_xyxy=None,
                object_area_ratio=round(obj_area_ratio, 4),
                crop_area_ratio=0.0,
                solidity=round(solidity, 4),
                saliency_score=round(mean_saliency, 2),
                num_candidate_objects=1,
                touches_border=touches_border,
                quality_metrics=quality_metrics,
                localization_time_ms=round(elapsed, 3),
                reason=(
                    f"Uncertain foreground mask (solidity={solidity:.2f}, "
                    f"saliency={mean_saliency:.1f}, area_ratio={obj_area_ratio:.2f})"
                ),
                cropped_image=None,
            )

        # Compute square context-preserving padded crop in work coordinates
        bw = px1 - px0
        bh = py1 - py0
        cx = 0.5 * (px0 + px1)
        cy = 0.5 * (py0 + py1)
        side = max(bw, bh) * (1.0 + 2.0 * self.pad_ratio)
        side = min(float(W), max(side, float(W) * self.min_crop_side_ratio))
        half = 0.5 * side

        cx0 = int(round(cx - half))
        cy0 = int(round(cy - half))
        cx1 = int(round(cx + half))
        cy1 = int(round(cy + half))

        # Shift window inside [0, W] x [0, H] while preserving square aspect ratio
        if cx0 < 0:
            cx1 = min(W, cx1 - cx0)
            cx0 = 0
        if cy0 < 0:
            cy1 = min(H, cy1 - cy0)
            cy0 = 0
        if cx1 > W:
            cx0 = max(0, cx0 - (cx1 - W))
            cx1 = W
        if cy1 > H:
            cy0 = max(0, cy0 - (cy1 - H))
            cy1 = H

        # Map padded crop coordinates back to original image resolution
        scale_x = orig_w / float(W)
        scale_y = orig_h / float(H)
        orig_cx0 = max(0, int(round(cx0 * scale_x)))
        orig_cy0 = max(0, int(round(cy0 * scale_y)))
        orig_cx1 = min(orig_w, max(orig_cx0 + 1, int(round(cx1 * scale_x))))
        orig_cy1 = min(orig_h, max(orig_cy0 + 1, int(round(cy1 * scale_y))))

        cropped_pil = pil_img.crop((orig_cx0, orig_cy0, orig_cx1, orig_cy1))
        crop_area_ratio = float((cx1 - cx0) * (cy1 - cy0)) / float(W * H)
        confidence = min(1.0, (mean_saliency / 55.0) * min(1.0, solidity / 0.75))
        elapsed = (time.perf_counter() - t0) * 1000.0

        return LocalizationResult(
            status=LocalizationStatus.OK,
            is_valid=True,
            confidence=round(float(confidence), 4),
            work_size=(W, H),
            original_size=(orig_w, orig_h),
            raw_bbox_xyxy=(px0, py0, px1, py1),
            padded_crop_xyxy=(cx0, cy0, cx1, cy1),
            object_area_ratio=round(obj_area_ratio, 4),
            crop_area_ratio=round(crop_area_ratio, 4),
            solidity=round(solidity, 4),
            saliency_score=round(mean_saliency, 2),
            num_candidate_objects=1,
            touches_border=touches_border,
            quality_metrics=quality_metrics,
            localization_time_ms=round(elapsed, 3),
            reason="Single complete foreground object localized",
            cropped_image=cropped_pil,
        )
