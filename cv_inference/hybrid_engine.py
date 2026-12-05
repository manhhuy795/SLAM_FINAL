"""Hybrid Multi-Model Inference & Deterministic Decision Engine for SLAM_KLTN.

Pipeline:
Android image -> FastAPI -> OpenCV ROI & Tray Precheck ->
Existing Models (YOLO V5-B + YOLO V4-D + MobileNetV3-Small ROI) ->
Deterministic Decision Engine -> WMS (`AUTO_ACCEPTED` | `NEEDS_REVIEW` | `REJECTED`).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
from pathlib import Path
import time
from typing import Any, Optional, Union

import cv2
import numpy as np
from PIL import Image
import torch
from ultralytics import YOLO

from cv_inference.config import (
    CLASSES,
    CLASS_TO_IDX,
    IDX_TO_CLASS,
    IMAGE_SIZE,
    REPO_ROOT,
)
from cv_inference.model import load_model
from cv_inference.object_localizer import (
    CameraIndependentObjectLocalizer,
    LocalizationStatus,
)
from cv_inference.preprocessing import load_image_rgb, preprocess_image, safe_exif_transpose


class DecisionStatus(str, Enum):
    """Operational decision states for WMS mission gating."""

    AUTO_ACCEPTED = "AUTO_ACCEPTED"
    NEEDS_REVIEW = "NEEDS_REVIEW"
    REJECTED = "REJECTED"


@dataclass
class BoundingBoxPrediction:
    """Single bounding box detection from a YOLO model."""

    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: list[float]
    area_ratio: float
    is_border_artifact: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class DetectorOutput:
    """Structured output from a single YOLO object detector."""

    model_name: str
    predicted_class: Optional[str]
    class_id: Optional[int]
    confidence: float
    bbox_xyxy: Optional[list[float]]
    num_valid_objects: int
    has_competing_class_on_same_object: bool
    competing_class: Optional[str]
    competing_confidence: float
    top1_margin: float
    all_detections: list[dict[str, Any]] = field(default_factory=list)
    latency_ms: float = 0.0


@dataclass
class ClassifierOutput:
    """Structured output from an ROI image classifier (MobileNetV3-Small)."""

    model_name: str
    predicted_class: str
    class_id: int
    confidence: float
    top1_margin: float
    probabilities: dict[str, float]
    roi_source: str
    roi_bbox_xyxy: list[int]
    latency_ms: float = 0.0


@dataclass
class DecisionOutcome:
    """Output of the deterministic Decision Engine."""

    decision_status: DecisionStatus
    predicted_class: Optional[str]
    class_id: Optional[int]
    confidence: float
    needs_review: bool
    rule_id: str
    reason: str
    conflict_detected: bool
    conflict_summary: Optional[str]
    agreed_models: list[str]


def compute_box_iou(box_a: list[float], box_b: list[float]) -> float:
    """Compute IoU between two [x1, y1, x2, y2] boxes."""
    x1 = max(box_a[0], box_b[0])
    y1 = max(box_a[1], box_b[1])
    x2 = min(box_a[2], box_b[2])
    y2 = min(box_a[3], box_b[3])
    inter_w = max(0.0, x2 - x1)
    inter_h = max(0.0, y2 - y1)
    inter = inter_w * inter_h
    if inter <= 0.0:
        return 0.0
    area_a = max(1e-6, (box_a[2] - box_a[0]) * (box_a[3] - box_a[1]))
    area_b = max(1e-6, (box_b[2] - box_b[0]) * (box_b[3] - box_b[1]))
    return float(inter / (area_a + area_b - inter))


def compute_center_distance_ratio(
    box_a: list[float], box_b: list[float], img_w: int, img_h: int
) -> float:
    """Compute normalized center-to-center distance between two boxes."""
    cax = 0.5 * (box_a[0] + box_a[2])
    cay = 0.5 * (box_a[1] + box_a[3])
    cbx = 0.5 * (box_b[0] + box_b[2])
    cby = 0.5 * (box_b[1] + box_b[3])
    dist = float(np.hypot(cax - cbx, cay - cby))
    return dist / float(max(1, min(img_w, img_h)))


def is_spurious_border_artifact(
    xyxy: list[float], conf: float, img_w: int, img_h: int
) -> bool:
    """Detect small or low-confidence edge/corner tray artifacts outside central tray."""
    x1, y1, x2, y2 = xyxy
    bw = max(1.0, x2 - x1)
    bh = max(1.0, y2 - y1)
    cx = 0.5 * (x1 + x2) / float(max(1, img_w))
    cy = 0.5 * (y1 + y2) / float(max(1, img_h))
    area_ratio = (bw * bh) / float(max(1, img_w * img_h))

    touches_extreme_edge = (
        x1 <= 0.02 * img_w
        or y1 <= 0.02 * img_h
        or x2 >= 0.98 * img_w
        or y2 >= 0.98 * img_h
    )
    center_near_border = cx < 0.08 or cx > 0.92 or cy < 0.08 or cy > 0.92

    if center_near_border and conf < 0.55:
        return True
    if touches_extreme_edge and area_ratio < 0.04 and conf < 0.60:
        return True
    if area_ratio < 0.004 or area_ratio > 0.92 or (area_ratio > 0.89 and conf < 0.47):
        return True
    return False


def cluster_physical_objects(
    boxes: list[BoundingBoxPrediction],
    img_w: int,
    img_h: int,
    min_distinct_conf: float = 0.35,
    same_object_iou_threshold: float = 0.25,
    same_object_center_dist_ratio: float = 0.16,
) -> list[list[BoundingBoxPrediction]]:
    """Group YOLO detections into physical object clusters.

    Detections with high overlap (`IoU >= 0.25` or close centers) belong to the
    SAME physical object (competing class hypotheses). Spatially separated
    clusters represent DISTINCT physical objects on the tray.
    """
    valid = [b for b in boxes if not b.is_border_artifact and b.confidence >= 0.25]
    valid.sort(key=lambda b: b.confidence, reverse=True)
    clusters: list[list[BoundingBoxPrediction]] = []

    for b in valid:
        assigned = False
        for cluster in clusters:
            primary = cluster[0]
            iou = compute_box_iou(primary.bbox_xyxy, b.bbox_xyxy)
            cdist = compute_center_distance_ratio(
                primary.bbox_xyxy, b.bbox_xyxy, img_w, img_h
            )
            if iou >= same_object_iou_threshold or cdist <= same_object_center_dist_ratio:
                cluster.append(b)
                assigned = True
                break
        if not assigned:
            if b.confidence >= min_distinct_conf and b.area_ratio >= 0.012:
                clusters.append([b])
            elif not clusters:
                # Keep weak primary object if it is the only detection
                clusters.append([b])

    return clusters


def crop_square_roi_pil(
    img_pil: Image.Image,
    xyxy: list[float] | tuple[float, float, float, float],
    pad_ratio: float = 0.20,
) -> tuple[Image.Image, list[int]]:
    """Extract a context-padded square crop around `xyxy` clamped to image bounds."""
    w, h = img_pil.size
    x1, y1, x2, y2 = xyxy
    bw = max(1.0, x2 - x1)
    bh = max(1.0, y2 - y1)
    side = max(bw, bh) * (1.0 + 2.0 * pad_ratio)
    cx = 0.5 * (x1 + x2)
    cy = 0.5 * (y1 + y2)
    nx1 = max(0, int(round(cx - 0.5 * side)))
    ny1 = max(0, int(round(cy - 0.5 * side)))
    nx2 = min(w, int(round(cx + 0.5 * side)))
    ny2 = min(h, int(round(cy + 0.5 * side)))
    if nx2 <= nx1 or ny2 <= ny1:
        return img_pil, [0, 0, w, h]
    return img_pil.crop((nx1, ny1, nx2, ny2)), [nx1, ny1, nx2, ny2]


def evaluate_decision_rules(
    *,
    quality_ok: bool,
    quality_reason: str,
    v5b: DetectorOutput,
    v4d: DetectorOutput,
    mnv3_roi: ClassifierOutput,
    mnv3_legacy: Optional[ClassifierOutput] = None,
    opencv_status: str = "OK",
    opencv_num_objects: int = 1,
) -> DecisionOutcome:
    """Pure, deterministic, unit-testable Decision Engine.

    Rules:
    1. R1_LOW_QUALITY_IMAGE -> REJECTED
    2. R2_MULTIPLE_OBJECTS_ON_TRAY -> REJECTED
    3. R3_EMPTY_TRAY_NO_OBJECT -> REJECTED
    4. D1_UNANIMOUS_CONSENSUS -> AUTO_ACCEPTED
    5. D2_DETECTOR_PLUS_CLASSIFIER_CONSENSUS -> AUTO_ACCEPTED
    6. D3_V5B_MNV3_CONSENSUS_V4D_SILENT -> AUTO_ACCEPTED
    7. D4_GEOMETRIC_PRISM_CONSENSUS -> AUTO_ACCEPTED
    8. D5_INTER_MODEL_CONFLICT_NEEDS_REVIEW -> NEEDS_REVIEW
    9. D6_LOW_CONFIDENCE_NEEDS_REVIEW -> NEEDS_REVIEW
    """
    # Rule 1: Image quality gate
    if not quality_ok:
        return DecisionOutcome(
            decision_status=DecisionStatus.REJECTED,
            predicted_class=None,
            class_id=None,
            confidence=0.0,
            needs_review=False,
            rule_id="R1_LOW_QUALITY_IMAGE",
            reason=quality_reason,
            conflict_detected=False,
            conflict_summary=None,
            agreed_models=[],
        )

    # Rule 2: Multiple physical objects on tray (strictly 1 object allowed on tray)
    if (
        v5b.num_valid_objects >= 2
        or v4d.num_valid_objects >= 2
        or (
            opencv_status == LocalizationStatus.MULTIPLE_OBJECTS_DETECTED.value
            and (v5b.num_valid_objects + v4d.num_valid_objects) >= 2
        )
    ):
        max_objs = max(v5b.num_valid_objects, v4d.num_valid_objects, opencv_num_objects)
        return DecisionOutcome(
            decision_status=DecisionStatus.REJECTED,
            predicted_class=None,
            class_id=None,
            confidence=0.0,
            needs_review=False,
            rule_id="R2_MULTIPLE_OBJECTS_ON_TRAY",
            reason=f"Detected {max_objs} distinct objects on tray (policy requires exactly 1 object)",
            conflict_detected=True,
            conflict_summary=f"v5b_objects={v5b.num_valid_objects}, v4d_objects={v4d.num_valid_objects}, opencv={opencv_status}",
            agreed_models=[],
        )

    # Rule 3: Empty tray / no object detected
    # Note: YOLO V5-B was trained with black-tray empty negatives, whereas V4-D can
    # emit a moderate-confidence box (0.35-0.55) on the empty black tray border itself.
    v5_has_obj = v5b.predicted_class is not None and v5b.confidence >= 0.25
    v4_has_obj = v4d.predicted_class is not None and v4d.confidence >= 0.35

    if not v5_has_obj and (not v4_has_obj or v4d.confidence < 0.60):
        return DecisionOutcome(
            decision_status=DecisionStatus.REJECTED,
            predicted_class=None,
            class_id=None,
            confidence=0.0,
            needs_review=False,
            rule_id="R3_EMPTY_TRAY_NO_OBJECT",
            reason="No cargo object detected on tray by primary black-tray detector YOLO V5-B",
            conflict_detected=False,
            conflict_summary=None,
            agreed_models=[],
        )

    if (
        not v4_has_obj
        and v5b.confidence < 0.50
        and opencv_status != LocalizationStatus.OK.value
    ):
        return DecisionOutcome(
            decision_status=DecisionStatus.REJECTED,
            predicted_class=None,
            class_id=None,
            confidence=0.0,
            needs_review=False,
            rule_id="R3_EMPTY_TRAY_NO_OBJECT",
            reason="Weak single-detector box rejected by OpenCV empty-tray check and YOLO V4-D",
            conflict_detected=False,
            conflict_summary=None,
            agreed_models=[],
        )

    c5 = v5b.predicted_class if v5_has_obj else None
    c4 = v4d.predicted_class if v4_has_obj else None
    cm = mnv3_roi.predicted_class
    cl = mnv3_legacy.predicted_class if mnv3_legacy is not None else None
    cl_conf = mnv3_legacy.confidence if mnv3_legacy is not None else 0.0

    active_preds = []
    if c5 is not None:
        active_preds.append(("yolo_v5b", c5, v5b.confidence))
    if c4 is not None:
        active_preds.append(("yolo_v4d", c4, v4d.confidence))
    if cm is not None:
        active_preds.append(("mobilenet_v3_roi", cm, mnv3_roi.confidence))
    if cl is not None:
        active_preds.append(("mobilenet_v3_v3_legacy", cl, cl_conf))

    core_classes = {x for x in (c5, c4, cm) if x is not None}
    conflict_detected = (
        len(core_classes) > 1 or v5b.has_competing_class_on_same_object
    )
    conflict_summary = (
        ", ".join(f"{m}={cls_name}({conf:.2f})" for m, cls_name, conf in active_preds)
        if conflict_detected
        else None
    )

    # Check if both MobileNet classifiers strongly contradict a rectangular_box detector claim
    mnv3_contradicts_box = (
        cl is not None
        and cl != "rectangular_box"
        and cl_conf >= 0.48
        and (cm != "rectangular_box" or v5b.confidence < 0.62)
    )

    # Rule D1: Unanimous 3-of-3 core agreement (V5-B == V4-D == MobileNetV3 ROI)
    if c5 is not None and c5 == c4 == cm:
        legacy_ok = (
            cl is None
            or cl == c5
            or (v5b.confidence >= 0.64 and v4d.confidence >= 0.68)
        )
        margin_ok = (
            not v5b.has_competing_class_on_same_object
            or v5b.top1_margin >= 0.15
            or cl == c5
        )
        if (
            v5b.confidence >= 0.50
            and v4d.confidence >= 0.50
            and mnv3_roi.confidence >= 0.55
            and mnv3_roi.top1_margin >= 0.15
            and legacy_ok
            and margin_ok
        ):
            agreed = ["yolo_v5b", "yolo_v4d", "mobilenet_v3_roi"]
            if cl == c5:
                agreed.append("mobilenet_v3_v3_legacy")
            conf_score = round(
                float((v5b.confidence + v4d.confidence + mnv3_roi.confidence) / 3.0), 4
            )
            return DecisionOutcome(
                decision_status=DecisionStatus.AUTO_ACCEPTED,
                predicted_class=c5,
                class_id=CLASS_TO_IDX[c5],
                confidence=conf_score,
                needs_review=False,
                rule_id="D1_UNANIMOUS_3_OF_3",
                reason=f"Core models (YOLO V5-B, YOLO V4-D, MobileNetV3 ROI) unanimously agree on '{c5}'",
                conflict_detected=False,
                conflict_summary=None,
                agreed_models=agreed,
            )

    # Rule D2: Detector consensus (YOLO V5-B == YOLO V4-D) backed by MobileNetV3 ROI without competing class conflict
    if c5 is not None and c5 == c4:
        competing_conflict = (
            v5b.has_competing_class_on_same_object and cm == v5b.competing_class
        )
        classifier_agrees = (cm == c5 and mnv3_roi.top1_margin >= 0.15) or (
            cl == c5 and cl_conf >= 0.45 and mnv3_roi.top1_margin >= 0.15 and not competing_conflict
        )
        if (
            v5b.confidence >= 0.55
            and v4d.confidence >= 0.70
            and classifier_agrees
            and not competing_conflict
            and (not v5b.has_competing_class_on_same_object or v5b.top1_margin >= 0.15)
        ):
            agreed = ["yolo_v5b", "yolo_v4d"]
            if cm == c5:
                agreed.append("mobilenet_v3_roi")
            if cl == c5:
                agreed.append("mobilenet_v3_v3_legacy")
            conf_score = round(float(0.5 * (v5b.confidence + v4d.confidence)), 4)
            return DecisionOutcome(
                decision_status=DecisionStatus.AUTO_ACCEPTED,
                predicted_class=c5,
                class_id=CLASS_TO_IDX[c5],
                confidence=conf_score,
                needs_review=False,
                rule_id="D2_DETECTOR_CONSENSUS_V5B_V4D",
                reason=f"Both object detectors (YOLO V5-B={v5b.confidence:.2f}, YOLO V4-D={v4d.confidence:.2f}) and ROI classifier agree on '{c5}'",
                conflict_detected=conflict_detected,
                conflict_summary=conflict_summary,
                agreed_models=agreed,
            )

    # Rule D3: V5-B + MobileNetV3 consensus when V4-D has no detection (common on dark-tray rectangular_box)
    if c5 is not None and c4 is None and c5 == cm:
        if (
            v5b.confidence >= 0.65
            and mnv3_roi.confidence >= 0.70
            and not mnv3_contradicts_box
            and (not v5b.has_competing_class_on_same_object or v5b.top1_margin >= 0.20)
        ):
            agreed = ["yolo_v5b", "mobilenet_v3_roi"]
            if cl == c5:
                agreed.append("mobilenet_v3_v3_legacy")
            conf_score = round(float(0.5 * (v5b.confidence + mnv3_roi.confidence)), 4)
            return DecisionOutcome(
                decision_status=DecisionStatus.AUTO_ACCEPTED,
                predicted_class=c5,
                class_id=CLASS_TO_IDX[c5],
                confidence=conf_score,
                needs_review=False,
                rule_id="D3_V5B_MNV3_CONSENSUS_V4D_SILENT",
                reason=(
                    f"YOLO V5-B ({v5b.confidence:.2f}) and MobileNetV3 ROI ({mnv3_roi.confidence:.2f}) "
                    f"agree on '{c5}' while YOLO V4-D is below detection threshold"
                ),
                conflict_detected=False,
                conflict_summary=None,
                agreed_models=agreed,
            )

    # Rule D4: Geometric specialist consensus (YOLO V4-D + MobileNetV3 ROI + Legacy) on triangular_prism
    if (
        c4 == "triangular_prism"
        and cm == "triangular_prism"
        and c5 == "rectangular_box"
    ):
        if v4d.confidence >= 0.75 and mnv3_roi.confidence >= 0.65 and (cl is None or cl == "triangular_prism"):
            agreed = ["yolo_v4d", "mobilenet_v3_roi"]
            if cl == "triangular_prism":
                agreed.append("mobilenet_v3_v3_legacy")
            conf_score = round(float(0.5 * (v4d.confidence + mnv3_roi.confidence)), 4)
            return DecisionOutcome(
                decision_status=DecisionStatus.AUTO_ACCEPTED,
                predicted_class="triangular_prism",
                class_id=CLASS_TO_IDX["triangular_prism"],
                confidence=conf_score,
                needs_review=False,
                rule_id="D4_V4D_MNV3_PRISM_CONSENSUS",
                reason=(
                    f"Geometric specialists YOLO V4-D ({v4d.confidence:.2f}) and MobileNetV3 ROI "
                    f"({mnv3_roi.confidence:.2f}) confirm 'triangular_prism' over V5-B box bias"
                ),
                conflict_detected=True,
                conflict_summary=conflict_summary,
                agreed_models=agreed,
            )

    # Rule D5 / D6: All other inter-model conflicts or low-confidence cases -> NEEDS_REVIEW
    # Select best candidate class for operator review using 4-model specialist voting:
    best_cls: Optional[str] = None
    best_models: list[str] = []
    best_conf = 0.0

    # Priority 1: Both MobileNet ROI classifiers strongly agree on cylinder
    if cm == "cylinder" and mnv3_roi.confidence >= 0.80 and cl == "cylinder" and cl_conf >= 0.43:
        best_cls = "cylinder"
        best_models = ["mobilenet_v3_roi", "mobilenet_v3_v3_legacy"]
        best_conf = float(0.5 * (mnv3_roi.confidence + cl_conf))
    # Priority 2: V5-B and V4-D agree on triangular_prism or cylinder
    elif c5 is not None and c5 == c4 and c5 in ("triangular_prism", "cylinder"):
        best_cls = c5
        best_models = ["yolo_v5b", "yolo_v4d"]
        best_conf = float(0.5 * (v5b.confidence + v4d.confidence))
    # Priority 2b: V5-B has competing class on same object that matches MobileNetV3 ROI
    elif (
        v5b.has_competing_class_on_same_object
        and v5b.competing_class == cm
        and mnv3_roi.confidence >= 0.48
    ):
        best_cls = cm
        best_models = ["yolo_v5b_secondary", "mobilenet_v3_roi"]
        best_conf = float(0.5 * (v5b.competing_confidence + mnv3_roi.confidence))
    # Priority 3: V4-D and MobileNetV3 ROI agree on the same class
    elif c4 is not None and c4 == cm:
        best_cls = c4
        best_models = ["yolo_v4d", "mobilenet_v3_roi"]
        if cl == c4:
            best_models.append("mobilenet_v3_v3_legacy")
        best_conf = float(0.5 * (v4d.confidence + mnv3_roi.confidence))
    # Priority 4: Both MobileNetV3 ROI and MobileNetV3 Legacy agree on triangular_prism or cylinder
    elif cm == cl and cm == "triangular_prism" and mnv3_roi.confidence >= 0.45:
        best_cls = "triangular_prism"
        best_models = ["mobilenet_v3_roi", "mobilenet_v3_v3_legacy"]
        best_conf = float(0.5 * (mnv3_roi.confidence + cl_conf))
    # Priority 4b: Both MobileNetV3 ROI and MobileNetV3 Legacy agree (when V4-D is silent or low-conf box)
    elif cm == cl and mnv3_roi.confidence >= 0.55 and (c4 is None or v4d.confidence < 0.50):
        best_cls = cm
        best_models = ["mobilenet_v3_roi", "mobilenet_v3_v3_legacy"]
        best_conf = float(0.5 * (mnv3_roi.confidence + cl_conf))
    # Priority 5: V4-D strongly predicts triangular_prism (>= 0.75) and V5-B has secondary prism box or Legacy agrees
    elif c4 == "triangular_prism" and v4d.confidence >= 0.75 and (
        cl == "triangular_prism"
        or (v5b.has_competing_class_on_same_object and v5b.competing_class == "triangular_prism")
    ):
        best_cls = "triangular_prism"
        best_models = ["yolo_v4d"]
        if cl == "triangular_prism":
            best_models.append("mobilenet_v3_v3_legacy")
        best_conf = v4d.confidence
    # Priority 6: V5-B and MobileNetV3 ROI agree
    elif c5 is not None and c5 == cm:
        best_cls = c5
        best_models = ["yolo_v5b", "mobilenet_v3_roi"]
        best_conf = float(0.5 * (v5b.confidence + mnv3_roi.confidence))
    else:
        # Majority vote across all active models, fallback to MobileNetV3 ROI if high confidence (>= 0.85) else V5-B
        vote_counts: dict[str, list[tuple[str, float]]] = {}
        for m_name, cls_name, conf in active_preds:
            vote_counts.setdefault(cls_name, []).append((m_name, conf))
        best_votes = sorted(
            vote_counts.items(),
            key=lambda kv: (len(kv[1]), float(np.mean([x[1] for x in kv[1]]))),
            reverse=True,
        )
        if best_votes and len(best_votes[0][1]) >= 2:
            best_cls = best_votes[0][0]
            best_models = [m for m, _ in best_votes[0][1]]
            best_conf = float(np.mean([cf for _, cf in best_votes[0][1]]))
        elif mnv3_roi.confidence >= 0.85:
            best_cls = cm
            best_models = ["mobilenet_v3_roi"]
            best_conf = mnv3_roi.confidence
        elif c5 is not None:
            best_cls = c5
            best_models = ["yolo_v5b"]
            best_conf = v5b.confidence
        else:
            best_cls = cm
            best_models = ["mobilenet_v3_roi"]
            best_conf = mnv3_roi.confidence

    rule_id = (
        "D5_INTER_MODEL_CONFLICT_NEEDS_REVIEW"
        if conflict_detected
        else "D6_LOW_CONFIDENCE_NEEDS_REVIEW"
    )
    reason = (
        f"Inter-model conflict detected ({conflict_summary}); operator review required"
        if conflict_detected
        else f"Confidence below strict auto-accept threshold for '{best_cls}'; operator review required"
    )

    return DecisionOutcome(
        decision_status=DecisionStatus.NEEDS_REVIEW,
        predicted_class=best_cls,
        class_id=CLASS_TO_IDX[best_cls] if best_cls in CLASS_TO_IDX else None,
        confidence=round(float(best_conf), 4),
        needs_review=True,
        rule_id=rule_id,
        reason=reason,
        conflict_detected=conflict_detected,
        conflict_summary=conflict_summary,
        agreed_models=best_models,
    )


class HybridCargoInferenceEngine:
    """Production-grade Hybrid Inference Engine combining YOLO V5-B, YOLO V4-D,
    OpenCV ROI Localization, and MobileNetV3-Small ROI Classification.
    """

    def __init__(
        self,
        yolo_v5b_path: Optional[Union[str, Path]] = None,
        yolo_v4d_path: Optional[Union[str, Path]] = None,
        mobilenet_roi_path: Optional[Union[str, Path]] = None,
        mobilenet_v3_legacy_path: Optional[Union[str, Path]] = None,
        device: Optional[str] = None,
        dry_run: bool = True,
    ) -> None:
        self.dry_run = bool(dry_run)
        self.device = torch.device(
            device if device else ("cuda" if torch.cuda.is_available() else "cpu")
        )

        self.yolo_v5b_path = Path(
            yolo_v5b_path
            or (REPO_ROOT / "models" / "yolo_v5" / "yolo11n_v5b_best.pt")
        )
        self.yolo_v4d_path = Path(
            yolo_v4d_path
            or (REPO_ROOT / "models" / "yolo_v4" / "yolo11n_v4d_best.pt")
        )
        default_mnv3_roi = REPO_ROOT / "models" / "mobilenet_v3_v5b_roi.pth"
        fallback_mnv3 = REPO_ROOT / "cv_inference" / "best_v3.pth"
        self.mobilenet_roi_path = Path(
            mobilenet_roi_path
            or (default_mnv3_roi if default_mnv3_roi.is_file() else fallback_mnv3)
        )
        self.mobilenet_v3_legacy_path = Path(
            mobilenet_v3_legacy_path or fallback_mnv3
        )

        self.yolo_v5b = YOLO(str(self.yolo_v5b_path))
        self.yolo_v4d = YOLO(str(self.yolo_v4d_path))
        self.mnv3_roi_model, self.mnv3_roi_meta = load_model(
            self.mobilenet_roi_path, device=self.device
        )
        self.mnv3_legacy_model, self.mnv3_legacy_meta = load_model(
            self.mobilenet_v3_legacy_path, device=self.device
        )
        self.localizer = CameraIndependentObjectLocalizer()

    def _run_yolo_detector(
        self,
        model: YOLO,
        model_name: str,
        img_rgb: np.ndarray,
        imgsz: int = 640,
        conf_floor: float = 0.10,
        iou_thres: float = 0.45,
    ) -> DetectorOutput:
        t0 = time.perf_counter()
        h, w = img_rgb.shape[:2]
        img_bgr = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)
        res = model.predict(
            source=img_bgr,
            imgsz=imgsz,
            conf=conf_floor,
            iou=iou_thres,
            verbose=False,
        )[0]

        raw_boxes: list[BoundingBoxPrediction] = []
        for b in res.boxes:
            c_id = int(b.cls.item())
            c_name = IDX_TO_CLASS.get(c_id, f"class_{c_id}")
            cf = float(b.conf.item())
            xyxy = [round(float(x), 2) for x in b.xyxy[0].tolist()]
            bw = max(1.0, xyxy[2] - xyxy[0])
            bh = max(1.0, xyxy[3] - xyxy[1])
            area_r = round(float((bw * bh) / max(1, w * h)), 4)
            is_art = is_spurious_border_artifact(xyxy, cf, w, h)
            raw_boxes.append(
                BoundingBoxPrediction(
                    class_id=c_id,
                    class_name=c_name,
                    confidence=round(cf, 4),
                    bbox_xyxy=xyxy,
                    area_ratio=area_r,
                    is_border_artifact=is_art,
                )
            )

        clusters = cluster_physical_objects(raw_boxes, w, h)
        num_valid_objects = len(clusters)

        if not clusters:
            elapsed = (time.perf_counter() - t0) * 1000.0
            return DetectorOutput(
                model_name=model_name,
                predicted_class=None,
                class_id=None,
                confidence=0.0,
                bbox_xyxy=None,
                num_valid_objects=0,
                has_competing_class_on_same_object=False,
                competing_class=None,
                competing_confidence=0.0,
                top1_margin=0.0,
                all_detections=[b.to_dict() for b in raw_boxes],
                latency_ms=round(elapsed, 2),
            )

        primary_cluster = clusters[0]
        top1 = primary_cluster[0]
        competing: Optional[BoundingBoxPrediction] = None
        for cand in primary_cluster[1:]:
            if cand.class_id != top1.class_id and cand.confidence >= 0.25:
                competing = cand
                break

        has_competing = competing is not None
        comp_cls = competing.class_name if competing else None
        comp_conf = competing.confidence if competing else 0.0
        margin = round(top1.confidence - comp_conf, 4)
        elapsed = (time.perf_counter() - t0) * 1000.0

        return DetectorOutput(
            model_name=model_name,
            predicted_class=top1.class_name,
            class_id=top1.class_id,
            confidence=top1.confidence,
            bbox_xyxy=top1.bbox_xyxy,
            num_valid_objects=num_valid_objects,
            has_competing_class_on_same_object=has_competing,
            competing_class=comp_cls,
            competing_confidence=comp_conf,
            top1_margin=margin,
            all_detections=[b.to_dict() for b in raw_boxes],
            latency_ms=round(elapsed, 2),
        )

    @torch.inference_mode()
    def _run_mobilenet_classifier(
        self,
        model: torch.nn.Module,
        model_name: str,
        crop_pil: Image.Image,
        roi_source: str,
        roi_bbox_xyxy: list[int],
    ) -> ClassifierOutput:
        t0 = time.perf_counter()
        tensor = preprocess_image(crop_pil, target_size=IMAGE_SIZE).to(self.device)
        logits = model(tensor)
        probs_np = torch.softmax(logits, dim=1)[0].cpu().numpy()
        sorted_idx = np.argsort(probs_np)[::-1]
        top1_idx = int(sorted_idx[0])
        top2_idx = int(sorted_idx[1])
        top1_conf = float(probs_np[top1_idx])
        top2_conf = float(probs_np[top2_idx])
        elapsed = (time.perf_counter() - t0) * 1000.0

        return ClassifierOutput(
            model_name=model_name,
            predicted_class=IDX_TO_CLASS[top1_idx],
            class_id=top1_idx,
            confidence=round(top1_conf, 4),
            top1_margin=round(top1_conf - top2_conf, 4),
            probabilities={
                IDX_TO_CLASS[i]: round(float(probs_np[i]), 4) for i in range(len(CLASSES))
            },
            roi_source=roi_source,
            roi_bbox_xyxy=roi_bbox_xyxy,
            latency_ms=round(elapsed, 2),
        )

    def predict(
        self,
        image_input: Union[str, Path, Image.Image, np.ndarray],
        imgsz: int = 640,
    ) -> dict[str, Any]:
        """Run the complete Hybrid Inference & Decision Engine pipeline."""
        t_start = time.perf_counter()

        # 1. Decode image safely
        try:
            if isinstance(image_input, (str, Path)):
                img_pil = load_image_rgb(image_input)
            elif isinstance(image_input, Image.Image):
                img_pil = safe_exif_transpose(image_input).convert("RGB")
            elif isinstance(image_input, np.ndarray):
                if image_input.ndim != 3:
                    raise ValueError("Expected 3-channel image array")
                img_pil = Image.fromarray(image_input).convert("RGB")
            else:
                raise TypeError(f"Unsupported image input type: {type(image_input)}")
        except Exception as exc:
            total_ms = round((time.perf_counter() - t_start) * 1000.0, 2)
            return {
                "predicted_class": None,
                "class_id": None,
                "decision_status": DecisionStatus.REJECTED.value,
                "confidence": 0.0,
                "needs_review": False,
                "dry_run": self.dry_run,
                "rule_id": "R1_LOW_QUALITY_IMAGE",
                "reason": f"Image decode error: {exc}",
                "conflict_detected": False,
                "conflict_summary": None,
                "model_predictions": {},
                "inference_latency_ms": total_ms,
            }

        w, h = img_pil.size
        img_rgb = np.asarray(img_pil)

        # Basic quality gate
        gray = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2GRAY)
        mean_bright = float(gray.mean())
        lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        quality_ok = True
        quality_reason = "OK"
        if min(w, h) < 64:
            quality_ok = False
            quality_reason = f"Image resolution too small ({w}x{h} < 64px)"
        elif mean_bright < 10.0 or mean_bright > 252.0:
            quality_ok = False
            quality_reason = f"Abnormal exposure (mean_brightness={mean_bright:.1f})"
        elif lap_var < 2.5:
            quality_ok = False
            quality_reason = f"Severely blurred or uniform image (laplacian_var={lap_var:.2f})"

        # 2. OpenCV ROI preprocessing & multi-object check
        loc_res = self.localizer.localize(img_pil, allow_truncated=True)

        # 3. YOLO V5-B & YOLO V4-D inference
        v5b_out = self._run_yolo_detector(
            self.yolo_v5b, "yolo_v5b", img_rgb, imgsz=imgsz
        )
        v4d_out = self._run_yolo_detector(
            self.yolo_v4d, "yolo_v4d", img_rgb, imgsz=imgsz
        )

        # 4. Select best ROI crop for MobileNetV3-Small
        if v5b_out.bbox_xyxy is not None and v5b_out.confidence >= 0.25:
            roi_pil, roi_xyxy = crop_square_roi_pil(
                img_pil, v5b_out.bbox_xyxy, pad_ratio=0.20
            )
            roi_source = "yolo_v5b_bbox"
        elif v4d_out.bbox_xyxy is not None and v4d_out.confidence >= 0.25:
            roi_pil, roi_xyxy = crop_square_roi_pil(
                img_pil, v4d_out.bbox_xyxy, pad_ratio=0.20
            )
            roi_source = "yolo_v4d_bbox"
        elif loc_res.cropped_image is not None and loc_res.padded_crop_xyxy is not None:
            roi_pil = loc_res.cropped_image
            roi_xyxy = list(loc_res.padded_crop_xyxy)
            roi_source = "opencv_localizer_bbox"
        else:
            roi_pil = img_pil
            roi_xyxy = [0, 0, w, h]
            roi_source = "full_frame_fallback"

        mnv3_roi_out = self._run_mobilenet_classifier(
            self.mnv3_roi_model,
            "mobilenet_v3_v5b_roi",
            roi_pil,
            roi_source=roi_source,
            roi_bbox_xyxy=roi_xyxy,
        )
        mnv3_legacy_out = self._run_mobilenet_classifier(
            self.mnv3_legacy_model,
            "mobilenet_v3_v3_legacy",
            roi_pil,
            roi_source=roi_source,
            roi_bbox_xyxy=roi_xyxy,
        )

        # 5. Deterministic Decision Engine
        outcome = evaluate_decision_rules(
            quality_ok=quality_ok,
            quality_reason=quality_reason,
            v5b=v5b_out,
            v4d=v4d_out,
            mnv3_roi=mnv3_roi_out,
            mnv3_legacy=mnv3_legacy_out,
            opencv_status=loc_res.status.value,
            opencv_num_objects=loc_res.num_candidate_objects,
        )

        total_ms = round((time.perf_counter() - t_start) * 1000.0, 2)

        # Construct primary bounding box for WMS overlay
        primary_bbox = v5b_out.bbox_xyxy or v4d_out.bbox_xyxy
        detections = []
        if outcome.predicted_class is not None and primary_bbox is not None:
            detections.append(
                {
                    "class_id": outcome.class_id,
                    "class_name": outcome.predicted_class,
                    "confidence": outcome.confidence,
                    "bbox_xyxy": primary_bbox,
                    "decision_status": outcome.decision_status.value,
                    "needs_review": outcome.needs_review,
                }
            )

        return {
            "predicted_class": outcome.predicted_class,
            "class_id": outcome.class_id,
            "decision_status": outcome.decision_status.value,
            "confidence": outcome.confidence,
            "needs_review": outcome.needs_review,
            "dry_run": self.dry_run,
            "rule_id": outcome.rule_id,
            "reason": outcome.reason,
            "conflict_detected": outcome.conflict_detected,
            "conflict_summary": outcome.conflict_summary,
            "agreed_models": outcome.agreed_models,
            "image_size": {"width": w, "height": h},
            "quality_metrics": {
                "mean_brightness": round(mean_bright, 2),
                "laplacian_sharpness": round(lap_var, 2),
                "quality_ok": quality_ok,
            },
            "model_predictions": {
                "yolo_v5b": asdict(v5b_out),
                "yolo_v4d": asdict(v4d_out),
                "mobilenet_v3_roi": asdict(mnv3_roi_out),
                "mobilenet_v3_v3_legacy": asdict(mnv3_legacy_out),
                "opencv_roi": {
                    "status": loc_res.status.value,
                    "is_valid": loc_res.is_valid,
                    "num_candidate_objects": loc_res.num_candidate_objects,
                    "object_area_ratio": loc_res.object_area_ratio,
                    "solidity": loc_res.solidity,
                    "saliency_score": loc_res.saliency_score,
                    "reason": loc_res.reason,
                    "latency_ms": loc_res.localization_time_ms,
                },
            },
            "detections": detections,
            "inference_latency_ms": total_ms,
        }
