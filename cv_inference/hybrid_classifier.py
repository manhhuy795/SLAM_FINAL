"""SLAM_KLTN — Hybrid Classifier: MobileNetV3-Small + OpenCV Geometric Verification.

Fusion Architecture:
1. Base classification from MobileNetV3-Small Improved.
2. Geometric feature extraction from GeometricAnalyzer.
3. Explainable rule-based fusion with strict safety gates:
   - High MobileNet confidence (>=0.85) defaults to MobileNet unless severe contradiction.
   - Low geometry evidence quality (LOW, NO_SIGNAL) never overrides MobileNet.
   - Targeted Prism rescue when MobileNet is uncertain (Box conf < 0.70) and Geometry shows
     acute angle junctions, triangular vertices, or significant slanted line ratio.
   - Targeted Cylinder rescue when circularity is unambiguously high (>=0.84).
   - Conflicting / irreconcilable signals emit NEEDS_REVIEW rather than forced classification.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Optional, Tuple, Union

import numpy as np
from PIL import Image
import torch
import torch.nn as nn
from torchvision import models

from cv_inference.geometry_analyzer import GeometricAnalyzer, GeometryAnalysisResult
from cv_inference.preprocessing_standardized import preprocess_for_mobilenet

CLASSES = ("cylinder", "rectangular_box", "triangular_prism")
IDX_TO_CLASS = {0: "cylinder", 1: "rectangular_box", 2: "triangular_prism"}
CLASS_TO_IDX = {v: k for k, v in IDX_TO_CLASS.items()}


@dataclass
class HybridPrediction:
    final_class_id: int
    final_class_name: str
    decision_type: str  # MOBILENET_DIRECT, GEOMETRY_OVERRIDE, GEOMETRY_CONFIRM, NEEDS_REVIEW
    needs_review: bool
    is_override: bool
    mobilenet_class_id: int
    mobilenet_class_name: str
    mobilenet_confidence: float
    mobilenet_probabilities: Dict[str, float]
    geometry_quality: str
    geometry_candidate: str
    geometry_scores: Dict[str, float]
    diagnostic_flags: Dict[str, bool]
    explanation: str
    latency_ms: float
    geometry_result: Optional[GeometryAnalysisResult] = None


class HybridClassifier:
    """Combines MobileNetV3-Small with OpenCV geometric analysis for robust classification."""

    def __init__(
        self,
        checkpoint_path: Union[str, Path] = "models/mobilenet_v3_improved/best.pth",
        device: Optional[Union[str, torch.device]] = None,
        confidence_threshold_high: float = 0.85,
        uncertainty_margin: float = 0.20,
    ):
        self.device = torch.device(device) if device is not None else torch.device("cpu")
        self.checkpoint_path = Path(checkpoint_path)
        self.confidence_threshold_high = confidence_threshold_high
        self.uncertainty_margin = uncertainty_margin

        # Initialize MobileNetV3-Small
        self.model = self._load_mobilenet(self.checkpoint_path, self.device)
        # Initialize Geometric Analyzer
        self.geom_analyzer = GeometricAnalyzer()

    def _load_mobilenet(self, path: Path, device: torch.device) -> nn.Module:
        """Loads MobileNetV3-Small with weights_only=True."""
        if not path.is_file():
            raise FileNotFoundError(f"Checkpoint not found at: {path}")
        model = models.mobilenet_v3_small(weights=None)
        in_features = model.classifier[3].in_features
        model.classifier[3] = nn.Linear(in_features, len(CLASSES))

        state = torch.load(path, map_location=device, weights_only=True)
        model.load_state_dict(state, strict=True)
        model.to(device)
        model.eval()
        return model

    @torch.inference_mode()
    def predict(
        self,
        image_input: Union[str, Path, Image.Image, np.ndarray],
        bbox: Optional[Tuple[int, int, int, int]] = None,
        pad_ratio: float = 0.14,
    ) -> HybridPrediction:
        """Run hybrid inference combining MobileNetV3 and Geometric verification."""
        t0 = time.perf_counter()

        # 1. Run MobileNetV3 Inference
        tensor = preprocess_for_mobilenet(image_input, bbox=bbox, pad_ratio=pad_ratio).to(self.device)
        logits = self.model(tensor)
        probs = torch.softmax(logits, dim=1)[0].cpu().numpy()

        nn_cls_id = int(np.argmax(probs))
        nn_cls_name = IDX_TO_CLASS[nn_cls_id]
        nn_conf = float(probs[nn_cls_id])

        # Sort probs to compute confidence margin
        sorted_probs = np.sort(probs)[::-1]
        margin = float(sorted_probs[0] - sorted_probs[1])

        nn_probs_dict = {
            IDX_TO_CLASS[i]: round(float(probs[i]), 4) for i in range(len(CLASSES))
        }

        # 2. Run Geometric Analysis
        geom_res = self.geom_analyzer.analyze(image_input, bbox=bbox, pad_ratio=pad_ratio)
        geo_quality = geom_res.evidence_quality
        geo_cand = geom_res.geometry_candidate
        geo_scores = geom_res.candidate_scores
        flags = geom_res.diagnostic_flags

        # 3. Decision Logic Fusion
        final_id = nn_cls_id
        final_name = nn_cls_name
        decision_type = "MOBILENET_DIRECT"
        needs_review = False
        is_override = False
        explanation = ""

        # Gate 1: Geometry has No Signal or Low Quality -> Rely strictly on MobileNet
        if geo_quality in ("NO_SIGNAL", "LOW"):
            decision_type = "MOBILENET_DEFAULT_LOW_GEO"
            explanation = f"Geometry evidence is {geo_quality}. Retaining MobileNet prediction ({nn_cls_name}, conf={nn_conf:.3f})."

        # Gate 2: MobileNet is highly confident (conf >= 0.85)
        elif nn_conf >= self.confidence_threshold_high:
            # Check for severe contradiction: NN says cylinder but contour has 0 circularity
            if nn_cls_name == "cylinder" and geom_res.circularity < 0.50:
                decision_type = "NEEDS_REVIEW"
                needs_review = True
                explanation = f"Contradiction: MobileNet predicted cylinder (conf={nn_conf:.3f}) but circularity is very low ({geom_res.circularity:.2f})."
            elif nn_cls_name == "rectangular_box" and flags.get("has_acute_angle_junction") and geom_res.min_corner_angle < 55.0:
                decision_type = "NEEDS_REVIEW"
                needs_review = True
                explanation = f"Contradiction: MobileNet predicted box (conf={nn_conf:.3f}) but geometry found acute angle ({geom_res.min_corner_angle:.1f}°)."
            else:
                decision_type = "MOBILENET_DIRECT"
                explanation = f"High MobileNet confidence ({nn_conf:.3f} >= {self.confidence_threshold_high}). No severe contradiction."

        # Gate 3: MobileNet is uncertain or moderately confident (conf < 0.85)
        else:
            # Sub-case 3A: Targeted Prism Rescue (MobileNet predicted Box, but it might be Prism)
            if nn_cls_name == "rectangular_box":
                has_acute = flags.get("has_acute_angle_junction", False)
                has_tri = flags.get("has_triangular_vertices", False)
                has_slanted = flags.get("has_slanted_lines", False)
                has_ridge = flags.get("has_central_ridge_lines", False)
                p_prism_nn = probs[2]

                if has_acute or has_tri:
                    # Very strong triangular evidence
                    final_id = 2
                    final_name = "triangular_prism"
                    decision_type = "GEOMETRY_OVERRIDE_PRISM"
                    is_override = True
                    explanation = (
                        f"Override Box -> Prism: Acute angle ({geom_res.min_corner_angle:.1f}°) or "
                        f"triangular polygon detected. NN Box conf was only {nn_conf:.3f} (Prism NN={p_prism_nn:.3f})."
                    )
                elif has_ridge and p_prism_nn >= 0.25 and margin < self.uncertainty_margin:
                    # Strong native resolution apex ridge evidence
                    final_id = 2
                    final_name = "triangular_prism"
                    decision_type = "GEOMETRY_OVERRIDE_PRISM"
                    is_override = True
                    explanation = (
                        f"Override Box -> Prism: Longitudinal apex ridge line(s) detected at native resolution "
                        f"with significant NN Prism probability (Prism NN={p_prism_nn:.3f}, margin={margin:.3f})."
                    )
                elif has_slanted and p_prism_nn >= 0.20 and margin < self.uncertainty_margin:
                    # Slanted lines with significant prism probability in NN
                    final_id = 2
                    final_name = "triangular_prism"
                    decision_type = "GEOMETRY_OVERRIDE_PRISM"
                    is_override = True
                    explanation = (
                        f"Override Box -> Prism: Slanted lines detected ({geom_res.non_orthogonal_length_ratio:.2f}) "
                        f"with close NN margin ({margin:.3f})."
                    )
                elif margin < 0.10:
                    # Borderline confusion with no decisive geometry:
                    # A flat triangular prism on its side projects as a rectangle, so 2D orthogonal boundary is ambiguous.
                    decision_type = "NEEDS_REVIEW"
                    needs_review = True
                    explanation = (
                        f"Borderline Box-Prism ambiguity: NN margin is only {margin:.3f} "
                        f"(P(Box)={nn_conf:.3f} vs P(Prism)={p_prism_nn:.3f}) and 2D geometry cannot rule out flat prism."
                    )
                elif flags.get("has_strictly_orthogonal_lines", False) and geom_res.extent >= 0.80:
                    # Geometric confirmation of rectangular box when NN margin is healthy
                    decision_type = "GEOMETRY_CONFIRM_BOX"
                    explanation = f"Geometry confirms Rectangular Box (strictly orthogonal lines, extent={geom_res.extent:.2f}, margin={margin:.3f})."
                else:
                    decision_type = "MOBILENET_DIRECT"
                    explanation = f"MobileNet predicted Box ({nn_conf:.3f}), geometry has no decisive override."

            # Sub-case 3B: MobileNet predicted Cylinder
            elif nn_cls_name == "cylinder":
                if flags.get("is_highly_circular", False) or geom_res.circularity >= 0.80:
                    decision_type = "GEOMETRY_CONFIRM_CYLINDER"
                    explanation = f"Geometry confirms Cylinder (circularity={geom_res.circularity:.2f} >= 0.80)."
                elif geom_res.circularity < 0.60 and (flags.get("has_acute_angle_junction") or flags.get("has_strictly_orthogonal_lines")):
                    decision_type = "NEEDS_REVIEW"
                    needs_review = True
                    explanation = f"Conflict: MobileNet predicted Cylinder (conf={nn_conf:.3f}) but circularity is low ({geom_res.circularity:.2f})."
                else:
                    decision_type = "MOBILENET_DIRECT"
                    explanation = f"MobileNet predicted Cylinder ({nn_conf:.3f}), geometry consistent."

            # Sub-case 3C: MobileNet predicted Triangular Prism
            elif nn_cls_name == "triangular_prism":
                # Check if geometry strongly suggests it's actually a Box (strictly orthogonal, high extent, 0 acute angles)
                if flags.get("has_strictly_orthogonal_lines", False) and geom_res.extent >= 0.88 and geom_res.acute_angles_count == 0 and nn_conf < 0.60:
                    final_id = 1
                    final_name = "rectangular_box"
                    decision_type = "GEOMETRY_OVERRIDE_BOX"
                    is_override = True
                    explanation = (
                        f"Override Prism -> Box: Strictly orthogonal rectilinear boundary with high extent ({geom_res.extent:.2f}), "
                        f"0 acute angles, and weak NN Prism conf ({nn_conf:.3f})."
                    )
                elif flags.get("has_acute_angle_junction") or flags.get("has_slanted_lines"):
                    decision_type = "GEOMETRY_CONFIRM_PRISM"
                    explanation = f"Geometry confirms Prism (acute angle or slanted lines present)."
                elif margin < 0.08:
                    decision_type = "NEEDS_REVIEW"
                    needs_review = True
                    explanation = f"Borderline Prism prediction (margin={margin:.3f}) with neutral geometry."
                else:
                    decision_type = "MOBILENET_DIRECT"
                    explanation = f"MobileNet predicted Prism ({nn_conf:.3f}), accepted."

        latency_ms = (time.perf_counter() - t0) * 1000.0

        return HybridPrediction(
            final_class_id=final_id,
            final_class_name=final_name,
            decision_type=decision_type,
            needs_review=needs_review,
            is_override=is_override,
            mobilenet_class_id=nn_cls_id,
            mobilenet_class_name=nn_cls_name,
            mobilenet_confidence=round(nn_conf, 4),
            mobilenet_probabilities=nn_probs_dict,
            geometry_quality=geo_quality,
            geometry_candidate=geo_cand,
            geometry_scores=geo_scores,
            diagnostic_flags=flags,
            explanation=explanation,
            latency_ms=round(latency_ms, 2),
            geometry_result=geom_res
        )
