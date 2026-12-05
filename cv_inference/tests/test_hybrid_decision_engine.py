"""Unit and integration tests for the Hybrid Inference Engine and Deterministic Decision Engine."""

from __future__ import annotations

from pathlib import Path
import sys
import unittest

from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from cv_inference.hybrid_engine import (
    BoundingBoxPrediction,
    ClassifierOutput,
    DecisionStatus,
    DetectorOutput,
    HybridCargoInferenceEngine,
    cluster_physical_objects,
    evaluate_decision_rules,
)


def _det(
    model_name: str,
    pred_cls: str | None,
    conf: float,
    num_objs: int = 1,
    has_competing: bool = False,
    competing_cls: str | None = None,
    competing_conf: float = 0.0,
) -> DetectorOutput:
    cls_map = {"cylinder": 0, "rectangular_box": 1, "triangular_prism": 2}
    return DetectorOutput(
        model_name=model_name,
        predicted_class=pred_cls,
        class_id=cls_map.get(pred_cls) if pred_cls else None,
        confidence=conf,
        bbox_xyxy=[800.0, 800.0, 2200.0, 2200.0] if pred_cls else None,
        num_valid_objects=num_objs if pred_cls else 0,
        has_competing_class_on_same_object=has_competing,
        competing_class=competing_cls,
        competing_confidence=competing_conf,
        top1_margin=round(conf - competing_conf, 4) if has_competing else conf,
    )


def _cls(
    model_name: str,
    pred_cls: str,
    conf: float,
) -> ClassifierOutput:
    cls_map = {"cylinder": 0, "rectangular_box": 1, "triangular_prism": 2}
    rem = round((1.0 - conf) / 2.0, 4)
    probs = {k: (conf if k == pred_cls else rem) for k in cls_map}
    return ClassifierOutput(
        model_name=model_name,
        predicted_class=pred_cls,
        class_id=cls_map[pred_cls],
        confidence=conf,
        top1_margin=round(conf - rem, 4),
        probabilities=probs,
        roi_source="yolo_v5b_bbox",
        roi_bbox_xyxy=[700, 700, 2300, 2300],
    )


class DeterministicDecisionEngineTests(unittest.TestCase):
    """Test all deterministic decision rules (R1-R3, D1-D6)."""

    def test_r1_low_quality_image_rejected(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=False,
            quality_reason="Severely blurred image",
            v5b=_det("yolo_v5b", "cylinder", 0.80),
            v4d=_det("yolo_v4d", "cylinder", 0.85),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "cylinder", 0.99),
        )
        self.assertEqual(out.decision_status, DecisionStatus.REJECTED)
        self.assertIsNone(out.predicted_class)
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "R1_LOW_QUALITY_IMAGE")

    def test_r2_multiple_objects_on_tray_rejected(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det("yolo_v5b", "cylinder", 0.80, num_objs=2),
            v4d=_det("yolo_v4d", "cylinder", 0.85, num_objs=1),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "cylinder", 0.99),
        )
        self.assertEqual(out.decision_status, DecisionStatus.REJECTED)
        self.assertIsNone(out.predicted_class)
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "R2_MULTIPLE_OBJECTS_ON_TRAY")

    def test_r3_empty_tray_rejected_even_when_v4d_has_weak_tray_box(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det("yolo_v5b", None, 0.0, num_objs=0),
            v4d=_det("yolo_v4d", "rectangular_box", 0.48, num_objs=1),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "triangular_prism", 0.52),
            opencv_status="NO_OBJECT_DETECTED",
        )
        self.assertEqual(out.decision_status, DecisionStatus.REJECTED)
        self.assertIsNone(out.predicted_class)
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "R3_EMPTY_TRAY_NO_OBJECT")

    def test_d1_unanimous_3_of_3_auto_accepted(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det("yolo_v5b", "cylinder", 0.66),
            v4d=_det("yolo_v4d", "cylinder", 0.82),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "cylinder", 0.99),
            mnv3_legacy=_cls("mobilenet_v3_v3_legacy", "cylinder", 0.98),
        )
        self.assertEqual(out.decision_status, DecisionStatus.AUTO_ACCEPTED)
        self.assertEqual(out.predicted_class, "cylinder")
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "D1_UNANIMOUS_3_OF_3")

    def test_d3_v5b_plus_mnv3_box_consensus_when_v4d_silent(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det("yolo_v5b", "rectangular_box", 0.82),
            v4d=_det("yolo_v4d", None, 0.0, num_objs=0),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "rectangular_box", 0.88),
            mnv3_legacy=_cls("mobilenet_v3_v3_legacy", "rectangular_box", 0.61),
        )
        self.assertEqual(out.decision_status, DecisionStatus.AUTO_ACCEPTED)
        self.assertEqual(out.predicted_class, "rectangular_box")
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "D3_V5B_MNV3_CONSENSUS_V4D_SILENT")

    def test_d4_geometric_prism_consensus_recovers_v5b_box_bias(self) -> None:
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det("yolo_v5b", "rectangular_box", 0.79),
            v4d=_det("yolo_v4d", "triangular_prism", 0.88),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "triangular_prism", 0.86),
            mnv3_legacy=_cls("mobilenet_v3_v3_legacy", "triangular_prism", 0.58),
        )
        self.assertEqual(out.decision_status, DecisionStatus.AUTO_ACCEPTED)
        self.assertEqual(out.predicted_class, "triangular_prism")
        self.assertFalse(out.needs_review)
        self.assertEqual(out.rule_id, "D4_V4D_MNV3_PRISM_CONSENSUS")

    def test_d5_competing_box_conflict_blocks_false_auto_accept(self) -> None:
        # Mirrors prism_OBJ003_005 where V5-B has a competing triangular_prism box
        out = evaluate_decision_rules(
            quality_ok=True,
            quality_reason="OK",
            v5b=_det(
                "yolo_v5b",
                "rectangular_box",
                0.662,
                has_competing=True,
                competing_cls="triangular_prism",
                competing_conf=0.404,
            ),
            v4d=_det("yolo_v4d", "rectangular_box", 0.717),
            mnv3_roi=_cls("mobilenet_v3_v5b_roi", "triangular_prism", 0.496),
            mnv3_legacy=_cls("mobilenet_v3_v3_legacy", "rectangular_box", 0.663),
        )
        self.assertEqual(out.decision_status, DecisionStatus.NEEDS_REVIEW)
        self.assertTrue(out.needs_review)
        self.assertEqual(out.predicted_class, "triangular_prism")

    def test_cluster_physical_objects_separates_two_distinct_items(self) -> None:
        boxes = [
            BoundingBoxPrediction(0, "cylinder", 0.82, [100, 300, 500, 700], 0.10),
            BoundingBoxPrediction(1, "rectangular_box", 0.78, [750, 300, 1150, 700], 0.10),
        ]
        clusters = cluster_physical_objects(boxes, 1280, 1280)
        self.assertEqual(len(clusters), 2)

    def test_cluster_physical_objects_merges_competing_boxes_on_same_item(self) -> None:
        boxes = [
            BoundingBoxPrediction(1, "rectangular_box", 0.66, [600, 800, 2800, 2050], 0.23),
            BoundingBoxPrediction(2, "triangular_prism", 0.40, [640, 780, 2850, 2060], 0.23),
        ]
        clusters = cluster_physical_objects(boxes, 3472, 3472)
        self.assertEqual(len(clusters), 1)
        self.assertEqual(len(clusters[0]), 2)


if __name__ == "__main__":
    unittest.main()
