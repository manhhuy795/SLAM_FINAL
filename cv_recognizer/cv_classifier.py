"""Hybrid MobileNetV3 + OOD prototype + geometric tie-breaking object classifier."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

import cv2
import numpy as np
from PIL import Image
import torch
import torch.nn as nn
from torchvision import models

if __package__:
    from .cv_common import (
        CLASSES,
        CLASS_DISPLAY_NAMES,
        IDX_TO_CLASS,
        load_image_rgb,
        preprocess_for_mobilenet,
    )
    from .cv_geometry import (
        GeometricAnalyzer,
        GeometryAnalysisResult,
        reference_color_masks,
    )
else:
    from cv_common import (
        CLASSES,
        CLASS_DISPLAY_NAMES,
        IDX_TO_CLASS,
        load_image_rgb,
        preprocess_for_mobilenet,
    )
    from cv_geometry import (
        GeometricAnalyzer,
        GeometryAnalysisResult,
        reference_color_masks,
    )


class HybridObjectClassifier:
    """Kết hợp mạng nơ-ron MobileNetV3, tâm đặc trưng OOD và động cơ hình học đa tầng."""

    def __init__(self, mnv3_path: Path, device: str = "cpu", proto_path: Optional[Path] = None):
        self.device = device
        self.mnv3_path = mnv3_path
        self.geometry = GeometricAnalyzer()
        self.model = self._load_mobilenet(mnv3_path)
        self.prototypes = self._load_ood_prototypes(proto_path, mnv3_path)

    @staticmethod
    def _load_ood_prototypes(explicit_path: Optional[Path], mnv3_path: Path) -> Optional[np.ndarray]:
        candidates = []
        if explicit_path is not None:
            candidates.append(Path(explicit_path))
        root = Path(__file__).resolve().parent
        candidates.extend([
            mnv3_path.parent / "ood_prototypes.npz",
            root / "cv_package" / "ood_prototypes.npz",
            root / "ood_prototypes.npz",
        ])
        for p in candidates:
            if p.is_file():
                try:
                    with np.load(str(p), allow_pickle=False) as data:
                        protos = data["prototypes"].astype(np.float32)
                    if protos.shape == (len(CLASSES), 1024):
                        return protos
                except Exception:
                    continue
        return None

    def _load_mobilenet(self, checkpoint_path: Path) -> nn.Module:
        if not checkpoint_path.is_file():
            raise FileNotFoundError(f"Không tìm thấy checkpoint MobileNetV3: {checkpoint_path}")
        model = models.mobilenet_v3_small(weights=None)
        in_features = model.classifier[3].in_features
        model.classifier[3] = nn.Linear(in_features, len(CLASSES))

        ckpt = torch.load(checkpoint_path, map_location=self.device, weights_only=True)
        state_dict = ckpt.get("model_state_dict", ckpt) if isinstance(ckpt, dict) else ckpt
        model.load_state_dict(state_dict, strict=True)
        model.to(self.device)
        model.eval()
        return model

    def _check_unknown_crop(
        self,
        geo: GeometryAnalysisResult,
        probs: np.ndarray,
        proto_sim: Optional[float],
        yolo_conf: float,
        unmatched_by_yolo: bool,
        touches_border: bool,
        crop_bgr: Optional[np.ndarray] = None,
    ) -> Optional[Tuple[str, float, str]]:
        """Kiểm tra vật thể lạ ngoài phân phối (OOD) qua các cổng hình học & đặc trưng sâu."""
        flags = geo.diagnostic_flags
        nn_cls_id = int(np.argmax(probs))
        nn_conf = float(probs[nn_cls_id])
        eps = 1e-8
        norm_entropy = float(-np.sum(probs * np.log(probs + eps)) / np.log(len(CLASSES)))

        # Đo đặc trưng bề mặt lõi (độ bão hòa trung vị, độ tương phản lõi, độ nhám vi kết cấu)
        sat_med = 100.0
        value_med = 255.0
        core_std = 0.0
        lap_std = 0.0
        if crop_bgr is not None and crop_bgr.size > 0:
            ch_c, cw_c = crop_bgr.shape[:2]
            if ch_c >= 16 and cw_c >= 16:
                y0_c, y1_c = ch_c // 4, max(ch_c // 4 + 1, 3 * ch_c // 4)
                x0_c, x1_c = cw_c // 4, max(cw_c // 4 + 1, 3 * cw_c // 4)
                core_bgr = crop_bgr[y0_c:y1_c, x0_c:x1_c]
                core_hsv = cv2.cvtColor(core_bgr, cv2.COLOR_BGR2HSV)
                sat_med = float(np.median(core_hsv[:, :, 1]))
                value_med = float(np.median(core_hsv[:, :, 2]))
                cg_full = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
                core_std = float(cg_full[y0_c:y1_c, x0_c:x1_c].std())
                c256 = cv2.resize(cg_full, (256, 256))
                lap_std = float(cv2.Laplacian(c256[48:208, 48:208], cv2.CV_32F).std())

        # Chỉ cho phép khôi phục vật thể YOLO bỏ sót khi là Lăng trụ tam giác đặc có độ bão hòa rõ (tránh khôi phục nhầm túi/hộp xám thành Hình trụ)
        can_rescue_unmatched = bool(unmatched_by_yolo and nn_cls_id == 2 and sat_med >= 45.0)
        supported_cargo = False
        if (unmatched_by_yolo or yolo_conf < 0.10) and crop_bgr is not None and proto_sim is not None:
            fills = {cls: float(np.mean(m)) for cls, m in reference_color_masks(crop_bgr).items()}
            color_class = max(fills, key=fills.get)
            color_fill = fills[color_class]
            shape_support = (
                (color_class == "rectangular_box"
                 and ((geo.right_angles_count >= 3 and geo.extent >= 0.75)
                      or (geo.right_angles_count >= 2 and geo.extent >= 0.90)))
                or (color_class == "triangular_prism"
                    and color_fill >= 0.45
                    and geo.right_angles_count >= 2
                    and geo.extent >= 0.78
                    and geo.solidity >= 0.92
                    and geo.interior_clutter_ratio < 0.04)
            )
            supported_cargo = (color_fill >= 0.35 and proto_sim >= 0.40
                               and geo.solidity >= 0.90 and geo.extent >= 0.55
                               and (shape_support or (color_class == IDX_TO_CLASS[nn_cls_id] and nn_conf >= 0.85)))
        strong_known_consensus = bool(
            nn_conf >= 0.95
            and (proto_sim is not None and proto_sim >= 0.65)
            and geo.interior_clutter_ratio < 0.08
            and (yolo_conf >= 0.55 or can_rescue_unmatched)
        )

        # U1. Vật thể có lỗ rỗng xuyên tâm (cuộn băng keo, vòng tròn, kéo...)
        if flags.get("has_internal_hole", False) and geo.contour_area >= 1200.0 and not touches_border:
            if not (strong_known_consensus and nn_conf >= 0.96 and (proto_sim or 0.0) >= 0.70):
                return (
                    "UNKNOWN_HOLLOW_RING",
                    float(min(0.99, 0.78 + geo.hole_area_ratio)),
                    f"Phát hiện vật thể lạ có lỗ rỗng bên trong (tỉ lệ lỗ={geo.hole_area_ratio*100:.1f}%), không thuộc 3 khối đặc chuẩn.",
                )

        # U2. Vật thể thon mảnh quá giới hạn 3 khối hàng (bút, tua vít, thanh dài...)
        if flags.get("is_extreme_elongated", False) and geo.contour_area >= 600.0 and not touches_border:
            is_shadow_strip_on_block = False
            if crop_bgr is not None and crop_bgr.size > 0:
                ch_c, cw_c = crop_bgr.shape[:2]
                box_asp = float(min(cw_c, ch_c) / max(1, max(cw_c, ch_c)))
                if box_asp >= 0.28:
                    hsv_u = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2HSV)
                    sat_fill = float(np.mean((hsv_u[:, :, 1] > 45) & (hsv_u[:, :, 2] > 40)))
                    if sat_fill >= 0.35:
                        is_shadow_strip_on_block = True
            if not is_shadow_strip_on_block:
                return (
                    "UNKNOWN_EXTREME_ELONGATED",
                    0.92,
                    f"Phát hiện vật thể lạ có tỉ lệ mảnh bất thường (rot_aspect={geo.rot_aspect_ratio:.2f} < 0.17).",
                )

        # U3. Vật thể lồi lõm / đa chấu phức tạp (ngôi sao, chữ L, dụng cụ bất quy tắc...)
        if geo.contour_area >= 900.0 and not touches_border:
            if not strong_known_consensus and ((0.0 < geo.extent < 0.38) or (0.0 < geo.solidity < 0.50)):
                return (
                    "UNKNOWN_IRREGULAR_SHAPE",
                    0.90,
                    f"Phát hiện vật thể lạ có biên dạng lồi lõm/bất quy tắc (Solidity={geo.solidity:.2f}, Extent={geo.extent:.2f}).",
                )
            if not strong_known_consensus and 0.0 < geo.solidity < 0.56 and 0.0 < geo.extent < 0.46 and yolo_conf < 0.45:
                return (
                    "UNKNOWN_CONCAVE_OBJECT",
                    0.86,
                    f"Phát hiện vật thể lạ gấp khúc/lõm (Solidity={geo.solidity:.2f}, Extent={geo.extent:.2f}, YOLO={yolo_conf*100:.0f}%).",
                )

        # U3B. Khối đa giác lạ (ngũ giác / lục giác / bát giác không thuộc Trụ, Hộp hay Lăng trụ tam giác)
        if (flags.get("is_foreign_polygon", False) and geo.contour_area >= 1200.0 and not touches_border
                and (unmatched_by_yolo or not strong_known_consensus)):
            return (
                "UNKNOWN_FOREIGN_POLYGON",
                0.91,
                f"Phát hiện vật thể lạ dạng đa giác nhiều cạnh ({len(geo.angles)} đỉnh, góc tù ~110°-140°, không phải Trụ/Hộp/Tam giác).",
            )

        # U4. Vật thể nổi bật trên khay bị YOLO11n bỏ sót hoàn toàn (trừ khi MobileNet+Cosine khẳng định chắc chắn là khối chuẩn đặc)
        if (unmatched_by_yolo or yolo_conf < 0.10) and not strong_known_consensus and not supported_cargo:
            sim_str = f", tương đồng đặc trưng={proto_sim:.2f}" if proto_sim is not None else ""
            return (
                "UNKNOWN_UNMATCHED_OBJECT",
                0.90,
                f"Phát hiện vật thể lạ trên khay không khớp mô hình YOLO11n (YOLO bỏ sót{sim_str}).",
            )

        # U4B. Vật thể không màu (vải xám/bạc kim loại/đen: độ bão hòa lõi < 32) kết hợp vi kết cấu hoặc YOLO/OOD yếu
        dark_ood = (sat_med < 90.0 and value_med < 90.0 and nn_conf < 0.85
                    and proto_sim is not None and proto_sim < 0.62)
        if (sat_med < 32.0 or dark_ood) and (lap_std >= 6.5 or yolo_conf < 0.60 or (proto_sim is not None and proto_sim < 0.62)):
            return (
                "UNKNOWN_ACHROMATIC_FOREIGN",
                0.91,
                f"Phát hiện vật thể lạ bề mặt không màu/vải dệt/kim loại ngoài phân phối 3 khối chuẩn (Sat={sat_med:.0f}, Texture={lap_std:.1f}, YOLO={yolo_conf*100:.0f}%).",
            )

        # U4C. Vật thể đa chi tiết có độ tương phản lõi mạnh (chuột máy tính có miếng đệm đen, dụng cụ nhiều màu)
        # Contrast from a smooth face or shadow is not evidence of multiple object parts.
        # shortcut: 0.5% core-edge cutoff is development-set calibration; validate on a separate capture session.
        if core_std >= 37.0 and geo.interior_clutter_ratio >= 0.005 and nn_conf < 0.78 and (proto_sim is None or proto_sim < 0.60):
            return (
                "UNKNOWN_MULTIPART_OBJECT",
                0.88,
                f"Phát hiện vật thể lạ có nhiều chi tiết tương phản mạnh trên bề mặt (CoreStd={core_std:.1f}, MobileNet={nn_conf*100:.0f}%).",
            )

        if proto_sim is not None:
            if proto_sim < 0.30:
                return (
                    "UNKNOWN_OOD_FEATURE",
                    float(min(0.95, 1.0 - proto_sim)),
                    f"Đặc trưng thị giác nằm ngoài không gian 3 lớp huấn luyện (Cosine={proto_sim:.2f} < 0.30).",
                )
            if (geo.interior_clutter_ratio >= 0.10 and
                    (proto_sim < 0.40 and yolo_conf < 0.82 or proto_sim < 0.60 and yolo_conf < 0.30)):
                return (
                    "UNKNOWN_TEXTURED_OBJECT",
                    0.87,
                    f"Vật thể lạ có chi tiết/vạch in bề mặt ngoài dữ liệu chuẩn (Cosine={proto_sim:.2f}, Clutter={geo.interior_clutter_ratio:.2f}).",
                )
            if not touches_border and proto_sim < 0.45 and yolo_conf < 0.30 and nn_conf < 0.55 and norm_entropy > 0.82:
                return (
                    "UNKNOWN_AMBIGUOUS_OOD",
                    0.82,
                    f"Vật thể lạ có độ phân vân cao và xa tâm đặc trưng 3 lớp (Cosine={proto_sim:.2f}, YOLO={yolo_conf*100:.0f}%).",
                )

        return None

    def classify_crop(
        self,
        crop_bgr: np.ndarray,
        touches_border: bool = False,
        yolo_conf: float = 1.0,
        unmatched_by_yolo: bool = False,
        foreground_mask: Optional[np.ndarray] = None,
        detect_foreign_objects: bool = True,
        raw_crop: Optional[np.ndarray] = None,
    ) -> Dict[str, Any]:
        """Phân loại ROI crop qua hệ thống Hybrid kèm cổng phát hiện vật thể lạ (OOD)."""
        pil_img = load_image_rgb(crop_bgr, is_bgr=True)
        w_img, h_img = pil_img.size

        # 1. Dự đoán qua MobileNetV3 + trích xuất vector đặc trưng 1024-d trong 1 lượt chạy
        tensor = preprocess_for_mobilenet(pil_img, device=self.device)
        with torch.no_grad():
            x_feat = self.model.features(tensor)
            x_feat = self.model.avgpool(x_feat)
            x_feat = torch.flatten(x_feat, 1)
            penult = self.model.classifier[1](self.model.classifier[0](x_feat))
            logits = self.model.classifier[3](penult)
            probs = torch.softmax(logits, dim=1)[0].cpu().numpy()
            feat_vec = penult[0].cpu().numpy()

        proto_sim: Optional[float] = None
        if self.prototypes is not None:
            fnorm = float(np.linalg.norm(feat_vec))
            if fnorm > 1e-8:
                proto_sim = float(self.prototypes[int(np.argmax(probs))] @ (feat_vec / fnorm))

        p_cyl = float(probs[0])
        p_box = float(probs[1])
        p_prism = float(probs[2])
        sorted_probs = np.sort(probs)[::-1]
        margin = float(sorted_probs[0] - sorted_probs[1])
        box_prism_margin = abs(p_box - p_prism)

        nn_cls_id = int(np.argmax(probs))
        nn_cls_name = IDX_TO_CLASS[nn_cls_id]
        nn_conf = float(probs[nn_cls_id])

        # 2. Phân tích hình học thuần OpenCV trên ảnh RGB
        geo = self.geometry.analyze(pil_img, bbox=(0, 0, w_img, h_img), pad_ratio=0.14, is_bgr=False, foreground_mask=foreground_mask)
        flags = geo.diagnostic_flags
        has_ridge = flags.get("has_central_ridge_lines", False)
        has_acute = flags.get("has_acute_angle_junction", False)
        has_tri_pts = flags.get("has_triangular_vertices", False)
        has_slanted = flags.get("has_slanted_lines", False)
        extent = geo.extent
        circ = geo.circularity
        min_ang = geo.min_corner_angle
        right_angles = geo.right_angles_count
        geo_quality = geo.evidence_quality

        # 2B. Cổng kiểm tra Vật thể lạ ngoài dữ liệu (OOD / Unknown Gate)
        ood_hit = self._check_unknown_crop(
            geo=geo,
            probs=probs,
            proto_sim=proto_sim,
            yolo_conf=yolo_conf,
            unmatched_by_yolo=unmatched_by_yolo,
            touches_border=touches_border,
            crop_bgr=crop_bgr,
        ) if detect_foreign_objects else None
        # A rectangular silhouette alone cannot establish a product identity.
        box_geometry = circ < 0.50 and not flags.get("has_cylinder_arc", False) and right_angles >= 3 and not has_acute
        if detect_foreign_objects and ood_hit is None and box_geometry and nn_cls_name != "rectangular_box" and proto_sim is not None:
            similarities = self.prototypes @ (feat_vec / fnorm)
            if p_box < 1 / len(CLASSES) and similarities[1] < max(similarities):
                ood_hit = ("UNKNOWN_CLASS_DISAGREEMENT", float(1 - p_box),
                           "Rectangular outline without matching learned box features.")
        if detect_foreign_objects and ood_hit is None and nn_cls_name == "cylinder":
            # The least chromatic verified training cylinder measures 22.8 in OpenCV Lab.
            surface = crop_bgr if raw_crop is None else raw_crop
            h, w = surface.shape[:2]
            core = surface[h//4:3*h//4, w//4:3*w//4]
            if core.size:
                lab = cv2.cvtColor(cv2.resize(core, (48, 48)), cv2.COLOR_BGR2LAB)
                chroma = np.linalg.norm(np.median(lab[:, :, 1:], axis=(0, 1)) - 128)
                if chroma < 18:
                    ood_hit = ("UNKNOWN_CARGO_APPEARANCE", 0.85, "Appearance outside the calibrated cylinder samples.")
        if ood_hit is not None:
            unk_dtype, unk_conf, unk_exp = ood_hit
            return {
                "class_name": "unknown",
                "confidence": float(unk_conf),
                "decision_type": unk_dtype,
                "explanation": unk_exp,
                "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                "proto_similarity": round(proto_sim, 3) if proto_sim is not None else None,
                "yolo_confidence": round(float(yolo_conf), 3),
                "geometry": {
                    "circularity": circ,
                    "extent": extent,
                    "solidity": geo.solidity,
                    "rot_aspect_ratio": geo.rot_aspect_ratio,
                    "hole_area_ratio": geo.hole_area_ratio,
                    "interior_clutter_ratio": geo.interior_clutter_ratio,
                    "min_angle": min_ang,
                    "right_angles": right_angles,
                    "has_ridge": has_ridge,
                    "flags": flags,
                },
            }

        # 3. Phối hợp quyết định (Decision Fusion với các cổng an toàn)
        has_real_ridge = has_ridge and (p_prism >= 0.45 or (has_acute and min_ang < 60.0))
        has_tri_signal = (
            has_acute
            or has_tri_pts
            or has_real_ridge
            or (has_slanted and extent <= 0.76 and geo.solidity <= 0.85 and min_ang < 75.0)
        )
        has_cylinder_arc = flags.get("has_cylinder_arc", False)
        has_ortho_lines = flags.get("has_strictly_orthogonal_lines", False)
        angles = geo.angles
        is_quad_box = (len(angles) == 4 and not has_acute and not has_ridge and extent >= 0.72 and (not angles or max(angles) <= 112.0))
        is_pure_ortho_box = (
            extent >= 0.70
            and not has_real_ridge
            and not has_tri_pts
            and not has_acute
            and min_ang >= 70.0
            and p_cyl < 0.25
            and (not has_cylinder_arc or p_cyl < 0.08)
            and (
                (has_ortho_lines and geo.slanted_lines_count == 0)
                or (right_angles >= 4)
                or (extent >= 0.72 and right_angles >= 3 and (not angles or max(angles) <= 118.0))
                or is_quad_box
            )
        )

        # CỔNG ƯU TIÊN 0A: BẢO VỆ HÌNH TRỤ CHẠM MÉP HOẶC MOBILENET CỰC KỲ TỰ TIN (>= 0.85)
        if (touches_border or p_cyl >= 0.95) and p_cyl >= 0.85:
            return {
                "class_name": "cylinder",
                "confidence": float(max(p_cyl, 0.85)),
                "decision_type": "MOBILENET_CONFIRMED_CYLINDER",
                "explanation": f"MobileNet tự tin Hình trụ ({p_cyl*100:.1f}%), bảo lưu khi chạm mép ảnh.",
                "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                "geometry": {"circularity": circ, "extent": extent, "min_angle": min_ang, "right_angles": right_angles, "has_ridge": has_ridge, "flags": flags},
            }

        # CỔNG ƯU TIÊN 0: BẢO VỆ HỘP TRỰC GIAO THUẦN TÚY (EXTENT CAO, 4 GÓC VUÔNG)
        if extent >= 0.92 and right_angles >= 4 and not has_acute and p_box >= 0.25 and p_cyl < 0.15:
            return {
                "class_name": "rectangular_box",
                "confidence": float(max(p_box, 0.85)),
                "decision_type": "PURE_GEO_ORTHO_BOX",
                "explanation": f"Hình học bảo vệ Hộp: Extent rất cao ({extent:.2f}) và trực giao ({right_angles} góc vuông).",
                "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                "geometry": {"circularity": circ, "extent": extent, "min_angle": min_ang, "right_angles": right_angles, "has_ridge": has_ridge, "flags": flags},
            }

        # NGUYÊN TẮC 1: BẢO VỆ TUYỆT ĐỐI HÌNH TRỤ (CYLINDER)
        # 1A. Standing cylinder: MobileNet P(Cyl) >= 0.35 hoặc circularity >= 0.70 và không có sống lưng, PHẢI có circularity >= 0.70 hoặc cung cong
        # 1B. Lying cylinder: vòng cung bán nguyệt (has_cylinder_arc) và P(Cyl) >= 0.28
        is_not_cyl_box = box_geometry
        is_lying_cyl = (has_cylinder_arc and (p_cyl >= 0.25 or (circ >= 0.60 and nn_conf < 0.85)) and not (has_acute and min_ang < 60.0) and not has_real_ridge)
        is_standing_cyl = (
            (nn_cls_name == "cylinder" or p_cyl >= 0.35)
            and not is_not_cyl_box
            and not has_real_ridge
            and not (has_acute and min_ang < 60.0)
            and (circ >= 0.70 or has_cylinder_arc)
            and not (right_angles >= 3 and circ < 0.78 and not has_cylinder_arc and p_cyl < 0.90)
        )

        if is_standing_cyl or is_lying_cyl:
            return {
                "class_name": "cylinder",
                "confidence": float(max(nn_conf, p_cyl, 0.85 if is_lying_cyl else 0.50)),
                "decision_type": "MOBILENET_CONFIRMED_CYLINDER" if p_cyl >= 0.35 else "GEO_LYING_CYLINDER",
                "explanation": f"Xác nhận Hình trụ ({max(nn_conf, p_cyl)*100:.1f}%)" + (" (dạng nằm với vòng cung bán nguyệt)." if has_cylinder_arc else "."),
                "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                "geometry": {"circularity": circ, "extent": extent, "min_angle": min_ang, "right_angles": right_angles, "has_ridge": has_ridge, "flags": flags},
            }

        # LOẠI TRỪ HÌNH TRỤ NẾU THIẾU TÍNH CHẤT TRÒN (hoặc biên dạng đa giác có góc vuông rõ ràng)
        if (nn_cls_name == "cylinder" or p_cyl >= 0.35) and not has_cylinder_arc and (circ < 0.70 or (right_angles >= 3 and circ < 0.78)):
            if not touches_border and p_cyl < 0.95:
                if extent >= 0.92 and right_angles >= 4 and not has_acute:
                    cls_target = "rectangular_box"
                    conf = float(max(p_box, 0.85))
                else:
                    cls_target = "triangular_prism"
                    conf = float(max(p_prism, 0.85))
                return {
                    "class_name": cls_target,
                    "confidence": conf,
                    "decision_type": "GEO_DISQUALIFY_CYLINDER",
                    "explanation": f"Không thấy cung tròn. Độ tròn={circ:.2f}, số góc vuông={right_angles}. Chuyển về {CLASS_DISPLAY_NAMES.get(cls_target, cls_target)}.",
                    "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                    "geometry": {"circularity": circ, "extent": extent, "min_angle": min_ang, "right_angles": right_angles, "has_ridge": has_ridge, "flags": flags},
                }

        if is_not_cyl_box:
            return {
                "class_name": "rectangular_box",
                "confidence": float(max(p_box, 0.85)),
                "decision_type": "GEOMETRY_OVERRIDE_BOX",
                "explanation": f"Hình học bảo vệ Hộp: circularity={circ:.2f} < 0.50, khung trực giao ({right_angles} góc vuông).",
                "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
                "geometry": {"circularity": circ, "extent": extent, "min_angle": min_ang, "right_angles": right_angles, "has_ridge": has_ridge, "flags": flags},
            }

        # NGUYÊN TẮC 2: PHÂN LOẠI LAI HỘP & LĂNG TRỤ
        final_cls = nn_cls_name
        final_conf = nn_conf
        decision_type = "MOBILENET_DIRECT"
        decision_status = "CLASSIFIED"
        explanation = f"MobileNet: {nn_cls_name} ({nn_conf*100:.1f}%)"

        if geo_quality in ("NO_SIGNAL", "LOW"):
            decision_type = "MOBILENET_DEFAULT_LOW_GEO"
            explanation = f"Hình học tín hiệu thấp. Giữ nguyên MobileNet ({nn_cls_name})."

        elif nn_conf >= 0.85:
            if nn_cls_name == "triangular_prism":
                if is_pure_ortho_box and p_box >= 0.25 and (extent >= 0.90 and not has_tri_signal and not flags.get("has_triangular_vertices")):
                    final_cls = "rectangular_box"
                    final_conf = max(p_box, 0.85)
                    decision_type = "GEOMETRY_OVERRIDE_BOX"
                    explanation = f"Ghi đè Lăng trụ -> Hộp: Khung hình trực giao thuần túy ({right_angles} góc vuông), extent={extent:.2f}."
                elif has_tri_signal:
                    decision_type = "GEOMETRY_CONFIRM_PRISM"
                    explanation = "Hình học xác nhận Lăng trụ (tín hiệu tam giác/sống lưng rõ ràng)."
                else:
                    decision_type = "MOBILENET_DIRECT"
                    explanation = f"MobileNet tự tin ({nn_conf*100:.1f}%)."

            elif nn_cls_name == "rectangular_box":
                if (has_acute or has_tri_pts) and min_ang <= 55.0 and p_prism >= 0.40 and not is_pure_ortho_box:
                    final_cls = "triangular_prism"
                    final_conf = max(p_prism, 0.85)
                    decision_type = "GEOMETRY_OVERRIDE_PRISM"
                    explanation = f"Ghi đè Hộp -> Lăng trụ: Xuất hiện góc nhọn ({min_ang:.1f}°)."
                else:
                    decision_type = "MOBILENET_DIRECT"
                    explanation = f"MobileNet tự tin ({nn_conf*100:.1f}%)."

        else:
            # nn_conf < 0.85
            if nn_cls_name == "rectangular_box":
                if (has_acute or has_tri_pts) and min_ang <= 55.0 and p_prism >= 0.35 and not is_pure_ortho_box:
                    final_cls = "triangular_prism"
                    final_conf = max(p_prism, 0.85)
                    decision_type = "GEOMETRY_OVERRIDE_PRISM"
                    explanation = f"Ghi đè Hộp -> Lăng trụ: Góc nhọn ({min_ang:.1f}°)."
                elif flags.get("has_strictly_orthogonal_lines", False) and extent >= 0.80:
                    decision_type = "GEOMETRY_CONFIRM_BOX"
                    explanation = f"Hình học xác nhận Hộp: trực giao, extent={extent:.2f}."
                elif margin < 0.10:
                    decision_status = "NEEDS_REVIEW"

            elif nn_cls_name == "triangular_prism":
                if (is_pure_ortho_box or (not has_acute and not has_tri_pts and min_ang >= 78.0 and extent >= 0.74 and right_angles >= 2)) and p_box >= 0.40 and p_box > p_prism:
                    final_cls = "rectangular_box"
                    final_conf = max(p_box, 0.85)
                    decision_type = "GEOMETRY_OVERRIDE_BOX"
                    explanation = f"Ghi đè Lăng trụ -> Hộp: Không có góc nhọn (min_angle={min_ang:.1f}°), extent={extent:.2f}, khung trực giao ({right_angles} góc vuông)."
                elif has_tri_signal:
                    decision_type = "GEOMETRY_CONFIRM_PRISM"
                    explanation = "Hình học xác nhận Lăng trụ (góc nhọn/sống lưng rõ ràng)."
                elif margin < 0.08:
                    decision_status = "NEEDS_REVIEW"

        # Bảo vệ Lăng trụ tam giác khi MobileNet tự tin nhưng hình chiếu mặt bên là chữ nhật
        if p_prism >= 0.55 and p_prism > 1.5 * p_box and not (flags.get("has_cylinder_arc") and p_cyl >= 0.35) and extent < 0.92:
            final_cls = "triangular_prism"
            final_conf = float(max(p_prism, 0.85))
            decision_type = "MOBILENET_CONFIRMED_PRISM"
            explanation = f"MobileNet tự tin Lăng trụ ({p_prism*100:.1f}%), bảo lưu trước hình chiếu chữ nhật bên hông."

        # Cổng cấp 4: CÁC CỔNG BẢO VỆ CHỐNG NHIỄU TIẾP XÚC (DECISIVE GEOMETRIC DISAMBIGUATION)
        if p_box >= 0.60 and p_box > p_prism * 1.5 and not has_ridge and final_cls != "cylinder":
            final_cls = "rectangular_box"
            final_conf = p_box
            decision_type = "MOBILENET_CONFIRMED_BOX"
            explanation = f"MobileNet xác nhận Hộp (P(Box)={p_box*100:.1f}% >> P(Prism)={p_prism*100:.1f}%), bề mặt phẳng."

        elif (
            decision_status == "NEEDS_REVIEW"
            or (final_cls in ("rectangular_box", "triangular_prism") and box_prism_margin < 0.15)
        ):
            if extent >= 0.80 or ((extent >= 0.74 or right_angles >= 3) and not has_acute and min_ang >= 70.0):
                final_cls = "rectangular_box"
                final_conf = max(p_box, 0.85)
                decision_type = "PURE_GEO_ORTHO_BOX"
                explanation = f"Hình học thuần: Extent rất cao ({extent:.2f}) xác nhận Hộp chữ nhật."
            elif has_ridge and (extent <= 0.78 or has_acute or min_ang <= 70.0):
                final_cls = "triangular_prism"
                final_conf = max(p_prism, 0.85)
                decision_type = "PURE_GEO_RIDGE_PRISM"
                explanation = "Hình học thuần: Phát hiện sống lưng apex ridge trung tâm xác nhận Lăng trụ nằm."
            elif extent <= 0.72 and (40.0 <= min_ang <= 75.0 or has_tri_pts):
                final_cls = "triangular_prism"
                final_conf = max(p_prism, 0.85)
                decision_type = "PURE_GEO_STANDING_PRISM"
                explanation = f"Hình học thuần: Extent thấp ({extent:.2f}) và góc nhọn ({min_ang:.1f}°) xác nhận Lăng trụ đứng."
            elif (extent >= 0.74 or right_angles >= 3) and not has_ridge:
                final_cls = "rectangular_box"
                final_conf = max(p_box, 0.85)
                decision_type = "PURE_GEO_ORTHO_BOX"
                explanation = f"Hình học thuần: Extent cao ({extent:.2f}) và bề mặt trực giao xác nhận Hộp chữ nhật."

        return {
            "class_name": final_cls,
            "decision_status": decision_status,
            "confidence": float(final_conf),
            "decision_type": decision_type,
            "explanation": explanation,
            "probabilities": {"cylinder": p_cyl, "rectangular_box": p_box, "triangular_prism": p_prism},
            "proto_similarity": round(proto_sim, 3) if proto_sim is not None else None,
            "yolo_confidence": round(float(yolo_conf), 3),
            "geometry": {
                "circularity": circ,
                "extent": extent,
                "solidity": geo.solidity,
                "rot_aspect_ratio": geo.rot_aspect_ratio,
                "hole_area_ratio": geo.hole_area_ratio,
                "interior_clutter_ratio": geo.interior_clutter_ratio,
                "min_angle": min_ang,
                "right_angles": right_angles,
                "has_ridge": has_ridge,
                "flags": flags,
            },
        }
