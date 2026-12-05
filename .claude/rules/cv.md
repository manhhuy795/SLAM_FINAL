---
paths:
  - "cv_recognizer/**"
  - "web/backend/app/services/cv_recognition.py"
  - "web/backend/app/api/routes/cv.py"
  - "web/backend/tests/test_cv_recognition.py"
---

# Computer Vision Ver3 Rules

- Self-contained weights live in `cv_recognizer/`: `yolo11n_v5b_best.pt`, `best.pth` (MobileNetV3-Small), `FastSAM-s.pt` (Open-Set), `ood_prototypes.npz`, `class_names.json`.
- Base cargo classes: `cylinder`, `rectangular_box`, `triangular_prism`. Anything outside `BASE_CLASSES` (OOD/foreign object) must set `needs_review=True`.
- Never reintroduce external paths outside `F:\SLAM_KLTN_FINAL`; resolve everything relative to `REPO_ROOT / "cv_recognizer"`.
- `cv_package/` is legacy/reference only — all active CV Ver3 code lives in `cv_recognizer/` (do not edit `cv_package/` unless explicitly asked).
- Never retrain or overwrite weight files unless explicitly approved.
- Modular layout inside `cv_recognizer/` (keep `slam_cv_recognizer.py` re-exporting all public symbols):
  - `cv_common.py`: constants, EXIF/letterbox preprocessing, Vietnamese log formatter
  - `cv_geometry.py`: `GeometricAnalyzer`, `reference_color_masks`, `LineSegment`, `GeometryAnalysisResult`
  - `cv_classifier.py`: `HybridObjectClassifier` (MobileNetV3 + OOD prototypes + geometry guard)
  - `cv_scene_helpers.py`: `_SceneHelperMixin` (tray kit, nested box resolution, illumination)
  - `cv_open_set.py`: `_OpenSetSegmentationMixin` (FastSAM-s open-set & foreign-object detection)
  - `slam_cv_recognizer.py`: `SLAMCVRecognizer` (`__init__`, `recognize_scene`) + public facade
- Verify with: `py -3.11 -m pytest tests/test_cv_recognition.py -q --tb=short`.
