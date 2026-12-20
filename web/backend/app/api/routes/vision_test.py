"""
FastAPI Router for Direct YOLO V4-D Inference Testing.
Author: CV Integration Engineering Team

Safety Guarantees:
- DRY_RUN = True enforced across all endpoints.
- Absolutely NO robot missions, tasks, or hardware commands can be triggered.
- All requests logged as test records.
"""

from typing import Any, Dict, List
from pathlib import Path
from fastapi import APIRouter, File, Form, HTTPException, UploadFile, status

def get_yolo_v4_service():
    from app.services.yolo_v4_service import get_yolo_v4_service as _get
    return _get()


def get_hybrid_vision_service():
    from app.services.hybrid_vision_service import get_hybrid_vision_service as _get
    return _get()

router = APIRouter(prefix="/vision", tags=["vision-testing"])

SAMPLE_IMAGES_DIR = Path(__file__).resolve().parents[4] / "cv_experiments" / "v4_inference_test" / "images"


@router.get("/models")
def get_vision_models() -> Dict[str, Any]:
    """Returns active model metadata, supported classes, and hardware runtime."""
    v4_service = get_yolo_v4_service()
    hybrid_service = get_hybrid_vision_service()
    info = v4_service.get_model_info()
    info["hybrid_engine"] = hybrid_service.get_model_info()
    info["active_engine"] = "hybrid_v5b_v4d_mnv3_roi"
    return info


@router.post("/test-inference")
async def test_vision_inference(
    file: UploadFile = File(...),
    conf_threshold: float = Form(0.50),
    iou_threshold: float = Form(0.45),
    source_tag: str = Form("UPLOAD_TEST"),
    mode: str = Form("hybrid"),
) -> Dict[str, Any]:
    """
    Direct model inference endpoint with DRY_RUN = True.
    Never creates missions, tasks, or dispatches robot controls.
    Defaults to `mode='hybrid'` (YOLO V5-B + YOLO V4-D + MobileNetV3 ROI + Decision Engine).
    """
    # Read upload bytes
    try:
        content = await file.read()
    except Exception as e:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Failed to read uploaded file: {str(e)}"
        )

    content_type = file.content_type or "image/jpeg"
    filename = file.filename or "unknown.jpg"

    if mode.lower() == "yolo_v4d":
        service = get_yolo_v4_service()
    else:
        service = get_hybrid_vision_service()

    result = service.predict_image_bytes(
        image_bytes=content,
        filename=filename,
        content_type=content_type,
        conf_threshold=conf_threshold,
        iou_threshold=iou_threshold,
        source_tag=source_tag
    )

    return result


@router.post("/hybrid-inference")
async def hybrid_vision_inference(
    file: UploadFile = File(...),
    conf_threshold: float = Form(0.50),
    iou_threshold: float = Form(0.45),
    source_tag: str = Form("HYBRID_UPLOAD_TEST"),
) -> Dict[str, Any]:
    """Dedicated Hybrid Inference & Decision Engine endpoint (`DRY_RUN = True`)."""
    try:
        content = await file.read()
    except Exception as e:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail=f"Failed to read uploaded file: {str(e)}",
        )

    service = get_hybrid_vision_service()
    return service.predict_image_bytes(
        image_bytes=content,
        filename=file.filename or "unknown.jpg",
        content_type=file.content_type or "image/jpeg",
        conf_threshold=conf_threshold,
        iou_threshold=iou_threshold,
        source_tag=source_tag,
    )


@router.get("/test-history")
def get_test_history() -> Dict[str, Any]:
    """Returns test execution history log."""
    service = get_yolo_v4_service()
    return {
        "history": list(reversed(service.history)),
        "total": len(service.history),
        "dry_run": True
    }


@router.post("/test-history/clear")
def clear_test_history() -> Dict[str, Any]:
    """Clears the test execution history log."""
    service = get_yolo_v4_service()
    service.clear_history()
    return {"status": "cleared", "total": 0}


@router.get("/sample-images")
def get_sample_test_images() -> List[Dict[str, Any]]:
    """Returns list of curated sample images available on disk for instant testing."""
    samples = []
    if SAMPLE_IMAGES_DIR.exists():
        for p in sorted(SAMPLE_IMAGES_DIR.glob("*.*")):
            if p.suffix.lower() in [".jpg", ".jpeg", ".png", ".webp"]:
                tag = "SYNTHETIC_TEST"
                if "phone" in p.name.lower():
                    tag = "REAL_PHONE_TEST"
                elif "webcam" in p.name.lower() or "tray" in p.name.lower():
                    tag = "REAL_WEBCAM_TEST"

                expected = "unknown"
                if "cyl" in p.name.lower():
                    expected = "cylinder"
                elif "box" in p.name.lower():
                    expected = "rectangular_box"
                elif "prism" in p.name.lower():
                    expected = "triangular_prism"
                elif "empty" in p.name.lower() or "neg" in p.name.lower():
                    expected = "empty_tray"

                samples.append({
                    "filename": p.name,
                    "relative_path": str(p.relative_to(SAMPLE_IMAGES_DIR)),
                    "filesize_bytes": p.stat().st_size,
                    "expected_class": expected,
                    "source_tag": tag
                })
    return samples
