"""REST endpoints for 2-way warehouse operations (PUTAWAY & PICKING)
and SSRF-safe LINE-01 Android IP Webcam CV integration.
"""
from __future__ import annotations

import base64
from typing import Any, Literal

from fastapi import (
    APIRouter,
    BackgroundTasks,
    Depends,
    File,
    HTTPException,
    Response,
    UploadFile,
)
from pydantic import BaseModel, Field
from sqlalchemy.orm import Session
from starlette.concurrency import run_in_threadpool

from app.api.routes.cv import _fetch_camera_snapshot
from app.api.routes.fleet import _push_agv_ws_command
from app.db.deps import get_db
from app.services.agv_camera import (
    fetch_agv_camera_snapshot,
    get_agv_camera_config,
    set_agv_camera_config,
)
from app.services.cv_recognition import BASE_CLASSES, predict_image
from app.services.fleet_coordinator import fleet_coordinator
from app.services.inventory import build_inventory_snapshot
from app.services.realtime import queue_broadcast, queue_event
from app.services.warehouse_ops import WarehouseOpsError, warehouse_ops

router = APIRouter(prefix="/ops", tags=["Warehouse Operations"])
agv_camera_router = APIRouter(prefix="/cv/agv-camera", tags=["AGV Camera CV"])


class PickingStartRequest(BaseModel):
    stations: list[str] = Field(min_length=1, max_length=3)
    robot: Literal["auto", "AMR-01", "LINE-01"] = "auto"


class PutawayStartRequest(BaseModel):
    predicted_classes: list[str] = Field(min_length=1, max_length=3)
    robot: Literal["auto", "AMR-01", "LINE-01"] = "auto"


class TripActionRequest(BaseModel):
    reason: str | None = Field(default=None, max_length=240)


class AgvCameraConfigRequest(BaseModel):
    base_url: str = Field(default="", max_length=256)


class AgvCameraCaptureRequest(BaseModel):
    auto_dispatch: bool = False


def _publish_ops_effects(
    background_tasks: BackgroundTasks,
    db: Session,
    effects: dict[str, Any],
) -> None:
    if effects.get("nav_status") is not None:
        queue_broadcast(background_tasks, "NAVIGATION_STATUS_UPDATED", effects["nav_status"])
    if effects.get("agv_cmd") is not None:
        background_tasks.add_task(_push_agv_ws_command, effects["agv_cmd"])
    if effects.get("event") is not None:
        queue_event(background_tasks, effects["event"])
    if effects.get("inventory_changed"):
        queue_broadcast(background_tasks, "INVENTORY_UPDATED", build_inventory_snapshot(db))
    queue_broadcast(background_tasks, "FLEET_STATUS_UPDATED", fleet_coordinator.get_state())
    queue_broadcast(background_tasks, "OPS_STATE_UPDATED", warehouse_ops.get_state())


@router.get("/state")
def get_ops_state():
    return warehouse_ops.get_state()


@router.post("/picking/start")
def start_picking(
    data: PickingStartRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    try:
        trip, effects = warehouse_ops.start_picking_trip(
            db,
            stations=data.stations,
            robot=data.robot,
        )
    except WarehouseOpsError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    _publish_ops_effects(background_tasks, db, effects)
    return {
        "status": "started",
        "trip": trip,
        "state": warehouse_ops.get_state(),
    }


@router.post("/putaway/start")
def start_putaway(
    data: PutawayStartRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    try:
        trip, effects = warehouse_ops.start_putaway_trip(
            db,
            predicted_classes=data.predicted_classes,
            robot=data.robot,
        )
    except WarehouseOpsError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    _publish_ops_effects(background_tasks, db, effects)
    return {
        "status": "started",
        "trip": trip,
        "state": warehouse_ops.get_state(),
    }


@router.post("/trips/{trip_id}/verify")
async def verify_trip_step(
    trip_id: str,
    background_tasks: BackgroundTasks,
    file: UploadFile | None = File(default=None),
    db: Session = Depends(get_db),
):
    """Verify current waiting stop using uploaded webcam frame OR the trip's robot camera."""
    state = warehouse_ops.get_state()
    target_trip = next((t for t in state["active_trips"] if t["trip_id"] == trip_id), None)
    if target_trip is None:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy chuyến '{trip_id}'.")

    robot_code = target_trip["robot_code"]
    used_robot_camera = file is None
    image_bytes: bytes

    if file is not None:
        try:
            image_bytes = await file.read()
        finally:
            await file.close()
        if not image_bytes:
            raise HTTPException(status_code=400, detail="Ảnh tải lên rỗng.")
        rotate_deg: int | None = 0
        apply_ignore = False
    else:
        if robot_code == "AMR-01":
            image_bytes = await run_in_threadpool(_fetch_camera_snapshot, 4.0, 2)
            rotate_deg = None
            apply_ignore = True
        else:
            from app.services.phone_camera_agv import phone_camera_service
            phone_frame = (
                phone_camera_service.get_live_frame()
                if phone_camera_service.has_fresh_frame()
                else None
            )
            if phone_frame:
                image_bytes = phone_frame
            else:
                image_bytes = await run_in_threadpool(fetch_agv_camera_snapshot, 4.0)
            rotate_deg = 0
            apply_ignore = False

    try:
        recognition = await run_in_threadpool(
            predict_image,
            image_bytes,
            rotate_deg,
            apply_ignore,
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc

    try:
        result, effects = warehouse_ops.apply_verification_result(db, trip_id, recognition)
    except WarehouseOpsError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    _publish_ops_effects(background_tasks, db, effects)
    if used_robot_camera:
        result["snapshot_data_url"] = "data:image/jpeg;base64," + base64.b64encode(image_bytes).decode("ascii")
    return result


@router.post("/trips/{trip_id}/override")
def override_trip_step(
    trip_id: str,
    data: TripActionRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    try:
        result, effects = warehouse_ops.override_current_step(db, trip_id, reason=data.reason)
    except WarehouseOpsError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    _publish_ops_effects(background_tasks, db, effects)
    return result


@router.post("/trips/{trip_id}/cancel")
def cancel_trip(
    trip_id: str,
    data: TripActionRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    try:
        result, effects = warehouse_ops.cancel_trip(db, trip_id, reason=data.reason)
    except WarehouseOpsError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    _publish_ops_effects(background_tasks, db, effects)
    return result


# ----------------------------------------------------------------------
# LINE-01 Android IP Webcam endpoints (/api/cv/agv-camera/*)
# ----------------------------------------------------------------------
@agv_camera_router.get("/config")
def get_agv_camera_settings():
    return get_agv_camera_config()


@agv_camera_router.put("/config")
def update_agv_camera_settings(data: AgvCameraConfigRequest):
    try:
        return set_agv_camera_config(data.base_url)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@agv_camera_router.get("/snapshot")
async def get_agv_camera_snapshot():
    data = await run_in_threadpool(fetch_agv_camera_snapshot, 4.0)
    return Response(
        content=data,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store, max-age=0"},
    )


@agv_camera_router.post("/capture-predict")
async def capture_and_predict_agv_camera(
    data: AgvCameraCaptureRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Capture a JPEG frame from LINE-01 Android IP Webcam and run CV Ver3 recognition.

    When ``auto_dispatch=True`` and 1–3 valid known items (0 OOD) are detected on the tray,
    automatically starts a PUTAWAY trip for LINE-01 through ``warehouse_ops``.
    """
    image_bytes = await run_in_threadpool(fetch_agv_camera_snapshot, 4.0)
    try:
        recognition = await run_in_threadpool(predict_image, image_bytes, 0, False)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc

    known_classes: list[str] = []
    ood_count = 0
    for obj in recognition.get("detected_objects") or []:
        cls_name = str(obj.get("class_name") or "").strip().lower()
        if cls_name in BASE_CLASSES:
            if cls_name not in known_classes:
                known_classes.append(cls_name)
        else:
            ood_count += 1

    dispatched_trip = None
    dispatch_error = None
    if data.auto_dispatch:
        if ood_count > 0:
            dispatch_error = f"Phát hiện {ood_count} vật thể lạ (OOD) trên khay — không cho phép xuất phát."
        elif not known_classes:
            dispatch_error = "Chưa thấy kiện hàng hợp lệ trên khay LINE-01."
        else:
            try:
                dispatched_trip, effects = warehouse_ops.start_putaway_trip(
                    db,
                    predicted_classes=known_classes,
                    robot="LINE-01",
                )
                _publish_ops_effects(background_tasks, db, effects)
            except WarehouseOpsError as exc:
                dispatch_error = str(exc)

    return {
        "recognition": recognition,
        "known_classes": known_classes,
        "ood_count": ood_count,
        "snapshot_data_url": "data:image/jpeg;base64," + base64.b64encode(image_bytes).decode("ascii"),
        "dispatched": dispatched_trip is not None,
        "trip": dispatched_trip,
        "dispatch_error": dispatch_error,
    }
