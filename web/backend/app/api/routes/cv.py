from fastapi import APIRouter, BackgroundTasks, Depends, File, HTTPException, UploadFile
from pydantic import BaseModel, Field
from sqlalchemy import func, select
from sqlalchemy.orm import Session
from starlette.concurrency import run_in_threadpool

from app.api.routes.tasks import build_task_response, publish_executor_updates, task_query
from app.db.deps import get_db
from app.models.product import Product
from app.models.robot import Robot
from app.models.task import Task
from app.services.cv_recognition import predict_image
from app.services.event_logger import add_event
from app.services.inventory import (
    CV_CLASS_RACK_MAP,
    serialize_rack_inventory,
    sync_arena_stations_and_products,
)
from app.services.realtime import queue_broadcast, queue_event
from app.services.task_executor import TaskExecutorError, task_executor

router = APIRouter(prefix="/cv", tags=["computer-vision"])


class CvDispatchRequest(BaseModel):
    predicted_class: str = Field(min_length=1, max_length=64)
    confidence_percent: float | None = Field(default=None, ge=0.0, le=100.0)
    auto_navigate: bool = True
    robot_id: int | None = None


@router.get("/rack-mapping")
def get_cv_rack_mapping():
    return CV_CLASS_RACK_MAP


@router.post("/dispatch", status_code=201)
def dispatch_from_cv(
    data: CvDispatchRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    cls_key = data.predicted_class.strip().lower()
    mapping = CV_CLASS_RACK_MAP.get(cls_key)
    if mapping is None:
        raise HTTPException(
            status_code=400,
            detail=(
                f"Unsupported CV class '{data.predicted_class}'. "
                f"Expected one of: {', '.join(CV_CLASS_RACK_MAP.keys())}."
            ),
        )

    sync_info = sync_arena_stations_and_products(db)
    locations = sync_info["locations"]
    pickup = locations["PICKUP"]
    target_rack = locations[mapping["rack_code"]]

    product = db.scalar(
        select(Product).where(Product.product_code == mapping["product_code"])
    )
    if product is None:
        raise HTTPException(status_code=500, detail="Default CV product not found")

    if data.robot_id is not None:
        robot = db.get(Robot, data.robot_id)
    else:
        robot = db.scalar(
            select(Robot)
            .where(Robot.robot_type == "AMR", Robot.is_active.is_(True))
            .order_by(Robot.id)
        )
    if robot is None or not robot.is_active or robot.robot_type != "AMR":
        raise HTTPException(status_code=409, detail="No active AMR robot available")

    max_id = db.scalar(select(func.max(Task.id))) or 0
    task = Task(
        task_code=f"AI-{max_id + 1:04d}",
        product_id=product.id,
        robot_id=robot.id,
        pickup_location_id=pickup.id,
        dropoff_location_id=target_rack.id,
        status="WAITING",
        progress=0,
        is_paused=False,
        cancel_requested=False,
    )
    db.add(task)
    db.flush()

    created_event = add_event(
        db=db,
        event_type="TASK_CREATED",
        source="CV_DISPATCH",
        message=(
            f"AI nhận diện {cls_key} "
            + (f"({data.confidence_percent:.1f}%) " if data.confidence_percent is not None else "")
            + f"→ tạo nhiệm vụ {task.task_code} giao về {target_rack.code}."
        ),
        robot_id=robot.id,
        task_id=task.id,
        metadata={
            "predicted_class": cls_key,
            "confidence_percent": data.confidence_percent,
            "target_rack_code": target_rack.code,
            "product_code": product.product_code,
        },
    )
    db.commit()
    db.refresh(task)
    db.refresh(created_event)
    queue_event(background_tasks, created_event)

    dispatched = False
    nav_mode = "QUEUED_ONLY"
    dispatch_note = "Đã tạo nhiệm vụ trong hàng đợi WMS."

    if data.auto_navigate:
        try:
            navigation_status, exec_events = task_executor.start_direct_delivery(db, task)
            publish_executor_updates(background_tasks, navigation_status, exec_events)
            dispatched = True
            nav_mode = "NAV2_LIVE"
            dispatch_note = (
                f"Đã gửi lệnh Nav2 cho {robot.robot_code} di chuyển thẳng tới {target_rack.code} "
                f"({target_rack.x:.2f}, {target_rack.y:.2f})."
            )
        except TaskExecutorError as exc:
            db.rollback()
            task = db.get(Task, task.id)
            nav_mode = "QUEUED_OFFLINE"
            dispatch_note = (
                f"Đã tạo nhiệm vụ {task.task_code} ở trạng thái CHỜ "
                f"(chưa điều hướng ngay: {exc})."
            )

    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "dispatched": dispatched,
        "nav_mode": nav_mode,
        "message": dispatch_note,
        "predicted_class": cls_key,
        "target_rack": serialize_rack_inventory(target_rack),
        "task": task_payload,
    }


@router.post("/predict")
async def predict(file: UploadFile = File(...)):
    try:
        content = await file.read()
        return await run_in_threadpool(predict_image, content)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    finally:
        await file.close()


@router.post("/predict-batch")
async def predict_batch(files: list[UploadFile] = File(...)):
    if not files:
        raise HTTPException(status_code=400, detail="Chưa chọn ảnh nào trong thư mục.")
    if len(files) > 100:
        raise HTTPException(status_code=400, detail="Tối đa 100 ảnh mỗi lần chạy batch.")

    raw_items: list[tuple[str, bytes]] = []
    try:
        for f in files:
            data = await f.read()
            if data:
                raw_items.append((f.filename or f"image_{len(raw_items)+1}.jpg", data))
    finally:
        for f in files:
            await f.close()

    def _run_batch():
        results = []
        class_totals: dict[str, int] = {}
        ok_count = 0
        review_count = 0
        total_ms = 0.0
        total_objs = 0
        for name, content in raw_items:
            try:
                res = predict_image(content)
                res["filename"] = name
                res["error"] = None
                results.append(res)
                total_ms += float(res.get("inference_time_ms", 0.0))
                total_objs += int(res.get("total_objects", 0))
                if res.get("needs_review"):
                    review_count += 1
                else:
                    ok_count += 1
                for cls_name, cnt in (res.get("object_counts") or {}).items():
                    class_totals[cls_name] = class_totals.get(cls_name, 0) + int(cnt)
            except Exception as exc:
                review_count += 1
                results.append({
                    "filename": name,
                    "error": str(exc),
                    "predicted_class": "ERROR",
                    "confidence_percent": 0.0,
                    "decision_status": "ERROR",
                    "needs_review": True,
                    "total_objects": 0,
                    "object_counts": {},
                    "detected_objects": [],
                    "inference_time_ms": 0.0,
                })
        n = len(results)
        return {
            "total_images": n,
            "ok_count": ok_count,
            "review_count": review_count,
            "total_objects_detected": total_objs,
            "avg_inference_ms": round(total_ms / max(1, n), 2),
            "summary_counts": class_totals,
            "items": results,
        }

    return await run_in_threadpool(_run_batch)
