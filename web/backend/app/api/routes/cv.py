import base64
import http.client
import json
import os
import time
from collections import Counter
from threading import Lock
from typing import Literal
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import HTTPRedirectHandler, Request as UrlRequest, build_opener

import httpx
from fastapi import APIRouter, BackgroundTasks, Depends, File, Form, HTTPException, Request, Response, UploadFile
from fastapi.responses import StreamingResponse
from pydantic import BaseModel, Field
from sqlalchemy import func, select
from sqlalchemy.orm import Session
from starlette.concurrency import run_in_threadpool

from app.api.routes.tasks import build_task_response, publish_executor_updates, task_query
from app.db.deps import get_db
from app.models.event_log import EventLog
from app.models.location import Location
from app.models.product import Product
from app.models.robot import Robot
from app.models.task import Task
from app.services.cv_recognition import predict_image
from app.services.event_logger import add_event
from app.services.inventory import (
    CV_CLASS_RACK_MAP,
    RACK_CODE_TO_CV_CLASS,
    build_inventory_snapshot,
    serialize_rack_inventory,
    sync_arena_stations_and_products,
)
from app.services.navigation import navigation_state
from app.services.realtime import queue_broadcast, queue_event
from app.services.ros_state import ros_state
from app.services.task_executor import TaskExecutorError, task_executor
from app.services.task_proof_storage import save_task_proof_image
from app.services.tray_config import get_tray_config, rotate_jpeg_bytes

router = APIRouter(prefix="/cv", tags=["computer-vision"])
DEFAULT_AMR_CAMERA_URL = os.getenv("AMR_CAMERA_URL", "http://192.168.1.191:8081").rstrip("/")
MAX_CAMERA_SNAPSHOT_BYTES = 5 * 1024 * 1024  # 5 MB hard cap
REQUIRED_UNLOAD_CLEAN_FRAMES = 2
UNLOAD_CONFIRM_DELAY_SEC = 0.25

PRODUCT_CODE_TO_CV_CLASS = {
    meta["product_code"]: cls_name for cls_name, meta in CV_CLASS_RACK_MAP.items()
}

CV_CLASS_VI_NAME = {
    "cylinder": "Hình trụ",
    "rectangular_box": "Hộp chữ nhật",
    "triangular_prism": "Lăng trụ tam giác",
}


def _vi_class_label(cls_name: str) -> str:
    return CV_CLASS_VI_NAME.get(cls_name, cls_name)


def _vi_class_with_rack(cls_name: str) -> str:
    rack = (CV_CLASS_RACK_MAP.get(cls_name) or {}).get("rack_code")
    label = _vi_class_label(cls_name)
    return f"{label} ({rack})" if rack else label

# Server-side per-task streak of consecutive clean-tray frames (for uploaded webcam verification).
_unload_streak_lock = Lock()
_unload_clean_streaks: dict[int, int] = {}
_pickup_streak_lock = Lock()
_pickup_clean_streaks: dict[int, int] = {}

# Server-side sequential multi-rack delivery queue per robot_id: (head_task_id, [next task ids]).
# Only a verified unload of head_task_id starts the next stop, so a failed/cancelled batch can never
# be resumed by an unrelated task of the same robot. In memory: a backend restart leaves the
# remaining stops WAITING for the operator.
_batch_queue_lock = Lock()
_pending_batch_tasks: dict[int, tuple[int, list[int]]] = {}
_last_capture_lock = Lock()
_last_capture_state: dict[str, object] = {"jpeg": b"", "ts": 0.0}


def _remember_capture_jpeg(jpeg_bytes: bytes) -> None:
    if not jpeg_bytes:
        return
    with _last_capture_lock:
        _last_capture_state["jpeg"] = jpeg_bytes
        _last_capture_state["ts"] = time.time()


def _get_recent_capture_jpeg(max_age_sec: float = 180.0) -> bytes | None:
    with _last_capture_lock:
        raw = _last_capture_state.get("jpeg")
        ts = float(_last_capture_state.get("ts") or 0.0)
    if not isinstance(raw, (bytes, bytearray)) or not raw:
        return None
    if (time.time() - ts) > max_age_sec:
        return None
    return bytes(raw)


def reset_unload_streaks() -> None:
    with _unload_streak_lock:
        _unload_clean_streaks.clear()
    with _pickup_streak_lock:
        _pickup_clean_streaks.clear()
    with _batch_queue_lock:
        _pending_batch_tasks.clear()
    with _last_capture_lock:
        _last_capture_state["jpeg"] = b""
        _last_capture_state["ts"] = 0.0


class _NoRedirectError(RuntimeError):
    """Raised when the AMR camera endpoint responds with an HTTP redirect."""


class _NoRedirectHandler(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise _NoRedirectError(f"Blocked redirect ({code})")


class CvDispatchRequest(BaseModel):
    predicted_class: str = Field(min_length=1, max_length=64)
    confidence_percent: float | None = Field(default=None, ge=0.0, le=100.0)
    auto_navigate: bool = True
    require_unload_verification: bool = False
    robot_id: int | None = None


class CvBatchDispatchRequest(BaseModel):
    predicted_classes: list[str] = Field(min_length=1, max_length=6)
    confidences_by_class: dict[str, float] = Field(default_factory=dict)
    auto_navigate: bool = True
    require_unload_verification: bool = False
    robot_id: int | None = None


class AmrCameraCaptureRequest(BaseModel):
    auto_dispatch: bool = False
    auto_navigate: bool = True
    require_unload_verification: bool = False
    robot_id: int | None = None


class CvUnloadOverrideRequest(BaseModel):
    action: Literal["complete", "skip_missing_and_continue"] = "complete"
    missing_classes: list[str] = Field(default_factory=list)
    auto_return_home: bool = True
    reason: str | None = Field(default=None, max_length=240)


class CvPickupDispatchRequest(BaseModel):
    cargo_class: str = Field(min_length=1, max_length=64)
    pickup_code: str = Field(default="HOME", min_length=1, max_length=32)
    auto_navigate: bool = True
    robot_id: int | None = None


class CvPickupOverrideRequest(BaseModel):
    require_unload_verification: bool = True
    reason: str | None = Field(default=None, max_length=240)


def _get_allowed_camera_base_url() -> str:
    """Return the server-pinned AMR camera base URL (never accepts arbitrary client URLs)."""
    base = DEFAULT_AMR_CAMERA_URL.strip().rstrip("/")
    parsed = urlparse(base)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise HTTPException(
            status_code=500,
            detail="Cấu hình AMR_CAMERA_URL phía server không hợp lệ.",
        )
    return base


def _fetch_camera_snapshot(timeout_sec: float = 4.0, flush_frames: int = 0) -> bytes:
    """Fetch JPEG snapshot exclusively from the server-configured Pi 5 camera endpoint."""
    base_url = _get_allowed_camera_base_url()
    snap_url = f"{base_url}/snapshot.jpg"
    headers = {"Accept": "image/jpeg"}
    if flush_frames > 0:
        headers["X-Flush-Frames"] = str(max(1, min(5, int(flush_frames))))
    req = UrlRequest(snap_url, headers=headers)
    opener = build_opener(_NoRedirectHandler())
    try:
        with opener.open(req, timeout=timeout_sec) as resp:
            content_type = (resp.headers.get("Content-Type") or "").split(";", 1)[0].strip().lower()
            if content_type != "image/jpeg":
                raise HTTPException(
                    status_code=502,
                    detail="Camera AMR trả về định dạng không phải ảnh JPEG.",
                )
            data = resp.read(MAX_CAMERA_SNAPSHOT_BYTES + 1)
    except HTTPException:
        raise
    except _NoRedirectError as exc:
        raise HTTPException(
            status_code=502,
            detail="Camera AMR trả về chuyển hướng không hợp lệ.",
        ) from exc
    except (HTTPError, URLError, http.client.HTTPException, TimeoutError, OSError) as exc:
        raise HTTPException(
            status_code=503,
            detail="Không kết nối được camera AMR trên Pi 5.",
        ) from exc
    if not data:
        raise HTTPException(status_code=503, detail="Camera AMR trả về khung hình rỗng.")
    if len(data) > MAX_CAMERA_SNAPSHOT_BYTES:
        raise HTTPException(status_code=502, detail="Ảnh từ camera AMR vượt quá giới hạn 5 MB.")
    return data


def _order_classes_by_route(classes: list[str], locations: dict[str, Location] | None = None) -> list[str]:
    """Order unique cargo classes along a shortest nearest-neighbor route from current robot pose."""
    deduped: list[str] = []
    for cls_name in classes:
        key = cls_name.strip().lower()
        if key in CV_CLASS_RACK_MAP and key not in deduped:
            deduped.append(key)
    if len(deduped) <= 1:
        return deduped

    pose = ros_state.get_pose() or {}
    cur_x = float(pose.get("x", 0.0) or 0.0)
    cur_y = float(pose.get("y", 0.0) or 0.0)

    def _coords_for(cls_key: str) -> tuple[float, float]:
        rack_code = CV_CLASS_RACK_MAP[cls_key]["rack_code"]
        if locations and rack_code in locations:
            loc = locations[rack_code]
            return float(loc.x), float(loc.y)
        return (0.0, 0.0)

    remaining = list(deduped)
    ordered: list[str] = []
    while remaining:
        best = min(
            remaining,
            key=lambda c: (
                (_coords_for(c)[0] - cur_x) ** 2 + (_coords_for(c)[1] - cur_y) ** 2,
                CV_CLASS_RACK_MAP[c]["rack_code"],
            ),
        )
        ordered.append(best)
        cur_x, cur_y = _coords_for(best)
        remaining.remove(best)
    return ordered


def _resolve_dispatch_plan(
    recognition: dict,
    locations: dict[str, Location] | None = None,
) -> tuple[list[str], dict[str, float], str | None]:
    """Resolve 1 or more valid cargo classes for sequential delivery, or return safety block reason."""
    detected = recognition.get("detected_objects") or []
    if not detected:
        return [], {}, "Không phát hiện vật phẩm nào trên khay."

    unknowns = [obj for obj in detected if obj.get("class_name") not in CV_CLASS_RACK_MAP]
    if unknowns:
        return [], {}, "Phát hiện VẬT THỂ LẠ (ngoài 3 lớp chuẩn) — chặn điều phối để kiểm tra an toàn!"

    confs_all = [float(obj.get("confidence_percent", 0.0)) for obj in detected]
    min_conf = min(confs_all)
    if recognition.get("needs_review") or any(obj.get("needs_review") for obj in detected):
        return (
            [],
            {},
            f"Có vật phẩm nhận diện chưa đủ tin cậy ({min_conf:.1f}%) — cần người vận hành xác nhận.",
        )

    max_items = int(get_tray_config()["MAX_ITEMS_PER_TRIP"])
    if len(detected) > max_items:
        return [], {}, (
            f"Khay có {len(detected)} vật, vượt giới hạn {max_items} vật / chuyến — "
            "bớt hàng rồi chụp lại."
        )

    confs_by_class: dict[str, float] = {}
    for obj in detected:
        cls_name = obj["class_name"]
        conf_val = float(obj.get("confidence_percent", 0.0))
        if cls_name not in confs_by_class or conf_val > confs_by_class[cls_name]:
            confs_by_class[cls_name] = conf_val

    ordered_classes = _order_classes_by_route(list(confs_by_class.keys()), locations=locations)
    return ordered_classes, confs_by_class, None


def _expected_class_for_task(db: Session, task: Task) -> tuple[str | None, Location | None]:
    dropoff = db.get(Location, task.dropoff_location_id)
    if dropoff is not None and dropoff.code in RACK_CODE_TO_CV_CLASS:
        return RACK_CODE_TO_CV_CLASS[dropoff.code], dropoff
    product = db.get(Product, task.product_id)
    if product is not None and product.product_code in PRODUCT_CODE_TO_CV_CLASS:
        return PRODUCT_CODE_TO_CV_CLASS[product.product_code], dropoff
    return None, dropoff


def _wait_capture_settle(cfg: dict) -> None:
    """Wait CAPTURE_SETTLE_SEC after robot stops so chassis vibration dies down before capture."""
    settle_sec = float(cfg.get("CAPTURE_SETTLE_SEC", 0.5))
    if settle_sec > 0.0:
        time.sleep(settle_sec)


@router.get("/rack-mapping")
def get_cv_rack_mapping():
    return CV_CLASS_RACK_MAP


@router.get("/amr-camera/config")
def get_amr_camera_config():
    return {
        "camera_url": _get_allowed_camera_base_url(),
        "tray_config": get_tray_config(),
    }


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
            "require_unload_verification": data.require_unload_verification,
        },
    )
    db.commit()
    db.refresh(task)
    db.refresh(created_event)
    queue_event(background_tasks, created_event)

    recent_jpeg = _get_recent_capture_jpeg()
    if recent_jpeg:
        _, proof_ev = save_task_proof_image(
            db,
            task.id,
            "PICKUP",
            recent_jpeg,
            verification_status="AUTO_VERIFIED",
            source="CV_DISPATCH",
            message=f"Đã lưu ảnh nhận hàng (AI: {cls_key}) cho nhiệm vụ {task.task_code}.",
            robot_id=robot.id,
        )
        if proof_ev is not None:
            queue_event(background_tasks, proof_ev)

    dispatched = False
    nav_mode = "QUEUED_ONLY"
    dispatch_note = "Đã tạo nhiệm vụ trong hàng đợi WMS."

    if data.auto_navigate:
        try:
            navigation_status, exec_events = task_executor.start_direct_delivery(
                db,
                task,
                require_unload_verification=data.require_unload_verification,
            )
            publish_executor_updates(background_tasks, navigation_status, exec_events)
            dispatched = True
            nav_mode = "NAV2_LIVE"
            if data.require_unload_verification:
                dispatch_note = (
                    f"Đã gửi lệnh Nav2 cho {robot.robot_code} tới {target_rack.code} "
                    f"({target_rack.x:.2f}, {target_rack.y:.2f}) — khóa xác minh bỏ đúng hàng tại kệ trước khi đi tiếp."
                )
            else:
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
        "require_unload_verification": data.require_unload_verification,
        "target_rack": serialize_rack_inventory(target_rack),
        "task": task_payload,
    }


def _recover_batch_remaining_ids_from_db(db: Session, task_id: int) -> list[int]:
    """Recover remaining stop IDs of a batch from EventLog metadata if RAM queue was reset."""
    ev = db.scalar(
        select(EventLog)
        .where(
            EventLog.task_id == task_id,
            EventLog.source == "CV_DISPATCH_BATCH",
            EventLog.event_type == "TASK_CREATED",
        )
        .order_by(EventLog.id.desc())
    )
    if ev is None or not ev.metadata_json:
        return []
    try:
        meta = json.loads(ev.metadata_json)
    except (TypeError, ValueError):
        return []
    raw_ids = meta.get("batch_remaining_task_ids")
    if not isinstance(raw_ids, list):
        return []
    return [int(tid) for tid in raw_ids if isinstance(tid, int)]


def _get_remaining_batch_tasks(db: Session, task: Task) -> list[Task]:
    """Return still-WAITING subsequent stops that belong to this task's multi-stop batch."""
    if task.robot_id is None:
        return []
    with _batch_queue_lock:
        entry = _pending_batch_tasks.get(task.robot_id)
        if entry is not None:
            head_id, queued_ids = entry
            if head_id != task.id:
                return []
            candidate_ids = list(queued_ids)
        else:
            candidate_ids = None

    if candidate_ids is None:
        candidate_ids = _recover_batch_remaining_ids_from_db(db, task.id)
        if candidate_ids:
            with _batch_queue_lock:
                _pending_batch_tasks.setdefault(task.robot_id, (task.id, list(candidate_ids)))

    waiting: list[Task] = []
    for tid in candidate_ids:
        candidate = db.get(Task, tid)
        if (
            candidate is not None
            and candidate.status == "WAITING"
            and candidate.robot_id == task.robot_id
        ):
            waiting.append(candidate)
    return waiting


def _expected_remaining_stops_for_task(db: Session, task: Task) -> list[dict]:
    """Return ordered upcoming stops whose cargo MUST remain on the tray after unloading this task."""
    stops: list[dict] = []
    for next_task in _get_remaining_batch_tasks(db, task):
        cls_name, dropoff = _expected_class_for_task(db, next_task)
        if cls_name is None:
            continue
        rack_code = dropoff.code if dropoff is not None else CV_CLASS_RACK_MAP[cls_name]["rack_code"]
        stops.append(
            {
                "task_id": next_task.id,
                "task_code": next_task.task_code,
                "class_name": cls_name,
                "vi_name": _vi_class_label(cls_name),
                "rack_code": rack_code,
            }
        )
    return stops


def _pop_next_queued_task(db: Session, robot_id: int, completed_task_id: int) -> tuple[Task | None, int]:
    """After completed_task_id was unloaded, pop the next still-WAITING stop of its batch.

    Returns (task, remaining_count). A task that is not the batch's current head leaves the queue
    untouched."""
    with _batch_queue_lock:
        entry = _pending_batch_tasks.get(robot_id)
        if entry is None:
            recovered = _recover_batch_remaining_ids_from_db(db, completed_task_id)
            if not recovered:
                return None, 0
            queue = list(recovered)
        else:
            if entry[0] != completed_task_id:
                return None, 0
            queue = list(entry[1])
        while queue:
            next_id = queue.pop(0)
            candidate = db.get(Task, next_id)
            if candidate is not None and candidate.status == "WAITING" and candidate.robot_id == robot_id:
                if queue:
                    _pending_batch_tasks[robot_id] = (candidate.id, queue)
                else:
                    _pending_batch_tasks.pop(robot_id, None)
                return candidate, len(queue)
        _pending_batch_tasks.pop(robot_id, None)
        return None, 0


@router.post("/dispatch-batch", status_code=201)
def dispatch_batch_from_cv(
    data: CvBatchDispatchRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Create sequential WMS tasks for 1..N cargo classes on the tray and start stop #1 immediately."""
    cleaned: list[str] = []
    for raw_cls in data.predicted_classes:
        cls_key = raw_cls.strip().lower()
        if cls_key not in CV_CLASS_RACK_MAP:
            raise HTTPException(
                status_code=400,
                detail=(
                    f"Unsupported CV class '{raw_cls}'. "
                    f"Expected one of: {', '.join(CV_CLASS_RACK_MAP.keys())}."
                ),
            )
        if cls_key not in cleaned:
            cleaned.append(cls_key)
    max_items = int(get_tray_config()["MAX_ITEMS_PER_TRIP"])
    if len(cleaned) > max_items:
        raise HTTPException(
            status_code=400,
            detail=f"Tối đa {max_items} vật / chuyến, nhận {len(cleaned)} lớp hàng khác nhau.",
        )
    # Several stops: the robot must wait at each rack until the item is really unloaded, and only
    # a verified unload starts the next stop. Without verification the stops after the first one
    # would never start.
    require_verify = bool(data.require_unload_verification) or len(cleaned) > 1

    sync_info = sync_arena_stations_and_products(db)
    locations = sync_info["locations"]
    pickup = locations["PICKUP"]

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

    ordered_classes = _order_classes_by_route(cleaned, locations=locations)
    max_id = db.scalar(select(func.max(Task.id))) or 0

    created_tasks: list[Task] = []
    created_racks: list[Location] = []
    created_products: list[Product] = []
    created_events = []

    for idx, cls_key in enumerate(ordered_classes, start=1):
        mapping = CV_CLASS_RACK_MAP[cls_key]
        target_rack = locations[mapping["rack_code"]]
        product = db.scalar(select(Product).where(Product.product_code == mapping["product_code"]))
        if product is None:
            raise HTTPException(status_code=500, detail=f"Default CV product not found for {cls_key}")

        task = Task(
            task_code=f"AI-{max_id + idx:04d}",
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
        created_tasks.append(task)
        created_racks.append(target_rack)
        created_products.append(product)

    for idx, (cls_key, task, target_rack, product) in enumerate(
        zip(ordered_classes, created_tasks, created_racks, created_products),
        start=1,
    ):
        conf_pct = data.confidences_by_class.get(cls_key)
        remaining_ids_for_step = [t.id for t in created_tasks[idx:]]
        ev = add_event(
            db=db,
            event_type="TASK_CREATED",
            source="CV_DISPATCH_BATCH",
            message=(
                f"AI nhận diện đa vật thể (chặng {idx}/{len(ordered_classes)}): {cls_key} "
                + (f"({conf_pct:.1f}%) " if conf_pct is not None else "")
                + f"→ tạo nhiệm vụ {task.task_code} giao về {target_rack.code}."
            ),
            robot_id=robot.id,
            task_id=task.id,
            metadata={
                "predicted_class": cls_key,
                "confidence_percent": conf_pct,
                "target_rack_code": target_rack.code,
                "product_code": product.product_code,
                "require_unload_verification": require_verify,
                "batch_step": idx,
                "batch_total": len(ordered_classes),
                "batch_remaining_task_ids": remaining_ids_for_step,
                "expected_remaining_classes": ordered_classes[idx:],
            },
        )
        created_events.append(ev)

    db.commit()
    for t in created_tasks:
        db.refresh(t)
    for ev in created_events:
        db.refresh(ev)
        queue_event(background_tasks, ev)

    recent_jpeg = _get_recent_capture_jpeg()
    if recent_jpeg:
        for t, cls_key in zip(created_tasks, ordered_classes):
            _, proof_ev = save_task_proof_image(
                db,
                t.id,
                "PICKUP",
                recent_jpeg,
                verification_status="AUTO_VERIFIED",
                source="CV_DISPATCH_BATCH",
                message=f"Đã lưu ảnh nhận hàng (AI: {cls_key}) cho nhiệm vụ {t.task_code}.",
                robot_id=robot.id,
            )
            if proof_ev is not None:
                queue_event(background_tasks, proof_ev)

    first_task = created_tasks[0]
    first_rack = created_racks[0]
    remaining_tasks = created_tasks[1:]

    dispatched = False
    nav_mode = "QUEUED_ONLY"
    route_codes = " → ".join(r.code for r in created_racks)
    dispatch_note = f"Đã tạo lộ trình tuần tự {len(created_tasks)} kệ ({route_codes}) trong hàng đợi WMS."

    if data.auto_navigate:
        try:
            navigation_status, exec_events = task_executor.start_direct_delivery(
                db,
                first_task,
                require_unload_verification=require_verify,
            )
            publish_executor_updates(background_tasks, navigation_status, exec_events)
            dispatched = True
            nav_mode = "NAV2_LIVE"
            if remaining_tasks:
                with _batch_queue_lock:
                    _pending_batch_tasks[robot.id] = (
                        first_task.id, [t.id for t in remaining_tasks],
                    )
                next_codes = ", ".join(
                    f"{t.task_code}→{r.code}" for t, r in zip(remaining_tasks, created_racks[1:])
                )
                dispatch_note = (
                    f"Đã gửi lộ trình tuần tự {len(created_tasks)} kệ ({route_codes}): "
                    f"{robot.robot_code} đang đi tới {first_rack.code} ({first_task.task_code}); "
                    f"sau khi xác minh dỡ hàng sẽ tự động giao tiếp {next_codes}."
                )
            else:
                dispatch_note = (
                    f"Đã gửi lệnh Nav2 cho {robot.robot_code} tới {first_rack.code} "
                    f"({first_rack.x:.2f}, {first_rack.y:.2f})."
                )
        except TaskExecutorError as exc:
            db.rollback()
            first_task = db.get(Task, first_task.id)
            nav_mode = "QUEUED_OFFLINE"
            dispatch_note = (
                f"Đã tạo {len(created_tasks)} nhiệm vụ ({route_codes}) ở trạng thái CHỜ "
                f"(chưa điều hướng ngay: {exc})."
            )

    task_payloads = []
    for t in created_tasks:
        row = db.execute(task_query().where(Task.id == t.id)).first()
        payload = build_task_response(row)
        queue_broadcast(background_tasks, "TASK_UPDATED", payload)
        task_payloads.append(payload)

    return {
        "dispatched": dispatched,
        "nav_mode": nav_mode,
        "message": dispatch_note,
        "predicted_class": ordered_classes[0],
        "predicted_classes": ordered_classes,
        "require_unload_verification": require_verify,
        "target_rack": serialize_rack_inventory(first_rack),
        "target_racks": [serialize_rack_inventory(r) for r in created_racks],
        "task": task_payloads[0],
        "tasks": task_payloads,
        "queued_count": len(remaining_tasks),
    }


@router.get("/amr-camera/snapshot")
def get_amr_camera_snapshot():
    jpeg_bytes = _fetch_camera_snapshot()
    return Response(content=jpeg_bytes, media_type="image/jpeg")


@router.get("/amr-camera/stream")
async def get_amr_camera_stream(request: Request):
    """SSRF-safe live MJPEG proxy for the server-configured Pi 5 camera endpoint."""
    base_url = _get_allowed_camera_base_url()
    stream_url = f"{base_url}/stream"
    client = httpx.AsyncClient(
        follow_redirects=False,
        timeout=httpx.Timeout(connect=4.0, read=10.0, write=5.0, pool=4.0),
    )
    req = client.build_request("GET", stream_url)
    try:
        resp = await client.send(req, stream=True)
    except httpx.HTTPError as exc:
        await client.aclose()
        raise HTTPException(
            status_code=503,
            detail="Không kết nối được luồng camera AMR trên Pi 5.",
        ) from exc

    if resp.is_redirect or (300 <= resp.status_code < 400):
        await resp.aclose()
        await client.aclose()
        raise HTTPException(
            status_code=502,
            detail="Camera AMR trả về chuyển hướng không hợp lệ.",
        )
    if resp.status_code != 200:
        await resp.aclose()
        await client.aclose()
        raise HTTPException(
            status_code=503,
            detail="Không kết nối được luồng camera AMR trên Pi 5.",
        )
    content_type = resp.headers.get("content-type", "")
    if not content_type.lower().startswith("multipart/x-mixed-replace"):
        await resp.aclose()
        await client.aclose()
        raise HTTPException(
            status_code=502,
            detail="Luồng camera AMR trả về định dạng không phải MJPEG.",
        )

    async def _iter_stream():
        try:
            async for chunk in resp.aiter_bytes(chunk_size=16384):
                if await request.is_disconnected():
                    break
                if chunk:
                    yield chunk
        except httpx.HTTPError:
            pass
        finally:
            await resp.aclose()
            await client.aclose()

    return StreamingResponse(
        _iter_stream(),
        media_type=content_type,
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
    )


@router.post("/amr-camera/capture-predict")
def capture_and_predict_amr_camera(
    data: AmrCameraCaptureRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    base_url = _get_allowed_camera_base_url()
    cfg = get_tray_config()
    _wait_capture_settle(cfg)
    raw_jpeg = _fetch_camera_snapshot(flush_frames=cfg["CAPTURE_FLUSH_FRAMES"])
    jpeg_bytes = rotate_jpeg_bytes(raw_jpeg, cfg["CAMERA_ROTATE"])
    _remember_capture_jpeg(jpeg_bytes)
    recognition = predict_image(jpeg_bytes, rotate_deg=0, apply_ignore_regions=True)

    sync_info = sync_arena_stations_and_products(db)
    locations = sync_info["locations"]
    resolved_classes, confs_by_class, block_reason = _resolve_dispatch_plan(recognition, locations=locations)
    cls_name = resolved_classes[0] if resolved_classes else None
    mapped_racks = [CV_CLASS_RACK_MAP[c] for c in resolved_classes]
    mapped_rack = mapped_racks[0] if mapped_racks else None

    dispatch_result = None
    if data.auto_dispatch and resolved_classes:
        if len(resolved_classes) == 1:
            dispatch_result = dispatch_from_cv(
                CvDispatchRequest(
                    predicted_class=resolved_classes[0],
                    confidence_percent=confs_by_class.get(resolved_classes[0]),
                    auto_navigate=data.auto_navigate,
                    require_unload_verification=data.require_unload_verification,
                    robot_id=data.robot_id,
                ),
                background_tasks=background_tasks,
                db=db,
            )
        else:
            dispatch_result = dispatch_batch_from_cv(
                CvBatchDispatchRequest(
                    predicted_classes=resolved_classes,
                    confidences_by_class=confs_by_class,
                    auto_navigate=data.auto_navigate,
                    require_unload_verification=data.require_unload_verification,
                    robot_id=data.robot_id,
                ),
                background_tasks=background_tasks,
                db=db,
            )

    nav_state_str = (navigation_state.get_status() or {}).get("state")
    robot_moving = nav_state_str in {"SENDING", "NAVIGATING"}
    if robot_moving and not data.auto_dispatch and block_reason and "VẬT THỂ LẠ" in block_reason:
        block_reason = None

    return {
        "camera_url": base_url,
        "image_data_url": f"data:image/jpeg;base64,{base64.b64encode(jpeg_bytes).decode('ascii')}",
        "recognition": recognition,
        "resolved_class": cls_name,
        "resolved_classes": resolved_classes,
        "mapped_rack": mapped_rack,
        "mapped_racks": mapped_racks,
        "block_reason": block_reason,
        "robot_moving": robot_moving,
        "dispatch": dispatch_result,
    }


def _evaluate_unload_frame(
    recognition: dict,
    expected_class: str,
    rack_code: str,
    expected_remaining_classes: list[str] | None = None,
) -> tuple[bool, int, str, str | None, list[str], list[str]]:
    """Evaluate a tray frame at the delivery rack against expected unload & remaining cargo.

    Once the robot has departed, foreign objects (OOD) are no longer expected on the tray;
    instead we verify:
    1. No ambiguous/low-confidence frame (e.g. hand reaching into tray or motion blur).
    2. All items belonging to upcoming batch stops are STILL on the tray (catches wrong-item removal!).
    3. Zero items of expected_class remain on the tray.
    4. No unexpected/swapped cargo item remains on the tray (e.g. wrong item placed on tray at final rack).
    """
    detected = recognition.get("detected_objects") or []
    remaining_expected = sum(1 for obj in detected if obj.get("class_name") == expected_class)
    low_conf_objects = [obj for obj in detected if obj.get("needs_review")]

    if low_conf_objects:
        return (
            False,
            remaining_expected,
            f"Khung hình chưa rõ (có tay người hoặc rung mờ) tại {rack_code} — vui lòng rút tay khỏi khay rồi thử lại.",
            "LOW_CONFIDENCE",
            [],
            [],
        )

    detected_known = Counter(
        obj.get("class_name")
        for obj in detected
        if obj.get("class_name") in CV_CLASS_RACK_MAP
    )
    expected_remaining_list = [
        c for c in (expected_remaining_classes or []) if c in CV_CLASS_RACK_MAP and c != expected_class
    ]
    expected_remaining_counts = Counter(expected_remaining_list)

    missing_classes = [
        cls_name
        for cls_name, need in expected_remaining_counts.items()
        if detected_known.get(cls_name, 0) < need
    ]
    unexpected_classes = [
        cls_name
        for cls_name, count in detected_known.items()
        if cls_name != expected_class and count > expected_remaining_counts.get(cls_name, 0)
    ]

    expected_vi = _vi_class_label(expected_class)

    if missing_classes:
        missing_desc = ", ".join(_vi_class_with_rack(c) for c in missing_classes)
        if remaining_expected > 0:
            return (
                False,
                remaining_expected,
                (
                    f"CẢNH BÁO LẤY NHẦM HÀNG: Bạn đã lấy nhầm {missing_desc} ra khỏi khay, "
                    f"trong khi {expected_vi} của {rack_code} vẫn còn trên khay! "
                    f"Vui lòng đặt lại {missing_desc} lên khay và lấy đúng {expected_vi}."
                ),
                "WRONG_AND_STILL_PRESENT",
                missing_classes,
                unexpected_classes,
            )
        return (
            False,
            0,
            (
                f"CẢNH BÁO LẤY NHẦM HÀNG CỦA KỆ KHÁC: Thiếu {missing_desc} trên khay tại {rack_code}! "
                f"Chưa mở khóa đi tiếp — vui lòng đặt lại {missing_desc} lên khay (hoặc bấm bỏ qua chặng đó)."
            ),
            "WRONG_ITEM_REMOVED",
            missing_classes,
            unexpected_classes,
        )

    if remaining_expected > 0:
        return (
            False,
            remaining_expected,
            f"Vẫn còn {remaining_expected} kiện {expected_vi} trên khay tại {rack_code} — hãy lấy đúng vật phẩm bỏ lên kệ trước khi đi tiếp.",
            "ITEM_STILL_ON_TRAY",
            [],
            unexpected_classes,
        )

    if unexpected_classes:
        unexpected_desc = ", ".join(_vi_class_with_rack(c) for c in unexpected_classes)
        return (
            False,
            0,
            (
                f"CẢNH BÁO DƯ / TRÁO HÀNG TRÊN KHAY: Phát hiện {unexpected_desc} không thuộc phần hàng cần giữ lại tại {rack_code} — "
                "vui lòng kiểm tra lại khay trước khi cho xe đi tiếp."
            ),
            "UNEXPECTED_ITEM_ON_TRAY",
            [],
            unexpected_classes,
        )

    return True, 0, "", None, [], []


def _advance_after_unload(
    db: Session,
    background_tasks: BackgroundTasks,
    task: Task,
    dropoff: Location | None,
    message: str,
    auto_return_home: bool,
) -> tuple[bool, str | None, bool, dict | None, int]:
    """Complete ARRIVED_AT_DELIVERY task and dispatch next batch stop or return HOME."""
    try:
        navigation_status, exec_events = task_executor.complete_verified_unload(
            db, task, message=message
        )
    except TaskExecutorError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    finally:
        with _unload_streak_lock:
            _unload_clean_streaks.pop(task.id, None)

    publish_executor_updates(background_tasks, navigation_status, exec_events)

    returned_home = False
    return_home_note = None
    dispatched_next = False
    next_task_payload = None
    remaining_queued_stops = 0

    next_task, remaining_queued_stops = _pop_next_queued_task(db, task.robot_id, task.id)
    if next_task is not None:
        try:
            next_nav, next_events = task_executor.start_direct_delivery(
                db,
                next_task,
                require_unload_verification=True,
            )
            publish_executor_updates(background_tasks, next_nav, next_events)
            next_row = db.execute(task_query().where(Task.id == next_task.id)).first()
            next_task_payload = build_task_response(next_row)
            queue_broadcast(background_tasks, "TASK_UPDATED", next_task_payload)
            dispatched_next = True
            next_rack_loc = db.get(Location, next_task.dropoff_location_id)
            next_rack_code = next_rack_loc.code if next_rack_loc is not None else "kệ tiếp theo"
            return_home_note = (
                f"Tự động chuyển sang chặng kế tiếp: {next_task.task_code} → {next_rack_code} "
                f"(chưa về HOME vì vẫn còn hàng trên khay)."
            )
        except TaskExecutorError as exc:
            db.rollback()
            return_home_note = f"Chưa tự động chạy chặng kế tiếp {next_task.task_code}: {exc}"
    elif auto_return_home:
        sync_info = sync_arena_stations_and_products(db)
        home = sync_info["locations"].get("HOME")
        nav_status = navigation_state.get_status()
        ros_status = ros_state.get_status()
        if (
            home is not None
            and ros_status.get("nav2_online")
            and nav_status.get("state") not in {"SENDING", "NAVIGATING"}
        ):
            try:
                home_nav = navigation_state.create_goal(
                    home.x,
                    home.y,
                    home.yaw,
                    location={"id": home.id, "code": home.code, "name": home.name},
                )
                queue_broadcast(background_tasks, "NAVIGATION_STATUS_UPDATED", home_nav)
                returned_home = True
                return_home_note = (
                    f"Đã tự động gọi AMR về {home.code} ({home.x:.2f}, {home.y:.2f}) — "
                    "vui lòng đợi robot về tới HOME trước khi gửi nhiệm vụ mới."
                )
            except ValueError as exc:
                return_home_note = f"Chưa gửi lệnh về HOME: {exc}"
        else:
            return_home_note = "Nav2 chưa sẵn sàng nên chưa tự động gọi AMR về HOME."

    if dropoff is not None:
        db.refresh(dropoff)
        queue_broadcast(background_tasks, "INVENTORY_UPDATED", build_inventory_snapshot(db))

    return returned_home, return_home_note, dispatched_next, next_task_payload, remaining_queued_stops


@router.get("/tasks/{task_id}/unload-context")
def get_task_unload_context(
    task_id: int,
    db: Session = Depends(get_db),
):
    """Return expected item to unload at this rack and items that must remain on the tray."""
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    expected_class, dropoff = _expected_class_for_task(db, task)
    rack_code = (
        dropoff.code
        if dropoff is not None
        else (CV_CLASS_RACK_MAP.get(expected_class or "", {}).get("rack_code"))
    )
    remaining_stops = _expected_remaining_stops_for_task(db, task)
    return {
        "task_id": task.id,
        "task_code": task.task_code,
        "status": task.status,
        "expected_class": expected_class,
        "expected_vi_name": _vi_class_label(expected_class) if expected_class else None,
        "rack_code": rack_code,
        "expected_remaining_classes": [s["class_name"] for s in remaining_stops],
        "remaining_stops": remaining_stops,
    }


@router.post("/tasks/{task_id}/override-unload")
def override_task_unload(
    task_id: int,
    data: CvUnloadOverrideRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Operator escape hatch at ARRIVED_AT_DELIVERY: manual confirm or skip mistakenly-removed next stop."""
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    if task.status != "ARRIVED_AT_DELIVERY":
        raise HTTPException(
            status_code=409,
            detail=f"Nhiệm vụ {task.task_code} đang ở trạng thái {task.status}, chưa ở trạm chờ dỡ hàng.",
        )

    expected_class, dropoff = _expected_class_for_task(db, task)
    rack_code = (
        dropoff.code
        if dropoff is not None
        else (CV_CLASS_RACK_MAP.get(expected_class or "", {}).get("rack_code") or "kệ đích")
    )

    skipped_tasks: list[dict] = []
    if data.action == "skip_missing_and_continue":
        target_missing = {c.strip().lower() for c in data.missing_classes if c and c.strip()}
        if not target_missing:
            raise HTTPException(
                status_code=400,
                detail="Cần chỉ rõ danh sách món bị lấy nhầm (missing_classes) khi bỏ qua chặng.",
            )
        remaining_tasks = _get_remaining_batch_tasks(db, task)
        to_cancel = []
        for rt in remaining_tasks:
            rt_cls, _ = _expected_class_for_task(db, rt)
            if rt_cls in target_missing:
                to_cancel.append((rt, rt_cls))
        for rt, rt_cls in to_cancel:
            try:
                _, cancel_events = task_executor.cancel(db, rt)
                for ev in cancel_events:
                    queue_event(background_tasks, ev)
            except TaskExecutorError:
                rt.status = "CANCELLED"
                db.commit()
            rt_row = db.execute(task_query().where(Task.id == rt.id)).first()
            rt_payload = build_task_response(rt_row)
            queue_broadcast(background_tasks, "TASK_UPDATED", rt_payload)
            skipped_tasks.append(
                {"task_id": rt.id, "task_code": rt.task_code, "class_name": rt_cls}
            )
        skipped_desc = ", ".join(
            f"{s['task_code']} ({_vi_class_label(s['class_name'] or '')})" for s in skipped_tasks
        )
        msg = (
            f"Người vận hành xác nhận bỏ qua chặng bị lấy nhầm [{skipped_desc}] "
            f"và hoàn thành {task.task_code} tại {rack_code}."
            if skipped_tasks
            else f"Người vận hành xác nhận hoàn thành thủ công {task.task_code} tại {rack_code}."
        )
    else:
        reason_suffix = f" ({data.reason})" if data.reason else ""
        msg = f"Người vận hành xác nhận thủ công đã dỡ hàng tại {rack_code}{reason_suffix}."

    returned_home, return_home_note, dispatched_next, next_task_payload, remaining_queued_stops = (
        _advance_after_unload(db, background_tasks, task, dropoff, msg, data.auto_return_home)
    )
    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "verified": True,
        "overridden": True,
        "action": data.action,
        "skipped_tasks": skipped_tasks,
        "message": f"{msg} {return_home_note}".strip() if return_home_note else msg,
        "returned_home": returned_home,
        "dispatched_next": dispatched_next,
        "next_task": next_task_payload,
        "remaining_queued_stops": remaining_queued_stops,
        "task": task_payload,
    }


def cleanup_cv_state_for_cancelled_task(
    db: Session,
    background_tasks: BackgroundTasks,
    task: Task,
) -> list[dict]:
    """Clear per-task AI streaks and cancel any still-WAITING sibling stops of a CV batch."""
    remaining_tasks = _get_remaining_batch_tasks(db, task)
    with _unload_streak_lock:
        _unload_clean_streaks.pop(task.id, None)
    with _pickup_streak_lock:
        _pickup_clean_streaks.pop(task.id, None)
    if task.robot_id is not None:
        with _batch_queue_lock:
            entry = _pending_batch_tasks.get(task.robot_id)
            if entry is not None and entry[0] == task.id:
                _pending_batch_tasks.pop(task.robot_id, None)

    cancelled_siblings: list[dict] = []
    for rt in remaining_tasks:
        try:
            _, rt_events = task_executor.cancel(db, rt)
            for ev in rt_events:
                queue_event(background_tasks, ev)
        except TaskExecutorError:
            rt.status = "CANCELLED"
            db.commit()
        rt_row = db.execute(task_query().where(Task.id == rt.id)).first()
        rt_payload = build_task_response(rt_row)
        queue_broadcast(background_tasks, "TASK_UPDATED", rt_payload)
        cancelled_siblings.append({"task_id": rt.id, "task_code": rt.task_code})
    return cancelled_siblings


@router.post("/tasks/{task_id}/cancel-batch")
def cancel_cv_batch_task(
    task_id: int,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Cancel an active CV task together with any still-WAITING remaining stops of its batch."""
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    if task.status in {"COMPLETED", "FAILED", "CANCELLED"}:
        raise HTTPException(
            status_code=409,
            detail=f"Nhiệm vụ {task.task_code} đã kết thúc ({task.status}).",
        )

    try:
        nav_status, cancel_events = task_executor.cancel(db, task)
    except TaskExecutorError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    publish_executor_updates(background_tasks, nav_status, cancel_events)

    cancelled_siblings = cleanup_cv_state_for_cancelled_task(db, background_tasks, task)

    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "cancelled": True,
        "task": task_payload,
        "cancelled_queued_tasks": cancelled_siblings,
    }


@router.post("/tasks/{task_id}/verify-unload")
def verify_task_unload(
    task_id: int,
    background_tasks: BackgroundTasks,
    file: UploadFile | None = File(default=None),
    auto_return_home: bool = Form(default=True),
    db: Session = Depends(get_db),
):
    """Verify via CV Ver3 that the expected cargo item has been unloaded at the target rack
    AND that upcoming batch items remain untouched on the tray.
    """
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    if task.status != "ARRIVED_AT_DELIVERY":
        raise HTTPException(
            status_code=409,
            detail=f"Nhiệm vụ {task.task_code} đang ở trạng thái {task.status}, chưa ở trạm chờ dỡ hàng (ARRIVED_AT_DELIVERY).",
        )

    expected_class, dropoff = _expected_class_for_task(db, task)
    if expected_class is None:
        raise HTTPException(
            status_code=400,
            detail="Không xác định được lớp vật phẩm chuẩn cho kệ đích của nhiệm vụ này.",
        )

    cfg = get_tray_config()
    rack_code = dropoff.code if dropoff is not None else CV_CLASS_RACK_MAP[expected_class]["rack_code"]
    remaining_stops = _expected_remaining_stops_for_task(db, task)
    expected_remaining_classes = [s["class_name"] for s in remaining_stops]

    issue_code: str | None = None
    missing_classes: list[str] = []
    unexpected_classes: list[str] = []

    if file is not None:
        try:
            raw_jpeg = file.file.read(MAX_CAMERA_SNAPSHOT_BYTES + 1)
        finally:
            file.file.close()
        if not raw_jpeg:
            raise HTTPException(status_code=400, detail="Ảnh tải lên bị rỗng.")
        if len(raw_jpeg) > MAX_CAMERA_SNAPSHOT_BYTES:
            raise HTTPException(status_code=400, detail="Ảnh tải lên vượt quá giới hạn 5 MB.")
        jpeg_bytes = rotate_jpeg_bytes(raw_jpeg, cfg["CAMERA_ROTATE"])
        try:
            recognition = predict_image(jpeg_bytes, rotate_deg=0, apply_ignore_regions=True)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        frame_clean, remaining_expected, reject_msg, issue_code, missing_classes, unexpected_classes = (
            _evaluate_unload_frame(recognition, expected_class, rack_code, expected_remaining_classes)
        )
        with _unload_streak_lock:
            if frame_clean:
                streak = _unload_clean_streaks.get(task_id, 0) + 1
                _unload_clean_streaks[task_id] = streak
            else:
                _unload_clean_streaks.pop(task_id, None)
                streak = 0
    else:
        # Pi 5 camera: settle after robot stops, flush stale buffer frames, then verify 2 consecutive clean frames.
        _wait_capture_settle(cfg)
        streak = 0
        reject_msg = ""
        remaining_expected = 0
        jpeg_bytes = b""
        recognition = {}
        for idx in range(REQUIRED_UNLOAD_CLEAN_FRAMES):
            if idx > 0 and UNLOAD_CONFIRM_DELAY_SEC > 0:
                time.sleep(UNLOAD_CONFIRM_DELAY_SEC)
            raw_jpeg = _fetch_camera_snapshot(flush_frames=cfg["CAPTURE_FLUSH_FRAMES"])
            jpeg_bytes = rotate_jpeg_bytes(raw_jpeg, cfg["CAMERA_ROTATE"])
            try:
                recognition = predict_image(jpeg_bytes, rotate_deg=0, apply_ignore_regions=True)
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            frame_clean, remaining_expected, reject_msg, issue_code, missing_classes, unexpected_classes = (
                _evaluate_unload_frame(recognition, expected_class, rack_code, expected_remaining_classes)
            )
            if not frame_clean:
                streak = 0
                break
            streak += 1
        with _unload_streak_lock:
            _unload_clean_streaks.pop(task_id, None)

    image_data_url = f"data:image/jpeg;base64,{base64.b64encode(jpeg_bytes).decode('ascii')}"
    verified = streak >= REQUIRED_UNLOAD_CLEAN_FRAMES
    expected_vi = _vi_class_label(expected_class)
    if verified:
        message = (
            f"AI xác minh {REQUIRED_UNLOAD_CLEAN_FRAMES}/{REQUIRED_UNLOAD_CLEAN_FRAMES} khung hình liên tiếp "
            f"đã dỡ đúng {expected_vi} tại {rack_code} — mở khóa hoàn thành nhiệm vụ."
        )
    elif streak > 0:
        message = (
            f"Khung hình {streak}/{REQUIRED_UNLOAD_CLEAN_FRAMES} xác nhận đã dỡ đúng {expected_vi} tại {rack_code} — "
            "cần thêm 1 khung hình liên tiếp để chống nhầm lẫn trước khi mở khóa."
        )
    else:
        message = reject_msg

    returned_home = False
    return_home_note = None
    dispatched_next = False
    next_task_payload = None
    remaining_queued_stops = len(remaining_stops)
    if verified:
        if jpeg_bytes:
            _, proof_ev = save_task_proof_image(
                db,
                task.id,
                "DELIVERY",
                jpeg_bytes,
                verification_status="AUTO_VERIFIED",
                source="CV_VERIFY_UNLOAD",
                message=f"Đã lưu ảnh giao/dỡ hàng tại {rack_code} cho nhiệm vụ {task.task_code}.",
                robot_id=task.robot_id,
            )
            if proof_ev is not None:
                queue_event(background_tasks, proof_ev)
        returned_home, return_home_note, dispatched_next, next_task_payload, remaining_queued_stops = (
            _advance_after_unload(db, background_tasks, task, dropoff, message, auto_return_home)
        )

    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    if verified:
        queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "verified": verified,
        "confirmations": min(streak, REQUIRED_UNLOAD_CLEAN_FRAMES),
        "required_confirmations": REQUIRED_UNLOAD_CLEAN_FRAMES,
        "message": f"{message} {return_home_note}".strip() if return_home_note else message,
        "issue_code": issue_code,
        "expected_class": expected_class,
        "rack_code": rack_code,
        "remaining_expected_count": remaining_expected,
        "expected_remaining_classes": expected_remaining_classes,
        "remaining_stops": remaining_stops,
        "missing_classes": missing_classes,
        "unexpected_classes": unexpected_classes,
        "returned_home": returned_home,
        "dispatched_next": dispatched_next,
        "next_task": next_task_payload,
        "remaining_queued_stops": remaining_queued_stops,
        "image_data_url": image_data_url,
        "recognition": recognition,
        "task": task_payload,
    }


def _evaluate_pickup_frame(
    recognition: dict,
    expected_class: str,
    pickup_code: str,
    rack_code: str,
) -> tuple[bool, str, str | None, list[str], list[str]]:
    """Evaluate a tray frame at HOME/PICKUP before departure.

    Pre-departure checks are strict:
    1. Any foreign object (OOD) immediately blocks departure.
    2. Ambiguous / low-confidence frames (hand reaching in, blur) block departure.
    3. Empty tray waits for the expected cargo item to be placed.
    4. Wrong cargo class (e.g. box placed when cylinder is ordered) blocks with red warning.
    5. Extra cargo item alongside the expected item blocks to prevent misdelivery.
    6. Exact match (expected_class present, 0 OOD, 0 extra classes) passes!
    """
    detected = recognition.get("detected_objects") or []
    ood_objects = [
        obj for obj in detected if obj.get("class_name") not in CV_CLASS_RACK_MAP
    ]
    if ood_objects:
        return (
            False,
            f"CẢNH BÁO VẬT THỂ LẠ (OOD) trên khay tại {pickup_code} — chặn xuất phát! "
            "Vui lòng lấy vật thể lạ ra khỏi khay trước khi đi giao.",
            "OOD_BLOCKED",
            [],
            [str(obj.get("class_name") or "unknown") for obj in ood_objects],
        )

    low_conf = [obj for obj in detected if obj.get("needs_review")]
    if low_conf:
        return (
            False,
            f"Khung hình chưa rõ (có tay người hoặc rung mờ) tại {pickup_code} — "
            "vui lòng rút tay khỏi khay rồi thử lại.",
            "LOW_CONFIDENCE",
            [],
            [],
        )

    detected_known = [
        obj.get("class_name")
        for obj in detected
        if obj.get("class_name") in CV_CLASS_RACK_MAP
    ]
    unique_known = list(dict.fromkeys(detected_known))
    expected_vi = _vi_class_label(expected_class)

    if not unique_known:
        return (
            False,
            f"Đang chờ đặt {expected_vi} (giao {rack_code}) lên khay tại {pickup_code}...",
            "EMPTY_TRAY",
            [],
            [],
        )

    extra_classes = [c for c in unique_known if c != expected_class]
    if expected_class not in unique_known:
        wrong_desc = ", ".join(_vi_class_with_rack(c) for c in extra_classes)
        return (
            False,
            (
                f"CẢNH BÁO ĐẶT SAI HÀNG: Đơn yêu cầu {expected_vi} (giao {rack_code}), "
                f"nhưng trên khay đang là {wrong_desc} — vui lòng đổi lại đúng {expected_vi}!"
            ),
            "WRONG_ITEM_PLACED",
            unique_known,
            extra_classes,
        )

    if extra_classes:
        extra_desc = ", ".join(_vi_class_with_rack(c) for c in extra_classes)
        return (
            False,
            (
                f"CẢNH BÁO DƯ HÀNG TRÊN KHAY: Đơn chỉ yêu cầu {expected_vi} (giao {rack_code}), "
                f"nhưng đang có thêm {extra_desc} — vui lòng chỉ để đúng {expected_vi}!"
            ),
            "EXTRA_ITEM_PLACED",
            unique_known,
            extra_classes,
        )

    return True, "", None, unique_known, []


@router.post("/tasks/dispatch-pickup", status_code=201)
def dispatch_pickup_order(
    data: CvPickupDispatchRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Create an ordered pickup-and-delivery task (pickup at HOME by default -> dropoff rack)
    and dispatch AMR-01 to the pickup station to wait for AI cargo verification.
    """
    cls_key = data.cargo_class.strip().lower()
    if cls_key not in CV_CLASS_RACK_MAP:
        raise HTTPException(
            status_code=400,
            detail=f"Loại hàng '{data.cargo_class}' không hợp lệ. Chỉ hỗ trợ: {', '.join(CV_CLASS_RACK_MAP.keys())}.",
        )

    sync_info = sync_arena_stations_and_products(db)
    locations = sync_info["locations"]
    meta = CV_CLASS_RACK_MAP[cls_key]

    pickup_key = data.pickup_code.strip().upper()
    pickup_loc = locations.get(pickup_key) or db.scalar(
        select(Location).where(Location.code == pickup_key, Location.is_active.is_(True))
    )
    if pickup_loc is None:
        pickup_loc = locations.get("HOME") or locations.get("PICKUP")
    if pickup_loc is None:
        raise HTTPException(status_code=400, detail="Không tìm thấy trạm nhận hàng (HOME/PICKUP).")

    target_rack = locations[meta["rack_code"]]
    product = db.scalar(select(Product).where(Product.product_code == meta["product_code"]))
    if product is None:
        raise HTTPException(status_code=500, detail="Không tìm thấy sản phẩm tương ứng trong hệ thống.")

    robot = None
    if data.robot_id is not None:
        robot = db.get(Robot, data.robot_id)
        if robot is None or not robot.is_active or robot.robot_type != "AMR":
            raise HTTPException(status_code=400, detail="Robot AMR được chọn không hợp lệ hoặc chưa kích hoạt.")
    else:
        robot = db.scalar(
            select(Robot)
            .where(Robot.robot_type == "AMR", Robot.is_active.is_(True))
            .order_by(Robot.id.asc())
        )
    if robot is None:
        raise HTTPException(status_code=400, detail="Chưa có robot AMR hoạt động trong hệ thống.")

    max_id = db.scalar(select(func.max(Task.id))) or 0
    task = Task(
        task_code=f"PK-{max_id + 1:04d}",
        product_id=product.id,
        robot_id=robot.id,
        pickup_location_id=pickup_loc.id,
        dropoff_location_id=target_rack.id,
        status="WAITING",
        progress=0,
        is_paused=False,
        cancel_requested=False,
    )
    db.add(task)
    db.flush()
    created_ev = add_event(
        db=db,
        event_type="TASK_CREATED",
        source="CV_PICKUP_ORDER",
        message=(
            f"Tạo đơn lấy hàng {task.task_code}: lấy {_vi_class_label(cls_key)} tại {pickup_loc.code} "
            f"→ giao {target_rack.code}."
        ),
        robot_id=robot.id,
        task_id=task.id,
        metadata={
            "expected_class": cls_key,
            "pickup_code": pickup_loc.code,
            "target_rack_code": target_rack.code,
        },
    )
    db.commit()
    db.refresh(task)
    db.refresh(created_ev)
    queue_event(background_tasks, created_ev)

    dispatched = False
    nav_mode = "QUEUED_ONLY"
    note = f"Đã tạo đơn {task.task_code} lấy {_vi_class_label(cls_key)} tại {pickup_loc.code}."
    if data.auto_navigate:
        try:
            nav_status, exec_events = task_executor.start_pickup(db, task)
            publish_executor_updates(background_tasks, nav_status, exec_events)
            dispatched = True
            nav_mode = "NAV2_LIVE"
            note = (
                f"Đã gọi {robot.robot_code} tới {pickup_loc.code} ({pickup_loc.x:.2f}, {pickup_loc.y:.2f}) "
                f"để nhận {_vi_class_label(cls_key)} → giao {target_rack.code}."
            )
        except TaskExecutorError as exc:
            db.rollback()
            task = db.get(Task, task.id)
            nav_mode = "QUEUED_OFFLINE"
            note = f"Đã tạo đơn {task.task_code} ở trạng thái CHỜ (chưa gọi xe ngay: {exc})."

    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "dispatched": dispatched,
        "nav_mode": nav_mode,
        "message": note,
        "expected_class": cls_key,
        "pickup_code": pickup_loc.code,
        "target_rack": serialize_rack_inventory(target_rack),
        "task": task_payload,
    }


@router.post("/tasks/{task_id}/verify-pickup")
def verify_task_pickup(
    task_id: int,
    background_tasks: BackgroundTasks,
    file: UploadFile | None = File(default=None),
    require_unload_verification: bool = Form(default=True),
    db: Session = Depends(get_db),
):
    """Verify via CV Ver3 at ARRIVED_AT_PICKUP that the exact ordered cargo item is placed
    on the tray with zero foreign objects (OOD). Once verified for 2 consecutive frames,
    automatically dispatches AMR-01 to the task's dropoff rack.
    """
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    if task.status != "ARRIVED_AT_PICKUP":
        raise HTTPException(
            status_code=409,
            detail=f"Nhiệm vụ {task.task_code} đang ở trạng thái {task.status}, chưa ở điểm nhận hàng (ARRIVED_AT_PICKUP).",
        )

    expected_class, dropoff = _expected_class_for_task(db, task)
    if expected_class is None:
        raise HTTPException(
            status_code=400,
            detail="Không xác định được loại hàng cần lấy cho nhiệm vụ này.",
        )

    pickup_loc = db.get(Location, task.pickup_location_id)
    pickup_code = pickup_loc.code if pickup_loc is not None else "HOME"
    rack_code = dropoff.code if dropoff is not None else CV_CLASS_RACK_MAP[expected_class]["rack_code"]
    cfg = get_tray_config()

    issue_code: str | None = None
    detected_classes: list[str] = []
    unexpected_classes: list[str] = []

    if file is not None:
        try:
            raw_jpeg = file.file.read(MAX_CAMERA_SNAPSHOT_BYTES + 1)
        finally:
            file.file.close()
        if not raw_jpeg:
            raise HTTPException(status_code=400, detail="Ảnh tải lên bị rỗng.")
        if len(raw_jpeg) > MAX_CAMERA_SNAPSHOT_BYTES:
            raise HTTPException(status_code=400, detail="Ảnh tải lên vượt quá giới hạn 5 MB.")
        jpeg_bytes = rotate_jpeg_bytes(raw_jpeg, cfg["CAMERA_ROTATE"])
        try:
            recognition = predict_image(jpeg_bytes, rotate_deg=0, apply_ignore_regions=True)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        frame_ok, reject_msg, issue_code, detected_classes, unexpected_classes = (
            _evaluate_pickup_frame(recognition, expected_class, pickup_code, rack_code)
        )
        with _pickup_streak_lock:
            if frame_ok:
                streak = _pickup_clean_streaks.get(task_id, 0) + 1
                _pickup_clean_streaks[task_id] = streak
            else:
                _pickup_clean_streaks.pop(task_id, None)
                streak = 0
    else:
        _wait_capture_settle(cfg)
        streak = 0
        reject_msg = ""
        jpeg_bytes = b""
        recognition = {}
        for idx in range(REQUIRED_UNLOAD_CLEAN_FRAMES):
            if idx > 0 and UNLOAD_CONFIRM_DELAY_SEC > 0:
                time.sleep(UNLOAD_CONFIRM_DELAY_SEC)
            raw_jpeg = _fetch_camera_snapshot(flush_frames=cfg["CAPTURE_FLUSH_FRAMES"])
            jpeg_bytes = rotate_jpeg_bytes(raw_jpeg, cfg["CAMERA_ROTATE"])
            try:
                recognition = predict_image(jpeg_bytes, rotate_deg=0, apply_ignore_regions=True)
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            frame_ok, reject_msg, issue_code, detected_classes, unexpected_classes = (
                _evaluate_pickup_frame(recognition, expected_class, pickup_code, rack_code)
            )
            if not frame_ok:
                streak = 0
                break
            streak += 1
        with _pickup_streak_lock:
            _pickup_clean_streaks.pop(task_id, None)

    image_data_url = f"data:image/jpeg;base64,{base64.b64encode(jpeg_bytes).decode('ascii')}"
    verified = streak >= REQUIRED_UNLOAD_CLEAN_FRAMES
    expected_vi = _vi_class_label(expected_class)
    dispatched_delivery = False

    if verified:
        if jpeg_bytes:
            _, proof_ev = save_task_proof_image(
                db,
                task.id,
                "PICKUP",
                jpeg_bytes,
                verification_status="AUTO_VERIFIED",
                source="CV_VERIFY_PICKUP",
                message=f"Đã lưu ảnh xác minh nhận hàng tại {pickup_code} cho nhiệm vụ {task.task_code}.",
                robot_id=task.robot_id,
            )
            if proof_ev is not None:
                queue_event(background_tasks, proof_ev)
        message = (
            f"AI xác minh {REQUIRED_UNLOAD_CLEAN_FRAMES}/{REQUIRED_UNLOAD_CLEAN_FRAMES} khung hình liên tiếp "
            f"đã đặt đúng {expected_vi} tại {pickup_code} — bắt đầu giao tới {rack_code}."
        )
        try:
            nav_status, exec_events = task_executor.confirm_verified_pickup_and_start_delivery(
                db,
                task,
                message=message,
                require_unload_verification=require_unload_verification,
            )
            publish_executor_updates(background_tasks, nav_status, exec_events)
            dispatched_delivery = True
        except TaskExecutorError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc
        finally:
            with _pickup_streak_lock:
                _pickup_clean_streaks.pop(task_id, None)
    elif streak > 0:
        message = (
            f"Khung hình {streak}/{REQUIRED_UNLOAD_CLEAN_FRAMES} xác nhận đúng {expected_vi} tại {pickup_code} — "
            "cần thêm 1 khung hình liên tiếp trước khi cho xe xuất phát."
        )
    else:
        message = reject_msg

    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    if verified:
        queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "verified": verified,
        "dispatched_delivery": dispatched_delivery,
        "confirmations": min(streak, REQUIRED_UNLOAD_CLEAN_FRAMES),
        "required_confirmations": REQUIRED_UNLOAD_CLEAN_FRAMES,
        "message": message,
        "issue_code": issue_code,
        "expected_class": expected_class,
        "expected_vi_name": expected_vi,
        "pickup_code": pickup_code,
        "rack_code": rack_code,
        "detected_classes": detected_classes,
        "unexpected_classes": unexpected_classes,
        "image_data_url": image_data_url,
        "recognition": recognition,
        "task": task_payload,
    }


@router.post("/tasks/{task_id}/override-pickup")
def override_task_pickup(
    task_id: int,
    data: CvPickupOverrideRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Operator escape hatch at ARRIVED_AT_PICKUP to manually confirm cargo and depart to rack."""
    task = db.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="Không tìm thấy nhiệm vụ.")
    if task.status != "ARRIVED_AT_PICKUP":
        raise HTTPException(
            status_code=409,
            detail=f"Nhiệm vụ {task.task_code} đang ở trạng thái {task.status}, chưa ở điểm nhận hàng.",
        )

    expected_class, dropoff = _expected_class_for_task(db, task)
    pickup_loc = db.get(Location, task.pickup_location_id)
    pickup_code = pickup_loc.code if pickup_loc is not None else "HOME"
    rack_code = (
        dropoff.code
        if dropoff is not None
        else (CV_CLASS_RACK_MAP.get(expected_class or "", {}).get("rack_code") or "kệ đích")
    )
    reason_suffix = f" ({data.reason})" if data.reason else ""
    msg = f"Người vận hành xác nhận thủ công đã nhận hàng tại {pickup_code} → đi giao {rack_code}{reason_suffix}."

    try:
        nav_status, exec_events = task_executor.confirm_verified_pickup_and_start_delivery(
            db,
            task,
            message=msg,
            require_unload_verification=data.require_unload_verification,
        )
    except TaskExecutorError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    finally:
        with _pickup_streak_lock:
            _pickup_clean_streaks.pop(task.id, None)

    publish_executor_updates(background_tasks, nav_status, exec_events)
    row = db.execute(task_query().where(Task.id == task.id)).first()
    task_payload = build_task_response(row)
    queue_broadcast(background_tasks, "TASK_UPDATED", task_payload)

    return {
        "verified": True,
        "overridden": True,
        "dispatched_delivery": True,
        "message": msg,
        "task": task_payload,
    }


MAX_CV_UPLOAD_BYTES = 10 * 1024 * 1024  # 10 MB per image


@router.post("/predict")
async def predict(file: UploadFile = File(...)):
    try:
        content = await file.read(MAX_CV_UPLOAD_BYTES + 1)
        if len(content) > MAX_CV_UPLOAD_BYTES:
            raise HTTPException(status_code=413, detail="Ảnh tải lên vượt quá giới hạn 10 MB.")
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
            data = await f.read(MAX_CV_UPLOAD_BYTES + 1)
            if len(data) > MAX_CV_UPLOAD_BYTES:
                raise HTTPException(
                    status_code=413,
                    detail=f"Ảnh '{f.filename or 'upload'}' vượt quá giới hạn 10 MB.",
                )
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
