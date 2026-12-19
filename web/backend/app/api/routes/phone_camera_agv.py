"""Standalone FastAPI routes for the custom Android PhoneCameraAGV app (app-debug.apk).

APK-facing endpoints (exact protocol expected by PhoneCameraAGV):
  - GET  /api/camera/health
  - POST /api/devices/pair
  - GET  /api/state
  - POST /api/camera/upload
  - GET  /api/camera/live.jpg
  - WS   /ws/camera

WRMS Web UI endpoints (separate namespace /api/phone-camera/*):
  - GET    /api/phone-camera/status
  - POST   /api/phone-camera/pairing-code
  - DELETE /api/phone-camera/devices/{device_id}
  - GET    /api/phone-camera/live.jpg
  - POST   /api/phone-camera/capture-predict
"""
from __future__ import annotations

import base64
import json
import re
import time
from typing import Optional

from fastapi import (
    APIRouter,
    BackgroundTasks,
    Depends,
    Header,
    HTTPException,
    Query,
    Request,
    Response,
    WebSocket,
    WebSocketDisconnect,
)
from pydantic import BaseModel, Field
from sqlalchemy.orm import Session
from starlette.concurrency import run_in_threadpool

from app.api.routes.ops import _publish_ops_effects
from app.db.deps import get_db
from app.services.agv_iot_protocol import sign_command, verify_payload_hmac
from app.services.cv_recognition import BASE_CLASSES, predict_image
from app.services.fleet_coordinator import fleet_coordinator
from app.services.phone_camera_agv import MAX_PHONE_FRAME_BYTES, phone_camera_service
from app.services.warehouse_ops import WarehouseOpsError, warehouse_ops

router = APIRouter(tags=["PhoneCameraAGV"])
ws_router = APIRouter(tags=["PhoneCameraAGV WebSocket"])

_camera_ws_clients: set[WebSocket] = set()


class PairDeviceRequest(BaseModel):
    pairing_code: str = Field(min_length=4, max_length=32)
    device_id: str = Field(default="", max_length=64)
    device_name: str = Field(default="PhoneCameraAGV", max_length=80)


class PairingCodeRequest(BaseModel):
    ttl_sec: int = Field(default=300, ge=60, le=900)


class PhoneCaptureRequest(BaseModel):
    auto_dispatch: bool = False


async def _push_camera_ws_command(payload: dict) -> bool:
    if not _camera_ws_clients:
        return False
    dead: list[WebSocket] = []
    sent = False
    text = json.dumps(payload, ensure_ascii=False)
    for ws in list(_camera_ws_clients):
        try:
            await ws.send_text(text)
            sent = True
        except Exception:
            dead.append(ws)
    for ws in dead:
        _camera_ws_clients.discard(ws)
    phone_camera_service.set_ws_client_count(len(_camera_ws_clients))
    return sent


def _build_phone_agv_state_payload() -> dict:
    agv = fleet_coordinator.get_agv_summary()
    pending = phone_camera_service.get_pending_command()
    return {
        "status": "ok",
        "connected": bool(agv.get("connected")),
        "agv_id": agv.get("robot_id", "AGV_Ver2"),
        "robot_state": agv.get("state", "OFFLINE"),
        "state": agv.get("state", "OFFLINE"),
        "station": agv.get("station", ""),
        "target_station": agv.get("target_station", ""),
        "camera": {
            "online": phone_camera_service.is_online(),
            "pending_cmd": pending["cmd"] if pending else None,
            "pending_cmd_id": pending["cmd_id"] if pending else 0,
            "pending_cmd_sig": pending["cmd_sig"] if pending else "",
        },
    }


def _require_camera_token(
    x_device_token: Optional[str],
    x_device_id: Optional[str] = None,
) -> tuple[str, str]:
    ok, dev_id, dev_name = phone_camera_service.verify_camera_token(
        x_device_token, device_id_hint=x_device_id or ""
    )
    if not ok:
        raise HTTPException(
            status_code=401,
            detail="Token camera không hợp lệ. Hãy tạo mã ghép nối trên web WRMS rồi ghép nối lại.",
        )
    return dev_id, dev_name


# ----------------------------------------------------------------------
# APK-facing endpoints
# ----------------------------------------------------------------------
@router.get("/api/camera/health")
def phone_camera_health(
    x_device_token: Optional[str] = Header(default=None, alias="X-Device-Token"),
    x_device_id: Optional[str] = Header(default=None, alias="X-Device-Id"),
):
    if x_device_token:
        ok, dev_id, dev_name = phone_camera_service.verify_camera_token(
            x_device_token, device_id_hint=x_device_id or ""
        )
        if ok:
            phone_camera_service.record_poll(dev_id, dev_name)
    return {
        "status": "ok",
        "service": "AGV_SERVER",
        "version": "Ver2_WMS",
        "protocol_version": 1,
        "server_sig": sign_command(1, "AGV_SERVER", "Ver2_WMS"),
    }


@router.post("/api/devices/pair")
def pair_phone_camera(
    data: PairDeviceRequest,
    request: Request,
    x_device_id: Optional[str] = Header(default=None, alias="X-Device-Id"),
    x_device_name: Optional[str] = Header(default=None, alias="X-Device-Name"),
):
    device_id = (data.device_id or x_device_id or "").strip()[:64]
    device_name = (data.device_name or x_device_name or "PhoneCameraAGV").strip()[:80]
    if not re.match(r"^[A-Za-z0-9_.-]{4,64}$", device_id):
        raise HTTPException(
            status_code=400,
            detail="Mã định danh device_id không hợp lệ (4–64 ký tự chữ/số/._-).",
        )
    client_ip = request.client.host if request.client else ""
    result = phone_camera_service.pair_device(
        pairing_code=data.pairing_code,
        device_id=device_id,
        device_name=device_name,
        client_ip=client_ip,
    )
    if result is None:
        raise HTTPException(
            status_code=401,
            detail="Mã ghép nối 1 lần không hợp lệ hoặc đã hết hạn. Hãy tạo mã mới trên trang Camera AI.",
        )
    return result


@router.get("/api/state")
def get_phone_agv_state(
    ack_cam_cmd_id: Optional[int] = Query(default=None),
    x_device_token: Optional[str] = Header(default=None, alias="X-Device-Token"),
    x_device_id: Optional[str] = Header(default=None, alias="X-Device-Id"),
):
    dev_id, dev_name = _require_camera_token(x_device_token, x_device_id)
    if ack_cam_cmd_id and ack_cam_cmd_id > 0:
        phone_camera_service.ack_command(ack_cam_cmd_id)
    phone_camera_service.record_poll(dev_id, dev_name)
    return _build_phone_agv_state_payload()


@router.post("/api/camera/upload")
async def upload_phone_camera_frame(
    request: Request,
    x_device_token: Optional[str] = Header(default=None, alias="X-Device-Token"),
    x_device_id: Optional[str] = Header(default=None, alias="X-Device-Id"),
    x_device_name: Optional[str] = Header(default=None, alias="X-Device-Name"),
    x_payload_signature: Optional[str] = Header(default=None, alias="X-Payload-Signature"),
):
    dev_id, dev_name = _require_camera_token(x_device_token, x_device_id)

    raw_body = await request.body()
    if len(raw_body) > MAX_PHONE_FRAME_BYTES + 65536:
        raise HTTPException(status_code=413, detail="Ảnh tải lên vượt quá giới hạn 5 MB.")

    if x_payload_signature:
        ok_sig, code_sig, msg_sig = verify_payload_hmac(raw_body, x_payload_signature)
        if not ok_sig:
            raise HTTPException(status_code=code_sig, detail=msg_sig)

    # Parse multipart form-data (field 'image') or raw JPEG body
    content_type = (request.headers.get("content-type") or "").lower()
    jpeg_bytes: bytes = b""
    mode = "STREAM"

    if "multipart/form-data" in content_type:
        form = await request.form()
        mode = str(form.get("mode") or "STREAM").strip().upper()
        img_part = form.get("image")
        if img_part is not None and hasattr(img_part, "read"):
            jpeg_bytes = await img_part.read()
    elif "image/jpeg" in content_type or raw_body[:2] == b"\xff\xd8":
        jpeg_bytes = raw_body

    if not phone_camera_service.record_live_frame(
        jpeg_bytes, device_id=dev_id, device_name=x_device_name or dev_name
    ):
        raise HTTPException(status_code=400, detail="Không tìm thấy ảnh JPEG hợp lệ trong gói tải lên.")

    return {
        "status": "success",
        "mode": mode,
        "image_url": "/api/camera/live.jpg",
    }


@router.get("/api/camera/live.jpg")
@router.get("/api/phone-camera/live.jpg")
def get_phone_live_jpeg():
    frame = phone_camera_service.get_live_frame()
    if not frame:
        raise HTTPException(status_code=404, detail="Chưa có khung hình nào từ PhoneCameraAGV.")
    return Response(
        content=frame,
        media_type="image/jpeg",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
    )


@ws_router.websocket("/ws/camera")
async def phone_camera_websocket(websocket: WebSocket):
    token = websocket.headers.get("x-device-token") or websocket.query_params.get("token")
    dev_id_hdr = websocket.headers.get("x-device-id") or ""
    dev_name_hdr = websocket.headers.get("x-device-name") or ""
    ok, dev_id, dev_name = phone_camera_service.verify_camera_token(token, device_id_hint=dev_id_hdr)
    if not ok:
        await websocket.close(code=1008, reason="Unauthorized camera token")
        return

    await websocket.accept()
    _camera_ws_clients.add(websocket)
    phone_camera_service.set_ws_client_count(len(_camera_ws_clients))
    phone_camera_service.record_poll(dev_id, dev_name_hdr or dev_name)

    try:
        await websocket.send_text(json.dumps({"type": "state", "data": _build_phone_agv_state_payload()}))
        pending = phone_camera_service.get_pending_command()
        if pending:
            await websocket.send_text(json.dumps(pending))

        while True:
            msg = await websocket.receive()
            if msg.get("type") == "websocket.disconnect":
                break
            if msg.get("bytes") is not None:
                raw_bytes = msg["bytes"]
                if not phone_camera_service.record_live_frame(
                    raw_bytes, device_id=dev_id, device_name=dev_name_hdr or dev_name
                ):
                    await websocket.send_text(
                        json.dumps({"type": "error", "code": 400, "message": "Khung hình JPEG không hợp lệ"})
                    )
                continue
            if msg.get("text") is not None:
                phone_camera_service.record_poll(dev_id, dev_name_hdr or dev_name)
                try:
                    obj = json.loads(msg["text"])
                except Exception:
                    continue
                mtype = str(obj.get("type", "")).strip().lower()
                if mtype == "ping":
                    await websocket.send_text(json.dumps({"type": "pong", "ts": round(time.time(), 3)}))
                elif mtype == "ack":
                    try:
                        ack_id = int(obj.get("cmd_id", 0) or 0)
                        if ack_id > 0:
                            phone_camera_service.ack_command(ack_id)
                    except (TypeError, ValueError):
                        pass
                elif mtype == "sync":
                    await websocket.send_text(
                        json.dumps({"type": "state", "data": _build_phone_agv_state_payload()})
                    )
    except (WebSocketDisconnect, Exception):
        pass
    finally:
        _camera_ws_clients.discard(websocket)
        phone_camera_service.set_ws_client_count(len(_camera_ws_clients))


# ----------------------------------------------------------------------
# WRMS Web UI helper endpoints (/api/phone-camera/*)
# ----------------------------------------------------------------------
@router.get("/api/phone-camera/status")
def get_phone_camera_status():
    return phone_camera_service.get_status()


@router.post("/api/phone-camera/pairing-code")
def create_phone_pairing_code(data: PairingCodeRequest):
    return phone_camera_service.create_pairing_code(ttl_sec=data.ttl_sec)


@router.delete("/api/phone-camera/devices/{device_id}")
def revoke_phone_device(device_id: str):
    if not phone_camera_service.revoke_device(device_id):
        raise HTTPException(status_code=404, detail=f"Không tìm thấy thiết bị '{device_id}'.")
    return {"status": "revoked", "device_id": device_id}


@router.post("/api/phone-camera/capture-predict")
async def capture_and_predict_phone_camera(
    data: PhoneCaptureRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    """Run CV Ver3 recognition on the live frame pushed by PhoneCameraAGV."""
    image_bytes = phone_camera_service.get_live_frame() if phone_camera_service.has_fresh_frame() else None
    if image_bytes is None and phone_camera_service.is_online():
        cmd = phone_camera_service.queue_capture_command(station="HOME", mode="CAPTURE")
        await _push_camera_ws_command(cmd)
        image_bytes = await run_in_threadpool(phone_camera_service.wait_for_new_frame, 2.5)

    if not image_bytes:
        raise HTTPException(
            status_code=503,
            detail="Chưa nhận được ảnh từ app PhoneCameraAGV. Hãy mở app trên điện thoại và bật truyền hình ảnh.",
        )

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
