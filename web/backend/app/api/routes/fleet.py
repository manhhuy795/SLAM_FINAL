import hmac
import json
import os
from typing import Any

from fastapi import APIRouter, BackgroundTasks, Header, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field

from app.api.routes.agv_iot import push_esp32_agv_command
from app.services.agv_iot_protocol import verify_device_token
from app.services.fleet_coordinator import fleet_coordinator
from app.services.realtime import queue_broadcast
from app.services.warehouse_ops import warehouse_ops


router = APIRouter(prefix="/fleet", tags=["Fleet Coordination"])
ws_router = APIRouter(tags=["Fleet WebSocket"])

_agv_ws_clients: set[WebSocket] = set()


def _extract_token(x_fleet_token: str | None, authorization: str | None) -> str:
    if x_fleet_token and x_fleet_token.strip():
        return x_fleet_token.strip()
    if authorization and authorization.strip().lower().startswith("bearer "):
        return authorization.strip()[7:].strip()
    return ""


def _require_fleet_operator_auth(
    x_fleet_token: str | None,
    authorization: str | None,
    *,
    require_admin: bool = False,
) -> None:
    expected = (os.getenv("WRMS_FLEET_API_TOKEN") or "").strip()
    admin_expected = (os.getenv("WRMS_ADMIN_TOKEN") or "").strip()
    candidate = _extract_token(x_fleet_token, authorization)
    if require_admin and admin_expected:
        if not candidate or not hmac.compare_digest(admin_expected.encode("utf-8"), candidate.encode("utf-8")):
            raise HTTPException(status_code=403, detail="Admin token required for force override")
        return
    if expected:
        ok_op = bool(candidate) and hmac.compare_digest(expected.encode("utf-8"), candidate.encode("utf-8"))
        ok_admin = bool(admin_expected) and bool(candidate) and hmac.compare_digest(
            admin_expected.encode("utf-8"), candidate.encode("utf-8")
        )
        if not (ok_op or ok_admin):
            raise HTTPException(status_code=401, detail="Invalid or missing fleet operator token")


def _require_ros_bridge_auth(
    x_ros_token: str | None = Header(default=None),
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
) -> None:
    expected = (os.getenv("WRMS_ROS_BRIDGE_TOKEN") or os.getenv("WRMS_FLEET_API_TOKEN") or "").strip()
    admin_expected = (os.getenv("WRMS_ADMIN_TOKEN") or "").strip()
    if not expected:
        return
    candidate = (x_ros_token or "").strip() or _extract_token(x_fleet_token, authorization)
    ok_bridge = bool(candidate) and hmac.compare_digest(expected.encode("utf-8"), candidate.encode("utf-8"))
    ok_admin = bool(admin_expected) and bool(candidate) and hmac.compare_digest(
        admin_expected.encode("utf-8"), candidate.encode("utf-8")
    )
    if not (ok_bridge or ok_admin):
        raise HTTPException(status_code=401, detail="Invalid or missing ROS bridge token")


def require_fleet_operator_dep(
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
) -> None:
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=False)


def _check_agv_channel_auth(x_device_token: str | None, x_fleet_token: str | None, authorization: str | None) -> tuple[bool, int, str]:
    require_agv_tok = os.getenv("WRMS_FLEET_REQUIRE_AGV_TOKEN", "0").strip().lower() in ("1", "true", "yes")
    if require_agv_tok:
        return verify_device_token(x_device_token)
    expected = (os.getenv("WRMS_FLEET_API_TOKEN") or "").strip()
    if expected:
        candidate = (x_device_token or "").strip() or _extract_token(x_fleet_token, authorization)
        if not candidate or not hmac.compare_digest(expected.encode("utf-8"), candidate.encode("utf-8")):
            return False, 401, "Invalid or missing fleet AGV channel token"
    return True, 200, ""


class AgvTelemetryPayload(BaseModel):
    robot_id: str = "AGV_Ver2"
    state: str = "IDLE"
    station: str = ""
    target_station: str = ""
    x: float = 0.0
    y: float = 0.0
    voltage: float = 0.0
    battery_pct: float = 0.0
    ack_cmd_id: int = 0


class FleetCommandPayload(BaseModel):
    action: str = Field(min_length=1, max_length=32)
    station: str = ""
    force: bool = False


class SharedMapConfigPayload(BaseModel):
    enabled: bool | None = None
    clear: bool = False
    edge_id: str | None = None
    edge_blocked: bool | None = None
    block_center: bool | None = None


async def _push_agv_ws_command(cmd: dict[str, Any] | None) -> None:
    if not cmd:
        return
    await push_esp32_agv_command(cmd)
    if not _agv_ws_clients:
        return
    dead: list[WebSocket] = []
    payload = json.dumps({"type": "agv_command", **cmd})
    for ws in list(_agv_ws_clients):
        try:
            await ws.send_text(payload)
        except Exception:
            dead.append(ws)
    for ws in dead:
        _agv_ws_clients.discard(ws)


def _broadcast_fleet_updates(background_tasks: BackgroundTasks, nav_status=None, agv_cmd=None) -> None:
    if nav_status is not None:
        queue_broadcast(background_tasks, "NAVIGATION_STATUS_UPDATED", nav_status)
    if agv_cmd is not None:
        background_tasks.add_task(_push_agv_ws_command, agv_cmd)
    queue_broadcast(background_tasks, "FLEET_STATUS_UPDATED", fleet_coordinator.get_state())


@router.get("/state")
def get_fleet_state():
    return fleet_coordinator.get_state()


@router.get("/shared-map")
def get_shared_lidar_map():
    return fleet_coordinator.get_shared_map_state()


@router.post("/shared-map/config")
def configure_shared_lidar_map(
    data: SharedMapConfigPayload,
    background_tasks: BackgroundTasks,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=False)
    try:
        snap = fleet_coordinator.configure_shared_map(
            enabled=data.enabled,
            clear=data.clear,
            edge_id=data.edge_id,
            edge_blocked=data.edge_blocked,
            block_center=data.block_center,
        )
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    _broadcast_fleet_updates(background_tasks)
    return snap


@router.post("/agv/telemetry")
def post_agv_telemetry(
    data: AgvTelemetryPayload,
    background_tasks: BackgroundTasks,
    x_device_token: str | None = Header(default=None),
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    ok, err_code, err_msg = _check_agv_channel_auth(x_device_token, x_fleet_token, authorization)
    if not ok:
        raise HTTPException(status_code=err_code, detail=err_msg)
    reply, effects = fleet_coordinator.handle_agv_telemetry(data.model_dump())
    ops_changed, ops_retry_cmd = warehouse_ops.on_agv_telemetry()
    if ops_retry_cmd is not None and effects.get("agv_cmd") is None:
        effects["agv_cmd"] = ops_retry_cmd
    _broadcast_fleet_updates(
        background_tasks,
        nav_status=effects.get("nav_status"),
        agv_cmd=effects.get("agv_cmd"),
    )
    if ops_changed:
        queue_broadcast(background_tasks, "OPS_STATE_UPDATED", warehouse_ops.get_state())
    return reply


@router.get("/agv/command")
def claim_agv_command(
    x_device_token: str | None = Header(default=None),
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    ok, err_code, err_msg = _check_agv_channel_auth(x_device_token, x_fleet_token, authorization)
    if not ok:
        raise HTTPException(status_code=err_code, detail=err_msg)
    return {"command": fleet_coordinator.claim_agv_command()}


@router.post("/agv/command")
def send_agv_command(
    data: FleetCommandPayload,
    background_tasks: BackgroundTasks,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=bool(data.force))
    code, body = fleet_coordinator.dispatch_agv_command(
        data.action, station=data.station, force=data.force
    )
    if code >= 400:
        raise HTTPException(status_code=code, detail=body.get("message", "AGV command failed"))
    _broadcast_fleet_updates(
        background_tasks,
        nav_status=body.get("amr_nav_status"),
        agv_cmd=body.get("command"),
    )
    return body


@router.post("/amr/command")
def send_amr_command(
    data: FleetCommandPayload,
    background_tasks: BackgroundTasks,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=bool(data.force))
    code, body, nav_status = fleet_coordinator.dispatch_amr_command(
        data.action, station=data.station, force=data.force
    )
    if code >= 400:
        raise HTTPException(status_code=code, detail=body.get("message", "AMR command failed"))
    _broadcast_fleet_updates(background_tasks, nav_status=nav_status)
    return body


@router.post("/estop")
def trigger_fleet_estop(
    background_tasks: BackgroundTasks,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=False)
    body, nav_status = fleet_coordinator.engage_fleet_estop()
    _broadcast_fleet_updates(
        background_tasks,
        nav_status=nav_status,
        agv_cmd=body.get("agv_command"),
    )
    return body


@router.post("/estop/release")
def release_fleet_estop(
    background_tasks: BackgroundTasks,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=False)
    body = fleet_coordinator.release_fleet_estop()
    _broadcast_fleet_updates(background_tasks)
    return body


@ws_router.websocket("/ws/fleet/agv")
async def fleet_agv_websocket(websocket: WebSocket):
    ok, _code, msg = _check_agv_channel_auth(
        websocket.headers.get("x-device-token") or websocket.query_params.get("token"),
        websocket.headers.get("x-fleet-token"),
        websocket.headers.get("authorization"),
    )
    if not ok:
        await websocket.close(code=1008, reason=msg or "Unauthorized")
        return
    await websocket.accept()
    _agv_ws_clients.add(websocket)
    try:
        while True:
            text = await websocket.receive_text()
            try:
                msg = json.loads(text)
            except json.JSONDecodeError:
                await websocket.send_text(json.dumps({"type": "error", "message": "Invalid JSON"}))
                continue
            if not isinstance(msg, dict):
                await websocket.send_text(json.dumps({"type": "error", "message": "Telemetry payload must be a JSON object"}))
                continue
            reply, effects = fleet_coordinator.handle_agv_telemetry(msg)
            await websocket.send_text(json.dumps({"type": "telemetry_ack", **reply}))
            if effects.get("agv_cmd"):
                await _push_agv_ws_command(effects["agv_cmd"])
    except (WebSocketDisconnect, Exception):
        _agv_ws_clients.discard(websocket)
