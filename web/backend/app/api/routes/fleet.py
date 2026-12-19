import json
from typing import Any

from fastapi import APIRouter, BackgroundTasks, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field

from app.api.routes.agv_iot import push_esp32_agv_command
from app.services.fleet_coordinator import fleet_coordinator
from app.services.realtime import queue_broadcast
from app.services.warehouse_ops import warehouse_ops


router = APIRouter(prefix="/fleet", tags=["Fleet Coordination"])
ws_router = APIRouter(tags=["Fleet WebSocket"])

_agv_ws_clients: set[WebSocket] = set()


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


@router.post("/agv/telemetry")
def post_agv_telemetry(data: AgvTelemetryPayload, background_tasks: BackgroundTasks):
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
def claim_agv_command():
    return {"command": fleet_coordinator.claim_agv_command()}


@router.post("/agv/command")
def send_agv_command(data: FleetCommandPayload, background_tasks: BackgroundTasks):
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
def send_amr_command(data: FleetCommandPayload, background_tasks: BackgroundTasks):
    code, body, nav_status = fleet_coordinator.dispatch_amr_command(
        data.action, station=data.station, force=data.force
    )
    if code >= 400:
        raise HTTPException(status_code=code, detail=body.get("message", "AMR command failed"))
    _broadcast_fleet_updates(background_tasks, nav_status=nav_status)
    return body


@router.post("/estop")
def trigger_fleet_estop(background_tasks: BackgroundTasks):
    body, nav_status = fleet_coordinator.engage_fleet_estop()
    _broadcast_fleet_updates(
        background_tasks,
        nav_status=nav_status,
        agv_cmd=body.get("agv_command"),
    )
    return body


@ws_router.websocket("/ws/fleet/agv")
async def fleet_agv_websocket(websocket: WebSocket):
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
            reply, effects = fleet_coordinator.handle_agv_telemetry(msg)
            await websocket.send_text(json.dumps({"type": "telemetry_ack", **reply}))
            if effects.get("agv_cmd"):
                await _push_agv_ws_command(effects["agv_cmd"])
    except (WebSocketDisconnect, Exception):
        _agv_ws_clients.discard(websocket)
