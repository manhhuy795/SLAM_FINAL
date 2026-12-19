"""Native F:/AGV_IoT ESP32-S3 protocol routes (WS /ws/agv + HTTP POST /api/telemetry).

Bridges real ESP32-S3 AGV_Ver2 hardware directly into SLAM_KLTN_FINAL backend:
  - Authenticates X-Device-Token + HMAC-SHA256-HEX32 + Anti-Replay (boot_id, seq)
  - Feeds FleetCoordinator (4-layer AMR <-> AGV collision avoidance)
  - Syncs AgvRuntime + RobotStatus for LINE-01 (Telemetry, Diagnostics, WarehouseMap)
  - Signs every downlink command packet with HMAC-SHA256-HEX32 (`cmd_sig`)
"""

from __future__ import annotations

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from fastapi import APIRouter, BackgroundTasks, Header, HTTPException, Request, WebSocket, WebSocketDisconnect
from sqlalchemy import select

from app.api.routes.robots import build_robot_response
from app.db.database import SessionLocal
from app.models.robot import Robot
from app.models.robot_status import RobotStatus
from app.services.agv_iot_protocol import (
    ACTIVE_MAP_HASH,
    ACTIVE_MAP_ID,
    build_esp32_command_packet,
    get_agv_device_token,
    get_agv_hmac_secret,
    get_agv_robot_code,
    is_agv_auth_required,
    normalize_esp32_telemetry,
    parse_ws_telemetry_frame,
    replay_guard,
    verify_device_token,
    verify_payload_hmac,
)
from app.services.agv_runtime import agv_runtime, status_from_firmware
from app.services.fleet_coordinator import fleet_coordinator
from app.services.realtime import manager, queue_broadcast


router = APIRouter(tags=["AGV_IoT ESP32 Bridge"])
ws_router = APIRouter(tags=["AGV_IoT ESP32 WebSocket"])

_esp32_ws_clients: set[WebSocket] = set()
_db_sync_lock = threading.Lock()
_db_last_sync: Dict[str, Tuple[float, str]] = {}
DB_SYNC_INTERVAL_SEC = 1.0


def _commands_enabled() -> bool:
    return os.getenv("WRMS_AGV_ENABLE_COMMANDS") == "1"


def esp32_ws_client_count() -> int:
    return len(_esp32_ws_clients)


async def push_esp32_agv_command(cmd: Optional[Dict[str, Any]]) -> int:
    """Sign and push an AGV command immediately to all connected ESP32 /ws/agv clients."""
    if not cmd or not _esp32_ws_clients:
        return 0

    cmd_id = int(cmd.get("cmd_id") or cmd.get("id") or 0)
    cmd_str = cmd.get("cmd")
    if cmd_id <= 0 or not cmd_str:
        return 0

    packet = build_esp32_command_packet(
        cmd_id=cmd_id,
        cmd=str(cmd_str),
        route=str(cmd.get("route") or ""),
        route_legs=cmd.get("route_legs") if isinstance(cmd.get("route_legs"), list) else None,
        packet_type="command",
    )
    payload_text = json.dumps(packet, separators=(",", ":"))

    sent = 0
    dead: List[WebSocket] = []
    for ws in list(_esp32_ws_clients):
        try:
            await ws.send_text(payload_text)
            sent += 1
        except Exception:
            dead.append(ws)
    for ws in dead:
        _esp32_ws_clients.discard(ws)
    return sent


def _sync_line_robot_db(robot_code: str, runtime_payload: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Throttled DB update of RobotStatus for LINE-01 so robot list & map stay live."""
    mapped_state = status_from_firmware(str(runtime_payload.get("state") or "IDLE"))
    now = time.monotonic()
    with _db_sync_lock:
        prev = _db_last_sync.get(robot_code)
        if prev is not None and prev[1] == mapped_state and (now - prev[0]) < DB_SYNC_INTERVAL_SEC:
            return None
        _db_last_sync[robot_code] = (now, mapped_state)

    db = SessionLocal()
    try:
        robot = db.scalar(select(Robot).where(Robot.robot_code == robot_code))
        if robot is None or robot.robot_type != "LINE":
            return None
        status = db.get(RobotStatus, robot.id)
        if status is None:
            status = RobotStatus(robot_id=robot.id, online=True, state=mapped_state)
            db.add(status)
        status.online = True
        status.state = mapped_state
        status.x = runtime_payload["x"]
        status.y = runtime_payload["y"]
        status.yaw = runtime_payload["yaw"]
        if runtime_payload.get("voltage", 0.0) > 0.0:
            status.voltage = runtime_payload["voltage"]
            status.battery_percent = runtime_payload["battery_pct"]
        db.commit()
        db.refresh(status)
        return build_robot_response(robot, status)
    except Exception:
        db.rollback()
        return None
    finally:
        db.close()


def _select_pending_command(
    fleet_reply: Dict[str, Any],
    runtime_reply: Dict[str, Any],
) -> Tuple[int, Optional[str], str, List[Dict[str, Any]]]:
    """Choose the next pending command (FleetCoordinator safety/dispatch takes priority)."""
    fleet_cmd = fleet_reply.get("pending_command")
    if isinstance(fleet_cmd, dict) and fleet_cmd.get("cmd") and int(fleet_cmd.get("cmd_id") or 0) > 0:
        return (
            int(fleet_cmd["cmd_id"]),
            str(fleet_cmd["cmd"]),
            str(fleet_cmd.get("route") or ""),
            fleet_cmd.get("route_legs") if isinstance(fleet_cmd.get("route_legs"), list) else [],
        )
    rt_cmd = runtime_reply.get("cmd")
    rt_id = int(runtime_reply.get("cmd_id") or 0)
    if rt_cmd and rt_id > 0:
        return rt_id, str(rt_cmd), "", []
    return 0, None, "", []


def _ingest_esp32_telemetry(
    body_json: Dict[str, Any],
) -> Tuple[Dict[str, Any], Dict[str, Any], List[Tuple[str, Any]]]:
    """Ingest ESP32 telemetry into FleetCoordinator + AgvRuntime + DB and build signed reply."""
    fleet_payload, runtime_payload = normalize_esp32_telemetry(body_json)
    robot_code = get_agv_robot_code()

    fleet_reply, effects = fleet_coordinator.handle_agv_telemetry(fleet_payload)
    runtime_reply = agv_runtime.ingest(robot_code, runtime_payload)
    robot_response = _sync_line_robot_db(robot_code, runtime_payload)

    cmd_id, cmd_str, route_str, route_legs = _select_pending_command(fleet_reply, runtime_reply)
    ack_packet = build_esp32_command_packet(
        cmd_id=cmd_id,
        cmd=cmd_str,
        route=route_str,
        route_legs=route_legs,
        packet_type="telemetry_ack",
    )
    ack_packet["code"] = 200
    ack_packet["robot_id"] = fleet_reply.get("robot_id", "AGV_Ver2")
    ack_packet["peer_amr"] = fleet_reply.get("peer_amr")

    broadcasts: List[Tuple[str, Any]] = []
    if effects.get("nav_status") is not None:
        broadcasts.append(("NAVIGATION_STATUS_UPDATED", effects["nav_status"]))
    if robot_response is not None:
        broadcasts.append(("ROBOT_STATUS_UPDATED", robot_response))
    broadcasts.append(("AGV_TELEMETRY_UPDATED", agv_runtime.get(robot_code, _commands_enabled())))
    broadcasts.append(("FLEET_STATUS_UPDATED", fleet_coordinator.get_state()))

    from app.services.warehouse_ops import warehouse_ops
    ops_changed, ops_retry_cmd = warehouse_ops.on_agv_telemetry()
    if ops_retry_cmd is not None and effects.get("agv_cmd") is None:
        effects["agv_cmd"] = ops_retry_cmd
    if ops_changed:
        broadcasts.append(("OPS_STATE_UPDATED", warehouse_ops.get_state()))

    return ack_packet, effects, broadcasts


@router.get("/api/agv-iot/status")
def get_agv_iot_status():
    return {
        "protocol_version": 1,
        "ws_path": "/ws/agv",
        "http_fallback_path": "/api/telemetry",
        "esp32_ws_clients": esp32_ws_client_count(),
        "robot_code": get_agv_robot_code(),
        "active_map_id": ACTIVE_MAP_ID,
        "active_map_hash": ACTIVE_MAP_HASH,
        "auth_required": is_agv_auth_required(),
        "device_token_configured": bool(get_agv_device_token()),
        "hmac_secret_configured": bool(get_agv_hmac_secret()),
    }


@router.post("/api/telemetry")
async def ingest_esp32_http_telemetry(
    request: Request,
    background_tasks: BackgroundTasks,
    x_device_token: Optional[str] = Header(default=None, alias="X-Device-Token"),
    x_payload_signature: Optional[str] = Header(default=None, alias="X-Payload-Signature"),
):
    ok_tok, code_tok, msg_tok = verify_device_token(x_device_token)
    if not ok_tok:
        raise HTTPException(status_code=code_tok, detail=msg_tok)

    raw_bytes = await request.body()
    ok_sig, code_sig, msg_sig = verify_payload_hmac(raw_bytes, x_payload_signature)
    if not ok_sig:
        raise HTTPException(status_code=code_sig, detail=msg_sig)

    try:
        body_json = json.loads(raw_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise HTTPException(status_code=400, detail="Invalid JSON payload") from exc
    if not isinstance(body_json, dict):
        raise HTTPException(status_code=400, detail="Telemetry payload must be a JSON object")

    device_id = str(body_json.get("robot_id") or "AGV_Ver2")
    ok_rep, msg_rep = replay_guard.verify(device_id, body_json.get("boot_id"), body_json.get("seq"))
    if not ok_rep:
        raise HTTPException(status_code=401, detail=msg_rep)

    ack_packet, effects, broadcasts = _ingest_esp32_telemetry(body_json)
    if effects.get("agv_cmd") is not None:
        background_tasks.add_task(push_esp32_agv_command, effects["agv_cmd"])
    for event_type, data in broadcasts:
        queue_broadcast(background_tasks, event_type, data)
    return ack_packet


@ws_router.websocket("/ws/agv")
async def esp32_agv_websocket(websocket: WebSocket):
    token = websocket.headers.get("x-device-token")
    ok_tok, code_tok, msg_tok = verify_device_token(token)
    if not ok_tok:
        await websocket.close(code=1008, reason=msg_tok[:120])
        return

    await websocket.accept()
    _esp32_ws_clients.add(websocket)
    try:
        while True:
            text = await websocket.receive_text()
            sig_hex, raw_json_str = parse_ws_telemetry_frame(text)
            ok_sig, code_sig, msg_sig = verify_payload_hmac(raw_json_str.encode("utf-8"), sig_hex)
            if not ok_sig:
                await websocket.send_text(json.dumps({
                    "type": "error",
                    "code": code_sig,
                    "message": msg_sig,
                }, separators=(",", ":")))
                continue

            try:
                body_json = json.loads(raw_json_str)
            except json.JSONDecodeError:
                await websocket.send_text(json.dumps({
                    "type": "error",
                    "code": 400,
                    "message": "Invalid JSON telemetry payload",
                }, separators=(",", ":")))
                continue

            if not isinstance(body_json, dict):
                await websocket.send_text(json.dumps({
                    "type": "error",
                    "code": 400,
                    "message": "Telemetry payload must be a JSON object",
                }, separators=(",", ":")))
                continue

            device_id = str(body_json.get("robot_id") or "AGV_Ver2")
            ok_rep, msg_rep = replay_guard.verify(device_id, body_json.get("boot_id"), body_json.get("seq"))
            if not ok_rep:
                await websocket.send_text(json.dumps({
                    "type": "error",
                    "code": 401,
                    "message": msg_rep,
                }, separators=(",", ":")))
                continue

            ack_packet, effects, broadcasts = _ingest_esp32_telemetry(body_json)
            await websocket.send_text(json.dumps(ack_packet, separators=(",", ":")))

            if effects.get("agv_cmd") is not None:
                await push_esp32_agv_command(effects["agv_cmd"])

            for event_type, data in broadcasts:
                await manager.broadcast(event_type, data)
    except (WebSocketDisconnect, Exception):
        _esp32_ws_clients.discard(websocket)
