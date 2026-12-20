import logging
import os
import re
from contextlib import asynccontextmanager

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from sqlalchemy import inspect, text

from app.api.routes.robots import router as robots_router
from app.api.routes.agv import router as agv_router
from app.api.routes.commands import router as commands_router
from app.api.routes.locations import router as locations_router
from app.api.routes.products import router as products_router
from app.api.routes.tasks import router as tasks_router
from app.api.routes.alerts import router as alerts_router
from app.api.routes.history import router as history_router
from app.api.routes.operators import router as operators_router
from app.api.routes.ros import router as ros_router
from app.services.realtime import manager
from app.api.routes.maps import router as maps_router
from app.db.database import engine
from app.models.saved_map import SavedMap
from app.models.planning_layer import PlanningLayer
from app.models.agv_mission import AgvMission, AgvMissionCommand
from app.models.agv_cargo_evidence import AgvCargoEvidence
from app.models.agv_vision import AgvClassRackPolicy, AgvVisionJob, AgvVisionCapture
from app.models.agv_mission_config import AgvMissionConfig
from app.api.routes.planning import router as planning_router
from app.api.routes.cv import router as cv_router
from app.api.routes.inventory import router as inventory_router
from app.api.routes.fleet import (
    _require_fleet_operator_auth,
    _require_ros_bridge_auth,
    router as fleet_router,
    ws_router as fleet_ws_router,
)
from app.api.routes.agv_iot import router as agv_iot_router, ws_router as agv_iot_ws_router
from app.services.inventory import ensure_location_inventory_columns
from app.services.agv_iot_protocol import load_agv_env_defaults_at_startup


@asynccontextmanager
async def lifespan(app):
    load_agv_env_defaults_at_startup()
    ensure_location_inventory_columns(engine)
    SavedMap.__table__.create(bind=engine, checkfirst=True)
    PlanningLayer.__table__.create(bind=engine, checkfirst=True)
    AgvMission.__table__.create(bind=engine, checkfirst=True)
    AgvMissionCommand.__table__.create(bind=engine, checkfirst=True)
    AgvCargoEvidence.__table__.create(bind=engine, checkfirst=True)
    AgvClassRackPolicy.__table__.create(bind=engine, checkfirst=True)
    AgvVisionJob.__table__.create(bind=engine, checkfirst=True)
    AgvVisionCapture.__table__.create(bind=engine, checkfirst=True)
    inspector = inspect(engine)
    if inspector.has_table("robots"):
        AgvMissionConfig.__table__.create(bind=engine, checkfirst=True)
    if inspector.has_table("robot_status"):
        # Clear stale online flags persisted from a previous server run so UI never shows
        # phantom "Online" badges before live telemetry arrives in this session.
        with engine.begin() as conn:
            conn.execute(text("UPDATE robot_status SET online = 0"))
    if not os.getenv("WRMS_FLEET_API_TOKEN", "").strip():
        logging.getLogger("wrms.security").warning(
            "WRMS_FLEET_API_TOKEN is not set: write endpoints are running without token authentication "
            "(LAN dev mode). Set WRMS_FLEET_API_TOKEN before exposing on untrusted networks."
        )
    yield


app = FastAPI(
    lifespan=lifespan,
    title="WRMS API",
    description="Warehouse Robot Management System API",
    version="1.0.0",
)


_ALLOW_CLOUDFLARE_TUNNEL = os.getenv("WRMS_ALLOW_CLOUDFLARE_TUNNEL", "0").strip().lower() in (
    "1", "true", "yes",
)

# Device-authenticated routes (enforce their own X-Device-Token / HMAC / pairing code).
_DEVICE_AUTH_EXACT_PATHS = {
    "/api/devices/pair",
    "/api/camera/upload",
    "/api/telemetry",
    "/api/fleet/agv/telemetry",
}
_DEVICE_AUTH_PATTERNS = (
    re.compile(r"^/api/agv/[^/]+/telemetry$"),
)

# ROS 2 web_bridge routes (authenticated via X-Ros-Token / X-Fleet-Token / Bearer).
# Read-only UI polling routes (GET /api/ros/state, /map, /pose, /scan-points, etc.)
# stay readable for the dashboard even when WRMS_ROS_BRIDGE_TOKEN is configured.
_BRIDGE_AUTH_EXACT_METHODS = {
    ("GET", "/api/ros/hardware/command"),
    ("GET", "/api/ros/navigation/command"),
    ("GET", "/api/ros/real-maps/command"),
    ("GET", "/api/ros/map-session/command"),
    ("POST", "/api/ros/state"),
    ("POST", "/api/ros/map"),
    ("POST", "/api/ros/scan-points"),
    ("POST", "/api/ros/pose"),
    ("POST", "/api/ros/hardware-telemetry"),
    ("POST", "/api/ros/navigation/path"),
    ("POST", "/api/ros/map-session/status"),
}
_BRIDGE_AUTH_POST_PATTERNS = (
    re.compile(r"^/api/ros/navigation/command/\d+/status$"),
    re.compile(r"^/api/ros/real-maps/command/\d+/result$"),
)


def _is_bridge_auth_request(method: str, path: str) -> bool:
    if (method, path) in _BRIDGE_AUTH_EXACT_METHODS:
        return True
    if method == "POST" and any(p.match(path) for p in _BRIDGE_AUTH_POST_PATTERNS):
        return True
    return False


def _is_device_auth_path(path: str) -> bool:
    return path in _DEVICE_AUTH_EXACT_PATHS or any(p.match(path) for p in _DEVICE_AUTH_PATTERNS)


@app.middleware("http")
async def enforce_optional_api_auth(request: Request, call_next):
    """Unified pre-validation auth gate when WRMS_FLEET_API_TOKEN / WRMS_ROS_BRIDGE_TOKEN is set.

    Runs inside CORSMiddleware (added below so CORS stays outermost and handles OPTIONS preflight)
    and BEFORE FastAPI body parsing (so unauthorized requests receive 401 rather than 422).
    """
    method = request.method.upper()
    path = request.url.path
    if method != "OPTIONS" and path.startswith("/api/"):
        if _is_bridge_auth_request(method, path):
            try:
                _require_ros_bridge_auth(
                    x_ros_token=request.headers.get("x-ros-token"),
                    x_fleet_token=request.headers.get("x-fleet-token"),
                    authorization=request.headers.get("authorization"),
                )
            except HTTPException as exc:
                return JSONResponse(status_code=exc.status_code, content={"detail": exc.detail})
        elif method in ("POST", "PUT", "PATCH", "DELETE") and not _is_device_auth_path(path):
            try:
                _require_fleet_operator_auth(
                    request.headers.get("x-fleet-token"),
                    request.headers.get("authorization"),
                    require_admin=False,
                )
            except HTTPException as exc:
                return JSONResponse(status_code=exc.status_code, content={"detail": exc.detail})
    return await call_next(request)


app.add_middleware(
    CORSMiddleware,
    allow_origins=[
        "http://localhost:5173",
        "http://127.0.0.1:5173",
        *[origin.strip() for origin in os.getenv("WRMS_CORS_ORIGINS", "").split(",")
          if origin.strip()],
    ],
    allow_origin_regex=(
        r"^https://[a-zA-Z0-9-]+\.trycloudflare\.com$" if _ALLOW_CLOUDFLARE_TUNNEL else None
    ),
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/")
def root():
    return {
        "name": "WRMS API",
        "status": "running",
    }


@app.get("/api/health")
def health_check():
    return {
        "status": "ok",
    }


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await manager.connect(websocket)

    try:
        while True:
            await websocket.receive_text()
    except WebSocketDisconnect:
        manager.disconnect(websocket)
    except Exception:
        manager.disconnect(websocket)


app.include_router(
    commands_router,
    prefix="/api",
)

app.include_router(
    robots_router,
    prefix="/api",
)

app.include_router(
    locations_router,
    prefix="/api",
)

app.include_router(
    products_router,
    prefix="/api",
)

app.include_router(
    tasks_router,
    prefix="/api",
)

app.include_router(
    alerts_router,
    prefix="/api",
)

app.include_router(
    history_router,
    prefix="/api",
)

app.include_router(
    operators_router,
    prefix="/api",
)

app.include_router(
    ros_router,
    prefix="/api",
)

app.include_router(maps_router, prefix="/api")

from app.api.routes.real_maps import router as real_maps_router
app.include_router(real_maps_router, prefix="/api")

app.include_router(planning_router, prefix="/api")

from app.api.routes.map_session import router as map_session_router
app.include_router(map_session_router, prefix="/api")

app.include_router(agv_router, prefix="/api")
app.include_router(inventory_router, prefix="/api")
app.include_router(fleet_router, prefix="/api")
app.include_router(fleet_ws_router)
app.include_router(agv_iot_router)
app.include_router(agv_iot_ws_router)

from app.api.routes.vision_test import router as vision_test_router
from app.api.routes.ops import router as ops_router, agv_camera_router
from app.api.routes.phone_camera_agv import router as phone_camera_router, ws_router as phone_camera_ws_router
from app.api.routes.fleet_tests import router as fleet_tests_router
app.include_router(vision_test_router, prefix="/api")
app.include_router(cv_router, prefix="/api")
app.include_router(ops_router, prefix="/api")
app.include_router(agv_camera_router, prefix="/api")
app.include_router(fleet_tests_router, prefix="/api")
app.include_router(phone_camera_router)
app.include_router(phone_camera_ws_router)
