from fastapi import APIRouter, BackgroundTasks, Depends, Header, HTTPException
from fastapi.responses import FileResponse
from sqlalchemy.orm import Session

from app.api.routes.fleet import (
    _require_fleet_operator_auth,
    _require_ros_bridge_auth,
    require_fleet_operator_dep,
)

from app.db.deps import get_db
from app.models.location import Location
from app.models.robot import Robot
from app.models.task import Task
from app.schemas.ros import (
    AmrHardwareControlRequest,
    NavBenchmarkRequest,
    NavigationGoal,
    NavigationPathPayload,
    NavigationStatusUpdate,
    RosMapPayload,
    RosPosePayload,
    RosScanPointsPayload,
    RosStatusPayload,
    AmrHardwareTelemetryPayload,
)
from app.services.fleet_coordinator import fleet_coordinator
from app.services.inventory import build_inventory_snapshot
from app.services.warehouse_ops import warehouse_ops
from app.services.nav_benchmark import (
    list_benchmark_reports,
    resolve_benchmark_artifact,
    save_benchmark_report,
)
from app.services.navigation import navigation_state
from app.services.realtime import queue_broadcast, queue_event
from app.services.ros_state import ros_state
from app.services.task_executor import task_executor
from app.api.routes.tasks import build_task_response, task_query


router = APIRouter(
    prefix="/ros",
    tags=["ROS bridge"],
)


def broadcast_status(background_tasks, status):
    queue_broadcast(
        background_tasks,
        "NAVIGATION_STATUS_UPDATED",
        status,
    )


@router.get("/state")
def get_ros_state():
    return ros_state.get_status()


@router.post("/state", dependencies=[Depends(_require_ros_bridge_auth)])
def update_ros_state(
    data: RosStatusPayload,
    background_tasks: BackgroundTasks,
):
    payload = data.model_dump()
    payload = ros_state.set_status(payload)
    nav_status = navigation_state.set_nav2_online(payload["nav2_online"])
    broadcast_status(background_tasks, nav_status)
    queue_broadcast(
        background_tasks,
        "SLAM_STATUS_UPDATED",
        payload,
    )
    fleet_effects = fleet_coordinator.on_amr_ros_update()
    if fleet_effects.get("fleet_active"):
        if fleet_effects.get("nav_status") is not None:
            broadcast_status(background_tasks, fleet_effects["nav_status"])
        if fleet_effects.get("agv_cmd") is not None:
            from app.api.routes.fleet import _push_agv_ws_command
            background_tasks.add_task(_push_agv_ws_command, fleet_effects["agv_cmd"])
        queue_broadcast(
            background_tasks,
            "FLEET_STATUS_UPDATED",
            fleet_coordinator.get_state(),
        )
    return payload


@router.get("/map")
def get_ros_map():
    return ros_state.get_map()


@router.post("/map", dependencies=[Depends(_require_ros_bridge_auth)])
def update_ros_map(
    data: RosMapPayload,
    background_tasks: BackgroundTasks,
):
    changed, payload = ros_state.set_map(data.model_dump())

    if changed:
        queue_broadcast(
            background_tasks,
            "SLAM_MAP_UPDATED",
            payload,
        )

    return payload


@router.get("/pose")
def get_ros_pose():
    return ros_state.get_pose()


@router.get("/scan-points")
def get_ros_scan_points():
    return ros_state.get_scan_points()


@router.post("/scan-points", dependencies=[Depends(_require_ros_bridge_auth)])
def update_ros_scan_points(
    data: RosScanPointsPayload,
    background_tasks: BackgroundTasks,
):
    payload = ros_state.set_scan_points(data.model_dump())
    queue_broadcast(
        background_tasks,
        "LIDAR_SCAN_UPDATED",
        payload,
    )
    if fleet_coordinator.ingest_lidar_scan_points(payload.get("points") or []):
        queue_broadcast(
            background_tasks,
            "FLEET_STATUS_UPDATED",
            fleet_coordinator.get_state(),
        )
    return payload


@router.post("/pose", dependencies=[Depends(_require_ros_bridge_auth)])
def update_ros_pose(
    data: RosPosePayload,
    background_tasks: BackgroundTasks,
):
    payload = ros_state.set_pose(data.model_dump())
    queue_broadcast(
        background_tasks,
        "ROBOT_POSE_UPDATED",
        payload,
    )
    fleet_effects = fleet_coordinator.on_amr_ros_update()
    if fleet_effects.get("fleet_active"):
        if fleet_effects.get("nav_status") is not None:
            broadcast_status(background_tasks, fleet_effects["nav_status"])
        if fleet_effects.get("agv_cmd") is not None:
            from app.api.routes.fleet import _push_agv_ws_command
            background_tasks.add_task(_push_agv_ws_command, fleet_effects["agv_cmd"])
        queue_broadcast(
            background_tasks,
            "FLEET_STATUS_UPDATED",
            fleet_coordinator.get_state(),
        )
    return payload


@router.get("/hardware-telemetry/{robot_id}")
def get_amr_hardware_telemetry(robot_id: int, source: str = "HARDWARE",
                               db: Session = Depends(get_db)):
    robot = db.get(Robot, robot_id)
    if robot is None or robot.robot_type != "AMR":
        raise HTTPException(404, "AMR robot not found")
    if source not in {"HARDWARE", "SIMULATION"}:
        raise HTTPException(422, "Invalid telemetry source")
    return ros_state.get_amr_telemetry(robot_id, source)


@router.post("/hardware-telemetry", dependencies=[Depends(_require_ros_bridge_auth)])
def update_amr_hardware_telemetry(data: AmrHardwareTelemetryPayload,
                                  background_tasks: BackgroundTasks,
                                  db: Session = Depends(get_db)):
    robot = db.get(Robot, data.robot_id)
    if robot is None or robot.robot_type != "AMR" or not robot.is_active:
        raise HTTPException(404, "Active AMR robot not found")
    payload = ros_state.set_amr_telemetry(data.model_dump())
    queue_broadcast(background_tasks, "AMR_HARDWARE_TELEMETRY_UPDATED", payload)
    return payload


@router.post("/hardware/control", dependencies=[Depends(require_fleet_operator_dep)])
def request_amr_hardware_control(
    data: AmrHardwareControlRequest,
):
    if fleet_coordinator.is_estop_active() and data.action != "ENGAGE_ESTOP":
        raise HTTPException(
            status_code=409,
            detail=(
                "Fleet E-STOP is latched; release fleet E-STOP via /api/fleet/estop/release "
                "before releasing AMR hardware E-STOP or clearing faults."
            ),
        )
    return ros_state.enqueue_hardware_command(data.model_dump())


@router.get("/hardware/command", dependencies=[Depends(_require_ros_bridge_auth)])
def claim_amr_hardware_command():
    return ros_state.claim_hardware_command()


@router.post("/navigation/goal", dependencies=[Depends(require_fleet_operator_dep)])
def create_navigation_goal(
    data: NavigationGoal,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    location_data = None
    planning_point = None
    if data.planning_point_id is not None:
        from app.api.routes.maps import find_map
        from app.services.planning import read_layer
        from app.services.map_session import map_session
        record = find_map(db, data.map_id)
        session = map_session.status()
        if not session.get("ready") or session.get("map_id") != record.id:
            raise HTTPException(409, "Viewed map is not the verified Nav2 map")
        layer = read_layer(db, record.id)
        if layer["revision"] != data.planning_revision:
            raise HTTPException(409, "Planning layer changed; reload the target")
        point = next((p for p in layer["objects"] if p["id"] == str(data.planning_point_id)), None)
        if not point or point["type"] not in {"HOME", "PICKUP", "DELIVERY", "CHARGING"}:
            raise HTTPException(422, "Choose a valid navigation point")
        planning_point = dict(id=point["id"], name=point["name"], map_id=record.id,
                              revision=layer["revision"])
    x, y, yaw = data.x, data.y, data.yaw
    if data.location_id is not None:
        location = db.get(Location, data.location_id)
        if location is None:
            raise HTTPException(status_code=404, detail="Location not found")
        if not location.is_active:
            raise HTTPException(status_code=409, detail="Location is inactive")
        x, y, yaw = location.x, location.y, location.yaw
        location_data = {
            "id": location.id,
            "code": location.code,
            "name": location.name,
        }

    if planning_point:
        x, y, yaw = point["x"], point["y"], point["yaw"]
    bridge = ros_state.get_status()
    if not bridge.get("bridge_online") or not bridge.get("nav2_online"):
        raise HTTPException(409, "ROS bridge or Nav2 is offline")
    try:
        status = navigation_state.create_goal(
            x,
            y,
            yaw,
            location_data,
            planning_point=planning_point,
        )
    except ValueError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error

    broadcast_status(background_tasks, status)
    queue_broadcast(
        background_tasks,
        "NAVIGATION_PATH_UPDATED",
        {"frame_id": "map", "poses": []},
    )
    return status


@router.post("/navigation/cancel")
def cancel_navigation(
    background_tasks: BackgroundTasks,
    force: bool = False,
    x_fleet_token: str | None = Header(default=None),
    authorization: str | None = Header(default=None),
):
    _require_fleet_operator_auth(x_fleet_token, authorization, require_admin=bool(force))
    try:
        status = navigation_state.create_cancel(force_clear=force)
    except ValueError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error

    broadcast_status(background_tasks, status)
    return status


@router.get("/navigation/status")
def get_navigation_status():
    return navigation_state.get_status()


@router.get("/navigation/path")
def get_navigation_path():
    return navigation_state.get_path()


@router.get("/navigation/command", dependencies=[Depends(_require_ros_bridge_auth)])
def get_navigation_command():
    return navigation_state.claim_pending()


@router.post("/navigation/command/{command_id}/status", dependencies=[Depends(_require_ros_bridge_auth)])
def update_navigation_status(
    command_id: int,
    data: NavigationStatusUpdate,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    if data.command_id != command_id:
        raise HTTPException(status_code=400, detail="Command id mismatch")

    try:
        status = navigation_state.set_status(
            command_id,
            data.model_dump(exclude={"command_id"}, exclude_none=True),
        )
    except KeyError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error

    broadcast_status(background_tasks, status)
    task_result = task_executor.handle_navigation_status(db, status)
    if task_result is not None:
        task, events = task_result
        for event in events:
            queue_event(background_tasks, event)
        row = db.execute(task_query().where(Task.id == task.id)).first()
        queue_broadcast(
            background_tasks,
            "TASK_UPDATED",
            build_task_response(row),
        )
        if task.status == "COMPLETED":
            queue_broadcast(
                background_tasks,
                "INVENTORY_UPDATED",
                build_inventory_snapshot(db),
            )
    if warehouse_ops.on_amr_nav_status(status):
        new_agv_cmd = warehouse_ops.pop_pending_ws_agv_cmd()
        if new_agv_cmd is not None:
            from app.api.routes.fleet import _push_agv_ws_command
            background_tasks.add_task(_push_agv_ws_command, new_agv_cmd)
        queue_broadcast(
            background_tasks,
            "OPS_STATE_UPDATED",
            warehouse_ops.get_state(),
        )
    if data.state in {"SUCCEEDED", "FAILED", "CANCELLED", "REJECTED"}:
        queue_broadcast(
            background_tasks,
            "NAVIGATION_PATH_UPDATED",
            {"frame_id": "map", "poses": []},
        )
    return status


@router.post("/navigation/path", dependencies=[Depends(_require_ros_bridge_auth)])
def update_navigation_path(
    data: NavigationPathPayload,
    background_tasks: BackgroundTasks,
):
    try:
        payload = navigation_state.set_path(
            data.command_id,
            data.model_dump(exclude={"command_id"}, exclude_none=True),
        )
    except KeyError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error

    queue_broadcast(
        background_tasks,
        "NAVIGATION_PATH_UPDATED",
        payload,
    )
    return payload


@router.post("/navigation/benchmark-report")
def create_navigation_benchmark_report(data: NavBenchmarkRequest):
    try:
        return save_benchmark_report(data.model_dump())
    except ValueError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error


@router.get("/navigation/benchmark-reports")
def get_navigation_benchmark_reports(limit: int = 12):
    clamped = max(1, min(int(limit), 50))
    return {"reports": list_benchmark_reports(limit=clamped)}


@router.get("/navigation/benchmark-reports/{run_id}/chart.png")
def get_navigation_benchmark_chart(run_id: str):
    try:
        path = resolve_benchmark_artifact(run_id, "benchmark_report.png")
    except ValueError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error
    except FileNotFoundError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error
    return FileResponse(path, media_type="image/png", filename=f"{run_id}.png")


@router.get("/navigation/benchmark-reports/{run_id}/arrivals.csv")
def get_navigation_benchmark_csv(run_id: str):
    try:
        path = resolve_benchmark_artifact(run_id, "arrivals.csv")
    except ValueError as error:
        raise HTTPException(status_code=400, detail=str(error)) from error
    except FileNotFoundError as error:
        raise HTTPException(status_code=404, detail=str(error)) from error
    return FileResponse(path, media_type="text/csv", filename=f"{run_id}_arrivals.csv")
