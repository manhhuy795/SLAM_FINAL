"""Real-robot (Pi slam_toolbox) map management + per-map stations.

Commands are queued for web_bridge (GET /ros/real-maps/command) which executes them
on the Pi and reports back (POST /ros/real-maps/command/{id}/result). web_bridge
re-checks every safety condition; the checks here only give fast feedback.
"""
from fastapi import APIRouter, BackgroundTasks, Depends, HTTPException

from app.api.routes.fleet import _require_ros_bridge_auth, require_fleet_operator_dep

from app.schemas.real_maps import (
    RealMapCommandResult,
    RealMapInitialPoseRequest,
    RealMapLoadRequest,
    RealMapSaveRequest,
    StationPayload,
)
from app.services.navigation import navigation_state
from app.services.real_map_stations import StationError, map_station_store
from app.services.realtime import queue_broadcast
from app.services.ros_state import ros_state

router = APIRouter(prefix="/ros/real-maps", tags=["Real robot maps"])

ACTIVE_NAV_STATES = {"SENDING", "NAVIGATING"}


def _station_error(error: StationError):
    return HTTPException(status_code=error.status, detail=str(error))


def real_map_status():
    status = ros_state.get_status()
    available = status.get("available_maps") or []
    counts = map_station_store.counts(extra_names=[m["name"] for m in available])
    return {
        "bridge_online": bool(status.get("bridge_online")),
        "supported": status.get("slam_mode") is not None,
        "active_map_name": status.get("active_map_name"),
        "slam_mode": status.get("slam_mode"),
        "map_operation": status.get("map_operation"),
        "available_maps": [dict(m, station_count=counts.get(m["name"], 0)) for m in available],
        "station_counts": counts,
        "last_command": ros_state.get_map_command(),
    }


def _require_bridge(required_mode: str):
    status = ros_state.get_status()
    if not status.get("bridge_online") or status.get("slam_mode") is None:
        raise HTTPException(409, "Real-robot web_bridge (HARDWARE) is offline")
    if status.get("map_operation"):
        raise HTTPException(409, "Map operation %s already running" % status["map_operation"])
    if status["slam_mode"] != required_mode:
        raise HTTPException(409, "Needs SLAM_MODE=%s (robot is in %s); restart start_robot.sh"
                            % (required_mode, status["slam_mode"]))
    if navigation_state.get_status().get("state") in ACTIVE_NAV_STATES:
        raise HTTPException(409, "Navigation is active; cancel it first")
    return status


def _enqueue(background_tasks, command):
    try:
        queued = ros_state.enqueue_map_command(command)
    except ValueError as error:
        raise HTTPException(409, str(error)) from error
    queue_broadcast(background_tasks, "REAL_MAP_COMMAND_UPDATED", queued)
    return queued


@router.get("")
def get_real_maps():
    return real_map_status()


@router.post("/save", status_code=202, dependencies=[Depends(require_fleet_operator_dep)])
def save_real_map(data: RealMapSaveRequest, background_tasks: BackgroundTasks):
    _require_bridge("mapping")
    return _enqueue(background_tasks, {"command": "SAVE_SLAM_MAP", **data.model_dump()})


@router.post("/load", status_code=202, dependencies=[Depends(require_fleet_operator_dep)])
def load_real_map(data: RealMapLoadRequest, background_tasks: BackgroundTasks):
    status = _require_bridge("localization")
    names = {m["name"] for m in status.get("available_maps") or []}
    if data.map_name not in names:
        raise HTTPException(404, "Map %s not found on the robot" % data.map_name)
    return _enqueue(background_tasks, {"command": "LOAD_SLAM_MAP", **data.model_dump()})


@router.post("/initial-pose", status_code=202, dependencies=[Depends(require_fleet_operator_dep)])
def set_real_initial_pose(data: RealMapInitialPoseRequest, background_tasks: BackgroundTasks):
    _require_bridge("localization")
    return _enqueue(background_tasks, {"command": "SET_INITIAL_POSE",
                                       "initial_pose": data.model_dump()})


@router.get("/command", dependencies=[Depends(_require_ros_bridge_auth)])
def claim_real_map_command():
    """Polled by web_bridge on the Pi."""
    return ros_state.claim_map_command()


@router.post("/command/{command_id}/result", dependencies=[Depends(_require_ros_bridge_auth)])
def report_real_map_command(command_id: int, data: RealMapCommandResult,
                            background_tasks: BackgroundTasks):
    if data.id != command_id:
        raise HTTPException(400, "Command id mismatch")
    try:
        result = ros_state.set_map_command_result(command_id, data.model_dump())
    except KeyError as error:
        raise HTTPException(404, str(error)) from error
    queue_broadcast(background_tasks, "REAL_MAP_COMMAND_UPDATED", result)
    return result


@router.get("/{map_name}/stations")
def list_map_stations(map_name: str):
    try:
        return {"map_name": map_name, "stations": map_station_store.list(map_name)}
    except StationError as error:
        raise _station_error(error) from error


def _stations_changed(background_tasks, map_name):
    queue_broadcast(background_tasks, "REAL_MAP_STATIONS_UPDATED",
                    {"map_name": map_name, "stations": map_station_store.list(map_name)})


@router.post("/{map_name}/stations", status_code=201, dependencies=[Depends(require_fleet_operator_dep)])
def create_map_station(map_name: str, data: StationPayload, background_tasks: BackgroundTasks):
    try:
        station = map_station_store.create(map_name, data.model_dump())
    except StationError as error:
        raise _station_error(error) from error
    _stations_changed(background_tasks, map_name)
    return station


@router.put("/{map_name}/stations/{station_id}", dependencies=[Depends(require_fleet_operator_dep)])
def update_map_station(map_name: str, station_id: str, data: StationPayload,
                       background_tasks: BackgroundTasks):
    try:
        station = map_station_store.update(map_name, station_id, data.model_dump())
    except StationError as error:
        raise _station_error(error) from error
    _stations_changed(background_tasks, map_name)
    return station


@router.delete("/{map_name}/stations/{station_id}", dependencies=[Depends(require_fleet_operator_dep)])
def delete_map_station(map_name: str, station_id: str, background_tasks: BackgroundTasks):
    try:
        station = map_station_store.delete(map_name, station_id)
    except StationError as error:
        raise _station_error(error) from error
    _stations_changed(background_tasks, map_name)
    return station
