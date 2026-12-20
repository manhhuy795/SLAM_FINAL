"""REST routes for 1-Click Automated 2-Robot Collision Avoidance & Full Rotation Tests."""
from __future__ import annotations

import asyncio
from typing import Any

from fastapi import APIRouter, BackgroundTasks, Depends, HTTPException, Response
from pydantic import BaseModel, Field

from app.api.routes.fleet import _push_agv_ws_command, require_fleet_operator_dep
from app.services.fleet_coordinator import fleet_coordinator
from app.services.fleet_test_runner import FleetTestError, ScenarioId, fleet_test_runner
from app.services.realtime import manager, queue_broadcast
from app.services.warehouse_ops import warehouse_ops

router = APIRouter(prefix="/fleet/tests", tags=["Fleet Automated Tests"])


class StartFleetTestRequest(BaseModel):
    scenario: ScenarioId
    auto_confirm_ai: bool = True
    step_timeout_sec: float = Field(default=45.0, ge=5.0, le=180.0)


class StopFleetTestRequest(BaseModel):
    engage_estop: bool = True


def _make_threadsafe_dispatcher(loop: asyncio.AbstractEventLoop):
    def _dispatch(payload: dict[str, Any]) -> None:
        if loop.is_closed():
            return

        async def _coro():
            if payload.get("nav_status") is not None:
                await manager.broadcast("NAVIGATION_STATUS_UPDATED", payload["nav_status"])
            if payload.get("agv_cmd") is not None:
                await _push_agv_ws_command(payload["agv_cmd"])
            if payload.get("ops_update"):
                await manager.broadcast("OPS_STATE_UPDATED", warehouse_ops.get_state())
            await manager.broadcast("FLEET_STATUS_UPDATED", fleet_coordinator.get_state())
            if payload.get("test_update"):
                await manager.broadcast("FLEET_TEST_UPDATED", fleet_test_runner.get_state())

        coro = _coro()
        try:
            asyncio.run_coroutine_threadsafe(coro, loop)
        except RuntimeError:
            coro.close()

    return _dispatch


@router.get("/state")
def get_fleet_test_state():
    return fleet_test_runner.get_state()


@router.post("/start", dependencies=[Depends(require_fleet_operator_dep)])
async def start_fleet_test(
    data: StartFleetTestRequest,
    background_tasks: BackgroundTasks,
):
    loop = asyncio.get_running_loop()
    try:
        run = fleet_test_runner.start(
            scenario=data.scenario,
            auto_confirm_ai=data.auto_confirm_ai,
            step_timeout_sec=data.step_timeout_sec,
            dispatch_hook=_make_threadsafe_dispatcher(loop),
        )
    except FleetTestError as exc:
        raise HTTPException(status_code=exc.status_code, detail=str(exc)) from exc

    queue_broadcast(background_tasks, "FLEET_TEST_UPDATED", fleet_test_runner.get_state())
    return {"status": "started", "run": run, "state": fleet_test_runner.get_state()}


@router.post("/stop", dependencies=[Depends(require_fleet_operator_dep)])
def stop_fleet_test(
    data: StopFleetTestRequest,
    background_tasks: BackgroundTasks,
):
    res = fleet_test_runner.stop(engage_estop=data.engage_estop)
    queue_broadcast(background_tasks, "FLEET_TEST_UPDATED", fleet_test_runner.get_state())
    queue_broadcast(background_tasks, "FLEET_STATUS_UPDATED", fleet_coordinator.get_state())
    return res


@router.get("/reports/{run_id}/csv")
def download_fleet_test_csv(run_id: str):
    csv_text = fleet_test_runner.export_report_csv(run_id)
    if csv_text is None:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy báo cáo '{run_id}'.")
    return Response(
        content=csv_text,
        media_type="text/csv; charset=utf-8",
        headers={"Content-Disposition": f'attachment; filename="{run_id}.csv"'},
    )
