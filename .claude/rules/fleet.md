---
paths:
  - "web/backend/app/services/fleet_coordinator.py"
  - "web/backend/app/api/routes/fleet.py"
  - "web/backend/tests/test_fleet_coordinator.py"
  - "web/src/features/robots/shared/FleetCoordinationPanel.jsx"
---

# Fleet Coordination Rules (AMR-01 <-> AGV_Ver2 on :8000)

- 4-layer collision avoidance runs natively inside `web/backend/app/services/fleet_coordinator.py` (singleton `fleet_coordinator`).
- AGV_Ver2 connects via `POST /api/fleet/agv/telemetry` + `GET /api/fleet/agv/command` or `WS /ws/fleet/agv`.
- Standalone isolation: `on_amr_ros_update()` must short-circuit (`fleet_active: False`) when `AGV_Ver2` is offline.
- Validated thresholds (do not loosen without test updates):
  - `PROXIMITY_YIELD_M = 0.46`, `PROXIMITY_CRITICAL_M = 0.40`, `PROXIMITY_RESUME_M = 0.54`
  - `PROXIMITY_AGV_STOP_M = 0.40`, `PROXIMITY_AGV_IMMEDIATE_STOP_M = 0.36`
  - `CLOSING_WINDOW_SEC = 0.35`, `CLOSING_SPEED_THRESHOLD_MPS = 0.05`
  - `CENTER_MUTEX_RADIUS_M = 0.35`, `RESUME_MIN_OBSTACLE_M = 0.17`, `WATCHDOG_TIMEOUT_SEC = 5.0`
- Deadlock-prevention invariants (must preserve):
  1. `amr["in_center"]` is `False` while `yielding_for_agv` is `True`.
  2. AGV currently at `CENTER` leaving to another station (`exiting_center`) is never blocked by `CENTER` mutex.
- Verify changes with: `py -3.11 -m pytest tests/test_fleet_coordinator.py -q --tb=short`.
