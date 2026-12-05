---
paths:
  - "web/backend/app/services/inventory.py"
  - "web/backend/app/services/task_executor.py"
  - "web/backend/app/api/routes/inventory.py"
  - "web/backend/app/api/routes/tasks.py"
  - "web/backend/app/api/routes/cv.py"
  - "web/backend/tests/test_wms_closed_loop.py"
  - "web/backend/tests/test_robot_dispatch.py"
---

# Closed-Loop WMS & Shelf Inventory Rules

- Preserve safe SQLite schema migration (`ensure_location_inventory_columns` for `stock_qty` and `capacity` in `web/backend/data/wrms.db`); never drop/recreate tables destructively.
- Canonical arena stations: `HOME`, `PICKUP`, `DE_DO_1`, `DE_DO_2`, `DE_DO_3`. Canonical products: `PRD-CYL` (`cylinder`), `PRD-BOX` (`rectangular_box`), `PRD-TRI` (`triangular_prism`).
- Preserve the closed-loop flow: `POST /api/cv/dispatch` -> creates WMS task -> dispatches Nav2 goal (or queues `WAITING` if Nav2 offline) -> on `SUCCEEDED`, auto-marks task `COMPLETED`, increments destination shelf `stock_qty += 1`, and broadcasts realtime update.
- Verify changes with: `py -3.11 -m pytest tests/test_wms_closed_loop.py tests/test_robot_dispatch.py -q --tb=short`.
