# SLAM_KLTN_FINAL — Claude Code Guide

Self-contained AMR-01 (Raspberry Pi 5 `huy@192.168.1.191` + ROS2 Jazzy + LDLiDAR LD14 + ESP32-S3) + WMS FastAPI (`http://192.168.1.111:8000`) + React Vite (`:5173`) + 4-layer Multi-Robot Fleet Coordinator (`AMR-01 <-> AGV_Ver2`).

## Repo Map (Go directly to target — do NOT scan whole repo)
- `pi_bringup/`: Real robot bringup & configs (`start_robot.sh`, `scan_fix.py`, `flight_recorder.py`, `nav2_real.yaml`, `slam_real.yaml`, `slam_localization.yaml`, `save_arena_map.sh`, optional `slip_aware_odom.py` + `ekf.yaml` via `USE_EKF=1`, `relocalization_monitor.py` via `AUTO_RELOC=1`, tests in `pi_bringup/test/`).
- `ros2_ws/src/`:
  - `amr_hardware/`: ESP32-S3 UART driver (`amr_hardware/node.py`, `kinematics.py`, `protocol.py`, `config/hardware.yaml`, `test/test_core.py`).
  - `web_bridge/`: Non-blocking ROS2 <-> FastAPI HTTP bridge (`web_bridge/web_bridge_node.py`, `hardware_telemetry.py`).
  - `amr_exploration/`: Autonomous frontier exploration (`frontier_explorer_node.py`, `config/explorer_robot.yaml`).
- `logs/`: 5 Hz black-box telemetry JSONL logs (`flight_YYYYMMDD_HHMMSS.jsonl` — analyze via Python or `/analyze-flight`, NEVER raw `Read`).
- `firmware/`: ESP32-S3 motor/encoder/IMU firmware (edits require user approval via `ask` permission; key refs: `src/control.cpp`, `src/firmware_state.h`, `include/wheel_control.h`).
- `web/backend/app/`: FastAPI routes (`api/routes/ros.py`, `fleet.py`, `cv.py`, `tasks.py`) & services (`services/fleet_coordinator.py`, `ros_state.py`, `navigation.py`, `cv_recognition.py`).
- `web/src/features/`: React UI (`robots/amr/NavigationPanel.jsx`, `robots/shared/FleetCoordinationPanel.jsx`, `map/WarehouseMap.jsx`).
- `cv_recognizer/`: Modular Hybrid Open-Set CV Ver3 (`slam_cv_recognizer.py`, `cv_classifier.py`, `cv_open_set.py`).

## Commands (Windows PowerShell — use `;` instead of `&&`, use `npm.cmd`)
- ROS2 `amr_hardware` unit tests on Windows (with `sensor_msgs` stub):
  `py -3.11 -c "import sys,types,pytest; sm=types.ModuleType('sensor_msgs'); smm=types.ModuleType('sensor_msgs.msg'); smm.Imu=type('Imu',(),{}); sys.modules.update({'sensor_msgs':sm,'sensor_msgs.msg':smm}); sys.path[:0]=['F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware','F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/test']; raise SystemExit(pytest.main(['-q','F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/test']))"`
- Backend core regression:
  `Set-Location F:\SLAM_KLTN_FINAL\web\backend; py -3.11 -m pytest tests/test_fleet_coordinator.py tests/test_wms_closed_loop.py tests/test_robot_dispatch.py tests/test_ros_state.py tests/test_smoke.py -q --tb=short`
- Frontend unit tests & build:
  `Set-Location F:\SLAM_KLTN_FINAL\web; node --test (Get-ChildItem src -Recurse -Filter *.test.js | ForEach-Object FullName); npm.cmd run build`
- Slash commands available in Claude Code:
  - `/analyze-flight [log_file]`: Diagnose `logs/flight_*.jsonl` events, Nav2 velocity pipeline, LiDAR clearance & ESP32 envelope margins.
  - `/pi-sync`: Validate YAML/LF/tests locally and output exact `scp` + Pi 5 `colcon build` + `start_robot.sh` commands.

## Token-Saving Discipline
1. Always `Grep` for exact symbols/routes before `Read`.
2. For files > 300 lines, always use `Read` with `offset` + `limit` (100–200 lines max).
3. Analyze `logs/flight_*.jsonl` via Python scripts (`json.loads` filtering `type != 'tick'` or specific `t` windows), never full-file `Read`.
4. Run only targeted test file(s) with `-q --tb=short`.

## Safety Rules
- **NEVER** modify `firmware/` or ESP32 NVS/PID parameters (`CFG` writes) without explicit user approval.
- **NEVER** `git push`, merge to `main`, deploy, or execute live SSH/hardware commands on physical robots without approval (provide commands for user to run).
- **ALWAYS** keep LF (`\n`, no `\r\n`) line endings in `pi_bringup/*.sh`, `*.py`, `*.yaml`. `.gitattributes` enforces LF repo-wide (CRLF only for `*.ps1`/`*.bat`/`*.cmd`).
- **Pi runtime:** systemd `amr-robot.service` autostarts `start_robot.sh` (config in git-ignored `pi_bringup/backend.env`). Never launch `./start_robot.sh` by hand while the service is active (stop it first). The service uses `ROS_DOMAIN_ID=0` while SSH shells export `76`: prefix `ros2` CLI checks with `ROS_DOMAIN_ID=0`.
- **NEVER** read or print `.env` / `wifi_secrets.h` credentials.
