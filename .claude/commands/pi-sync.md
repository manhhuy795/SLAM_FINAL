Validate all local Raspberry Pi 5 / ROS 2 changes on Windows and output ready-to-paste sync & launch commands for the user (never SSH or control hardware directly without approval):

1. Validate YAML syntax and LF (`\n`, zero `\r\n`) line endings on `pi_bringup/*.sh`, `pi_bringup/*.py`, `pi_bringup/*.yaml`, and `ros2_ws/src/amr_hardware/config/hardware.yaml`.
2. Run `py_compile` on modified Python files in `pi_bringup/` and `ros2_ws/src/`.
3. Run relevant ROS 2 unit tests on Windows (`amr_hardware/test/test_core.py`, `web_bridge/test/test_hardware_telemetry.py`).
4. Output exact copy-paste commands in Vietnamese for:
   - **Windows PowerShell (`scp`)** to `huy@192.168.1.192:~/SLAM_KLTN_FINAL/...` (only the modified files).
   - **Raspberry Pi 5 SSH**: include `colcon build --packages-select <pkg>` ONLY if files under `ros2_ws/src/<pkg>` changed, followed by `./start_robot.sh http://192.168.1.111:8000` — or, when `amr-robot.service` is enabled, `sudo systemctl restart amr-robot.service` (never both at once). Prefix ROS CLI checks with `ROS_DOMAIN_ID=0`.
   - Remind the user: `LEFT/RIGHT_OVERSPEED` and `LEFT/RIGHT_WHEEL_STALL` are ackable via `FAULT_ACK` once the updated firmware is flashed; only `LEFT/RIGHT_ENCODER_SIGN` or `REVERSAL_NOT_STOPPED` require power-cycling ESP32-S3 before `Release E-STOP`.
