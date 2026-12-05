Validate all local Raspberry Pi 5 / ROS 2 changes on Windows and output ready-to-paste sync & launch commands for the user (never SSH or control hardware directly without approval):

1. Validate YAML syntax and LF (`\n`, zero `\r\n`) line endings on `pi_bringup/*.sh`, `pi_bringup/*.py`, `pi_bringup/*.yaml`, and `ros2_ws/src/amr_hardware/config/hardware.yaml`.
2. Run `py_compile` on modified Python files in `pi_bringup/` and `ros2_ws/src/`.
3. Run relevant ROS 2 unit tests on Windows (`amr_hardware/test/test_core.py`, `web_bridge/test/test_hardware_telemetry.py`).
4. Output exact copy-paste commands in Vietnamese for:
   - **Windows PowerShell (`scp`)** to `huy@192.168.1.191:~/SLAM_KLTN_FINAL/...` (only the modified files).
   - **Raspberry Pi 5 SSH**: include `colcon build --packages-select <pkg>` ONLY if files under `ros2_ws/src/<pkg>` changed, followed by `./start_robot.sh http://192.168.1.112:8000`.
   - Remind the user: if ESP32 previously latched a non-ackable fault (`LEFT/RIGHT_OVERSPEED` or `LEFT/RIGHT_ENCODER_SIGN`), press the physical **RST** button on ESP32-S3 (or cycle robot power) once before `Release E-STOP`.
