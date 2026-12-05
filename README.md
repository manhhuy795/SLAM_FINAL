# SLAM_KLTN_FINAL — Tổng hợp hệ thống Robot AMR Tự Hành

Thư mục này gom toàn bộ mã nguồn sạch, mới nhất và đã kiểm chứng cho hệ thống robot **ESP32-S3 + Raspberry Pi 5 (ROS2 Jazzy) + LDLiDAR LD14 + Nav2 + Web UI**.

## Cấu trúc thư mục
- `firmware/`: Firmware ESP32-S3 (PlatformIO, `D1/D2` PASS, 150/150 tests PASS) + `tools/motor_calibrate.py`.
- `ros2_ws/`: Workspace ROS2 Jazzy cho Raspberry Pi 5 gồm đủ 6 package (`amr_hardware` đã cập nhật CPR `899.95/895.0` & xóa lỗi `LEFT/RIGHT_WHEEL_STALL`, `ldlidar_ros2`, `web_bridge` bản đầy đủ 715 dòng, `amr_exploration`, `amr_sim`, `warehouse_robot_test`).
- `pi_bringup/`: Cấu hình chạy thực tế trên Pi 5 (`scan_fix.py`, `slam_real.yaml`, `nav2_real.yaml`, `auto_map_1m.py`) và script khởi động 1 lệnh `start_robot.sh`.
- `web/`: FastAPI Backend (`web/backend`) + React Frontend (`web/`).
- `maps/`: Bản đồ đã quét thực tế (`map_test.pgm`, `map_test.yaml`).
- `weights/`: Checkpoint nhận diện CV.

---

## 1. Build Firmware ESP32-S3 (Windows)
```powershell
pio run -d F:\SLAM_KLTN_FINAL\firmware
```

## 2. Triển khai & chạy trên Raspberry Pi 5 (1 lệnh)
Copy `ros2_ws/` và `pi_bringup/` sang Pi:
```powershell
scp -r F:\SLAM_KLTN_FINAL\ros2_ws F:\SLAM_KLTN_FINAL\pi_bringup huy@192.168.1.192:~/SLAM_KLTN_FINAL/
```

Build ROS2 workspace lần đầu trên Pi:
```bash
cd ~/SLAM_KLTN_FINAL/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
chmod +x ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh
```

Khởi động toàn bộ robot tự hành (Hardware + LiDAR + `scan_fix` + `slam_toolbox` + Nav2 + `web_bridge`):
```bash
# Không bật web_bridge:
~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh

# Bật kèm web_bridge nối về máy Windows:
~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://<IP_MAY_WINDOWS>:8000

# Nếu đã lắp tầng 3 có 4 trụ đồng quanh LiDAR (~12 cm), nâng lọc range_min lên 0.18 m:
SCAN_MIN_RANGE=0.18 ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://<IP_MAY_WINDOWS>:8000
```

Nhả ESTOP & tự vẽ map vòng kín `1 m × 1 m`:
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /hardware/emergency_stop std_msgs/msg/Bool "{data: false}"
python3 ~/SLAM_KLTN_FINAL/pi_bringup/auto_map_1m.py
```

## 3. Chạy Web UI trên Windows
Terminal 1 (FastAPI Backend — lắng nghe LAN `0.0.0.0:8000`):
```powershell
cd F:\SLAM_KLTN_FINAL\web\backend
py -3.13 -m uvicorn app.main:app --host 0.0.0.0 --port 8000
```

Terminal 2 (React Frontend):
```powershell
cd F:\SLAM_KLTN_FINAL\web
npm install
npm run dev
```
