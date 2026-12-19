# WRMS — Hệ thống Điều phối Đa Robot Kho Thông Minh (AMR-01 & LINE-01)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![FastAPI](https://img.shields.io/badge/Backend-FastAPI-009688?logo=fastapi&logoColor=white)
![React](https://img.shields.io/badge/Frontend-React_19_+_Vite-61DAFB?logo=react&logoColor=black)
![PyTorch](https://img.shields.io/badge/AI_Vision-YOLO11_+_MobileNetV3-EE4C2C?logo=pytorch&logoColor=white)
![Tests](https://img.shields.io/badge/Automated_Tests-327_Passed-2EA44F)

Hệ thống quản trị và điều phối kho thông minh (**Warehouse Robot Management System — WRMS**) kết hợp **đội robot không đồng nhất gồm 2 dòng xe** vận hành song song trên cùng sa bàn `warehouse_arena` (`1.455 m × 1.625 m`):

- **`AMR-01` (Autonomous Mobile Robot):** Raspberry Pi 5 (ROS 2 Jazzy) + LDLiDAR LD14 + ESP32-S3 + Camera AI — tự định vị bằng SLAM/EKF, lập đường vòng né vật cản động và né hành lang của xe AGV bằng Nav2.
- **`LINE-01` (`AGV_Ver2`):** ESP32-S3 dò line theo trục chữ `+` cố định (5 trạm: `HOME`, `CENTER`, `DE_DO_1`, `DE_DO_2`, `DE_DO_3`) + ứng dụng Android **PhoneCameraAGV** truyền ảnh bảo mật qua HTTPS/HMAC phục vụ nhận diện hàng hóa trên khay.

---

## Kiến trúc tổng thể

```mermaid
flowchart TB
    subgraph UI["Giao diện Web WRMS (React 19 + Vite :5173)"]
        DASH["Bản đồ & Điều hướng trực quan"]
        FLEET_UI["Điều phối 2 Robot & Bộ test 6 kịch bản"]
        CAM_UI["Camera AI & Ảnh bằng chứng nhận/giao hàng"]
    end

    subgraph BE["WRMS Backend (Windows — FastAPI Dual Server)"]
        API["HTTP :8000 (REST + WebSocket) & HTTPS :8443 (TLS + HMAC)"]
        COORD["FleetCoordinator (Chống va chạm 4 lớp + Dijkstra Pocket Routing)"]
        OPS["WarehouseOps (Chu trình giao/lấy khép kín + Task Proof Storage)"]
        CV["Hybrid CV Engine (YOLO11n + MobileNetV3-Small + OpenCV Geometry)"]
        DB[("SQLite (wrms.db)")]
    end

    subgraph AMR["AMR-01 (Raspberry Pi 5 + ESP32-S3)"]
        ROS["ROS 2 Jazzy (slam_toolbox + EKF + Nav2 Pure Pursuit)"]
        BRIDGE["web_bridge + LiDAR LD14 + Pi Camera MJPEG"]
        AMR_MCU["ESP32-S3 (Encoder + PID + E-STOP)"]
    end

    subgraph AGV["LINE-01 / AGV_Ver2 (ESP32-S3 + Android)"]
        AGV_MCU["ESP32-S3 Line-Follower (Telemetry + Lệnh trạm/STOP)"]
        PHONE["PhoneCameraAGV App (HTTPS :8443)"]
    end

    UI <-->|"REST / WebSocket"| API
    API --> COORD
    API --> OPS
    API --> CV
    OPS --> DB
    BRIDGE <-->|"HTTP Polling + Stream"| API
    ROS <--> BRIDGE
    ROS <-->|"UART 115200"| AMR_MCU
    AGV_MCU <-->|"WebSocket + HMAC"| API
    PHONE -->|"TLS + HMAC Snapshot/Live"| API
```

---

## Tính năng nổi bật

### 1. Dẫn đường tự hành SLAM & Nav2 (`AMR-01`)
- Bản đồ hóa 2D với **LDLiDAR LD14** + `slam_toolbox` (chế độ mapping & localization), kết hợp bộ lọc **EKF** (`ekf.yaml`) và ước lượng trượt bánh (`slip_aware_odom.py`).
- Bộ điều khiển **Nav2 Regulated Pure Pursuit** (`pi_bringup/nav2_real.yaml`) đã tinh chỉnh cho không gian kho hẹp và đồng bộ phần cứng ESP32-S3 có cơ chế E-STOP, giám sát LiDAR (`lidar_watchdog.sh`) và ghi hộp đen `flight_recorder.py`.

### 2. Điều phối song song & Chống va chạm 4 lớp (`AMR-01 ↔ LINE-01`)
- **Chạy song song ưu tiên AGV:** `LINE-01` không thể né vật cản nên luôn được ưu tiên giữ line; `AMR-01` tự tính tuyến vòng qua **4 góc trống (`POCKETS`)** bằng thuật toán **Dijkstra** (`fleet_routing.py`) hoặc chờ sát mép hành lang an toàn (`LANE_CLEAR_M = 0.45 m`).
- **4 lớp bảo vệ đồng thời (`fleet_coordinator.py`):**
  1. Khóa trạm đích (Station Lock) chống trùng mục tiêu.
  2. Mutex giao lộ `CENTER` chống kẹt ngã tư và vòng chờ deadlock.
  3. Nhường đường động theo khoảng cách & hành lang còn lại của `LINE-01`.
  4. Phanh khẩn cấp cục bộ và tự phục hồi sau khi thoáng đường.
- **Bộ kiểm thử tự động 6 kịch bản tích hợp sẵn trên Web UI** (`fleet_test_runner.py`), xuất báo cáo JSON/CSV kèm đồ thị quỹ đạo dự kiến và khoảng cách tâm–tâm tối thiểu (`min_peer_distance_m`).

### 3. Thị giác máy tính lai (Hybrid CV) & Bằng chứng giao/nhận hàng
- Pipeline 3 tầng nhận diện 3 loại kiện hàng (`cylinder`, `rectangular_box`, `triangular_prism`):
  1. **YOLO11n** phát hiện vùng vật thể trên khay (ROI) & phát hiện khay trống (`NO_OBJECT`).
  2. **MobileNetV3-Small** phân loại hình học theo ảnh đã chuẩn hóa.
  3. **OpenCV Geometric Analyzer** đối chiếu đặc trưng góc/cạnh/sống lưng để giải cứu ca khó và đẩy mẫu không chắc chắn sang cổng an toàn (`NEEDS_REVIEW`).
- Tự động chụp và lưu ảnh bằng chứng **`PICKUP`** (khi lấy/xuất hàng) và **`DELIVERY`** (khi giao hàng xong) gắn trực tiếp vào từng đơn trên trang Quản lý nhiệm vụ (`Tasks`).

### 4. Nền tảng vận hành kho WRMS (`web/`)
- Giao diện **React 19 + Vite** theo dõi vị trí 2 robot thời gian thực trên bản đồ kho, điều khiển thủ công/tự động, theo dõi hàng đợi điều phối, lịch sử nhiệm vụ và màn hình Camera AI hợp nhất.
- **Backend FastAPI Dual Server (`run_dual_server.py`):** chạy song song **HTTP `:8000`** (Web UI, ROS 2 `web_bridge`, ESP32 AGV) và **HTTPS `:8443`** (chứng chỉ TLS cục bộ + HMAC cho app **PhoneCameraAGV**), tích hợp proxy MJPEG an toàn chống SSRF cho camera Pi 5.

---

## Kết quả thực nghiệm đã kiểm chứng

### 1. Độ chính xác dẫn đường `AMR-01` (Không tải vs. Tải 1,3 kg)
Đo trên sa bàn `warehouse_arena` (`1,45 × 1,62 m`), 6 kịch bản × 3 vòng = **78 chặng / lượt**, dung sai đích Nav2 `6 cm` (chi tiết và mã vẽ biểu đồ tại [`docs/thesis_motion_20261213/README.md`](docs/thesis_motion_20261213/README.md)):

| Chỉ số đánh giá | Không tải | Tải 1,3 kg |
| :--- | :---: | :---: |
| Số chặng hoàn thành | **78 / 78 (100%)** | **78 / 78 (100%)** |
| Sai số dừng trung bình (self-estimated SLAM) | **3,11 cm** | **2,98 cm** |
| Trung vị (Median) / Phân vị 95 (p95) | 2,94 cm / 5,52 cm | 3,05 cm / 5,61 cm |
| Tỷ lệ chặng đạt sai số ≤ 6 cm | **98,7%** | **97,4%** |
| Thời gian trung bình mỗi chặng | 11,9 s | 12,8 s |
| Số lần firmware báo lỗi | **0** | **0** |

> *Lưu ý phương pháp luận:* Sai số trên là độ lệch giữa tư thế SLAM tự ước lượng khi dừng và tọa độ trạm; bộ công cụ đo đối chứng ArUco ground-truth đi kèm trong [`tools/ground_truth_aruco.py`](tools/ground_truth_aruco.py) và [`docs/ground_truth/`](docs/ground_truth/).

![Phân bố tích lũy sai số dừng AMR-01](docs/thesis_motion_20261213/fig1_ecdf_sai_so.png)

### 2. Kiểm thử chống va chạm & điều phối song song 2 robot thực tế
- **Chạy thực tế trên sa bàn (`warehouse_arena`):** Hoàn thành **5/5 kịch bản liên hoàn** (`Bài 1 → 2 → 3 → 5 → 6`) trong **192,3 giây**, **`0` lần phanh khẩn AGV**, **`0` lần lệch line**, khoảng cách tâm–tâm nhỏ nhất từng kịch bản đạt **`0,43 – 0,70 m`** (an toàn so với ngưỡng chạm trực diện `0,36 m`).
- **Kiểm chứng mô phỏng phản biện độc lập (960 ca tốc độ 0,12–0,35 m/s + 80 ca đỗ yên):** **`0` va chạm** (`min_dist = 0,381 m`), **`0` deadlock**.

### 3. Phân loại kiện hàng Hybrid CV (Tập chuẩn hóa Station A — 27 ảnh)
Chi tiết đầy đủ trong [`cv_package/evaluation_report.md`](cv_package/evaluation_report.md):

| Chỉ số | Kết quả | Ghi chú |
| :--- | :---: | :--- |
| Accepted Accuracy | **92,31% (24 / 26)** | Độ chính xác trên các mẫu hệ thống tự thông qua |
| Coverage (Tỷ lệ tự động thông qua) | **96,30% (26 / 27)** | 1 mẫu biên độ thấp được đẩy sang `NEEDS_REVIEW` |
| False Overrides (Ghi đè sai) | **0,0% (0 / 27)** | Không ghi đè sai giữa `box`, `cylinder`, `prism` |
| Độ trễ End-to-End (CPU) | **15,57 ms** *(ROI 224×224)* | **583,7 ms** với ảnh Android gốc `3472 × 3472` |

> *Lưu ý:* Bộ 27 ảnh trên là tập đánh giá chuẩn hóa cho khay Station A (3 vật thể mẫu), phản ánh hiệu năng trong điều kiện vận hành chuẩn của kho mô hình.

---

## Cấu trúc thư mục

```text
SLAM_KLTN_FINAL/
├── firmware/                  # Firmware ESP32-S3 (PlatformIO, N16R8 + MKE-M18) & công cụ calib
├── ros2_ws/                   # ROS 2 Jazzy workspace cho Raspberry Pi 5 (5 packages)
│   └── src/
│       ├── amr_hardware/      # Driver UART ESP32-S3, odometry, E-STOP
│       ├── ldlidar_ros2/      # Driver LDLiDAR LD14
│       ├── web_bridge/        # Cầu nối ROS 2 <-> WRMS Backend, đo benchmark & an toàn
│       ├── amr_exploration/   # Tự động khám phá biên (frontier exploration)
│       └── warehouse_robot_test/
├── pi_bringup/                # Cấu hình chạy thực tế trên Pi 5 (nav2, slam, ekf, start_robot.sh)
├── web/                       # Hệ thống Web WRMS
│   ├── backend/               # FastAPI (HTTP :8000 + HTTPS :8443), Fleet, Ops, CV API & Pytest
│   └── src/                   # React 19 + Vite UI (Bản đồ, Fleet, Camera AI, Nhiệm vụ, Lịch sử)
├── cv_inference/              # Engine suy luận Hybrid CV (YOLO11 + MobileNetV3 + Geometry)
├── cv_package/                # Gói đánh giá & báo cáo Hybrid CV đã đóng băng
├── cv_recognizer/             # Bộ nhận diện open-set / OOD & công cụ thử nghiệm khay hàng
├── weights/                   # Checkpoint YOLO11 & registry mô hình
├── maps/                      # Bản đồ kho mẫu (.pgm / .yaml)
├── tools/                     # Hiệu chỉnh góc gắn LiDAR, báo cáo chuyển động, ArUco ground-truth
├── scripts/                   # Script tổng hợp báo cáo kiểm thử đội robot
├── docs/                      # Tài liệu kỹ thuật, số liệu & biểu đồ khóa luận
├── start_web.ps1              # Script khởi động 1-Click trên Windows (Backend Dual + Frontend)
└── start_web.bat              # Shortcut gọi nhanh start_web.ps1
```

---

## Hướng dẫn cài đặt & vận hành nhanh

### Yêu cầu môi trường
- **Máy điều khiển (Windows 10/11):** Python `3.11+`, Node.js `18+`, npm, PlatformIO CLI (nếu build firmware).
- **Raspberry Pi 5 (`AMR-01`):** Ubuntu 24.04 + **ROS 2 Jazzy**.
- **Mạng LAN:** Máy Windows, Raspberry Pi 5 (`192.168.1.191`), ESP32 `LINE-01` và điện thoại **PhoneCameraAGV** nằm cùng mạng Wi-Fi nội bộ.

### 1. Cài đặt phụ thuộc Web WRMS (lần đầu trên Windows)

```powershell
# Backend Python
Set-Location F:\SLAM_KLTN_FINAL\web\backend
py -3.11 -m pip install -r requirements.txt

# Frontend Node.js
Set-Location F:\SLAM_KLTN_FINAL\web
npm install
```

### 2. Khởi động Web WRMS (1-Click)

Chạy bằng double-click `start_web.bat` hoặc mở PowerShell tại thư mục gốc:

```powershell
Set-Location F:\SLAM_KLTN_FINAL
.\start_web.ps1
```

Script tự động dọn tiến trình cũ, nạp cấu hình LAN và khởi chạy đồng thời:
- **Web UI:** `http://localhost:5173` (truy cập LAN: `http://<IP_WINDOWS>:5173`)
- **Backend API (HTTP):** `http://<IP_WINDOWS>:8000`
- **PhoneCameraAGV (HTTPS):** `https://<IP_WINDOWS>:8443`

*(Hoặc chạy thủ công 2 terminal riêng: `py -3.11 run_dual_server.py` trong `web\backend` và `npm run dev` trong `web`.)*

### 3. Triển khai & chạy `AMR-01` trên Raspberry Pi 5

Đồng bộ mã nguồn sang Raspberry Pi 5:

```powershell
scp -r F:\SLAM_KLTN_FINAL\ros2_ws F:\SLAM_KLTN_FINAL\pi_bringup huy@192.168.1.191:~/SLAM_KLTN_FINAL/
```

Build ROS 2 workspace lần đầu trên Pi 5:

```bash
cd ~/SLAM_KLTN_FINAL/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
chmod +x ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh
```

Khởi động toàn bộ stack robot (Hardware + LiDAR + `scan_fix` + `slam_toolbox` + EKF + Nav2 + `web_bridge`):

```bash
# Kết nối về WRMS Backend trên máy Windows:
~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://<IP_WINDOWS>:8000

# Khi lắp tầng 3 có 4 trụ đồng quanh LiDAR (~12 cm), lọc range_min lên 0.18 m:
SCAN_MIN_RANGE=0.18 ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://<IP_WINDOWS>:8000
```

*(Trên Pi 5 đã cấu hình sẵn `amr-robot.service`, có thể bật tự khởi động bằng `sudo systemctl enable --now amr-robot.service`.)*

### 4. Build Firmware ESP32-S3

```powershell
pio run -d F:\SLAM_KLTN_FINAL\firmware
```

---

## Kiểm thử tự động (Automated Testing)

Toàn bộ bộ test đã được kiểm chứng cục bộ trước khi phát hành:

```powershell
# 1. Backend FastAPI + Fleet Coordination + Ops + CV Security (244 passed, 2 skipped)
Set-Location F:\SLAM_KLTN_FINAL\web\backend
py -3.11 -m pytest tests -q --tb=short -p no:cacheprovider

# 2. Frontend Unit Tests (48/48 passed) & Production Build
Set-Location F:\SLAM_KLTN_FINAL\web
node --test (Get-ChildItem src -Recurse -Filter *.test.js | ForEach-Object FullName)
npm.cmd run build

# 3. Hybrid CV Inference & Calibration Tools (35 passed, 3 skipped)
Set-Location F:\SLAM_KLTN_FINAL
py -3.11 -m pytest cv_inference/tests tools/test_calibrate_lidar_mount.py tools/test_motion_report.py -q --tb=short -p no:cacheprovider
```

---

## Tài liệu kỹ thuật & Ghi chú bảo mật

- **Số liệu & biểu đồ dẫn đường khóa luận:** [`docs/thesis_motion_20261213/README.md`](docs/thesis_motion_20261213/README.md)
- **Chuẩn đo sai số & snapshot TF Nav2:** [`docs/nav_benchmark.md`](docs/nav_benchmark.md)
- **Đánh giá hệ thống Hybrid CV:** [`cv_package/evaluation_report.md`](cv_package/evaluation_report.md)
- **Thiết kế camera khay hàng AMR-01:** [`docs/AMR01_CAMERA_TRAY.md`](docs/AMR01_CAMERA_TRAY.md)
- **Triển khai phần cứng trên Pi 5:** [`ros2_ws/src/amr_hardware/PI5_DEPLOYMENT.md`](ros2_ws/src/amr_hardware/PI5_DEPLOYMENT.md)
- **Bảo mật:** Khóa bí mật Wi-Fi/HMAC (`wifi_secrets.h`, `.env`, `pi_bringup/backend.env`), chứng chỉ TLS (`web/backend/certs/`), danh sách thiết bị ghép nối, log hành trình (`logs/*.jsonl`) và ảnh thực thi (`web/backend/data/task_proofs/`) đều được loại trừ qua [`.gitignore`](.gitignore) và không lưu trong kho mã nguồn công khai.
