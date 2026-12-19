# WRMS — Hệ thống Điều phối Đa Robot Kho Thông Minh (`AMR-01` & `LINE-01`)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![FastAPI](https://img.shields.io/badge/Backend-FastAPI-009688?logo=fastapi&logoColor=white)
![React](https://img.shields.io/badge/Frontend-React_19_+_Vite-61DAFB?logo=react&logoColor=black)
![PyTorch](https://img.shields.io/badge/AI_Vision-YOLO11_+_MobileNetV3-EE4C2C?logo=pytorch&logoColor=white)
![CI](https://img.shields.io/badge/CI-GitHub_Actions-2088FF?logo=githubactions&logoColor=white)

Hệ thống quản trị và điều phối kho thông minh (**Warehouse Robot Management System — WRMS**) cho khóa luận tốt nghiệp, vận hành song song đội **2 robot không đồng nhất** trên sa bàn `warehouse_arena` (`1,455 m × 1,625 m`, 5 trạm `HOME`, `CENTER`, `DE_DO_1`, `DE_DO_2`, `DE_DO_3`):

- **`AMR-01` (Autonomous Mobile Robot):** Raspberry Pi 5 (ROS 2 Jazzy) + LDLiDAR LD14 + ESP32-S3 (Encoder, PID, IMU, UART watchdog, E-STOP) + Camera khay hàng — tự định vị bằng `slam_toolbox` + EKF và lập đường né hành lang của xe AGV bằng Nav2.
- **`LINE-01` (`AGV_Ver2`):** Xe dò line ESP32-S3 chạy trên tuyến chữ `+` và viền bo góc cố định, giao tiếp WebSocket/HTTP có xác thực `X-Device-Token` + HMAC-SHA256 + chống phát lại (`boot_id`, `seq`), kết hợp ứng dụng Android **PhoneCameraAGV** truyền ảnh bảo mật qua HTTPS `:8443`.

> **Phạm vi mã nguồn trong repository này:** Repository này chứa toàn bộ mã nguồn `AMR-01` (Firmware ESP32-S3 + ROS 2 `ros2_ws/` + `pi_bringup/`), WRMS Backend (`web/backend/`), WRMS Frontend (`web/src/`), các mô-đun Hybrid CV (`cv_recognizer/`, `cv_package/`, `cv_inference/`), bản vẽ CAD 3D (`docs/cad_renders/`), công cụ đo/mô phỏng (`tools/`, `scripts/`) và tài liệu thực nghiệm (`docs/`). Mã nguồn firmware riêng của `AGV_Ver2` (`AGV_IoT`) và ứng dụng Android `PhoneCameraAGV` nằm ở các repository độc lập ngoài repo này.

---

## Kiến trúc tổng thể

```mermaid
flowchart TB
    subgraph UI["Giao diện Web WRMS (React 19 + Vite :5173)"]
        DASH["Bản đồ & Điều hướng trực quan"]
        FLEET_UI["Điều phối 2 Robot & Bộ test 6 kịch bản"]
        CAM_UI["Camera AI & Ảnh bằng chứng PICKUP / DELIVERY"]
    end

    subgraph BE["WRMS Backend (Windows — FastAPI Dual Server)"]
        API["HTTP :8000 (REST + WebSocket) & HTTPS :8443 (TLS + HMAC)"]
        COORD["FleetCoordinator (Chống va chạm 4 lớp + Dijkstra Pocket Routing)"]
        OPS["WarehouseOps (Chu trình giao/lấy 2 chiều + Task Proof Storage)"]
        CV["Production CV (cv_recognizer: YOLO11n + MobileNetV3-Small + OpenCV + FastSAM)"]
        DB[("SQLite WAL (wrms.db)")]
    end

    subgraph AMR["AMR-01 (Raspberry Pi 5 + ESP32-S3)"]
        ROS["ROS 2 Jazzy (slam_toolbox + EKF 20 Hz + Nav2 Pure Pursuit 10 Hz)"]
        BRIDGE["web_bridge (HTTP poll 0.20-0.25 s) + LiDAR LD14 + Pi Camera MJPEG"]
        AMR_MCU["ESP32-S3 (Encoder + PID + IMU + 500 ms UART Watchdog + E-STOP)"]
    end

    subgraph AGV["LINE-01 / AGV_Ver2 (Repo ngoài: AGV_IoT + PhoneCameraAGV)"]
        AGV_MCU["ESP32-S3 Line-Follower (WS /ws/agv + HMAC + Anti-Replay)"]
        PHONE["PhoneCameraAGV App (HTTPS :8443 TLS + HMAC)"]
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

## Thiết kế cơ khí 3D (`AMR-01` — SolidWorks)

Thông số đo trực tiếp từ mô hình CAD ([`docs/cad_renders/measurements.json`](docs/cad_renders/measurements.json)):
- **Kích thước bao tổng thể:** Dài `X = 210 mm` (`[-50, +160] mm`), Rộng bánh ngoài `Y = 277 mm` (`[-138.5, +138.5] mm`), Cao tổng thể `502 mm`.
- **Khay hàng tầng 3 (`L3`):** `210 × 250 mm` (cao `209 mm` tính từ sàn), độ cao mặt phẳng quét LiDAR `153 mm`, camera đặt phía trên mặt khay `240 mm`.

| Góc phối cảnh tổng thể | Bản vẽ kích thước (Mặt trước) | Bản vẽ kích thước (Mặt bằng) |
| :---: | :---: | :---: |
| ![AMR-01 Hero](docs/cad_renders/09_hero_perspective.png) | ![Kích thước mặt trước](docs/cad_renders/13_dims_front.png) | ![Kích thước mặt bằng](docs/cad_renders/14_dims_top.png) |

| Tầng 1 — Truyền động & Pin | Tầng 2 — Pi 5, ESP32-S3 & LiDAR | Tầng 3 — Khay hàng & Giá Camera |
| :---: | :---: | :---: |
| ![Tầng 1](docs/cad_renders/10_layer1_iso.png) | ![Tầng 2](docs/cad_renders/11_layer2_iso.png) | ![Tầng 3](docs/cad_renders/12_layer3_iso.png) |

> *Ghi chú đối chiếu footprint Nav2:* `pi_bringup/nav2_real.yaml` hiện dùng footprint danh nghĩa `Y ∈ [-0.128, +0.135] m` (rộng `263 mm`, chênh `14 mm` so với `277 mm` bánh ngoài theo CAD; Nav2 mặc định cộng `footprint_padding = 0.01 m` mỗi cạnh). Cần đo lại tâm `base_link` thực tế trên xe trước khi cập nhật footprint trên phần cứng.

---

## Tính năng cốt lõi & cơ chế an toàn

1. **Dẫn đường SLAM/Nav2 & An toàn nhúng (`AMR-01`):**
   - `slam_toolbox` độ phân giải `0,03 m`, EKF `20 Hz` kết hợp `/odom_slip_aware` + `/imu/data`, Nav2 Regulated Pure Pursuit (`0,20 m/s`, `xy_goal_tolerance = 0,06 m`), công cụ phân tách sai số SE(2) `map→odom` vs `odom→base_link` trong [`ros2_ws/src/web_bridge/web_bridge/measurement.py`](ros2_ws/src/web_bridge/web_bridge/measurement.py).
   - Firmware ESP32-S3 giám sát lệnh UART `500 ms` (`ROS2_CMD_TIMEOUT_MS`), phát hiện lỗi PID/I2C/encoder và khóa E-STOP phần mềm.
2. **Điều phối song song & Chống va chạm 4 lớp (`fleet_coordinator.py`, `fleet_routing.py`):**
   - **Lớp 1 — Station Lock:** Khóa trạm đích hai chiều, xếp hàng tự động cho `AMR-01` khi `LINE-01` giữ trạm đích.
   - **Lớp 2 — CENTER Mutex:** Ngăn cắt mặt tại ngã tư trung tâm (`R = 0,35 m`) và phá vòng chờ deadlock.
   - **Lớp 3 — Dynamic Proximity Guard & Dijkstra Pocket Routing:** `AMR-01` tính tuyến vòng qua 4 góc trống (`POCKETS`) + tâm (`VIA_CENTER`) giữ hành lang `LANE_CLEAR_M = 0,45 m`; tự phanh `LINE-01` ở `≤ 0,72 m` (làn trước) / `≤ 0,40 m` (kể cả mẫu telemetry đầu tiên khi chưa đủ lịch sử vận tốc tiếp cận) / `≤ 0,36 m` (khẩn cấp); chặn tự chạy lại nếu LiDAR báo `OFFLINE`/`STALE` hoặc đọc giá trị lỗi; bảo vệ lệnh `STOP` chưa được ACK khỏi bị lệnh thường ghi đè.
   - **Lớp 4 — E-STOP & Cancel an toàn:** `NavigationState.create_cancel()` có tính idempotent mặc định (không tự xóa lệnh `CANCEL` chưa được bridge nhận khi gọi trùng); nút **E-STOP toàn đội** trên UI tách luồng khỏi `busyKey` nên luôn bấm được ngay lập tức; `engage_fleet_estop()` tách rõ trạng thái `QUEUED` → `ACKED_WAITING_STOP` → `CONFIRMED_STOPPED`.
3. **Thị giác máy tính lai (Hybrid CV) & Lưu bằng chứng:**
   - **Pipeline vận hành (`cv_recognition.py` → `cv_recognizer/`):** YOLO11n (`yolo11n_v5b_best.pt`) + MobileNetV3-Small (`best.pth`) + OpenCV Geometry + FastSAM open-set/OOD.
   - **Pipeline đánh giá đóng băng (`cv_package/`):** Chứa cùng trọng số SHA256 (`yolo11n_v5b_best.pt`, `best.pth`) và báo cáo 27 ảnh chuẩn hóa Station A. *(Thư mục `cv_inference/` là mã nguồn nghiên cứu/thử nghiệm trước đó, giữ lại cùng bộ unit test.)*
   - Tự động lưu ảnh bằng chứng `PICKUP` / `DELIVERY` (`task_proof_storage.py`) với kiểm tra basename chống path traversal và giới hạn upload `10 MB`.
4. **Web WRMS & Bảo mật:**
   - FastAPI Dual Server (`run_dual_server.py`: HTTP `:8000` + HTTPS `:8443`), SQLite bật `WAL` + `busy_timeout = 5000 ms` + `foreign_keys = ON`.
   - Proxy MJPEG camera Pi 5 chống SSRF (URL allowlist phía server, chặn redirect, kiểm tra `Content-Type`).
   - Hỗ trợ xác thực token tùy chọn (`WRMS_FLEET_API_TOKEN`, `WRMS_ADMIN_TOKEN` cho `force=true`, `WRMS_FLEET_REQUIRE_AGV_TOKEN=1`) và tắt mở rộng CORS `*.trycloudflare.com` theo mặc định (`WRMS_ALLOW_CLOUDFLARE_TUNNEL=1` khi cần dùng tunnel).

---

## Kết quả thực nghiệm & mô phỏng (phân tách minh bạch)

### 1. Độ chính xác dẫn đường `AMR-01` (Dữ liệu tự ước lượng SLAM — 13/12/2026)
Chi tiết từ 156 bản ghi CSV trong `logs/benchmarks/nav_20261213_*` và [`docs/thesis_motion_20261213/README.md`](docs/thesis_motion_20261213/README.md) (sa bàn `1,45 × 1,62 m`, 6 bài × 3 vòng = **78 chặng / lượt**, `xy_goal_tolerance = 6 cm`):

| Chỉ số (Self-estimated SLAM pose) | Không tải (`13:10–13:30`) | Tải 1,3 kg (`19:40–20:01`) |
| :--- | :---: | :---: |
| Số chặng hoàn thành trong lượt | 78 / 78 | 78 / 78 |
| Sai số trung bình ± độ lệch chuẩn (Std) | 3,11 ± 1,55 cm | 2,98 ± 1,48 cm |
| Trung vị (Median) / RMSE / P95 / Max | 2,94 / 3,47 / 5,54 / 6,04 cm | 3,06 / 3,32 / 5,63 / 6,75 cm |
| Số chặng đạt ≤ 6 cm | 77 / 78 (98,7%) | 76 / 78 (97,4%) |
| Thời gian TB mỗi chặng / Tổng số recovery | 11,87 s / 6 (2 chặng) | 12,79 s / 2 (1 chặng) |
| Phép đo đối chứng Ground Truth (`GT_X`, `GT_Y`) | 0 / 78 *(chưa đo)* | 0 / 78 *(chưa đo)* |

> **Giới hạn phương pháp luận bắt buộc nêu rõ:**
> 1. Sai số trên là độ lệch theo hệ tọa độ **SLAM tự ước lượng**, không phải sai số vật lý tuyệt đối; công cụ đo đối chứng ArUco nằm tại [`tools/ground_truth_aruco.py`](tools/ground_truth_aruco.py) và biểu mẫu trống đo 20 điểm dừng tại [`docs/ground_truth/physical_gt_template.csv`](docs/ground_truth/physical_gt_template.csv).
> 2. Đây là **2 lượt hoàn chỉnh tốt nhất ngày 13/12** (trong cùng ngày có 5 lượt thất bại do lệch gá LiDAR và góc đặt `HOME` ngoài ±3°), nên không đồng nhất với độ tin cậy vận hành tổng thể 100%.
> 3. Hai lượt dùng góc bù LiDAR khác nhau (`3,5°` vs `11,2°`, lệch `7,7°`) và chênh lệch sai số chỉ `1,36 mm`, nên **không kết luận** tải 1,3 kg làm robot chính xác hơn — chỉ ghi nhận robot vẫn hoàn thành 78 chặng với thời gian tăng `7,7%`.

![Phân bố tích lũy sai số dừng AMR-01](docs/thesis_motion_20261213/fig1_ecdf_sai_so.png)

### 2. Điều phối & Chống va chạm 2 Robot (Tách rõ Thực nghiệm thật vs. Mô phỏng)

- **Thực nghiệm trên robot thật (`warehouse_arena`, 15/12 – 18/12/2026):**
  - **Lượt hoàn chỉnh sau tinh chỉnh cuối (`2026-12-17 21:38:40`, `collision_suite`):** Đạt **5/5 kịch bản** (`Bài 1 → 2 → 3 → 5 → 6`) trong `192,3 s`, khoảng cách tâm–tâm nhỏ nhất từng bài `0,43 / 0,49 / 0,51 / 0,56 / 0,70 m`, `0` lần phanh khẩn AGV (vì tuyến vòng giữ khoảng cách `≥ 0,43 m`, nên riêng lượt này chưa kích hoạt đo động học phanh khẩn).
  - **Tổng hợp toàn bộ 25 lượt chạy phát triển cục bộ (không ẩn lượt lỗi):** `2 PASSED`, `21 FAILED`, `2 ABORTED` xuyên suốt quá trình tinh chỉnh thuật toán (`station_lock`, `center_mutex`, `proximity_yield`, `bent_swap_90`, `full_rotation_2robot`), ghi nhận **55 mẫu phanh khẩn vật lý của `LINE-01`**: độ trễ dừng TB `338 ms` (P95 `407 ms`, max `2203 ms`), quãng trượt phanh TB `0,052 m` (P95 `0,128 m`, max `0,244 m`). *(Các bản ghi JSON cục bộ được loại khỏi Git qua `.gitignore`; dùng `py -3.11 scripts/summarize_fleet_reports.py` để tổng hợp lại.)*
- **Mô phỏng phản biện phần mềm (tái lập được 100% từ repo này):**
  Chạy `py -3.11 scripts/simulate_fleet_adversarial.py` trực tiếp trên `FleetCoordinator` + `fleet_routing` + `NavigationState` thật (3 dải tốc độ `0,12 / 0,28 / 0,35 m/s`, quán tính trượt phanh `0,14–0,18 m`, trễ hủy bridge `0,3–1,0 s`, trễ khởi động Nav2 `0,8 s`, nhiễu pose `±1 cm`):
  - **Ma trận AGV di chuyển (960 kịch bản):** `780` hoàn thành, `180` chặn đúng trùng trạm đích, **`0` deadlock**, **`0` ca `< 0,36 m`**, `min_dist = 0,431 m`, `max_agv_wait = 4,95 s`.
  - **Ma trận né AGV đỗ yên (60 kịch bản — toàn bộ tổ hợp 3 trạm phân biệt):** `60/60` hoàn thành, **`0` deadlock**, **`0` ca `< 0,36 m`**, `min_dist = 0,492 m`.
  - *Lưu ý:* Đây là kiểm chứng logic điều phối trong mô phỏng động học đơn giản hóa, **không thay thế** cho kiểm chứng lặp nhiều phiên trên robot thật.

### 3. Phân loại kiện hàng Hybrid CV (Tập chuẩn hóa Station A — 27 ảnh)
Chi tiết trong [`cv_package/evaluation_report.md`](cv_package/evaluation_report.md) và [`cv_package/final_per_image_results.csv`](cv_package/final_per_image_results.csv):

| Chỉ số | Kết quả thực tế | Ghi chú phương pháp luận |
| :--- | :---: | :--- |
| MobileNetV3-Small độc lập | 23 / 27 (85,19%) | 4 mẫu `triangular_prism` bị nhầm thành `rectangular_box` |
| Hybrid sau OpenCV Geometry | 25 / 27 (92,59%) | OpenCV sửa đúng 2 mẫu `prism` nhờ góc nhọn/gân nghiêng |
| End-to-End Success Rate (tự động đúng) | **24 / 27 (88,89%)** | Wilson 95% CI: `71,9% – 96,1%` *(nếu giả định độc lập)* |
| Accepted Accuracy / Coverage | **24 / 26 (92,31%)** / **96,30%** | 1 mẫu biên độ thấp đẩy `NEEDS_REVIEW` |
| Chấp nhận sai (False Acceptance) | **2 / 27 (7,41%)** | `prism_OBJ003_001.jpg`, `prism_OBJ003_002.jpg` (đặt bẹp, nhầm Box) |
| Độ trễ CPU trung bình | 583,7 ms *(ảnh 3472×3472)* | 15,57 ms nếu đã cắt sẵn ROI `224×224` |

> *Giới hạn:* Tập đánh giá chỉ gồm **27 ảnh từ 3 vật thể vật lý** trên khay đen Station A (chụp bằng Android `3472×3472`), chưa phải tập kiểm thử độc lập đa vật thể và chưa đo đầy đủ domain shift sang khay mica trắng mờ trên `AMR-01`.

---

## Cấu trúc thư mục

```text
SLAM_KLTN_FINAL/
├── .github/workflows/ci.yml   # GitHub Actions CI (hygiene, backend safety tests, sim, frontend build)
├── firmware/                  # Firmware ESP32-S3 cho AMR-01 (PlatformIO) & 152 Python tests
├── ros2_ws/                   # ROS 2 Jazzy workspace cho Raspberry Pi 5 (5 packages)
│   └── src/
│       ├── amr_hardware/      # Driver UART ESP32-S3, odometry, E-STOP
│       ├── ldlidar_ros2/      # Driver LDLiDAR LD14
│       ├── web_bridge/        # Cầu nối ROS 2 <-> WRMS Backend, đo benchmark SE(2) & an toàn
│       ├── amr_exploration/   # Khám phá biên tự động (frontier exploration)
│       └── warehouse_robot_test/
├── pi_bringup/                # Cấu hình chạy thực tế trên Pi 5 (nav2, slam, ekf, start_robot.sh)
├── web/                       # Hệ thống Web WRMS
│   ├── backend/               # FastAPI Dual Server (:8000 / :8443), Fleet, Ops, CV, seed_arena.py
│   └── src/                   # React 19 + Vite UI
├── cv_recognizer/             # Pipeline CV vận hành thực tế (YOLO11n + MobileNetV3 + FastSAM)
├── cv_package/                # Gói đánh giá Hybrid CV đóng băng & báo cáo 27 ảnh
├── cv_inference/              # Engine nghiên cứu Hybrid CV & unit tests
├── weights/                   # Checkpoint YOLO11 & registry mô hình
├── maps/                      # Bản đồ kho mẫu (.pgm / .yaml)
├── tools/                     # Hiệu chỉnh LiDAR, motion report, ArUco ground-truth
├── scripts/                   # check_repo_hygiene.py, simulate_fleet_adversarial.py, summarize_fleet_reports.py
├── docs/                      # CAD 3D (cad_renders/), số liệu khóa luận (thesis_motion_20261213/), ground_truth/
├── start_web.ps1              # Khởi động 1-Click trên Windows (Backend Dual + Frontend)
└── start_web.bat              # Shortcut gọi nhanh start_web.ps1
```

---

## Hướng dẫn cài đặt & vận hành từ bản clone sạch

### Yêu cầu môi trường
- **Windows 10/11 (máy điều khiển):** Python `3.11`, Node.js `18+` / `20`, npm, PlatformIO CLI (nếu build firmware).
- **Raspberry Pi 5 (`AMR-01`):** Ubuntu 24.04 + **ROS 2 Jazzy**.

### 1. Cài đặt & khởi tạo CSDL sạch (`warehouse_arena`)

```powershell
# Cài phụ thuộc Backend
Set-Location F:\SLAM_KLTN_FINAL\web\backend
py -3.11 -m pip install -r requirements.txt

# Khởi tạo CSDL sạch (2 robot, 5 trạm sa bàn, 3 loại hàng, không chứa log test cũ)
py -3.11 seed_arena.py

# Cài phụ thuộc Frontend
Set-Location F:\SLAM_KLTN_FINAL\web
npm install
```

### 2. Chạy Web WRMS (1-Click trên Windows)

```powershell
Set-Location F:\SLAM_KLTN_FINAL
.\start_web.ps1
```

Script khởi chạy đồng thời **Backend Dual Server** (`run_dual_server.py`: HTTP `:8000` + HTTPS `:8443` tự sinh chứng chỉ TLS cục bộ nếu chưa có) và **Frontend Vite** (`:5173`).

> **Tùy chọn bảo mật môi trường LAN/triển khai:**
> - `WRMS_FLEET_API_TOKEN`: yêu cầu header `X-Fleet-Token` / `Authorization: Bearer` cho các lệnh `/api/fleet/*` và `/ws/fleet/agv`.
> - `WRMS_ADMIN_TOKEN`: tách riêng quyền dùng cờ `force=true` vượt khóa xung đột.
> - `WRMS_ALLOW_CLOUDFLARE_TUNNEL=1`: chỉ bật khi cần cho phép origin `https://*.trycloudflare.com`.

### 3. Triển khai & chạy `AMR-01` trên Raspberry Pi 5

```powershell
scp -r F:\SLAM_KLTN_FINAL\ros2_ws F:\SLAM_KLTN_FINAL\pi_bringup huy@192.168.1.191:~/SLAM_KLTN_FINAL/
```

```bash
cd ~/SLAM_KLTN_FINAL/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
chmod +x ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh

# Khởi động stack robot nối về Backend Windows:
SCAN_MIN_RANGE=0.18 ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://<IP_WINDOWS>:8000
```

### 4. Build Firmware ESP32-S3 (`AMR-01`)

```powershell
pio run -d F:\SLAM_KLTN_FINAL\firmware
```

---

## Kiểm thử tự động (Số liệu chạy thực tế trên Windows Python 3.11)

| Bộ kiểm thử | Lệnh chạy | Kết quả xác minh |
| :--- | :--- | :--- |
| Kiểm tra bí mật & vệ sinh repo | `py -3.11 scripts/check_repo_hygiene.py` | **PASS** (0 file nhạy cảm, 0 private key) |
| Backend đầy đủ (`web/backend/tests`) | `py -3.11 -m pytest tests -q --tb=short -p no:cacheprovider` | **254 passed, 2 skipped** (79 subtests) |
| Frontend Unit Tests & Vite Build | `node --test (Get-ChildItem src -Recurse -Filter *.test.js)` & `npm run build` | **48 passed, 0 failed** · Build sạch (`539 kB`) |
| Firmware Python Tests (`firmware/tests`) | `py -3.11 -m pytest firmware/tests -q --tb=short -p no:cacheprovider` | **152 passed** (224 subtests) |
| CV Inference, Tools & Pi Bringup | `py -3.11 -m pytest cv_inference/tests tools/test_*.py pi_bringup/test -q` | **81 passed, 3 skipped** *(tùy chọn `cv_eval` không đi kèm)* |
| Mô phỏng phản biện 2 robot | `py -3.11 scripts/simulate_fleet_adversarial.py` | **960 + 60 ca: 0 deadlock, 0 ca `< 0,36 m`** |

*(Ghi chú môi trường: `tests/test_demo_import.py` và `cv_inference/tests/test_evaluator.py` tự động `skip` khi bộ dữ liệu `demo/` hoặc gói nghiên cứu `cv_eval` không đi kèm; 2 bài test `ros2_ws/src/web_bridge/test/test_navigation_safety.py` cần môi trường Linux có `nav_msgs`/`geometry_msgs` của ROS 2 Jazzy — 168 test pure-Python còn lại của `ros2_ws` đạt trên Windows.)*

---

## Giới hạn kỹ thuật & Ghi chú an toàn

- **Không phải chuẩn an toàn công nghiệp:** Đây là hệ thống mẫu nghiên cứu khóa luận; vận hành thực tế vẫn cần công tắc dừng khẩn cơ khí (mechanical E-STOP) và mạch cắt nguồn độc lập theo ghi chú trong `firmware/src/main.cpp`.
- **Single Point of Failure & Độ trễ polling:** Bộ điều phối chạy tập trung trong RAM trên máy Windows và `web_bridge` poll HTTP chu kỳ `0,20–0,25 s` (tương đương ~`4–5 cm` quãng đường ở `0,20 m/s` trước khi tính độ trễ mạng/phanh). Nếu mất kết nối backend, `LINE-01` có watchdog `5 s`, còn `AMR-01` cần giám sát cục bộ bổ sung ở hướng phát triển tương lai.
- **Bảo mật kho mã nguồn:** Các tệp nhạy cảm (`.env`, `pi_bringup/backend.env`, `firmware/include/wifi_secrets.h`, `web/backend/certs/`, `web/backend/data/phone_camera_devices.json`, `web/backend/data/agv_camera.json`, `logs/*.jsonl`, `web/backend/data/task_proofs/`, `web/backend/data/fleet_test_reports/`) đều bị loại trừ qua [`.gitignore`](.gitignore) và kiểm tra tự động bằng [`scripts/check_repo_hygiene.py`](scripts/check_repo_hygiene.py).
