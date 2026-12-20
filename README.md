# WRMS — Hệ thống Điều phối Đa Robot Kho Thông Minh (`AMR-01` & `LINE-01`)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-E7352C?logo=espressif&logoColor=white)
![FastAPI](https://img.shields.io/badge/Backend-FastAPI-009688?logo=fastapi&logoColor=white)
![React](https://img.shields.io/badge/Frontend-React_19_+_Vite-61DAFB?logo=react&logoColor=black)
![PyTorch](https://img.shields.io/badge/AI_Vision-YOLO11_+_MobileNetV3-EE4C2C?logo=pytorch&logoColor=white)
[![WRMS CI](https://github.com/manhhuy795/SLAM_FINAL/actions/workflows/ci.yml/badge.svg)](https://github.com/manhhuy795/SLAM_FINAL/actions/workflows/ci.yml)

Hệ thống quản trị và điều phối kho thông minh (**Warehouse Robot Management System — WRMS**) cho khóa luận tốt nghiệp, vận hành song song đội **2 robot không đồng nhất** trên sa bàn `warehouse_arena` (`1,455 m × 1,625 m`, 5 trạm `HOME`, `CENTER`, `DE_DO_1`, `DE_DO_2`, `DE_DO_3`):

- **`AMR-01` (Autonomous Mobile Robot):** Raspberry Pi 5 (ROS 2 Jazzy) + LDLiDAR LD14 + ESP32-S3 (Encoder, PID, IMU, UART watchdog, E-STOP) + Camera khay hàng — tự định vị bằng `slam_toolbox` + EKF và lập đường né hành lang của xe AGV bằng Nav2.
- **`LINE-01` (`AGV_Ver2`):** Xe dò line ESP32-S3 chạy trên tuyến chữ `+` và viền bo góc cố định, giao tiếp WebSocket/HTTP có xác thực `X-Device-Token` + HMAC-SHA256 + chống phát lại (`boot_id`, `seq`), kết hợp ứng dụng Android **PhoneCameraAGV** truyền ảnh bảo mật qua HTTPS `:8443`.

> **Phạm vi mã nguồn trong repository này:** Repository này chứa toàn bộ mã nguồn `AMR-01` (Firmware ESP32-S3 + ROS 2 `ros2_ws/` + `pi_bringup/`), WRMS Backend (`web/backend/`), WRMS Frontend (`web/src/`), các mô-đun Hybrid CV (`cv_recognizer/`, `cv_package/`, `cv_inference/`), bản vẽ CAD 3D (`docs/cad_renders/`), công cụ đo/mô phỏng (`tools/`, `scripts/`), kho minh chứng công cụ kiểm thử UI đã tách (`testing_evidence/`) và tài liệu thực nghiệm (`docs/`). Mã nguồn firmware riêng của `AGV_Ver2` (`AGV_IoT`) và ứng dụng Android `PhoneCameraAGV` nằm ở các repository độc lập ngoài repo này. Các tệp dữ liệu lớn cục bộ (`logs/benchmarks/`, ảnh thực nghiệm gốc 27 ảnh CV, file bản đồ `.posegraph` trên Pi) không đi kèm trong Git.

---

## Kiến trúc tổng thể

```mermaid
flowchart TB
    subgraph UI["Giao diện Web WRMS (React 19 + Vite :5173)"]
        DASH["Bản đồ & Điều hướng trực quan"]
        FLEET_UI["Điều phối 2 Robot & Bản đồ vật cản LiDAR tự động"]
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

> *Đối chiếu footprint thực tế (đã đo kiểm bằng thước trên xe ngày 20/12):* Bề rộng phủ bì đo thật trên `AMR-01` là **`265 mm`**, khớp sát với `pi_bringup/nav2_real.yaml` (`y ∈ [-0,128; +0,135] m` = **`263 mm`**, lệch tâm `3,5 mm`; Nav2 cộng `footprint_padding = 0,01 m` mặc định mỗi cạnh thành `283 mm > 265 mm`). Giá trị `277 mm` trên mô hình SolidWorks dư `~12 mm` ở khoảng hở trục bánh. Chiều dài footprint Nav2 là `270 mm` (`x ∈ [-0,06; +0,21] m`, đã cộng khoảng đệm an toàn phía mũi xe) so với thân khung CAD `210 mm`.

---

## Tính năng cốt lõi & cơ chế an toàn

1. **Dẫn đường SLAM/Nav2 & An toàn nhúng (`AMR-01`):**
   - `slam_toolbox` độ phân giải `0,03 m`, EKF `20 Hz` kết hợp `/odom_slip_aware` + `/imu/data`, Nav2 Regulated Pure Pursuit (`0,20 m/s`, `xy_goal_tolerance = 0,06 m`), công cụ phân tách sai số SE(2) `map→odom` vs `odom→base_link` trong [`ros2_ws/src/web_bridge/web_bridge/measurement.py`](ros2_ws/src/web_bridge/web_bridge/measurement.py).
   - Firmware ESP32-S3 giám sát lệnh UART `500 ms` (`ROS2_CMD_TIMEOUT_MS`), phát hiện lỗi PID/I2C/encoder và khóa E-STOP phần mềm.
2. **Điều phối song song & Chống va chạm 4 lớp (`fleet_coordinator.py`, `fleet_routing.py`):**
   - **Lớp 1 — Station Lock:** Khóa trạm đích hai chiều, xếp hàng tự động cho `AMR-01` khi `LINE-01` giữ trạm đích.
   - **Lớp 2 — CENTER Mutex:** Ngăn cắt mặt tại ngã tư trung tâm (`R = 0,35 m`) và phá vòng chờ deadlock.
   - **Lớp 3 — Dynamic Proximity Guard, Hiệu chuẩn liên hệ tọa độ & Dijkstra Pocket Routing:** Ma trận biến đổi affine 5 điểm bình phương tối thiểu đồng bộ hệ tọa độ `AMR-01 ↔ LINE-01` với phần dư nội mẫu **`0,62–1,15 cm`** (Leave-One-Out `1,44–2,97 cm`, giảm từ `4,84–14,82 cm` trước hiệu chuẩn; ghi nhận tỉ lệ scale khung SLAM vs khung danh nghĩa chênh ~`6–8%`); `AMR-01` tính tuyến vòng qua 4 góc trống (`POCKETS`) + tâm (`VIA_CENTER`, có kiểm tra khoảng hở điểm cuối hành lang tránh kẹt deadlock) giữ khoảng cách hành lang `LANE_CLEAR_M = 0,45 m`; tự phanh `LINE-01` ở `≤ 0,72 m` (làn trước) / `≤ 0,40 m` (kể cả mẫu telemetry đầu tiên hoặc sau khoảng mất telemetry `> 1,2 s`) / `≤ 0,36 m` (khẩn cấp); chặn tự chạy lại nếu LiDAR báo `OFFLINE`/`STALE` hoặc `nearest_obstacle_m` bị `None`/NaN; bảo vệ lệnh `STOP` chưa ACK khỏi bị lệnh thường ghi đè.
   - **Lớp 4 — E-STOP có chốt khóa toàn hệ thống (Latch) & Cancel idempotent:** `engage_fleet_estop()` chốt trạng thái E-STOP toàn đội ngay từ tầng `NavigationState.create_goal()` + `FleetCoordinator` + `/api/ros/hardware/control` + `/api/agv/{code}/command`, chặn **toàn bộ** đường phát lệnh di chuyển và mở khóa riêng lẻ (`HTTP 409`, kể cả `force=true`, `/api/ros/navigation/goal`, `/api/tasks/{id}/start|resume`, `/api/ops/*`, `RELEASE_ESTOP`/`CLEAR_FAULT_AND_ARM` trên trang Robots) và giữ nguyên lệnh `STOP` chờ cho tới khi người vận hành mở khóa tường minh qua `POST /api/fleet/estop/release`; tách rõ `QUEUED` → `ACKED_WAITING_STOP` → `CONFIRMED_STOPPED`. `NavigationState.create_cancel()` có tính idempotent mặc định; nút **E-STOP toàn đội** trên UI luôn giữ cố định vị trí (bấm nhiều lần chỉ tái kích hoạt E-STOP), còn nút **Mở khóa E-STOP** nằm ở banner riêng có xác nhận 2 bước.
   - **Chia sẻ bản đồ vật cản cố định LiDAR (`shared_lidar_map.py`, luôn tự động bật):** Chiếu điểm quét LiDAR của `AMR-01` (`/api/ros/scan-points`, lọc bền vững ≥ 3 khung liên tiếp, loại tường và thân 2 robot) lên đồ thị 8 cạnh của `LINE-01` để tự định tuyến vòng Dijkstra viền ngoài mà không cần sửa firmware AGV. Cơ chế xóa vật cản theo nguyên tắc *fail-safe*: **không tự xóa** khi gặp scan rỗng/sụt gói USB LD14, khi robot đang che vùng vật cản, hoặc khi phát hiện bất kỳ vật che khuất hẹp nào (kể cả cột `r = 3 cm`) nằm trên đường ngắm `±5°` / hành lang `±8 cm`; chỉ xóa khi có `≥ 2` tia xuyên qua tâm vật cản cũ trong nón hẹp `±4°` suốt 5 khung liên tiếp. *(Lưu ý: đây là lớp định tuyến tham khảo, không thay thế lớp an toàn proximity guard và watchdog.)*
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
| Phép đo đối chứng Ground Truth (`GT_X`, `GT_Y`) | 0 / 78 *(đo bổ sung 20/12)* | 0 / 78 *(đo bổ sung 20/12)* |

> **Giới hạn phương pháp luận của bộ 156 chặng ngày 13/12:**
> 1. Sai số trên là độ lệch theo hệ tọa độ **SLAM tự ước lượng** (đã được bổ sung đối chứng vật lý độc lập `20 điểm` ngày 20/12 ở mục **1b** ngay bên dưới; công cụ đo ArUco nằm tại [`tools/ground_truth_aruco.py`](tools/ground_truth_aruco.py)).
> 2. Đây là **2 lượt hoàn chỉnh tốt nhất ngày 13/12** (trong cùng ngày có 5 lượt thất bại do lệch gá LiDAR và góc đặt `HOME` ngoài ±3°), nên không đồng nhất với độ tin cậy vận hành tổng thể 100%.
> 3. Hai lượt dùng góc bù LiDAR khác nhau (`3,5°` vs `11,2°`, lệch `7,7°`) và chênh lệch sai số chỉ `1,36 mm`, nên **không kết luận** tải 1,3 kg làm robot chính xác hơn — chỉ ghi nhận robot vẫn hoàn thành 78 chặng với thời gian tăng `7,7%`.

#### 1b. Đo đối chứng Ground Truth vật lý độc lập bằng thước thép (20/12/2026)
Đo độc lập trên **20 điểm dừng** (`5 trạm × 2 điều kiện tải × 2 vòng lặp`, thước thép vạch `1 mm`, độ bất định đọc thực tế **`±5 mm`** do đa số số đọc làm tròn theo `cm`, đo từ tâm dấu `+` băng keo đến tâm trục 2 bánh `base_link`), khóa song song `arrival.settled.pose` từ Nav2 (`20/20` cặp đối chiếu đầy đủ). Chi tiết dữ liệu gốc tại [`docs/ground_truth/physical_gt_20261220.csv`](docs/ground_truth/physical_gt_20261220.csv) và phân tích đầy đủ (gồm so sánh Trước/Sau hiệu chuẩn LiDAR `-1,7°`) tại [`docs/ground_truth/physical_gt_20261220_report.md`](docs/ground_truth/physical_gt_20261220_report.md):

| Điều kiện (`n = 20`) | `GT Mean ± SD` (cm) | `GT Median / RMSE / P95 / Max` (cm) | `GT ≤ 6 cm` | `SLAM Mean ± SD` (cm) | `Diff (e_SLAM−e_GT)` / `MAE` (cm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Không tải (`0 kg`, `n=10`)** | **3,09 ± 1,99** | 2,86 / 3,62 / 6,71 *(Max)* / 6,71 | 9/10 (90%) | 2,47 ± 0,83 | `-0,62 / 1,61` |
| **Có tải (`1,3 kg`, `n=10`)** | **3,23 ± 2,08** | 3,74 / 3,78 / 5,66 *(Max)* / 5,66 | 10/10 (100%) | 2,80 ± 1,23 | `-0,43 / 1,97` |
| **Tổng hợp (`All`, `n=20`)** | **3,16 ± 1,98** | **3,18 / 3,70 / 5,66 / 6,71** | **19/20 (95%)** | **2,63 ± 1,04** | **`-0,53 / 1,79`** |

- **So sánh cấu hình Trước vs. Sau hiệu chỉnh đồng thời (Before vs. After):** Bộ cấu hình sau hiệu chỉnh đồng thời 3 yếu tố (`LIDAR_FIX_YAW_DEG +11,2° → -1,7°`, `lookahead_dist 0,36 → 0,24 m`, và cập nhật lại tọa độ mục tiêu 5 trạm đích theo tâm dấu `+` trên sàn) giúp giảm `GT Mean` từ **`6,76 cm → 3,16 cm` (`−53,3%`, Welch `p = 0,0012`)** và giảm độ nhảy `map→odom` từ **`6,30 cm`** *(ghi nhận từ nhật ký bay cục bộ `flight_20261220_142218.jsonl`, không lưu trong Git do dung lượng 14 MB)* xuống **`0,52 cm`** *(tính trực tiếp từ 19/20 dòng tự khóa trong CSV sau sửa)*. Do 3 biến đổi đồng thời, đây là so sánh cấu hình tổng thể chứ không quy kết đơn biến cho riêng LiDAR (dữ liệu trước sửa lưu tại [`docs/ground_truth/physical_gt_20261220_pre_calibration.csv`](docs/ground_truth/physical_gt_20261220_pre_calibration.csv)).
- **Giới hạn & kiểm định thống kê nêu rõ:** Đây là đánh giá độ chính xác lặp lại vòng kín (*closed-loop repeatability*) trên `n = 20` điểm trong một phiên định vị (Bootstrap 95% CI cho `GT Mean`: **`[2,33; 4,02] cm`**; Wilcoxon không tải vs `1,3 kg`: `p = 0,73` — chưa thấy ảnh hưởng tải trọng). Thước tay chỉ ghi độ lớn `|Δx|, |Δy|` không dấu (độ bất định đọc `±5 mm`), nên `Diff`/`MAE` là hiệu độ lớn vô hướng và chặn sai số định vị 2D nằm trong `[1,79; 5,79] cm`; `Pearson r = +0,141 (p = 0,55)` cho thấy sai số SLAM tự báo không dự báo được sai số vật lý từng điểm. `1/20` điểm chụp SLAM thủ công (`MANUAL_CAPTURE` ở `DE_DO_2`, tách riêng `19/20` điểm tự động: `GT Mean = 3,32 ± 1,89 cm`, `18/19 = 94,7% ≤ 6 cm`).

![Phân bố tích lũy sai số dừng AMR-01](docs/thesis_motion_20261213/fig1_ecdf_sai_so.png)

### 2. Điều phối & Chống va chạm 2 Robot (Tách rõ Thực nghiệm thật vs. Mô phỏng)

- **Thực nghiệm trên robot thật (`warehouse_arena`, 15/12 – 20/12/2026):**
  - **Lượt hoàn chỉnh trên bản cuối sau đồng bộ tọa độ affine (`2026-12-20 21:39:41`, `collision_suite`):** Đạt **5/5 kịch bản** (`station_lock`, `center_mutex`, `proximity_yield`, `bent_swap_90`, `center_block_reverse`) trong `221,8 s`, khoảng cách tâm–tâm nhỏ nhất từng bài `0,41 / 0,69 / 0,51 / 0,53 / 0,52 m`, **`0` va chạm**, `0` phanh khẩn AGV. *(Lượt lặp lại thứ hai lúc `21:47:13`: Bài 1 `0,62 m` và Bài 2 `0,79 m` PASS, Bài 3 dừng an toàn do sụt gói USB LD14 trễ `1,53–2,68 s`, `0` va chạm.)*
  - **Lượt hoàn chỉnh giai đoạn trước (`2026-12-17 21:38:40`, `collision_suite`):** Đạt **5/5 kịch bản** trong `192,3 s`, khoảng cách tâm–tâm nhỏ nhất từng bài `0,43 / 0,49 / 0,51 / 0,56 / 0,70 m`.
  - **Thực nghiệm chia sẻ bản đồ vật cản cố định LiDAR (`AMR-01 → LINE-01`, `2026-12-20 21:25–21:37`):** Đặt thùng vật cản thực tế tại `CENTER` → `AMR-01` chiếu LiDAR khóa đúng 4 cạnh chữ `+` (`8–14` tia/cạnh, `0` báo giả trên 4 cạnh viền ngoài) → `LINE-01` tự vòng viền ngoài (`DE_DO_1 → DE_DO_3`, `off_line = False`, `in_center = False`, `peer_dist = 0,81 m`) → khi gỡ vật cản, hệ thống tự xóa `8/8` cạnh và `LINE-01` chạy thẳng vào `CENTER`.
  - **Tổng hợp toàn bộ lượt chạy phát triển cục bộ (không ẩn lượt lỗi):** Giai đoạn `15/12–18/12` (`25` lượt: `2 PASSED`, `21 FAILED`, `2 ABORTED` xuyên suốt quá trình tinh chỉnh, trong đó từng ghi nhận `min_dist = 0,290 m` dưới ngưỡng `0,36 m` trước các bản vá `finalv1.1/v1.2`) ghi nhận **55 mẫu phanh khẩn vật lý của `LINE-01`**: độ trễ dừng TB `338 ms` (P95 `407 ms`, max `2203 ms`), quãng trượt phanh TB `0,052 m` (P95 `0,128 m`, max `0,244 m`). *(Các bản ghi JSON cục bộ được loại khỏi Git qua `.gitignore`; dùng `py -3.11 scripts/summarize_fleet_reports.py` để tổng hợp lại.)*
- **Mô phỏng phản biện phần mềm (tái lập được 100% từ repo này, `seed = 7`):**
  Chạy `py -3.11 scripts/simulate_fleet_adversarial.py` trực tiếp trên `FleetCoordinator` + `fleet_routing` + `NavigationState` thật (3 dải tốc độ `0,12 / 0,28 / 0,35 m/s`, quán tính trượt phanh `0,14–0,18 m`, trễ hủy bridge `0,3–1,0 s`, trễ khởi động Nav2 `0,8 s`, nhiễu pose `±1 cm`):
  - **Ma trận AGV di chuyển (960 kịch bản):** `780` hoàn thành, `180` chặn đúng trùng trạm đích, **`0` deadlock**, **`0` ca `< 0,36 m`**, `min_dist = 0,445 m`, `max_agv_wait = 6,45 s`.
  - **Ma trận né AGV đỗ yên (60 kịch bản — toàn bộ tổ hợp `5×4×3` trạm phân biệt):** `60/60` hoàn thành, **`0` deadlock**, **`0` ca `< 0,36 m`**, `min_dist = 0,539 m`.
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

> *Xác minh vòng kín thực tế trên `AMR-01` (20/12/2026 `22:03–22:04`, nhiệm vụ `AI-0016`):* Camera Pi 5 chụp khay mica nhận diện `triangular_prism` (`98,53%`) → tự lưu ảnh bằng chứng `PICKUP` (`AUTO_VERIFIED`, `16,3 KB`) → `AMR-01` tự chạy tới `DE_DO_3` trong `13 s` → AI xác nhận dỡ hàng `2/2` khung hình liên tiếp → tự lưu ảnh `DELIVERY` (`AUTO_VERIFIED`, `12,0 KB`) → cộng tồn kho `DE_DO_3: 5 → 6` → `COMPLETED` và tự quay về `HOME` (`SUCCEEDED`).
> *Giới hạn:* Tập đánh giá đóng băng chỉ gồm **27 ảnh từ 3 vật thể vật lý** trên khay đen Station A (chụp bằng Android `3472×3472`), chưa phải tập kiểm thử độc lập đa vật thể và cần mở rộng đánh giá định lượng domain shift sang khay mica trắng mờ trên `AMR-01`.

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
├── testing_evidence/          # Minh chứng mã nguồn công cụ đo Ground Truth, benchmark Nav2, 6 bài test 2 robot & CV batch
├── docs/                      # CAD 3D (cad_renders/), số liệu khóa luận (thesis_motion_20261213/), ground_truth/
├── start_web.ps1              # Khởi động 1-Click trên Windows (Backend Dual + Frontend)
└── start_web.bat              # Shortcut gọi nhanh start_web.ps1
```

---

## Hướng dẫn cài đặt & vận hành từ bản clone sạch

### Yêu cầu môi trường
- **Windows 10/11 (máy điều khiển):** Python `3.11`, Node.js `20` / `22`, npm, PlatformIO CLI (nếu build firmware).
- **Raspberry Pi 5 (`AMR-01`):** Ubuntu 24.04 + **ROS 2 Jazzy**.

### 1. Cài đặt & khởi tạo CSDL sạch (`warehouse_arena`)

```powershell
# Cài phụ thuộc Backend (vận hành)
Set-Location F:\SLAM_KLTN_FINAL\web\backend
py -3.11 -m pip install -r requirements.txt

# Hoặc cài kèm công cụ kiểm thử (pytest, pyserial) để chạy toàn bộ test suite:
# py -3.11 -m pip install -r requirements-dev.txt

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

Script khởi chạy đồng thời **Backend** (`run_dual_server.py`: chạy song song HTTP `:8000` + HTTPS `:8443` khi đã có sẵn `web/backend/certs/server.crt` & `server.key`, hoặc tự rơi về HTTP `:8000` nếu chưa tạo chứng chỉ TLS) và **Frontend Vite** (`:5173`).

> **Tạo chứng chỉ TLS cục bộ (tùy chọn, nếu dùng HTTPS `:8443` cho PhoneCameraAGV):**
> ```powershell
> New-Item -ItemType Directory -Force web\backend\certs | Out-Null
> openssl req -x509 -newkey rsa:2048 -nodes -days 365 -keyout web\backend\certs\server.key -out web\backend\certs\server.crt -subj "/CN=wrms-local"
> ```
>
> **Tùy chọn bảo mật môi trường LAN/triển khai:**
> - `WRMS_FLEET_API_TOKEN`: bật middleware xác thực toàn cục (trước cả bước parse body → trả `401`) cho toàn bộ route ghi (`POST/PUT/PATCH/DELETE /api/*` trừ các route thiết bị có xác thực riêng) và `/ws/fleet/agv`. Nếu không đặt khi lắng nghe `0.0.0.0`, backend sẽ in cảnh báo bảo mật ngay lúc khởi động. Trên Frontend, ưu tiên nhập token lúc chạy qua `localStorage.setItem("wrms_fleet_token", ...)` (tránh nhúng cứng `VITE_FLEET_API_TOKEN` vào bundle tĩnh khi triển khai công khai).
> - `WRMS_ROS_BRIDGE_TOKEN`: xác thực toàn bộ đường giao tiếp của Pi 5 (`POST /api/ros/state|map|pose|scan-points|hardware-telemetry|navigation/command/*/status|navigation/path|real-maps/command/*/result|map-session/status` và toàn bộ route lấy lệnh `GET /api/ros/*/command`); nếu không đặt sẽ kế thừa `WRMS_FLEET_API_TOKEN`. `start_robot.sh` tự nạp các khóa hợp lệ theo allowlist từ `pi_bringup/backend.env` (chặn biến hệ thống/lệnh như `LD_*`, `PYTHON*`, `PATH`, `*_CMD`, không ghi đè biến truyền từ CLI) và `web_bridge_node.py` tự đính kèm header `X-Ros-Token`.
> - `WRMS_ADMIN_TOKEN`: tách riêng quyền dùng cờ `force=true` vượt khóa xung đột / hủy cưỡng bức *(không cờ `force` nào vượt qua được chốt E-STOP toàn đội)*.
> - `WRMS_CORS_ORIGINS` / `WRMS_ALLOW_CLOUDFLARE_TUNNEL=1`: chỉ định origin bổ sung khi truy cập từ máy khác trong LAN hoặc qua Cloudflare Tunnel.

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

*(Cài đặt môi trường kiểm thử bằng `pip install -r web/backend/requirements-dev.txt`.)*

| Bộ kiểm thử | Lệnh chạy | Kết quả xác minh |
| :--- | :--- | :--- |
| Kiểm tra bí mật & vệ sinh repo | `py -3.11 scripts/check_repo_hygiene.py` | **PASS** (`576` file tracked, 0 file nhạy cảm, 0 private key / token cứng ở `HEAD`) |
| Backend đầy đủ (`web/backend/tests`, cô lập DB qua `conftest.py`) | `py -3.11 -m pytest tests -q --tb=short -p no:cacheprovider` | **272 passed, 3 skipped** *(clean clone; `273 passed, 2 skipped` khi có local `logs/benchmarks/nav_20261209_*`; không ghi vào `data/wrms.db`)* |
| Backend CI nhẹ không cần `torch` | `pytest tests/test_navigation.py ... test_warehouse_ops.py` | **116 passed, 0 failed** *(tách lazy-import `cv_recognition.py`, `tray_config.py`, `vision_test.py`)* |
| Frontend WMS Tests, Audit & Vite Build | `node --test (Get-ChildItem web/src -Recurse -Filter *.test.js)` · `npm audit` · `npm run build` | **35 passed, 0 failed** · `npm audit` **0 vulnerabilities** (`vite 7.3.8`) · Build sạch (`480,30 kB`) |
| Công cụ kiểm thử lưu trữ (`testing_evidence/`) | `node --test (Get-ChildItem testing_evidence/web_tools -Recurse -Filter *.test.js)` | **19 passed, 0 failed** *(JS thuần; xem ghi chú commit tái lập trong `testing_evidence/README.md`)* |
| Firmware Python Tests (`firmware/tests`) | `py -3.11 -m pytest firmware/tests -q --tb=short -p no:cacheprovider` | **152 passed** (224 subtests, cần `pyserial`) |
| CV Package (`cv_package/tests`) | `py -3.11 -m pytest cv_package/tests -q` | **18 passed** |
| CV Inference, Tools & Pi Bringup | `py -3.11 -m pytest cv_inference/tests tools pi_bringup/test -q` | **83 passed, 3 skipped** *(tùy chọn `cv_eval` không đi kèm)* |
| ROS 2 Pure-Python (`ros2_ws`: `amr_hardware`, `web_bridge`, `amr_exploration`) | `pytest` với `PYTHONPATH` từng package (bỏ qua test cần `nav_msgs`/`action_msgs`) | **272 passed** (`117 + 130 + 25`) |
| Mô phỏng phản biện 2 robot (`seed = 7`) | `py -3.11 scripts/simulate_fleet_adversarial.py` | **960 + 60 ca: 0 deadlock, 0 ca `< 0,36 m` (`min_dist = 0,445 / 0,539 m`)** |

*(Ghi chú môi trường: `tests/test_demo_import.py`, `tests/test_hybrid_vision_api.py` (khi thiếu `dataset_v5b`), `tests/test_nav_benchmark.py` (mục CSV cục bộ ngày 09/12) và `cv_inference/tests/test_evaluator.py` tự động `skip` trên bản clone sạch; các bài test cần ROS 2 Jazzy `nav_msgs`/`action_msgs` là `web_bridge/test/test_navigation_safety.py` và `amr_exploration/test/test_frontier_explorer_logic.py`.)*

---

## Giới hạn kỹ thuật, An toàn & Hướng phát triển (Future Work)

- **Không phải chuẩn an toàn công nghiệp:** Đây là hệ thống mẫu nghiên cứu khóa luận; vận hành thực tế vẫn cần công tắc dừng khẩn cơ khí (mechanical E-STOP) và mạch cắt nguồn độc lập theo ghi chú trong `firmware/src/main.cpp`.
- **Single Point of Failure & Độ trễ polling (`web_bridge`):** Bộ điều phối chạy tập trung trong RAM trên máy Windows và `web_bridge` poll HTTP chu kỳ `0,20–0,25 s` (tương đương ~`4–5 cm` quãng đường ở `0,20 m/s` trước khi tính độ trễ mạng/phanh). Nếu mất kết nối backend, `LINE-01` có watchdog `5 s`, còn `web_bridge` trên `AMR-01` hiện chưa tự hủy goal Nav2 khi mất backend kéo dài (hướng phát triển: bổ sung watchdog hủy goal cục bộ sau khi đo kiểm thực tế độ trễ Wi-Fi trên ROS 2 Jazzy).
- **Trạng thái E-STOP trong RAM & Đồng hồ nội bộ:** `_estop_state` lưu trong RAM của backend (khởi động lại backend sẽ mất chốt trong RAM; phía `AMR-01` vẫn có `STARTUP_ESTOP` ở ESP32 nhưng `LINE-01` chưa lưu bền vững); bộ điều phối sử dụng `time.time()` cho cửa sổ thời gian (hướng phát triển: lưu chốt E-STOP bền vững qua SQLite và chuyển cửa sổ đo sang `time.monotonic()`).
- **Firmware & Cấu hình Nav2 trên phần cứng thật:** Firmware ESP32-S3 hiện giám sát lệnh qua UART timeout `500 ms` (`ROS2_CMD_TIMEOUT_MS`), chưa bật hardware task watchdog `esp_task_wdt` (cần kiểm chứng trực tiếp trên phần cứng để tránh boot-loop); `pi_bringup/nav2_real.yaml` đã cấu hình `collision_monitor` (`VelocityPolygonStop` trên `/scan_fixed`) và giữ nguyên `transform_tolerance: 1.0 s` đúng theo cấu hình thực nghiệm đã đo.
- **Triển khai Web sản xuất & Kênh `/ws`:** Script `start_web.ps1` phục vụ nhanh giao diện qua Vite dev server (`vite 7.3.8`, `0` lỗ hổng `npm audit`) và kênh `/ws` chỉ phát telemetry một chiều (read-only) trong mạng LAN. Khi triển khai lâu dài nên phục vụ gói tĩnh `web/dist` trực tiếp qua FastAPI/reverse proxy (bỏ `allowedHosts: [".trycloudflare.com"]`) và bổ sung xác thực subprotocol cho `/ws`.
- **Bảo mật kho mã nguồn:** Các tệp nhạy cảm (`.env`, `pi_bringup/backend.env`, `firmware/include/wifi_secrets.h`, `web/backend/certs/`, `web/backend/data/phone_camera_devices.json`, `web/backend/data/agv_camera.json`, `logs/*.jsonl`, `web/backend/data/task_proofs/`, `web/backend/data/fleet_test_reports/`, `*.db-wal`, `*.db-shm`) đều bị loại trừ qua [`.gitignore`](.gitignore) và kiểm tra tự động ở `HEAD` bằng [`scripts/check_repo_hygiene.py`](scripts/check_repo_hygiene.py) (quét cả private key PEM lẫn token/HMAC mẫu cứng). *(Ghi nhận minh bạch: cặp chứng chỉ TLS cũ từng bị commit ở `ed34795..d81da98` và chuỗi default token/HMAC cũ trong `pi_bringup/amr_iot_bridge.py` ở `09d9d5f..94dc18b` đều đã được gỡ khỏi `HEAD`; trước khi triển khai dài hạn cần xoay khóa/CA/token mới trên thiết bị thực tế và có thể đính kèm các tệp dữ liệu lớn như bản đồ `warehouse_arena`, 27 ảnh CV và nhật ký thực nghiệm lên mục GitHub Releases.)*
