# Báo cáo Thực nghiệm Đo Ground Truth Vật Lý Độc Lập — AMR-01 (20/12/2026)

## 1. Thiết lập thực nghiệm và phương pháp đo
- **Robot thử nghiệm:** `AMR-01` (Raspberry Pi 5, ROS 2 Jazzy, SLAM Toolbox `localization` độ phân giải bản đồ `0,03 m/ô`, EKF `20 Hz` + `/odom_slip_aware` + IMU, Nav2 Regulated Pure Pursuit với `xy_goal_tolerance = 0,06 m`, `lookahead_dist = 0,24 m`, `min_lookahead_dist = 0,17 m` — trùng khớp `SHA-256` với bản benchmark 156 chặng ngày 13/12).
- **Hiệu chuẩn gá LiDAR trước đo (`tools/calibrate_lidar_mount.py`):** chạy trên `158` lần hiệu chỉnh SLAM của nhật ký `flight_20261220_142218.jsonl`, giảm RMS sửa lỗi từ `4,5 cm → 1,8 cm` và cập nhật `LIDAR_FIX_YAW_DEG = -1,7°`, `LIDAR_FIX_X = -0,031 m`, `LIDAR_FIX_Y = +0,005 m`.
- **Quy mô phép đo:** `5 trạm` (`HOME`, `CENTER`, `DE_DO_1`, `DE_DO_2`, `DE_DO_3`) × `2 điều kiện tải` (`0 kg` không tải và `1,3 kg` có tải) × `2 vòng lặp` = **`20 điểm dừng vật lý độc lập`**.
- **Hệ mốc tham chiếu vật lý:** Tâm 5 dấu `+` băng keo trên sàn được đo trong khung `map` sau hiệu chuẩn LiDAR (đối xứng `CENTER → DE_DO_2 = 78,4 cm` vs `CENTER → DE_DO_3 = 78,1 cm`, góc giao hai trục `88,26°`):
  - `HOME`: `(0,06; -0,04) m` · `CENTER`: `(0,91; -0,09) m` · `DE_DO_1`: `(1,78; -0,12) m` · `DE_DO_2`: `(0,99; 0,69) m` · `DE_DO_3`: `(0,87; -0,87) m`.
- **Dụng cụ đo độc lập:** Thước thép vạch chia `1 mm` (độ bất định đọc thực tế **`±5 mm`** do `31/40` số đọc theo trục được làm tròn đến `1 cm`, `6/40` đến `0,5 cm`, `3/40` đến `1 mm`), đo độ lệch `Δx, Δy` từ tâm dấu `+` băng keo đến tâm hình học trục hai bánh chủ động (`base_link`) sau khi xe dừng hẳn (`e_GT = √(Δx² + Δy²)`).
- **Tọa độ SLAM đối chứng:** Khóa tự động trực tiếp từ `arrival.settled.pose` của Nav2 (`0,5 s` sau khi dừng hẳn, trước khi người bước vào vùng quét LiDAR) cho **`20/20` điểm** (`19/20` tự động `SUCCEEDED`, `1/20` chụp thủ công `MANUAL_CAPTURE` tại `DE_DO_2` lượt `1,3 kg` vòng 1).
- **Dữ liệu gốc:**
  - Bộ dữ liệu chính thức sau hiệu chuẩn (`20/20` cặp): [physical_gt_20261220.csv](physical_gt_20261220.csv)
  - Bộ dữ liệu đối chứng trước hiệu chuẩn LiDAR (`+11,2°`, `lookahead 0,36 m`): [physical_gt_20261220_pre_calibration.csv](physical_gt_20261220_pre_calibration.csv)

---

## 2. Bảng tổng hợp kết quả chính thức (`n = 20` điểm, đủ `20/20` cặp SLAM–GT)

| Nhóm điều kiện | `n` | `GT Mean ± SD` (cm) | `GT Median` (cm) | `GT RMSE` (cm) | `GT P95` (cm) | `GT Min / Max` (cm) | `GT ≤ 6 cm` | `SLAM Mean ± SD` (cm) | `Bias (SLAM−GT)` (cm) | `MAE \|SLAM−GT\|` (cm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Không tải (`0 kg`)** | 10 | **3,09 ± 1,99** | 2,86 | 3,62 | 6,71 | 0,42 / 6,71 | 9/10 (90%) | 2,47 ± 0,83 | `-0,62` | **1,61** |
| **Có tải (`1,3 kg`)** | 10 | **3,23 ± 2,08** | 3,74 | 3,78 | 5,66 | 0,00 / 5,66 | 10/10 (100%) | 2,80 ± 1,23 | `-0,43` | **1,97** |
| **Tổng hợp (`All`)** | **20** | **3,16 ± 1,98** | **3,18** | **3,70** | **5,66** | **0,00 / 6,71** | **19/20 (95%)** | **2,63 ± 1,04** | **`-0,53`** | **`1,79`** |

*(Ghi chú độ ổn định định vị trên 19 lượt tự khóa `arrival.map_odom_tf_jump_cm`: trung bình **`0,52 cm`**, **`14/19` lượt = `0,00 cm`**, max `3,28 cm`.)*

---

## 3. Phân tích theo từng trạm (`n = 4` điểm/trạm)

| Trạm | `GT Mean` (cm) | `GT Min / Max` (cm) | `SLAM Mean` (cm) | `MAE \|SLAM−GT\|` (cm) |
|---|---:|---:|---:|---:|
| `DE_DO_1` | **2,29** | `0,71 / 5,10` | 1,98 | 1,45 |
| `HOME` | **2,97** | `0,42 / 5,66` | 2,37 | 0,88 |
| `CENTER` | **3,02** | `1,41 / 5,00` | 2,99 | 1,97 |
| `DE_DO_3` | **3,64** | `2,00 / 5,10` | 2,37 | 2,49 |
| `DE_DO_2` | **3,88** | `0,00 / 6,71` | 3,45 | 2,16 |

---

## 4. So sánh Trước vs. Sau hiệu chuẩn LiDAR & Lookahead (Nghiên cứu Ablation)

| Chỉ số (`n = 20` điểm đo thước độc lập) | Trước sửa (`LIDAR_FIX +11,2°`, `lookahead 0,36 m`) | Sau sửa (`LIDAR_FIX -1,7°`, `lookahead 0,24 m`) | Mức cải thiện |
|---|---:|---:|---:|
| `GT Mean` (cm) | `6,76` | **`3,16`** | **-53,3%** |
| `GT SD` (cm) | `4,02` | **`1,98`** | **-50,7%** |
| `GT RMSE` (cm) | `7,81` | **`3,70`** | **-52,6%** |
| `GT P95 / Max` (cm) | `12,00 / 15,79` | **`5,66 / 6,71`** | **-52,8% / -57,5%** |
| Đạt chuẩn `GT ≤ 6 cm` | `10/20 (50%)` | **`19/20 (95%)`** | **+45 điểm %** |
| `SLAM Mean` (cm) | `5,60` *(17/20 cặp)* | **`2,63`** *(20/20 cặp)* | **-53,0%** |
| `Bias (SLAM−GT)` / `MAE` (cm) | `-1,66 / 2,97` | **`-0,53 / 1,79`** | Khớp dưới `0,6 ô` bản đồ |
| Nhảy `map→odom` (`TF_jump`) | `6,30` *(max `17,23`)* | **`0,52`** *(max `3,28`)* | **Giảm 12×** |
| Trạm `DE_DO_3` (`GT Mean`) | `11,20` | **`3,64`** | **-67,5%** |
| Lỗi `Goal failed` tại `DE_DO_2` | `2/4 (50%)` | **`0/4 (0%)`** | Triệt tiêu hoàn toàn |

---

## 5. Kết luận khoa học và phân tích kiểm định nghiêm ngặt
1. **Xác thực độc lập độ chính xác `~3 cm`:** Phép đo độc lập bằng thước thép cho `GT Mean = 3,16 ± 1,98 cm` (`Median = 3,18 cm`, `RMSE = 3,70 cm`, `19/20 = 95% ≤ 6 cm`), tương đồng với kết quả tự ước lượng SLAM `156` chặng ngày 13/12 (`3,11 cm` không tải / `2,98 cm` tải `1,3 kg`). Hiệu độ lớn tuyệt đối trung bình `MAE(|e_SLAM − e_GT|) = 1,79 cm` (`Bias = -0,53 cm`), nhỏ hơn kích thước `1 ô lưới` (`3 cm/pixel`) của bản đồ SLAM Toolbox.
2. **Chặn trên/dưới cho sai số định vị 2D có dấu (`‖p_SLAM − p_GT‖₂`):** Do phép đo tay chỉ ghi độ lớn `|Δx|, |Δy|` (không gắn dấu hướng trục), từ bất đẳng thức tam giác thu được chặn chính xác cho sai số định vị 2D trung bình trong khoảng **`[1,79; 5,79] cm`** (`|e_SLAM − e_GT| ≤ ‖p_SLAM − p_GT‖₂ ≤ e_SLAM + e_GT`). Hệ số tương quan tuyến tính giữa hai độ lớn sai số là `Pearson r = +0,141` (`+0,231` trên `n = 19` điểm tự động) — giá trị thấp chủ yếu do hiệu ứng thu hẹp dải giá trị (*range restriction*, hầu hết điểm tập trung trong vùng `1–5 cm` dưới ngưỡng dừng `6 cm` của Nav2) kết hợp bước làm tròn đọc thước `±5 mm`.
3. **Ảnh hưởng thực tế của tải trọng `1,3 kg`:** Sai số vật lý tăng nhẹ từ `3,09 cm` (`0 kg`) lên `3,23 cm` (`1,3 kg`, chênh `+1,4 mm` — nhỏ hơn độ bất định đọc thước `±5 mm`), với `10/10` lượt có tải đều đạt `≤ 6 cm` (`Max = 5,66 cm`).
4. **Bằng chứng tầm quan trọng của hiệu chuẩn ngoại tham số LiDAR:** Chỉ riêng việc hiệu chuẩn lại góc gắn LiDAR từ `+11,2° → -1,7°` và đưa `lookahead_dist` về `0,24 m` đã giảm độ nhảy `map→odom` đi **12 lần** (`6,30 cm → 0,52 cm`) và giảm sai số dừng vật lý đi **hơn một nửa** (`6,76 cm → 3,16 cm`).
5. **Giới hạn công khai trung thực:**
   - Do tọa độ mục tiêu `Target_X/Y` của 5 trạm được đo lại trên chính hệ mốc băng keo sau khi hiệu chuẩn LiDAR `-1,7°`, bộ số liệu này đánh giá **độ chính xác lặp lại vòng kín vật lý (*closed-loop physical repeatability*)** trong một phiên định vị liên tiếp (`n = 20`), chưa phải kiểm thử đa phiên tắt/mở máy dài ngày.
   - Độ bất định đọc thước thực tế là **`±5 mm`** (không phải `±1–2 mm` danh nghĩa của vạch chia thước) do phần lớn số đo được làm tròn theo `cm`.
   - `1/20` điểm (`DE_DO_2`, tải `1,3 kg`, vòng 1) được chụp SLAM bằng nút `MANUAL_CAPTURE` (`e_GT = 0,00 cm` trong ngưỡng `±5 mm`). Kiểm tra độ nhạy khi loại riêng điểm này (`n = 19` điểm tự động hoàn toàn): **`GT Mean = 3,32 ± 1,89 cm`**, **`18/19 (94,7%) ≤ 6 cm`**, `Bias = -0,74 cm`, `MAE = 1,70 cm`.
