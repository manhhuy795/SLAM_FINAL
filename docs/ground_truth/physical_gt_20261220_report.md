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

*(Lưu ý ký hiệu: thước thép chỉ đo độ lớn không dấu `|Δx|, |Δy|`, nên cột `GT_X_m`, `GT_Y_m` trong CSV để trống có chủ đích; `Bias (SLAM−GT)` và `MAE |SLAM−GT|` dưới đây là **hiệu độ lớn vô hướng** giữa `e_SLAM` và `e_GT`, không phải bias vector 2D. Với nhóm `n = 10`, phân vị `P95` trùng với giá trị `Max`.)*

| Nhóm điều kiện | `n` | `GT Mean ± SD` (cm) | `GT Median` (cm) | `GT RMSE` (cm) | `GT P95` (cm) | `GT Min / Max` (cm) | `GT ≤ 6 cm` | `SLAM Mean ± SD` (cm) | `Diff (e_SLAM−e_GT)` (cm) | `MAE \|e_SLAM−e_GT\|` (cm) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **Không tải (`0 kg`)** | 10 | **3,09 ± 1,99** | 2,86 | 3,62 | 6,71 *(Max)* | 0,42 / 6,71 | 9/10 (90%) | 2,47 ± 0,83 | `-0,62` | **1,61** |
| **Có tải (`1,3 kg`)** | 10 | **3,23 ± 2,08** | 3,74 | 3,78 | 5,66 *(Max)* | 0,00 / 5,66 | 10/10 (100%) | 2,80 ± 1,23 | `-0,43` | **1,97** |
| **Tổng hợp (`All`)** | **20** | **3,16 ± 1,98** | **3,18** | **3,70** | **5,66** | **0,00 / 6,71** | **19/20 (95%)** | **2,63 ± 1,04** | **`-0,53`** | **`1,79`** |

*(Khoảng tin cậy Bootstrap 95% cho `GT Mean` tổng hợp: **`[2,33; 4,02] cm`**; cluster theo trạm: `[2,69; 3,65] cm`. Độ ổn định định vị trên 19 lượt tự khóa `arrival.map_odom_tf_jump_cm`: trung bình **`0,52 cm`**, **`14/19` lượt = `0,00 cm`**, max `3,28 cm`.)*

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

## 4. So sánh cấu hình Trước vs. Sau hiệu chỉnh đồng thời (Before vs. After)

> **Lưu ý phương pháp luận quan trọng:** Hai lượt đo Trước và Sau thay đổi **đồng thời 3 yếu tố**: (1) góc bù ngoại tham số LiDAR `+11,2° → -1,7°`, (2) tham số bộ điều khiển `lookahead_dist 0,36 → 0,24 m`, và (3) cập nhật lại tọa độ mục tiêu `Target_X/Y` của 5 trạm theo đúng tâm dấu `+` băng keo trên sàn sau khi chỉnh LiDAR (dịch chuyển `3,2–10,0 cm` so với bộ tọa độ cũ). Do đó bảng dưới đánh giá **hiệu quả tổng thể của bộ cấu hình mới so với cấu hình cũ** (Welch `p = 0,0012`), **không phải ablation đơn biến** và không quy kết toàn bộ mức giảm `−53,3%` cho riêng một yếu tố duy nhất. Giá trị `TF_jump = 6,30 cm` ở cột Trước lấy từ phân tích nhật ký bay `flight_20261220_142218.jsonl` (`157` bước nhảy), không nằm trong cột CSV trước hiệu chỉnh.

| Chỉ số (`n = 20` điểm đo thước độc lập) | Cấu hình trước (`+11,2°`, `lookahead 0,36 m`, target cũ) | Cấu hình sau (`-1,7°`, `lookahead 0,24 m`, target đã chỉnh) | Mức thay đổi |
|---|---:|---:|---:|
| `GT Mean` (cm) | `6,76` | **`3,16`** | **-53,3%** *(Welch `p = 0,0012`)* |
| `GT SD` (cm) | `4,02` | **`1,98`** | **-50,7%** |
| `GT RMSE` (cm) | `7,81` | **`3,70`** | **-52,6%** |
| `GT P95 / Max` (cm) | `12,00 / 15,79` | **`5,66 / 6,71`** | **-52,8% / -57,5%** |
| Đạt chuẩn `GT ≤ 6 cm` | `10/20 (50%)` | **`19/20 (95%)`** | **+45 điểm %** |
| `SLAM Mean` (cm) | `5,60` *(17/20 cặp)* | **`2,63`** *(20/20 cặp)* | **-53,0%** |
| `Diff (e_SLAM−e_GT)` / `MAE` (cm) | `-1,66 / 2,97` | **`-0,53 / 1,79`** | Dưới `0,6 ô` bản đồ |
| Nhảy `map→odom` (`TF_jump`) | `6,30` *(flight log, max `17,23`)* | **`0,52`** *(arrival log, max `3,28`)* | **Giảm 12×** |
| Trạm `DE_DO_3` (`GT Mean`) | `11,20` | **`3,64`** | **-67,5%** |
| Lỗi `Goal failed` tại `DE_DO_2` | `2/4 (50%)` | **`0/4 (0%)`** | Triệt tiêu |

---

## 5. Kết luận khoa học và phân tích kiểm định nghiêm ngặt
1. **Xác thực độc lập độ chính xác lặp lại `~3 cm`:** Phép đo độc lập bằng thước thép cho `GT Mean = 3,16 ± 1,98 cm` (Bootstrap 95% CI **`[2,33; 4,02] cm`**, `Median = 3,18 cm`, `RMSE = 3,70 cm`, `19/20 = 95% ≤ 6 cm`), tương đồng với kết quả tự ước lượng SLAM `156` chặng ngày 13/12 (`3,11 cm` không tải / `2,98 cm` tải `1,3 kg`). Hiệu độ lớn tuyệt đối trung bình `MAE(|e_SLAM − e_GT|) = 1,79 cm` (`e_SLAM − e_GT = -0,53 cm`), nhỏ hơn kích thước `1 ô lưới` (`3 cm/pixel`) của bản đồ SLAM Toolbox.
2. **Chặn trên/dưới cho sai số định vị 2D có dấu (`‖p_SLAM − p_GT‖₂`):** Do phép đo tay chỉ ghi độ lớn `|Δx|, |Δy|` (không gắn dấu hướng trục), từ bất đẳng thức tam giác thu được chặn cho sai số định vị 2D trung bình trong khoảng **`[1,79; 5,79] cm`** (`|e_SLAM − e_GT| ≤ ‖p_SLAM − p_GT‖₂ ≤ e_SLAM + e_GT`). Tương quan tuyến tính giữa hai độ lớn sai số là **`Pearson r = +0,141 (p = 0,55)`** (`+0,231` trên `n = 19` điểm tự động) — không có ý nghĩa thống kê, chứng minh **sai số tự báo của SLAM không dự báo được sai số vật lý từng điểm** và khẳng định sự cần thiết của phép đo ground truth độc lập (cùng hiệu ứng thu hẹp dải trong ngưỡng dừng `6 cm` và nhiễu đọc thước `±5 mm`).
3. **Ảnh hưởng thực tế của tải trọng `1,3 kg`:** Sai số vật lý thay đổi từ `3,09 cm` (`0 kg`) sang `3,23 cm` (`1,3 kg`, chênh `+1,4 mm`, kiểm định Wilcoxon ghép cặp **`p = 0,73`** — không phát hiện khác biệt có ý nghĩa thống kê ở cỡ mẫu `n = 10` mỗi nhóm), với `10/10` lượt có tải đều đạt `≤ 6 cm` (`Max = 5,66 cm`).
4. **Cải thiện tổng thể cấu hình Trước vs. Sau:** Hiệu chỉnh đồng thời góc gắn LiDAR `-1,7°`, `lookahead_dist = 0,24 m` và bộ tọa độ 5 trạm giúp giảm sai số dừng vật lý từ `6,76 cm → 3,16 cm` (`−53,3%`, Welch `p = 0,0012`) và triệt tiêu lỗi `Goal failed` tại `DE_DO_2` (`2/4 → 0/4`). Để tách riêng đóng góp của từng biến, cần thực hiện ablation đơn biến (giữ cố định target) ở nghiên cứu mở rộng.
5. **Giới hạn công khai trung thực:**
   - Do tọa độ mục tiêu `Target_X/Y` của 5 trạm được đo lại trên chính hệ mốc băng keo sau khi hiệu chuẩn LiDAR `-1,7°`, bộ số liệu này đánh giá **độ chính xác lặp lại vòng kín vật lý (*closed-loop physical repeatability*)** trong một phiên định vị liên tiếp (`n = 20`), chưa phải kiểm thử đa phiên tắt/mở máy dài ngày.
   - Độ bất định đọc thước thực tế là **`±5 mm`** (78% số đọc theo trục làm tròn đến `1 cm`); mô phỏng nhiễu đọc `±0,5 cm` cho thấy tỉ lệ `≤ 6 cm` là `19/20` với xác suất ~75% và `≤ 18/20` với ~25%.
   - `1/20` điểm (`DE_DO_2`, tải `1,3 kg`, vòng 1) được chụp SLAM bằng nút `MANUAL_CAPTURE` (`e_GT = 0,00 cm` trong ngưỡng `±5 mm`). Kiểm tra độ nhạy khi loại riêng điểm này (`n = 19` điểm tự động hoàn toàn): **`GT Mean = 3,32 ± 1,89 cm`**, **`18/19 (94,7%) ≤ 6 cm`**, `Diff = -0,74 cm`, `MAE = 1,70 cm`.
