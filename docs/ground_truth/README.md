# Ground truth bằng camera trên cao (ArUco)

Mục tiêu: đo vị trí THẬT của robot khi dừng ở mỗi trạm, độc lập với SLAM, để có `GT_X/GT_Y`
trong `arrivals.csv` (paper cần số này; `Settled_Err_cm` chỉ là sai số tự ước lượng).

Cần: 5 marker in từ `aruco_A4.pdf`, 1 điện thoại + chân máy (hoặc kẹp lên giá/trần), thước dây,
băng dính 2 mặt, 4 vật kê (hộp, khối gỗ...) cao bằng nhau.

## 1. In

`aruco_A4.pdf`, in 100 % ("Actual size", tắt "Fit to page"), giấy mờ. Đo lại thước 100 mm ở chân
trang. Cắt theo nét đứt, giữ viền trắng.

## 2. Marker robot (ID 10)

Nhìn từ trên xuống, mũi robot hướng lên trên hình:

```
                 mũi robot (+X)
                      ▲
        ┌─────────────┼─────────────┐  ← mép trước mica (+21 cm)
        │             │             │
        │       ┌─────────┐         │
        │       │ ID 10   │ ──►     │   mũi tên +X in trên giấy chỉ về MŨI robot
        │       │ (10 cm) │         │   (xoay tờ giấy 90° so với hình in: mũi tên
        │       └─────────┘         │    nằm ngang trên giấy nhưng phải trùng trục dọc robot)
  TRÁI  │             ● tâm LiDAR   │  PHẢI
  (+Y)  │                           │  (−Y)
        └───────────────────────────┘  ← mép sau (−6 cm)
```

- Dán phẳng giữa mặt mica tầng 3, mũi tên song song trục dọc robot, chỉ về mũi. Không cần
  tâm marker trùng tâm LiDAR.
- Đo bằng thước từ tâm LiDAR tới tâm marker (giao điểm 4 vạch chia giữa cạnh):
  `dx` = bao nhiêu mm về phía MŨI (âm nếu về phía sau), `dy` = bao nhiêu mm về bên TRÁI
  (âm nếu bên phải). Ghi vào `robot_marker_offset_mm: [dx, dy]`.
- Đo chiều cao mặt marker so với sàn → `marker_height_mm` (ví dụ 250).
- Khi chạy đo ground truth: khay trống, không để vật che marker.

## 3. Bốn marker góc (ID 0, 1, 2, 3)

```
            0 ●───────────────────────● 1
              │  ┌─────────────────┐  │
              │  │                 │  │      đánh số THEO CHIỀU KIM ĐỒNG HỒ
              │  │   sa bàn robot  │  │      nhìn từ trên xuống,
              │  │   chạy bên trong│  │      0 = góc gần HOME
              │  │ HOME            │  │
              │  └─────────────────┘  │
            3 ●───────────────────────● 2
```

- Đặt mỗi marker trên một vật kê **cao đúng bằng marker robot** (± 5 mm), ngay **ngoài** vùng
  robot chạy, mặt marker nằm ngang. Lý do: camera nhìn xiên, marker ở độ cao khác nhau sẽ lệch
  vài cm ở rìa (thị sai). Script kiểm tra lại: nếu marker robot hiện ra khác 100 mm nhiều, nó báo.
- Hướng xoay của marker góc không quan trọng, chỉ cần đúng số thứ tự.
- Đo bằng thước dây khoảng cách giữa TÂM các marker góc: 4 cạnh `01, 12, 23, 30` và 2 đường chéo
  `02, 13` → điền vào `corner_distances_mm` trong `gt_config.yaml`. Script báo sai số khép kín;
  > 10 mm thì đo lại.
- Không xê dịch marker góc và camera trong suốt lượt chạy.

## 4. Camera

- Điện thoại úp xuống, càng cao càng tốt (≥ 1.8 m), thấy đủ 4 marker góc. Khóa xoay màn hình,
  tắt chống rung (OIS/EIS), khóa lấy nét và phơi sáng (chạm-giữ trên màn hình).
- Quay 1080p, 30 fps. Bật quay trước khi bấm chạy SUITE_ALL_X3, tắt sau khi xong.
- Đồng hồ điện thoại để chế độ tự động (giờ mạng); script tự tìm phần lệch còn lại.

## 5. Chạy

```powershell
py -3.11 tools\ground_truth_aruco.py --video D:\gt\run1.mp4 `
    --run logs\benchmarks\nav_<giờ>_SUITE_ALL_X3 --config docs\ground_truth\gt_config.yaml
```

Kết quả nằm trong thư mục run (không sửa `arrivals.csv`):
- `arrivals_gt.csv`: thêm `GT_X/GT_Y` (khung map), `GT_Yaw`, `GT_Err_cm` (sai số THẬT so với
  đích), `Loc_Err_cm` (pose SLAM so với thật = sai số định vị), `GT_Marker_mm`.
- `ground_truth.json`: độ lệch đồng hồ, phép căn khung sa bàn→map, thống kê.
- `gt_trajectory_tum.txt`: quỹ đạo thật dạng TUM cho `evo`.

Nếu không đọc được giờ bắt đầu trong video, thêm `--video-start 2026-12-11T09:00:00+07:00`
(giờ bấm quay). Nếu dò đồng hồ thất bại, tăng `--search-s 600`.

Lưu ý phương pháp: khung sa bàn được căn sang khung map bằng phép biến đổi cứng (xoay + tịnh tiến,
không co giãn) khớp bình phương tối thiểu trên toàn bộ các điểm dừng, giống cách tính ATE. Nhờ vậy
không cần biết trước vị trí khung map trên sàn; chỉ sai lệch chung (toàn cục) của bản đồ bị hấp thụ,
sai số từng trạm vẫn giữ nguyên.
