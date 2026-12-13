# AMR-01: kết quả dẫn đường không tải và có tải (13/12/2026)

Số liệu và biểu đồ cho khóa luận. Tạo lại bằng lệnh sau, chạy ở thư mục gốc của repo:

```
py -3.11 docs/thesis_motion_20261213/make_figures.py
```

## Điều kiện thử

| | Không tải | Tải 1,3 kg |
|---|---|---|
| Lượt chạy | `nav_20261213_131006_SUITE_ALL_X3` | `nav_20261213_194037_SUITE_ALL_X3` |
| Thời gian | 13:10–13:30 | 19:40–20:01 |
| Kịch bản | 6 bài × 3 vòng = 78 chặng, 5 trạm | giống bên trái |
| Bản đồ, định vị | `warehouse_arena`, slam_toolbox localization, EKF | giống bên trái |
| Số bù gắn LiDAR | 3,5° / −0,030 / 0,012 m | 11,2° / −0,033 / −0,005 m |
| Độ lệch LiDAR còn lại | +1,8° | −3,2° |

Sân thử có kích thước 1,45 × 1,62 m. Nav2 dùng dung sai vị trí đích 6 cm.

## Kết quả (`metrics.csv`)

| Chỉ số | Không tải | Tải 1,3 kg |
|---|---|---|
| Số chặng hoàn thành | 78/78 | 78/78 |
| Sai số dừng trung bình | 3,11 cm | 2,98 cm |
| Trung vị | 2,94 cm | 3,05 cm |
| p95 | 5,52 cm | 5,61 cm |
| Lớn nhất | 6,04 cm | 6,75 cm |
| Số chặng có sai số ≤ 6 cm | 98,7% | 97,4% |
| Số chặng có sai số ≤ 3 cm | 51,3% | 48,7% |
| Sai số trung bình theo vòng (vòng 1 / 2 / 3) | 2,86 / 3,50 / 2,98 cm | 3,08 / 2,84 / 3,01 cm |
| Thời gian trung bình mỗi chặng | 11,9 s | 12,8 s |
| Số lần phục hồi (số chặng có phục hồi) | 6 (2) | 2 (1) |
| Thời gian cả hai bánh đứng yên khi có lệnh chạy | 7,4% | 6,7% |
| Thời gian ít nhất một bánh đứng yên khi có lệnh chạy | 19,0% | 18,5% |
| Lần đứng yên lâu nhất | 1,6 s | 1,6 s |
| Điện áp pin, đầu → cuối lượt | 12,2 → 12,0 V | 12,2 → 12,0 V |
| Số lần firmware báo lỗi | 0 | 0 |

## Biểu đồ

1. `fig1_ecdf_sai_so.png`: phân bố tích lũy sai số dừng, có vạch dung sai 6 cm.
2. `fig2_sai_so_theo_tram.png`: sai số trung bình theo từng trạm.
3. `fig3_sai_so_theo_chang.png`: sai số của từng chặng trong 3 vòng.
4. `fig4_thoi_gian_theo_tram.png`: thời gian trung bình mỗi chặng theo trạm đích.
5. `fig5_banh_dung_yen.png`: tỷ lệ thời gian bánh xe đứng yên dù có lệnh chạy.

## So sánh với firmware cũ

Lượt tham chiếu là lượt tối 12/12 lúc 22:44, chạy firmware cũ với tải 1,3 kg. Lượt này chỉ có 26 chặng, nên chỉ dùng để tham khảo.

| | Firmware cũ, 12/12 | Firmware mới, 13/12 |
|---|---|---|
| Hoàn thành | 26/26 | 78/78 |
| Sai số trung bình | 3,78 cm | 2,98 cm |
| Thời gian mỗi chặng | 16,1 s | 12,8 s |
| Cả hai bánh đứng yên | 13% | 6,7% |
| Ít nhất một bánh đứng yên | 41% | 18,5% |

## Cần nêu rõ trong khóa luận

- **Sai số do robot tự ước lượng.** Đây là độ lệch giữa vị trí SLAM ước lượng khi robot dừng và tọa độ trạm, chưa đo bằng thước hay ArUco. Nên đo đối chứng ít nhất 10 điểm dừng bằng `tools/ground_truth_aruco.py`.
- **Đây là hai lượt tốt nhất trong ngày.** Cũng trong ngày 13/12 có 5 lượt failed: 12:17, 13:42, 18:13, 18:36 và 18:44. Nguyên nhân đã xác định từ log:
  - LiDAR bị xoay hoặc nghiêng: đang được dán bằng băng keo hai mặt lên cục sạc dự phòng, chưa bắt vít.
  - Robot được đặt lệch ở HOME khi khởi động: góc HOME ngoài khoảng ±3°.
- **Điều kiện để chạy ổn định:** LiDAR không bị chạm vào, và góc ở HOME nằm trong khoảng ±3° trước mỗi lượt. Sau khi bắt vít LiDAR, cần hiệu chỉnh lại số bù rồi chạy lại để xác nhận.
- **Cách tính "bánh đứng yên":** tính trên các mẫu có lệnh bánh lớn hơn 0,08 m/s mà tốc độ đo được nhỏ hơn 0,02 m/s, lấy từ log `logs/flight_20261213_130852_partial.jsonl` và `logs/flight_20261213_192828_partial.jsonl`.
