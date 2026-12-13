# AMR-01 — Cấu hình Phần cứng Khay Hàng Tầng 3 & Framing Camera CV

Tài liệu này mô tả cấu hình cơ khí, quang học và tham số chuẩn cho cụm **khay hàng tầng 3 + webcam nhận diện hàng hóa** trên robot tự hành **AMR-01**.

> **Lưu ý thay đổi:** Tấm mica tầng 3 cũ `20 × 20 cm` **không còn sử dụng**. Cấu hình mới thay bằng tấm mica trắng mờ `25 × 21 cm` nhưng **giữ nguyên** `nav2_real.yaml` (vì footprint `25 × 21 cm` đã bao trọn khay) và **giữ nguyên** cấu hình LiDAR (tầng 3 nằm hoàn toàn phía trên mặt phẳng quét LiDAR).

---

## 1. Kích thước cơ khí các tầng

| Thành phần | Kích thước / Thông số | Ghi chú |
|---|---|---|
| **Tầng 1 & Tầng 2** | **`20 × 20 cm`** (`LOWER_TIERS_CM = 20.0`) | Giữ nguyên cấu trúc và vị trí lỗ bắt trụ đồng M3 |
| **Tầng 3 (khay hàng mới)** | **`25 × 21 cm`** — mica **trắng mờ** | `25 cm` chiều trái–phải robot (trùng cạnh dài ảnh), `21 cm` chiều trước–sau robot |
| **Lỗ bắt trụ đồng tầng 3** | Trùng khớp hệ lỗ tấm `20 × 20 cm` bên dưới | Lắp trực tiếp lên 4 trụ đồng M3 tầng 2 mà không phải khoan lại tầng dưới |
| **Vùng đặt hàng** | Cả mặt khay (đã bỏ khung đỏ `21 × 14 cm` ngày 2026-12-11) | Tối đa **`2` vật / chuyến**, cách nhau **`≥ 2 cm`**, không sát mép ảnh |

---

## 2. Cụm gá Camera & Trường nhìn (FOV)

| Thông số | Giá trị | Ghi chú |
|---|---|---|
| **Cột đỡ camera** | Thanh nhôm định hình **`2020`** đặt **giữa mép sau** tầng 3 | Cố định chắc chắn vào tấm mica tầng 3 |
| **Tay ngang vươn vào khay** | **`100 mm`** (`10 cm`) | Đưa ống kính vào vùng trung tâm phía trên khay |
| **Độ cao ống kính → mặt khay** | **`24.0 cm`** (`CAMERA_HEIGHT_CM = 24.0`) | Đảm bảo vật mẫu lọt gọn trong khung hình mà không bị cắt mép |
| **Vùng nhìn tại mặt khay** | **`33.0 × 18.5 cm`** (`VIEW_WIDTH_CM × VIEW_DEPTH_CM`) | Hiệu chỉnh lại trong `cv_recognizer/tray_config.yaml` sau khi đo thước thực tế |
| **Độ phân giải stream** | **MJPG `1280 × 720`** (`16:9` không crop cảm biến) | Kiểm tra bằng `v4l2-ctl -d /dev/video0 --list-formats-ext` |
| **Xoay ảnh phần mềm** | `CAMERA_ROTATE` (`0 / 90 / 180 / 270`, mặc định `0`) | Áp dụng ngay sau khi giải mã frame để cạnh dài ảnh trùng chiều trái–phải robot |

---

## 3. Nguồn cấu hình duy nhất & Khóa phơi sáng trên Pi 5

- **Nguồn cấu hình duy nhất:** [`cv_recognizer/tray_config.yaml`](../cv_recognizer/tray_config.yaml) (mọi khóa số đều có thể ghi đè qua biến môi trường cùng tên ở Backend; `IGNORE_REGIONS` chỉ đọc từ YAML):
  - `TRAY_WIDTH_CM: 25.0`, `TRAY_DEPTH_CM: 21.0`, `LOWER_TIERS_CM: 20.0`
  - `IGNORE_REGIONS`: vùng ảnh luôn bỏ qua (toàn bộ dải ngoài mép trái khay gồm chân trụ giá camera và sàn gạch, `[0.00, 0.00, 0.21, 1.00]` theo tỉ lệ khung hình), chỉ áp dụng cho ảnh từ camera robot; `IGNORE_MIN_OVERLAP: 0.6`
  - `CAMERA_HEIGHT_CM: 24.0`, `VIEW_WIDTH_CM: 33.0`, `VIEW_DEPTH_CM: 18.5`
  - `MAX_ITEMS_PER_TRIP: 2` (khay có nhiều vật hơn thì chặn điều phối; `POST /api/cv/dispatch-batch` trả 400), `MIN_ITEM_GAP_CM: 2.0`
  - `CAMERA_ROTATE: 0`, `CAPTURE_SETTLE_SEC: 0.5`, `CAPTURE_FLUSH_FRAMES: 3`
- **Khóa phơi sáng & cân bằng trắng trên Raspberry Pi 5:**
  - Script [`pi_bringup/camera_setup.sh`](../pi_bringup/camera_setup.sh) tự chạy trước khi khởi động `camera_stream.py` trong `pi_bringup/start_robot.sh`.
  - Thiết lập `auto_exposure=1` (manual), `exposure_time_absolute=${CAM_EXPOSURE:-150}`, `white_balance_automatic=0`, `white_balance_temperature=${CAM_WB_TEMP:-4500}`. Control nào webcam không hỗ trợ sẽ tự bỏ qua và in cảnh báo (không làm lỗi khởi động).
- **Quy trình chụp ổn định (2-Shot):**
  - Trước khi chụp Shot 1 / Shot 2, Backend chờ `CAPTURE_SETTLE_SEC` (`0.5 s`) sau khi robot dừng và gửi header `X-Flush-Frames: 3` để `camera_stream.py` xả 3 frame cũ trong buffer V4L2 trước khi lấy khung hình mới.
  - **Không cắt/zoom ảo** trước khi đưa vào `recognize_scene` / `predict_image`; vật cố định trên robot được loại bằng `IGNORE_REGIONS` sau khi nhận diện, không che ảnh.
