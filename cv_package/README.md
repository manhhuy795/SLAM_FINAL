# SLAM_KLTN — Hybrid Computer Vision Module (Final Verified Package)

Module nhận dạng và phân loại kiện hàng độc lập kết hợp giữa bộ định vị **YOLO11n**, mạng nơ-ron **MobileNetV3-Small** và **OpenCV Geometric Verification**, được tối ưu hóa cho Trạm phân loại hàng hóa (Station A) của đồ án SLAM_KLTN.

---

## 1. Cấu Trúc Gói Bàn Giao

```
cv_package/
├── best.pth                     # Checkpoint MobileNetV3-Small (SHA256: 31efdf26...)
├── yolo11n_v5b_best.pt          # Checkpoint YOLO11n định vị ROI tự động (SHA256: 0f434fd6...)
├── predict.py                   # Giao diện CLI và lớp HybridPredictor
├── preprocessing.py             # Tiền xử lý chuẩn hóa, kiểm tra Bbox chặt chẽ & rà soát bề mặt trống
├── roi_extraction.py            # Định vị ROI (YOLO11n bắt buộc, OpenCV fallback có kiểm soát)
├── geometry_analyzer.py         # Trích xuất đặc trưng hình học (Độ tròn, góc nhọn, đường sống lưng, trực giao)
├── hybrid_classifier.py         # Động cơ hợp nhất quyết định với xác thực corroboration đa tầng
├── class_names.json             # Danh mục 3 lớp (0: cylinder, 1: rectangular_box, 2: triangular_prism)
├── model_config.json            # Siêu tham số, ngưỡng quyết định và mã băm SHA256 các mô hình
├── final_per_image_results.csv  # Kết quả chi tiết toàn bộ 27 ảnh kiểm thử Station A
├── evaluation_report.md         # Báo cáo chi tiết độ chính xác hiệu chỉnh, ma trận nhầm lẫn & runtime
├── README.md                    # Tài liệu hướng dẫn cài đặt và sử dụng
└── tests/
    ├── __init__.py
    └── test_inference.py        # Bộ 18 bài kiểm thử tự động toàn diện (Smoke & Regression Tests)
```

---

## 2. Kiểm Tra Tính Toàn Vẹn Checkpoints

Mã băm SHA256 chính thức của các tệp trọng số:
- **MobileNetV3-Small (`best.pth`):**
  `31efdf26a79220994c6a42dc014b036a78e1fe4bb97c2e5eaf17fc894f4e2620`
- **YOLO11n Detector (`yolo11n_v5b_best.pt`):**
  `0f434fd6af532213a60f1daadee48354af85127c93e68f7b8a6f304109baf62c`

Để xác thực trên máy trạm:
```bash
# Windows PowerShell:
Get-FileHash -Algorithm SHA256 best.pth
Get-FileHash -Algorithm SHA256 yolo11n_v5b_best.pt

# Linux / macOS:
sha256sum best.pth yolo11n_v5b_best.pt
```

---

## 3. Cài Đặt Môi Trường

Các phiên bản thư viện đã kiểm thử thành công:
```text
torch>=2.0.0            # Kiểm thử với 2.10.0+cpu
torchvision>=0.15.0     # Kiểm thử với 0.25.0+cpu
ultralytics>=8.0.0      # Kiểm thử với 8.4.21
opencv-python>=4.8.0    # Kiểm thử với 4.10.0
numpy>=1.24.0           # Kiểm thử với 2.2.5
Pillow>=9.5.0           # Kiểm thử với 11.3.0
```

Cài đặt bằng lệnh:
```bash
pip install -r requirements.txt
```

---

## 4. Các Cải Tiến An Toàn & Sửa Lỗi Quan Trọng (Phase 4.3 Verified)

1. **Kiểm tra tọa độ Bounding Box nghiêm ngặt:**
   - Từ chối ngay lập tức các tọa độ đảo ngược (`x2 <= x1`, `y2 <= y1`) hoặc nằm hoàn toàn ngoài ảnh (`x1 >= w`, `y1 >= h`), trả về trạng thái `INVALID_IMAGE`.
   - Tuyệt đối không tự ép tọa độ lỗi thành vùng cắt 1-pixel.
2. **Khay trống (Bright/Dark Empty Tray):**
   - Tự động nhận diện khay trống dù là nền đen hay nền sáng màu không có vân bề mặt $\rightarrow$ trả về `NO_OBJECT`, không bị ép nhầm thành `rectangular_box`.
3. **Phát hiện nhiều kiện hàng (Multiple Objects):**
   - Nếu phát hiện $\ge 2$ kiện hàng trên khay, hệ thống xuất cảnh báo `NEEDS_REVIEW` (ràng buộc Trạm A chỉ cho phép 1 kiện hàng/khay).
4. **Độ tin cậy của Detector:**
   - Khi chạy production yêu cầu YOLO mà không tìm thấy checkpoint hoặc thiếu dependency, hệ thống ném ngoại lệ rõ ràng (`RuntimeError`), không âm thầm chuyển sang fallback.
   - Cơ chế OpenCV fallback chỉ hoạt động khi được cấu hình tường minh (`allow_opencv_fallback=True`).
5. **Đồng nhất EXIF giữa Detector và MobileNet:**
   - Tự động áp dụng `exif_transpose` trước khi đưa ảnh vào YOLO, đảm bảo không gian tọa độ BBox khớp tuyệt đối với MobileNet.
6. **Xác thực Corroboration khi Override:**
   - Chỉ giải cứu Prism từ Box khi có bằng chứng tương hỗ giữa hình học (góc nhọn/đường sống lưng) VÀ xác suất mạng nơ-ron ($P(\text{Prism}) \ge 0.20$). Nếu mâu thuẫn gay gắt, hệ thống trả về `NEEDS_REVIEW`.
   - Loại bỏ hoàn toàn giá trị confidence cố định $0.80$; trả về xác suất hiệu chuẩn thực tế.
7. **Tách biệt 3 cấu phần đầu ra:**
   - `neural_network_probabilities`: Xác suất thô từ mạng nơ-ron.
   - `geometry_evidence`: Bằng chứng đo đạc hình học từ OpenCV.
   - `final_decision`: Quyết định cuối cùng kèm trạng thái và lý do giải thích.

---

## 5. Hướng Dẫn Sử Dụng Python API

```python
from predict import HybridPredictor

# 1. Khởi tạo Predictor (YOLO và MobileNet nạp 1 lần duy nhất vào RAM)
predictor = HybridPredictor(
    checkpoint_path="best.pth",
    yolo_path="yolo11n_v5b_best.pt",
    device="cpu",
    require_yolo=True,
    allow_opencv_fallback=False
)

# 2. Suy luận trên ảnh Android thô (Tự động phát hiện ROI)
result = predictor.predict("path/to/android_photo.jpg", input_mode="full_scene")

print(f"Trạng thái:   {result.decision_status}")      # CLASSIFIED, NEEDS_REVIEW, NO_OBJECT, INVALID_IMAGE
print(f"Lớp dự đoán: {result.predicted_class}")      # cylinder, rectangular_box, triangular_prism
print(f"Độ tin cậy:   {result.confidence:.4f}")
print(f"Tọa độ BBox:  {result.detected_bbox}")        # (x1, y1, x2, y2)
print(f"Giải thích:   {result.explanation}")

# 3. Xuất dictionary chuẩn hóa
data = result.to_dict()
print("NN Probabilities:", data["neural_network_probabilities"])
print("Geometry Evidence:", data["geometry_evidence"])
print("Final Decision:", data["final_decision"])
```

---

## 6. Hướng Dẫn Sử Dụng Giao Diện Dòng Lệnh (CLI)

```bash
# Dự đoán trên ảnh gốc Android (Chế độ tự động)
python predict.py --image path/to/image.jpg

# Chỉ định chế độ đầu vào
python predict.py --image path/to/image.jpg --mode full_scene
python predict.py --image path/to/image.jpg --mode pre_cropped_roi

# Dự đoán với Bounding Box chỉ định trước
python predict.py --image path/to/image.jpg --bbox 100,80,450,420

# Dự đoán hàng loạt theo thư mục và lưu kết quả JSON
python predict.py --dir path/to/image_folder/ --save-json results.json
```

---

## 7. Chạy Bộ Kiểm Thử Tự Động Toàn Diện (18 Test Suites)

```bash
python -m unittest discover -s tests -p "test_*.py" -v
```

Toàn bộ 18 kịch bản kiểm thử (10 test chuẩn + 8 test hồi quy các lỗi biên) đều đạt **PASSED 100%**.
