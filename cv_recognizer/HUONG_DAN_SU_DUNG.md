# HƯỚNG DẪN SỬ DỤNG HỆ THỐNG NHẬN DIỆN VẬT THỂ SLAM_CV

Bộ nhận diện vật thể Hybrid kết hợp **YOLO11n + MobileNetV3-Small + Phân tích Hình học OpenCV (Geometric Reasoning)**. Hệ thống tự động phát hiện và phân loại chính xác 3 loại vật thể hình học:
1. **Hình trụ (Cylinder)**
2. **Hộp chữ nhật (Rectangular Box)**
3. **Lăng trụ tam giác (Triangular Prism)**

---

## 1. Yêu cầu cài đặt môi trường
Đảm bảo máy tính đã cài đặt **Python 3.9+** (khuyên dùng Python 3.10 hoặc 3.11).

Mở Terminal / PowerShell / Command Prompt tại thư mục giải nén và chạy lệnh:
```bash
pip install -r requirements.txt
```

*Lưu ý: Nếu máy có card đồ họa NVIDIA (CUDA), PyTorch sẽ tự động kích hoạt GPU để đạt tốc độ cao nhất (~15-30ms/ảnh). Nếu chỉ có CPU, hệ thống vẫn chạy mượt mà (~80-120ms/ảnh).*

---

## 2. Cách chạy ứng dụng

### Cách 1: Sử dụng Giao diện Đồ họa trực quan (GUI)
Khuyên dùng cho người dùng cuối hoặc kiểm thử trực tiếp:
```bash
python cv_test_tool.py
```
- Giao diện cửa sổ đồ họa sẽ hiện lên.
- Bạn có thể **chọn ảnh từ máy tính**, **kéo thả ảnh vào**, hoặc **bật Webcam** để quét realtime.
- Hệ thống sẽ vẽ bounding box, tên vật thể tiếng Việt, % độ tin cậy và log giải thích thuật toán chi tiết.

---

### Cách 2: Sử dụng dòng lệnh (CLI / Command Line)

#### A. Nhận diện 1 file ảnh bất kỳ:
```bash
python slam_cv_recognizer.py --image duong_dan_anh.jpg
```

#### B. Nhận diện toàn bộ thư mục ảnh (Batch processing):
```bash
python slam_cv_recognizer.py --dir test_samples --out output
```
Toàn bộ ảnh kết quả vẽ nhãn và bounding box sẽ được lưu vào thư mục `output/`, đồng thời tự động xuất file báo cáo tổng hợp `batch_summary.csv`.

#### C. Chế độ tương tác từng bước (Interactive):
```bash
python slam_cv_recognizer.py
```
Chương trình sẽ hỏi đường dẫn ảnh và tự động xử lý.

---

### Cách 3: Nhúng vào Code Python của dự án Robotics / ROS2
```python
import cv2
from slam_cv_recognizer import SLAMCVRecognizer

# 1. Khởi tạo Recognizer
recognizer = SLAMCVRecognizer(
    yolo_path="yolo11n_v5b_best.pt",
    mnv3_path="best.pth"
)

# 2. Đọc ảnh
image = cv2.imread("test_samples/sample_tray.jpg")

# 3. Nhận diện toàn cảnh
detected_objects, vis_image, latency_ms = recognizer.recognize_scene(image)

# 4. Đọc kết quả
print(f"Thời gian xử lý: {latency_ms:.1f}ms")
for obj in detected_objects:
    print(f"Vật thể #{obj['object_id']}: {obj['class_name']} ({obj['confidence']*100:.1f}%)")
    print(f"  Tọa độ bbox: {obj['bbox']}")
    print(f"  Chi tiết: {obj['explanation']}")

# 5. Lưu ảnh kết quả có vẽ bounding box
cv2.imwrite("ket_qua.jpg", vis_image)
```

---

## 3. Cấu trúc thư mục gói gửi bạn bè
```text
SLAM_CV_Package/
│
├── slam_cv_recognizer.py    # Core module nhận diện chính (CLI + API)
├── cv_test_tool.py          # Ứng dụng Giao diện Đồ họa trực quan (GUI)
├── best.pth                 # Trọng số MobileNetV3-Small
├── yolo11n_v5b_best.pt      # Trọng số YOLO11n phát hiện vật thể
├── requirements.txt         # Danh sách thư viện Python cần cài
├── HUONG_DAN_SU_DUNG.md     # Tài liệu hướng dẫn sử dụng chi tiết
│
├── test_samples/            # Thư mục ảnh mẫu để kiểm thử ngay lập tức
└── output/                  # Thư mục chứa kết quả nhận diện và CSV
```
