# Báo Cáo Đánh Giá Hệ Thống Hybrid Computer Vision (Hiệu Chỉnh Chuẩn Xác - Phase 4.1)

**Phiên bản:** SLAM_KLTN Hybrid CV Final Package  
**Mô hình phân loại:** MobileNetV3-Small (`best.pth`, SHA256: `31efdf26a79220994c6a42dc014b036a78e1fe4bb97c2e5eaf17fc894f4e2620`)  
**Mô hình định vị ROI:** YOLO11n (`yolo11n_v5b_best.pt`, SHA256: `0f434fd6af532213a60f1daadee48354af85127c93e68f7b8a6f304109baf62c`)  
**Mô-đun hình học:** OpenCV Geometric Analyzer (Contours, Auto-Canny, HoughLinesP, Apex Ridge Detector, Polygon Angles)  
**Tệp dữ liệu chi tiết từng ảnh:** `final_per_image_results.csv`  

---

## 1. Lưu Ý Phương Pháp Luận Về Tập Đánh Giá

> [!IMPORTANT]
> **Tập 27 ảnh Frozen Validation KHÔNG PHẢI là một tập Independent Test hoàn chỉnh.**  
> Tập dữ liệu 27 ảnh này gồm 3 physical object (OBJ001: cylinder, OBJ002: box, OBJ003: prism) được chụp bởi điện thoại Android độ phân giải cao ($3472 \times 3472$) trên khay đen Station A.  
> Do đó, các kết quả phản ánh năng lực vận hành trong điều kiện chuẩn hóa của Trạm A, không dùng để khẳng định khả năng tổng quát hóa trên mọi môi trường ngoài thực địa.

---

## 2. Hệ Số Đo Lường Hiệu Chỉnh Chuẩn Xác (27 Ảnh Station A)

Toàn bộ 27 ảnh được chạy qua cùng một pipeline đóng gói hoàn chỉnh (YOLO định vị ROI $\rightarrow$ Tiền xử lý đệm $\rightarrow$ MobileNetV3-Small $\rightarrow$ OpenCV Geometric Verification $\rightarrow$ Cổng an toàn).

### Bảng 1: Bảng Tổng Hợp Trạng Thái Phân Loại Toàn Bộ Hệ Thống

| Chỉ số (Metric) | Giá trị thực tế | Tỷ lệ (%) | Định nghĩa & Ý nghĩa nghiệp vụ |
| :--- | :---: | :---: | :--- |
| **Tổng số mẫu kiểm thử** | **27** | **100.0%** | Toàn bộ 27 ảnh chuẩn Station A (10 box, 7 cylinder, 10 prism) |
| **Số mẫu phân loại đúng và được chấp nhận (Correct Accepted)** | **24** | **88.89%** | Hệ thống tự động phân loại chính xác và thông qua an toàn |
| **Số mẫu an toàn yêu cầu xem xét (NEEDS_REVIEW)** | **1** | **3.70%** | `prism_OBJ003_006.jpg` (Biên độ tự tin quá hẹp, từ chối phán đoán bừa) |
| **Số mẫu phân loại sai lọt vào hệ thống (Incorrect Accepted)** | **2** | **7.41%** | `prism_OBJ003_001.jpg`, `prism_OBJ003_002.jpg` (Nhầm thành Box) |
| **Kiểm tra tính nhất quán tổng (Sum Check)** | **24 + 1 + 2 = 27** | **100.0%** | **Khớp chính xác 100%, không trùng lặp, không thất thoát mẫu** |
| **Raw Prediction Accuracy** (Bỏ qua cổng an toàn, tính argmax thuần) | **25 / 27** | **92.59%** | Độ chính xác nếu ép buộc ra quyết định mọi trường hợp |
| **End-to-End Success Rate** (Tỷ lệ phân loại đúng trên tổng đầu vào) | **24 / 27** | **88.89%** | Tỷ lệ kiện hàng được phân loại tự động thành công vào WMS |
| **Accepted Accuracy** (Độ chính xác trên các mẫu được chấp nhận) | **24 / 26** | **92.31%** | Độ tin cậy thực tế của các quyết định mà hệ thống thông qua |
| **Tỷ lệ bao phủ (Coverage)** | **26 / 27** | **96.30%** | Tỷ lệ các mẫu tự động thông qua mà không cần can thiệp |
| **Ghi đè sai (False Overrides)** | **0 / 27** | **0.0%** | Tuyệt đối an toàn: 0 hộp bị biến thành prism, 0 trụ bị nhầm |

---

## 3. Thống Kê Chi Tiết Toàn Bộ 10 Mẫu Lăng Kính Tam Giác (Triangular Prism)

Lăng kính tam giác là lớp khó nhất do đặc tính hình học 3D có thể tạo hình chiếu 2D phẳng giống hộp chữ nhật khi đặt úp.

### Bảng 2: Danh Sách Chi Tiết 10 Ảnh Prism Từ `final_per_image_results.csv`

| Filename | MobileNet Pred (Conf) | OpenCV Evidence | Hybrid Pred | Trạng Thái Quyết Định | Kết Quả Đánh Giá | Lý Do Xem Xét / Ghi Chú |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `prism_OBJ003_001.jpg` | Box (0.623) | UNKNOWN (HIGH) | Box | `CLASSIFIED` | **INCORRECT** | N/A (Đặt nằm bẹp, mất tương phản sống lưng) |
| `prism_OBJ003_002.jpg` | Box (0.652) | UNKNOWN (HIGH) | Box | `CLASSIFIED` | **INCORRECT** | N/A (Đặt nằm bẹp, mất tương phản sống lưng) |
| `prism_OBJ003_003.jpg` | Box (0.544) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | **OpenCV giải cứu:** Góc nhọn $43.1^\circ$ |
| `prism_OBJ003_004.jpg` | Box (0.563) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | **OpenCV giải cứu:** Góc nhọn $43.4^\circ$ |
| `prism_OBJ003_005.jpg` | Prism (0.620) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | OpenCV xác nhận góc nhọn / gân nghiêng |
| `prism_OBJ003_006.jpg` | Prism (0.473) | UNKNOWN (HIGH) | Prism | `NEEDS_REVIEW` | **REJECTED** | **Biên độ tự tin hẹp (margin=0.016) + hình học trung tính** |
| `prism_OBJ003_007.jpg` | Prism (0.508) | UNKNOWN (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | MobileNet phân loại trực tiếp |
| `prism_OBJ003_008.jpg` | Prism (0.969) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | MobileNet tự tin cao ($\ge 0.85$), hình học đồng thuận |
| `prism_OBJ003_009.jpg` | Prism (0.908) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | MobileNet tự tin cao ($\ge 0.85$), hình học đồng thuận |
| `prism_OBJ003_010.jpg` | Prism (0.898) | Prism (HIGH) | **Prism** | `CLASSIFIED` | **CORRECT** | MobileNet tự tin cao ($\ge 0.85$), hình học đồng thuận |

### Tổng kết lớp Prism:
- **Tổng số mẫu:** 10
- **MobileNet phân loại ban đầu:** 6 đúng, 4 sai thành Box.
- **OpenCV giải cứu thành công:** 2 mẫu (`prism_003`, `prism_004`) từ Box $\rightarrow$ Prism.
- **Cổng an toàn từ chối (Escalate):** 1 mẫu (`prism_006`) chuyển `NEEDS_REVIEW`.
- **Phân loại chấp nhận đúng (Correct Accepted):** **7 / 10 (70.0%)**.
- **Phân loại sai (Incorrect Accepted):** **2 / 10 (20.0%)** (chỉ còn 2 mẫu `001`, `002`).
- **Tỷ lệ đúng trên các mẫu được chấp nhận (Accepted Accuracy):** **7 / 9 = 77.78%**.

---

## 4. Đo Đạc Độ Trễ Từng Thành Phần (Runtime Breakdown trên CPU)

Đo đạc thực tế trên vi xử lý CPU với ảnh Android gốc độ phân giải cao ($3472 \times 3472$) xuyên suốt 27 ảnh kiểm thử:

| Thành phần Pipeline | Thời gian trung bình (Mean) | Phân vị 95 (P95) | Min - Max | Chức năng chi tiết |
| :--- | :---: | :---: | :---: | :--- |
| **1. Định vị ROI (YOLO11n)** | **193.2 ms** | **219.4 ms** | 156.1 ms - 223.2 ms | Quét toàn khung hình $3472\times 3472$, phát hiện tọa độ kiện hàng |
| **2. Suy luận MobileNetV3** | **162.0 ms** | **187.7 ms** | 139.9 ms - 197.8 ms | Chuyển vị EXIF, cắt crop ROI, đệm letterbox $224\times 224$, forward pass |
| **3. Trích xuất Hình học OpenCV** | **228.4 ms** | **254.6 ms** | 187.3 ms - 285.2 ms | Auto-Canny, HoughLines, xấp xỉ đa giác, đo độ tròn, tìm sống lưng |
| **4. Toàn bộ End-to-End Pipeline** | **583.7 ms** | **641.6 ms** | 541.3 ms - 664.3 ms | **Tổng thời gian từ lúc nhận ảnh thô đến khi xuất nhãn hoàn chỉnh** |

*(Ghi chú: Nếu đầu vào đã là ảnh cắt sẵn ROI $224\times 224$ và không cần chạy YOLO, thời gian suy luận MobileNet thuần chỉ mất **9.85 ms**, OpenCV mất **3.06 ms**, và tổng End-to-End chỉ mất **15.57 ms**).*

---

## 5. Khai Báo Kiến Trúc & Cấu Hình YOLO Detector

Gói giao hàng đã tích hợp đầy đủ bộ định vị vật thể tự động:
- **Tệp trọng số:** `yolo11n_v5b_best.pt` (Dung lượng: 5.47 MB)
- **Mã băm SHA256:** `0f434fd6af532213a60f1daadee48354af85127c93e68f7b8a6f304109baf62c`
- **Thư viện phụ thuộc:** `ultralytics>=8.0.0`
- **Cơ chế tải:** Nạp vào bộ nhớ RAM 1 lần duy nhất trong lớp `HybridPredictor`.
- **Xử lý linh hoạt:**
  - Nếu đầu vào là ảnh đầy đủ: Tự động chạy YOLO để cắt ROI với độ rộng đệm `pad_ratio=0.14`.
  - Nếu người dùng truyền cờ `--bbox x1,y1,x2,y2`: Hệ thống bỏ qua bước phát hiện của YOLO và sử dụng trực tiếp tọa độ chỉ định.
  - Nếu trên khay không có vật thể: Tự động nhận diện khay trống và xuất trạng thái `NO_OBJECT`.
