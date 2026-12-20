# Minh chứng Mã nguồn Kiểm thử & Thực nghiệm Khóa luận (`testing_evidence/`)

Thư mục này lưu giữ toàn bộ **mã nguồn công cụ đo đạc, chạy vòng lặp benchmark và kịch bản kiểm thử trên giao diện Web** đã được xây dựng và sử dụng trực tiếp trong quá trình thực nghiệm khóa luận, sau đó **tách khỏi giao diện vận hành chính thức** để trang Web WRMS giữ đúng vai trò một hệ thống **WMS (Warehouse Management System)** thực thụ.

> **Lưu ý về tính tái lập:** 4 thành phần giao diện `.jsx` trong `web_tools/` là **bản lưu trữ mã nguồn (archived snapshots)** tách khỏi `web/src/` nên các đường dẫn `import` tương đối tới `web/src/` không tự biên dịch độc lập. Trong đó 3 công cụ (`NavigationPanel.jsx`, `FleetTestSuiteCard.jsx`, `AiRecognition.jsx`) có thể chạy lại trên trình duyệt bằng cách checkout commit [`b68da09`](https://github.com/manhhuy795/SLAM_FINAL/tree/b68da09) (`finalv1.1`), còn `GroundTruthPage.jsx` được commit trực tiếp vào thư mục này tại [`05659d6`](https://github.com/manhhuy795/SLAM_FINAL/tree/05659d6). Riêng 3 mô-đun tính toán & kiểm định JavaScript thuần (`groundTruthMath.js`, `arrivalMeasurement.js`, `fleetTestScenarios.js`) vẫn **chạy độc lập 100% (`19/19 passed`)** bằng lệnh `node --test` bên dưới.

---

## 1. Công cụ Web UI đã tách ra lưu trữ trong `testing_evidence/web_tools/`

| Thư mục | Mã nguồn lưu trữ | Mục đích thực nghiệm & Minh chứng |
| :--- | :--- | :--- |
| `web_tools/groundtruth/` | `GroundTruthPage.jsx`, `groundTruthMath.js`, `groundTruthMath.test.js` | Giao diện đo **Ground Truth vật lý 20 điểm** (`5 trạm × 2 mức tải 0 kg / 1,3 kg × 2 vòng`), tự khóa `arrival.settled.pose` + `TF_jump` từ Nav2 và xuất CSV/Markdown → dữ liệu đầu ra tại [`docs/ground_truth/physical_gt_20261220.csv`](../docs/ground_truth/physical_gt_20261220.csv) và [`physical_gt_20261220_report.md`](../docs/ground_truth/physical_gt_20261220_report.md). |
| `web_tools/nav_benchmark/` | `NavigationPanel.jsx`, `arrivalMeasurement.js`, `arrivalMeasurement.test.js` | Bảng chạy tự động **vòng lặp đa trạm Nav2** (`LOOP_4`, `LOOP_4_REV`, `LOOP_CROSS`, `LOOP_ZIGZAG_2_3`, `LOOP_SHUTTLE_1`, `LOOP_TRIANGLE`, tổ hợp `SUITE_ALL_X3` 78 chặng/lượt) và tách sai số SE(2) `map→odom` / `odom→base_link` → báo cáo 156 chặng tại [`docs/thesis_motion_20261213/README.md`](../docs/thesis_motion_20261213/README.md). |
| `web_tools/fleet_test_ui/` | `FleetTestSuiteCard.jsx`, `FleetTestPlan.jsx`, `fleetTestScenarios.js`, `fleetTestScenarios.test.js` | Giao diện điều khiển và hiển thị từng bước bộ **6 kịch bản chống va chạm 2 robot** (`station_lock`, `center_mutex`, `proximity_yield`, `bent_swap_90`, `center_block_reverse`, `full_rotation_2robot`), xuất báo cáo CSV/JSON. |
| `web_tools/ai_batch_testing/` | `AiRecognition.jsx`, `ai-recognition.css` | Giao diện thử nghiệm nhận diện Hybrid CV từ ảnh tải lên, webcam hoặc đánh giá hàng loạt cả thư mục ảnh (xuất `cv_batch_results.csv`). Trên giao diện WMS chính thức, chức năng nhận diện trực tiếp trên khay robot vận hành tại trang **Camera AI hàng hóa** (`?page=camera`). |

### Chạy lại unit test của các công cụ đã lưu trữ

```powershell
Set-Location F:\SLAM_KLTN_FINAL\testing_evidence
node --test (Get-ChildItem web_tools -Recurse -Filter *.test.js | ForEach-Object FullName)
```

---

## 2. Công cụ Kiểm thử Backend, Mô phỏng, Phần cứng & CV (giữ tại vị trí chạy của CI/pytest)

Các mô-đun kiểm thử phía backend, CLI và CI được giữ nguyên vị trí chuẩn trong dự án để GitHub Actions và `pytest` chạy xác minh tự động liên tục:

- **Bộ chạy kiểm thử chống va chạm 2 robot (Backend):** [`web/backend/app/services/fleet_test_runner.py`](../web/backend/app/services/fleet_test_runner.py) và [`web/backend/app/api/routes/fleet_tests.py`](../web/backend/app/api/routes/fleet_tests.py) (`pytest web/backend/tests/test_fleet_test_runner.py`).
- **Tổng hợp báo cáo benchmark Nav2 (Backend):** [`web/backend/app/services/nav_benchmark.py`](../web/backend/app/services/nav_benchmark.py).
- **Mô phỏng phản biện 2 robot (960 ca di chuyển + 60 ca đỗ yên):** [`scripts/simulate_fleet_adversarial.py`](../scripts/simulate_fleet_adversarial.py).
- **Tổng hợp báo cáo thực nghiệm 2 robot & Kiểm tra vệ sinh repo:** [`scripts/summarize_fleet_reports.py`](../scripts/summarize_fleet_reports.py), [`scripts/check_repo_hygiene.py`](../scripts/check_repo_hygiene.py).
- **Hiệu chuẩn ngoại tham số LiDAR & Phân tích thực nghiệm:** [`tools/calibrate_lidar_mount.py`](../tools/calibrate_lidar_mount.py), [`tools/analyze_ablation_abc.py`](../tools/analyze_ablation_abc.py), [`tools/motion_report.py`](../tools/motion_report.py), [`tools/ground_truth_aruco.py`](../tools/ground_truth_aruco.py).
- **Đánh giá Hybrid CV đóng băng (27 ảnh Station A):** [`cv_package/evaluation_report.md`](../cv_package/evaluation_report.md), [`cv_package/final_per_image_results.csv`](../cv_package/final_per_image_results.csv), [`cv_inference/tests/`](../cv_inference/tests/).
- **Unit & Integration Test Suites:** `web/backend/tests/` (`270` passed trên bản clone sạch), `firmware/tests/` (`152` passed), `pi_bringup/test/` (`47` passed), `ros2_ws` pure-Python (`272` passed), `web/src/**/*.test.js` (`35` passed).
