# SLAM_KLTN YOLO V2 Checkpoints Registry

Thư mục quản lý phiên bản các checkpoint đã kiểm định sau huấn luyện Kaggle:

| Tên tệp | Phiên bản | Kích thước | SHA256 (rút gọn) | mAP50 (Val) | mAP50-95 | Độ trễ CPU | Độ trễ GPU |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `yolo11n_v1_baseline.pt` | YOLO11n V1 Baseline | 5.24 MB | `49d92d8ada4f...` | 28.21% | 16.04% | 83.16 ms | 6.8 ms |
| `yolo11n_v2_hybrid_best.pt` | YOLO11n V2 Hybrid (Exp A) | 5.24 MB | `cb93ad683d51...` | 98.86% | 76.01% | 85.9 ms | 5.5 ms |
| `yolo11n_v2_nocad_best.pt` | YOLO11n V2 No-CAD (Exp B) | 5.23 MB | `a1eccae5b08e...` | 98.53% | 73.87% | 85.3 ms | 5.7 ms |
| `yolo11s_v2_hybrid_best.pt` | YOLO11s V2 Hybrid (Exp C) | 18.28 MB | `e6138fb4da0c...` | 98.80% | 75.93% | 203.34 ms | 11.0 ms |


Lưu ý: Checkpoint mặc định cho kiểm thử và triển khai là `yolo11n_v2_hybrid_best.pt`.
