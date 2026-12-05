"""SLAM_KLTN — Công cụ Kiểm thử Nhận diện Vật thể (Visual Test Tool).

Giao diện đồ họa (GUI) trực quan phục vụ kiểm thử nhanh hệ thống nhận diện:
- Mở ảnh bất kỳ từ máy tính hoặc kéo thả ảnh.
- Nạp nhanh các kịch bản mẫu (Chuẩn, Lăng trụ nằm, Hộp xoay, Vật thể chạm nhau, Lưới 2x2).
- Hỗ trợ xem webcam trực tiếp và nhận diện realtime/từng khung hình.
- Hiển thị trực quan bounding box, nhãn dự đoán, độ tin cậy và giải thích thuật toán chi tiết.
- Lưu ảnh kết quả kèm chú thích với 1 cú click.
"""

from __future__ import annotations

import csv
from datetime import datetime
import os
from pathlib import Path
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
from PIL import Image, ImageTk

# Đảm bảo import được module nhận diện duy nhất
ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from slam_cv_recognizer import (
    CLASS_COLORS_BGR,
    CLASS_DISPLAY_NAMES,
    SLAMCVRecognizer,
)


class CVTestApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("SLAM_KLTN — Công Cụ Kiểm Thử Nhận Diện Vật Thể")
        self.root.geometry("1320x840")
        self.root.minsize(1080, 680)

        # Trạng thái ứng dụng
        self.recognizer: Optional[SLAMCVRecognizer] = None
        self.current_cv_img: Optional[np.ndarray] = None
        self.current_vis_img: Optional[np.ndarray] = None
        self.current_results: List[Dict[str, Any]] = []
        self.is_webcam_running: bool = False
        self.cap: Optional[cv2.VideoCapture] = None
        self.tk_image: Optional[ImageTk.PhotoImage] = None

        self._setup_style()
        self._build_ui()

        # Khởi tạo mô hình ở luồng nền để giao diện mở lên tức thì
        self.status_var.set("Đang nạp mô hình YOLO11n và MobileNetV3...")
        threading.Thread(target=self._init_models_thread, daemon=True).start()

    def _setup_style(self):
        style = ttk.Style()
        style.theme_use("clam")

        # Cấu hình màu sắc giao diện hiện đại
        self.bg_main = "#1e1e24"
        self.bg_panel = "#282a36"
        self.bg_card = "#343746"
        self.fg_text = "#f8f8f2"
        self.accent_color = "#50fa7b"
        self.accent_blue = "#6272a4"

        self.root.configure(bg=self.bg_main)
        style.configure("TFrame", background=self.bg_main)
        style.configure("Panel.TFrame", background=self.bg_panel)
        style.configure("Card.TFrame", background=self.bg_card)

        style.configure("Header.TLabel", background=self.bg_panel, foreground="#8be9fd", font=("Segoe UI", 13, "bold"))
        style.configure("SubHeader.TLabel", background=self.bg_panel, foreground="#6272a4", font=("Segoe UI", 9))
        style.configure("TLabel", background=self.bg_panel, foreground=self.fg_text, font=("Segoe UI", 10))
        style.configure("Status.TLabel", background="#121217", foreground="#50fa7b", font=("Segoe UI", 9))

        style.configure(
            "Action.TButton",
            font=("Segoe UI", 9, "bold"),
            padding=6,
            background="#44475a",
            foreground="#f8f8f2",
        )
        style.map("Action.TButton", background=[("active", "#6272a4")])

        style.configure(
            "Primary.TButton",
            font=("Segoe UI", 10, "bold"),
            padding=8,
            background="#007acc",
            foreground="#ffffff",
        )
        style.map("Primary.TButton", background=[("active", "#0098ff")])

        style.configure(
            "Sample.TButton",
            font=("Segoe UI", 9),
            padding=4,
            background="#343746",
            foreground="#f1fa8c",
        )
        style.map("Sample.TButton", background=[("active", "#44475a")])

    def _build_ui(self):
        # 1. Thanh tiêu đề trên cùng
        top_bar = ttk.Frame(self.root, style="Panel.TFrame", padding=(15, 10))
        top_bar.pack(side=tk.TOP, fill=tk.X)

        title_lbl = ttk.Label(top_bar, text="SLAM_KLTN — CV OBJECT RECOGNITION TEST SUITE", style="Header.TLabel")
        title_lbl.pack(side=tk.LEFT)

        sub_lbl = ttk.Label(
            top_bar,
            text=" |  YOLO11n Autonomous Detector + Hybrid MobileNetV3 & OpenCV Geometric Engine",
            style="SubHeader.TLabel",
        )
        sub_lbl.pack(side=tk.LEFT, padx=10, pady=2)

        self.device_badge = ttk.Label(top_bar, text="Thiết bị: Đang tải...", style="SubHeader.TLabel")
        self.device_badge.pack(side=tk.RIGHT)

        # 2. Khung chính chia 2 cột: Bảng điều khiển (Trái) & Khung hiển thị ảnh/kết quả (Phải)
        content_frame = ttk.Frame(self.root, style="TFrame", padding=10)
        content_frame.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Cột trái: Điều khiển (Sidebar)
        sidebar = ttk.Frame(content_frame, style="Panel.TFrame", width=300, padding=12)
        sidebar.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        sidebar.pack_propagate(False)

        # --- Nhóm 1: Nạp ảnh & Xử lý hàng loạt ---
        ttk.Label(sidebar, text="THAO TÁC ẢNH", font=("Segoe UI", 10, "bold"), foreground="#bd93f9").pack(anchor=tk.W, pady=(0, 6))

        btn_browse = ttk.Button(sidebar, text="📂 Chọn 1 file ảnh...", style="Primary.TButton", command=self._on_browse_image)
        btn_browse.pack(fill=tk.X, pady=2)

        btn_batch = ttk.Button(sidebar, text="📑 Nhận diện nhiều ảnh (Batch)...", style="Action.TButton", command=self._on_batch_images)
        btn_batch.pack(fill=tk.X, pady=2)

        btn_batch_dir = ttk.Button(sidebar, text="📁 Nhận diện cả thư mục...", style="Action.TButton", command=self._on_batch_folder)
        btn_batch_dir.pack(fill=tk.X, pady=2)

        btn_open_out = ttk.Button(sidebar, text="📂 Mở thư mục 'output'", style="Sample.TButton", command=self._on_open_output)
        btn_open_out.pack(fill=tk.X, pady=2)

        btn_clean_out = ttk.Button(sidebar, text="🧹 Dọn sạch thư mục 'output'", style="Sample.TButton", command=self._on_clean_output)
        btn_clean_out.pack(fill=tk.X, pady=2)

        btn_grid = ttk.Button(sidebar, text="🔲 Nhận diện ảnh lưới 2x2", style="Action.TButton", command=self._on_browse_grid)
        btn_grid.pack(fill=tk.X, pady=2)

        btn_save = ttk.Button(sidebar, text="💾 Lưu ảnh đang xem...", style="Action.TButton", command=self._on_save_annotated)
        btn_save.pack(fill=tk.X, pady=2)

        # --- Nhóm 2: Webcam ---
        ttk.Label(sidebar, text="WEBCAM TRỰC TIẾP", font=("Segoe UI", 10, "bold"), foreground="#ff79c6").pack(anchor=tk.W, pady=(15, 6))

        self.btn_webcam = ttk.Button(sidebar, text="📷 Bật Webcam", style="Action.TButton", command=self._toggle_webcam)
        self.btn_webcam.pack(fill=tk.X, pady=3)

        self.btn_snap = ttk.Button(sidebar, text="⚡ Nhận diện khung hình", style="Action.TButton", command=self._on_snap_webcam, state=tk.DISABLED)
        self.btn_snap.pack(fill=tk.X, pady=3)

        # --- Nhóm 3: Ảnh chụp camera thực tế ---
        ttk.Label(sidebar, text="ẢNH CAMERA THỰC TẾ (VỪA FIX)", font=("Segoe UI", 10, "bold"), foreground="#ffb86c").pack(anchor=tk.W, pady=(12, 6))

        real_cases = [
            ("📸 Case 1: Trụ đỏ + Lăng trụ đứng + Hộp tím", "user_photo_case1.jpg", False),
            ("📸 Case 2: Lăng trụ vàng nằm + Trụ đỏ nằm", "user_photo_case2.jpg", False),
            ("📸 Case 3: Trụ đứng + Hộp tím + Lăng trụ đứng", "user_photo_case3.jpg", False),
            ("📸 Case 4: Lăng trụ nằm bẹt + Trụ đỏ nằm", "user_photo_case4.jpg", False),
            ("📸 Case 5: Lăng trụ tam giác xanh (nền tối)", "user_photo_case5.jpg", False),
            ("📸 Ảnh cũ 1: Trụ đứng + Hộp nghiêng", "real_camera_sample_1.jpg", False),
            ("📸 Ảnh cũ 2: Khối nằm + Khung ray", "real_camera_sample_2.jpg", False),
        ]
        for label, fname, is_grid in real_cases:
            btn = ttk.Button(
                sidebar,
                text=label,
                style="Sample.TButton",
                command=lambda fn=fname, gr=is_grid: self._on_select_sample(fn, gr),
            )
            btn.pack(fill=tk.X, pady=2)

        # --- Nhóm 4: Các kịch bản mẫu kiểm thử nhanh ---
        ttk.Label(sidebar, text="KỊCH BẢN MẪU KHAY TIÊU CHUẨN", font=("Segoe UI", 10, "bold"), foreground="#50fa7b").pack(anchor=tk.W, pady=(12, 6))

        sample_cases = [
            ("1️⃣ Kịch bản 1: Chuẩn (3 khối rời)", "sample_scenario_1_standard.jpg", False),
            ("2️⃣ Kịch bản 2: Lăng trụ nằm (Ridge)", "sample_scenario_2_lying_prism.jpg", False),
            ("3️⃣ Kịch bản 3: Hộp xoay 45 độ", "sample_scenario_3_rotated_box.jpg", False),
            ("4️⃣ Kịch bản 4: Chạm sát nhau (Khó)", "sample_scenario_4_touching.jpg", False),
            ("🖼️ Lưới 2x2: Cả 4 kịch bản gốc", "sample_grid_2x2.jpg", True),
            ("🎨 Kịch bản 4: Màu mới chạm sát", "sample_color2_p4.jpg", False),
        ]

        for label, fname, is_grid in sample_cases:
            btn = ttk.Button(
                sidebar,
                text=label,
                style="Sample.TButton",
                command=lambda fn=fname, gr=is_grid: self._on_select_sample(fn, gr),
            )
            btn.pack(fill=tk.X, pady=2)

        # Cột phải: Chia trên (Canvas hiển thị ảnh) và Dưới (Bảng chi tiết vật thể)
        main_view = ttk.Frame(content_frame, style="TFrame")
        main_view.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        # Khung hiển thị ảnh (Canvas)
        canvas_card = ttk.Frame(main_view, style="Card.TFrame", padding=2)
        canvas_card.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        self.canvas = tk.Canvas(canvas_card, bg="#111116", highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", self._on_canvas_resize)

        # Khung kết quả chi tiết bên dưới
        bottom_panel = ttk.Frame(main_view, style="Panel.TFrame", height=230, padding=10)
        bottom_panel.pack(side=tk.BOTTOM, fill=tk.X, pady=(10, 0))
        bottom_panel.pack_propagate(False)

        # Header bảng kết quả + metrics
        metrics_bar = ttk.Frame(bottom_panel, style="Panel.TFrame")
        metrics_bar.pack(side=tk.TOP, fill=tk.X, pady=(0, 6))

        ttk.Label(metrics_bar, text="KẾT QUẢ PHÂN TÍCH VẬT THỂ", font=("Segoe UI", 10, "bold"), foreground="#8be9fd").pack(side=tk.LEFT)

        btn_view_log = ttk.Button(metrics_bar, text="📋 Xem Nhật Ký / Log Chi Tiết", command=self._show_vietnamese_log_popup)
        btn_view_log.pack(side=tk.RIGHT, padx=(10, 0))

        self.lbl_summary = ttk.Label(metrics_bar, text="Chưa nạp ảnh", font=("Segoe UI", 9), foreground="#f1fa8c")
        self.lbl_summary.pack(side=tk.RIGHT)

        # Bảng Treeview hiển thị danh sách vật thể
        tree_scroll = ttk.Scrollbar(bottom_panel)
        tree_scroll.pack(side=tk.RIGHT, fill=tk.Y)

        cols = ("id", "name", "conf", "type", "bbox", "reason")
        self.tree = ttk.Treeview(
            bottom_panel,
            columns=cols,
            show="headings",
            yscrollcommand=tree_scroll.set,
            selectmode="browse",
            height=6,
        )
        tree_scroll.config(command=self.tree.yview)

        self.tree.heading("id", text="#")
        self.tree.heading("name", text="Tên Vật Thể")
        self.tree.heading("conf", text="Độ Tin Cậy")
        self.tree.heading("type", text="Loại Quyết Định")
        self.tree.heading("bbox", text="Tọa Độ Hộp [x1, y1, x2, y2]")
        self.tree.heading("reason", text="Giải Thích Logic Thuật Toán")

        self.tree.column("id", width=35, anchor=tk.CENTER)
        self.tree.column("name", width=140, anchor=tk.W)
        self.tree.column("conf", width=85, anchor=tk.CENTER)
        self.tree.column("type", width=175, anchor=tk.W)
        self.tree.column("bbox", width=160, anchor=tk.CENTER)
        self.tree.column("reason", width=420, anchor=tk.W)

        self.tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.tree.bind("<Double-1>", self._show_vietnamese_log_popup)

        # 3. Thanh trạng thái đáy (Status Bar)
        self.status_var = tk.StringVar(value="Đang khởi tạo ứng dụng...")
        status_bar = ttk.Frame(self.root, style="TFrame")
        status_bar.pack(side=tk.BOTTOM, fill=tk.X)

        status_lbl = ttk.Label(status_bar, textvariable=self.status_var, style="Status.TLabel", padding=(15, 5))
        status_lbl.pack(side=tk.LEFT, fill=tk.X)

        self._draw_placeholder("Nhấn 'Chọn file ảnh từ máy' hoặc bấm 1 kịch bản mẫu bên trái để kiểm thử.")

    # ==========================================================================
    # QUẢN LÝ MÔ HÌNH VÀ LUỒNG XỬ LÝ
    # ==========================================================================
    def _init_models_thread(self):
        try:
            self.recognizer = SLAMCVRecognizer()
            dev_str = f"Thiết bị: {self.recognizer.device.upper()}"
            self.root.after(0, lambda: self.device_badge.config(text=dev_str))
            self.root.after(0, lambda: self.status_var.set("Sẵn sàng! Đã nạp thành công YOLO11n và MobileNetV3."))
        except Exception as e:
            err_msg = f"Lỗi nạp mô hình: {e}"
            self.root.after(0, lambda: self.status_var.set(err_msg))
            self.root.after(0, lambda: messagebox.showerror("Lỗi Khởi Tạo", err_msg))

    def _process_image_async(self, img_bgr: np.ndarray, is_grid: bool = False, label: str = ""):
        if self.recognizer is None:
            messagebox.showwarning("Đang Khởi Tạo", "Mô hình nhận diện đang được nạp, vui lòng đợi vài giây...")
            return

        self.status_var.set(f"Đang phân tích hình ảnh ({label})...")

        def worker():
            t0 = time.perf_counter()
            if is_grid:
                grid_results, vis, lat = self.recognizer.recognize_grid_2x2(img_bgr)
                # Gom phẳng kết quả 4 ô
                flattened = []
                idx_counter = 1
                for p_name, p_res in grid_results:
                    for obj in p_res:
                        obj_copy = dict(obj)
                        obj_copy["object_id"] = idx_counter
                        obj_copy["panel_name"] = p_name
                        flattened.append(obj_copy)
                        idx_counter += 1
                results = flattened
            else:
                results, vis, lat = self.recognizer.recognize_scene(img_bgr)

            self.root.after(0, lambda: self._update_results(img_bgr, vis, results, lat, is_grid))

        threading.Thread(target=worker, daemon=True).start()

    def _update_results(
        self,
        raw_bgr: np.ndarray,
        vis_bgr: np.ndarray,
        results: List[Dict[str, Any]],
        latency_ms: float,
        is_grid: bool,
    ):
        self.current_cv_img = raw_bgr
        self.current_vis_img = vis_bgr
        self.current_results = results

        # Cập nhật bảng kết quả
        for row in self.tree.get_children():
            self.tree.delete(row)

        for obj in results:
            oid = obj.get("object_id", 0)
            cname = obj.get("class_name", "unknown")
            disp_name = CLASS_DISPLAY_NAMES.get(cname, cname)
            conf = obj.get("confidence", 0.0) * 100.0
            dtype = obj.get("decision_type", "")
            bbox = str(obj.get("bbox", []))
            exp = obj.get("explanation", "")
            pname = obj.get("panel_name", "")
            if pname:
                disp_name = f"[{pname.split('(')[0].strip()}] {disp_name}"

            self.tree.insert("", tk.END, values=(oid, disp_name, f"{conf:.1f}%", dtype, bbox, exp))

        fps = 1000.0 / max(1.0, latency_ms)
        mode_str = "Lưới 2x2 (4 kịch bản)" if is_grid else "Ảnh đơn"
        self.lbl_summary.config(
            text=f"Phát hiện: {len(results)} vật thể  |  Độ trễ: {latency_ms:.1f}ms (~{fps:.1f} FPS)  |  Chế độ: {mode_str}"
        )
        self.status_var.set(f"Nhận diện hoàn tất: Tìm thấy {len(results)} vật thể trong {latency_ms:.1f}ms.")

        self._render_canvas_image(vis_bgr)

    def _show_vietnamese_log_popup(self, event=None):
        """Mở cửa sổ hiển thị toàn bộ nhật ký phân tích chi tiết bằng Tiếng Việt."""
        if not self.current_results:
            messagebox.showinfo("Nhật Ký", "Chưa có kết quả nhận diện nào. Hãy nạp ảnh trước!")
            return

        log_win = tk.Toplevel(self.root)
        log_win.title("Nhật Ký Nhận Diện Chi Tiết (Tiếng Việt)")
        log_win.geometry("820x600")
        log_win.minsize(680, 450)
        log_win.transient(self.root)
        log_win.configure(bg=self.bg_panel)

        header_frame = ttk.Frame(log_win, style="Panel.TFrame")
        header_frame.pack(fill=tk.X, padx=16, pady=(12, 6))

        ttk.Label(
            header_frame,
            text=f"📋 NHẬT KÝ CHI TIẾT — {len(self.current_results)} VẬT THỂ PHÁT HIỆN",
            font=("Segoe UI", 11, "bold"),
            foreground="#50fa7b",
        ).pack(side=tk.LEFT)

        txt_frame = ttk.Frame(log_win, style="Panel.TFrame")
        txt_frame.pack(fill=tk.BOTH, expand=True, padx=16, pady=6)

        scroll = ttk.Scrollbar(txt_frame)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)

        txt = tk.Text(
            txt_frame,
            wrap=tk.WORD,
            yscrollcommand=scroll.set,
            bg="#1e1f29",
            fg="#f8f8f2",
            insertbackground="#f8f8f2",
            font=("Consolas", 10),
            padx=12,
            pady=10,
        )
        scroll.config(command=txt.yview)
        txt.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        full_log = []
        full_log.append("=" * 75)
        full_log.append("NHẬT KÝ CHI TIẾT NHẬN DIỆN VẬT THỂ (SLAM_KLTN)")
        full_log.append(f"Thời gian: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
        full_log.append(f"Tổng số vật thể phát hiện: {len(self.current_results)}")
        full_log.append("=" * 75 + "\n")

        for idx, obj in enumerate(self.current_results, 1):
            v_log = obj.get("vietnamese_log")
            if not v_log:
                cname = obj.get("class_name", "")
                dname = CLASS_DISPLAY_NAMES.get(cname, cname)
                conf = obj.get("confidence", 0.0) * 100.0
                bbox = obj.get("bbox", [])
                exp = obj.get("explanation", "")
                v_log = f"Vật thể #{idx}: [{dname}] — Độ tin cậy: {conf:.1f}%\n  + Tọa độ (Bbox): {bbox}\n  + Cơ chế: {obj.get('decision_type')}\n  + Giải thích: {exp}"
            full_log.append(v_log)
            full_log.append("-" * 75)

        log_content = "\n".join(full_log)
        txt.insert(tk.END, log_content)
        txt.config(state=tk.DISABLED)

        btn_bar = ttk.Frame(log_win, style="Panel.TFrame")
        btn_bar.pack(fill=tk.X, padx=16, pady=(6, 12))

        def copy_log():
            self.root.clipboard_clear()
            self.root.clipboard_append(log_content)
            messagebox.showinfo("Đã sao chép", "Đã sao chép toàn bộ nhật ký vào Clipboard!", parent=log_win)

        ttk.Button(btn_bar, text="📋 Sao Chép Nhật Ký", command=copy_log).pack(side=tk.LEFT, padx=6)
        ttk.Button(btn_bar, text="Đóng", command=log_win.destroy).pack(side=tk.RIGHT, padx=6)

    # ==========================================================================
    # VẼ VÀ HIỂN THỊ HÌNH ẢNH TRÊN CANVAS
    # ==========================================================================
    def _draw_placeholder(self, text: str):
        self.canvas.delete("all")
        cw = self.canvas.winfo_width() or 800
        ch = self.canvas.winfo_height() or 500
        self.canvas.create_text(
            cw // 2,
            ch // 2,
            text=text,
            fill="#6272a4",
            font=("Segoe UI", 12, "italic"),
            justify=tk.CENTER,
        )

    def _render_canvas_image(self, bgr_img: np.ndarray):
        cw = self.canvas.winfo_width()
        ch = self.canvas.winfo_height()
        if cw < 30 or ch < 30 or bgr_img is None or bgr_img.size == 0:
            return

        ih, iw = bgr_img.shape[:2]
        scale = min(float(cw) / float(iw), float(ch) / float(ih))
        nw = max(1, int(round(iw * scale)))
        nh = max(1, int(round(ih * scale)))

        resized = cv2.resize(bgr_img, (nw, nh), interpolation=cv2.INTER_AREA)
        rgb = cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
        pil_img = Image.fromarray(rgb)

        self.tk_image = ImageTk.PhotoImage(pil_img)
        self.canvas.delete("all")
        px = (cw - nw) // 2
        py = (ch - nh) // 2
        self.canvas.create_image(px, py, anchor=tk.NW, image=self.tk_image)

    def _on_canvas_resize(self, event):
        if self.current_vis_img is not None:
            self._render_canvas_image(self.current_vis_img)

    # ==========================================================================
    # CÁC SỰ KIỆN NÚT BẤM (BUTTON HANDLERS)
    # ==========================================================================
    def _on_browse_image(self):
        self._stop_webcam_if_running()
        path = filedialog.askopenfilename(
            title="Chọn file ảnh cần nhận diện",
            filetypes=[("Hình ảnh", "*.jpg *.jpeg *.png *.bmp *.webp"), ("Tất cả", "*.*")],
        )
        if not path:
            return

        img = cv2.imread(path)
        if img is None:
            messagebox.showerror("Lỗi", f"Không đọc được file ảnh: {path}")
            return

        self._process_image_async(img, is_grid=False, label=Path(path).name)

    def _on_batch_images(self):
        """Nhận diện cùng lúc nhiều file ảnh do người dùng chọn."""
        self._stop_webcam_if_running()
        paths = filedialog.askopenfilenames(
            title="Chọn nhiều file ảnh để nhận diện cùng lúc",
            filetypes=[("Hình ảnh", "*.jpg *.jpeg *.png *.bmp *.webp"), ("Tất cả", "*.*")],
        )
        if not paths:
            return
        file_paths = [Path(p) for p in paths]
        self._run_batch_worker(file_paths)

    def _on_batch_folder(self):
        """Nhận diện toàn bộ ảnh trong một thư mục do người dùng chọn."""
        self._stop_webcam_if_running()
        folder = filedialog.askdirectory(title="Chọn thư mục chứa các ảnh cần nhận diện")
        if not folder:
            return
        fpath = Path(folder)
        file_paths = []
        seen = set()
        for ext in ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.webp"):
            for p in fpath.glob(ext):
                if p.resolve() not in seen and "_result" not in p.name and "_annotated" not in p.name:
                    seen.add(p.resolve())
                    file_paths.append(p)
        file_paths = sorted(file_paths)
        if not file_paths:
            messagebox.showinfo("Thông Báo", f"Không tìm thấy ảnh gốc hợp lệ trong thư mục:\n{folder}")
            return
        self._run_batch_worker(file_paths)

    def _on_open_output(self):
        """Mở thư mục output trong Windows Explorer."""
        out_dir = (ROOT / "output").resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        try:
            os.startfile(str(out_dir))
        except Exception:
            messagebox.showinfo("Thư Mục Output", f"Đường dẫn thư mục lưu ảnh:\n{out_dir}")

    def _on_clean_output(self):
        """Dọn dẹp sạch toàn bộ file kết quả trong thư mục output."""
        out_dir = (ROOT / "output").resolve()
        if not out_dir.is_dir():
            messagebox.showinfo("Thông Báo", "Thư mục output chưa tồn tại.")
            return

        files = [p for p in out_dir.iterdir() if p.is_file() and p.name != ".gitkeep"]
        if not files:
            messagebox.showinfo("Thông Báo", "Thư mục output hiện đang trống.")
            return

        confirm = messagebox.askyesno(
            "Xác Nhận Dọn Dẹp",
            f"Thư mục 'output' đang có {len(files)} file kết quả cũ.\n\n"
            f"Bạn có muốn XÓA SẠCH để làm trống thư mục không?",
        )
        if not confirm:
            return

        deleted_count = 0
        for f in files:
            try:
                f.unlink()
                deleted_count += 1
            except Exception as e:
                print(f"[WARN] Không xóa được {f}: {e}")

        self.status_var.set(f"Đã dọn sạch {deleted_count} file trong thư mục output.")
        messagebox.showinfo("Đã Dọn Dẹp", f"Đã xóa thành công {deleted_count} file cũ trong thư mục output!")

    def _run_batch_worker(self, file_paths: List[Path]):
        """Tiến trình xử lý nhận diện hàng loạt ảnh và xuất vào thư mục output."""
        if self.recognizer is None:
            messagebox.showwarning("Đang Khởi Tạo", "Mô hình nhận diện đang được nạp, vui lòng đợi vài giây...")
            return

        out_dir = (ROOT / "output").resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        total = len(file_paths)
        if total == 0:
            return

        # Kiểm tra và hỏi dọn dẹp file cũ trong output
        old_files = [p for p in out_dir.iterdir() if p.is_file() and p.name != ".gitkeep"]
        if old_files:
            ask_clean = messagebox.askyesno(
                "Dọn Dẹp Thư Mục Output",
                f"Thư mục 'output' hiện đang có {len(old_files)} file cũ.\n\n"
                f"Bạn có muốn XÓA CÁC FILE CŨ để chỉ lưu kết quả của đợt nhận diện mới này không?\n\n"
                f"- Bấm Yes: Xóa file cũ, chỉ lưu ảnh của đợt này.\n"
                f"- Bấm No: Giữ lại file cũ và tiếp tục lưu.",
            )
            if ask_clean:
                for f in old_files:
                    try:
                        f.unlink()
                    except Exception:
                        pass

        # Cửa sổ tiến trình hiển thị cho người dùng
        progress_win = tk.Toplevel(self.root)
        progress_win.title("Nhận diện hàng loạt (Batch Recognition)")
        progress_win.geometry("520x210")
        progress_win.resizable(False, False)
        progress_win.transient(self.root)
        progress_win.grab_set()
        progress_win.configure(bg=self.bg_panel)

        ttk.Label(
            progress_win,
            text=f"ĐANG NHẬN DIỆN {total} ẢNH HÀNG LOẠT",
            style="Header.TLabel",
        ).pack(pady=(16, 4))

        lbl_status = ttk.Label(
            progress_win,
            text="Chuẩn bị bắt đầu...",
            style="TLabel",
        )
        lbl_status.pack(pady=4)

        pbar = ttk.Progressbar(progress_win, maximum=total, length=460, mode="determinate")
        pbar.pack(pady=10)

        lbl_stats = ttk.Label(
            progress_win,
            text=f"Tiến độ: 0/{total}  |  Đã lưu vào: output/",
            style="SubHeader.TLabel",
        )
        lbl_stats.pack(pady=4)

        def worker():
            t_start = time.perf_counter()
            processed_count = 0
            total_objs = 0
            csv_records = []
            batch_logs = []
            last_img_bgr = None
            last_vis_bgr = None
            last_results = []
            last_lat = 0.0

            for idx, p in enumerate(file_paths):
                fname = p.name
                def update_ui(i=idx, fn=fname):
                    pbar.configure(value=i)
                    lbl_status.config(text=f"Đang xử lý [{i+1}/{total}]: {fn}")
                    lbl_stats.config(text=f"Tiến độ: {i+1}/{total}  |  Vật thể tìm thấy: {total_objs}")
                    self.status_var.set(f"Batch: [{i+1}/{total}] {fn}...")
                self.root.after(0, update_ui)

                img = cv2.imread(str(p))
                if img is None:
                    continue

                results, vis, lat = self.recognizer.recognize_scene(img)
                processed_count += 1
                total_objs += len(results)

                # Lưu ảnh kết quả vào folder output/
                out_path = out_dir / f"{p.stem}_result.jpg"
                cv2.imwrite(str(out_path), vis)

                # Thu thập log tiếng Việt chi tiết cho ảnh này
                img_log_lines = []
                img_log_lines.append(f"[ẢNH {idx+1}/{total}]: {p.name}")
                img_log_lines.append(f"- Kích thước: {img.shape[1]}x{img.shape[0]} px  |  Độ trễ xử lý: {lat:.1f}ms")
                img_log_lines.append(f"- Số vật thể phát hiện: {len(results)} vật thể")
                img_log_lines.append(f"- File ảnh kết quả: {out_path.name}")
                for o in results:
                    v_log = o.get("vietnamese_log")
                    if v_log:
                        img_log_lines.append(v_log)
                    else:
                        dname = CLASS_DISPLAY_NAMES.get(o.get('class_name'), o.get('class_name'))
                        img_log_lines.append(f"  * Vật thể #{o.get('object_id')}: [{dname}] ({o.get('confidence',0)*100:.1f}%) | Bbox={o.get('bbox')} | {o.get('explanation')}")

                batch_logs.append("\n".join(img_log_lines))

                for o in results:
                    csv_records.append({
                        "file_name": p.name,
                        "output_file": out_path.name,
                        "object_id": o.get("object_id", ""),
                        "class_name": o.get("class_name", ""),
                        "display_name": CLASS_DISPLAY_NAMES.get(o.get("class_name", ""), ""),
                        "confidence": f"{o.get('confidence', 0.0)*100:.2f}%",
                        "bbox": str(o.get("bbox", [])),
                        "decision_type": o.get("decision_type", ""),
                        "explanation": o.get("explanation", ""),
                    })

                last_img_bgr = img
                last_vis_bgr = vis
                last_results = results
                last_lat = lat

            elapsed = time.perf_counter() - t_start
            avg_ms = (elapsed * 1000.0) / max(1, processed_count)
            t_str = datetime.now().strftime("%Y%m%d_%H%M%S")

            # 1. Xuất báo cáo CSV
            csv_path = out_dir / f"batch_summary_{t_str}.csv"
            try:
                with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
                    writer = csv.DictWriter(f, fieldnames=[
                        "file_name", "output_file", "object_id", "class_name", "display_name",
                        "confidence", "bbox", "decision_type", "explanation"
                    ])
                    writer.writeheader()
                    writer.writerows(csv_records)
            except Exception as err:
                print(f"[WARN] Lỗi ghi CSV: {err}")

            # 2. Xuất file nhật ký tiếng Việt chi tiết (nhat_ky_nhan_dien.txt)
            txt_log_path = out_dir / "nhat_ky_nhan_dien.txt"
            txt_log_path_ts = out_dir / f"nhat_ky_{t_str}.txt"
            try:
                log_lines = []
                log_lines.append("=" * 80)
                log_lines.append("NHẬT KÝ CHI TIẾT NHẬN DIỆN VẬT THỂ — BATCH RUN (SLAM_KLTN)")
                log_lines.append(f"Thời gian thực hiện: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
                log_lines.append(f"Tổng số ảnh xử lý: {processed_count}/{total} ảnh")
                log_lines.append(f"Tổng số vật thể phát hiện: {total_objs} vật thể")
                log_lines.append(f"Tổng thời gian: {elapsed:.2f}s (Trung bình: {avg_ms:.1f}ms/ảnh)")
                log_lines.append("=" * 80 + "\n")

                for record in batch_logs:
                    log_lines.append(record)
                    log_lines.append("-" * 80 + "\n")

                log_content = "\n".join(log_lines)
                with open(txt_log_path, "w", encoding="utf-8") as f:
                    f.write(log_content)
                with open(txt_log_path_ts, "w", encoding="utf-8") as f:
                    f.write(log_content)
            except Exception as err:
                print(f"[WARN] Lỗi ghi file nhật ký log tiếng Việt: {err}")

            def on_complete():
                try:
                    progress_win.destroy()
                except Exception:
                    pass

                if last_vis_bgr is not None:
                    self._update_results(last_img_bgr, last_vis_bgr, last_results, last_lat, is_grid=False)

                self.status_var.set(f"Đã hoàn thành nhận diện {processed_count} ảnh trong {elapsed:.2f}s.")
                msg = (
                    f"ĐÃ HOÀN TẤT NHẬN DIỆN HÀNG LOẠT!\n\n"
                    f"✓ Số ảnh đã xử lý: {processed_count}/{total} ảnh\n"
                    f"✓ Tổng số vật thể phát hiện: {total_objs} vật thể\n"
                    f"✓ Tổng thời gian: {elapsed:.2f}s (Trung bình: {avg_ms:.1f}ms/ảnh)\n"
                    f"✓ File nhật ký Tiếng Việt: nhat_ky_nhan_dien.txt\n"
                    f"✓ Báo cáo thống kê CSV: {csv_path.name}\n"
                    f"✓ Thư mục lưu ảnh kết quả: {out_dir}\n\n"
                    f"Bạn có muốn mở file NHẬT KÝ CHI TIẾT (nhat_ky_nhan_dien.txt) ngay bây giờ không?\n\n"
                    f"- Bấm Yes: Mở file Nhật ký log (Tiếng Việt) để xem chi tiết từng ảnh.\n"
                    f"- Bấm No: Mở thư mục 'output' chứa ảnh kết quả."
                )
                res = messagebox.askyesnocancel("Hoàn Tất Nhận Diện", msg)
                if res is True:
                    try:
                        os.startfile(str(txt_log_path))
                    except Exception:
                        os.startfile(str(out_dir))
                elif res is False:
                    try:
                        os.startfile(str(out_dir))
                    except Exception:
                        pass

            self.root.after(0, on_complete)

        threading.Thread(target=worker, daemon=True).start()

    def _on_browse_grid(self):
        self._stop_webcam_if_running()
        path = filedialog.askopenfilename(
            title="Chọn ảnh lưới 2x2 gồm 4 kịch bản",
            filetypes=[("Hình ảnh", "*.jpg *.jpeg *.png *.bmp *.webp"), ("Tất cả", "*.*")],
        )
        if not path:
            return

        img = cv2.imread(path)
        if img is None:
            messagebox.showerror("Lỗi", f"Không đọc được file ảnh: {path}")
            return

        self._process_image_async(img, is_grid=True, label=f"Lưới 2x2: {Path(path).name}")

    def _on_select_sample(self, fname: str, is_grid: bool):
        self._stop_webcam_if_running()

        # Tìm ảnh mẫu ở test_samples hoặc sample_demo
        search_dirs = [ROOT / "test_samples", ROOT / "sample_demo"]
        target_path: Optional[Path] = None

        for d in search_dirs:
            cand = d / fname
            if cand.is_file():
                target_path = cand
                break

        if target_path is None:
            messagebox.showwarning("Không tìm thấy", f"Chưa tìm thấy file ảnh mẫu: {fname}")
            return

        img = cv2.imread(str(target_path))
        if img is None:
            messagebox.showerror("Lỗi", f"Không đọc được ảnh mẫu: {target_path}")
            return

        self._process_image_async(img, is_grid=is_grid, label=f"Mẫu: {fname}")

    def _on_save_annotated(self):
        if self.current_vis_img is None:
            messagebox.showinfo("Thông Báo", "Chưa có ảnh kết quả nhận diện để lưu.")
            return

        path = filedialog.asksaveasfilename(
            title="Lưu ảnh kết quả nhận diện",
            defaultextension=".jpg",
            filetypes=[("JPEG", "*.jpg"), ("PNG", "*.png")],
            initialfile=f"result_{time.strftime('%Y%m%d_%H%M%S')}.jpg",
        )
        if not path:
            return

        cv2.imwrite(path, self.current_vis_img)
        messagebox.showinfo("Đã Lưu", f"Đã lưu ảnh kết quả thành công tại:\n{path}")

    # ==========================================================================
    # XỬ LÝ WEBCAM
    # ==========================================================================
    def _toggle_webcam(self):
        if self.is_webcam_running:
            self._stop_webcam_if_running()
        else:
            self._start_webcam()

    def _start_webcam(self):
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            messagebox.showerror("Lỗi Webcam", "Không thể kết nối đến Camera (device 0).")
            self.cap = None
            return

        self.is_webcam_running = True
        self.btn_webcam.config(text="⏹ Dừng Webcam")
        self.btn_snap.config(state=tk.NORMAL)
        self.status_var.set("Webcam đang hoạt động. Nhấn 'Nhận diện khung hình' để phân tích.")
        self._webcam_loop()

    def _stop_webcam_if_running(self):
        self.is_webcam_running = False
        if self.cap is not None:
            self.cap.release()
            self.cap = None
        self.btn_webcam.config(text="📷 Bật Webcam")
        self.btn_snap.config(state=tk.DISABLED)

    def _webcam_loop(self):
        if not self.is_webcam_running or self.cap is None:
            return

        ret, frame = self.cap.read()
        if ret and frame is not None:
            self.current_cv_img = frame
            # Nếu chưa có ảnh phân tích tĩnh, hiển thị luồng video thô lên canvas
            if self.current_vis_img is None:
                self._render_canvas_image(frame)

        self.root.after(30, self._webcam_loop)

    def _on_snap_webcam(self):
        if self.current_cv_img is not None:
            self._process_image_async(self.current_cv_img.copy(), is_grid=False, label="Khung hình Webcam")


def main():
    root = tk.Tk()
    app = CVTestApp(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app._stop_webcam_if_running(), root.destroy()))
    root.mainloop()


if __name__ == "__main__":
    main()
