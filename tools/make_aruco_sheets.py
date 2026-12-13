#!/usr/bin/env python3
"""Printable ArUco sheets (A4, true scale) for overhead-camera ground truth of AMR-01.

Page 1: robot marker (DICT_4X4_50, ID 10) for the top of the 3rd-tier mica plate; its x axis
        (arrow) must point to the robot nose (+X of base_link).
Pages 2-5: arena reference markers ID 0..3 for the four corners.
Every page carries a 100 mm scale bar: print at 100 % ("Actual size", no "Fit to page") and check
the bar and the marker side with a ruler before use.

Usage: py -3.11 tools/make_aruco_sheets.py [--size-mm 100] [--out docs/ground_truth/aruco_A4.pdf]
"""
from __future__ import annotations

import argparse
from pathlib import Path

import cv2
from PIL import Image, ImageDraw, ImageFont

DPI = 300
A4_MM = (210.0, 297.0)
DICT = cv2.aruco.DICT_4X4_50
ROBOT_ID = 10
CORNER_IDS = (0, 1, 2, 3)
FONT_CANDIDATES = ("C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")


def mm(v):
    return int(round(v * DPI / 25.4))


def font(size_pt):
    for path in FONT_CANDIDATES:
        if Path(path).is_file():
            return ImageFont.truetype(path, int(size_pt * DPI / 72))
    return ImageFont.load_default()


def marker_image(marker_id, side_px):
    dictionary = cv2.aruco.getPredefinedDictionary(DICT)
    img = cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    return Image.fromarray(img).convert("L")


def page(marker_id, size_mm, title, lines, robot=False):
    w, h = mm(A4_MM[0]), mm(A4_MM[1])
    im = Image.new("L", (w, h), 255)
    d = ImageDraw.Draw(im)
    side = mm(size_mm)
    x0, y0 = (w - side) // 2, mm(68)
    im.paste(marker_image(marker_id, side), (x0, y0))

    # cut guide: white quiet zone of one cell (size/6) around the marker, dashed
    q = side // 6
    box = (x0 - q, y0 - q, x0 + side + q, y0 + side + q)
    for i in range(box[0], box[2], mm(4)):
        d.line([(i, box[1]), (min(i + mm(2), box[2]), box[1])], fill=0, width=2)
        d.line([(i, box[3]), (min(i + mm(2), box[2]), box[3])], fill=0, width=2)
    for j in range(box[1], box[3], mm(4)):
        d.line([(box[0], j), (box[0], min(j + mm(2), box[3]))], fill=0, width=2)
        d.line([(box[2], j), (box[2], min(j + mm(2), box[3]))], fill=0, width=2)

    # centre ticks outside the quiet zone (for measuring the marker centre offset)
    cx, cy = x0 + side // 2, y0 + side // 2
    t = mm(6)
    d.line([(cx, box[1] - t), (cx, box[1] - mm(1))], fill=0, width=3)
    d.line([(cx, box[3] + mm(1)), (cx, box[3] + t)], fill=0, width=3)
    d.line([(box[0] - t, cy), (box[0] - mm(1), cy)], fill=0, width=3)
    d.line([(box[2] + mm(1), cy), (box[2] + t, cy)], fill=0, width=3)

    if robot:  # marker +x axis = top edge left->right = robot nose
        ay = y0 - q - mm(9)
        d.line([(x0, ay), (x0 + side, ay)], fill=0, width=6)
        d.polygon([(x0 + side, ay), (x0 + side - mm(6), ay - mm(3)), (x0 + side - mm(6), ay + mm(3))], fill=0)
        d.text((x0 + side + mm(3), ay - mm(4)), "+X (mũi robot)", font=font(12), fill=0)

    d.text((mm(15), mm(12)), title, font=font(20), fill=0)
    d.text((mm(15), mm(24)), f"ArUco DICT_4X4_50 · ID {marker_id} · cạnh đen {size_mm:.0f} mm", font=font(12), fill=0)
    yy = y0 + side + q + mm(14)
    for line in lines:
        d.text((mm(15), yy), line, font=font(11), fill=0)
        yy += mm(7)

    # 100 mm scale bar
    by = h - mm(25)
    d.rectangle([mm(15), by, mm(115), by + mm(4)], outline=0, width=3)
    for k in range(11):
        xk = mm(15 + 10 * k)
        d.line([(xk, by - mm(2)), (xk, by)], fill=0, width=2)
    d.text((mm(120), by - mm(2)), "100 mm — đo lại bằng thước sau khi in", font=font(10), fill=0)
    return im


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--size-mm", type=float, default=100.0)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "docs" / "ground_truth" / "aruco_A4.pdf"))
    args = ap.parse_args()
    s = args.size_mm
    pages = [page(ROBOT_ID, s, "AMR-01 — marker robot (ID 10)", [
        "Dán phẳng lên mặt mica tầng 3, mũi tên +X song song trục dọc robot, chỉ về mũi.",
        "Không cần đặt tâm marker trùng tâm LiDAR: đo offset (dx, dy) từ tâm LiDAR tới",
        "tâm marker (vạch chia giữa 4 cạnh) theo trục robot, ghi vào ground-truth config.",
        "Đo chiều cao mặt marker so với sàn: h = ______ mm.",
    ], robot=True)]
    for cid in CORNER_IDS:
        pages.append(page(cid, s, f"Sa bàn — marker góc {cid}", [
            "4 marker góc 0-1-2-3 theo chiều kim đồng hồ nhìn từ trên xuống, bắt đầu từ góc gần HOME.",
            "Đặt NGOÀI vùng robot chạy, kê cao bằng mặt marker robot (cùng h) để tránh sai số thị sai.",
            "Đo tọa độ tâm marker trên sàn bằng thước (hệ sa bàn): x = ______ mm, y = ______ mm.",
        ]))
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    pages[0].save(out, save_all=True, append_images=pages[1:], resolution=DPI)
    pages[0].resize((pages[0].width // 4, pages[0].height // 4)).save(out.with_suffix(".preview.png"))
    print(f"wrote {out} ({len(pages)} pages, A4 @ {DPI} dpi, marker {s:.0f} mm)")


if __name__ == "__main__":
    main()
