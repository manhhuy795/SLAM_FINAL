#!/usr/bin/env python3
"""Lightweight USB webcam HTTP/MJPEG + snapshot server for AMR-01 Tier-3 tray camera on Pi 5.

Endpoints (default port 8081):
  GET /health        -> JSON camera status (including actual negotiated width/height & rotate)
  GET /snapshot.jpg  -> latest JPEG frame; supports header X-Flush-Frames: N (or ?flush=N)
                        to discard N stale buffered frames after robot stops
  GET /stream        -> live MJPEG stream for browser <img> (auto-closes after 5s no-frame)

Check native uncropped MJPG resolutions on Pi 5:
  v4l2-ctl -d /dev/video0 --list-formats-ext
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2

ROTATE_CODES = {
    0: None,
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}


def normalize_rotate_deg(deg: int) -> int:
    val = int(deg) % 360
    if val not in ROTATE_CODES:
        raise ValueError(f"Unsupported CAMERA_ROTATE={deg}; expected one of 0, 90, 180, 270")
    return val


def rotate_bgr_frame(frame, rotate_deg: int):
    code = ROTATE_CODES.get(int(rotate_deg) % 360)
    if code is None:
        return frame
    return cv2.rotate(frame, code)


class CameraGrabber:
    def __init__(self, device=0, width=1280, height=720, fps=10, quality=80, rotate=0):
        self.device = device
        self.width = width
        self.height = height
        self.actual_width = width
        self.actual_height = height
        self.fps = max(1, fps)
        self.quality = max(40, min(95, quality))
        self.rotate = normalize_rotate_deg(rotate)
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop = threading.Event()
        self._jpeg = None
        self._frame_seq = 0
        self._last_ts = 0.0
        self._error = ""
        self._pending_flush = 0
        self._thread = threading.Thread(target=self._run, name="amr-cam-grabber", daemon=True)
        self._thread.start()

    def _run(self):
        cap = None
        period = 1.0 / self.fps
        while not self._stop.is_set():
            if cap is None or not cap.isOpened():
                cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
                if not cap.isOpened():
                    cap = cv2.VideoCapture(self.device)
                if not cap.isOpened():
                    with self._cond:
                        self._error = f"Cannot open camera device {self.device}"
                        self._cond.notify_all()
                    time.sleep(2.0)
                    continue
                # Request MJPG at uncropped full-sensor resolution (default 1280x720)
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv2.CAP_PROP_FPS, self.fps)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                cap.set(cv2.CAP_PROP_ZOOM, 0)

            t0 = time.monotonic()
            with self._lock:
                flush_n = self._pending_flush
                self._pending_flush = 0

            # Discard N buffered frames so snapshots after robot stops are strictly fresh.
            for _ in range(flush_n):
                cap.grab()

            ok, frame = cap.read()
            if not ok or frame is None:
                with self._cond:
                    self._error = "Failed to read frame from USB webcam"
                    self._cond.notify_all()
                cap.release()
                cap = None
                time.sleep(0.5)
                continue

            frame = rotate_bgr_frame(frame, self.rotate)
            fh, fw = frame.shape[:2]
            ok_enc, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality])
            if ok_enc:
                with self._cond:
                    self.actual_width = int(fw)
                    self.actual_height = int(fh)
                    self._jpeg = buf.tobytes()
                    self._frame_seq += 1
                    self._last_ts = time.time()
                    self._error = ""
                    self._cond.notify_all()

            sleep_s = period - (time.monotonic() - t0)
            if sleep_s > 0:
                with self._cond:
                    if self._pending_flush == 0:
                        self._cond.wait(timeout=sleep_s)

        if cap is not None:
            cap.release()

    def get_frame(self):
        with self._lock:
            return self._jpeg, self._frame_seq, self._last_ts, self._error

    def get_fresh_frame(self, flush_frames: int = 3, timeout_sec: float = 2.0):
        """Request N buffer-flush grabs and wait for a brand-new captured frame."""
        n = max(1, min(5, int(flush_frames)))
        deadline = time.monotonic() + max(0.2, float(timeout_sec))
        with self._cond:
            start_seq = self._frame_seq
            self._pending_flush = max(self._pending_flush, n)
            self._cond.notify_all()
            while self._frame_seq <= start_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._cond.wait(timeout=remaining)
            return self._jpeg, self._frame_seq, self._last_ts, self._error

    def stop(self):
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        self._thread.join(timeout=2.0)


def make_handler(grabber: CameraGrabber):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            if path == "/health":
                jpeg, seq, ts, err = grabber.get_frame()
                online = jpeg is not None and (time.time() - ts) < 5.0
                body = json.dumps({
                    "online": online,
                    "device": grabber.device,
                    "width": grabber.actual_width,
                    "height": grabber.actual_height,
                    "rotate": grabber.rotate,
                    "frame_seq": seq,
                    "error": err,
                }).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self._cors()
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/snapshot.jpg":
                flush_frames = 0
                raw_flush = self.headers.get("X-Flush-Frames")
                if raw_flush is None:
                    qs = parse_qs(parsed.query)
                    if "flush" in qs and qs["flush"]:
                        raw_flush = qs["flush"][0]
                if raw_flush is not None:
                    try:
                        flush_frames = max(0, min(5, int(raw_flush)))
                    except ValueError:
                        flush_frames = 0

                if flush_frames > 0:
                    jpeg, _, ts, err = grabber.get_fresh_frame(flush_frames=flush_frames)
                else:
                    jpeg, _, ts, err = grabber.get_frame()

                if jpeg is None or (time.time() - ts) > 5.0:
                    msg = (err or "Camera frame unavailable").encode("utf-8")
                    self.send_response(503)
                    self.send_header("Content-Type", "text/plain; charset=utf-8")
                    self._cors()
                    self.end_headers()
                    self.wfile.write(msg)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self._cors()
                self.end_headers()
                self.wfile.write(jpeg)
                return

            if path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self._cors()
                self.end_headers()
                last_seq = -1
                last_sent_mono = time.monotonic()
                try:
                    while True:
                        jpeg, seq, _, _ = grabber.get_frame()
                        if jpeg is None or seq == last_seq:
                            if time.monotonic() - last_sent_mono > 5.0:
                                return
                            time.sleep(0.05)
                            continue
                        last_seq = seq
                        last_sent_mono = time.monotonic()
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpeg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self.send_response(404)
            self._cors()
            self.end_headers()

    return Handler


def main():
    parser = argparse.ArgumentParser(description="AMR-01 Tier-3 USB Webcam MJPEG/Snapshot Server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--device", type=int, default=0)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--rotate", type=int, default=int(os.getenv("CAMERA_ROTATE", "0")))
    args = parser.parse_args()

    grabber = CameraGrabber(
        device=args.device,
        width=args.width,
        height=args.height,
        fps=args.fps,
        rotate=args.rotate,
    )
    server = ThreadingHTTPServer((args.host, args.port), make_handler(grabber))
    print(
        f"[camera_stream] Serving /dev/video{args.device} ({args.width}x{args.height}@{args.fps}, rotate={grabber.rotate}) "
        f"on http://{args.host}:{args.port} (/stream, /snapshot.jpg, /health)",
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        grabber.stop()


if __name__ == "__main__":
    main()
