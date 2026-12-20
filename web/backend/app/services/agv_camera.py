"""SSRF-safe configuration and JPEG snapshot fetcher for LINE-01 Android IP Webcam."""
from __future__ import annotations

import http.client
import ipaddress
import json
import os
from datetime import datetime, timezone
from pathlib import Path
from threading import Lock
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import urlparse
from urllib.request import HTTPRedirectHandler, Request as UrlRequest, build_opener

from fastapi import HTTPException

MAX_AGV_SNAPSHOT_BYTES = 5 * 1024 * 1024  # 5 MB hard cap
_CONFIG_PATH = Path(__file__).resolve().parents[2] / "data" / "agv_camera.json"
_lock = Lock()
_cached_config: dict[str, Any] | None = None


class _NoRedirectError(RuntimeError):
    """Raised when the IP Webcam endpoint responds with an HTTP redirect."""


class _NoRedirectHandler(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise _NoRedirectError(f"Blocked redirect ({code})")


def validate_agv_camera_url(raw_url: str | None) -> str:
    """Validate Android IP Webcam base URL against SSRF.

    Accepts empty string (disables camera) or ``http://<private-ipv4>[:<port>]``.
    Rejects non-HTTP schemes, hostnames (DNS rebinding), credentials, paths/queries,
    public IPs, link-local metadata IPs (169.254.0.0/16), multicast, and reserved ranges.
    """
    text = (raw_url or "").strip()
    if not text:
        return ""

    if "://" not in text:
        text = f"http://{text}"

    parsed = urlparse(text)
    if parsed.scheme != "http":
        raise ValueError("Chỉ chấp nhận giao thức http:// cho Android IP Webcam trong mạng LAN.")
    if parsed.username or parsed.password:
        raise ValueError("Không hỗ trợ tài khoản/mật khẩu nhúng trong URL camera.")
    if parsed.query or parsed.fragment:
        raise ValueError("URL camera không được chứa tham số truy vấn (? hoặc #).")
    if parsed.path not in ("", "/"):
        raise ValueError("Chỉ nhập địa chỉ gốc (ví dụ http://192.168.1.55:8080), không thêm đường dẫn phụ.")

    host = (parsed.hostname or "").strip()
    if not host:
        raise ValueError("Thiếu địa chỉ IP của điện thoại Android IP Webcam.")

    try:
        ip = ipaddress.IPv4Address(host)
    except ValueError as exc:
        raise ValueError(
            "Địa chỉ camera phải là IPv4 nội bộ cụ thể (ví dụ 192.168.1.55), không dùng tên miền."
        ) from exc

    allow_loopback = os.getenv("WRMS_ALLOW_LOOPBACK_CAMERA", "0").strip().lower() in ("1", "true", "yes")
    is_allowed_private = (
        ip in ipaddress.IPv4Network("10.0.0.0/8")
        or ip in ipaddress.IPv4Network("172.16.0.0/12")
        or ip in ipaddress.IPv4Network("192.168.0.0/16")
        or (allow_loopback and ip == ipaddress.IPv4Address("127.0.0.1"))
    )
    if not is_allowed_private or ip.is_link_local or ip.is_multicast or ip.is_unspecified:
        raise ValueError("Chỉ cho phép địa chỉ IPv4 mạng LAN nội bộ (192.168.x.x, 10.x.x.x, 172.16-31.x.x).")

    try:
        port = parsed.port if parsed.port is not None else 8080
    except ValueError as exc:
        raise ValueError("Cổng (port) camera không hợp lệ.") from exc
    if port < 1 or port > 65535:
        raise ValueError("Cổng (port) camera phải nằm trong khoảng 1–65535.")

    return f"http://{ip}:{port}"


def _read_disk_config() -> dict[str, Any]:
    if _CONFIG_PATH.is_file():
        try:
            raw = json.loads(_CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                base_url = validate_agv_camera_url(raw.get("base_url", ""))
                return {
                    "base_url": base_url,
                    "updated_at": raw.get("updated_at"),
                }
        except Exception:
            pass
    env_url = os.getenv("AGV_CAMERA_URL", "").strip()
    if env_url:
        try:
            return {"base_url": validate_agv_camera_url(env_url), "updated_at": None}
        except ValueError:
            pass
    return {"base_url": "", "updated_at": None}


def _format_config(raw: dict[str, Any]) -> dict[str, Any]:
    base_url = raw.get("base_url") or ""
    return {
        "base_url": base_url,
        "configured": bool(base_url),
        "video_url": f"{base_url}/video" if base_url else "",
        "snapshot_url": f"{base_url}/shot.jpg" if base_url else "",
        "updated_at": raw.get("updated_at"),
    }


def get_agv_camera_config() -> dict[str, Any]:
    global _cached_config
    with _lock:
        if _cached_config is None:
            _cached_config = _read_disk_config()
        return _format_config(_cached_config)


def set_agv_camera_config(raw_url: str | None) -> dict[str, Any]:
    global _cached_config
    normalized = validate_agv_camera_url(raw_url)
    now_iso = datetime.now(timezone.utc).isoformat()
    record = {"base_url": normalized, "updated_at": now_iso}
    with _lock:
        _CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = _CONFIG_PATH.with_suffix(".json.tmp")
        tmp_path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp_path.replace(_CONFIG_PATH)
        _cached_config = record
        return _format_config(record)


def reset_agv_camera_cache_for_tests() -> None:
    global _cached_config
    with _lock:
        _cached_config = None


def fetch_agv_camera_snapshot(timeout_sec: float = 4.0) -> bytes:
    """Fetch a single JPEG frame from the configured Android IP Webcam (/shot.jpg)."""
    cfg = get_agv_camera_config()
    if not cfg["configured"]:
        raise HTTPException(
            status_code=400,
            detail="Chưa cấu hình địa chỉ Android IP Webcam cho LINE-01. Nhập IP điện thoại (ví dụ http://192.168.1.55:8080) rồi lưu.",
        )

    snap_url = cfg["snapshot_url"]
    req = UrlRequest(snap_url, headers={"Accept": "image/jpeg"})
    opener = build_opener(_NoRedirectHandler())
    try:
        with opener.open(req, timeout=timeout_sec) as resp:
            content_type = (resp.headers.get("Content-Type") or "").split(";", 1)[0].strip().lower()
            data = resp.read(MAX_AGV_SNAPSHOT_BYTES + 1)
            is_jpeg = content_type in {"image/jpeg", "image/jpg"} or data[:2] == b"\xff\xd8"
            if not is_jpeg:
                raise HTTPException(
                    status_code=502,
                    detail="Android IP Webcam không trả về ảnh JPEG hợp lệ từ /shot.jpg.",
                )
    except HTTPException:
        raise
    except _NoRedirectError as exc:
        raise HTTPException(
            status_code=502,
            detail="Android IP Webcam trả về chuyển hướng không hợp lệ.",
        ) from exc
    except (HTTPError, URLError, http.client.HTTPException, TimeoutError, OSError) as exc:
        raise HTTPException(
            status_code=503,
            detail=f"Không kết nối được Android IP Webcam tại {cfg['base_url']}. Kiểm tra app IP Webcam đã bấm 'Start server' và cùng Wi-Fi.",
        ) from exc

    if not data:
        raise HTTPException(status_code=503, detail="Android IP Webcam trả về ảnh rỗng.")
    if len(data) > MAX_AGV_SNAPSHOT_BYTES:
        raise HTTPException(status_code=502, detail="Ảnh từ Android IP Webcam vượt quá giới hạn 5 MB.")
    return data
