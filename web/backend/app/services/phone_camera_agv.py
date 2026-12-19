"""Standalone service for the custom Android PhoneCameraAGV app (app-debug.apk).

Handles:
- One-time pairing codes (AGV-XXXX-XXXX) and persisted per-device SHA-256 token hashes.
- Live JPEG frame buffer pushed by PhoneCameraAGV via WS /ws/camera or POST /api/camera/upload.
- Connection liveness tracking and remote CAPTURE_NOW command queue with HMAC-SHA256 signing.

100% self-contained inside SLAM_KLTN_FINAL; never modifies F:/AGV_IoT.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import socket
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional

from app.services.agv_iot_protocol import (
    get_agv_device_token,
    get_agv_hmac_secret,
    sign_command,
)

MAX_PHONE_FRAME_BYTES = 5 * 1024 * 1024  # 5 MB hard cap
PHONE_ONLINE_TIMEOUT_SEC = 10.0
FRESH_FRAME_MAX_AGE_SEC = 6.0
PAIRING_ALPHABET = "23456789ABCDEFGHJKLMNPQRSTUVWXYZ"
DEVICES_STORE_PATH = Path(__file__).resolve().parents[2] / "data" / "phone_camera_devices.json"


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _hash_token(token: str) -> str:
    return hashlib.sha256(token.encode("utf-8")).hexdigest()


def _detect_lan_ipv4() -> str:
    env_ip = (os.getenv("WRMS_PUBLIC_HOST") or os.getenv("SERVER_STATIC_IP") or "").strip()
    if env_ip:
        return env_ip
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.168.1.1", 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith("127."):
                return ip
    except OSError:
        pass
    return "127.0.0.1"


def get_phone_https_info() -> dict[str, Any]:
    """Return HTTPS listener URL info for PhoneCameraAGV (which enforces cleartextTrafficPermitted=false)."""
    https_port = int(os.getenv("WRMS_HTTPS_PORT", "8443") or 8443)
    cert_path, key_path = resolve_tls_cert_paths()
    enabled = bool(cert_path and key_path)
    lan_ip = _detect_lan_ipv4()
    return {
        "https_enabled": enabled,
        "https_port": https_port,
        "lan_ip": lan_ip,
        "server_https_url": f"https://{lan_ip}:{https_port}" if enabled else "",
    }


def resolve_tls_cert_paths() -> tuple[Optional[Path], Optional[Path]]:
    """Locate server.crt / server.key read-only.

    Search order:
      1. Explicit WRMS_SSL_CERTFILE & WRMS_SSL_KEYFILE env vars.
      2. Local SLAM_KLTN_FINAL web/backend/certs/server.{crt,key}.
      3. Read-only fallback to F:/AGV_IoT/deploy/certs/server.{crt,key} (matches APK agv_root_ca).
    """
    env_cert = (os.getenv("WRMS_SSL_CERTFILE") or "").strip()
    env_key = (os.getenv("WRMS_SSL_KEYFILE") or "").strip()
    if env_cert and env_key:
        cp, kp = Path(env_cert), Path(env_key)
        if cp.is_file() and kp.is_file():
            return cp, kp

    backend_root = Path(__file__).resolve().parents[2]
    local_cert = backend_root / "certs" / "server.crt"
    local_key = backend_root / "certs" / "server.key"
    if local_cert.is_file() and local_key.is_file():
        return local_cert, local_key

    fallback_cert = Path(os.getenv("AGV_SSL_CERTFILE", r"F:\AGV_IoT\deploy\certs\server.crt"))
    fallback_key = Path(os.getenv("AGV_SSL_KEYFILE", r"F:\AGV_IoT\deploy\certs\server.key"))
    if fallback_cert.is_file() and fallback_key.is_file():
        return fallback_cert, fallback_key

    return None, None


class PhoneCameraAgvService:
    """Thread-safe state manager for PhoneCameraAGV (Android push camera)."""

    def __init__(self, store_path: Optional[Path] = None):
        self._lock = threading.RLock()
        self._frame_event = threading.Event()
        self._store_path = store_path or DEVICES_STORE_PATH
        self._devices: dict[str, dict[str, Any]] = {}
        self._pairing_codes: dict[str, dict[str, Any]] = {}

        self._latest_frame: Optional[bytes] = None
        self._latest_frame_ts: float = 0.0
        self._frame_count: int = 0
        self._last_seen_ts: float = 0.0
        self._active_device_id: str = ""
        self._active_device_name: str = ""
        self._ws_client_count: int = 0

        self._cam_cmd_id: int = 0
        self._pending_cmd: Optional[dict[str, Any]] = None
        self._load_devices_from_disk()

    def reset_for_tests(self, store_path: Optional[Path] = None) -> None:
        with self._lock:
            if store_path is not None:
                self._store_path = store_path
            self._devices.clear()
            self._pairing_codes.clear()
            self._latest_frame = None
            self._latest_frame_ts = 0.0
            self._frame_count = 0
            self._last_seen_ts = 0.0
            self._active_device_id = ""
            self._active_device_name = ""
            self._ws_client_count = 0
            self._cam_cmd_id = 0
            self._pending_cmd = None
            self._frame_event.clear()

    def _load_devices_from_disk(self) -> None:
        if not self._store_path.is_file():
            return
        try:
            raw = json.loads(self._store_path.read_text(encoding="utf-8"))
            if isinstance(raw, dict):
                self._devices = {
                    str(k): dict(v)
                    for k, v in raw.items()
                    if isinstance(v, dict) and v.get("token_hash")
                }
        except Exception:
            self._devices = {}

    def _save_devices_to_disk(self) -> None:
        try:
            self._store_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self._store_path.with_suffix(".json.tmp")
            tmp.write_text(json.dumps(self._devices, ensure_ascii=False, indent=2), encoding="utf-8")
            tmp.replace(self._store_path)
        except OSError:
            pass

    # ------------------------------------------------------------------
    # Pairing & token auth
    # ------------------------------------------------------------------
    def create_pairing_code(self, ttl_sec: int = 300) -> dict[str, Any]:
        ttl = max(60, min(900, int(ttl_sec or 300)))
        part1 = "".join(secrets.choice(PAIRING_ALPHABET) for _ in range(4))
        part2 = "".join(secrets.choice(PAIRING_ALPHABET) for _ in range(4))
        code = f"AGV-{part1}-{part2}"
        now = time.time()
        with self._lock:
            # Prune expired codes
            expired = [k for k, v in self._pairing_codes.items() if v["expires_at"] <= now]
            for k in expired:
                self._pairing_codes.pop(k, None)
            self._pairing_codes[code] = {"role": "CAMERA", "expires_at": now + ttl}
        info = get_phone_https_info()
        return {
            "pairing_code": code,
            "role": "CAMERA",
            "expires_in": ttl,
            "server_url": info["server_https_url"],
            "https_enabled": info["https_enabled"],
        }

    def pair_device(
        self,
        pairing_code: str,
        device_id: str,
        device_name: str = "PhoneCameraAGV",
        client_ip: str = "",
    ) -> Optional[dict[str, Any]]:
        norm_code = (pairing_code or "").strip().upper()
        dev_id = (device_id or "").strip()[:64]
        dev_name = (device_name or "PhoneCameraAGV").strip()[:80]
        if not norm_code or not dev_id:
            return None

        now = time.time()
        with self._lock:
            entry = self._pairing_codes.get(norm_code)
            if not entry or entry["expires_at"] <= now:
                self._pairing_codes.pop(norm_code, None)
                return None
            # Single-use code consumed
            self._pairing_codes.pop(norm_code, None)

            per_device_token = f"cam_dev_{secrets.token_hex(16)}"
            self._devices[dev_id] = {
                "device_id": dev_id,
                "device_name": dev_name,
                "role": "CAMERA",
                "status": "APPROVED",
                "token_hash": _hash_token(per_device_token),
                "paired_at": _now_iso(),
                "last_ip": client_ip,
            }
            self._save_devices_to_disk()
            self._last_seen_ts = now
            self._active_device_id = dev_id
            self._active_device_name = dev_name

        return {
            "status": "success",
            "device_id": dev_id,
            "device_name": dev_name,
            "role": "CAMERA",
            "device_token": per_device_token,
            "hmac_secret": get_agv_hmac_secret(),
            "server_sig": sign_command(1, "AGV_SERVER", "Ver2_WMS"),
            "message": "Ghép nối PhoneCameraAGV thành công!",
        }

    def revoke_device(self, device_id: str) -> bool:
        with self._lock:
            removed = self._devices.pop(device_id, None) is not None
            if removed:
                self._save_devices_to_disk()
                if self._active_device_id == device_id:
                    self._active_device_id = ""
                    self._active_device_name = ""
            return removed

    def verify_camera_token(self, token: Optional[str], device_id_hint: str = "") -> tuple[bool, str, str]:
        """Verify X-Device-Token against paired PhoneCameraAGV devices or static env tokens.

        Returns (ok, resolved_device_id, resolved_device_name).
        """
        cand = (token or "").strip()
        if not cand:
            return False, "", ""

        # 1. Check paired per-device tokens
        cand_hash = _hash_token(cand)
        with self._lock:
            for dev_id, rec in self._devices.items():
                if rec.get("status") == "APPROVED" and hmac.compare_digest(
                    str(rec.get("token_hash", "")), cand_hash
                ):
                    return True, dev_id, str(rec.get("device_name") or dev_id)

        # 2. Check optional static env tokens (CAMERA_DEVICE_TOKEN or AGV_DEVICE_TOKEN)
        static_candidates = [
            (os.getenv("CAMERA_DEVICE_TOKEN") or "").strip(),
            get_agv_device_token(),
        ]
        for expected in static_candidates:
            if expected and hmac.compare_digest(expected.encode("utf-8"), cand.encode("utf-8")):
                dev_id = (device_id_hint or "PhoneCameraAGV").strip() or "PhoneCameraAGV"
                return True, dev_id, dev_id

        return False, "", ""

    # ------------------------------------------------------------------
    # Liveness, live frame buffer & remote commands
    # ------------------------------------------------------------------
    def record_poll(self, device_id: str = "", device_name: str = "") -> None:
        with self._lock:
            self._last_seen_ts = time.time()
            if device_id:
                self._active_device_id = device_id
            if device_name:
                self._active_device_name = device_name

    def set_ws_client_count(self, count: int) -> None:
        with self._lock:
            self._ws_client_count = max(0, int(count))
            if self._ws_client_count > 0:
                self._last_seen_ts = time.time()

    def record_live_frame(
        self,
        jpeg_bytes: bytes,
        device_id: str = "",
        device_name: str = "",
    ) -> bool:
        if not jpeg_bytes or len(jpeg_bytes) > MAX_PHONE_FRAME_BYTES:
            return False
        # Must start with JPEG SOI marker (0xFF 0xD8)
        if jpeg_bytes[:2] != b"\xff\xd8":
            return False
        now = time.time()
        with self._lock:
            self._latest_frame = bytes(jpeg_bytes)
            self._latest_frame_ts = now
            self._last_seen_ts = now
            self._frame_count += 1
            if device_id:
                self._active_device_id = device_id
            if device_name:
                self._active_device_name = device_name
            self._pending_cmd = None
        self._frame_event.set()
        return True

    def get_live_frame(self) -> Optional[bytes]:
        with self._lock:
            return self._latest_frame

    def has_fresh_frame(self, max_age_sec: float = FRESH_FRAME_MAX_AGE_SEC) -> bool:
        with self._lock:
            if self._latest_frame is None or self._latest_frame_ts <= 0:
                return False
            return (time.time() - self._latest_frame_ts) <= max_age_sec

    def is_online(self) -> bool:
        with self._lock:
            if self._ws_client_count > 0:
                return True
            if self._last_seen_ts <= 0:
                return False
            return (time.time() - self._last_seen_ts) <= PHONE_ONLINE_TIMEOUT_SEC

    def queue_capture_command(self, station: str = "HOME", mode: str = "CAPTURE") -> dict[str, Any]:
        with self._lock:
            self._cam_cmd_id += 1
            cmd_id = self._cam_cmd_id
            cmd = "CAPTURE_NOW"
            sig = sign_command(cmd_id, cmd, station)
            payload = {
                "type": "camera_command",
                "cmd_id": cmd_id,
                "cmd": cmd,
                "cmd_sig": sig,
                "station": station,
                "mode": mode,
            }
            self._pending_cmd = payload
            self._frame_event.clear()
            return payload

    def ack_command(self, cmd_id: int) -> None:
        with self._lock:
            if self._pending_cmd and int(self._pending_cmd.get("cmd_id", 0)) <= int(cmd_id or 0):
                self._pending_cmd = None

    def get_pending_command(self) -> Optional[dict[str, Any]]:
        with self._lock:
            return dict(self._pending_cmd) if self._pending_cmd else None

    def wait_for_new_frame(self, timeout_sec: float = 2.5) -> Optional[bytes]:
        if self._frame_event.wait(timeout=timeout_sec):
            return self.get_live_frame()
        return self.get_live_frame() if self.has_fresh_frame(max_age_sec=10.0) else None

    def get_status(self) -> dict[str, Any]:
        now = time.time()
        info = get_phone_https_info()
        with self._lock:
            has_frame = self._latest_frame is not None
            frame_age = round(now - self._latest_frame_ts, 1) if (has_frame and self._latest_frame_ts > 0) else None
            paired = [
                {
                    "device_id": rec["device_id"],
                    "device_name": rec.get("device_name") or rec["device_id"],
                    "paired_at": rec.get("paired_at"),
                    "last_ip": rec.get("last_ip", ""),
                }
                for rec in self._devices.values()
                if rec.get("status") == "APPROVED"
            ]
            return {
                "online": self.is_online(),
                "ws_connected": self._ws_client_count > 0,
                "ws_clients": self._ws_client_count,
                "device_id": self._active_device_id,
                "device_name": self._active_device_name,
                "has_frame": has_frame,
                "frame_age_sec": frame_age,
                "frame_count": self._frame_count,
                "paired_devices": paired,
                **info,
            }


phone_camera_service = PhoneCameraAgvService()
