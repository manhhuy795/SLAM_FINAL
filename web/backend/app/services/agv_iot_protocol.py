"""Protocol adapter for F:/AGV_IoT ESP32-S3 firmware (WS /ws/agv + HTTP /api/telemetry).

Matches the exact framing, HMAC-SHA256-HEX32 signing, anti-replay (boot_id + seq),
and 4S LiPo telemetry semantics implemented in F:/AGV_IoT/src/net_telemetry.cpp.
"""

from __future__ import annotations

import hashlib
import hmac
import math
import os
import re
import threading
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


ACTIVE_MAP_ID = "WAREHOUSE_ROUNDED_1455_1625"
ACTIVE_MAP_HASH = "4152d79d"
ACTIVE_MAP_WIDTH_M = 1.455
ACTIVE_MAP_HEIGHT_M = 1.625

BATTERY_CELL_RANGES: Dict[int, Tuple[float, float]] = {
    2: (6.4, 8.4),
    3: (9.6, 12.6),
    4: (13.2, 16.8),
}


def get_agv_device_token() -> str:
    return (os.getenv("AGV_DEVICE_TOKEN") or os.getenv("WRMS_AGV_TOKEN") or "").strip()


def get_agv_hmac_secret() -> str:
    return (os.getenv("AGV_HMAC_SECRET") or "").strip()


def is_agv_auth_required() -> bool:
    return os.getenv("AGV_IOT_REQUIRE_AUTH", "1").strip().lower() not in ("0", "false", "no")


def get_agv_robot_code() -> str:
    return (os.getenv("AGV_IOT_ROBOT_CODE") or "LINE-01").strip() or "LINE-01"


def load_agv_env_defaults_at_startup(
    dotenv_path: Optional[Path] = None,
    secrets_header_path: Optional[Path] = None,
) -> Dict[str, bool]:
    """Populate AGV auth/command env vars at server startup (read-only; never overrides explicit env).

    Search order for AGV_DEVICE_TOKEN and AGV_HMAC_SECRET:
      1. Already-set process environment variables.
      2. Local SLAM_KLTN_FINAL web/backend/.env (if present).
      3. Read-only fallback to F:/AGV_IoT/include/secrets.h (if present; never modified).
    """
    backend_root = Path(__file__).resolve().parents[2]
    env_file = dotenv_path or (backend_root / ".env")
    if env_file.is_file():
        try:
            for raw_line in env_file.read_text(encoding="utf-8", errors="ignore").splitlines():
                line = raw_line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                key, val = line.split("=", 1)
                key = key.strip()
                val = val.strip().strip('"').strip("'")
                if key in {
                    "AGV_DEVICE_TOKEN",
                    "WRMS_AGV_TOKEN",
                    "AGV_HMAC_SECRET",
                    "AGV_IOT_REQUIRE_AUTH",
                    "WRMS_AGV_ENABLE_COMMANDS",
                } and not os.getenv(key):
                    os.environ[key] = val
        except OSError:
            pass

    if not get_agv_device_token() or not get_agv_hmac_secret():
        hdr_path = secrets_header_path or Path(
            os.getenv("AGV_SECRETS_FILE", r"F:\AGV_IoT\include\secrets.h")
        )
        if hdr_path.is_file():
            try:
                content = hdr_path.read_text(encoding="utf-8", errors="ignore")
                if not get_agv_device_token():
                    m_tok = re.search(r'#define\s+AGV_DEVICE_TOKEN_CFG\s+"([^"]+)"', content)
                    if m_tok:
                        os.environ["AGV_DEVICE_TOKEN"] = m_tok.group(1)
                if not get_agv_hmac_secret():
                    m_sec = re.search(r'#define\s+AGV_HMAC_SECRET_CFG\s+"([^"]+)"', content)
                    if m_sec:
                        os.environ["AGV_HMAC_SECRET"] = m_sec.group(1)
            except OSError:
                pass

    if not os.getenv("WRMS_AGV_ENABLE_COMMANDS"):
        os.environ["WRMS_AGV_ENABLE_COMMANDS"] = "1"

    return {
        "device_token_configured": bool(get_agv_device_token()),
        "hmac_secret_configured": bool(get_agv_hmac_secret()),
        "commands_enabled": os.getenv("WRMS_AGV_ENABLE_COMMANDS") == "1",
    }


def compute_hmac_hex32(raw_bytes: bytes, secret: str) -> str:
    if not secret:
        return ""
    return hmac.new(secret.encode("utf-8"), raw_bytes, hashlib.sha256).hexdigest()[:32]


def sign_command(cmd_id: int, cmd: Optional[str], route: str = "", secret: Optional[str] = None) -> str:
    """Compute ESP32-verified HMAC-SHA256-HEX32 for '<cmd_id>:<cmd>:<route>'."""
    sec = get_agv_hmac_secret() if secret is None else secret
    if not sec or not cmd or int(cmd_id or 0) <= 0:
        return ""
    canonical = f"{int(cmd_id)}:{str(cmd).strip()}:{str(route or '').strip()}"
    return compute_hmac_hex32(canonical.encode("utf-8"), sec)


def verify_device_token(token: Optional[str]) -> Tuple[bool, int, str]:
    if not is_agv_auth_required():
        return True, 200, ""
    expected = get_agv_device_token()
    if not expected:
        return False, 503, "Set AGV_DEVICE_TOKEN (or WRMS_AGV_TOKEN) on the backend first"
    candidate = (token or "").strip()
    if not candidate or not hmac.compare_digest(expected.encode("utf-8"), candidate.encode("utf-8")):
        return False, 401, "Invalid X-Device-Token"
    return True, 200, ""


def verify_payload_hmac(raw_bytes: bytes, signature: Optional[str]) -> Tuple[bool, int, str]:
    if not is_agv_auth_required():
        return True, 200, ""
    secret = get_agv_hmac_secret()
    if not secret:
        return False, 503, "Set AGV_HMAC_SECRET on the backend first"
    sig = (signature or "").strip().lower()
    if len(sig) != 32:
        return False, 401, "Missing or malformed HMAC-SHA256 payload signature"
    expected = compute_hmac_hex32(raw_bytes, secret)
    if not hmac.compare_digest(expected.encode("ascii"), sig.encode("ascii")):
        return False, 401, "Invalid HMAC-SHA256 payload signature"
    return True, 200, ""


def parse_ws_telemetry_frame(text: str) -> Tuple[str, str]:
    """Split '<hmac32>|<raw_json>' frame from ESP32 /ws/agv (or plain JSON if unsigned)."""
    if not isinstance(text, str):
        return "", ""
    stripped = text.strip()
    if not stripped:
        return "", ""
    if stripped.startswith("{"):
        return "", stripped
    sep_idx = text.find("|")
    if sep_idx > 0:
        sig = text[:sep_idx].strip()
        raw_json = text[sep_idx + 1 :]
        if raw_json.lstrip().startswith("{"):
            return sig, raw_json
    return "", text


class ReplayGuard:
    """Thread-safe anti-replay tracker keyed by device_id -> (boot_id, last_seq)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state: Dict[str, Tuple[str, int]] = {}

    def reset(self) -> None:
        with self._lock:
            self._state.clear()

    def verify(self, device_id: str, boot_id: Any, seq: Any) -> Tuple[bool, str]:
        if boot_id is None or seq is None:
            return True, ""
        bid = str(boot_id).strip()
        if not bid:
            return True, ""
        try:
            seq_num = int(seq)
        except (TypeError, ValueError):
            return False, "Invalid telemetry sequence number"
        if seq_num <= 0:
            return False, "Telemetry sequence must be positive"

        with self._lock:
            prev = self._state.get(device_id)
            if prev is not None and prev[0] == bid and seq_num <= prev[1]:
                return False, f"Replay detected (seq={seq_num} <= last_seq={prev[1]})"
            self._state[device_id] = (bid, seq_num)
        return True, ""


replay_guard = ReplayGuard()


def _finite_float(value: Any, default: float = 0.0) -> float:
    try:
        num = float(value)
        return num if math.isfinite(num) else default
    except (TypeError, ValueError):
        return default


def _safe_int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def evaluate_battery_pct(
    voltage: Any,
    bat_cells: Any = None,
    explicit_pct: Any = None,
) -> float:
    if explicit_pct is not None:
        try:
            pct = float(explicit_pct)
            if math.isfinite(pct):
                return round(max(0.0, min(100.0, pct)), 1)
        except (TypeError, ValueError):
            pass

    v = _finite_float(voltage, 0.0)
    if v <= 0.0:
        return 0.0

    cells = _safe_int(bat_cells, 0)
    if cells not in BATTERY_CELL_RANGES:
        if v >= 12.8:
            cells = 4
        elif v >= 9.0:
            cells = 3
        else:
            cells = 2

    v_min, v_max = BATTERY_CELL_RANGES[cells]
    pct = ((v - v_min) / (v_max - v_min)) * 100.0
    return round(max(0.0, min(100.0, pct)), 1)


def normalize_esp32_telemetry(raw: Dict[str, Any]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """Normalize raw ESP32-S3 telemetry into (fleet_payload, agv_runtime_payload)."""
    voltage = round(_finite_float(raw.get("voltage"), 0.0), 3)
    bat_cells = _safe_int(raw.get("bat_cells"), 0) or None
    battery_pct = evaluate_battery_pct(voltage, bat_cells=bat_cells, explicit_pct=raw.get("battery_pct"))

    ack_id = max(0, _safe_int(raw.get("ack_id", raw.get("ack_cmd_id", 0)), 0))
    x = _finite_float(raw.get("x"), 0.0)
    y = _finite_float(raw.get("y"), 0.0)
    yaw = _finite_float(raw.get("yaw"), 0.0)
    dist = max(0.0, _finite_float(raw.get("dist"), 0.0))
    speed = _finite_float(raw.get("speed"), 0.0)
    line_mask = max(0, min(31, _safe_int(raw.get("line_mask"), 0)))
    line_err = _finite_float(raw.get("line_err"), 0.0)
    ticks_l = _safe_int(raw.get("ticks_l"), 0)
    ticks_r = _safe_int(raw.get("ticks_r"), 0)
    pwm_l = max(-255, min(255, _safe_int(raw.get("pwm_l"), 0)))
    pwm_r = max(-255, min(255, _safe_int(raw.get("pwm_r"), 0)))
    auto_loop = bool(raw.get("auto_loop", False))
    state = str(raw.get("state") or "IDLE").strip() or "IDLE"
    station = str(raw.get("station") or "").strip().upper()
    target_station = str(raw.get("target_station") or "").strip().upper()
    leg = str(raw.get("leg") or "").strip()
    robot_id = str(raw.get("robot_id") or "AGV_Ver2").strip() or "AGV_Ver2"
    current = round(_finite_float(raw.get("current"), 0.0), 3)
    power = round(_finite_float(raw.get("power"), 0.0), 3)
    energy_mah = round(_finite_float(raw.get("energy_mah"), 0.0), 1)
    ina_ok = bool(raw.get("ina_ok", False))
    map_id = str(raw.get("map_id") or ACTIVE_MAP_ID).strip() or ACTIVE_MAP_ID
    map_hash = str(raw.get("map_hash") or ACTIVE_MAP_HASH).strip() or ACTIVE_MAP_HASH
    fw_ver = str(raw.get("fw_ver") or "").strip()

    fleet_payload: Dict[str, Any] = {
        "robot_id": robot_id,
        "state": state,
        "station": station,
        "target_station": target_station,
        "leg": leg,
        "x": x,
        "y": y,
        "yaw": yaw,
        "speed": speed,
        "line_mask": line_mask,
        "line_err": line_err,
        "voltage": voltage,
        "current": current,
        "power": power,
        "energy_mah": energy_mah,
        "ina_ok": ina_ok,
        "bat_cells": bat_cells or 4,
        "battery_pct": battery_pct,
        "ack_cmd_id": ack_id,
        "ack_id": ack_id,
        "map_id": map_id,
        "map_hash": map_hash,
        "fw_ver": fw_ver,
    }

    runtime_payload: Dict[str, Any] = {
        "x": x,
        "y": y,
        "yaw": yaw,
        "dist": dist,
        "speed": speed,
        "line_mask": line_mask,
        "line_err": line_err,
        "ticks_l": ticks_l,
        "ticks_r": ticks_r,
        "pwm_l": pwm_l,
        "pwm_r": pwm_r,
        "ack_id": ack_id,
        "auto_loop": auto_loop,
        "state": state,
        "station": station,
        "leg": leg,
        "voltage": voltage,
        "current": current,
        "power": power,
        "energy_mah": energy_mah,
        "ina_ok": ina_ok,
        "bat_cells": bat_cells or 4,
        "battery_pct": battery_pct,
        "map_id": map_id,
        "map_hash": map_hash,
        "fw_ver": fw_ver,
        "robot_id": robot_id,
    }

    return fleet_payload, runtime_payload


def build_esp32_command_packet(
    cmd_id: int,
    cmd: Optional[str],
    *,
    route: str = "",
    route_legs: Optional[List[Dict[str, Any]]] = None,
    packet_type: str = "command",
    secret: Optional[str] = None,
) -> Dict[str, Any]:
    """Build a JSON command/ack payload consumable by F:/AGV_IoT/src/net_telemetry.cpp."""
    cid = max(0, _safe_int(cmd_id, 0))
    cmd_str = str(cmd).strip() if cmd else None
    route_str = str(route or "").strip()
    sig = sign_command(cid, cmd_str, route_str, secret=secret) if (cid > 0 and cmd_str) else ""
    return {
        "type": packet_type,
        "status": "ok",
        "map_id": ACTIVE_MAP_ID,
        "map_hash": ACTIVE_MAP_HASH,
        "map_w": ACTIVE_MAP_WIDTH_M,
        "map_h": ACTIVE_MAP_HEIGHT_M,
        "cmd": cmd_str,
        "cmd_id": cid,
        "route": route_str,
        "route_legs": route_legs or [],
        "cmd_sig": sig,
    }
