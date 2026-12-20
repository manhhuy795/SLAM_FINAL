"""Single-process dual HTTP (:8000) + HTTPS (:8443) launcher for WRMS FastAPI backend.

Why single-process?
  Browser UI, Pi 5 ROS bridge, and ESP32-S3 AGV connect over HTTP :8000, while
  the custom Android PhoneCameraAGV APK (cleartextTrafficPermitted=false) requires
  HTTPS with the trusted server.crt / server.key certificate. Running both Uvicorn
  servers inside the SAME Python process guarantees 100% shared in-memory state
  (fleet_coordinator, warehouse_ops, phone_camera_service live frames) with zero
  extra brokers or IPC.
"""
from __future__ import annotations

import asyncio
import os
import sys
from pathlib import Path

import uvicorn

BACKEND_DIR = Path(__file__).resolve().parent
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

from app.main import app  # noqa: E402
from app.services.phone_camera_agv import resolve_tls_cert_paths  # noqa: E402


async def _serve_dual() -> None:
    host = os.getenv("WRMS_HOST", "0.0.0.0")
    http_port = int(os.getenv("WRMS_PORT", "8000") or 8000)
    https_port = int(os.getenv("WRMS_HTTPS_PORT", "8443") or 8443)
    disable_https = os.getenv("WRMS_DISABLE_HTTPS", "0").strip().lower() in ("1", "true", "yes")
    if host not in ("127.0.0.1", "localhost", "::1") and not os.getenv("WRMS_FLEET_API_TOKEN", "").strip():
        print(
            f"[WRMS] SECURITY WARNING: Binding {host}:{http_port} with WRMS_FLEET_API_TOKEN unset "
            "(write endpoints open on LAN). Set WRMS_FLEET_API_TOKEN for token-enforced operation.",
            flush=True,
        )

    http_config = uvicorn.Config(
        app,
        host=host,
        port=http_port,
        log_level=os.getenv("WRMS_LOG_LEVEL", "info"),
    )
    http_server = uvicorn.Server(http_config)
    servers = [http_server]

    if not disable_https:
        cert_path, key_path = resolve_tls_cert_paths()
        if cert_path and key_path:
            https_config = uvicorn.Config(
                app,
                host=host,
                port=https_port,
                ssl_certfile=str(cert_path),
                ssl_keyfile=str(key_path),
                log_level=os.getenv("WRMS_LOG_LEVEL", "info"),
            )
            https_server = uvicorn.Server(https_config)
            # Disable duplicate lifespan execution on the second server instance
            https_config.lifespan = "off"
            servers.append(https_server)
            print(
                f"[WRMS] Dual listener active: HTTP :{http_port} + HTTPS :{https_port} (PhoneCameraAGV TLS)",
                flush=True,
            )
        else:
            print(
                f"[WRMS] HTTP-only listener :{http_port} (no TLS cert found for PhoneCameraAGV HTTPS :{https_port})",
                flush=True,
            )

    await asyncio.gather(*(srv.serve() for srv in servers))


if __name__ == "__main__":
    try:
        asyncio.run(_serve_dual())
    except KeyboardInterrupt:
        pass
