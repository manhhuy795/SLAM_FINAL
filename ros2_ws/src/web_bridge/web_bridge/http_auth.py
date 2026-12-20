"""Pure-Python authentication header helpers for ROS 2 web_bridge -> WRMS Backend HTTP calls."""
from __future__ import annotations

import os
from typing import Dict, Mapping, Optional


def resolve_bridge_token(explicit_token: str = "", env: Optional[Mapping[str, str]] = None) -> str:
    """Resolve optional ROS bridge token (explicit param > WRMS_ROS_BRIDGE_TOKEN > WRMS_FLEET_API_TOKEN)."""
    tok = (explicit_token or "").strip()
    if tok:
        return tok
    source = os.environ if env is None else env
    return (
        (source.get("WRMS_ROS_BRIDGE_TOKEN") or "").strip()
        or (source.get("WRMS_FLEET_API_TOKEN") or "").strip()
    )


def build_bridge_headers(
    token: str = "",
    extra: Optional[Mapping[str, str]] = None,
) -> Dict[str, str]:
    """Return HTTP request headers including ``X-Ros-Token`` whenever a bridge token is configured."""
    headers: Dict[str, str] = {}
    tok = (token or "").strip()
    if tok:
        headers["X-Ros-Token"] = tok
    if extra:
        headers.update(extra)
    return headers
