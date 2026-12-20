"""Repository secret & hygiene verification script (safe for CI and pre-commit).

Checks `git ls-files` against forbidden sensitive/runtime filenames and scans tracked text
files for embedded private-key headers. Never prints secret material.
"""
from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

FORBIDDEN_NAME_PATTERNS = [
    re.compile(r"(^|/)server\.key$", re.I),
    re.compile(r"(^|/)server\.crt$", re.I),
    re.compile(r"\.(key|pem|p12|pfx)$", re.I),
    re.compile(r"(^|/)\.env(\.[^/]+)?$", re.I),
    re.compile(r"(^|/)backend\.env$", re.I),
    re.compile(r"(^|/)wifi_secrets\.h$", re.I),
    re.compile(r"(^|/)secrets\.h$", re.I),
    re.compile(r"(^|/)phone_camera_devices\.json$", re.I),
    re.compile(r"(^|/)agv_camera\.json$", re.I),
    re.compile(r"(^|/)wrms\.backup\.db$", re.I),
    re.compile(r"(^|/)wrms\.db\.backup-", re.I),
    re.compile(r"\.db-(wal|shm|journal)$", re.I),
    re.compile(r"(^|/)web/test-results/\.last-run\.json$", re.I),
]
ALLOWED_EXCEPTIONS = {
    ".env.example",
    "firmware/include/wifi_secrets.example.h",
}
PRIVATE_KEY_RE = re.compile(rb"-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----")
HARDCODED_SECRET_PATTERNS = (
    ("AGV_HARDCODED_TOKEN", re.compile(rb"agv_sec_robot_v\d+_[0-9a-f]{6,}", re.I)),
    ("AGV_HARDCODED_HMAC", re.compile(rb"agv_hmac_shared_key_v\d+_[0-9a-f]{6,}", re.I)),
)
BINARY_EXTS = {
    ".png", ".jpg", ".jpeg", ".gif", ".pdf", ".pth", ".pt", ".onnx", ".npz",
    ".db", ".pgm", ".posegraph", ".data", ".zip", ".mp4", ".pyc", ".ico",
}


def main() -> int:
    tracked = subprocess.check_output(
        ["git", "ls-files"],
        cwd=str(REPO_ROOT),
        text=True,
    ).splitlines()

    bad_files: list[str] = []
    key_hits: list[str] = []

    for rel in tracked:
        norm = rel.replace("\\", "/")
        if norm in ALLOWED_EXCEPTIONS:
            continue
        if any(pat.search(norm) for pat in FORBIDDEN_NAME_PATTERNS):
            bad_files.append(norm)
            continue
        full = REPO_ROOT / norm
        if not full.is_file() or full.suffix.lower() in BINARY_EXTS:
            continue
        if norm == "scripts/check_repo_hygiene.py":
            continue
        try:
            raw = full.read_bytes()
        except OSError:
            continue
        if PRIVATE_KEY_RE.search(raw):
            key_hits.append(f"{norm} (PRIVATE KEY HEADER)")
        for label, pat in HARDCODED_SECRET_PATTERNS:
            if pat.search(raw):
                key_hits.append(f"{norm} ({label})")

    if bad_files or key_hits:
        print("REPO HYGIENE CHECK FAILED:")
        for f in bad_files:
            print(f"  [FORBIDDEN TRACKED FILE] {f}")
        for f in key_hits:
            print(f"  [EMBEDDED SECRET]        {f}")
        return 1

    print(f"REPO HYGIENE CHECK PASSED ({len(tracked)} tracked files verified, 0 sensitive files, 0 embedded secrets).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
