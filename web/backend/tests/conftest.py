"""Pytest bootstrap: isolate all backend tests from production ``data/wrms.db``."""
from __future__ import annotations

import atexit
import os
import shutil
import sys
import tempfile
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

if "WRMS_DATABASE_URL" not in os.environ:
    _TEST_DB_DIR = tempfile.mkdtemp(prefix="wrms_pytest_db_")
    _TEST_DB_PATH = Path(_TEST_DB_DIR) / "test_wrms.db"
    os.environ["WRMS_DATABASE_URL"] = f"sqlite:///{_TEST_DB_PATH.as_posix()}"

    def _cleanup_test_db() -> None:
        try:
            from app.db.database import engine
            engine.dispose()
        except Exception:
            pass
        shutil.rmtree(_TEST_DB_DIR, ignore_errors=True)

    atexit.register(_cleanup_test_db)

    # Seed schema + canonical warehouse_arena entities into the isolated temp DB
    from seed_arena import seed_arena_database

    seed_arena_database()
