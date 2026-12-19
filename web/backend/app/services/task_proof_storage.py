from __future__ import annotations

import time
import uuid
from datetime import datetime
from pathlib import Path

from sqlalchemy.orm import Session

from app.models.event_log import EventLog
from app.models.task_proof import TaskProof
from app.services.event_logger import add_event

TASK_PROOFS_DIR = Path(__file__).resolve().parents[2] / "data" / "task_proofs"


def resolve_proof_image_file(image_path: str | None) -> Path | None:
    """Resolve a stored proof basename strictly inside TASK_PROOFS_DIR (no path traversal)."""
    raw = (image_path or "").strip()
    if not raw or "/" in raw or "\\" in raw or raw in {".", ".."}:
        return None
    if Path(raw).name != raw:
        return None
    base_dir = TASK_PROOFS_DIR.resolve()
    candidate = (base_dir / raw).resolve()
    if candidate.parent != base_dir or not candidate.is_file():
        return None
    return candidate


def save_task_proof_image(
    db: Session,
    task_id: int,
    proof_type: str,
    image_bytes: bytes,
    *,
    verification_status: str = "AUTO_VERIFIED",
    source: str = "CV_PROOF",
    message: str | None = None,
    robot_id: int | None = None,
) -> tuple[TaskProof | None, EventLog | None]:
    """Persist JPEG proof bytes on disk and create a matching TaskProof DB record."""
    ptype = (proof_type or "").strip().upper()
    if ptype not in {"PICKUP", "DELIVERY"} or not image_bytes:
        return None, None

    try:
        TASK_PROOFS_DIR.mkdir(parents=True, exist_ok=True)
        filename = f"task_{int(task_id)}_{ptype.lower()}_{int(time.time() * 1000)}_{uuid.uuid4().hex[:6]}.jpg"
        target = TASK_PROOFS_DIR / filename
        tmp = TASK_PROOFS_DIR / f".{filename}.tmp"
        tmp.write_bytes(image_bytes)
        tmp.replace(target)
    except OSError:
        return None, None

    verified_now = (
        datetime.utcnow()
        if verification_status in {"AUTO_VERIFIED", "MANUAL_CONFIRMED"}
        else None
    )
    proof = TaskProof(
        task_id=task_id,
        proof_type=ptype,
        image_path=filename,
        verification_status=verification_status,
        confirmed_by=None,
        verified_at=verified_now,
    )
    db.add(proof)
    db.flush()

    ev = add_event(
        db=db,
        event_type="TASK_PROOF_CREATED",
        source=source,
        message=message or f"Đã lưu ảnh bằng chứng {ptype} cho nhiệm vụ #{task_id}.",
        robot_id=robot_id,
        task_id=task_id,
        metadata={
            "proof_id": proof.id,
            "proof_type": ptype,
            "verification_status": verification_status,
            "image_path": filename,
        },
    )
    db.commit()
    db.refresh(proof)
    db.refresh(ev)
    return proof, ev
