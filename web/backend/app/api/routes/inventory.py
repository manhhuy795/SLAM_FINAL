from fastapi import APIRouter, BackgroundTasks, Depends, HTTPException
from pydantic import BaseModel, Field
from sqlalchemy.orm import Session

from app.db.deps import get_db
from app.models.location import Location
from app.services.event_logger import add_event
from app.services.inventory import (
    build_inventory_snapshot,
    serialize_rack_inventory,
    sync_arena_stations_and_products,
)
from app.services.realtime import queue_broadcast, queue_event


router = APIRouter(
    prefix="/inventory",
    tags=["Inventory"],
)


class InventoryAdjustRequest(BaseModel):
    stock_qty: int | None = Field(default=None, ge=0)
    delta: int | None = None
    capacity: int | None = Field(default=None, ge=0)


@router.get("")
def get_inventory(db: Session = Depends(get_db)):
    return build_inventory_snapshot(db)


@router.post("/sync-arena")
def sync_arena_inventory(
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    summary = sync_arena_stations_and_products(db)
    db.commit()
    snapshot = build_inventory_snapshot(db)
    queue_broadcast(background_tasks, "INVENTORY_UPDATED", snapshot)
    return {
        "created_locations": summary["created_locations"],
        "updated_locations": summary["updated_locations"],
        "created_products": summary["created_products"],
        "inventory": snapshot,
    }


@router.patch("/{location_id}")
def adjust_inventory(
    location_id: int,
    data: InventoryAdjustRequest,
    background_tasks: BackgroundTasks,
    db: Session = Depends(get_db),
):
    location = db.get(Location, location_id)
    if location is None:
        raise HTTPException(status_code=404, detail="Location not found")
    if location.location_type not in {"RACK", "DELIVERY"}:
        raise HTTPException(status_code=400, detail="Only rack or delivery locations track stock")

    old_qty = int(location.stock_qty or 0)
    if data.stock_qty is not None:
        new_qty = max(0, int(data.stock_qty))
    elif data.delta is not None:
        new_qty = max(0, old_qty + int(data.delta))
    else:
        new_qty = old_qty

    location.stock_qty = new_qty
    if data.capacity is not None:
        location.capacity = max(0, int(data.capacity))

    event = add_event(
        db=db,
        event_type="INVENTORY_UPDATED",
        source="OPERATOR",
        message=f"Điều chỉnh tồn kho kệ {location.code}: {old_qty} → {new_qty}.",
        metadata={
            "location_id": location.id,
            "location_code": location.code,
            "from_qty": old_qty,
            "to_qty": new_qty,
            "capacity": location.capacity,
        },
    )
    db.commit()
    db.refresh(location)
    db.refresh(event)

    snapshot = build_inventory_snapshot(db)
    queue_event(background_tasks, event)
    queue_broadcast(background_tasks, "INVENTORY_UPDATED", snapshot)
    return {
        "rack": serialize_rack_inventory(location),
        "inventory": snapshot,
    }
