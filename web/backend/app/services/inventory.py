from sqlalchemy import inspect, select, text
from sqlalchemy.orm import Session

from app.models.location import Location
from app.models.product import Product
from app.services.event_logger import add_event


ARENA_STATIONS = [
    {
        "code": "HOME",
        "name": "Trạm Home (Xuất phát)",
        "location_type": "HOME",
        "x": 0.06,
        "y": -0.04,
        "yaw": 0.0,
        "capacity": 0,
    },
    {
        "code": "PICKUP",
        "name": "Trạm Nhận Hàng (Center)",
        "location_type": "PICKUP",
        "x": 0.91,
        "y": -0.09,
        "yaw": 0.0,
        "capacity": 0,
    },
    {
        "code": "DE_DO_1",
        "name": "Kệ 1 — Hàng Điện tử (Hình trụ)",
        "location_type": "RACK",
        "x": 1.78,
        "y": -0.12,
        "yaw": 0.0,
        "capacity": 10,
    },
    {
        "code": "DE_DO_2",
        "name": "Kệ 2 — Hàng Cơ khí (Hộp chữ nhật)",
        "location_type": "RACK",
        "x": 0.99,
        "y": 0.69,
        "yaw": 1.57,
        "capacity": 10,
    },
    {
        "code": "DE_DO_3",
        "name": "Kệ 3 — Dụng cụ (Lăng trụ tam giác)",
        "location_type": "RACK",
        "x": 0.87,
        "y": -0.87,
        "yaw": -1.57,
        "capacity": 10,
    },
]

CV_CLASS_RACK_MAP = {
    "cylinder": {
        "rack_code": "DE_DO_1",
        "rack_label": "Kệ 1 — Hàng Điện tử",
        "product_code": "PRD-CYL",
        "product_name": "Kiện Hình Trụ (Cylinder — Điện tử)",
        "category": "ELECTRONIC",
    },
    "rectangular_box": {
        "rack_code": "DE_DO_2",
        "rack_label": "Kệ 2 — Hàng Cơ khí",
        "product_code": "PRD-BOX",
        "product_name": "Kiện Hộp Chữ Nhật (Rectangular Box — Cơ khí)",
        "category": "MECHANICAL",
    },
    "triangular_prism": {
        "rack_code": "DE_DO_3",
        "rack_label": "Kệ 3 — Dụng cụ",
        "product_code": "PRD-TRI",
        "product_name": "Kiện Lăng Trụ Tam Giác (Triangular Prism — Dụng cụ)",
        "category": "TOOL",
    },
}

RACK_CODE_TO_CV_CLASS = {
    meta["rack_code"]: cls_name for cls_name, meta in CV_CLASS_RACK_MAP.items()
}


def ensure_location_inventory_columns(engine) -> None:
    """Safely add stock_qty and capacity columns to locations on existing SQLite DBs."""
    inspector = inspect(engine)
    if not inspector.has_table("locations"):
        return
    existing = {col["name"] for col in inspector.get_columns("locations")}
    with engine.begin() as conn:
        if "stock_qty" not in existing:
            conn.execute(
                text("ALTER TABLE locations ADD COLUMN stock_qty INTEGER NOT NULL DEFAULT 0")
            )
        if "capacity" not in existing:
            conn.execute(
                text("ALTER TABLE locations ADD COLUMN capacity INTEGER NOT NULL DEFAULT 10")
            )


def sync_arena_stations_and_products(db: Session) -> dict:
    """Idempotently upsert the 5 calibrated warehouse arena stations and 3 default products."""
    locations_by_code: dict[str, Location] = {}
    created_locations = 0
    updated_locations = 0

    for spec in ARENA_STATIONS:
        loc = db.scalar(select(Location).where(Location.code == spec["code"]))
        if loc is None:
            loc = Location(
                code=spec["code"],
                name=spec["name"],
                location_type=spec["location_type"],
                x=spec["x"],
                y=spec["y"],
                yaw=spec["yaw"],
                is_active=True,
                stock_qty=0,
                capacity=spec["capacity"],
            )
            db.add(loc)
            db.flush()
            created_locations += 1
        else:
            loc.x = spec["x"]
            loc.y = spec["y"]
            loc.yaw = spec["yaw"]
            loc.is_active = True
            if loc.capacity is None:
                loc.capacity = spec["capacity"]
            if loc.stock_qty is None:
                loc.stock_qty = 0
            updated_locations += 1
        locations_by_code[spec["code"]] = loc

    created_products = 0
    for meta in CV_CLASS_RACK_MAP.values():
        rack = locations_by_code[meta["rack_code"]]
        product = db.scalar(
            select(Product).where(Product.product_code == meta["product_code"])
        )
        if product is None:
            product = Product(
                product_code=meta["product_code"],
                name=meta["product_name"],
                default_rack_id=rack.id,
                status="AVAILABLE",
            )
            db.add(product)
            db.flush()
            created_products += 1

    return {
        "created_locations": created_locations,
        "updated_locations": updated_locations,
        "created_products": created_products,
        "locations": locations_by_code,
    }


def serialize_rack_inventory(loc: Location) -> dict:
    capacity = max(0, int(loc.capacity or 0))
    stock_qty = max(0, int(loc.stock_qty or 0))
    utilization_pct = round((stock_qty / capacity) * 100.0, 1) if capacity > 0 else 0.0
    mapped_class = RACK_CODE_TO_CV_CLASS.get(loc.code)
    class_meta = CV_CLASS_RACK_MAP.get(mapped_class) if mapped_class else None
    return {
        "id": loc.id,
        "code": loc.code,
        "name": loc.name,
        "location_type": loc.location_type,
        "x": loc.x,
        "y": loc.y,
        "yaw": loc.yaw,
        "stock_qty": stock_qty,
        "capacity": capacity,
        "utilization_pct": utilization_pct,
        "mapped_class": mapped_class,
        "category": class_meta["category"] if class_meta else None,
        "product_code": class_meta["product_code"] if class_meta else None,
        "is_active": loc.is_active,
    }


def build_inventory_snapshot(db: Session) -> dict:
    racks = db.scalars(
        select(Location)
        .where(Location.location_type == "RACK", Location.is_active.is_(True))
        .order_by(Location.code, Location.id)
    ).all()
    items = [serialize_rack_inventory(loc) for loc in racks]
    total_stock = sum(item["stock_qty"] for item in items)
    total_capacity = sum(item["capacity"] for item in items)
    utilization_pct = (
        round((total_stock / total_capacity) * 100.0, 1) if total_capacity > 0 else 0.0
    )
    return {
        "rack_count": len(items),
        "total_stock": total_stock,
        "total_capacity": total_capacity,
        "utilization_pct": utilization_pct,
        "racks": items,
    }


def increment_location_stock(
    db: Session,
    location_id: int | None,
    delta: int = 1,
    task=None,
    source: str = "TASK_EXECUTOR",
):
    """Increment stock_qty on a target RACK/DELIVERY location and record an audit event."""
    if location_id is None:
        return None, None
    location = db.get(Location, location_id)
    if location is None or location.location_type not in {"RACK", "DELIVERY"}:
        return None, None

    old_qty = int(location.stock_qty or 0)
    new_qty = max(0, old_qty + int(delta))
    location.stock_qty = new_qty

    task_code = getattr(task, "task_code", None)
    event = add_event(
        db=db,
        event_type="INVENTORY_UPDATED",
        source=source,
        message=(
            f"Cập nhật tồn kho kệ {location.code}: {old_qty} → {new_qty}"
            + (f" (hoàn thành {task_code})." if task_code else ".")
        ),
        robot_id=getattr(task, "robot_id", None),
        task_id=getattr(task, "id", None),
        metadata={
            "location_id": location.id,
            "location_code": location.code,
            "from_qty": old_qty,
            "to_qty": new_qty,
            "delta": delta,
        },
    )
    return location, event
