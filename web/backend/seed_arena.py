"""Clean, reproducible SQLite bootstrap for the real 5-station `warehouse_arena`.

Creates the schema and seeds ONLY the canonical warehouse entities (2 robots, 5 calibrated
stations, 3 cargo classes, 1 operator) with ZERO runtime test history or stale logs.

Usage:
    Set-Location F:\\SLAM_KLTN_FINAL\\web\\backend
    py -3.11 seed_arena.py
"""
from __future__ import annotations

from sqlalchemy import select

from app.db.database import SessionLocal
from app.models.location import Location
from app.models.operator import Operator
from app.models.product import Product
from app.models.robot import Robot
from app.models.robot_status import RobotStatus
from init_db import init_database


ARENA_LOCATIONS = [
    {"code": "HOME", "name": "Trạm Home (Xuất phát)", "location_type": "HOME", "x": 0.06, "y": -0.04, "yaw": 0.0, "stock_qty": 0, "capacity": 0},
    {"code": "PICKUP", "name": "Trạm Nhận Hàng (Center)", "location_type": "PICKUP", "x": 0.91, "y": -0.09, "yaw": 0.0, "stock_qty": 0, "capacity": 0},
    {"code": "DE_DO_1", "name": "Kệ 1 — Hàng Điện tử (Hình trụ)", "location_type": "RACK", "x": 1.78, "y": -0.12, "yaw": 0.0, "stock_qty": 0, "capacity": 10},
    {"code": "DE_DO_2", "name": "Kệ 2 — Hàng Cơ khí (Hộp chữ nhật)", "location_type": "RACK", "x": 0.99, "y": 0.69, "yaw": 1.57, "stock_qty": 0, "capacity": 10},
    {"code": "DE_DO_3", "name": "Kệ 3 — Dụng cụ (Lăng trụ tam giác)", "location_type": "RACK", "x": 0.87, "y": -0.87, "yaw": -1.57, "stock_qty": 0, "capacity": 10},
]

ARENA_PRODUCTS = [
    ("PRD-CYL", "Kiện Hình Trụ (Cylinder — Điện tử)", "DE_DO_1"),
    ("PRD-BOX", "Kiện Hộp Chữ Nhật (Rectangular Box — Cơ khí)", "DE_DO_2"),
    ("PRD-TRI", "Kiện Lăng Trụ Tam Giác (Triangular Prism — Dụng cụ)", "DE_DO_3"),
]


def seed_arena_database() -> None:
    init_database()
    db = SessionLocal()
    try:
        if db.scalar(select(Operator).where(Operator.operator_code == "OPR-0001")) is None:
            db.add(Operator(operator_code="OPR-0001", full_name="Nhân viên vận hành", role="OPERATOR", is_active=True))

        for code, name, rtype, model in (
            ("AMR-01", "AMR 01", "AMR", "Warehouse AMR (Pi 5 + LD14)"),
            ("LINE-01", "Line Robot 01", "LINE", "AGV_Ver2 Line-Follower"),
        ):
            robot = db.scalar(select(Robot).where(Robot.robot_code == code))
            if robot is None:
                robot = Robot(robot_code=code, name=name, robot_type=rtype, model=model, is_active=True)
                db.add(robot)
                db.flush()
            if db.get(RobotStatus, robot.id) is None:
                db.add(RobotStatus(robot_id=robot.id, online=False, state="UNKNOWN"))

        loc_map: dict[str, Location] = {}
        for loc_data in ARENA_LOCATIONS:
            loc = db.scalar(select(Location).where(Location.code == loc_data["code"]))
            if loc is None:
                loc = Location(**loc_data, is_active=True)
                db.add(loc)
                db.flush()
            loc_map[loc.code] = loc

        for pcode, pname, rack_code in ARENA_PRODUCTS:
            if db.scalar(select(Product).where(Product.product_code == pcode)) is None:
                db.add(Product(
                    product_code=pcode,
                    name=pname,
                    status="AVAILABLE",
                    default_rack_id=loc_map[rack_code].id,
                ))

        db.commit()
        print("Clean warehouse_arena database ready.")
    except Exception:
        db.rollback()
        raise
    finally:
        db.close()


if __name__ == "__main__":
    seed_arena_database()
