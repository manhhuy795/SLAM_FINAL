"""Per-map navigation stations for the real robot (slam_toolbox maps on the Pi).

Stored in a standalone JSON file (default data/map_stations.json, override with
WRMS_MAP_STATIONS_PATH) so the wrms.db schema stays untouched. warehouse_arena's
five historical stations are built in (read-only) for 100% backward compatibility.
"""
from __future__ import annotations

import json
import math
import os
import re
import threading
from copy import deepcopy
from pathlib import Path
from uuid import uuid4

from app.db.database import DATA_DIR

MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
STATION_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,32}$")
STATION_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,40}$")
STATION_ROLES = ("HOME", "SHELF", "WAYPOINT", "CHARGING")
CARGO_CLASSES = ("cylinder", "rectangular_box", "triangular_prism")
DEFAULT_MAP_NAME = "warehouse_arena"
MAX_STATIONS_PER_MAP = 64


def _builtin(station_id, name, label, x, y, yaw, role, cargo_class=None):
    return {"id": station_id, "name": name, "label": label, "x": x, "y": y, "yaw": yaw,
            "role": role, "cargo_class": cargo_class, "builtin": True}


# Same coordinates/headings as the single-goal WAREHOUSE_ROUTES in NavigationPanel.jsx.
DEFAULT_STATIONS = {
    DEFAULT_MAP_NAME: [
        _builtin("HOME", "HOME", "HOME (sạc / xuất phát)", 0.06, -0.04, 3.14, "HOME"),
        _builtin("CENTER", "CENTER", "CENTER (+)", 0.91, -0.09, 0.0, "WAYPOINT"),
        _builtin("DE_DO_1", "DE_DO_1", "Kệ Trên · ELECTRONIC", 1.78, -0.12, 0.0, "SHELF", "cylinder"),
        _builtin("DE_DO_2", "DE_DO_2", "Kệ Trái · MECHANICAL", 0.99, 0.69, 1.57, "SHELF",
                 "rectangular_box"),
        _builtin("DE_DO_3", "DE_DO_3", "Kệ Phải · TOOL", 0.87, -0.87, -1.57, "SHELF",
                 "triangular_prism"),
    ],
}


class StationError(ValueError):
    """Validation/conflict error; status is the HTTP code the route should return."""

    def __init__(self, message, status=422):
        super().__init__(message)
        self.status = status


def validate_map_name(name):
    if not isinstance(name, str) or not MAP_NAME_RE.fullmatch(name):
        raise StationError("map_name must match ^[A-Za-z0-9_-]{1,64}$")
    return name


def _normalize_station(data):
    name = str(data.get("name") or "").strip().upper()
    if not STATION_NAME_RE.fullmatch(name):
        raise StationError("Station name must match ^[A-Za-z0-9_-]{1,32}$")
    try:
        x, y, yaw = (float(data[k]) for k in ("x", "y", "yaw"))
    except (KeyError, TypeError, ValueError) as error:
        raise StationError("x, y, yaw must be numbers") from error
    if not all(math.isfinite(v) for v in (x, y, yaw)) or max(abs(x), abs(y)) > 1000:
        raise StationError("x, y, yaw must be finite (|x|,|y| <= 1000 m)")
    role = str(data.get("role") or "WAYPOINT").upper()
    if role not in STATION_ROLES:
        raise StationError("role must be one of " + ", ".join(STATION_ROLES))
    cargo = data.get("cargo_class") or None
    if cargo is not None and cargo not in CARGO_CLASSES:
        raise StationError("cargo_class must be one of " + ", ".join(CARGO_CLASSES))
    label = str(data.get("label") or "").strip()[:80] or name
    return {"name": name, "label": label, "x": round(x, 4), "y": round(y, 4),
            "yaw": round(math.atan2(math.sin(yaw), math.cos(yaw)), 4),
            "role": role, "cargo_class": cargo}


def default_store_path():
    return Path(os.getenv("WRMS_MAP_STATIONS_PATH") or (DATA_DIR / "map_stations.json"))


class MapStationStore:
    def __init__(self, path=None):
        self._path = Path(path) if path is not None else None
        self._lock = threading.RLock()

    @property
    def path(self):
        return self._path if self._path is not None else default_store_path()

    def _read(self):
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        maps = raw.get("maps") if isinstance(raw, dict) else None
        return maps if isinstance(maps, dict) else {}

    def _write(self, maps):
        path = self.path
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_text(json.dumps({"version": 1, "maps": maps}, ensure_ascii=False, indent=2),
                       encoding="utf-8")
        os.replace(tmp, path)

    @staticmethod
    def _merged(maps, map_name):
        custom = [dict(s, builtin=False) for s in maps.get(map_name, [])]
        return deepcopy(DEFAULT_STATIONS.get(map_name, [])) + custom

    def list(self, map_name):
        validate_map_name(map_name)
        with self._lock:
            return self._merged(self._read(), map_name)

    def counts(self, extra_names=()):
        with self._lock:
            maps = self._read()
            names = set(maps) | set(DEFAULT_STATIONS) | set(extra_names)
            return {name: len(self._merged(maps, name)) for name in sorted(names)
                    if MAP_NAME_RE.fullmatch(name)}

    @staticmethod
    def _check_unique(stations, candidate, skip_id=None):
        for other in stations:
            if other["id"] == skip_id:
                continue
            if other["name"] == candidate["name"]:
                raise StationError("Station %s already exists on this map" % candidate["name"], 409)
            if candidate["cargo_class"] and other.get("cargo_class") == candidate["cargo_class"]:
                raise StationError("cargo_class %s is already assigned to %s"
                                   % (candidate["cargo_class"], other["name"]), 409)

    def create(self, map_name, data):
        validate_map_name(map_name)
        station = _normalize_station(data)
        with self._lock:
            maps = self._read()
            current = self._merged(maps, map_name)
            if len(current) >= MAX_STATIONS_PER_MAP:
                raise StationError("Too many stations on this map", 409)
            self._check_unique(current, station)
            station["id"] = uuid4().hex[:12]
            maps.setdefault(map_name, []).append(station)
            self._write(maps)
            return dict(station, builtin=False)

    def _custom_index(self, maps, map_name, station_id):
        if not isinstance(station_id, str) or not STATION_ID_RE.fullmatch(station_id):
            raise StationError("Invalid station id")
        if any(s["id"] == station_id for s in DEFAULT_STATIONS.get(map_name, [])):
            raise StationError("Built-in station %s is read-only" % station_id, 409)
        for index, station in enumerate(maps.get(map_name, [])):
            if station["id"] == station_id:
                return index
        raise StationError("Station not found", 404)

    def update(self, map_name, station_id, data):
        validate_map_name(map_name)
        station = _normalize_station(data)
        with self._lock:
            maps = self._read()
            index = self._custom_index(maps, map_name, station_id)
            self._check_unique(self._merged(maps, map_name), station, skip_id=station_id)
            station["id"] = station_id
            maps[map_name][index] = station
            self._write(maps)
            return dict(station, builtin=False)

    def delete(self, map_name, station_id):
        validate_map_name(map_name)
        with self._lock:
            maps = self._read()
            index = self._custom_index(maps, map_name, station_id)
            removed = maps[map_name].pop(index)
            if not maps[map_name]:
                del maps[map_name]
            self._write(maps)
            return dict(removed, builtin=False)


map_station_store = MapStationStore()
