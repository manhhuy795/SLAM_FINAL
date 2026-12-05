from typing import Literal

from pydantic import BaseModel, ConfigDict, Field


LocationType = Literal[
    "HOME",
    "RACK",
    "PICKUP",
    "DELIVERY",
    "CHARGING",
]


class LocationCreate(BaseModel):
    code: str = Field(min_length=1, max_length=32)
    name: str = Field(min_length=1, max_length=120)
    location_type: LocationType
    x: float
    y: float
    yaw: float = 0.0
    is_active: bool = True
    stock_qty: int = Field(default=0, ge=0)
    capacity: int = Field(default=10, ge=0)


class LocationUpdate(BaseModel):
    code: str | None = Field(default=None, min_length=1, max_length=32)
    name: str | None = Field(default=None, min_length=1, max_length=120)
    location_type: LocationType | None = None
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    is_active: bool | None = None
    stock_qty: int | None = Field(default=None, ge=0)
    capacity: int | None = Field(default=None, ge=0)


class LocationOut(BaseModel):
    model_config = ConfigDict(from_attributes=True)

    id: int
    code: str
    name: str
    location_type: str

    x: float
    y: float
    yaw: float

    is_active: bool
    stock_qty: int = 0
    capacity: int = 10
