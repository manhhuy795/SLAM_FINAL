from typing import Any, Literal

from pydantic import BaseModel, Field

MAP_NAME_PATTERN = r"^[A-Za-z0-9_-]{1,64}$"


class Pose2D(BaseModel):
    x: float = Field(allow_inf_nan=False, ge=-1000, le=1000)
    y: float = Field(allow_inf_nan=False, ge=-1000, le=1000)
    yaw: float = Field(allow_inf_nan=False, ge=-10, le=10)


class RealMapSaveRequest(BaseModel):
    map_name: str = Field(pattern=MAP_NAME_PATTERN)
    overwrite: bool = False


class RealMapLoadRequest(BaseModel):
    map_name: str = Field(pattern=MAP_NAME_PATTERN)
    initial_pose: Pose2D | None = None


class RealMapInitialPoseRequest(Pose2D):
    pass


class RealMapCommandResult(BaseModel):
    id: int = Field(ge=1)
    command: str | None = Field(default=None, max_length=32)
    state: Literal["SUCCEEDED", "WARNING", "FAILED"]
    message: str = Field(default="", max_length=500)
    details: dict[str, Any] = Field(default_factory=dict)
    duration_s: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    active_map_name: str | None = Field(default=None, pattern=MAP_NAME_PATTERN)
    slam_mode: Literal["mapping", "localization"] | None = None


class StationPayload(BaseModel):
    name: str = Field(pattern=r"^[A-Za-z0-9_-]{1,32}$")
    label: str = Field(default="", max_length=80)
    x: float = Field(allow_inf_nan=False, ge=-1000, le=1000)
    y: float = Field(allow_inf_nan=False, ge=-1000, le=1000)
    yaw: float = Field(default=0.0, allow_inf_nan=False, ge=-10, le=10)
    role: Literal["HOME", "SHELF", "WAYPOINT", "CHARGING"] = "WAYPOINT"
    cargo_class: Literal["cylinder", "rectangular_box", "triangular_prism"] | None = None
