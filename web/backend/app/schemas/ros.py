from math import isfinite
from uuid import UUID
from time import time
from typing import Any, Literal

from pydantic import BaseModel, Field, field_validator, model_validator


MAX_ROS_MAP_DIM = 4096
MAX_ROS_MAP_CELLS = 4_000_000


class RosMapOrigin(BaseModel):
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


class RosMapPayload(BaseModel):
    width: int = Field(gt=0, le=MAX_ROS_MAP_DIM)
    height: int = Field(gt=0, le=MAX_ROS_MAP_DIM)
    resolution: float = Field(gt=0)
    origin: RosMapOrigin
    frame_id: str = "map"
    timestamp: float = Field(default_factory=time)
    map_hash: str
    data: list[int] = Field(max_length=MAX_ROS_MAP_CELLS)

    @model_validator(mode="after")
    def validate_data_size(self):
        expected = self.width * self.height
        if expected > MAX_ROS_MAP_CELLS:
            raise ValueError(
                f"OccupancyGrid exceeds maximum {MAX_ROS_MAP_CELLS} cells"
            )
        if len(self.data) != expected:
            raise ValueError(
                f"OccupancyGrid data must contain {expected} cells"
            )
        if any(value < -1 or value > 100 for value in self.data):
            raise ValueError("OccupancyGrid values must be between -1 and 100")
        return self


class RosPosePayload(BaseModel):
    robot_id: int = Field(gt=0)
    frame_id: str = "map"
    timestamp: float = Field(default_factory=time)
    x: float
    y: float
    yaw: float


class RosScanPointsPayload(BaseModel):
    frame_id: str = "map"
    timestamp: float = Field(default_factory=time)
    points: list[list[float]] = Field(default_factory=list, max_length=720)

    @field_validator("points")
    @classmethod
    def validate_points(cls, value):
        cleaned = []
        for pt in value:
            if len(pt) != 2 or not (isfinite(pt[0]) and isfinite(pt[1])):
                raise ValueError("Each scan point must be a finite [x, y] pair")
            cleaned.append([float(pt[0]), float(pt[1])])
        return cleaned


class AmrHardwareDiagnostics(BaseModel):
    serial_connected: bool | None = None
    encoder_online: bool | None = None
    emergency_stop: bool | None = None
    left_encoder_count: int | None = None
    right_encoder_count: int | None = None
    battery_voltage: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    battery_percent: float | None = Field(default=None, ge=0, le=100, allow_inf_nan=False)
    fault_reason: str = Field(default="", max_length=256)
    serial_error: str = Field(default="", max_length=256)


class AmrHardwareControlRequest(BaseModel):
    action: Literal["RELEASE_ESTOP", "ENGAGE_ESTOP", "CLEAR_FAULT_AND_ARM"]
    fault_code: str | None = Field(default=None, max_length=64)


class AmrOdometry(BaseModel):
    frame_id: Literal["odom"]
    child_frame_id: Literal["base_link"]
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)
    yaw: float = Field(allow_inf_nan=False)
    linear_mps: float = Field(allow_inf_nan=False)
    angular_radps: float = Field(allow_inf_nan=False)


class AmrHardwareTelemetryPayload(BaseModel):
    robot_id: int = Field(gt=0)
    source: Literal["HARDWARE", "SIMULATION"]
    diagnostics: AmrHardwareDiagnostics | None = None
    odometry: AmrOdometry | None = None
    status_age_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    odom_age_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)

    @model_validator(mode="after")
    def validate_source(self):
        if self.source == "SIMULATION" and self.diagnostics is not None:
            raise ValueError("Simulation odometry cannot carry physical hardware diagnostics")
        if (self.diagnostics is None) != (self.status_age_ms is None):
            raise ValueError("Diagnostic data and age must be provided together")
        if (self.odometry is None) != (self.odom_age_ms is None):
            raise ValueError("Odometry data and age must be provided together")
        if self.diagnostics is None and self.odometry is None:
            raise ValueError("At least one telemetry source is required")
        return self


class RealMapInfo(BaseModel):
    name: str = Field(pattern=r"^[A-Za-z0-9_-]{1,64}$")
    updated_at: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    size_bytes: int | None = Field(default=None, ge=0)
    has_grid: bool = False


class RosStatusPayload(BaseModel):
    bridge_online: bool = True
    nav2_online: bool = False
    slam_online: bool
    map_status: Literal["RECEIVED", "WAITING"]
    lidar_online: bool
    localization_available: bool
    tf_available: bool
    scan_rate_hz: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    last_scan_age_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    lidar_status: Literal["ONLINE", "STALE", "OFFLINE"] | None = None
    scan_frame_id: str | None = None
    scan_points_valid: int | None = Field(default=None, ge=0)
    scan_points_total: int | None = Field(default=None, ge=0)
    nearest_obstacle_m: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    scan_gap_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    scan_max_gap_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    bridge_queue_age_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    scan_stale_sec: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    scan_offline_sec: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    # /imu/data freshness (web_bridge, HARDWARE only); imu_required = the EKF fuses it (USE_EKF=1).
    imu_status: Literal["ONLINE", "OFFLINE"] | None = None
    imu_age_ms: float | None = Field(default=None, ge=0, allow_inf_nan=False)
    imu_required: bool | None = None
    # Real-robot saved maps (web_bridge real_maps.py, HARDWARE only).
    active_map_name: str | None = Field(default=None, pattern=r"^[A-Za-z0-9_-]{1,64}$")
    slam_mode: Literal["mapping", "localization"] | None = None
    available_maps: list[RealMapInfo] | None = Field(default=None, max_length=200)
    map_operation: Literal["SAVE_SLAM_MAP", "LOAD_SLAM_MAP", "SET_INITIAL_POSE"] | None = None
    timestamp: float = Field(default_factory=time)

    @model_validator(mode="after")
    def validate_scan_diagnostics(self):
        if (self.scan_points_valid is not None and self.scan_points_total is not None
                and self.scan_points_valid > self.scan_points_total):
            raise ValueError("Valid scan points cannot exceed total points")
        if (self.scan_stale_sec is None) != (self.scan_offline_sec is None):
            raise ValueError("Provide both scan freshness thresholds")
        if (self.scan_stale_sec is not None
                and self.scan_stale_sec >= self.scan_offline_sec):
            raise ValueError("Require scan_stale_sec < scan_offline_sec")
        return self


class NavigationGoal(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    location_id: int | None = Field(default=None, gt=0)
    map_id: UUID | None = None
    planning_point_id: UUID | None = None
    planning_revision: int | None = Field(default=None, ge=0)

    @model_validator(mode="after")
    def validate_source(self):
        fields = (self.map_id, self.planning_point_id, self.planning_revision)
        if any(v is not None for v in fields) and not all(v is not None for v in fields):
            raise ValueError("Provide map_id, planning_point_id and planning_revision together")
        if self.map_id is not None and self.location_id is not None:
            raise ValueError("Choose one goal source")
        return self

    @field_validator("x", "y", "yaw")
    @classmethod
    def validate_finite(cls, value):
        if not isfinite(value):
            raise ValueError("Navigation coordinates must be finite")
        return value


class NavigationPose(BaseModel):
    x: float
    y: float
    yaw: float = 0.0

    @field_validator("x", "y", "yaw")
    @classmethod
    def validate_finite(cls, value):
        if not isfinite(value):
            raise ValueError("Navigation pose must be finite")
        return value


class NavigationStatusUpdate(BaseModel):
    command_id: int = Field(gt=0)
    state: Literal[
        "IDLE",
        "SENDING",
        "NAVIGATING",
        "SUCCEEDED",
        "FAILED",
        "CANCELLED",
        "REJECTED",
    ]
    distance_remaining: float | None = None
    current_pose: NavigationPose | None = None
    navigation_time: float | None = Field(default=None, ge=0)
    number_of_recoveries: int = Field(default=0, ge=0)
    error_code: int = Field(default=0, ge=0)
    error_message: str = ""
    cancel_requested: bool | None = None
    # web_bridge arrival measurement (succ/settled snapshots, map->odom jump, run config).
    arrival: dict[str, Any] | None = None

    @field_validator("distance_remaining")
    @classmethod
    def validate_distance(cls, value):
        if value is not None and not isfinite(value):
            raise ValueError("distance_remaining must be finite")
        return value


class NavigationPathPose(BaseModel):
    x: float
    y: float

    @field_validator("x", "y")
    @classmethod
    def validate_finite(cls, value):
        if not isfinite(value):
            raise ValueError("Path coordinates must be finite")
        return value


class NavigationPathPayload(BaseModel):
    command_id: int = Field(gt=0)
    frame_id: str = "map"
    poses: list[NavigationPathPose]


class NavBenchmarkRow(BaseModel):
    station: str = Field(min_length=1, max_length=64)
    stage: str | None = Field(default=None, max_length=80)
    state: str = Field(default="SUCCEEDED", max_length=32)
    target_x: float | None = None
    target_y: float | None = None
    actual_x: float | None = None
    actual_y: float | None = None
    dx_cm: float | None = None
    dy_cm: float | None = None
    err_cm: float | None = None
    time_s: float | None = None
    recoveries: int = Field(default=0, ge=0, le=500)
    # Arrival measurement (optional; older clients omit them).
    wall_time: str | None = Field(default=None, max_length=40)
    ros_stamp: float | None = None
    target_yaw: float | None = None
    succ_x: float | None = None
    succ_y: float | None = None
    succ_yaw: float | None = None
    succ_err_cm: float | None = None
    succ_v: float | None = None
    settled_x: float | None = None
    settled_y: float | None = None
    settled_yaw: float | None = None
    settled_err_cm: float | None = None
    settle_s: float | None = None
    settle_timeout: bool | None = None
    map_odom_jump_cm: float | None = None
    map_odom_jump_deg: float | None = None
    map_odom_drift_2s_cm: float | None = None
    map_odom_tf_jump_cm: float | None = None
    map_odom_tf_jump_deg: float | None = None
    map_odom_tf_drift_2s_cm: float | None = None
    map_odom_base_jump_cm: float | None = None
    map_odom_base_jump_deg: float | None = None
    map_odom_base_drift_2s_cm: float | None = None
    odom_travel_cm: float | None = None
    decomp_residual_cm: float | None = None
    yaw_controlled: bool | None = None
    settled_yaw_err_deg: float | None = None
    settle_yaw_change_deg: float | None = None
    recovery_reasons: str | None = Field(default=None, max_length=240)
    pose_source: str | None = Field(default=None, max_length=16)
    gt_x: float | None = None
    gt_y: float | None = None
    # P0 TF timing at SUCCEEDED (optional; absent in runs before 2026-12-10).
    map_odom_stamp_s: float | None = None
    map_odom_stamp_lead_s: float | None = None
    last_map_odom_corr_age_s: float | None = None
    tf_pose_source: str | None = Field(default=None, max_length=16)


class NavBenchmarkRequest(BaseModel):
    route_id: str = Field(default="custom", max_length=64)
    route_label: str = Field(default="Navigation Benchmark", max_length=160)
    outcome: str = Field(default="COMPLETED", max_length=32)
    tolerance_cm: float = Field(default=6.0, gt=0.0, le=100.0)
    rows: list[NavBenchmarkRow] = Field(min_length=1, max_length=500)
    started_at: str | None = Field(default=None, max_length=40)
    ended_at: str | None = Field(default=None, max_length=40)
    run_config: dict[str, Any] | None = None
    map_name: str | None = Field(default=None, pattern=r"^[A-Za-z0-9_-]{1,64}$")
