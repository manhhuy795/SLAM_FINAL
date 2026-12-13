"""Online Zero-Velocity Update (ZUPT) yaw-gyro bias estimator for MPU6050 IMU."""
from __future__ import annotations

import math


class GyroBiasTracker:
    """Estimate and remove yaw-rate gyro bias while the robot is stationary.

    When wheel encoders report zero motion and wheel commands are zero for at
    least ``still_confirm_s`` (or immediately at startup before first motion),
    the tracker updates the gyro-Z zero-rate offset and clamps residual
    sub-noise jitter within ``stationary_deadband_rad_s`` to ``0.0`` so an EKF
    does not integrate gyro bias into unbounded yaw drift while parked.

    As soon as wheels move, a non-zero command is active, or ``|gz - bias|``
    exceeds ``stationary_deadband_rad_s``, the exact bias-corrected rate
    ``raw_gz - bias`` is returned without clamping.
    """

    def __init__(
        self,
        *,
        enabled: bool = True,
        warmup_samples: int = 20,
        ema_alpha: float = 0.02,
        still_confirm_s: float = 0.5,
        max_bias_rad_s: float = 0.15,
        max_step_rad_s: float = 0.05,
        stationary_deadband_rad_s: float = 0.015,
    ):
        self.enabled = bool(enabled)
        self.warmup_samples = max(1, int(warmup_samples))
        self.ema_alpha = float(ema_alpha)
        self.still_confirm_s = max(0.0, float(still_confirm_s))
        self.max_bias_rad_s = abs(float(max_bias_rad_s))
        self.max_step_rad_s = abs(float(max_step_rad_s))
        self.stationary_deadband_rad_s = abs(float(stationary_deadband_rad_s))
        self.bias: float = 0.0
        self.sample_count: int = 0
        self._has_moved: bool = False
        self._last_motion_time: float | None = None

    def reset(self) -> None:
        self.bias = 0.0
        self.sample_count = 0
        self._has_moved = False
        self._last_motion_time = None

    def note_motion(self, now: float) -> None:
        self._has_moved = True
        self._last_motion_time = float(now)

    def filter(self, raw_gz: float, now: float, *, wheels_still: bool) -> float:
        if not math.isfinite(raw_gz):
            return 0.0
        gz = float(raw_gz)
        if not self.enabled:
            return gz

        t = float(now)
        if not wheels_still:
            self.note_motion(t)
            return gz - self.bias

        if not self._has_moved:
            still_confirmed = True
        else:
            still_confirmed = (
                self._last_motion_time is not None
                and (t - self._last_motion_time) >= self.still_confirm_s
            )

        if not still_confirmed:
            return gz - self.bias

        within_abs_limit = abs(gz) <= self.max_bias_rad_s
        within_step = (
            self.sample_count < self.warmup_samples
            or abs(gz - self.bias) <= self.max_step_rad_s
        )
        if within_abs_limit and within_step:
            self.sample_count += 1
            if self.sample_count <= self.warmup_samples:
                self.bias += (gz - self.bias) / self.sample_count
            else:
                self.bias += self.ema_alpha * (gz - self.bias)

        corrected = gz - self.bias
        if abs(corrected) < self.stationary_deadband_rad_s:
            return 0.0
        return corrected


IMU_STREAM_TIMEOUT_S = 1.0
IMU_STREAM_GRACE_S = 3.0


def imu_stream_state(enabled, connected, connect_time, last_imu_time, now,
                     timeout=IMU_STREAM_TIMEOUT_S, grace=IMU_STREAM_GRACE_S):
    """(online, age_s) of the firmware IMU stream.

    online is None when the stream is not expected (IMU disabled, serial down, or still inside
    the post-connect grace period); otherwise True/False. The firmware calibrates the MPU6050
    once at ESP32 boot and never streams IMU if that fails (robot moved during reset, I2C fault).
    """
    if not enabled or not connected or connect_time is None:
        return None, None
    ref = last_imu_time if last_imu_time is not None else connect_time
    age = max(0.0, now - ref)
    if last_imu_time is None and now - connect_time < grace:
        return None, age
    return age <= timeout, age
