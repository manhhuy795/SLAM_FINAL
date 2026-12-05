#!/usr/bin/env python3
"""Single-process 20 Hz ROS2 motor pulse, telemetry CSV logger & fault-ack tool.

Avoids `ros2 topic pub` CLI startup/discovery latency (>500 ms) that would trip
the ESP32-S3 500 ms hardware watchdog (`CMD_TIMEOUT_500MS`) between commands.
All commands (arming ESTOP=0, 20 Hz Twist stream, and immediate STOP + ESTOP=1)
are published from one persistent rclpy node and flushed in a `finally:` block.
Subscribes to `/hardware/motor_telemetry` (5 Hz) to log CSV and produce a post-test
speed/PWM/encoder/ESTOP diagnostic report.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
import time
from typing import Any, Callable


RECOVERABLE_FAULTS = ("CMD_TIMEOUT_500MS", "PROFILE_NOT_STARTED")
DEFAULT_CMD_VEL_TOPIC = "/cmd_vel"
DEFAULT_ESTOP_TOPIC = "/hardware/emergency_stop"
DEFAULT_ACK_FAULT_TOPIC = "/hardware/acknowledge_fault"
DEFAULT_STATUS_TOPIC = "/hardware/status"
DEFAULT_ODOM_TOPIC = "/odom"
DEFAULT_TELEMETRY_TOPIC = "/hardware/motor_telemetry"
ISOLATED_CMD_VEL_TOPIC = "/pi5_test_no_cmd_vel"
ISOLATED_ESTOP_TOPIC = "/pi5_test_no_estop_clear"

CSV_COLUMNS = (
    "host_time_s",
    "timestamp_ms",
    "sequence",
    "left_target_mps",
    "right_target_mps",
    "left_measured_mps",
    "right_measured_mps",
    "left_raw_mps",
    "right_raw_mps",
    "left_pwm",
    "right_pwm",
    "left_delta",
    "right_delta",
    "vin",
    "i2c_error",
    "firmware_estop",
    "firmware_fault",
    "emergency_stop",
)

MAX_STREAM_INTERVAL_S = 0.25
MIN_STREAM_RATE_RATIO = 0.85
MIN_STREAM_FRAMES_RATIO = 0.90
MAX_WHEEL_SPEED_MPS = 0.22


class PulseExecutionResult(tuple):
    """3-tuple (overall_ok, summary, published_frames) with command stream timing attributes."""
    command_stream_pass: bool
    effective_rate_hz: float
    max_vel_gap_ms: float
    last_vel_to_stop_gap_ms: float
    max_command_gap_ms: float

    def __new__(
        cls,
        overall_ok: bool,
        summary: str,
        published_frames: int,
        *,
        command_stream_pass: bool = False,
        effective_rate_hz: float = 0.0,
        max_vel_gap_ms: float = 0.0,
        last_vel_to_stop_gap_ms: float = 0.0,
        max_command_gap_ms: float = 0.0,
    ):
        obj = super().__new__(cls, (bool(overall_ok), str(summary), int(published_frames)))
        obj.command_stream_pass = bool(command_stream_pass)
        obj.effective_rate_hz = float(effective_rate_hz)
        obj.max_vel_gap_ms = float(max_vel_gap_ms)
        obj.last_vel_to_stop_gap_ms = float(last_vel_to_stop_gap_ms)
        obj.max_command_gap_ms = float(max_command_gap_ms)
        return obj


def validate_pulse_parameters(
    *,
    linear_x: float,
    angular_z: float,
    duration_s: float,
    rate_hz: float,
    wheel_separation: float,
    max_status_age_s: float = 1.0,
) -> None:
    for name, val in (
        ("linear", linear_x),
        ("angular", angular_z),
        ("duration", duration_s),
        ("rate", rate_hz),
        ("wheel_separation", wheel_separation),
        ("max_status_age", max_status_age_s),
    ):
        if not math.isfinite(val):
            raise ValueError(f"{name} must be finite (got {val})")

    if wheel_separation <= 0.0 or wheel_separation > 1.0:
        raise ValueError(
            f"wheel_separation ({wheel_separation}) must be positive and <= 1.0m"
        )

    if not (0.0 < duration_s <= 5.0):
        raise ValueError(f"duration ({duration_s}) must be in (0.0, 5.0] seconds")

    if not (10.0 <= rate_hz <= 30.0):
        raise ValueError(
            f"rate ({rate_hz}) must be in [10.0, 30.0] Hz; 20.0 Hz required for production testing"
        )

    if max_status_age_s <= 0.5 or max_status_age_s > 10.0:
        raise ValueError(
            f"max_status_age ({max_status_age_s}) must be > 0.5s "
            "(to accommodate HardwareBridgeNode 0.5s DiagnosticArray cycle) and <= 10.0s"
        )

    v_left = linear_x - 0.5 * angular_z * wheel_separation
    v_right = linear_x + 0.5 * angular_z * wheel_separation

    if abs(v_left) > MAX_WHEEL_SPEED_MPS or abs(v_right) > MAX_WHEEL_SPEED_MPS:
        raise ValueError(
            f"commanded velocity exceeds safe wheel limit {MAX_WHEEL_SPEED_MPS} m/s "
            f"(v_left={v_left:+.4f} m/s, v_right={v_right:+.4f} m/s)"
        )


def resolve_topics(args: argparse.Namespace) -> dict[str, str]:
    isolated = bool(getattr(args, "isolated", False))
    default_cmd_vel = ISOLATED_CMD_VEL_TOPIC if isolated else DEFAULT_CMD_VEL_TOPIC
    default_estop = ISOLATED_ESTOP_TOPIC if isolated else DEFAULT_ESTOP_TOPIC
    return {
        "cmd_vel": getattr(args, "cmd_vel_topic", None) or default_cmd_vel,
        "estop": getattr(args, "estop_topic", None) or default_estop,
        "ack_fault": getattr(args, "ack_fault_topic", None) or DEFAULT_ACK_FAULT_TOPIC,
        "status": getattr(args, "status_topic", None) or DEFAULT_STATUS_TOPIC,
        "odom": getattr(args, "odom_topic", None) or DEFAULT_ODOM_TOPIC,
        "telemetry": getattr(args, "telemetry_topic", None) or DEFAULT_TELEMETRY_TOPIC,
    }


def _wait_for_subscribers(
    *,
    get_subscriber_counts: Callable[[], dict[str, int]],
    required_keys: tuple[str, ...],
    spin_step: Callable[[float], None],
    timeout_s: float,
    clock: Callable[[], float],
) -> tuple[bool, dict[str, int]]:
    deadline = clock() + max(0.0, timeout_s)
    counts = get_subscriber_counts()
    while not all(counts.get(k, 0) == 1 for k in required_keys):
        if clock() >= deadline:
            return False, counts
        spin_step(0.02)
        counts = get_subscriber_counts()
    return True, counts


def parse_diagnostic_values(msg) -> dict[str, str]:
    for status in getattr(msg, "status", ()):
        if getattr(status, "name", "") == "amr_hardware/base":
            return {kv.key: kv.value for kv in getattr(status, "values", ())}
    return {}


def parse_motor_telemetry_message(msg) -> dict[str, Any] | None:
    raw = getattr(msg, "data", msg) if not isinstance(msg, (str, dict)) else msg
    if isinstance(raw, dict):
        data = dict(raw)
    elif isinstance(raw, str):
        try:
            data = json.loads(raw)
        except Exception:
            return None
    else:
        return None
    if not isinstance(data, dict):
        return None
    required = (
        "sequence",
        "timestamp_ms",
        "left_target_mps",
        "right_target_mps",
        "left_measured_mps",
        "right_measured_mps",
        "left_raw_mps",
        "right_raw_mps",
        "left_pwm",
        "right_pwm",
        "left_delta",
        "right_delta",
        "vin",
        "firmware_estop",
        "firmware_fault",
    )
    if not all(k in data for k in required):
        return None
    return data


def write_telemetry_csv(csv_path: str | Path, samples: list[dict[str, Any]]) -> Path:
    path = Path(csv_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for sample in samples:
            row = {col: sample.get(col, "") for col in CSV_COLUMNS}
            writer.writerow(row)
    return path


def _safe_int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def build_trial_report(
    *,
    samples: list[dict[str, Any]],
    initial_status: dict[str, str],
    final_status: dict[str, str],
    commanded_linear_x: float,
    commanded_angular_z: float,
    wheel_separation: float = 0.25,
    estop_transitions: int = 0,
    noise_ticks_threshold: int = 4,
    speed_tolerance_ratio: float = 0.25,
    speed_min_tolerance: float = 0.02,
    command_stream_pass: bool = False,
    effective_rate_hz: float = 0.0,
    max_vel_gap_ms: float = 0.0,
    last_vel_to_stop_gap_ms: float = 0.0,
) -> dict[str, Any]:
    expected_left = commanded_linear_x - 0.5 * commanded_angular_z * wheel_separation
    expected_right = commanded_linear_x + 0.5 * commanded_angular_z * wheel_separation
    motion_requested = abs(expected_left) > 1e-4 or abs(expected_right) > 1e-4

    valid_samples = len(samples)
    active_samples = [
        s
        for s in samples
        if (
            abs(float(s.get("left_target_mps", 0.0))) > 1e-4
            or abs(float(s.get("right_target_mps", 0.0))) > 1e-4
            or abs(int(s.get("left_pwm", 0))) > 0
            or abs(int(s.get("right_pwm", 0))) > 0
            or int(s.get("left_delta", 0)) != 0
            or int(s.get("right_delta", 0)) != 0
        )
    ]
    eval_samples = active_samples if active_samples else samples

    if eval_samples:
        n = len(eval_samples)
        tail_count = max(1, (n + 2) // 3)
        tail_samples = eval_samples[-tail_count:]

        left_target = sum(float(s.get("left_target_mps", expected_left)) for s in eval_samples) / n
        right_target = sum(float(s.get("right_target_mps", expected_right)) for s in eval_samples) / n
        if abs(left_target) <= 1e-6 and abs(expected_left) > 1e-6:
            left_target = expected_left
        if abs(right_target) <= 1e-6 and abs(expected_right) > 1e-6:
            right_target = expected_right

        left_mean_measured = sum(float(s.get("left_measured_mps", 0.0)) for s in eval_samples) / n
        right_mean_measured = sum(float(s.get("right_measured_mps", 0.0)) for s in eval_samples) / n
        left_tail_measured = sum(float(s.get("left_measured_mps", 0.0)) for s in tail_samples) / len(tail_samples)
        right_tail_measured = sum(float(s.get("right_measured_mps", 0.0)) for s in tail_samples) / len(tail_samples)

        left_mean_pwm = sum(abs(int(s.get("left_pwm", 0))) for s in eval_samples) / n
        right_mean_pwm = sum(abs(int(s.get("right_pwm", 0))) for s in eval_samples) / n
        left_max_pwm = max(abs(int(s.get("left_pwm", 0))) for s in eval_samples)
        right_max_pwm = max(abs(int(s.get("right_pwm", 0))) for s in eval_samples)

        tel_left_delta_sum = sum(int(s.get("left_delta", 0)) for s in samples)
        tel_right_delta_sum = sum(int(s.get("right_delta", 0)) for s in samples)
        vin_mean = sum(float(s.get("vin", 0.0)) for s in samples) / len(samples)
        vin_min = min(float(s.get("vin", 0.0)) for s in samples)
    else:
        left_target = expected_left
        right_target = expected_right
        left_mean_measured = 0.0
        right_mean_measured = 0.0
        left_tail_measured = 0.0
        right_tail_measured = 0.0
        left_mean_pwm = 0.0
        right_mean_pwm = 0.0
        left_max_pwm = 0
        right_max_pwm = 0
        tel_left_delta_sum = 0
        tel_right_delta_sum = 0
        vin_mean = 0.0
        vin_min = 0.0

    left_speed_error = left_target - left_mean_measured
    right_speed_error = right_target - right_mean_measured
    left_tail_error = left_target - left_tail_measured
    right_tail_error = right_target - right_tail_measured

    has_status_counts = (
        "left_encoder_count" in initial_status
        and "left_encoder_count" in final_status
        and "right_encoder_count" in initial_status
        and "right_encoder_count" in final_status
    )
    status_left_delta = (
        _safe_int(final_status.get("left_encoder_count"))
        - _safe_int(initial_status.get("left_encoder_count"))
        if has_status_counts
        else 0
    )
    status_right_delta = (
        _safe_int(final_status.get("right_encoder_count"))
        - _safe_int(initial_status.get("right_encoder_count"))
        if has_status_counts
        else 0
    )

    left_motion_ok = False
    right_motion_ok = False
    motion_failures: list[str] = []

    # Left wheel verification (left_encoder_sign = +1)
    if expected_left > 1e-4:
        if status_left_delta >= noise_ticks_threshold:
            left_motion_ok = True
        elif status_left_delta <= -noise_ticks_threshold:
            motion_failures.append(
                f"left wheel moved in opposite direction (expected forward >0, got {status_left_delta:+d} ticks)"
            )
        else:
            motion_failures.append(
                f"left wheel did not move (expected forward >0, got {status_left_delta:+d} ticks)"
            )
    elif expected_left < -1e-4:
        if status_left_delta <= -noise_ticks_threshold:
            left_motion_ok = True
        elif status_left_delta >= noise_ticks_threshold:
            motion_failures.append(
                f"left wheel moved in opposite direction (expected reverse <0, got {status_left_delta:+d} ticks)"
            )
        else:
            motion_failures.append(
                f"left wheel did not move (expected reverse <0, got {status_left_delta:+d} ticks)"
            )
    else:
        if abs(status_left_delta) <= noise_ticks_threshold:
            left_motion_ok = True
        else:
            motion_failures.append(
                f"uncommanded left wheel moved (expected stationary, got {status_left_delta:+d} ticks)"
            )

    # Right wheel verification (right_encoder_sign = -1)
    if expected_right > 1e-4:
        if status_right_delta <= -noise_ticks_threshold:
            right_motion_ok = True
        elif status_right_delta >= noise_ticks_threshold:
            motion_failures.append(
                f"right wheel moved in opposite direction (expected forward <0, got {status_right_delta:+d} ticks)"
            )
        else:
            motion_failures.append(
                f"right wheel did not move (expected forward <0, got {status_right_delta:+d} ticks)"
            )
    elif expected_right < -1e-4:
        if status_right_delta >= noise_ticks_threshold:
            right_motion_ok = True
        elif status_right_delta <= -noise_ticks_threshold:
            motion_failures.append(
                f"right wheel moved in opposite direction (expected reverse >0, got {status_right_delta:+d} ticks)"
            )
        else:
            motion_failures.append(
                f"right wheel did not move (expected reverse >0, got {status_right_delta:+d} ticks)"
            )
    else:
        if abs(status_right_delta) <= noise_ticks_threshold:
            right_motion_ok = True
        else:
            motion_failures.append(
                f"uncommanded right wheel moved (expected stationary, got {status_right_delta:+d} ticks)"
            )

    motion_confirmed = (
        (left_motion_ok and right_motion_ok and len(motion_failures) == 0)
        if motion_requested
        else (left_motion_ok and right_motion_ok)
    )

    def _speed_ok(target: float, measured: float) -> bool:
        if abs(target) <= 1e-4:
            return abs(measured) <= speed_min_tolerance
        allowed = max(speed_min_tolerance, abs(target) * speed_tolerance_ratio)
        return abs(target - measured) <= allowed

    if valid_samples == 0:
        speed_tracking_pass = False
    elif motion_requested:
        speed_tracking_pass = (
            _speed_ok(left_target, left_mean_measured)
            and _speed_ok(right_target, right_mean_measured)
        )
    else:
        speed_tracking_pass = (
            _speed_ok(0.0, left_mean_measured)
            and _speed_ok(0.0, right_mean_measured)
        )

    nack_delta = max(
        0,
        _safe_int(final_status.get("nack_total")) - _safe_int(initial_status.get("nack_total")),
    )
    malformed_delta = max(
        0,
        _safe_int(final_status.get("malformed_total"))
        - _safe_int(initial_status.get("malformed_total")),
    )
    post_stop_estop_confirmed = (
        final_status.get("emergency_stop") == "true"
        and final_status.get("firmware_estop") == "true"
        and final_status.get("firmware_estop_confirmed") == "true"
    )
    if post_stop_estop_confirmed and estop_transitions < 1:
        estop_transitions = 1

    fw_fault = final_status.get("firmware_fault", "UNKNOWN")

    failures: list[str] = []
    if not command_stream_pass:
        failures.append("command stream did not complete successfully")
    if motion_requested and valid_samples == 0:
        failures.append("no valid motor telemetry samples received during motion trial")
    if motion_requested and not has_status_counts:
        failures.append("cumulative encoder counts missing from /hardware/status")
    if motion_requested and not motion_confirmed:
        failures.extend(motion_failures)
    if not post_stop_estop_confirmed:
        failures.append(
            f"post-stop ESTOP not confirmed (emergency_stop={final_status.get('emergency_stop')}, "
            f"firmware_estop={final_status.get('firmware_estop')}, "
            f"firmware_estop_confirmed={final_status.get('firmware_estop_confirmed')})"
        )
    if fw_fault != "NONE":
        failures.append(f"firmware fault latched ({fw_fault})")
    if nack_delta > 0:
        failures.append(f"firmware NACK increased by {nack_delta} during trial")
    if malformed_delta > 0:
        failures.append(f"malformed_total increased by {malformed_delta} during trial")

    return {
        "valid_samples": valid_samples,
        "active_samples": len(active_samples),
        "left_target_mps": left_target,
        "right_target_mps": right_target,
        "left_mean_measured_mps": left_mean_measured,
        "right_mean_measured_mps": right_mean_measured,
        "left_tail_measured_mps": left_tail_measured,
        "right_tail_measured_mps": right_tail_measured,
        "left_mean_pwm": left_mean_pwm,
        "right_mean_pwm": right_mean_pwm,
        "left_max_pwm": left_max_pwm,
        "right_max_pwm": right_max_pwm,
        "left_speed_error_mps": left_speed_error,
        "right_speed_error_mps": right_speed_error,
        "left_tail_error_mps": left_tail_error,
        "right_tail_error_mps": right_tail_error,
        "tel_left_delta_ticks": tel_left_delta_sum,
        "tel_right_delta_ticks": tel_right_delta_sum,
        "status_left_delta_ticks": status_left_delta,
        "status_right_delta_ticks": status_right_delta,
        "vin_mean": vin_mean,
        "vin_min": vin_min,
        "nack_delta": nack_delta,
        "nack_total": _safe_int(final_status.get("nack_total")),
        "malformed_delta": malformed_delta,
        "malformed_total": _safe_int(final_status.get("malformed_total")),
        "estop_transitions": estop_transitions,
        "command_stream_pass": bool(command_stream_pass),
        "effective_rate_hz": float(effective_rate_hz),
        "max_vel_gap_ms": float(max_vel_gap_ms),
        "last_vel_to_stop_gap_ms": float(last_vel_to_stop_gap_ms),
        "post_stop_estop_confirmed": bool(post_stop_estop_confirmed),
        "motion_confirmed": bool(motion_confirmed),
        "speed_tracking_pass": bool(speed_tracking_pass),
        "motion_pass": len(failures) == 0,
        "failure_reason": "; ".join(failures),
    }


def format_trial_report(report: dict[str, Any], csv_path: Path | None = None) -> str:
    lines = [
        "=== MOTOR TELEMETRY TRIAL REPORT ===",
        f"valid_telemetry_samples: {report['valid_samples']} (active: {report['active_samples']})",
        (
            f"left_wheel_speed_mps:  target={report['left_target_mps']:+.5f} | "
            f"mean={report['left_mean_measured_mps']:+.5f} | "
            f"tail={report['left_tail_measured_mps']:+.5f} | "
            f"error(target-mean)={report['left_speed_error_mps']:+.5f} | "
            f"tail_error={report['left_tail_error_mps']:+.5f}"
        ),
        (
            f"right_wheel_speed_mps: target={report['right_target_mps']:+.5f} | "
            f"mean={report['right_mean_measured_mps']:+.5f} | "
            f"tail={report['right_tail_measured_mps']:+.5f} | "
            f"error(target-mean)={report['right_speed_error_mps']:+.5f} | "
            f"tail_error={report['right_tail_error_mps']:+.5f}"
        ),
        (
            f"pwm_output:            left_mean={report['left_mean_pwm']:.1f}, "
            f"left_max={report['left_max_pwm']} | "
            f"right_mean={report['right_mean_pwm']:.1f}, "
            f"right_max={report['right_max_pwm']}"
        ),
        (
            f"cumulative_encoder_delta_ticks: left={report['status_left_delta_ticks']:+d}, "
            f"right={report['status_right_delta_ticks']:+d} | "
            f"tel_pid_delta_sample_sum=({report['tel_left_delta_ticks']:+d}, "
            f"{report['tel_right_delta_ticks']:+d})"
        ),
        f"battery_vin_v:         mean={report['vin_mean']:.3f}V | min={report['vin_min']:.3f}V",
        (
            f"comm_and_safety:       nack_delta={report['nack_delta']} (total={report['nack_total']}) | "
            f"malformed_delta={report['malformed_delta']} (total={report['malformed_total']}) | "
            f"estop_events={report['estop_transitions']} | "
            f"post_stop_estop_confirmed={str(report['post_stop_estop_confirmed']).lower()}"
        ),
        (
            f"command_stream:        pass={str(report.get('command_stream_pass', False)).lower()} | "
            f"rate={report.get('effective_rate_hz', 0.0):.1f}Hz | "
            f"max_vel_gap={report.get('max_vel_gap_ms', 0.0):.1f}ms | "
            f"last_to_stop_gap={report.get('last_vel_to_stop_gap_ms', 0.0):.1f}ms"
        ),
        (
            f"trial_evaluation:      command_stream_pass={str(report.get('command_stream_pass', False)).lower()} | "
            f"motion_confirmed={str(report['motion_confirmed']).lower()} | "
            f"speed_tracking_pass={str(report.get('speed_tracking_pass', False)).lower()}"
        ),
        f"motion_pass:           {str(report['motion_pass']).lower()}",
    ]
    if csv_path is not None:
        lines.append(f"csv_path:              {csv_path}")
    if report["failure_reason"]:
        lines.append(f"failure_reason:        {report['failure_reason']}")
    return "\n".join(lines)


def execute_pulse_sequence(
    *,
    publish_estop: Callable[[bool], None],
    publish_twist: Callable[[float, float], None],
    spin_step: Callable[[float], None],
    get_status: Callable[[], dict[str, str]],
    linear_x: float,
    angular_z: float,
    duration_s: float,
    rate_hz: float = 20.0,
    wheel_separation: float = 0.25,
    arm_timeout_s: float = 1.5,
    post_stop_timeout_s: float = 1.5,
    clock: Callable[[], float] = time.monotonic,
    get_subscriber_counts: Callable[[], dict[str, int]] = lambda: {"cmd_vel": 1, "estop": 1},
    cmd_vel_topic: str = DEFAULT_CMD_VEL_TOPIC,
    estop_topic: str = DEFAULT_ESTOP_TOPIC,
    get_telemetry_samples: Callable[[], list[dict[str, Any]]] | None = None,
    get_status_revision: Callable[[], int] | None = None,
    noise_ticks_threshold: int = 4,
    get_status_age: Callable[[], float] | None = None,
    max_status_age_s: float | None = 1.0,
) -> PulseExecutionResult:
    """Run a single-process arm -> 20 Hz Twist -> immediate STOP + ESTOP=1 cycle.

    Guarantees that `publish_twist(0.0, 0.0)` and `publish_estop(True)` are called
    in `finally:` within the same process regardless of outcome or interruption.
    Waits up to `post_stop_timeout_s` for a fresh status confirming both emergency_stop=true
    and firmware_estop=true before returning. When `get_telemetry_samples` is provided,
    verifies encoder/telemetry motion and direction before reporting PASS.
    """
    validate_pulse_parameters(
        linear_x=linear_x,
        angular_z=angular_z,
        duration_s=duration_s,
        rate_hz=rate_hz,
        wheel_separation=wheel_separation,
    )

    period_s = 1.0 / rate_hz
    published_frames = 0
    publish_times: list[float] = []
    initial: dict[str, str] = {}
    stream_ok = False
    stream_summary = ""
    estop_transitions = 0
    prev_estop = True
    pre_stop_rev: int | None = None
    first_stop_time: float | None = None
    armed = False
    arm_attempted = False
    stream_aborted = False
    run_error: str | None = None
    final_status: dict[str, str] = {}
    post_stop_confirmed = False

    try:
        try:
            initial = get_status()
        except (Exception, KeyboardInterrupt) as e_init:
            initial = {}
            run_error = f"failed to read initial status: {e_init}"

        if not run_error:
            if not initial:
                run_error = "no /hardware/status received from amr_hardware"
            elif initial.get("serial_connected") != "true" or initial.get("encoder_online") != "true":
                run_error = (
                    f"hardware not online (serial_connected={initial.get('serial_connected')}, "
                    f"encoder_online={initial.get('encoder_online')})"
                )
            elif (
                initial.get("emergency_stop") != "true"
                or initial.get("firmware_estop") != "true"
                or initial.get("firmware_estop_confirmed") != "true"
            ):
                run_error = (
                    f"initial ESTOP state invalid for arming (emergency_stop={initial.get('emergency_stop')}, "
                    f"firmware_estop={initial.get('firmware_estop')}, "
                    f"firmware_estop_confirmed={initial.get('firmware_estop_confirmed')}); robot must start in confirmed ESTOP"
                )
            else:
                subs_ok, counts = _wait_for_subscribers(
                    get_subscriber_counts=get_subscriber_counts,
                    required_keys=("cmd_vel", "estop"),
                    spin_step=spin_step,
                    timeout_s=min(1.0, arm_timeout_s),
                    clock=clock,
                )
                if not subs_ok:
                    run_error = (
                        f"subscriber check failed before ARM ({cmd_vel_topic}={counts.get('cmd_vel', 0)}, "
                        f"{estop_topic}={counts.get('estop', 0)}; expected 1 subscriber each)"
                    )
                else:
                    fw_fault = initial.get("firmware_fault", "UNKNOWN")
                    if fw_fault == "UNKNOWN":
                        run_error = "firmware_fault is UNKNOWN (unconfirmed by DIAG); refusing to ARM"
                    elif fw_fault not in ("NONE", "STARTUP_ESTOP"):
                        run_error = (
                            f"firmware fault latched ({fw_fault}); inspect robot and run "
                            f"`--ack-fault {fw_fault}` manually while stationary before arming"
                        )

        if run_error is None:
            # Request ESTOP release and wait for HardwareBridgeNode DIAG confirmation
            arm_attempted = True
            pre_arm_rev = None
            if get_status_revision is not None:
                try:
                    pre_arm_rev = get_status_revision()
                except (Exception, KeyboardInterrupt) as e_rev:
                    pre_arm_rev = None
                    run_error = f"pre-arm revision read error: {e_rev}"

            if run_error is None:
                publish_estop(False)
                arm_deadline = clock() + arm_timeout_s
                while clock() < arm_deadline:
                    try:
                        spin_step(0.02)
                    except (Exception, KeyboardInterrupt):
                        pass
                    current = {}
                    try:
                        current = get_status()
                    except (Exception, KeyboardInterrupt):
                        current = {}
                    rev_ok = True
                    if get_status_revision is not None and pre_arm_rev is not None:
                        try:
                            rev_ok = get_status_revision() > pre_arm_rev
                        except (Exception, KeyboardInterrupt):
                            rev_ok = False
                    if (
                        rev_ok
                        and current.get("emergency_stop") == "false"
                        and current.get("firmware_estop") == "false"
                        and current.get("firmware_estop_confirmed") == "true"
                        and current.get("firmware_fault", "NONE") == "NONE"
                    ):
                        armed = True
                        prev_estop = False
                        break
                if not armed:
                    current = {}
                    try:
                        current = get_status()
                    except (Exception, KeyboardInterrupt):
                        current = {}
                    run_error = (
                        "firmware ESTOP release was not confirmed "
                        f"(emergency_stop={current.get('emergency_stop')}, "
                        f"firmware_estop={current.get('firmware_estop')}, "
                        f"firmware_estop_confirmed={current.get('firmware_estop_confirmed')}, "
                        f"firmware_fault={current.get('firmware_fault')}, "
                        f"last_nack_code={current.get('last_nack_code')}, "
                        f"fault_reason={current.get('fault_reason')})"
                    )
            if armed and run_error is None:
                # Stream continuous Twist commands at rate_hz (e.g. 20 Hz, 50 ms interval << 500 ms watchdog)
                start_time = clock()
                next_tick = start_time
                end_time = start_time + duration_s

                def _check_status_safety() -> tuple[bool, str | None]:
                    nonlocal prev_estop, estop_transitions
                    current = {}
                    try:
                        current = get_status()
                    except (Exception, KeyboardInterrupt) as e_st:
                        if isinstance(e_st, KeyboardInterrupt):
                            raise
                        return False, f"hardware status read exception during motion: {e_st}"

                    if not current or not isinstance(current, dict):
                        return False, "hardware status lost or empty during motion; failing closed"

                    if current.get("serial_connected") != "true":
                        return False, f"serial disconnected during motion (serial_connected={current.get('serial_connected')})"

                    if current.get("encoder_online") != "true":
                        return False, f"encoder offline during motion (encoder_online={current.get('encoder_online')})"

                    fw_fault = current.get("firmware_fault", "UNKNOWN")
                    if fw_fault != "NONE":
                        return False, (
                            f"firmware fault occurred during motion: {fw_fault} "
                            f"(fault_reason={current.get('fault_reason')}, last_nack_code={current.get('last_nack_code')})"
                        )

                    now_estop = current.get("emergency_stop") == "true"
                    if now_estop and not prev_estop:
                        estop_transitions += 1
                    prev_estop = now_estop

                    if current.get("emergency_stop") != "false":
                        return False, (
                            "emergency_stop tripped during motion: "
                            f"fault_reason={current.get('fault_reason')} "
                            f"firmware_fault={current.get('firmware_fault')} "
                            f"last_nack_code={current.get('last_nack_code')}"
                        )

                    if current.get("firmware_estop") != "false":
                        return False, (
                            f"firmware ESTOP active during motion (firmware_estop={current.get('firmware_estop')}, "
                            f"firmware_fault={current.get('firmware_fault')})"
                        )

                    if get_status_age is not None and max_status_age_s is not None:
                        try:
                            age = float(get_status_age())
                            if age > max_status_age_s:
                                return False, (
                                    f"hardware status stale ({age:.2f}s > {max_status_age_s:.2f}s); "
                                    "communication lost during motion"
                                )
                        except (Exception, KeyboardInterrupt) as e_age:
                            if isinstance(e_age, KeyboardInterrupt):
                                raise
                            return False, f"failed to check status age during motion: {e_age}"

                    return True, None

                while True:
                    now = clock()
                    if now + 1e-9 >= end_time:
                        break

                    # 1. PRE-VELOCITY CHECKS: verify status and freshness BEFORE publishing VEL
                    status_ok, status_err = _check_status_safety()
                    if not status_ok:
                        stream_aborted = True
                        run_error = status_err
                        break

                    t_pub = clock()
                    # Check gap since last velocity command BEFORE sending next command
                    if publish_times:
                        gap_since_last_vel = t_pub - publish_times[-1]
                        if gap_since_last_vel > MAX_STREAM_INTERVAL_S:
                            stream_aborted = True
                            run_error = (
                                f"command stream gap {gap_since_last_vel * 1000:.1f}ms between frames "
                                f"exceeded safe threshold {MAX_STREAM_INTERVAL_S * 1000:.0f}ms (500ms watchdog risk); aborting stream"
                            )
                            break
                    publish_twist(linear_x, angular_z)
                    publish_times.append(t_pub)
                    published_frames += 1
                    next_tick += period_s
                    remaining = max(0.0, min(next_tick - clock(), end_time - clock()))
                    spin_step(remaining)

                    # 2. POST-SPIN CHECKS: re-verify status and freshness after spin_step()
                    status_ok, status_err = _check_status_safety()
                    if not status_ok:
                        stream_aborted = True
                        run_error = status_err
                        break
    except (Exception, KeyboardInterrupt) as exc:
        stream_aborted = True
        exc_str = str(exc).strip()
        exc_name = type(exc).__name__
        if isinstance(exc, KeyboardInterrupt):
            exc_msg = "KeyboardInterrupt: operation interrupted by user (Ctrl+C)"
        else:
            exc_msg = f"{exc_name}: {exc_str}" if exc_str else exc_name
        if run_error is None:
            run_error = f"interrupted/exception: {exc_msg}"
        else:
            run_error = f"{run_error}; exception: {exc_msg}"
    finally:
        # Capture status revision before emitting stop/estop commands, guarded against exceptions.
        # Capturing before publish_estop(True) ensures synchronous mock/firmware status revision
        # increments will be strictly greater than pre_stop_rev during post-stop verification.
        try:
            if get_status_revision is not None:
                pre_stop_rev = get_status_revision()
        except (Exception, KeyboardInterrupt) as e_rev:
            pre_stop_rev = None
            rev_err_msg = f"status revision read error in cleanup: {e_rev}"
            if run_error is None:
                run_error = rev_err_msg
            else:
                run_error = f"{run_error}; {rev_err_msg}"

        # 1. TOP PRIORITY: Immediate in-process zero-velocity STOP followed by ESTOP=1 latch.
        # Send STOP and ESTOP with independent exception guards so nothing prevents command emission.
        for _ in range(3):
            try:
                t_stop = clock()
                publish_twist(0.0, 0.0)
                if first_stop_time is None:
                    first_stop_time = t_stop
            except (Exception, KeyboardInterrupt) as e_tw:
                if run_error is None:
                    run_error = f"stop publish error: {e_tw}"
                else:
                    run_error = f"{run_error}; stop publish error: {e_tw}"
            try:
                publish_estop(True)
            except (Exception, KeyboardInterrupt) as e_es:
                if run_error is None:
                    run_error = f"estop publish error: {e_es}"
                else:
                    run_error = f"{run_error}; estop publish error: {e_es}"
            try:
                spin_step(0.02)
            except (Exception, KeyboardInterrupt):
                pass

    # Post-stop ESTOP confirmation: if ARM was attempted or achieved, waiting is MANDATORY
    if arm_attempted or armed:
        post_stop_deadline = clock() + post_stop_timeout_s
        final_status = {}
        try:
            final_status = get_status()
        except (Exception, KeyboardInterrupt) as e_st:
            final_status = {}
            if run_error is None:
                run_error = f"post-stop status read error: {e_st}"
            else:
                run_error = f"{run_error}; post-stop status read error: {e_st}"

        while clock() < post_stop_deadline:
            try:
                spin_step(0.02)
            except (Exception, KeyboardInterrupt):
                pass
            cur_st = {}
            try:
                cur_st = get_status()
            except (Exception, KeyboardInterrupt):
                cur_st = {}
            if cur_st:
                final_status = cur_st

            rev_ok = False
            if get_status_revision is not None and pre_stop_rev is not None:
                try:
                    rev_ok = get_status_revision() > pre_stop_rev
                except (Exception, KeyboardInterrupt):
                    rev_ok = False
            elif get_status_revision is None:
                rev_ok = True
            else:
                rev_ok = False

            if (
                rev_ok
                and final_status.get("emergency_stop") == "true"
                and final_status.get("firmware_estop") == "true"
                and final_status.get("firmware_estop_confirmed") == "true"
            ):
                post_stop_confirmed = True
                break

        if final_status.get("emergency_stop") == "true" and not prev_estop:
            estop_transitions += 1
            prev_estop = True

        if not post_stop_confirmed:
            estop_timeout_msg = (
                f"post-stop ESTOP not confirmed within {post_stop_timeout_s:.1f}s "
                f"(emergency_stop={final_status.get('emergency_stop')}, "
                f"firmware_estop={final_status.get('firmware_estop')}, "
                f"firmware_estop_confirmed={final_status.get('firmware_estop_confirmed')})"
            )
            if run_error is not None:
                run_error = f"{run_error}; {estop_timeout_msg}"
            else:
                run_error = estop_timeout_msg
    else:
        try:
            final_status = get_status()
        except (Exception, KeyboardInterrupt):
            final_status = {}

    intervals = [
        publish_times[i] - publish_times[i - 1]
        for i in range(1, len(publish_times))
    ]
    max_vel_gap_s = max(intervals) if intervals else 0.0
    max_vel_gap_ms = max_vel_gap_s * 1000.0

    last_vel_to_stop_gap_s = (
        (first_stop_time - publish_times[-1])
        if (publish_times and first_stop_time is not None)
        else 0.0
    )
    last_vel_to_stop_gap_ms = last_vel_to_stop_gap_s * 1000.0

    all_command_gaps = list(intervals)
    if publish_times and first_stop_time is not None:
        all_command_gaps.append(last_vel_to_stop_gap_s)
    max_command_gap_s = max(all_command_gaps) if all_command_gaps else 0.0
    max_command_gap_ms = max_command_gap_s * 1000.0

    expected_frames = int(math.floor(duration_s * rate_hz))
    effective_rate_hz = (
        (published_frames / duration_s) if duration_s > 0 else 0.0
    )

    timing_errors: list[str] = []
    if max_vel_gap_s > MAX_STREAM_INTERVAL_S:
        timing_errors.append(
            f"max inter-frame gap {max_vel_gap_ms:.1f}ms exceeds safety margin "
            f"{MAX_STREAM_INTERVAL_S * 1000:.0f}ms (500ms watchdog risk)"
        )
    if last_vel_to_stop_gap_s > MAX_STREAM_INTERVAL_S:
        timing_errors.append(
            f"gap from last velocity command to STOP ({last_vel_to_stop_gap_ms:.1f}ms) "
            f"exceeds safety margin {MAX_STREAM_INTERVAL_S * 1000:.0f}ms (500ms watchdog risk)"
        )
    min_frames = int(math.ceil(expected_frames * MIN_STREAM_FRAMES_RATIO))
    if armed and published_frames < min_frames:
        timing_errors.append(
            f"published {published_frames}/{expected_frames} frames below "
            f"{MIN_STREAM_FRAMES_RATIO * 100:.0f}% threshold"
        )
    min_rate = rate_hz * MIN_STREAM_RATE_RATIO
    if armed and effective_rate_hz < min_rate:
        timing_errors.append(
            f"effective rate {effective_rate_hz:.1f} Hz below "
            f"{MIN_STREAM_RATE_RATIO * 100:.0f}% of target {rate_hz:.1f} Hz"
        )

    command_stream_pass = bool(armed and not timing_errors and not stream_aborted)
    stream_ok = bool(command_stream_pass and run_error is None)

    stream_summary = (
        f"completed {published_frames} frames "
        f"(effective {effective_rate_hz:.1f} Hz, target {rate_hz:.1f} Hz, "
        f"max_vel_gap={max_vel_gap_ms:.1f}ms, last_to_stop_gap={last_vel_to_stop_gap_ms:.1f}ms)"
    )
    if timing_errors:
        timing_msg = f"command stream timing failed ({'; '.join(timing_errors)})"
        if run_error is None:
            run_error = timing_msg
        else:
            run_error = f"{run_error}; {timing_msg}"

    if run_error is not None:
        summary_msg = f"{stream_summary}; {run_error}" if stream_summary else run_error
        return PulseExecutionResult(
            False,
            summary_msg,
            published_frames,
            command_stream_pass=command_stream_pass,
            effective_rate_hz=effective_rate_hz,
            max_vel_gap_ms=max_vel_gap_ms,
            last_vel_to_stop_gap_ms=last_vel_to_stop_gap_ms,
            max_command_gap_ms=max_command_gap_ms,
        )

    motion_pass = True
    if get_telemetry_samples is not None and command_stream_pass:
        report = build_trial_report(
            samples=get_telemetry_samples(),
            initial_status=initial,
            final_status=final_status,
            commanded_linear_x=linear_x,
            commanded_angular_z=angular_z,
            wheel_separation=wheel_separation,
            estop_transitions=estop_transitions,
            noise_ticks_threshold=noise_ticks_threshold,
            command_stream_pass=command_stream_pass,
            effective_rate_hz=effective_rate_hz,
            max_vel_gap_ms=max_vel_gap_ms,
            last_vel_to_stop_gap_ms=last_vel_to_stop_gap_ms,
        )
        if not report["motion_pass"]:
            motion_pass = False
            return PulseExecutionResult(
                False,
                f"{stream_summary}; {report['failure_reason']}",
                published_frames,
                command_stream_pass=command_stream_pass,
                effective_rate_hz=effective_rate_hz,
                max_vel_gap_ms=max_vel_gap_ms,
                last_vel_to_stop_gap_ms=last_vel_to_stop_gap_ms,
                max_command_gap_ms=max_command_gap_ms,
            )

    return PulseExecutionResult(
        stream_ok and motion_pass,
        stream_summary,
        published_frames,
        command_stream_pass=command_stream_pass,
        effective_rate_hz=effective_rate_hz,
        max_vel_gap_ms=max_vel_gap_ms,
        last_vel_to_stop_gap_ms=last_vel_to_stop_gap_ms,
        max_command_gap_ms=max_command_gap_ms,
    )


def execute_manual_fault_ack(
    *,
    publish_estop: Callable[[bool], None],
    publish_twist: Callable[[float, float], None],
    publish_fault_ack: Callable[[str], None],
    spin_step: Callable[[float], None],
    get_status: Callable[[], dict[str, str]],
    get_odom_speed: Callable[[], tuple[float, float]],
    fault_name: str,
    timeout_s: float = 2.0,
    clock: Callable[[], float] = time.monotonic,
    get_subscriber_counts: Callable[[], dict[str, int]] = lambda: {
        "cmd_vel": 1,
        "estop": 1,
        "ack_fault": 1,
    },
    estop_topic: str = DEFAULT_ESTOP_TOPIC,
    ack_fault_topic: str = DEFAULT_ACK_FAULT_TOPIC,
) -> tuple[bool, str]:
    """Manually acknowledge a recoverable fault when stopped and stationary."""
    token = (fault_name or "").strip()
    if token not in RECOVERABLE_FAULTS:
        return False, f"unsupported fault '{token}'; allowed: {', '.join(RECOVERABLE_FAULTS)}"

    subs_ok, counts = _wait_for_subscribers(
        get_subscriber_counts=get_subscriber_counts,
        required_keys=("estop", "ack_fault"),
        spin_step=spin_step,
        timeout_s=min(1.0, timeout_s),
        clock=clock,
    )
    if not subs_ok:
        return (
            False,
            f"subscriber check failed before FAULT_ACK ({estop_topic}={counts.get('estop', 0)}, "
            f"{ack_fault_topic}={counts.get('ack_fault', 0)}; expected 1 subscriber each)",
        )

    # Ensure STOP and ESTOP=1 are asserted first
    publish_twist(0.0, 0.0)
    publish_estop(True)
    spin_step(0.05)

    status = get_status()
    if not status:
        return False, "no /hardware/status received from amr_hardware"
    if status.get("serial_connected") != "true" or status.get("encoder_online") != "true":
        return False, "cannot acknowledge fault: serial or encoder is offline"
    if status.get("emergency_stop") != "true":
        return False, "cannot acknowledge fault: emergency_stop is not active"

    lin_speed, ang_speed = get_odom_speed()
    if abs(lin_speed) > 1e-3 or abs(ang_speed) > 1e-3:
        return (
            False,
            f"cannot acknowledge fault while robot is moving "
            f"(linear={lin_speed:.4f} m/s, angular={ang_speed:.4f} rad/s)",
        )

    publish_fault_ack(token)
    deadline = clock() + timeout_s
    while clock() < deadline:
        spin_step(0.05)
        current = get_status()
        if (
            current.get("firmware_fault") == "NONE"
            and current.get("emergency_stop") == "true"
            and "acknowledged" in current.get("fault_reason", "")
        ):
            return (
                True,
                f"fault {token} acknowledged; firmware_fault=NONE, emergency_stop=true (ESTOP=1)",
            )
    current = get_status()
    return (
        False,
        f"FAULT_ACK not confirmed within {timeout_s:.1f}s "
        f"(firmware_fault={current.get('firmware_fault')}, "
        f"last_nack_code={current.get('last_nack_code')}, "
        f"fault_reason={current.get('fault_reason')})",
    )


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Single-process 20 Hz ROS2 motor pulse, telemetry CSV logger, and "
            "manual fault recovery tool for amr_hardware."
        )
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--status",
        action="store_true",
        help="Read and print current /hardware/status and /odom without sending commands.",
    )
    mode.add_argument(
        "--ack-fault",
        metavar="FAULT",
        choices=RECOVERABLE_FAULTS,
        help="Manually acknowledge CMD_TIMEOUT_500MS or PROFILE_NOT_STARTED while stopped.",
    )
    mode.add_argument(
        "--linear",
        type=float,
        help="Target linear.x velocity in m/s (e.g. 0.08 or -0.08) for a bounded 20 Hz pulse.",
    )
    parser.add_argument(
        "--angular",
        type=float,
        default=0.0,
        help="Target angular.z velocity in rad/s (default: 0.0).",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=1.5,
        help="Pulse duration in seconds (0 < duration <= 5.0, default: 1.5).",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="Continuous publish rate in Hz (default: 20.0 Hz = 50 ms period).",
    )
    parser.add_argument(
        "--wheel-separation",
        type=float,
        default=0.25,
        help="Wheel separation / track width in meters (default: 0.25).",
    )
    parser.add_argument(
        "--wait-status",
        type=float,
        default=3.0,
        help="Seconds to wait for initial /hardware/status message (default: 3.0).",
    )
    parser.add_argument(
        "--max-status-age",
        type=float,
        default=1.0,
        help="Maximum allowed age of /hardware/status in seconds before aborting (default: 1.0s, matching 2x the 0.5s DiagnosticArray cycle).",
    )
    parser.add_argument(
        "--csv",
        default=None,
        help="Optional output CSV path to record 5 Hz motor telemetry samples.",
    )
    parser.add_argument(
        "--isolated",
        action="store_true",
        help=(
            f"Use isolated Pi 5 test topics ({ISOLATED_CMD_VEL_TOPIC}, "
            f"{ISOLATED_ESTOP_TOPIC}) unless overridden."
        ),
    )
    parser.add_argument(
        "--cmd-vel-topic",
        default=None,
        help=f"Twist topic to publish (default: {DEFAULT_CMD_VEL_TOPIC}, or {ISOLATED_CMD_VEL_TOPIC} with --isolated).",
    )
    parser.add_argument(
        "--estop-topic",
        default=None,
        help=f"Emergency stop Bool topic (default: {DEFAULT_ESTOP_TOPIC}, or {ISOLATED_ESTOP_TOPIC} with --isolated).",
    )
    parser.add_argument(
        "--ack-fault-topic",
        default=DEFAULT_ACK_FAULT_TOPIC,
        help=f"Manual fault acknowledgment String topic (default: {DEFAULT_ACK_FAULT_TOPIC}).",
    )
    parser.add_argument(
        "--status-topic",
        default=DEFAULT_STATUS_TOPIC,
        help=f"Hardware status DiagnosticArray topic (default: {DEFAULT_STATUS_TOPIC}).",
    )
    parser.add_argument(
        "--odom-topic",
        default=DEFAULT_ODOM_TOPIC,
        help=f"Odometry topic (default: {DEFAULT_ODOM_TOPIC}).",
    )
    parser.add_argument(
        "--telemetry-topic",
        default=DEFAULT_TELEMETRY_TOPIC,
        help=f"Motor telemetry String JSON topic (default: {DEFAULT_TELEMETRY_TOPIC}).",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    topics = resolve_topics(args)

    if not (args.status or args.ack_fault):
        if args.linear is None:
            print(
                "ERROR: --linear velocity is required for motor pulse test (or specify --status / --ack-fault)",
                file=sys.stderr,
            )
            return 2
        try:
            if not math.isfinite(args.wait_status) or args.wait_status <= 0.0:
                raise ValueError(
                    f"wait_status ({args.wait_status}) must be positive and finite"
                )
            validate_pulse_parameters(
                linear_x=args.linear,
                angular_z=args.angular,
                duration_s=args.duration,
                rate_hz=args.rate,
                wheel_separation=args.wheel_separation,
                max_status_age_s=args.max_status_age,
            )
        except ValueError as err:
            print(f"ERROR: Invalid parameter: {err}", file=sys.stderr)
            return 2

    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    import rclpy
    from std_msgs.msg import Bool, String

    rclpy.init()
    node = rclpy.create_node("amr_motor_pulse_test")
    latest_status: dict[str, str] = {}
    status_revision = 0
    latest_status_time = time.monotonic()
    latest_odom_speed: tuple[float, float] = (0.0, 0.0)
    telemetry_samples: list[dict[str, Any]] = []
    recording_telemetry = False
    odom_count = 0
    first_odom_x: float | None = None
    last_odom_x: float | None = None

    def _on_status(msg: DiagnosticArray):
        nonlocal latest_status, status_revision, latest_status_time
        parsed = parse_diagnostic_values(msg)
        if parsed:
            latest_status = parsed
            status_revision += 1
            latest_status_time = time.monotonic()

    def _on_odom(msg: Odometry):
        nonlocal latest_odom_speed, odom_count, first_odom_x, last_odom_x
        latest_odom_speed = (
            float(msg.twist.twist.linear.x),
            float(msg.twist.twist.angular.z),
        )
        x = float(msg.pose.pose.position.x)
        if first_odom_x is None:
            first_odom_x = x
        last_odom_x = x
        odom_count += 1

    def _on_telemetry(msg: String):
        if not recording_telemetry:
            return
        parsed = parse_motor_telemetry_message(msg)
        if parsed is not None:
            telemetry_samples.append(parsed)

    cmd_pub = node.create_publisher(Twist, topics["cmd_vel"], 10)
    estop_pub = node.create_publisher(Bool, topics["estop"], 10)
    ack_pub = node.create_publisher(String, topics["ack_fault"], 10)
    node.create_subscription(DiagnosticArray, topics["status"], _on_status, 10)
    node.create_subscription(Odometry, topics["odom"], _on_odom, 20)
    node.create_subscription(String, topics["telemetry"], _on_telemetry, 20)

    def get_subscriber_counts() -> dict[str, int]:
        return {
            "cmd_vel": int(cmd_pub.get_subscription_count()),
            "estop": int(estop_pub.get_subscription_count()),
            "ack_fault": int(ack_pub.get_subscription_count()),
        }

    def spin_step(duration_s: float):
        end = time.monotonic() + max(0.0, duration_s)
        while True:
            remaining = end - time.monotonic()
            if remaining <= 0.0:
                rclpy.spin_once(node, timeout_sec=0.0)
                break
            rclpy.spin_once(node, timeout_sec=min(0.02, remaining))

    def publish_estop(active: bool):
        msg = Bool()
        msg.data = bool(active)
        estop_pub.publish(msg)

    def publish_twist(lin: float, ang: float):
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        cmd_pub.publish(msg)

    def publish_fault_ack(token: str):
        msg = String()
        msg.data = str(token)
        ack_pub.publish(msg)

    requires_safety_stop = False
    try:
        deadline = time.monotonic() + args.wait_status
        while time.monotonic() < deadline and not latest_status:
            spin_step(0.05)
        if not latest_status:
            print(f"ERROR: Timed out waiting for {topics['status']}", file=sys.stderr)
            return 2

        if args.status:
            keys = (
                "serial_connected",
                "encoder_online",
                "emergency_stop",
                "firmware_estop",
                "firmware_estop_confirmed",
                "firmware_fault",
                "nack_total",
                "last_nack_seq",
                "last_nack_code",
                "malformed_total",
                "startup_rejected_total",
                "tel_samples_total",
                "tel_stale_total",
                "tel_timeout_total",
                "left_encoder_count",
                "right_encoder_count",
                "fault_reason",
            )
            for k in keys:
                if k in latest_status:
                    print(f"{k}={latest_status[k]}")
            return 0

        if args.ack_fault:
            ok, summary = execute_manual_fault_ack(
                publish_estop=publish_estop,
                publish_twist=publish_twist,
                publish_fault_ack=publish_fault_ack,
                spin_step=spin_step,
                get_status=lambda: dict(latest_status),
                get_odom_speed=lambda: latest_odom_speed,
                fault_name=args.ack_fault,
                get_subscriber_counts=get_subscriber_counts,
                estop_topic=topics["estop"],
                ack_fault_topic=topics["ack_fault"],
            )
            stream = sys.stdout if ok else sys.stderr
            print(f"{'PASS' if ok else 'FAIL'}: {summary}", file=stream)
            return 0 if ok else 1

        # Motor trial mode: robot can ARM and move motors -> activate process safety net
        requires_safety_stop = True
        initial_status_snapshot = dict(latest_status)
        telemetry_samples.clear()
        recording_telemetry = True
        first_odom_x = last_odom_x
        pulse_res = execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(latest_status),
            linear_x=args.linear,
            angular_z=args.angular,
            duration_s=args.duration,
            rate_hz=args.rate,
            wheel_separation=args.wheel_separation,
            get_subscriber_counts=get_subscriber_counts,
            cmd_vel_topic=topics["cmd_vel"],
            estop_topic=topics["estop"],
            get_telemetry_samples=lambda: list(telemetry_samples),
            get_status_revision=lambda: status_revision,
            get_status_age=lambda: (time.monotonic() - latest_status_time),
            max_status_age_s=args.max_status_age,
        )
        ok, summary, frames = pulse_res
        stream_pass = getattr(pulse_res, "command_stream_pass", ok)
        # Wait briefly for final /hardware/status and final TEL sample after STOP + ESTOP=1
        spin_step(0.25)
        recording_telemetry = False
        final_status_snapshot = dict(latest_status)

        report = build_trial_report(
            samples=list(telemetry_samples),
            initial_status=initial_status_snapshot,
            final_status=final_status_snapshot,
            commanded_linear_x=args.linear,
            commanded_angular_z=args.angular,
            wheel_separation=args.wheel_separation,
            command_stream_pass=stream_pass,
            effective_rate_hz=getattr(pulse_res, "effective_rate_hz", 0.0),
            max_vel_gap_ms=getattr(pulse_res, "max_vel_gap_ms", 0.0),
            last_vel_to_stop_gap_ms=getattr(pulse_res, "last_vel_to_stop_gap_ms", 0.0),
        )
        if not report["motion_pass"] or not stream_pass:
            ok = False

        written_csv: Path | None = None
        if args.csv:
            written_csv = write_telemetry_csv(args.csv, telemetry_samples)

        dx = (
            (last_odom_x - first_odom_x)
            if (first_odom_x is not None and last_odom_x is not None)
            else 0.0
        )
        stream = sys.stdout if ok else sys.stderr
        print(format_trial_report(report, written_csv), file=stream)
        print(
            f"{'PASS' if ok else 'FAIL'}: {summary} | "
            f"delta_x={dx:+.4f}m | "
            f"emergency_stop={final_status_snapshot.get('emergency_stop')} | "
            f"firmware_estop={final_status_snapshot.get('firmware_estop')} | "
            f"firmware_fault={final_status_snapshot.get('firmware_fault')} | "
            f"nack_total={final_status_snapshot.get('nack_total')} | "
            f"malformed_total={final_status_snapshot.get('malformed_total')}",
            file=stream,
        )
        return 0 if ok else 1
    except KeyboardInterrupt:
        print("\nInterrupted by user (Ctrl+C). STOP and ESTOP asserted.", file=sys.stderr)
        return 130
    except Exception as exc:
        print(f"ERROR: Unhandled exception during motor pulse execution: {exc}", file=sys.stderr)
        return 1
    finally:
        # Ultimate process-level safety net for motor trial mode:
        # Ensure STOP (0, 0) and ESTOP=1 are published before destroying the node
        # if motor trial was initiated (never published for --status read-only mode).
        if requires_safety_stop:
            try:
                publish_twist(0.0, 0.0)
            except Exception:
                pass
            try:
                publish_estop(True)
            except Exception:
                pass
            try:
                spin_step(0.02)
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
