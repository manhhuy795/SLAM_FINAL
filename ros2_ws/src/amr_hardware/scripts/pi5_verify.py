#!/usr/bin/env python3
"""Read-only 300-second CH343 and ROS telemetry checks for Raspberry Pi 5."""

import argparse
import base64
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_hardware.protocol import LineBuffer, parse_encoder_packet  # noqa: E402


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def raw_metrics(result, duration):
    valid = result.get("valid", 0)
    missing = result.get("sequence_missing", 0)
    malformed = result.get("malformed", 0)
    total_expected = valid + missing
    total_lines = valid + malformed
    return {
        "valid_rate_hz": (valid / duration) if duration > 0 else 0.0,
        "packet_loss_rate": (missing / total_expected) if total_expected > 0 else 0.0,
        "malformed_rate": (malformed / total_lines) if total_lines > 0 else 0.0,
    }


def raw_failures(result, duration, profile="reliability"):
    if profile not in ("smoke", "reliability"):
        raise ValueError(f"unsupported profile: {profile!r}")
    if profile == "reliability":
        checks = {
            "valid rate below 19.5 Hz": result["valid"] < duration * 19.5,
            "malformed ENC after sync": result["malformed"] != 0,
            "missing sequence": result["sequence_missing"] != 0,
            "duplicate/out-of-order sequence": result["duplicate"] != 0,
            "ESP32 boot changed": result["boot_change"] != 0,
            "MCU timestamp invalid": result["mcu_timestamp_invalid"] != 0,
            "host gap >= 0.5 s": result["max_host_gap_ms"] >= 500,
            "MCU period not approximately 50 ms": not 45 <= result["median_mcu_period_ms"] <= 55,
        }
        return [name for name, failed in checks.items() if failed]

    metrics = raw_metrics(result, duration)
    dup_limit = max(2, int(duration * 0.1))
    checks = {
        "valid rate below 15.0 Hz": result["valid"] < duration * 15.0,
        "excessive malformed ENC rate (> 2%)": metrics["malformed_rate"] > 0.02,
        "excessive packet loss rate (> 5%)": metrics["packet_loss_rate"] > 0.05,
        "excessive duplicate/out-of-order sequence": result["duplicate"] > dup_limit,
        "ESP32 boot changed": result["boot_change"] != 0,
        "MCU timestamp invalid": result["mcu_timestamp_invalid"] != 0,
        "host gap >= 0.5 s": result["max_host_gap_ms"] >= 500,
        "MCU period severely out of range (not 35..65 ms)": not 35 <= result["median_mcu_period_ms"] <= 65,
    }
    return [name for name, failed in checks.items() if failed]


def raw_warnings(result, duration, profile="reliability"):
    if profile not in ("smoke", "reliability"):
        raise ValueError(f"unsupported profile: {profile!r}")
    metrics = raw_metrics(result, duration)
    dup_limit = max(2, int(duration * 0.1))
    checks = {
        "elevated host gap (>= 250 ms)": 250 <= result["max_host_gap_ms"] < 500,
    }
    if profile == "smoke":
        period = result["median_mcu_period_ms"]
        checks.update({
            "minor rate jitter (15.0..19.5 Hz)": duration * 15.0 <= result["valid"] < duration * 19.5,
            "minor malformed ENC after sync (<= 2%)": result["malformed"] > 0 and metrics["malformed_rate"] <= 0.02,
            "minor missing sequence (<= 5% loss)": result["sequence_missing"] > 0 and metrics["packet_loss_rate"] <= 0.05,
            "minor duplicate/out-of-order sequence": 0 < result["duplicate"] <= dup_limit,
            "minor MCU period jitter (outside 45..55 ms)": (35 <= period < 45) or (55 < period <= 65),
        })
    return [name for name, warned in checks.items() if warned]


def evaluate_raw(result, duration, profile="reliability", error=None):
    result["profile"] = profile
    result["metrics"] = raw_metrics(result, duration)
    result["warnings"] = raw_warnings(result, duration, profile=profile)
    result["failures"] = ([error] if error else []) + raw_failures(
        result, duration, profile=profile
    )
    result["pass"] = not result["failures"]
    result["status"] = (
        "FAIL" if result["failures"] else ("WARN" if result["warnings"] else "PASS")
    )
    return result


def run_raw(args):
    import serial

    args.output.mkdir(parents=True, exist_ok=True)
    result = dict(valid=0, startup_rejected=0, malformed=0, sequence_missing=0,
                  duplicate=0, boot_change=0, mcu_timestamp_invalid=0,
                  max_host_gap_ms=0.0, median_mcu_period_ms=0.0)
    sync_streak = 0
    sync_previous = previous = None
    periods = []
    synchronized_at = None
    error = None
    lines = LineBuffer()
    try:
        with serial.Serial(args.serial, 115200, timeout=0.05, exclusive=True) as port, \
                (args.output / "raw.bin").open("wb") as raw, \
                (args.output / "chunks.jsonl").open("w", encoding="utf-8") as chunks, \
                (args.output / "frames.jsonl").open("w", encoding="utf-8") as frames:
            opened_at = time.monotonic_ns()
            while True:
                if synchronized_at is None and time.monotonic_ns() - opened_at > 5_000_000_000:
                    error = "no valid 3-frame ENC synchronization within 5 s"
                    break
                if synchronized_at is not None and time.monotonic_ns() - synchronized_at >= args.duration * 1e9:
                    break
                data = port.read(256)  # No Serial.write in this check.
                received_ns = time.monotonic_ns()
                if not data:
                    continue
                raw.write(data)
                chunks.write(json.dumps({"host_ns": received_ns,
                                         "bytes_b64": base64.b64encode(data).decode("ascii")}) + "\n")
                for line in lines.feed(data):
                    try:
                        if line is None:
                            raise ValueError("line exceeds 128 bytes")
                        packet = parse_encoder_packet(line.decode("ascii"))
                    except (UnicodeError, ValueError) as exc:
                        key = "startup_rejected" if synchronized_at is None else "malformed"
                        result[key] += 1
                        frames.write(json.dumps({"host_ns": received_ns, "stage": key,
                                                 "error": str(exc),
                                                 "bytes_b64": base64.b64encode(line or b"").decode("ascii")}) + "\n")
                        if synchronized_at is None:
                            sync_streak, sync_previous = 0, None
                            if result[key] >= 16:
                                error = "too many rejected startup lines"
                                break
                        continue
                    if synchronized_at is None:
                        seq_step = ((packet.sequence - sync_previous.sequence) & 0xFFFFFFFF) if sync_previous else 0
                        ms_step = ((packet.timestamp_ms - sync_previous.timestamp_ms) & 0xFFFFFFFF) if sync_previous else 0
                        sync_streak = sync_streak + 1 if (sync_previous and packet.boot_id == sync_previous.boot_id
                                                         and seq_step == 1 and 0 < ms_step < 0x80000000) else 1
                        sync_previous = packet
                        if sync_streak < 3:
                            continue
                        synchronized_at = received_ns
                    if previous is not None:
                        if packet.boot_id != previous[0].boot_id:
                            result["boot_change"] += 1
                        else:
                            seq_step = (packet.sequence - previous[0].sequence) & 0xFFFFFFFF
                            ms_step = (packet.timestamp_ms - previous[0].timestamp_ms) & 0xFFFFFFFF
                            if 0 < seq_step < 0x80000000:
                                result["sequence_missing"] += seq_step - 1
                            else:
                                result["duplicate"] += 1
                            if 0 < ms_step < 0x80000000:
                                periods.append(ms_step)
                            else:
                                result["mcu_timestamp_invalid"] += 1
                            result["max_host_gap_ms"] = max(
                                result["max_host_gap_ms"], (received_ns - previous[1]) / 1e6)
                    previous = packet, received_ns
                    result["valid"] += 1
                    frames.write(json.dumps({"host_ns": received_ns, "boot_id": packet.boot_id,
                                             "sequence": packet.sequence, "timestamp_ms": packet.timestamp_ms,
                                             "left_count": packet.left_count, "right_count": packet.right_count}) + "\n")
                if error:
                    break
    except (OSError, serial.SerialException) as exc:
        error = str(exc)
    if previous is not None:
        result["max_host_gap_ms"] = max(
            result["max_host_gap_ms"], (time.monotonic_ns() - previous[1]) / 1e6)
    result["median_mcu_period_ms"] = statistics.median(periods) if periods else 0.0
    result["measured_seconds"] = ((time.monotonic_ns() - synchronized_at) / 1e9) if synchronized_at else 0.0
    result["serial_device"] = args.serial
    result["error"] = error
    profile = getattr(args, "profile", "reliability") or "reliability"
    evaluate_raw(result, args.duration, profile=profile, error=error)
    write_json(args.output / "summary.json", result)
    print(json.dumps(result, indent=2))
    return 0 if result["pass"] else 1


ISOLATED_CMD_VEL_TOPIC = "/pi5_test_no_cmd_vel"
ISOLATED_ESTOP_TOPIC = "/pi5_test_no_estop_clear"
MONITORED_CONTROL_TOPICS = (
    "/cmd_vel",
    "/hardware/emergency_stop",
    ISOLATED_CMD_VEL_TOPIC,
    ISOLATED_ESTOP_TOPIC,
    "/pi5_isolated_cmd_vel",
    "/pi5_isolated_estop",
)


def inspect_control_publishers(count_publishers, get_subscriptions_info=None):
    connected_max = 0
    unconnected_max = 0
    for topic in MONITORED_CONTROL_TOPICS:
        pub_count = count_publishers(topic)
        if pub_count <= 0:
            continue
        is_connected = True
        if get_subscriptions_info is not None:
            subs = get_subscriptions_info(topic) or []
            is_connected = any(
                getattr(info, "node_name", None) == "amr_hardware" for info in subs
            )
        if is_connected:
            connected_max = max(connected_max, pub_count)
        else:
            unconnected_max = max(unconnected_max, pub_count)
    return connected_max, unconnected_max


def max_control_publishers(count_publishers, current_max=0, get_subscriptions_info=None):
    connected, _ = inspect_control_publishers(count_publishers, get_subscriptions_info)
    return max(current_max, connected)


def classify_status_fault(result):
    first = result.get("first_status") or {}
    last = result.get("last_status") or {}
    last_fault_time = last.get("last_fault_time", "none")
    first_fault_time = first.get("last_fault_time", "none")

    currently_healthy = (
        last.get("serial_connected", "true") == "true"
        and last.get("encoder_online", "true") == "true"
        and not last.get("serial_error", "")
        and int(last.get("malformed_consecutive", 0)) == 0
    )
    if not currently_healthy:
        return "active"
    if last_fault_time == "none":
        return "none"
    if first and first_fault_time == last_fault_time:
        return "historical_recovered"
    return "active"


def ros_metrics(result, duration):
    odom_count = result.get("odom_count", 0)
    gap_count = result.get("sequence_gap_max", 0)
    malformed_count = result.get("strict_malformed_max", 0)
    tf_matching = result.get("tf_matching_odom", 0)
    total_expected = odom_count + gap_count
    total_lines = odom_count + malformed_count
    return {
        "odom_rate_hz": (odom_count / duration) if duration > 0 else 0.0,
        "sequence_gap_rate": (gap_count / total_expected) if total_expected > 0 else 0.0,
        "malformed_rate": (malformed_count / total_lines) if total_lines > 0 else 0.0,
        "tf_match_ratio": (tf_matching / odom_count) if odom_count > 0 else 0.0,
    }


def effective_serial_gap_ms(result):
    first = result.get("first_status") or {}
    last = result.get("last_status") or {}
    raw_max = float(result.get("max_serial_gap_ms", 0.0))
    hist_max = float(result.get("historical_serial_gap_ms", 0.0))

    if "max_serial_callback_gap_ms" in first:
        first_gap = float(first["max_serial_callback_gap_ms"])
        last_gap = float(last.get("max_serial_callback_gap_ms", raw_max))
        observed_max = max(raw_max, last_gap)
        if first_gap >= 250.0:
            hist_max = max(hist_max, first_gap)
            if observed_max <= first_gap:
                return 0.0, hist_max
            return observed_max, hist_max
    return raw_max, hist_max


def ros_failures(result, duration, profile="reliability"):
    if profile not in ("smoke", "reliability"):
        raise ValueError(f"unsupported profile: {profile!r}")
    metrics = ros_metrics(result, duration)
    fault_state = classify_status_fault(result)
    active_serial_gap_ms, _ = effective_serial_gap_ms(result)
    checks = {
        "no hardware status": result["status_count"] == 0,
        "serial/encoder went offline": result["offline_count"] != 0,
        "E-STOP inactive or wheel target nonzero": result["unsafe_count"] != 0,
        "encoder timeout": result["encoder_timeout_max"] != 0,
        "boot change": result["boot_change_max"] != 0,
        "odometry host gap >= 0.5 s": result["max_odom_gap_ms"] >= 500,
        "odometry timestamp gap >= 0.5 s": result["max_stamp_gap_ms"] >= 500,
        "late serial callback": active_serial_gap_ms >= 500,
        "control publisher present": result["control_publishers_max"] != 0,
        "odom/status publisher is not solely amr_hardware": result["source_mismatch_count"] != 0,
        "status reports a fault": fault_state == "active",
    }
    if profile == "reliability":
        checks.update({
            "insufficient odometry rate": result["odom_count"] < duration * 19.5,
            "odom/TF stamp mismatch": result["tf_matching_odom"] < result["odom_count"] * 0.99,
            "malformed packet after startup sync": result["strict_malformed_max"] != 0,
            "sequence gap": result["sequence_gap_max"] != 0,
        })
    else:
        checks.update({
            "insufficient odometry rate": result["odom_count"] < duration * 15.0,
            "odom/TF stamp mismatch": result["tf_matching_odom"] < result["odom_count"] * 0.95,
            "excessive malformed packets (> 2%)": metrics["malformed_rate"] > 0.02,
            "excessive sequence gaps (> 5%)": metrics["sequence_gap_rate"] > 0.05,
        })
    return [name for name, failed in checks.items() if failed]


def ros_warnings(result, duration, profile="reliability"):
    if profile not in ("smoke", "reliability"):
        raise ValueError(f"unsupported profile: {profile!r}")
    metrics = ros_metrics(result, duration)
    hist_counts = result.get("historical_recovered_counts") or {}
    active_serial_gap_ms, hist_serial_gap_ms = effective_serial_gap_ms(result)
    has_historical = (
        classify_status_fault(result) == "historical_recovered"
        or any(v > 0 for v in hist_counts.values())
        or hist_serial_gap_ms >= 250.0
    )
    checks = {
        "unconnected control publisher present": result.get("unconnected_control_publishers_max", 0) != 0,
        "historical recovered fault": has_historical,
        "elevated odometry host gap (>= 250 ms)": 250 <= result["max_odom_gap_ms"] < 500,
        "elevated serial callback gap (>= 250 ms)": 250 <= active_serial_gap_ms < 500,
    }
    if profile == "smoke":
        odom_count = result["odom_count"]
        tf_match = result["tf_matching_odom"]
        checks.update({
            "minor odometry rate jitter (15.0..19.5 Hz)": duration * 15.0 <= odom_count < duration * 19.5,
            "minor odom/TF stamp mismatch (95%..99%)": odom_count > 0 and (odom_count * 0.95 <= tf_match < odom_count * 0.99),
            "minor malformed packet after startup sync (<= 2%)": result["strict_malformed_max"] > 0 and metrics["malformed_rate"] <= 0.02,
            "minor sequence gap (<= 5% loss)": result["sequence_gap_max"] > 0 and metrics["sequence_gap_rate"] <= 0.05,
        })
    return [name for name, warned in checks.items() if warned]


def evaluate_ros(result, duration, profile="reliability", started=True):
    result["profile"] = profile
    result["metrics"] = ros_metrics(result, duration)
    result["warnings"] = ros_warnings(result, duration, profile=profile)
    startup_failure = (
        [] if started else ["hardware status did not become online within 15 s"]
    )
    result["failures"] = startup_failure + ros_failures(
        result, duration, profile=profile
    )
    result["pass"] = not result["failures"]
    result["status"] = (
        "FAIL" if result["failures"] else ("WARN" if result["warnings"] else "PASS")
    )
    return result


def run_ros(args):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from tf2_msgs.msg import TFMessage

    args.output.mkdir(parents=True, exist_ok=True)
    profile = getattr(args, "profile", "reliability") or "reliability"

    class Monitor(Node):
        def __init__(self, log):
            super().__init__("pi5_readonly_monitor")
            self.log = log
            self.started = None
            self.previous_odom_ns = self.previous_stamp_ns = None
            self.odom_stamps = []
            self.tf_stamps = set()
            self.baseline_counts = None
            self.result = dict(odom_count=0, status_count=0, max_odom_gap_ms=0.0,
                               max_stamp_gap_ms=0.0, tf_matching_odom=0, offline_count=0,
                               unsafe_count=0, strict_malformed_max=0, encoder_timeout_max=0,
                               sequence_gap_max=0, boot_change_max=0, max_serial_gap_ms=0.0,
                               control_publishers_max=0, unconnected_control_publishers_max=0,
                               source_mismatch_count=0, historical_recovered_counts={},
                               first_status=None, last_status=None)
            self.create_subscription(Odometry, "/odom", self.odom, 100)
            self.create_subscription(TFMessage, "/tf", self.tf, 100)
            self.create_subscription(DiagnosticArray, "/hardware/status", self.status, 20)

        def record(self, kind, **values):
            self.log.write(json.dumps({"kind": kind, "host_ns": time.monotonic_ns(), **values}) + "\n")

        def odom(self, msg):
            if self.started is None:
                return
            now = time.monotonic_ns()
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if self.previous_odom_ns is not None:
                self.result["max_odom_gap_ms"] = max(
                    self.result["max_odom_gap_ms"], (now - self.previous_odom_ns) / 1e6)
                self.result["max_stamp_gap_ms"] = max(
                    self.result["max_stamp_gap_ms"], (stamp - self.previous_stamp_ns) / 1e6)
            self.previous_odom_ns, self.previous_stamp_ns = now, stamp
            self.odom_stamps.append(stamp)
            self.result["odom_count"] += 1
            self.record("odom", stamp_ns=stamp)

        def tf(self, msg):
            if self.started is None:
                return
            for transform in msg.transforms:
                if transform.header.frame_id == "odom" and transform.child_frame_id == "base_link":
                    self.tf_stamps.add(transform.header.stamp.sec * 1_000_000_000
                                       + transform.header.stamp.nanosec)

        def status(self, msg):
            for item in msg.status:
                if item.name != "amr_hardware/base":
                    continue
                values = {entry.key: entry.value for entry in item.values}
                if self.started is None:
                    if values.get("serial_connected") == "true" and values.get("encoder_online") == "true":
                        self.started = time.monotonic_ns()
                    else:
                        return
                result = self.result
                result["status_count"] += 1
                raw_malformed = int(values.get("malformed_total", 0))
                raw_timeout = int(values.get("encoder_timeout_total", 0))
                raw_gap = int(values.get("sequence_gap_total", 0))
                raw_boot = int(values.get("boot_change_total", 0))
                raw_serial_gap = float(values.get("max_serial_callback_gap_ms", 0))
                if result["first_status"] is None:
                    result["first_status"] = values
                    self.baseline_counts = {
                        "malformed": max(0, raw_malformed),
                        "encoder_timeout": max(0, raw_timeout),
                        "sequence_gap": max(0, raw_gap),
                        "boot_change": max(0, raw_boot),
                    }
                    result["historical_recovered_counts"] = dict(self.baseline_counts)
                    result["historical_serial_gap_ms"] = (
                        raw_serial_gap if raw_serial_gap >= 250.0 else 0.0
                    )
                result["last_status"] = values
                if values.get("serial_connected") != "true" or values.get("encoder_online") != "true":
                    result["offline_count"] += 1
                if (values.get("emergency_stop") != "true"
                        or any(abs(float(values.get(key, "0"))) > 1e-9
                               for key in ("left_target_mps", "right_target_mps"))):
                    result["unsafe_count"] += 1
                base = self.baseline_counts or {}
                result["strict_malformed_max"] = max(
                    result["strict_malformed_max"],
                    max(0, raw_malformed - base.get("malformed", 0)),
                )
                result["encoder_timeout_max"] = max(
                    result["encoder_timeout_max"],
                    max(0, raw_timeout - base.get("encoder_timeout", 0)),
                )
                result["sequence_gap_max"] = max(
                    result["sequence_gap_max"],
                    max(0, raw_gap - base.get("sequence_gap", 0)),
                )
                result["boot_change_max"] = max(
                    result["boot_change_max"],
                    max(0, raw_boot - base.get("boot_change", 0)),
                )
                hist_serial_gap = result.get("historical_serial_gap_ms", 0.0)
                if hist_serial_gap >= 250.0:
                    if raw_serial_gap > hist_serial_gap:
                        result["max_serial_gap_ms"] = max(
                            result["max_serial_gap_ms"], raw_serial_gap
                        )
                else:
                    result["max_serial_gap_ms"] = max(
                        result["max_serial_gap_ms"], raw_serial_gap
                    )
                conn_pubs, unconn_pubs = inspect_control_publishers(
                    self.count_publishers,
                    getattr(self, "get_subscriptions_info_by_topic", None),
                )
                result["control_publishers_max"] = max(
                    result["control_publishers_max"], conn_pubs
                )
                result["unconnected_control_publishers_max"] = max(
                    result["unconnected_control_publishers_max"], unconn_pubs
                )
                for topic in ("/odom", "/hardware/status"):
                    if [info.node_name for info in self.get_publishers_info_by_topic(topic)] != ["amr_hardware"]:
                        result["source_mismatch_count"] += 1
                self.record("status", values=values)

    rclpy.init()
    try:
        with (args.output / "telemetry.jsonl").open("w", encoding="utf-8") as log:
            node = Monitor(log)
            ready_deadline = time.monotonic() + 15
            while node.started is None and time.monotonic() < ready_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if node.started is not None:
                while (time.monotonic_ns() - node.started < args.duration * 1e9
                       and node.result["unsafe_count"] == 0
                       and node.result["control_publishers_max"] == 0):
                    rclpy.spin_once(node, timeout_sec=0.1)
            result = node.result
            if node.previous_odom_ns is not None:
                result["max_odom_gap_ms"] = max(result["max_odom_gap_ms"],
                                                (time.monotonic_ns() - node.previous_odom_ns) / 1e6)
            result["tf_matching_odom"] = sum(stamp in node.tf_stamps for stamp in node.odom_stamps)
            result["measured_seconds"] = ((time.monotonic_ns() - node.started) / 1e9) if node.started else 0.0
            evaluate_ros(result, args.duration, profile=profile, started=(node.started is not None))
            node.destroy_node()
    finally:
        rclpy.shutdown()
    write_json(args.output / "summary.json", result)
    print(json.dumps(result, indent=2))
    return 0 if result["pass"] else 1


CALIBRATABLE_FLOAT_RANGES = {
    "wheel_radius": (0.020, 0.050),
    "wheel_separation": (0.15, 0.40),
}

OPTIONAL_FLOAT_RANGES = {
    "gear_ratio": (0.1, 100.0),
    "max_linear_velocity": (0.01, 0.35),
    "max_angular_velocity": (0.05, 3.0),
    "max_wheel_velocity": (0.05, 0.35),
    "max_encoder_ticks_per_second": (500.0, 100000.0),
    "reconnect_interval": (0.1, 10.0),
}


def validate_hardware_config(config_path, expected_serial="/dev/ttyAMA2"):
    import yaml

    path = Path(config_path)
    if not path.is_file():
        raise ValueError(f"{path}: configuration file does not exist")
    if type(expected_serial) is not str or expected_serial != "/dev/ttyAMA2":
        raise ValueError(
            f"serial_port must be '/dev/ttyAMA2', got {expected_serial!r}"
        )
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise ValueError(f"{path}: invalid YAML syntax: {exc}") from exc

    if not isinstance(data, dict):
        raise ValueError(f"{path}: YAML root must be a mapping")
    node_block = data.get("amr_hardware")
    if not isinstance(node_block, dict):
        raise ValueError(f"{path}: missing 'amr_hardware' mapping")
    params = node_block.get("ros__parameters")
    if not isinstance(params, dict):
        raise ValueError(f"{path}: missing 'ros__parameters' mapping")

    serial_port = params.get("serial_port")
    if type(serial_port) is not str or serial_port != expected_serial:
        raise ValueError(
            f"{path}: serial_port must be str {expected_serial!r}, got {serial_port!r}"
        )

    expected_ints = {
        "baudrate": 115200,
        "left_encoder_sign": 1,
        "right_encoder_sign": -1,
    }
    for key, expected in expected_ints.items():
        val = params.get(key)
        if type(val) is not int or val != expected:
            raise ValueError(
                f"{path}: {key} must be int {expected}, got {val!r} ({type(val).__name__})"
            )

    locked_floats = {
        "encoder_ticks_per_revolution": 897.475,
        "left_encoder_ticks_per_revolution": 899.95,
        "right_encoder_ticks_per_revolution": 895.0,
        "gear_ratio": 1.0,
        "cmd_vel_timeout": 0.5,
        "encoder_timeout": 0.5,
    }
    for key, expected in locked_floats.items():
        val = params.get(key)
        if (
            type(val) not in (int, float)
            or not math.isfinite(val)
            or float(val) != expected
        ):
            raise ValueError(
                f"{path}: {key} must be finite number {expected}, got {val!r} ({type(val).__name__})"
            )

    for key, (low, high) in CALIBRATABLE_FLOAT_RANGES.items():
        val = params.get(key)
        if (
            type(val) not in (int, float)
            or not math.isfinite(val)
            or not (low <= float(val) <= high)
        ):
            raise ValueError(
                f"{path}: {key} must be finite number in [{low}, {high}], got {val!r} ({type(val).__name__})"
            )

    for key, (low, high) in OPTIONAL_FLOAT_RANGES.items():
        if key in params:
            val = params[key]
            if (
                type(val) not in (int, float)
                or not math.isfinite(val)
                or not (low <= float(val) <= high)
            ):
                raise ValueError(
                    f"{path}: {key} must be finite number in [{low}, {high}], got {val!r} ({type(val).__name__})"
                )

    if "max_malformed_packets" in params:
        val = params["max_malformed_packets"]
        if type(val) is not int or not (1 <= val <= 20):
            raise ValueError(
                f"{path}: max_malformed_packets must be int in [1, 20], got {val!r}"
            )

    if "calibrated_vel" in params:
        cal_val = params["calibrated_vel"]
        if type(cal_val) is not bool or cal_val is not False:
            raise ValueError(
                f"{path}: calibrated_vel must default to False in config, got {cal_val!r}"
            )

    return params


def resolve_pi_config(package_dir, explicit_config=None):
    pkg = Path(package_dir)
    if explicit_config:
        return Path(explicit_config)
    pi_cfg = pkg / "config" / "hardware_pi.yaml"
    if pi_cfg.is_file():
        return pi_cfg
    return pkg / "config" / "hardware.yaml"


def validate_package_tree(directory):
    pkg = Path(directory)
    if not pkg.is_dir():
        raise ValueError(f"{pkg}: package directory does not exist")
    pkg_xml = pkg / "package.xml"
    setup_py = pkg / "setup.py"
    node_py = pkg / "amr_hardware" / "node.py"
    if not pkg_xml.is_file():
        raise ValueError(f"{pkg}: missing package.xml")
    if not setup_py.is_file():
        raise ValueError(f"{pkg}: missing setup.py")
    if not node_py.is_file():
        raise ValueError(f"{pkg}: missing amr_hardware/node.py")
    xml_text = pkg_xml.read_text(encoding="utf-8", errors="replace")
    if "<name>amr_hardware</name>" not in xml_text:
        raise ValueError(f"{pkg_xml}: does not declare <name>amr_hardware</name>")
    return pkg


def _check_disjoint_paths(package_dir: Path, other_dir: Path, label: str):
    if package_dir == other_dir:
        raise ValueError(f"{label} ({other_dir}) must not be equal to package_dir")
    if package_dir in other_dir.parents:
        raise ValueError(
            f"{label} ({other_dir}) must be outside package_dir ({package_dir})"
        )
    if other_dir in package_dir.parents:
        raise ValueError(
            f"{label} ({other_dir}) must not be an ancestor of package_dir ({package_dir})"
        )


def create_package_backup(package_dir, backup_root):
    if not package_dir or not backup_root:
        raise ValueError("package_dir and backup_root are required")
    pkg = Path(package_dir).resolve()
    root = Path(backup_root).resolve()
    validate_package_tree(pkg)
    _check_disjoint_paths(pkg, root, "backup_root")

    root.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
    snapshot_dir = root / f"amr_hardware_{stamp}_{os.getpid()}_{time.monotonic_ns() % 1000000}"
    target_pkg = snapshot_dir / "amr_hardware"
    shutil.copytree(pkg, target_pkg, symlinks=True)
    validate_package_tree(target_pkg)
    (root / "latest_amr_hardware_backup.txt").write_text(
        str(target_pkg) + "\n", encoding="utf-8"
    )
    return target_pkg


def rollback_package(package_dir, backup_dir=None, backup_root=None):
    if not package_dir:
        raise ValueError("package_dir is required")
    pkg = Path(package_dir).resolve()
    src_parent = pkg.parent
    if not src_parent.is_dir():
        raise ValueError(f"{src_parent}: parent workspace directory does not exist")

    if backup_dir is None:
        if not backup_root:
            raise ValueError("either backup_dir or backup_root must be provided")
        pointer = Path(backup_root).resolve() / "latest_amr_hardware_backup.txt"
        if not pointer.is_file():
            raise ValueError(f"{pointer}: latest backup pointer does not exist")
        backup_dir = pointer.read_text(encoding="utf-8").strip()
        if not backup_dir:
            raise ValueError(f"{pointer}: latest backup pointer is empty")

    bkp = Path(backup_dir).resolve()
    if not bkp.is_dir():
        raise ValueError(f"{bkp}: backup directory does not exist")
    if (bkp / "amr_hardware" / "package.xml").is_file() and not (bkp / "package.xml").is_file():
        bkp = (bkp / "amr_hardware").resolve()

    _check_disjoint_paths(pkg, bkp, "backup_dir")
    validate_package_tree(bkp)

    staging_root = Path(
        tempfile.mkdtemp(prefix=".amr_hardware_stage_", dir=str(src_parent))
    )
    staging_pkg = staging_root / "amr_hardware"
    pre_rollback = None
    try:
        shutil.copytree(bkp, staging_pkg, symlinks=True)
        validate_package_tree(staging_pkg)

        if pkg.exists():
            pre_rollback = src_parent / (
                f".amr_hardware_prerollback_{os.getpid()}_{time.monotonic_ns()}"
            )
            os.replace(pkg, pre_rollback)
        try:
            os.replace(staging_pkg, pkg)
        except Exception:
            if pre_rollback is not None and pre_rollback.exists() and not pkg.exists():
                os.replace(pre_rollback, pkg)
            raise
        if pre_rollback is not None and pre_rollback.exists():
            shutil.rmtree(pre_rollback, ignore_errors=True)
    finally:
        if staging_root.exists():
            shutil.rmtree(staging_root, ignore_errors=True)

    validate_package_tree(pkg)
    return pkg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("raw", "ros", "config", "backup", "rollback"))
    parser.add_argument(
        "--profile",
        choices=("smoke", "reliability"),
        default="reliability",
        help="Verification profile: 'smoke' (basic check, warns on minor loss/jitter) or 'reliability' (strict 300s stability)",
    )
    parser.add_argument("--serial", help="Serial device path (e.g. /dev/ttyAMA2)")
    parser.add_argument("--duration", type=int, default=300)
    parser.add_argument("--output", type=Path, help="Output directory for raw/ros logs")
    parser.add_argument("--config", type=Path, help="Hardware YAML configuration path")
    parser.add_argument("--package-dir", type=Path, help="Path to amr_hardware package")
    parser.add_argument("--backup-dir", type=Path, help="Explicit backup snapshot directory")
    parser.add_argument("--backup-root", type=Path, help="Root directory storing backups")
    args = parser.parse_args()
    if args.mode in ("raw", "ros"):
        if args.duration <= 0 or not args.output or (args.mode == "raw" and not args.serial):
            parser.error("positive --duration, --output, and --serial for raw mode are required")
        return run_raw(args) if args.mode == "raw" else run_ros(args)
    if args.mode == "config":
        pkg_dir = args.package_dir or Path(__file__).resolve().parents[1]
        cfg_path = resolve_pi_config(pkg_dir, args.config)
        expected_serial = args.serial or "/dev/ttyAMA2"
        try:
            validate_hardware_config(cfg_path, expected_serial=expected_serial)
        except ValueError as exc:
            print(f"CONFIG INVALID: {exc}", file=sys.stderr)
            return 1
        print(f"CONFIG OK: {cfg_path}")
        return 0
    if args.mode == "backup":
        if not args.package_dir or not args.backup_root:
            parser.error("--package-dir and --backup-root are required for backup mode")
        try:
            target = create_package_backup(args.package_dir, args.backup_root)
        except ValueError as exc:
            print(f"BACKUP FAILED: {exc}", file=sys.stderr)
            return 1
        print(f"BACKUP OK: {target}")
        return 0
    if args.mode == "rollback":
        if not args.package_dir or (not args.backup_dir and not args.backup_root):
            parser.error("--package-dir and (--backup-dir or --backup-root) are required for rollback mode")
        try:
            restored = rollback_package(args.package_dir, args.backup_dir, args.backup_root)
        except Exception as exc:
            print(f"ROLLBACK FAILED: {exc}", file=sys.stderr)
            return 1
        print(f"ROLLBACK OK: {restored}")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
