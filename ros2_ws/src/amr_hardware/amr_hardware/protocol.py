from dataclasses import dataclass
import math
import re


@dataclass(frozen=True)
class EncoderPacket:
    boot_id: int
    sequence: int
    left_count: int
    right_count: int
    timestamp_ms: int


@dataclass(frozen=True)
class ImuPacket:
    boot_id: int
    sequence: int
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float
    timestamp_ms: int


@dataclass(frozen=True)
class NackPacket:
    sequence: int
    reject_code: str


RECOVERABLE_FAULTS = (
    "CMD_TIMEOUT_500MS",
    "PROFILE_NOT_STARTED",
    "LEFT_WHEEL_STALL",
    "RIGHT_WHEEL_STALL",
    "LEFT_OVERSPEED",
    "RIGHT_OVERSPEED",
)


def velocity_command(sequence: int, left_mps: float, right_mps: float) -> str:
    if not all(math.isfinite(v) for v in (left_mps, right_mps)):
        raise ValueError("wheel targets must be finite")
    return f"VEL,{sequence},{left_mps:.6f},{right_mps:.6f}\n"


def stop_command(sequence: int) -> str:
    return f"STOP,{sequence}\n"


def emergency_stop_command(sequence: int, active: bool, calibrated_vel=False) -> str:
    return f"ESTOP,{sequence},{int(active)}{',PROD' if calibrated_vel and not active else ''}\n"


def get_diag_command(sequence: int) -> str:
    return f"GET,{sequence},DIAG\n"


def get_tel_command(sequence: int) -> str:
    return f"GET,{sequence},TEL\n"


def cfg_command(sequence: int, key: str, value: "int | float | str") -> str:
    return f"CFG,{sequence},{key},{value}\n"


def fault_ack_command(sequence: int, fault_name: str) -> str:
    if fault_name not in RECOVERABLE_FAULTS:
        raise ValueError(f"unsupported recoverable fault: {fault_name!r}")
    return f"FAULT_ACK,{sequence},{fault_name}\n"


def _parse_uint32_token(token: str, label: str = "uint32") -> int:
    if not re.fullmatch(r"[0-9]{1,10}", token):
        raise ValueError(f"invalid {label} syntax")
    val = int(token)
    if not (0 <= val < 2**32):
        raise ValueError(f"{label} must be uint32")
    return val


def _parse_int32_token(token: str, label: str = "int32") -> int:
    if not re.fullmatch(r"-?[0-9]{1,10}", token):
        raise ValueError(f"invalid {label} syntax")
    val = int(token)
    if not (-(2**31) <= val < 2**31):
        raise ValueError(f"{label} must be int32")
    return val


def _parse_finite_float_token(token: str, label: str = "float") -> float:
    if not re.fullmatch(r"-?[0-9]+(?:\.[0-9]+)?", token):
        raise ValueError(f"invalid {label} syntax")
    val = float(token)
    if not math.isfinite(val):
        raise ValueError(f"{label} must be finite")
    return val


def parse_nack_packet(line: str) -> NackPacket:
    fields = line.strip().split(",")
    if len(fields) != 3 or fields[0] != "NACK":
        raise ValueError("expected NACK,seq,reject_code")
    sequence = _parse_uint32_token(fields[1], "NACK sequence")
    reject_code = fields[2]
    if not re.fullmatch(r"[A-Z0-9_]{1,60}", reject_code):
        raise ValueError("invalid NACK reject_code")
    return NackPacket(sequence=sequence, reject_code=reject_code)


def parse_firmware_status_packet(line: str) -> dict:
    fields = line.strip().split(",")
    if not fields:
        raise ValueError("empty firmware status packet")
    kind = fields[0]
    if kind == "DIAG":
        if len(fields) != 12:
            raise ValueError("expected 12 fields in DIAG packet")
        seq = _parse_uint32_token(fields[1], "DIAG sequence")
        last_reject_seq = _parse_uint32_token(fields[2], "DIAG lastRejectSeq")
        last_reject_code = fields[3]
        if not re.fullmatch(r"[A-Z0-9_]{1,60}", last_reject_code):
            raise ValueError("invalid DIAG lastRejectCode")
        if any(fields[i] not in ("0", "1") for i in (4, 5, 6, 8)):
            raise ValueError("invalid boolean flag in DIAG packet")
        fault = fields[7]
        if not re.fullmatch(r"[A-Z0-9_]{1,60}", fault):
            raise ValueError("invalid DIAG fault token")
        stop_error = _parse_uint32_token(fields[9], "DIAG stopError")
        _parse_uint32_token(fields[10], "DIAG replyDrops")
        _parse_uint32_token(fields[11], "DIAG replyTimeouts")
        return {
            "kind": "DIAG",
            "sequence": seq,
            "last_reject_seq": last_reject_seq,
            "last_reject_code": last_reject_code,
            "firmware_estop": fields[4] == "1",
            "motion_active": fields[5] == "1",
            "bench_active": fields[6] == "1",
            "firmware_fault": fault,
            "stop_sent": fields[8] == "1",
            "stop_error": stop_error,
        }
    if kind == "TEL":
        if len(fields) != 17:
            raise ValueError("expected 17 fields in TEL packet")
        seq = _parse_uint32_token(fields[1], "TEL sequence")
        left_target_mps = _parse_finite_float_token(fields[2], "TEL left_target_mps")
        right_target_mps = _parse_finite_float_token(fields[3], "TEL right_target_mps")
        left_measured_mps = _parse_finite_float_token(fields[4], "TEL left_measured_mps")
        right_measured_mps = _parse_finite_float_token(fields[5], "TEL right_measured_mps")
        left_pwm = _parse_int32_token(fields[6], "TEL left_pwm")
        right_pwm = _parse_int32_token(fields[7], "TEL right_pwm")
        left_delta = _parse_int32_token(fields[8], "TEL left_delta")
        right_delta = _parse_int32_token(fields[9], "TEL right_delta")
        if fields[10] not in ("0", "1"):
            raise ValueError("invalid TEL estop flag")
        fault = fields[11]
        if not re.fullmatch(r"[A-Z0-9_]{1,60}", fault):
            raise ValueError("invalid TEL fault token")
        vin = _parse_finite_float_token(fields[12], "TEL vin")
        i2c_error = _parse_uint32_token(fields[13], "TEL i2c_error")
        timestamp_ms = _parse_uint32_token(fields[14], "TEL timestamp_ms")
        left_raw_mps = _parse_finite_float_token(fields[15], "TEL left_raw_mps")
        right_raw_mps = _parse_finite_float_token(fields[16], "TEL right_raw_mps")
        return {
            "kind": "TEL",
            "sequence": seq,
            "left_target_mps": left_target_mps,
            "right_target_mps": right_target_mps,
            "left_measured_mps": left_measured_mps,
            "right_measured_mps": right_measured_mps,
            "left_raw_mps": left_raw_mps,
            "right_raw_mps": right_raw_mps,
            "left_pwm": left_pwm,
            "right_pwm": right_pwm,
            "left_delta": left_delta,
            "right_delta": right_delta,
            "firmware_estop": fields[10] == "1",
            "firmware_fault": fault,
            "vin": vin,
            "i2c_error": i2c_error,
            "timestamp_ms": timestamp_ms,
        }
    if kind == "STAT":
        if len(fields) != 19:
            raise ValueError("expected 19 fields in STAT packet")
        seq = _parse_uint32_token(fields[1], "STAT sequence")
        if fields[17] not in ("0", "1"):
            raise ValueError("invalid STAT estop flag")
        fault = fields[18]
        if not re.fullmatch(r"[A-Z0-9_]{1,60}", fault):
            raise ValueError("invalid STAT fault token")
        return {
            "kind": "STAT",
            "sequence": seq,
            "firmware_estop": fields[17] == "1",
            "firmware_fault": fault,
        }
    if kind == "ACK":
        if (
            len(fields) == 5
            and fields[2] == "FAULT_ACK"
            and fields[3] in RECOVERABLE_FAULTS
            and fields[4] == "ESTOP_1"
        ):
            seq = _parse_uint32_token(fields[1], "ACK sequence")
            return {
                "kind": "ACK_FAULT_ACK",
                "sequence": seq,
                "acknowledged_fault": fields[3],
                "firmware_estop": True,
                "firmware_fault": "NONE",
            }
        if (
            len(fields) == 4
            and re.fullmatch(r"[A-Z0-9_]{1,32}", fields[2])
            and fields[3] in ("OK", "REJECTED")
        ):
            seq = _parse_uint32_token(fields[1], "ACK sequence")
            return {
                "kind": "ACK_CFG",
                "sequence": seq,
                "key": fields[2],
                "ok": fields[3] == "OK",
            }
        raise ValueError("invalid ACK packet")
    raise ValueError(f"unsupported firmware status kind: {kind!r}")


def parse_imu_packet(line: str) -> ImuPacket:
    fields = line.strip().split(",")
    if len(fields) != 10 or fields[0] != "IMU":
        raise ValueError("expected IMU,boot_id,seq,ax,ay,az,gx,gy,gz,timestamp_ms")
    boot = _parse_uint32_token(fields[1], "IMU boot_id")
    sequence = _parse_uint32_token(fields[2], "IMU sequence")
    ax = _parse_finite_float_token(fields[3], "IMU ax")
    ay = _parse_finite_float_token(fields[4], "IMU ay")
    az = _parse_finite_float_token(fields[5], "IMU az")
    gx = _parse_finite_float_token(fields[6], "IMU gx")
    gy = _parse_finite_float_token(fields[7], "IMU gy")
    gz = _parse_finite_float_token(fields[8], "IMU gz")
    timestamp = _parse_uint32_token(fields[9], "IMU timestamp_ms")
    return ImuPacket(boot, sequence, ax, ay, az, gx, gy, gz, timestamp)


def parse_calibrated_vel_status(fields):
    if (len(fields)!=24 or fields[0]!="CAL_VEL" or fields[2] not in
            ("IDLE","READY","ACTIVE","ABORTED","DONE","FAULT") or
            any(fields[i] not in ("0","1") for i in (4,8,15,22))):
        raise ValueError("invalid CAL_VEL status")
    return dict(zip(("firmware_vel_state","firmware_estop","firmware_fault","stop_ack",
                     "left_control_stage","left_raw_mps","left_actual_mps","left_pwm","left_delta","left_integral_pwm","left_coast",
                     "right_control_stage","right_raw_mps","right_actual_mps","right_pwm","right_delta","right_integral_pwm","right_coast",
                     "firmware_sample_ms"),
                    [fields[2],fields[4],fields[5],fields[8],*fields[9:24]]))


def parse_encoder_packet(line: str) -> EncoderPacket:
    fields = line.strip().split(",")
    if len(fields) != 6 or fields[0] != "ENC":
        raise ValueError("expected ENC,boot_id,seq,left_count,right_count,timestamp_ms")

    try:
        if not all(re.fullmatch(r"-?[0-9]{1,10}", f) for f in fields[1:]):
            raise ValueError("invalid integer syntax")
        boot, sequence, left, right, timestamp = map(int, fields[1:])
    except ValueError as error:
        raise ValueError("encoder fields must be integers") from error

    if not all(0 <= v < 2**32 for v in (boot, sequence, timestamp)):
        raise ValueError("boot, sequence and timestamp must be uint32")
    if not all(-(2**31) <= v < 2**31 for v in (left, right)):
        raise ValueError("encoder counts must be int32")
    return EncoderPacket(boot, sequence, left, right, timestamp)


class LineBuffer:
    """Bounded framing for nonblocking serial reads; None marks an oversized line."""

    def __init__(self, limit=128):
        self.limit = limit
        self.pending = bytearray()
        self.discarding = False

    def feed(self, data):
        lines = []
        for byte in data:
            if byte == 10:
                if not self.discarding:
                    lines.append(bytes(self.pending))
                self.pending.clear()
                self.discarding = False
            elif not self.discarding:
                self.pending.append(byte)
                if len(self.pending) > self.limit:
                    lines.append(None)
                    self.pending.clear()
                    self.discarding = True
        return lines
