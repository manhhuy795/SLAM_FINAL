import json
import math
from threading import Event, RLock
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from .imu_calibration import GyroBiasTracker, imu_stream_state
from .kinematics import EncoderOdometry, twist_to_wheel_velocities
from .protocol import (
    RECOVERABLE_FAULTS,
    cfg_command,
    emergency_stop_command,
    fault_ack_command,
    get_diag_command,
    get_tel_command,
    parse_calibrated_vel_status,
    stop_command,
    velocity_command,
)
from .safety import SafetyState
from .serial_reader import SerialReader

try:
    import serial
except ImportError:  # The node stays alive and reports the missing dependency.
    serial = None


def quaternion_from_yaw(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class HardwareBridgeNode(Node):
    def __init__(self, **kwargs):
        super().__init__("amr_hardware", **kwargs)

        self.wheel_radius = self._positive("wheel_radius", 0.0325)
        self.wheel_separation = self._positive("wheel_separation", 0.25)
        self.ticks_per_revolution = self._positive(
            "encoder_ticks_per_revolution", 897.475,
        )
        self.left_ticks_per_revolution = self._positive(
            "left_encoder_ticks_per_revolution", self.ticks_per_revolution,
        )
        self.right_ticks_per_revolution = self._positive(
            "right_encoder_ticks_per_revolution", self.ticks_per_revolution,
        )
        self.gear_ratio = self._positive("gear_ratio", 1.0)
        self.counter_bits = int(self.declare_parameter(
            "encoder_counter_bits", 32,
        ).value)
        self.max_ticks_per_second = self._positive(
            "max_encoder_ticks_per_second", 20000.0,
        )
        self.left_encoder_sign = self._encoder_sign("left_encoder_sign", 1)
        self.right_encoder_sign = self._encoder_sign("right_encoder_sign", -1)
        self.max_linear_velocity = self._positive(
            "max_linear_velocity", 0.22,
        )
        self.max_angular_velocity = self._positive(
            "max_angular_velocity", 1.0,
        )
        self.max_wheel_velocity = self._positive("max_wheel_velocity", 0.35)
        self.min_wheel_velocity = max(0.0, float(self.declare_parameter(
            "min_wheel_velocity", 0.0,
        ).value))
        # Spin-start sync (see _sync_spin_start); 0 disables it. Changeable at runtime.
        self.spin_sync_max_hold = max(0.0, float(self.declare_parameter(
            "spin_sync_max_hold_sec", 0.8,
        ).value))
        # Firmware production VEL ramp, sent as RAM-only CFG at every connect (ESTOP active).
        # 0 = send nothing (firmware without RAMP support NACKs CFG -> fault).
        # 0.20 + proportional false = exact legacy behaviour (rollback without reflash).
        self.firmware_ramp_mps2 = float(self.declare_parameter(
            "firmware_ramp_mps2", 0.0,
        ).value)
        if not math.isfinite(self.firmware_ramp_mps2) or not (
                self.firmware_ramp_mps2 == 0.0 or 0.10 <= self.firmware_ramp_mps2 <= 0.40):
            raise ValueError("firmware_ramp_mps2 must be 0 (off) or within [0.10, 0.40] (firmware ROS2_RAMP_MAX_MPS2)")
        self.firmware_ramp_proportional = bool(self.declare_parameter(
            "firmware_ramp_proportional", False,
        ).value)
        # Firmware breakaway assist (CFG BREAKAWAY, RAM only): more PWM while a driven wheel stands
        # still. Always sent, 0 included: a service restart does not reboot the ESP32. Firmware
        # without it rejects the key; that is logged and never blocks driving.
        self.firmware_breakaway_assist = bool(self.declare_parameter(
            "firmware_breakaway_assist", False,
        ).value)
        # PWM kept once the wheel rolls; 0 = firmware default (115).
        self.firmware_breakaway_hold_pwm = int(self.declare_parameter(
            "firmware_breakaway_hold_pwm", 0,
        ).value)
        if self.firmware_breakaway_hold_pwm and not 80 <= self.firmware_breakaway_hold_pwm <= 150:
            raise ValueError("firmware_breakaway_hold_pwm must be 0 (firmware default) or within [80, 150]")
        self.cmd_vel_timeout = self._positive("cmd_vel_timeout", 0.5)
        self.encoder_timeout = self._positive("encoder_timeout", 0.5)
        self.serial_port = self.declare_parameter(
            "serial_port", "/dev/ttyAMA2",
        ).value
        self.baudrate = int(self.declare_parameter(
            "baudrate", 115200,
        ).value)
        self.calibrated_vel = self.declare_parameter("calibrated_vel",False).value
        self._cal_gate = "IDLE"
        self._cal_query = None
        self._cal_query_time = 0.0
        self._cal_status = {}
        self.reconnect_interval = self._positive(
            "reconnect_interval", 1.0,
        )
        self.max_malformed_packets = int(self.declare_parameter(
            "max_malformed_packets", 5,
        ).value)
        self.cmd_vel_topic = self.declare_parameter(
            "cmd_vel_topic", "/cmd_vel",
        ).value
        self.odom_topic = self.declare_parameter(
            "odom_topic", "/odom",
        ).value
        self.odom_frame = self.declare_parameter(
            "odom_frame", "odom",
        ).value
        self.base_frame = self.declare_parameter(
            "base_frame", "base_link",
        ).value
        self.enable_imu = bool(self.declare_parameter("enable_imu", True).value)
        self.imu_topic = self.declare_parameter("imu_topic", "/imu/data").value
        self.imu_frame = self.declare_parameter("imu_frame", "base_link").value
        self.imu_yaw_sign = self._encoder_sign("imu_yaw_sign", 1)
        self.imu_zupt_enabled = bool(
            self.declare_parameter("imu_zupt_enabled", True).value
        )
        self.gyro_bias = GyroBiasTracker(enabled=self.imu_zupt_enabled)
        self.publish_odom_tf = bool(self.declare_parameter("publish_odom_tf", True).value)
        if not 2 <= self.counter_bits <= 32 or self.max_malformed_packets < 1:
            raise ValueError(
                "encoder_counter_bits must be 2..32 and "
                "max_malformed_packets must be >= 1"
            )
        if self.baudrate <= 0 or not self.serial_port:
            raise ValueError("baudrate must be positive and serial_port nonempty")
        if not self.odom_frame or not self.base_frame or self.odom_frame == self.base_frame:
            raise ValueError("odom_frame and base_frame must be distinct and nonempty")

        self.odometry = EncoderOdometry(
            self.wheel_radius,
            self.wheel_separation,
            self.left_ticks_per_revolution,
            self.gear_ratio,
            self.counter_bits,
            self.max_ticks_per_second,
            self.left_encoder_sign,
            self.right_encoder_sign,
            right_ticks_per_revolution=self.right_ticks_per_revolution,
        )
        self.safety = SafetyState(min(.5,self.cmd_vel_timeout) if self.calibrated_vel else self.cmd_vel_timeout)
        self._serial_lock = RLock()
        self._shutting_down = False
        self.shutdown_estop_sent = False
        self._reader_fault_event = Event()
        self._reader_fault_reason = ""
        self.reader = None
        self.connection = None
        self.connection_error = ""
        self.fault_reason = "startup: clear emergency stop after encoder is online"
        self.last_packet = None
        self.sequence = 0
        self.malformed_packets = 0
        self.malformed_total = 0
        self.nack_total = 0
        self.last_nack_seq = None
        self.last_nack_code = "NONE"
        self.firmware_estop = True
        self.firmware_estop_confirmed = False
        self.firmware_fault = "UNKNOWN"
        self._estop_release_pending = False
        self._diag_query = None
        self._diag_query_time = 0.0
        self._fault_ack_pending = None
        self._fault_ack_seq = None
        self._fault_ack_time = 0.0
        self.tel_poll_interval = 0.2
        self.tel_query_timeout = 0.4
        self._tel_query = None
        self._tel_query_time = 0.0
        self._tel_last_received_time = None
        self._tel_last_seq = None
        self.tel_samples_total = 0
        self.tel_stale_total = 0
        self.tel_timeout_total = 0
        self.last_telemetry = None
        self._last_wheel_deltas = (0, 0)
        self._raw_wheel_mps = (0.0, 0.0)
        self._est_wheel_mps = (0.0, 0.0)
        self._spin_sync = None
        self.spin_sync_holds_total = 0
        self.spin_sync_timeouts_total = 0
        # Firmware CFG handshake: key -> "pending" | "accepted" | "rejected" (reset at every connect
        # and ESP32 reboot). A rejected RAMP/RAMP_PROP blocks ESTOP release until reconnect: the
        # firmware NACK alone does not latch a fault, and the next DIAG reports STARTUP_ESTOP only.
        self._cfg_state = {}
        self._cfg_seq = {}
        # Silent-IMU recovery (see _maybe_recalibrate_imu). The backoff survives reconnects.
        self._imu_cal_until = 0.0
        self._imu_cal_next = 0.0
        self._imu_cal_attempts = 0
        self.imu_recalibrations_total = 0
        self._last_wheel_motion_time = time.monotonic()
        self.startup_rejected_total = 0
        self._startup_logged = 0
        self.encoder_timeout_total = 0
        self.sequence_gap_total = 0
        self.boot_change_total = 0
        self.max_serial_callback_gap_ms = 0.0
        self.max_packet_backlog = 0
        self.last_fault_time = None
        self.last_encoder_time = None
        self.left_count = 0
        self.right_count = 0
        self.left_target = 0.0
        self.right_target = 0.0

        self.odom_publisher = self.create_publisher(
            Odometry, self.odom_topic, 20,
        )
        self.imu_publisher = self.create_publisher(
            Imu, self.imu_topic, 20,
        )
        self.status_publisher = self.create_publisher(
            DiagnosticArray, "/hardware/status", 10,
        )
        self.telemetry_publisher = self.create_publisher(
            String, "/hardware/motor_telemetry", 20,
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(
            Twist, self.cmd_vel_topic, self._on_cmd_vel, 1,
        )
        self.create_subscription(
            Bool, "/hardware/emergency_stop", self._on_emergency_stop, 10,
        )
        self.create_subscription(
            String, "/hardware/acknowledge_fault", self._on_acknowledge_fault, 10,
        )
        # Safety must keep ticking even if someone sets use_sim_time with no /clock.
        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.02, self._read_serial, clock=wall_clock)
        self.create_timer(0.05, self._watchdog, clock=wall_clock)
        self.create_timer(self.reconnect_interval, self._connect, clock=wall_clock)
        self.create_timer(0.5, self._publish_status, clock=wall_clock)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self._connect()

    def _on_set_parameters(self, params):
        # Only spin_sync_max_hold_sec is live-tunable; everything else needs a restart.
        for param in params:
            if param.name != "spin_sync_max_hold_sec":
                return SetParametersResult(
                    successful=False, reason="Hardware parameters require a node restart",
                )
            value = param.value
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or not 0.0 <= value <= 3.0):
                return SetParametersResult(
                    successful=False, reason="spin_sync_max_hold_sec must be within [0, 3]",
                )
        for param in params:
            self.spin_sync_max_hold = float(param.value)
            self._spin_sync = None
        return SetParametersResult(successful=True)

    def _send_cfg(self, key, value):
        seq = self._next_sequence()
        self._cfg_state[key] = "pending"
        self._cfg_seq[key] = seq
        self._write(cfg_command(seq, key, value))

    def _send_firmware_config(self):
        """RAM-only firmware settings. Sent at connect and again after an ESP32 reboot, which
        silently returns the firmware to its defaults (IMU stream off, legacy 0.20 ramp)."""
        self._cfg_state = {}
        self._cfg_seq = {}
        if getattr(self, "enable_imu", False):
            self._send_cfg("IMU", 1)
        if getattr(self, "firmware_ramp_mps2", 0.0) > 0.0:
            self._send_cfg("RAMP", f"{self.firmware_ramp_mps2:.2f}")
            self._send_cfg("RAMP_PROP", 1 if self.firmware_ramp_proportional else 0)
        self._send_breakaway_cfg()

    def _send_breakaway_cfg(self):
        self._send_cfg("BREAKAWAY", (getattr(self, "firmware_breakaway_hold_pwm", 0) or 1)
                       if getattr(self, "firmware_breakaway_assist", False) else 0)

    # The firmware calibrates the MPU6050 once, at boot. If the robot moves in that ~1.5 s (power
    # switch, ESP32 reset button) it keeps imuOK=false and never streams IMU, with a healthy sensor.
    # CFG,CALIMU,1 repeats that calibration (RAM only: no NVS, no PID) and also wakes an MPU6050
    # that browned out into sleep mode. The firmware accepts CFG only while ESTOP is latched and
    # its loop blocks meanwhile, so encoder frames stop: the reader tolerates that gap.
    IMU_CAL_STILL_SEC = 2.0
    IMU_CAL_WINDOW_SEC = 3.0
    IMU_CAL_RETRY_SEC = (5.0, 10.0, 20.0, 40.0, 60.0)

    def _imu_calibrating(self, now):
        return now < self._imu_cal_until and self._cfg_state.get("CALIMU") == "pending"

    def _maybe_recalibrate_imu(self, now):
        online, _ = imu_stream_state(
            self.enable_imu, self.connection is not None,
            self._imu_connect_time, self._last_imu_time, now,
        )
        if (online is not False or now < self._imu_cal_next or self.calibrated_vel
                or not self.safety.emergency_stop or not self.firmware_estop_confirmed
                or not self.firmware_estop or self._estop_release_pending
                or self._fault_ack_pending is not None
                or self._diag_query is not None or self._tel_query is not None
                or self._last_wheel_deltas != (0, 0)
                or now - self._last_wheel_motion_time < self.IMU_CAL_STILL_SEC):
            return False
        retry = self.IMU_CAL_RETRY_SEC[min(self._imu_cal_attempts, len(self.IMU_CAL_RETRY_SEC) - 1)]
        self._imu_cal_attempts += 1
        self.imu_recalibrations_total += 1
        self._imu_cal_next = now + self.IMU_CAL_WINDOW_SEC + retry
        self._imu_cal_until = now + self.IMU_CAL_WINDOW_SEC
        self.reader.quiet_until = self._imu_cal_until
        self.get_logger().warning(
            f"IMU silent: recalibrating the MPU6050 (attempt {self._imu_cal_attempts}); "
            "keep the robot still for 2 s"
        )
        self._send_cfg("CALIMU", 1)
        self._send_cfg("IMU", 1)  # runs after the calibration; also covers a lost connect-time CFG
        return True

    def _ramp_cfg_status(self):
        if getattr(self, "firmware_ramp_mps2", 0.0) <= 0.0:
            return "off"
        states = [self._cfg_state.get(k) for k in ("RAMP", "RAMP_PROP")]
        if "rejected" in states:
            return "rejected"
        if all(v == "accepted" for v in states):
            return "accepted"
        return "pending"

    def _positive(self, name, default):
        value = float(self.declare_parameter(name, default).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and positive")
        return value

    def _encoder_sign(self, name, default=1):
        value = self.declare_parameter(name, default).value
        if type(value) is not int or value not in (-1, 1):
            raise ValueError(f"{name} must be -1 or 1")
        return value

    def _next_sequence(self):
        with self._serial_lock:
            self.sequence = (self.sequence + 1) & 0xFFFFFFFF
            return self.sequence

    def _connect(self):
        if self._shutting_down or self.connection is not None or serial is None:
            return
        try:
            self.connection = serial.Serial(
                self.serial_port,
                self.baudrate,
                timeout=0.05,
                write_timeout=0.1,
                exclusive=True,
            )
            self.connection.reset_input_buffer()
            self.connection_error = ""
            self._reader_fault_event.clear()
            self._reader_fault_reason = ""
            self.last_packet = None
            self.last_encoder_time = None
            self.malformed_packets = 0
            self.odometry.reset_encoder_reference()
            self.safety.set_emergency_stop(True)
            self._reset_calibrated_vel()
            self._cal_status={}
            self.firmware_estop = True
            self.firmware_fault = "UNKNOWN"
            self._estop_release_pending = False
            self._diag_query = None
            self._fault_ack_pending = None
            self._fault_ack_seq = None
            self._tel_query = None
            self._tel_query_time = 0.0
            self._tel_last_received_time = None
            self._tel_last_seq = None
            self.last_telemetry = None
            self._last_wheel_deltas = (0, 0)
            self._imu_connect_time = time.monotonic()
            self._last_imu_time = None
            self._raw_wheel_mps = (0.0, 0.0)
            self._est_wheel_mps = (0.0, 0.0)
            self.gyro_bias.reset()
            self.fault_reason = "connected: clear emergency stop after encoder is online"
            self.left_target = self.right_target = 0.0
            self._write(stop_command(self._next_sequence()))
            self._write(emergency_stop_command(
                self._next_sequence(), self.safety.emergency_stop,
            ))
            self._send_firmware_config()
            if self.connection is None:
                return
            connection = self.connection
            self.reader = SerialReader(
                connection, self.counter_bits, self.max_malformed_packets,
                self.encoder_timeout,
                lambda reason: self._reader_fault(connection, reason),
                calibrated_status=self.calibrated_vel,
            )
            self.reader.start()
            if not self.calibrated_vel:
                self._query_firmware_diag(time.monotonic())
            self.get_logger().info(
                f"Connected to {self.serial_port} at {self.baudrate} baud"
            )
        except Exception as error:
            if self.connection is not None:
                self._disconnect(error)
            message = str(error)
            if message != self.connection_error:
                self.get_logger().warning(
                    f"Serial connection unavailable: {message}"
                )
            self.connection_error = message

    def _disconnect(self, reason):
        self.safety.set_emergency_stop(True)
        self._reset_calibrated_vel()
        self._cal_status={}
        self.firmware_estop = True
        self.firmware_estop_confirmed = False
        self.firmware_fault = "UNKNOWN"
        self._estop_release_pending = False
        self._diag_query = None
        self._fault_ack_pending = None
        self._fault_ack_seq = None
        self._tel_query = None
        self._tel_query_time = 0.0
        self._tel_last_received_time = None
        self._tel_last_seq = None
        self.last_telemetry = None
        self._last_wheel_deltas = (0, 0)
        self._raw_wheel_mps = (0.0, 0.0)
        self._est_wheel_mps = (0.0, 0.0)
        self._spin_sync = None
        # No link, no firmware config: /hardware/status must not keep reporting "accepted".
        self._cfg_state = {}
        self._cfg_seq = {}
        reader, self.reader = self.reader, None
        if reader is not None:
            reader.stop()
            self.malformed_packets = reader.malformed_consecutive
            self.malformed_total += reader.malformed_total
            self.startup_rejected_total += reader.startup_rejected_total
            self.boot_change_total += reader.startup_boot_change_total
            self.max_serial_callback_gap_ms = max(
                self.max_serial_callback_gap_ms, reader.max_serial_callback_gap_ms)
            self.max_packet_backlog = max(self.max_packet_backlog, reader.max_packet_backlog)
        with self._serial_lock:
            connection, self.connection = self.connection, None
            if connection is not None:
                for command in (stop_command(self._next_sequence()),
                                emergency_stop_command(self._next_sequence(), True)):
                    if not getattr(connection, "is_open", True):
                        break
                    try:
                        connection.write(command.encode("ascii"))
                    except Exception:
                        continue
                try:
                    connection.close()
                except Exception:
                    pass
        self._reader_fault_event.clear()
        self.connection_error = str(reason)
        self.last_encoder_time = None
        self.last_packet = None
        self.odometry.reset_encoder_reference()
        self.safety.set_emergency_stop(True)
        self.last_fault_time = time.time()
        self.fault_reason = f"serial disconnected: {reason}; clear required after reconnect"
        self.left_target = self.right_target = 0.0
        self.safety.motion_command_active = False
        self.get_logger().error(f"Serial disconnected: {reason}")

    def _reader_fault(self, connection, reason):
        with self._serial_lock:
            if connection is self.connection:
                self._reader_fault_reason = reason
                self._reader_fault_event.set()
                self.safety.set_emergency_stop(True)
                self.left_target = self.right_target = 0.0
                for command in (stop_command(self._next_sequence()),
                                emergency_stop_command(self._next_sequence(), True)):
                    if not getattr(connection, "is_open", True):
                        break
                    try:
                        connection.write(command.encode("ascii"))
                    except Exception:
                        continue

    def _handle_reader_fault(self):
        if not self._reader_fault_event.is_set():
            return False
        reason = self._reader_fault_reason
        self._fault(reason)
        if self.connection is not None:
            self._disconnect(reason)
        return True

    def _write(self, line):
        if self.connection is None:
            return False
        try:
            with self._serial_lock:
                if self.connection is None:
                    return False
                if ((self._shutting_down or self._reader_fault_event.is_set())
                        and (line.startswith(("VEL,", "FAULT_ACK,"))
                             or line.startswith("ESTOP,") and line.endswith((",0\n",",0,PROD\n")))):
                    return False
                data = line.encode("ascii")
                if self.connection.write(data) != len(data):
                    raise OSError("short serial write")
            return True
        except Exception as error:
            self._disconnect(error)
            return False

    def _reset_calibrated_vel(self):
        self._cal_gate="IDLE"
        self._cal_query=None

    def _query_calibrated_vel(self, now):
        sequence=self._next_sequence()
        self._cal_query=str(sequence)
        self._cal_query_time=now
        self._write(f"GET,{sequence},CAL_VEL\n")

    def _on_calibrated_status(self, fields):
        if len(fields)<2:return
        if fields[0]=="NACK":
            self.nack_total += 1
            self.last_nack_seq = int(fields[1]) if fields[1].isdigit() else None
            self.last_nack_code = fields[2] if len(fields) > 2 else "UNKNOWN"
            self.firmware_estop = True
            if self.last_nack_code not in ("NONE", "ESTOP_ACTIVE"):
                self.firmware_fault = self.last_nack_code
            if not self.safety.emergency_stop:
                self._fault("calibrated VEL rejected: "+",".join(fields))
            if fields[1]==self._cal_query:self._cal_query=None
            return
        if fields[1]!=self._cal_query:return
        self._cal_query=None
        try:
            self._cal_status=parse_calibrated_vel_status(fields)
        except ValueError as error:
            if not self.safety.emergency_stop:self._fault(str(error))
            return
        self.firmware_estop = self._cal_status["firmware_estop"] != "0"
        self.firmware_fault = self._cal_status["firmware_fault"]
        if self.safety.emergency_stop:return
        state=self._cal_status["firmware_vel_state"]
        if self._cal_gate!="IDLE":
            if (state not in ("READY","ACTIVE") or self._cal_status["firmware_estop"]!="0" or
                    self._cal_status["firmware_fault"]!="NONE"):
                self._fault("firmware calibrated VEL: "+self._cal_status["firmware_fault"])
            elif self._cal_gate=="PENDING" and state=="READY":
                self._cal_gate="READY"

    def _query_firmware_diag(self, now):
        sequence = self._next_sequence()
        self._diag_query = str(sequence)
        self._diag_query_time = now
        self._write(get_diag_command(sequence))

    def _query_firmware_tel(self, now):
        if self._tel_query is not None:
            return
        sequence = self._next_sequence()
        self._tel_query = str(sequence)
        self._tel_query_time = now
        self._write(get_tel_command(sequence))

    def _on_telemetry_status(self, status):
        seq = status.get("sequence")
        seq_str = str(seq) if seq is not None else None
        if self._tel_query is None or seq_str != self._tel_query:
            self.tel_stale_total += 1
            self.get_logger().warning(
                f"Ignoring stale or unmatched TEL status "
                f"(seq={seq_str}, expected_seq={self._tel_query})"
            )
            return
        if self._tel_last_seq is not None:
            delta_seq = (seq - self._tel_last_seq) & 0xFFFFFFFF
            if not 0 < delta_seq < 0x80000000:
                self.tel_stale_total += 1
                self._tel_query = None
                self.get_logger().warning(
                    f"Ignoring out-of-order TEL sequence {seq} (last={self._tel_last_seq})"
                )
                return
        current_boot_id = self.last_packet.boot_id if self.last_packet is not None else None
        if (
            self.last_telemetry is not None
            and current_boot_id is not None
            and self.last_telemetry.get("boot_id") == current_boot_id
        ):
            delta_ts = (status["timestamp_ms"] - self.last_telemetry["timestamp_ms"]) & 0xFFFFFFFF
            if delta_ts >= 0x80000000:
                self.tel_stale_total += 1
                self._tel_query = None
                self.get_logger().warning(
                    f"Ignoring stale TEL timestamp {status['timestamp_ms']} < {self.last_telemetry['timestamp_ms']}"
                )
                return

        self._tel_query = None
        now = time.monotonic()
        self._tel_last_received_time = now
        self._tel_last_seq = seq
        self.tel_samples_total += 1

        # TEL must NEVER substitute for DIAG or FAULT_ACK confirmation (never release ESTOP
        # and never clear UNKNOWN connect state). However, if the node is currently armed
        # and TEL reports firmware ESTOP or fault, trip safety immediately.
        if not self.safety.emergency_stop and (
            status["firmware_estop"] or status["firmware_fault"] != "NONE"
        ):
            self.firmware_estop = True
            self.firmware_fault = status["firmware_fault"]
            self._fault(
                f"firmware TEL reported ESTOP/fault active "
                f"(estop={int(status['firmware_estop'])}, fault={status['firmware_fault']})"
            )

        sample = {
            "sequence": status["sequence"],
            "timestamp_ms": status["timestamp_ms"],
            "host_time_s": round(time.time(), 6),
            "monotonic_s": round(now, 6),
            "boot_id": current_boot_id,
            "left_target_mps": status["left_target_mps"],
            "right_target_mps": status["right_target_mps"],
            "left_measured_mps": status["left_measured_mps"],
            "right_measured_mps": status["right_measured_mps"],
            "left_raw_mps": status["left_raw_mps"],
            "right_raw_mps": status["right_raw_mps"],
            "left_pwm": status["left_pwm"],
            "right_pwm": status["right_pwm"],
            "left_delta": status["left_delta"],
            "right_delta": status["right_delta"],
            "vin": status["vin"],
            "i2c_error": status["i2c_error"],
            "firmware_estop": bool(status["firmware_estop"]),
            "firmware_fault": status["firmware_fault"],
            "emergency_stop": bool(self.safety.emergency_stop),
            "left_encoder_count": self.left_count,
            "right_encoder_count": self.right_count,
        }
        self.last_telemetry = sample
        self.telemetry_publisher.publish(
            String(data=json.dumps(sample, separators=(",", ":")))
        )

    def _on_nack(self, nack):
        if nack.sequence == self._cfg_seq.get("CALIMU"):
            self._cfg_state["CALIMU"] = "rejected"  # failed calibration, not a protocol fault
            return
        if nack.sequence == self._cfg_seq.get("BREAKAWAY"):
            if self._cfg_state.get("BREAKAWAY") != "rejected":  # its ACK,REJECTED line was lost
                self._on_cfg_ack({"sequence": nack.sequence, "key": "BREAKAWAY", "ok": False})
            return  # optional feature: drive without it
        self.nack_total += 1
        self.last_nack_seq = nack.sequence
        self.last_nack_code = nack.reject_code
        self._estop_release_pending = False
        self._diag_query = None
        self._fault_ack_pending = None
        self._fault_ack_seq = None
        self._tel_query = None
        self.firmware_estop = True
        if nack.reject_code not in ("NONE", "ESTOP_ACTIVE"):
            self.firmware_fault = nack.reject_code
        self._fault(f"firmware NACK seq={nack.sequence}: {nack.reject_code}")

    def _on_cfg_ack(self, status):
        key = status.get("key")
        if key not in self._cfg_seq or status.get("sequence") != self._cfg_seq[key]:
            return  # reply to a CFG from an earlier connect / boot: not ours anymore
        ok = bool(status.get("ok"))
        self._cfg_state[key] = "accepted" if ok else "rejected"
        if key in ("RAMP", "RAMP_PROP"):
            if ok:
                value = (f"{self.firmware_ramp_mps2:.2f} m/s^2" if key == "RAMP"
                         else str(bool(self.firmware_ramp_proportional)).lower())
                self.get_logger().info(f"firmware {key} accepted: {value}")
            else:
                self.fault_reason = (
                    f"firmware rejected CFG {key} (firmware without RAMP?): flash the current "
                    "firmware or set firmware_ramp_mps2: 0; ESTOP stays latched"
                )
                self.get_logger().error(self.fault_reason)
        elif key == "BREAKAWAY" and not ok:
            if self.firmware_breakaway_assist:
                self.get_logger().error(
                    "firmware rejected CFG BREAKAWAY: old firmware (or one without hold PWM support), "
                    "or smooth_pi is off in NVS; "
                    "driving WITHOUT the breakaway assist"
                )
        elif key == "CALIMU":
            if ok:
                self.gyro_bias.reset()  # the firmware now subtracts a new bias
                self.get_logger().info("MPU6050 recalibrated")
            else:
                self.get_logger().error(
                    "MPU6050 recalibration failed: the robot moved, or the sensor does not answer "
                    "on I2C (0x68). Will retry while ESTOP is latched."
                )
        elif ok:
            self.get_logger().info(f"firmware {key} accepted")
        else:
            self.get_logger().error(f"firmware rejected CFG {key}")

    def _on_firmware_status(self, status):
        kind = status.get("kind")
        if kind == "ACK_CFG":
            self._on_cfg_ack(status)
            return
        if kind == "ACK_FAULT_ACK":
            seq_str = str(status.get("sequence")) if status.get("sequence") is not None else None
            if (
                self._fault_ack_pending is None
                or self._fault_ack_seq is None
                or status.get("acknowledged_fault") != self._fault_ack_pending
                or seq_str != self._fault_ack_seq
            ):
                self.get_logger().warning(
                    f"Ignoring stale or unmatched ACK_FAULT_ACK "
                    f"(seq={seq_str}, fault={status.get('acknowledged_fault')}, "
                    f"expected_seq={self._fault_ack_seq}, expected_fault={self._fault_ack_pending})"
                )
                return
            self._fault_ack_pending = None
            self._fault_ack_seq = None
            self.firmware_fault = "NONE"
            self.firmware_estop = True
            self._estop_release_pending = False
            self.safety.set_emergency_stop(True)
            self.fault_reason = (
                f"fault {status['acknowledged_fault']} acknowledged (ESTOP=1); "
                "clear emergency stop to arm"
            )
            self.get_logger().warning(self.fault_reason)
            return

        if kind == "TEL":
            self._on_telemetry_status(status)
            return

        seq_str = str(status.get("sequence")) if status.get("sequence") is not None else None
        if kind != "DIAG" or self._diag_query is None or seq_str != self._diag_query:
            self.get_logger().warning(
                f"Ignoring stale or unmatched {kind} status "
                f"(seq={seq_str}, expected_seq={self._diag_query})"
            )
            return

        prev_fault = self.firmware_fault
        self._diag_query = None
        self.firmware_estop = bool(status["firmware_estop"])
        self.firmware_fault = status["firmware_fault"]
        reject_code = status.get("last_reject_code")
        if reject_code and reject_code != "NONE":
            self.last_nack_code = reject_code
            if status.get("last_reject_seq") is not None:
                self.last_nack_seq = status["last_reject_seq"]

        if self._estop_release_pending:
            if not self.firmware_estop and self.firmware_fault == "NONE":
                self._estop_release_pending = False
                self.firmware_estop_confirmed = True
                self.safety.set_emergency_stop(False)
                self.fault_reason = ""
                self.get_logger().warning(
                    "Firmware ESTOP release confirmed (estop=0, fault=NONE); "
                    "waiting for a new cmd_vel"
                )
            else:
                self._estop_release_pending = False
                self.firmware_estop_confirmed = True
                self.safety.set_emergency_stop(True)
                self._fault(
                    f"firmware ESTOP/fault active "
                    f"(estop={int(self.firmware_estop)}, fault={self.firmware_fault})"
                )
            return

        if self.safety.emergency_stop:
            if self.firmware_estop:
                self.firmware_estop_confirmed = True
                if self.firmware_fault not in ("NONE", "STARTUP_ESTOP"):
                    self.fault_reason = (
                        f"firmware fault active on connect ({self.firmware_fault}); "
                        "manual acknowledgment required while stopped"
                    )
                    if self.firmware_fault != prev_fault:
                        self.get_logger().error(self.fault_reason)
            else:
                self.firmware_estop_confirmed = False
                self._fault("firmware reported ESTOP inactive when emergency stop was asserted")
            return

        # Node was armed (safety.emergency_stop is False)
        if self.firmware_estop or self.firmware_fault != "NONE":
            self.firmware_estop_confirmed = True
            self._fault(
                f"firmware ESTOP/fault active "
                f"(estop={int(self.firmware_estop)}, fault={self.firmware_fault})"
            )
        else:
            self.firmware_estop_confirmed = True

    def request_fault_ack(self, fault_name: str) -> bool:
        if self._shutting_down:
            return False
        token = (fault_name or "").strip()
        if token not in RECOVERABLE_FAULTS:
            self._fault(f"unsupported manual fault acknowledgment: {token or 'EMPTY'}")
            return False
        if self._fault_ack_pending == token:
            return True  # Idempotent: do not interrupt active 250 ms quiet window.
        now = time.monotonic()
        if self._reader_fault_event.is_set() or not self._encoder_online(now) or self.last_packet is None:
            self._fault("cannot acknowledge fault without fresh encoder feedback")
            return False
        if (not self.safety.emergency_stop or self._estop_release_pending
                or self.safety.motion_command_active
                or self.left_target != 0.0 or self.right_target != 0.0):
            self._fault("cannot acknowledge fault while emergency stop is not latched and stopped")
            return False
        if self._last_wheel_deltas != (0, 0):
            self._fault("cannot acknowledge fault while encoder indicates wheel motion")
            return False
        if self.firmware_fault not in (token, "UNKNOWN"):
            self._fault(
                f"cannot acknowledge fault {token}: active firmware_fault={self.firmware_fault}"
            )
            return False
        with self._serial_lock:
            self._send_stop()
            self._write(emergency_stop_command(self._next_sequence(), True))
            ack_seq = self._next_sequence()
            if not self._write(fault_ack_command(ack_seq, token)):
                return False
            self._fault_ack_pending = token
            self._fault_ack_seq = str(ack_seq)
            self._fault_ack_time = now
            self.fault_reason = f"waiting for firmware FAULT_ACK confirmation ({token})"
            self.get_logger().warning(
                f"Sent manual FAULT_ACK for {token} (seq={ack_seq}) while stopped and stationary"
            )
            return True

    def _on_acknowledge_fault(self, message):
        self.request_fault_ack(getattr(message, "data", ""))

    def _send_stop(self):
        if self.calibrated_vel:
            self._reset_calibrated_vel()
            self.safety.set_emergency_stop(True)
        self.left_target = self.right_target = 0.0
        self.safety.motion_command_active = False
        self._spin_sync = None  # a STOP ends any spin-start hold; the next spin starts fresh
        if self._shutting_down:
            return
        self._write(stop_command(self._next_sequence()))

    def _on_cmd_vel(self, message):
        if self._shutting_down:
            self.safety.set_emergency_stop(True)
            self._reset_calibrated_vel()
            self.left_target = self.right_target = 0.0
            self.safety.motion_command_active = False
            return
        now = time.monotonic()
        if self.connection is None or self._reader_fault_event.is_set() or not self._encoder_online(now):
            self._send_stop()
            return
        if not all(math.isfinite(v) for v in (message.linear.x, message.angular.z)):
            self._fault("non-finite cmd_vel")
            return
        with self._serial_lock:
            if self._shutting_down:
                self.safety.set_emergency_stop(True)
                self._reset_calibrated_vel()
                self.left_target = self.right_target = 0.0
                self.safety.motion_command_active = False
                return
            if self.calibrated_vel:
                if self.safety.emergency_stop:return
                if self.safety.consume_timeout(now):
                    self._send_stop();return
                if message.linear.x==0 and message.angular.z==0:
                    self._send_stop();return
                if message.linear.x!=.10 or message.angular.z!=0:
                    self._fault("calibrated VEL only accepts forward 0.10 m/s");return
                if not self.safety.accept_command(now):return
                if self._cal_gate=="IDLE":
                    self._cal_gate="PENDING"
                    if self._write(emergency_stop_command(self._next_sequence(),False,calibrated_vel=True)):
                        self._query_calibrated_vel(now)
                elif self._cal_gate in ("READY","ACTIVE"):
                    self.left_target=self.right_target=.10
                    if self._write(velocity_command(self._next_sequence(),.10,.10)):
                        self._cal_gate="ACTIVE"
                return
            if (self.safety.emergency_stop or self._estop_release_pending
                    or self.firmware_estop or self.firmware_fault != "NONE"
                    or not self.safety.accept_command(now)):
                if self._fault_ack_pending is not None:
                    # Never emit STOP over serial during the 250 ms FAULT_ACK quiet window.
                    self.left_target = self.right_target = 0.0
                    self.safety.motion_command_active = False
                    return
                if (self.safety.motion_command_active
                        or self.left_target != 0.0 or self.right_target != 0.0):
                    self._send_stop()
                return
            left_target, right_target = twist_to_wheel_velocities(
                message.linear.x,
                message.angular.z,
                self.wheel_separation,
                self.max_linear_velocity,
                self.max_angular_velocity,
                self.max_wheel_velocity,
            )
            min_w = getattr(self, "min_wheel_velocity", 0.0)
            if min_w > 0.0:
                spin_floor = min(self.max_wheel_velocity, max(min_w, 0.125))
                if (
                    abs(message.linear.x) < 0.02
                    and abs(message.angular.z) >= 0.15
                    and left_target * right_target < 0.0
                ):
                    if abs(left_target) < spin_floor:
                        left_target = math.copysign(spin_floor, left_target)
                    if abs(right_target) < spin_floor:
                        right_target = math.copysign(spin_floor, right_target)
                    left_target, right_target = self._sync_spin_start(left_target, right_target, now)
                else:
                    self._spin_sync = None
                    # Forward/reverse curve: never zero the inner wheel while driving (|linear.x| >= min_w),
                    # because one-wheel pivots stall under payload and cause left-right ping-pong stutter.
                    # Lift inner wheel to min_w and shift outer wheel (clamped to max_wheel_velocity).
                    s = 1.0 if message.linear.x >= 0.0 else -1.0
                    inner = min(left_target * s, right_target * s)
                    if abs(message.linear.x) >= min_w and inner < min_w:
                        lift = min_w - inner
                        max_w = self.max_wheel_velocity
                        left_target = s * min(max_w, max(min_w, left_target * s + lift))
                        right_target = s * min(max_w, max(min_w, right_target * s + lift))
                    else:
                        if abs(left_target) < min_w:
                            left_target = 0.0
                        if abs(right_target) < min_w:
                            right_target = 0.0
            # Firmware envelope guard:
            # 1) Overspeed: coast (0) above max(0.11, 1.45*|target|), before the firmware
            #    LEFT/RIGHT_OVERSPEED latch (measured > 2*|target| for 180 ms). This cut is also the
            #    only real speed limiter: the firmware PI sheds PWM too slowly (PWM 75 -> 0.28 m/s).
            #    Lifting the target to measured/1.45 instead let wheels run away to 0.33 m/s on a
            #    0.20 command: base 0.24-0.29 m/s, 7 cm coast past goals, nose on the DE_DO_2 wall,
            #    goal FAILED (flight 2026-12-12 14:06, 1067 lifts). Do not reintroduce the lift.
            # 2) Zero-crossing coast (PWM=0) if wheel is rolling opposite to target (< -0.015 m/s)
            #    to prevent non-ackable LEFT/RIGHT_ENCODER_SIGN (400 ms) and REVERSAL_NOT_STOPPED.
            if self.last_encoder_time is not None and now - self.last_encoder_time <= 0.25:
                raw_l, raw_r = self._raw_wheel_mps
                est_l, est_r = self._est_wheel_mps
                left_target = self._envelope_guard(left_target, raw_l, est_l)
                right_target = self._envelope_guard(right_target, raw_r, est_r)
            self.left_target, self.right_target = left_target, right_target
            self._write(velocity_command(
                self._next_sequence(), self.left_target, self.right_target,
            ))

    COAST_GUARD_RATIO = 1.45

    def _envelope_guard(self, target, raw, est):
        if abs(target) <= 0.001:
            return target
        sign = 1.0 if target > 0.0 else -1.0
        if (max(raw * sign, est * sign) > max(0.11, self.COAST_GUARD_RATIO * abs(target))
                or min(raw * sign, est * sign) < -0.015):
            return 0.0
        return target

    # Spin-start synchronisation. The wheel that must turn backward needs ~1 s (p90 2.6 s,
    # 473 spins, flight logs 2026-12-10/11) to get going: firmware REVERSAL hold (>= 150 ms
    # at standstill) + 0.20 m/s^2 reference ramp + breakaway under payload. The other wheel
    # starts at once, so an "in-place" spin pivots about the stalled wheel and the base
    # translates (median 4.8 cm, p90 12-15 cm). At HOME (wall 25.5 cm ahead) that drift put
    # the footprint on a lethal cell: RPP and BackUp both refuse to move -> goal FAILED
    # (6 of 8 HOME stalls on 2026-12-11). Hold the leading wheel at 0 until the lagging one
    # really turns its way, then release both for the rest of the spin.
    # The hold is capped: alone, the reversing wheel cannot turn the loaded base (2 s cap,
    # run 2026-12-11 21:27: 3% engaged within 0.6 s, 84/86 "Failed to make progress" were
    # spins held still). Released after the cap, both wheels start together with ~1 cm drift.
    # The cap counts only while the lagging wheel CAN receive its command: coming out of a
    # forward drive, the zero-crossing guard below zeroes it until est decays (alpha 0.18,
    # 0.6-0.9 s). Counting from the spin start spent the whole cap there (0/194 spins from
    # driving engaged within 0.8 s, flight 21:27). While it is blocked both wheels are 0, so the
    # base brakes straight instead of pivoting; SPIN_SYNC_BLOCKED_MAX_SEC bounds that phase.
    SPIN_SYNC_ENGAGE_MPS = 0.03
    SPIN_SYNC_GAP_SEC = 0.3
    SPIN_SYNC_BLOCKED_MAX_SEC = 1.0
    ZERO_CROSS_MPS = 0.015  # same threshold as the zero-crossing guard in _on_cmd_vel

    def _sync_spin_start(self, left_target, right_target, now):
        max_hold = getattr(self, "spin_sync_max_hold", 0.8)
        if max_hold <= 0.0:
            return left_target, right_target
        direction = 1 if right_target > 0.0 else -1
        state = getattr(self, "_spin_sync", None)
        if (state is None or state["dir"] != direction
                or now - state["last"] > self.SPIN_SYNC_GAP_SEC):
            state = {"dir": direction, "start": now, "last": now, "held": None,
                     "released": False, "clock": None}
        state["last"] = now
        self._spin_sync = state
        if state["released"]:
            return left_target, right_target
        if self.last_encoder_time is None or now - self.last_encoder_time > 0.25:
            return left_target, right_target  # no fresh feedback: keep the plain spin
        raw_l, raw_r = self._raw_wheel_mps
        est_l, est_r = self._est_wheel_mps
        s_l = 1.0 if left_target > 0.0 else -1.0
        s_r = 1.0 if right_target > 0.0 else -1.0
        prog_l = max(raw_l * s_l, est_l * s_l)
        prog_r = max(raw_r * s_r, est_r * s_r)
        engage = self.SPIN_SYNC_ENGAGE_MPS
        if state["held"] is None:
            if prog_l >= engage and prog_r >= engage:
                state["released"] = True
                return left_target, right_target
            if prog_r >= engage:
                state["held"] = "right"
            elif prog_l >= engage:
                state["held"] = "left"
            else:
                return left_target, right_target  # neither turning yet: start both
            self.spin_sync_holds_total += 1
        if state["held"] == "right":
            lagging = prog_l
            lag_blocked = min(raw_l * s_l, est_l * s_l) < -self.ZERO_CROSS_MPS
        else:
            lagging = prog_r
            lag_blocked = min(raw_r * s_r, est_r * s_r) < -self.ZERO_CROSS_MPS
        if lagging >= engage:
            state["released"] = True
            return left_target, right_target
        if not lag_blocked and state["clock"] is None:
            state["clock"] = now
        if state["clock"] is None:
            # Still blocked by the zero-crossing guard: this phase alone is <= 1.0 s.
            expired = now - state["start"] > self.SPIN_SYNC_BLOCKED_MAX_SEC
        else:
            expired = (now - state["clock"] > max_hold
                       or now - state["start"] > max_hold + self.SPIN_SYNC_BLOCKED_MAX_SEC)
        if expired:
            state["released"] = True
            self.spin_sync_timeouts_total += 1
            return left_target, right_target
        if state["held"] == "right":
            return left_target, 0.0
        return 0.0, right_target

    def _on_emergency_stop(self, message):
        if self._shutting_down:
            self.safety.set_emergency_stop(True)
            self._reset_calibrated_vel()
            self.left_target = self.right_target = 0.0
            return
        active = bool(message.data)
        if not active and self._imu_calibrating(time.monotonic()):
            self.fault_reason = (
                "cannot clear emergency stop yet: MPU6050 calibration running; retry in 2 s"
            )
            self.get_logger().warning(self.fault_reason)
            return
        if not active and (self._reader_fault_event.is_set() or not self._encoder_online(time.monotonic())):
            self._fault("cannot clear emergency stop without fresh encoder feedback")
            return
        if self.calibrated_vel and not active:
            if self.safety.emergency_stop:
                self.safety.set_emergency_stop(False)
                self.fault_reason="waiting for a fresh forward 0.10 m/s command"
            return  # Release firmware ESTOP atomically with production opt-in on fresh command.
        if not active:
            if self._fault_ack_pending is not None:
                self.get_logger().warning(
                    "Ignoring ESTOP release while FAULT_ACK is pending"
                )
                return
            ramp_cfg = self._ramp_cfg_status()
            if ramp_cfg == "rejected":
                self._fault(
                    "cannot clear emergency stop: firmware rejected the wheel ramp CFG "
                    "(flash the current firmware or set firmware_ramp_mps2: 0)"
                )
                return
            if ramp_cfg not in ("off", "accepted"):
                # No ACK yet for CFG RAMP/RAMP_PROP (lost frame, or release requested before the
                # reply): arming now could run the legacy ramp. Re-send while ESTOP is still
                # latched (firmware accepts CFG then) and refuse this release; retry after ACK.
                self.safety.set_emergency_stop(True)
                self.fault_reason = (
                    "cannot clear emergency stop yet: waiting for firmware ACK of CFG "
                    "RAMP/RAMP_PROP (re-sent); retry in a moment"
                )
                self.get_logger().warning(self.fault_reason)
                self._send_firmware_config()
                return
            if self._cfg_state.get("BREAKAWAY") == "pending":
                # A lost frame would keep the assist of an earlier run on (a service restart does
                # not reboot the ESP32). Repeat it before the release; it never blocks driving.
                self.get_logger().warning("no ACK for CFG BREAKAWAY yet: sent again")
                self._send_breakaway_cfg()
            self._send_stop()
            self.safety.set_emergency_stop(True)
            self._estop_release_pending = True
            self.fault_reason = "waiting for firmware ESTOP release confirmation"
            if self._write(emergency_stop_command(self._next_sequence(), False)):
                self._query_firmware_diag(time.monotonic())
            if self._reader_fault_event.is_set():
                self._estop_release_pending = False
                self.safety.set_emergency_stop(True)
                return
            self.get_logger().info(
                "Requested firmware ESTOP release; waiting for DIAG confirmation"
            )
            return
        self._estop_release_pending = False
        self._diag_query = None
        self.firmware_estop_confirmed = False
        self._send_stop()
        self.safety.set_emergency_stop(True)
        self.fault_reason = "operator emergency stop"
        if self._write(emergency_stop_command(self._next_sequence(), True)):
            self._query_firmware_diag(time.monotonic())
        if self._reader_fault_event.is_set():
            self.safety.set_emergency_stop(True)
            return
        self.get_logger().error("Software emergency stop active")

    def _watchdog(self):
        if self._shutting_down or self._handle_reader_fault():
            return
        now = time.monotonic()
        if self._imu_calibrating(now):
            return  # ESTOP is latched; the ESP32 sends nothing until the calibration ends
        if self.last_encoder_time is not None and not self._encoder_online(now):
            self.last_encoder_time = None
            self.odometry.reset_encoder_reference()
            self._fault("encoder timeout")
            if self.connection is not None:
                self._disconnect("encoder timeout")
            return
        timed_out_cmd = self.safety.consume_timeout(now)
        if timed_out_cmd:
            self.get_logger().warning("cmd_vel timeout; stopping motors")
            self._send_stop()
        if not self.calibrated_vel and self._encoder_online(now):
            if self._diag_query is not None and now - self._diag_query_time >= 0.3:
                self._diag_query = None
                self.firmware_estop_confirmed = False
                if self._estop_release_pending or not self.safety.emergency_stop:
                    self._estop_release_pending = False
                    self._fault("firmware ESTOP status confirmation timeout")
                elif self.firmware_fault == "UNKNOWN":
                    self.fault_reason = "firmware DIAG status unconfirmed (UNKNOWN); VEL locked"
                else:
                    self.fault_reason = "firmware DIAG confirmation timeout"
            if self._fault_ack_pending is not None and now - self._fault_ack_time >= 0.8:
                pending = self._fault_ack_pending
                self._fault_ack_pending = None
                self._fault_ack_seq = None
                self._fault(f"firmware FAULT_ACK confirmation timeout ({pending})")
            if self._tel_query is not None and now - self._tel_query_time >= self.tel_query_timeout:
                self._tel_query = None
                self.tel_timeout_total += 1
            if self._maybe_recalibrate_imu(now):
                return
            if (
                not timed_out_cmd
                and self.firmware_fault != "UNKNOWN"
                and self._tel_query is None
                and self._diag_query is None
                and not self._estop_release_pending
                and self._fault_ack_pending is None
                and now - self._tel_query_time >= self.tel_poll_interval
            ):
                self._query_firmware_tel(now)
        if self.calibrated_vel and self._encoder_online(now):
            if self._cal_query is not None and now-self._cal_query_time>=.3:
                self._cal_query=None
                if not self.safety.emergency_stop:self._fault("calibrated VEL status timeout")
            if self._cal_query is None and now-self._cal_query_time>=.2:
                self._query_calibrated_vel(now)

    def _encoder_online(self, now):
        received = self.reader.last_valid_time if self.reader is not None else None
        return (
            self.connection is not None and not self._reader_fault_event.is_set()
            and received is not None and now - received <= self.encoder_timeout
        )

    def _fault(self, reason):
        if reason == "encoder timeout":
            self.encoder_timeout_total += 1
        self.last_fault_time = time.time()
        self._estop_release_pending = False
        self._diag_query = None
        self._fault_ack_pending = None
        self._fault_ack_seq = None
        self._tel_query = None
        self.firmware_estop_confirmed = False
        self.safety.set_emergency_stop(True)
        self.fault_reason = reason
        self._send_stop()
        if self._write(emergency_stop_command(self._next_sequence(), True)):
            self._query_firmware_diag(time.monotonic())
        self.get_logger().error(reason)

    def _read_serial(self):
        if self._shutting_down or self._handle_reader_fault() or self.connection is None or self.reader is None:
            return
        latest = None
        fault_this_batch = False
        for event in self.reader.drain():
            if event.kind == "startup_reject":
                if self._startup_logged < 3:
                    self.get_logger().warning(f"Rejected startup serial line: {event.value}")
                    self._startup_logged += 1
                continue
            if event.kind == "malformed":
                self.get_logger().warning(f"Malformed serial packet: {event.value}")
                continue
            if event.kind == "nack":
                self._on_nack(event.value)
                if self.reader is None:
                    return
                continue
            if event.kind == "firmware_status":
                self._on_firmware_status(event.value)
                if self.reader is None:
                    return
                continue
            if event.kind == "calibrated_status":
                self._on_calibrated_status(event.value)
                if self.reader is None:return
                continue
            if event.kind == "imu":
                self._publish_imu(event.value)
                continue
            packet = event.value
            if self.last_packet is not None:
                if packet.boot_id != self.last_packet.boot_id:
                    self.boot_change_total += 1
                    self._fault("ESP32 reset detected")
                    if self.reader is None:
                        return
                    # The reboot dropped every RAM-only CFG (IMU stream, wheel ramp); the
                    # firmware boots into STARTUP_ESTOP, so it accepts them again now.
                    self._send_firmware_config()
                    self._imu_connect_time = time.monotonic()  # new stream: grace period again
                    self._last_imu_time = None
                    self.odometry.reset_encoder_reference()
                    self.gyro_bias.reset()
                    fault_this_batch = True
                else:
                    delta_seq = (packet.sequence - self.last_packet.sequence) & 0xFFFFFFFF
                    if not 0 < delta_seq < 0x80000000:
                        continue
                    self.sequence_gap_total += delta_seq - 1
            self.last_packet = packet
            self.left_count = packet.left_count
            self.right_count = packet.right_count
            try:
                update = self.odometry.update(
                    packet.left_count, packet.right_count, packet.timestamp_ms,
                )
            except ValueError as error:
                self.last_encoder_time = None
                self._fault(str(error))
                if self.reader is None:
                    return
                fault_this_batch = True
                continue
            self.last_encoder_time = event.received_ns / 1_000_000_000
            if update is not None:
                self._last_wheel_deltas = (update.delta_left, update.delta_right)
                if update.delta_left != 0 or update.delta_right != 0:
                    self._last_wheel_motion_time = event.received_ns / 1_000_000_000
                    self.gyro_bias.note_motion(event.received_ns / 1_000_000_000)
                half_track = 0.5 * self.wheel_separation
                raw_l = update.linear_velocity - half_track * update.angular_velocity
                raw_r = update.linear_velocity + half_track * update.angular_velocity
                self._raw_wheel_mps = (raw_l, raw_r)
                est_l, est_r = self._est_wheel_mps
                a_l = 0.55 if abs(raw_l) > abs(est_l) else 0.18
                a_r = 0.55 if abs(raw_r) > abs(est_r) else 0.18
                self._est_wheel_mps = (
                    est_l + a_l * (raw_l - est_l),
                    est_r + a_r * (raw_r - est_r),
                )
                latest = (update, event.received_ns)
            else:
                self._last_wheel_deltas = (0, 0)
                self._raw_wheel_mps = (0.0, 0.0)
                self._est_wheel_mps = (0.0, 0.0)
        self.malformed_packets = self.reader.malformed_consecutive
        if self._handle_reader_fault():
            return
        if (not fault_this_batch and not self._reader_fault_event.is_set() and latest is not None
                and time.monotonic_ns() - latest[1] <= self.encoder_timeout * 1_000_000_000):
            self._publish_odometry(*latest)

    def _publish_odometry(self, update, received_ns=None):
        stamp = self.get_clock().now().to_msg()
        if received_ns is not None:
            # MCU uptime gives wheel delta time, not an absolute ROS clock.
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            stamp_ns = max(0, stamp_ns - max(0, time.monotonic_ns() - received_ns))
            stamp.sec, stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        z, w = quaternion_from_yaw(update.yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = update.x
        odom.pose.pose.position.y = update.y
        odom.pose.pose.orientation.z = z
        odom.pose.pose.orientation.w = w
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.05
        odom.twist.twist.linear.x = update.linear_velocity
        odom.twist.twist.angular.z = update.angular_velocity
        odom.twist.covariance[0] = 0.005
        odom.twist.covariance[7] = 0.005
        odom.twist.covariance[35] = 0.05
        self.odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = update.x
        transform.transform.translation.y = update.y
        transform.transform.rotation.z = z
        transform.transform.rotation.w = w
        if self.publish_odom_tf:
            self.tf_broadcaster.sendTransform(transform)

    def _publish_imu(self, packet):
        if packet.ax == packet.ay == packet.az == 0.0:
            # MPU6050 reset into sleep mode (supply dip): registers read 0. Publishing that would
            # tell the EKF "not rotating"; treat it as silent so the recovery wakes the sensor.
            return
        now = time.monotonic()
        self._last_imu_time = now
        self._imu_cal_attempts = 0
        self._imu_cal_next = 0.0
        raw_gz = packet.gz * float(self.imu_yaw_sign)
        wheels_still = (
            self._last_wheel_deltas == (0, 0)
            and abs(self.left_target) <= 1e-6
            and abs(self.right_target) <= 1e-6
        )
        filtered_gz = self.gyro_bias.filter(raw_gz, now, wheels_still=wheels_still)
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = packet.gx
        msg.angular_velocity.y = packet.gy
        msg.angular_velocity.z = filtered_gz
        msg.angular_velocity_covariance[0] = 0.01
        msg.angular_velocity_covariance[4] = 0.01
        msg.angular_velocity_covariance[8] = 0.002
        msg.linear_acceleration.x = packet.ax
        msg.linear_acceleration.y = packet.ay
        msg.linear_acceleration.z = packet.az
        msg.linear_acceleration_covariance[0] = 0.04
        msg.linear_acceleration_covariance[4] = 0.04
        msg.linear_acceleration_covariance[8] = 0.04
        self.imu_publisher.publish(msg)

    def _publish_status(self):
        now = time.monotonic()
        reader = self.reader
        serial_gap_ms = max(self.max_serial_callback_gap_ms,
                            reader.max_serial_callback_gap_ms if reader else 0.0)
        packet_backlog = max(self.max_packet_backlog,
                             reader.max_packet_backlog if reader else 0)
        command_age = (
            now - self.safety.last_command_time
            if self.safety.last_command_time is not None else math.inf
        )
        received = reader.last_valid_time if reader is not None else None
        encoder_age = now - received if received is not None else math.inf
        connected = self.connection is not None
        encoder_online = self._encoder_online(now)
        imu_online, imu_age = imu_stream_state(
            self.enable_imu, connected, getattr(self, "_imu_connect_time", None),
            getattr(self, "_last_imu_time", None), now,
        )
        if imu_online is False and now - getattr(self, "_imu_warned_at", -math.inf) >= 30.0:
            self._imu_warned_at = now
            self.get_logger().warning(
                f"IMU stream silent for {imu_age:.1f} s: EKF runs on wheel odometry only. "
                "It is recalibrated automatically while the emergency stop is active and the robot "
                "stands still; if that keeps failing, check the MPU6050 I2C wiring."
            )
        if self.safety.emergency_stop:
            level, message = DiagnosticStatus.ERROR, "emergency stop active"
        elif not connected:
            level, message = DiagnosticStatus.ERROR, "serial disconnected"
        elif not encoder_online:
            level, message = DiagnosticStatus.WARN, "encoder timeout"
        elif imu_online is False:
            level, message = DiagnosticStatus.WARN, "imu stream silent"
        else:
            level, message = DiagnosticStatus.OK, "hardware online"

        status = DiagnosticStatus(
            level=level,
            name="amr_hardware/base",
            hardware_id=self.serial_port,
            message=message,
            values=[
                KeyValue(key="serial_connected", value=str(connected).lower()),
                KeyValue(key="encoder_online", value=str(encoder_online).lower()),
                KeyValue(key="encoder_age_s", value=f"{encoder_age:.3f}"),
                KeyValue(key="cmd_vel_age_s", value=f"{command_age:.3f}"),
                KeyValue(key="emergency_stop", value=str(self.safety.emergency_stop).lower()),
                KeyValue(key="firmware_estop", value=str(self.firmware_estop).lower()),
                KeyValue(key="firmware_estop_confirmed", value=str(self.firmware_estop_confirmed).lower()),
                KeyValue(key="firmware_fault", value=str(self.firmware_fault)),
                KeyValue(key="nack_total", value=str(self.nack_total)),
                KeyValue(
                    key="last_nack_seq",
                    value=str(self.last_nack_seq) if self.last_nack_seq is not None else "none",
                ),
                KeyValue(key="last_nack_code", value=str(self.last_nack_code)),
                KeyValue(key="left_encoder_count", value=str(self.left_count)),
                KeyValue(key="right_encoder_count", value=str(self.right_count)),
                KeyValue(key="left_target_mps", value=f"{self.left_target:.6f}"),
                KeyValue(key="right_target_mps", value=f"{self.right_target:.6f}"),
                KeyValue(key="imu_gz_bias_rad_s", value=f"{self.gyro_bias.bias:.6f}"),
                KeyValue(key="imu_bias_samples", value=str(self.gyro_bias.sample_count)),
                KeyValue(key="imu_online", value=(
                    "unknown" if imu_online is None else str(imu_online).lower())),
                KeyValue(key="imu_recalibrations_total", value=str(self.imu_recalibrations_total)),
                KeyValue(key="imu_age_s", value=(
                    f"{imu_age:.3f}" if imu_age is not None else "none")),
                KeyValue(
                    key="malformed_packets",
                    value=str(reader.malformed_consecutive if reader else self.malformed_packets),
                ),
                KeyValue(key="malformed_total", value=str(
                    self.malformed_total + (reader.malformed_total if reader else 0))),
                KeyValue(key="malformed_consecutive", value=str(
                    reader.malformed_consecutive if reader else self.malformed_packets)),
                KeyValue(key="startup_rejected_total", value=str(
                    self.startup_rejected_total + (reader.startup_rejected_total if reader else 0))),
                KeyValue(key="encoder_timeout_total", value=str(self.encoder_timeout_total)),
                KeyValue(key="sequence_gap_total", value=str(self.sequence_gap_total)),
                KeyValue(key="boot_change_total", value=str(
                    self.boot_change_total + (reader.startup_boot_change_total if reader else 0))),
                KeyValue(key="max_serial_callback_gap_ms", value=f"{serial_gap_ms:.1f}"),
                KeyValue(key="max_packet_backlog", value=str(packet_backlog)),
                KeyValue(key="last_fault_time", value=(
                    f"{self.last_fault_time:.3f}" if self.last_fault_time is not None else "none")),
                KeyValue(key="serial_error", value=self.connection_error),
                KeyValue(key="fault_reason", value=self.fault_reason),
                KeyValue(key="last_encoder_timestamp_ms", value=(
                    str(self.last_packet.timestamp_ms) if self.last_packet else "none"
                )),
                KeyValue(key="boot_id", value=(
                    str(self.last_packet.boot_id) if self.last_packet else "none"
                )),
                KeyValue(key="tel_samples_total", value=str(self.tel_samples_total)),
                KeyValue(key="tel_stale_total", value=str(self.tel_stale_total)),
                KeyValue(key="tel_timeout_total", value=str(self.tel_timeout_total)),
                KeyValue(key="firmware_ramp_mps2", value=f"{self.firmware_ramp_mps2:.2f}"),
                KeyValue(key="firmware_ramp_proportional", value=str(
                    bool(self.firmware_ramp_proportional)).lower()),
                KeyValue(key="firmware_ramp_cfg", value=self._ramp_cfg_status()),
                KeyValue(key="firmware_breakaway_assist", value=str(
                    bool(self.firmware_breakaway_assist)).lower()),
                KeyValue(key="firmware_breakaway_hold_pwm", value=str(self.firmware_breakaway_hold_pwm)),
                KeyValue(key="firmware_breakaway_cfg", value=self._cfg_state.get("BREAKAWAY", "pending")),
                KeyValue(key="spin_sync_max_hold_sec", value=f"{self.spin_sync_max_hold:.2f}"),
                KeyValue(key="spin_sync_holds_total", value=str(self.spin_sync_holds_total)),
                KeyValue(key="spin_sync_timeouts_total", value=str(self.spin_sync_timeouts_total)),
            ],
        )
        diagnostics = DiagnosticArray()
        if self.calibrated_vel:
            status.values.extend(KeyValue(key=k,value=v) for k,v in self._cal_status.items())
        diagnostics.header.stamp = self.get_clock().now().to_msg()
        diagnostics.status = [status]
        self.status_publisher.publish(diagnostics)

    def shutdown_hardware(self) -> bool:
        self._shutting_down = True
        self.safety.set_emergency_stop(True)
        self._reset_calibrated_vel()
        self.left_target = self.right_target = 0.0
        self.safety.motion_command_active = False

        reader, self.reader = self.reader, None
        if reader is not None:
            reader.stop()

        with self._serial_lock:
            self.safety.set_emergency_stop(True)
            self._reset_calibrated_vel()
            self.left_target = self.right_target = 0.0
            self.safety.motion_command_active = False
            connection, self.connection = self.connection, None
            if connection is None:
                if not self.shutdown_estop_sent:
                    self.fault_reason = (
                        "shutdown: software emergency stop latched; "
                        "serial disconnected before shutdown ESTOP"
                    )
                return self.shutdown_estop_sent

            stop_ok = False
            estop_ok = False
            try:
                if getattr(connection, "is_open", True):
                    stop_data = stop_command(self._next_sequence()).encode("ascii")
                    try:
                        if connection.write(stop_data) != len(stop_data):
                            raise OSError("short serial write on STOP")
                        stop_ok = True
                    except Exception as error:
                        self.get_logger().error(
                            f"Failed to send STOP during shutdown: {error}"
                        )
                if getattr(connection, "is_open", True):
                    estop_data = emergency_stop_command(
                        self._next_sequence(), True,
                    ).encode("ascii")
                    try:
                        if connection.write(estop_data) != len(estop_data):
                            raise OSError("short serial write on ESTOP")
                        estop_ok = True
                    except Exception as error:
                        self.get_logger().error(
                            f"Failed to send ESTOP during shutdown: {error}"
                        )
            finally:
                try:
                    connection.close()
                except Exception:
                    pass

            self.shutdown_estop_sent = estop_ok
            if estop_ok and stop_ok:
                self.fault_reason = "shutdown: STOP and ESTOP,1 sent"
            elif estop_ok:
                self.fault_reason = "shutdown: ESTOP,1 sent (STOP write failed)"
            else:
                self.fault_reason = (
                    "shutdown: software emergency stop latched; "
                    "firmware ESTOP unconfirmed"
                )
            return estop_ok


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.shutdown_hardware()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except KeyboardInterrupt:
            pass
