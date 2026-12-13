"""Bounded USB encoder reader; no ROS calls or motor commands in this worker."""

from dataclasses import dataclass
from queue import Empty, Full, Queue
from threading import Event, Thread, current_thread
import time

from .protocol import (
    LineBuffer,
    parse_encoder_packet,
    parse_firmware_status_packet,
    parse_imu_packet,
    parse_nack_packet,
)


@dataclass(frozen=True)
class SerialEvent:
    kind: str
    value: object
    received_ns: int = 0


class SerialReader:
    def __init__(self, connection, counter_bits, malformed_limit, encoder_timeout,
                 on_fault, queue_size=64, sync_seconds=5.0, sync_reject_limit=16,
                 sync_frames=3, calibrated_status=False):
        self.connection = connection
        self.counter_bits = counter_bits
        self.malformed_limit = malformed_limit
        self.encoder_timeout = encoder_timeout
        self.on_fault = on_fault
        self.events = Queue(maxsize=queue_size)
        self.stop_requested = Event()
        self.thread = Thread(target=self._run, name="amr-encoder-reader", daemon=True)
        self.sync_seconds = sync_seconds
        self.sync_reject_limit = sync_reject_limit
        self.sync_frames = sync_frames
        self.synced = False
        self._sync_streak = 0
        self._sync_last_packet = None
        self.startup_boot_change_total = 0
        self.start_time = time.monotonic()
        self.last_valid_time = None
        # Until this monotonic time a missing encoder frame is expected (the ESP32 loop blocks
        # ~1.5 s while it recalibrates the MPU6050). Only set while ESTOP is latched.
        self.quiet_until = 0.0
        self.previous_packet = None
        self.malformed_total = 0
        self.malformed_consecutive = 0
        self.nack_total = 0
        self.last_nack = None
        self.startup_rejected_total = 0
        self.duplicate_total = 0
        self.max_serial_callback_gap_ms = 0.0
        self.max_packet_backlog = 0
        self.fault_reason = None
        self._last_data_time = None
        self.calibrated_status = calibrated_status
        self._lines = LineBuffer(255)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_requested.set()
        if self.thread.is_alive() and self.thread is not current_thread():
            self.thread.join(timeout=0.5)
        return not self.thread.is_alive()

    def drain(self):
        events = []
        while True:
            try:
                events.append(self.events.get_nowait())
            except Empty:
                return events

    def _enqueue(self, event):
        try:
            self.events.put_nowait(event)
            self.max_packet_backlog = max(self.max_packet_backlog, self.events.qsize())
            return True
        except Full:
            self._trip("encoder queue overflow")
            return False

    def _trip(self, reason):
        if self.fault_reason is None and not self.stop_requested.is_set():
            self.fault_reason = reason
            self.stop_requested.set()
            self.on_fault(reason)

    def _accept_line(self, raw, received_ns):
        try:
            if raw is None:
                raise ValueError("serial line exceeds framing limit")
            if raw.startswith(b"NACK,"):
                nack = parse_nack_packet(raw.decode("ascii"))
                self.nack_total += 1
                self.last_nack = nack
                if self.calibrated_status:
                    self._enqueue(
                        SerialEvent(
                            "calibrated_status",
                            ["NACK", str(nack.sequence), nack.reject_code],
                            received_ns,
                        )
                    )
                else:
                    self._enqueue(SerialEvent("nack", nack, received_ns))
                return  # NACK replies are valid control responses, not malformed encoder packets.
            if self.calibrated_status and raw.startswith(b"CAL_VEL,"):
                fields = raw.decode("ascii").strip().split(",")
                self._enqueue(SerialEvent("calibrated_status", fields, received_ns))
                return  # Status replies must never count as encoder progress.
            if raw.startswith((b"DIAG,", b"TEL,", b"STAT,", b"ACK,")):
                status = parse_firmware_status_packet(raw.decode("ascii"))
                self._enqueue(SerialEvent("firmware_status", status, received_ns))
                return  # Firmware status replies must never refresh encoder progress.
            if raw.startswith(b"IMU,"):
                imu_pkt = parse_imu_packet(raw.decode("ascii"))
                self._enqueue(SerialEvent("imu", imu_pkt, received_ns))
                return  # IMU frames must never refresh encoder progress.
            packet = parse_encoder_packet(raw.decode("ascii"))
            bound = 1 << (self.counter_bits - 1)
            if not all(-bound <= count < bound for count in (packet.left_count, packet.right_count)):
                raise ValueError("count outside configured counter width")
        except (UnicodeDecodeError, ValueError) as error:
            self.malformed_total += 1
            if not self.synced:
                self._sync_streak = 0
                self._sync_last_packet = None
                self.startup_rejected_total += 1
                self._enqueue(SerialEvent("startup_reject", str(error)))
                if self.startup_rejected_total >= self.sync_reject_limit:
                    self._trip("serial synchronization rejected too many lines")
            else:
                self.malformed_consecutive += 1
                self._enqueue(SerialEvent("malformed", str(error)))
                if self.malformed_consecutive >= self.malformed_limit:
                    self._trip("too many malformed packets")
            return

        if not self.synced:
            previous = self._sync_last_packet
            if previous is not None and packet.boot_id != previous.boot_id:
                self.startup_boot_change_total += 1
            sequence_delta = ((packet.sequence - previous.sequence) & 0xFFFFFFFF) if previous else 0
            timestamp_delta = ((packet.timestamp_ms - previous.timestamp_ms) & 0xFFFFFFFF) if previous else 0
            self._sync_streak = (self._sync_streak + 1 if previous is not None
                                 and packet.boot_id == previous.boot_id
                                 and sequence_delta == 1
                                 and 0 < timestamp_delta < 0x80000000 else 1)
            self._sync_last_packet = packet
            if self._sync_streak < self.sync_frames:
                return
        if self.previous_packet is not None and packet.boot_id == self.previous_packet.boot_id:
            sequence_delta = (packet.sequence - self.previous_packet.sequence) & 0xFFFFFFFF
            if not 0 < sequence_delta < 0x80000000:
                self.duplicate_total += 1
                return
        if not self._enqueue(SerialEvent("packet", packet, received_ns)):
            return
        self.synced = True
        self.malformed_consecutive = 0
        self.previous_packet = packet
        self.last_valid_time = received_ns / 1_000_000_000

    def _encoder_timed_out(self, now):
        return (self.last_valid_time is not None and now >= self.quiet_until
                and now - self.last_valid_time > self.encoder_timeout)

    def _run(self):
        while not self.stop_requested.is_set():
            try:
                chunk = self.connection.read(256)
            except Exception as error:
                if not self.stop_requested.is_set():
                    self._trip(f"serial read failed: {error}")
                return
            now = time.monotonic()
            if chunk:
                if self._last_data_time is not None:
                    gap = (now - self._last_data_time) * 1000
                    self.max_serial_callback_gap_ms = max(self.max_serial_callback_gap_ms, gap)
                self._last_data_time = now
                if self._encoder_timed_out(now):
                    self._trip("encoder timeout")
                    return
                received_ns = time.monotonic_ns()
                for raw in self._lines.feed(chunk):
                    self._accept_line(raw, received_ns)
                    if self.stop_requested.is_set():
                        return
            if not self.synced and now - self.start_time > self.sync_seconds:
                self._trip("serial synchronization timeout")
            elif self._encoder_timed_out(now):
                self._trip("encoder timeout")
