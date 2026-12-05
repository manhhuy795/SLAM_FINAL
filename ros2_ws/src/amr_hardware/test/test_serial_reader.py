"""Serial worker tests use a fake transport and never send motor commands."""

from queue import Empty, Queue
import time
import unittest

from amr_hardware.serial_reader import SerialReader


class FakeSerial:
    def __init__(self):
        self.input = Queue()
        self.pending = b""
        self.pause_next_read = 0.0

    def feed(self, data):
        self.input.put(data)

    def read(self, size):
        if not self.pending:
            try:
                self.pending = self.input.get(timeout=0.01)
            except Empty:
                return b""
        chunk, self.pending = self.pending[:size], self.pending[size:]
        if self.pause_next_read:
            delay, self.pause_next_read = self.pause_next_read, 0.0
            time.sleep(delay)
        return chunk


def enc(sequence, timestamp, boot=42):
    return f"ENC,{boot},{sequence},10,-10,{timestamp}\n".encode("ascii")


def wait_for(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.005)
    return False


class SerialReaderTest(unittest.TestCase):
    def test_calibrated_status_interleaves_without_refreshing_encoder(self):
        transport,reader,faults=self.make_reader(calibrated_status=True)
        transport.feed(enc(1,50))
        self.assertTrue(wait_for(lambda: reader.synced))
        last=reader.last_valid_time
        status=b"CAL_VEL,7,ACTIVE,200,0,NONE,12.400,0,0,FEEDBACK,0.10000,0.09500,33,22,0.25000,0,FEEDBACK,0.10000,0.09700,38,23,0.10000,0,1200\n"
        transport.feed(status+b"NACK,8,ESTOP_ACTIVE\n")
        self.assertTrue(wait_for(lambda: reader.events.qsize()>=3))
        messages=[e.value for e in reader.drain() if e.kind=="calibrated_status"]
        self.assertEqual([msg[:3] for msg in messages],[["CAL_VEL","7","ACTIVE"],["NACK","8","ESTOP_ACTIVE"]])
        self.assertEqual(reader.last_valid_time,last)
        self.assertEqual(reader.nack_total, 1)
        self.assertEqual(reader.malformed_total, 0)
        self.assertFalse(faults)

    def test_normal_mode_nack_and_diag_are_not_counted_as_malformed(self):
        transport, reader, faults = self.make_reader(calibrated_status=False)
        transport.feed(enc(1, 50))
        self.assertTrue(wait_for(lambda: reader.synced))
        last = reader.last_valid_time
        transport.feed(
            b"NACK,11,CMD_TIMEOUT_500MS\n"
            b"NACK,12,ESTOP_ACTIVE\n"
            b"DIAG,13,12,ESTOP_ACTIVE,1,0,0,CMD_TIMEOUT_500MS,1,0,0,0\n"
            b"ACK,14,FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1\n"
        )
        self.assertTrue(wait_for(lambda: reader.events.qsize() >= 5))
        events = reader.drain()
        kinds = [e.kind for e in events]
        self.assertEqual(
            kinds,
            ["packet", "nack", "nack", "firmware_status", "firmware_status"],
        )
        self.assertEqual(reader.nack_total, 2)
        self.assertEqual(reader.last_nack.sequence, 12)
        self.assertEqual(reader.last_nack.reject_code, "ESTOP_ACTIVE")
        self.assertEqual(reader.malformed_total, 0)
        self.assertEqual(reader.malformed_consecutive, 0)
        self.assertEqual(reader.last_valid_time, last)
        self.assertFalse(faults)

        # Malformed NACK still increments malformed_total
        transport.feed(b"NACK,15\n")
        self.assertTrue(wait_for(lambda: reader.malformed_total == 1))
        self.assertEqual(reader.nack_total, 2)

    def make_reader(self, **kwargs):
        transport = FakeSerial()
        faults = []
        reader = SerialReader(transport, 32, kwargs.pop("malformed_limit", 5),
                              kwargs.pop("encoder_timeout", 0.5), faults.append,
                              sync_frames=kwargs.pop("sync_frames", 1), **kwargs)
        reader.start()
        self.addCleanup(reader.stop)
        return transport, reader, faults

    def test_partial_startup_garbage_fragment_and_strict_normal_mode(self):
        transport, reader, faults = self.make_reader()
        transport.feed(b"89,-3,0,3019724\nboot banner\nENC,42,1,10,")
        transport.feed(b"-10,1000\n")
        self.assertTrue(wait_for(lambda: reader.synced))
        self.assertEqual(reader.startup_rejected_total, 2)
        self.assertEqual([event.value.sequence for event in reader.drain()
                          if event.kind == "packet"], [1])
        transport.feed(b"boot banner\n")
        self.assertTrue(wait_for(lambda: reader.malformed_total == 3))
        self.assertEqual(reader.malformed_consecutive, 1)
        self.assertFalse(faults)

    def test_default_sync_waits_for_stable_boot_and_three_frames(self):
        transport, reader, faults = self.make_reader(sync_frames=3)
        transport.feed(enc(1, 50) + b"partial\n" + enc(2, 100)
                       + enc(1, 10, boot=7) + enc(2, 60, boot=7))
        self.assertTrue(wait_for(lambda: reader.startup_boot_change_total == 1))
        self.assertFalse(reader.synced)
        transport.feed(enc(3, 110, boot=7))
        self.assertTrue(wait_for(lambda: reader.synced))
        self.assertEqual([e.value.sequence for e in reader.drain() if e.kind == "packet"], [3])
        self.assertEqual(reader.startup_rejected_total, 1)
        self.assertFalse(faults)

    def test_duplicate_gap_wrap_and_boot_change_keep_packet_order(self):
        transport, reader, faults = self.make_reader()
        transport.feed(enc(0xFFFFFFFF, 0xFFFFFFF0) + enc(0, 34)
                       + enc(0, 34) + enc(3, 184) + enc(1, 10, boot=7))
        self.assertTrue(wait_for(lambda: reader.events.qsize() == 4))
        packets = [event.value for event in reader.drain() if event.kind == "packet"]
        self.assertEqual([(p.boot_id, p.sequence) for p in packets],
                         [(42, 0xFFFFFFFF), (42, 0), (42, 3), (7, 1)])
        self.assertEqual(reader.duplicate_total, 1)
        self.assertEqual((packets[1].timestamp_ms - packets[0].timestamp_ms) & 0xFFFFFFFF, 50)
        self.assertFalse(faults)

    def test_executor_pause_keeps_ordered_bounded_samples(self):
        transport, reader, faults = self.make_reader(queue_size=32)
        for sequence in range(1, 25):
            transport.feed(enc(sequence, sequence * 50))
            time.sleep(0.05)
        self.assertEqual(reader.events.qsize(), 24)
        events = reader.drain()
        self.assertEqual([e.value.sequence for e in events], list(range(1, 25)))
        self.assertGreater(events[-1].received_ns - events[0].received_ns, 1_000_000_000)
        self.assertGreaterEqual(reader.max_packet_backlog, 24)
        self.assertFalse(faults)

    def test_overflow_and_timeout_trip_without_unbounded_queue(self):
        transport, reader, faults = self.make_reader(queue_size=2)
        transport.feed(enc(1, 50) + enc(2, 100) + enc(3, 150))
        self.assertTrue(wait_for(lambda: bool(faults)))
        self.assertEqual(faults, ["encoder queue overflow"])
        self.assertEqual(reader.events.qsize(), 2)
        transport2, reader2, faults2 = self.make_reader(encoder_timeout=0.1)
        transport2.feed(enc(1, 50))
        self.assertTrue(wait_for(lambda: reader2.synced))
        self.assertTrue(wait_for(lambda: bool(faults2)))
        self.assertEqual(faults2, ["encoder timeout"])

    def test_delayed_reader_rejects_buffered_history(self):
        transport, reader, faults = self.make_reader()
        transport.feed(enc(1, 50))
        self.assertTrue(wait_for(lambda: reader.synced))
        transport.pause_next_read = 1.2
        transport.feed(enc(2, 100) + enc(3, 150))
        self.assertTrue(wait_for(lambda: bool(faults), timeout=2.0))
        self.assertEqual(faults, ["encoder timeout"])
        self.assertEqual([e.value.sequence for e in reader.drain() if e.kind == "packet"], [1])
        self.assertGreater(reader.max_serial_callback_gap_ms, 1000)

    def test_startup_sync_is_bounded_and_worker_stops_for_reconnect(self):
        transport, reader, faults = self.make_reader(sync_reject_limit=2)
        transport.feed(b"partial\nnoise\n")
        self.assertTrue(wait_for(lambda: bool(faults)))
        self.assertEqual(faults, ["serial synchronization rejected too many lines"])
        self.assertTrue(reader.stop())
        transport2, reader2, faults2 = self.make_reader()
        transport2.feed(enc(1, 50, boot=99))
        self.assertTrue(wait_for(lambda: reader2.synced))
        self.assertFalse(faults2)
        _, _, faults3 = self.make_reader(sync_seconds=0.05)
        self.assertTrue(wait_for(lambda: bool(faults3)))
        self.assertEqual(faults3, ["serial synchronization timeout"])


if __name__ == "__main__":
    unittest.main()
