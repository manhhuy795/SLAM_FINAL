import math
import unittest

from amr_hardware.kinematics import (
    EncoderOdometry,
    encoder_delta,
    twist_to_wheel_velocities,
)
from amr_hardware.protocol import (
    emergency_stop_command,
    fault_ack_command,
    get_diag_command,
    get_tel_command,
    parse_encoder_packet,
    parse_firmware_status_packet,
    parse_nack_packet,
    LineBuffer,
    stop_command,
    velocity_command,
)
from amr_hardware.safety import SafetyState


class KinematicsTest(unittest.TestCase):
    def make_odometry(self):
        return EncoderOdometry(
            wheel_radius=0.1,
            wheel_separation=0.5,
            ticks_per_revolution=100,
            max_ticks_per_second=10000,
        )

    def test_twist_to_wheel_velocity_and_limits(self):
        left, right = twist_to_wheel_velocities(1.0, 2.0, 0.25, 0.22, 1.0)
        self.assertAlmostEqual(left, 0.095)
        self.assertAlmostEqual(right, 0.345)

    def test_straight_odometry(self):
        odometry = self.make_odometry()
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(100, 100, 2000)
        self.assertAlmostEqual(update.x, 2 * math.pi * 0.1)
        self.assertAlmostEqual(update.y, 0.0)
        self.assertAlmostEqual(update.yaw, 0.0)

    def test_measured_per_wheel_cpr_and_opposite_raw_encoder_direction(self):
        odometry = EncoderOdometry(0.0325, 0.25, 899.95, right_encoder_sign=-1,
                                   right_ticks_per_revolution=895.0)
        odometry.update(0, 0, 1000)
        update = odometry.update(89995, -89500, 11000)
        self.assertAlmostEqual(update.x, 100 * math.pi * 0.065)
        self.assertAlmostEqual(update.yaw, 0.0)
        update = odometry.update(89995, -90395, 12000)
        self.assertAlmostEqual(update.yaw, math.pi * 0.065 / 0.25)

    def test_measured_cpr_and_opposite_raw_encoder_direction(self):
        expected = 2 * math.pi * 0.0325
        for right_sign, right_count in ((1, 893), (-1, -893)):
            with self.subTest(right_sign=right_sign):
                odometry = EncoderOdometry(0.0325, 0.25, 893,
                                            right_encoder_sign=right_sign)
                odometry.update(0, 0, 1000)
                update = odometry.update(893, right_count, 2000)
                self.assertAlmostEqual(update.x, expected, places=6)
                self.assertAlmostEqual(update.y, 0.0)
                self.assertAlmostEqual(update.yaw, 0.0)
                self.assertEqual((update.delta_left, update.delta_right), (893, 893))

    def test_production_robot_forward_motion_with_real_ticks(self):
        # In physical production 0.10 m/s run: LEFT = +557 ticks, RIGHT = -546 ticks
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(557, -546, 2000)
        self.assertIsNotNone(update)
        self.assertEqual((update.delta_left, update.delta_right), (557, 546))
        self.assertGreater(update.x, 0.11)  # forward distance > 0
        self.assertLess(abs(update.y), 0.001)  # Lateral deviation < 1 mm
        self.assertGreater(update.linear_velocity, 0.11)
        # Verify no false massive yaw (yaw rate should be negligible since speeds are roughly matched)
        self.assertLess(abs(update.yaw), 0.02)
        self.assertLess(abs(update.angular_velocity), 0.02)

    def test_production_robot_equal_forward_no_false_yaw(self):
        # When both wheels rotate forward by exactly 1 revolution (LEFT: +937, RIGHT: -937)
        expected_dist = 2 * math.pi * 0.0325
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(937, -937, 2000)
        self.assertEqual((update.delta_left, update.delta_right), (937, 937))
        self.assertAlmostEqual(update.x, expected_dist, places=6)
        self.assertAlmostEqual(update.y, 0.0, places=6)
        self.assertAlmostEqual(update.yaw, 0.0, places=6)
        self.assertAlmostEqual(update.linear_velocity, expected_dist / 1.0, places=6)
        self.assertAlmostEqual(update.angular_velocity, 0.0, places=6)

    def test_production_robot_reverse_motion(self):
        # Reverse motion: left counts decrease (-500), right counts increase (+500)
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(-500, 500, 2000)
        self.assertEqual((update.delta_left, update.delta_right), (-500, -500))
        self.assertLess(update.x, 0.0)
        self.assertAlmostEqual(update.y, 0.0, places=6)
        self.assertAlmostEqual(update.yaw, 0.0, places=6)
        self.assertLess(update.linear_velocity, 0.0)
        self.assertAlmostEqual(update.angular_velocity, 0.0, places=6)

    def test_production_robot_turn_left(self):
        # Turning left in place (CCW): left wheel goes reverse (delta_left = -200),
        # right wheel goes forward (delta_right = +200).
        # Packet ticks: left = -200, right = -200 (since right forward is negative ticks!)
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(-200, -200, 2000)
        self.assertEqual((update.delta_left, update.delta_right), (-200, 200))
        self.assertAlmostEqual(update.x, 0.0, places=6)
        self.assertAlmostEqual(update.y, 0.0, places=6)
        self.assertGreater(update.yaw, 0.0)  # Counter-clockwise rotation > 0
        self.assertAlmostEqual(update.linear_velocity, 0.0, places=6)
        self.assertGreater(update.angular_velocity, 0.0)

    def test_production_robot_turn_right(self):
        # Turning right in place (CW): left wheel goes forward (delta_left = +200),
        # right wheel goes reverse (delta_right = -200).
        # Packet ticks: left = +200, right = +200 (since right reverse is positive ticks!)
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        self.assertIsNone(odometry.update(0, 0, 1000))
        update = odometry.update(200, 200, 2000)
        self.assertEqual((update.delta_left, update.delta_right), (200, -200))
        self.assertAlmostEqual(update.x, 0.0, places=6)
        self.assertAlmostEqual(update.y, 0.0, places=6)
        self.assertLess(update.yaw, 0.0)  # Clockwise rotation < 0
        self.assertAlmostEqual(update.linear_velocity, 0.0, places=6)
        self.assertLess(update.angular_velocity, 0.0)

    def test_production_robot_encoder_rollover(self):
        # 32-bit signed counter rollover when driving forward:
        # Left wraps from 2147483646 to -2147483647 (delta = +3)
        # Right wraps from -2147483646 to 2147483647 (delta = -3, with sign -1 becomes +3)
        odometry = EncoderOdometry(
            wheel_radius=0.0325,
            wheel_separation=0.25,
            ticks_per_revolution=937.0,
            left_encoder_sign=1,
            right_encoder_sign=-1,
        )
        odometry.update(2147483646, -2147483646, 1000)
        rollover = odometry.update(-2147483647, 2147483647, 1100)
        self.assertEqual((rollover.delta_left, rollover.delta_right), (3, 3))
        self.assertGreater(rollover.x, 0.0)
        self.assertAlmostEqual(rollover.y, 0.0, places=6)
        self.assertAlmostEqual(rollover.yaw, 0.0, places=6)

    def test_normalized_backward_and_turn(self):
        odometry = EncoderOdometry(0.0325, 0.25, 893,
                                    right_encoder_sign=-1)
        odometry.update(0, 0, 1000)
        backward = odometry.update(-100, 100, 2000)
        self.assertLess(backward.x, 0)
        self.assertLess(backward.linear_velocity, 0)
        turn = odometry.update(0, 200, 3000)
        self.assertEqual((turn.delta_left, turn.delta_right), (100, -100))
        self.assertNotEqual(turn.yaw, 0)
        self.assertAlmostEqual(turn.linear_velocity, 0.0)

    def test_encoder_signs_reject_non_integer_and_unsupported_values(self):
        for sign in (0, 2, -2, 1.0, True, "-1"):
            for parameter in ("left_encoder_sign", "right_encoder_sign"):
                with self.subTest(sign=sign, parameter=parameter), self.assertRaises(ValueError):
                    EncoderOdometry(0.0325, 0.25, 893, **{parameter: sign})

    def test_inverted_encoder_rollover_and_reset_rebaseline(self):
        odometry = EncoderOdometry(0.0325, 0.25, 893,
                                    right_encoder_sign=-1)
        odometry.update(2147483646, -2147483646, 1000)
        rollover = odometry.update(-2147483647, 2147483647, 1100)
        self.assertEqual((rollover.delta_left, rollover.delta_right), (3, 3))
        previous_x = rollover.x
        odometry.reset_encoder_reference()  # ESP32 boot change re-baselines raw counters.
        self.assertIsNone(odometry.update(0, 0, 10))
        self.assertEqual(odometry.x, previous_x)
        resumed = odometry.update(10, -10, 110)
        self.assertEqual((resumed.delta_left, resumed.delta_right), (10, 10))
        self.assertGreater(resumed.x, previous_x)

    def test_turn_in_place(self):
        odometry = self.make_odometry()
        odometry.update(0, 0, 1000)
        update = odometry.update(-25, 25, 2000)
        self.assertAlmostEqual(update.x, 0.0)
        self.assertAlmostEqual(update.y, 0.0)
        self.assertGreater(update.yaw, 0.0)

    def test_arc(self):
        odometry = self.make_odometry()
        odometry.update(0, 0, 1000)
        update = odometry.update(50, 100, 2000)
        angle = math.pi / 5
        radius = 0.75
        self.assertAlmostEqual(update.x, radius * math.sin(angle))
        self.assertAlmostEqual(update.y, radius * (1 - math.cos(angle)))
        self.assertAlmostEqual(update.yaw, angle)

    def test_counter_wrap_and_reset(self):
        self.assertEqual(encoder_delta(-2147483647, 2147483646, 32), 3)
        odometry = self.make_odometry()
        odometry.update(100, 100, 1000)
        with self.assertRaises(ValueError):
            odometry.update(1_000_000, 1_000_000, 1100)
        self.assertIsNotNone(odometry.update(1_000_010, 1_000_010, 1200))
        with self.assertRaises(ValueError):
            odometry.update(0, 0, 10)

    def test_clock_wrap_and_gear_ratio(self):
        odometry = EncoderOdometry(0.1, 0.5, 10, gear_ratio=10)
        odometry.update(0, 0, 2**32 - 500)
        update = odometry.update(100, 100, 500)
        self.assertAlmostEqual(update.linear_velocity, 0.2 * math.pi)

    def test_nonfinite_velocity_rejected(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                twist_to_wheel_velocities(value, 0, 0.25, 0.22, 1.0)
            with self.assertRaises(ValueError):
                velocity_command(1, 0, value)


class ProtocolAndSafetyTest(unittest.TestCase):
    def test_protocol(self):
        self.assertEqual(velocity_command(7, 0.1, -0.2), "VEL,7,0.100000,-0.200000\n")
        self.assertEqual(stop_command(8), "STOP,8\n")
        self.assertEqual(emergency_stop_command(9, True), "ESTOP,9,1\n")
        packet = parse_encoder_packet("ENC,99,3,-10,20,1234\n")
        self.assertEqual((packet.left_count, packet.right_count), (-10, 20))

        for malformed in (
            "",
            "ENC,1,2",
            "ENC,a,2,3,4",
            "ENC,-1,2,3,4",
            "STATUS,1,2,3,4",
            "ENC,99,1,2,3,4294967296",
            "ENC,99,1,2147483648,3,100",
            "ENC,99,1,2,3,1_000",
        ):
            with self.assertRaises(ValueError):
                parse_encoder_packet(malformed)

        self.assertEqual(get_diag_command(11), "GET,11,DIAG\n")
        self.assertEqual(
            fault_ack_command(12, "CMD_TIMEOUT_500MS"),
            "FAULT_ACK,12,CMD_TIMEOUT_500MS\n",
        )
        with self.assertRaises(ValueError):
            fault_ack_command(12, "UNKNOWN_FAULT")

        nack = parse_nack_packet("NACK,14,CMD_TIMEOUT_500MS\n")
        self.assertEqual((nack.sequence, nack.reject_code), (14, "CMD_TIMEOUT_500MS"))
        for bad_nack in ("", "NACK,14", "NACK,-1,ESTOP_ACTIVE", "NACK,14,bad code"):
            with self.assertRaises(ValueError):
                parse_nack_packet(bad_nack)

        diag = parse_firmware_status_packet(
            "DIAG,15,14,ESTOP_ACTIVE,1,0,0,CMD_TIMEOUT_500MS,1,0,0,0\n"
        )
        self.assertEqual(diag["kind"], "DIAG")
        self.assertEqual(diag["sequence"], 15)
        self.assertTrue(diag["firmware_estop"])
        self.assertEqual(diag["firmware_fault"], "CMD_TIMEOUT_500MS")
        self.assertEqual(diag["last_reject_seq"], 14)
        self.assertEqual(diag["last_reject_code"], "ESTOP_ACTIVE")

        ack = parse_firmware_status_packet(
            "ACK,16,FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1\n"
        )
        self.assertEqual(ack["kind"], "ACK_FAULT_ACK")
        self.assertEqual(ack["sequence"], 16)
        self.assertEqual(ack["acknowledged_fault"], "CMD_TIMEOUT_500MS")
        self.assertTrue(ack["firmware_estop"])
        self.assertEqual(ack["firmware_fault"], "NONE")

        self.assertEqual(get_tel_command(17), "GET,17,TEL\n")
        tel = parse_firmware_status_packet(
            "TEL,17,0.08000,0.08000,0.05812,0.06140,42,-44,14,-15,0,NONE,11.850,0,14500,0.06010,0.06250\n"
        )
        self.assertEqual(tel["kind"], "TEL")
        self.assertEqual(tel["sequence"], 17)
        self.assertAlmostEqual(tel["left_target_mps"], 0.08)
        self.assertAlmostEqual(tel["right_target_mps"], 0.08)
        self.assertAlmostEqual(tel["left_measured_mps"], 0.05812)
        self.assertAlmostEqual(tel["right_measured_mps"], 0.06140)
        self.assertAlmostEqual(tel["left_raw_mps"], 0.06010)
        self.assertAlmostEqual(tel["right_raw_mps"], 0.06250)
        self.assertEqual((tel["left_pwm"], tel["right_pwm"]), (42, -44))
        self.assertEqual((tel["left_delta"], tel["right_delta"]), (14, -15))
        self.assertFalse(tel["firmware_estop"])
        self.assertEqual(tel["firmware_fault"], "NONE")
        self.assertAlmostEqual(tel["vin"], 11.85)
        self.assertEqual(tel["i2c_error"], 0)
        self.assertEqual(tel["timestamp_ms"], 14500)

        for bad_tel in (
            "TEL,17,0.08,0.08",
            "TEL,17,nan,0.08,0.05,0.06,42,44,14,15,0,NONE,11.8,0,14500,0.06,0.06",
            "TEL,17,0.08,0.08,0.05,0.06,42.5,44,14,15,0,NONE,11.8,0,14500,0.06,0.06",
            "TEL,17,0.08,0.08,0.05,0.06,42,44,14,15,2,NONE,11.8,0,14500,0.06,0.06",
        ):
            with self.assertRaises(ValueError):
                parse_firmware_status_packet(bad_tel)

    def test_timeout_and_emergency_stop(self):
        safety = SafetyState(0.5)
        self.assertFalse(safety.accept_command(0))
        safety.set_emergency_stop(False)
        self.assertTrue(safety.accept_command(10.0))
        self.assertFalse(safety.consume_timeout(10.5))
        self.assertTrue(safety.consume_timeout(10.51))
        self.assertFalse(safety.consume_timeout(11.0))

        safety.set_emergency_stop(True)
        self.assertFalse(safety.accept_command(12.0))
        safety.set_emergency_stop(False)
        self.assertTrue(safety.accept_command(13.0))

    def test_split_combined_and_oversized_lines(self):
        buffer = LineBuffer(limit=32)
        self.assertEqual(buffer.feed(b"ENC,1,2,"), [])
        self.assertEqual(buffer.feed(b"3,4,5\nSTOP\n"), [b"ENC,1,2,3,4,5", b"STOP"])
        self.assertEqual(buffer.feed(b"x" * 100), [None])
        self.assertEqual(buffer.feed(b"VEL,1,1,1\nOK\n"), [b"OK"])


class _FakeSerialConnection:
    def __init__(self):
        self.is_open = True
        self.closed = False
        self.writes = []
        self.fail_on_prefix = None
        self.short_write_on_prefix = None

    def reset_input_buffer(self):
        pass

    def read(self, size=256):
        import time
        time.sleep(0.01)
        return b""

    def write(self, data: bytes) -> int:
        text = data.decode("ascii")
        if self.fail_on_prefix and text.startswith(self.fail_on_prefix):
            raise OSError(f"simulated write failure on {self.fail_on_prefix}")
        if self.short_write_on_prefix and text.startswith(self.short_write_on_prefix):
            self.writes.append(text[:2])
            return 2
        self.writes.append(text)
        return len(data)

    def close(self):
        self.is_open = False
        self.closed = True


class NodeShutdownSafetyTest(unittest.TestCase):
    def _make_node(self, calibrated_vel=False, **overrides):
        import importlib
        import sys
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        class FakeNode:
            def __init__(self, name, **kwargs):
                self._params = {"calibrated_vel": calibrated_vel, **overrides}

            def declare_parameter(self, name, default=None):
                return SimpleNamespace(value=self._params.get(name, default))

            def create_publisher(self, *args, **kwargs):
                return MagicMock()

            def create_subscription(self, *args, **kwargs):
                return MagicMock()

            def create_timer(self, *args, **kwargs):
                return MagicMock()

            def add_on_set_parameters_callback(self, *args, **kwargs):
                pass

            def get_logger(self):
                return MagicMock()

            def get_clock(self):
                return SimpleNamespace(
                    now=lambda: SimpleNamespace(
                        to_msg=lambda: SimpleNamespace(sec=10, nanosec=0)
                    )
                )

        stubs = {}
        for mod_name in (
            "rclpy",
            "rclpy.node",
            "rclpy.clock",
            "rclpy.executors",
            "rcl_interfaces",
            "rcl_interfaces.msg",
            "diagnostic_msgs",
            "diagnostic_msgs.msg",
            "geometry_msgs",
            "geometry_msgs.msg",
            "nav_msgs",
            "nav_msgs.msg",
            "sensor_msgs",
            "sensor_msgs.msg",
            "std_msgs",
            "std_msgs.msg",
            "tf2_ros",
        ):
            stubs[mod_name] = ModuleType(mod_name)

        stubs["rclpy.node"].Node = FakeNode
        stubs["rclpy.clock"].Clock = MagicMock()
        stubs["rclpy.clock"].ClockType = SimpleNamespace(STEADY_TIME=1)
        stubs["rclpy.executors"].ExternalShutdownException = Exception
        stubs["rcl_interfaces.msg"].SetParametersResult = MagicMock()
        stubs["diagnostic_msgs.msg"].DiagnosticArray = MagicMock
        stubs["diagnostic_msgs.msg"].DiagnosticStatus = SimpleNamespace(
            OK=0, WARN=1, ERROR=2
        )
        stubs["diagnostic_msgs.msg"].KeyValue = MagicMock
        stubs["geometry_msgs.msg"].TransformStamped = MagicMock
        stubs["geometry_msgs.msg"].Twist = SimpleNamespace
        stubs["nav_msgs.msg"].Odometry = MagicMock
        stubs["sensor_msgs.msg"].Imu = MagicMock
        stubs["std_msgs.msg"].Bool = SimpleNamespace
        stubs["std_msgs.msg"].String = SimpleNamespace
        stubs["tf2_ros"].TransformBroadcaster = MagicMock()

        conn = _FakeSerialConnection()
        fake_serial_mod = SimpleNamespace(Serial=lambda *a, **kw: conn)

        saved_node_mod = sys.modules.pop("amr_hardware.node", None)
        try:
            with patch.dict(sys.modules, stubs):
                node_mod = importlib.import_module("amr_hardware.node")
                with patch.object(node_mod, "serial", fake_serial_mod):
                    node = node_mod.HardwareBridgeNode()
        finally:
            sys.modules.pop("amr_hardware.node", None)
            if saved_node_mod is not None:
                sys.modules["amr_hardware.node"] = saved_node_mod

        self.addCleanup(node.shutdown_hardware)
        return node, conn

    def _arm_node(self, node):
        import time

        node.reader.last_valid_time = time.monotonic()
        node.firmware_estop = False
        node.firmware_fault = "NONE"
        node._estop_release_pending = False
        node.safety.set_emergency_stop(False)
        node.left_target = 0.1
        node.right_target = 0.1
        node.safety.motion_command_active = True

    def test_normal_shutdown_latches_estop_and_sends_stop_then_estop1(self):
        node, conn = self._make_node()
        self._arm_node(node)
        conn.writes.clear()

        confirmed = node.shutdown_hardware()
        self.assertTrue(confirmed)
        self.assertTrue(node.shutdown_estop_sent)
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node.safety.motion_command_active)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))
        self.assertIsNone(node.connection)
        self.assertIsNone(node.reader)
        self.assertTrue(conn.closed)
        self.assertEqual(len(conn.writes), 2)
        self.assertTrue(conn.writes[0].startswith("STOP,"))
        self.assertTrue(
            conn.writes[1].startswith("ESTOP,") and conn.writes[1].endswith(",1\n")
        )

    def test_shutdown_stop_write_failure_still_sends_estop1(self):
        node, conn = self._make_node()
        self._arm_node(node)
        conn.writes.clear()
        conn.fail_on_prefix = "STOP,"

        confirmed = node.shutdown_hardware()
        self.assertTrue(confirmed)
        self.assertTrue(node.shutdown_estop_sent)
        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))
        self.assertTrue(conn.closed)
        self.assertEqual(len(conn.writes), 1)
        self.assertTrue(
            conn.writes[0].startswith("ESTOP,") and conn.writes[0].endswith(",1\n")
        )

    def test_shutdown_estop_write_failure_does_not_claim_firmware_estop(self):
        node, conn = self._make_node()
        self._arm_node(node)
        conn.writes.clear()
        conn.fail_on_prefix = "ESTOP,"

        confirmed = node.shutdown_hardware()
        self.assertFalse(confirmed)
        self.assertFalse(node.shutdown_estop_sent)
        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))
        self.assertTrue(conn.closed)
        self.assertIn("unconfirmed", node.fault_reason)
        self.assertEqual(len(conn.writes), 1)
        self.assertTrue(conn.writes[0].startswith("STOP,"))

    def test_shutdown_when_serial_disconnected_does_not_claim_firmware_estop(self):
        node, conn = self._make_node()
        self._arm_node(node)
        node._disconnect("cable unplugged")
        conn.writes.clear()

        confirmed = node.shutdown_hardware()
        self.assertFalse(confirmed)
        self.assertFalse(node.shutdown_estop_sent)
        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))
        self.assertEqual(conn.writes, [])
        self.assertIn("disconnected", node.fault_reason)

    def test_shutdown_stops_running_reader_thread_and_is_idempotent(self):
        node, conn = self._make_node()
        reader = node.reader
        self.assertIsNotNone(reader)
        self.assertTrue(reader.thread.is_alive())
        self._arm_node(node)
        conn.writes.clear()

        first = node.shutdown_hardware()
        self.assertTrue(first)
        self.assertFalse(reader.thread.is_alive())
        self.assertEqual(len(conn.writes), 2)
        seq_after_first = node.sequence

        # Second call must be idempotent: no extra writes, no exceptions
        second = node.shutdown_hardware()
        self.assertTrue(second)
        self.assertEqual(len(conn.writes), 2)
        self.assertEqual(node.sequence, seq_after_first)
        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))

    def test_concurrent_cmd_vel_during_and_after_shutdown_never_emits_vel(self):
        from threading import Barrier, Thread
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._arm_node(node)
        conn.writes.clear()

        twist = SimpleNamespace(
            linear=SimpleNamespace(x=0.10),
            angular=SimpleNamespace(z=0.0),
        )
        barrier = Barrier(3)

        def spam_cmd_vel():
            barrier.wait()
            for _ in range(50):
                node._on_cmd_vel(twist)

        def do_shutdown():
            barrier.wait()
            node.shutdown_hardware()

        t1 = Thread(target=spam_cmd_vel)
        t2 = Thread(target=do_shutdown)
        t1.start()
        t2.start()
        barrier.wait()
        t1.join(timeout=2.0)
        t2.join(timeout=2.0)

        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))
        # The final two writes must always be STOP followed by ESTOP,1; no VEL after shutdown!
        self.assertGreaterEqual(len(conn.writes), 2)
        self.assertTrue(conn.writes[-2].startswith("STOP,"))
        self.assertTrue(
            conn.writes[-1].startswith("ESTOP,") and conn.writes[-1].endswith(",1\n")
        )

        # Any subsequent cmd_vel or emergency_stop clear after shutdown is blocked
        conn.writes.clear()
        node._on_emergency_stop(SimpleNamespace(data=False))
        node._on_cmd_vel(twist)
        self.assertEqual(conn.writes, [])
        self.assertTrue(node.safety.emergency_stop)
        self.assertEqual((node.left_target, node.right_target), (0.0, 0.0))

    def test_node_serial_to_odom_with_per_wheel_cpr(self):
        import time

        node, _ = self._make_node(left_encoder_ticks_per_revolution=899.95,
                                  right_encoder_ticks_per_revolution=895.0)
        self.assertEqual((node.left_encoder_sign, node.right_encoder_sign), (1, -1))
        now_ns = time.monotonic_ns()
        for seq, left, right, ts in (
            (1, 0, 0, 1000),
            (2, 0, 0, 1050),
            (3, 0, 0, 1100),
            (4, 900, -895, 2000),
        ):
            node.reader._accept_line(
                f"ENC,99,{seq},{left},{right},{ts}".encode("ascii"), now_ns
            )
        node._read_serial()
        right_distance=math.pi * 0.065
        left_distance=right_distance * 900 / 899.95
        self.assertAlmostEqual(node.odometry.x, (left_distance + right_distance) / 2.0, places=6)
        self.assertAlmostEqual(node.odometry.yaw, (right_distance - left_distance) / 0.25)

    def _sync_stationary_encoders(self, node):
        import time

        now_ns = time.monotonic_ns()
        for seq, ts in ((1, 1000), (2, 1050), (3, 1100), (4, 1150)):
            node.reader._accept_line(
                f"ENC,99,{seq},0,0,{ts}".encode("ascii"), now_ns
            )
        node._read_serial()
        self.assertIsNotNone(node.last_packet)
        self.assertEqual(node._last_wheel_deltas, (0, 0))

    def test_gentle_curve_lifts_inner_wheel_instead_of_one_wheel_pivot(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node(min_wheel_velocity=0.125, max_wheel_velocity=0.24,
                                     max_linear_velocity=0.22, max_angular_velocity=1.45)
        self._sync_stationary_encoders(node)
        node._on_emergency_stop(SimpleNamespace(data=False))
        node.reader._accept_line(
            f"DIAG,{node._diag_query},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"), time.monotonic_ns())
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)

        def wheels(v, w):
            conn.writes.clear()
            node._on_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w)))
            vel = [x for x in conn.writes if x.startswith("VEL,")]
            self.assertEqual(len(vel), 1)
            return tuple(float(f) for f in vel[0].strip().split(",")[2:4])

        # Log case t=89.2: v=0.135, w=0.26 -> raw (0.1025, 0.1675); was (0.0, 0.1675) = pivot.
        left, right = wheels(0.135, 0.26)
        self.assertAlmostEqual(left, 0.125, places=5)
        self.assertAlmostEqual(right - left, 0.065, places=5)  # yaw rate preserved
        # Mirror (right turn) and reverse.
        left, right = wheels(0.135, -0.26)
        self.assertAlmostEqual(right, 0.125, places=5)
        self.assertAlmostEqual(left - right, 0.065, places=5)
        left, right = wheels(-0.135, 0.26)
        self.assertAlmostEqual(right, -0.125, places=5)
        self.assertAlmostEqual(left - right, -0.065, places=5)
        # Sharp curve: keep both wheels moving within [0.125, 0.24] instead of zeroing inner wheel.
        left, right = wheels(0.16, 0.9)
        self.assertAlmostEqual(left, 0.125, places=5)
        self.assertAlmostEqual(right, 0.24, places=5)
        # Straight and in-place spin unchanged.
        self.assertEqual(wheels(0.16, 0.0), (0.16, 0.16))
        left, right = wheels(0.0, 1.35)
        self.assertAlmostEqual(right, 0.16875, places=5)
        self.assertAlmostEqual(left, -0.16875, places=5)
        # Envelope: every wheel is 0 or within [0.125, 0.24].
        for v in (0.125, 0.135, 0.16, 0.2):
            for w in (-1.2, -0.5, -0.2, -0.05, 0.05, 0.2, 0.5, 1.2):
                for x in wheels(v, w):
                    self.assertTrue(x == 0.0 or 0.125 - 1e-9 <= abs(x) <= 0.24 + 1e-9, (v, w, x))

    def test_overspeed_guard_coasts_runaway_wheel_and_never_raises_its_target(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node(min_wheel_velocity=0.125, max_wheel_velocity=0.24,
                                     max_linear_velocity=0.22, max_angular_velocity=1.45)
        self._sync_stationary_encoders(node)
        node._on_emergency_stop(SimpleNamespace(data=False))
        node.reader._accept_line(
            f"DIAG,{node._diag_query},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"), time.monotonic_ns())
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)

        def wheels(v, w, measured):
            node._raw_wheel_mps = node._est_wheel_mps = measured
            node.last_encoder_time = time.monotonic()
            conn.writes.clear()
            node._on_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w)))
            vel = [x for x in conn.writes if x.startswith("VEL,")]
            self.assertEqual(len(vel), 1)
            return tuple(round(float(f), 5) for f in vel[0].strip().split(",")[2:4])

        # Flight 2026-12-12 14:06: raising the target to measured/1.45 let the left wheel run away
        # to 0.33 m/s on a 0.20 command (base 0.29, 7 cm past goals). It must coast instead.
        self.assertEqual(wheels(0.20, 0.0, (0.33, 0.20)), (0.0, 0.20))
        self.assertEqual(wheels(0.13, 0.0, (0.20, 0.13)), (0.0, 0.13))
        self.assertEqual(wheels(-0.13, 0.0, (-0.20, -0.13)), (0.0, -0.13))
        # Within 1.45x: untouched, never raised.
        self.assertEqual(wheels(0.16, 0.0, (0.20, 0.20)), (0.16, 0.16))
        self.assertEqual(wheels(0.20, 0.0, (0.28, 0.28)), (0.20, 0.20))
        # Rolling against the target still coasts (ENCODER_SIGN / REVERSAL protection).
        self.assertEqual(wheels(0.16, 0.0, (-0.03, 0.16)), (0.0, 0.16))
        # Spins coast too.
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (-0.30, 0.30)), (0.0, 0.0))
        # Envelope: every active command stays within [0.125, 0.24].
        for meas in (0.0, 0.15, 0.2, 0.25, 0.3, 0.34):
            for v, w in ((0.13, 0.0), (0.16, 0.9), (0.2, -0.5), (0.2, 0.3)):
                for x in wheels(v, w, (meas, meas)):
                    self.assertTrue(x == 0.0 or 0.125 - 1e-9 <= abs(x) <= 0.24 + 1e-9, (meas, v, w, x))

    def test_spin_holds_leading_wheel_until_reversing_wheel_turns(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node(min_wheel_velocity=0.125, max_wheel_velocity=0.24,
                                     max_linear_velocity=0.22, max_angular_velocity=1.45)
        self._sync_stationary_encoders(node)
        node._on_emergency_stop(SimpleNamespace(data=False))
        node.reader._accept_line(
            f"DIAG,{node._diag_query},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"), time.monotonic_ns())
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)

        def wheels(v, w, measured):
            node._raw_wheel_mps = node._est_wheel_mps = measured
            node.last_encoder_time = time.monotonic()
            conn.writes.clear()
            node._on_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=v), angular=SimpleNamespace(z=w)))
            vel = [x for x in conn.writes if x.startswith("VEL,")]
            self.assertEqual(len(vel), 1)
            return tuple(round(float(f), 5) for f in vel[0].strip().split(",")[2:4])

        spin = (-0.16875, 0.16875)
        # From standstill both wheels are commanded.
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.0)), spin)
        # Right (forward) wheel turns, left still in firmware REVERSAL: hold right at 0,
        # otherwise the base pivots about the left wheel (field 2026-12-11 t=1366: 13 cm).
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), (-0.16875, 0.0))
        self.assertEqual(wheels(0.0, 1.35, (-0.01, 0.02)), (-0.16875, 0.0))
        # Left really turns backward: both released, and stay released for this spin.
        self.assertEqual(wheels(0.0, 1.35, (-0.04, 0.0)), spin)
        self.assertEqual(wheels(0.0, 1.35, (-0.01, 0.05)), spin)
        self.assertEqual(node.spin_sync_holds_total, 1)

        # Spin entered while driving forward: right held, left coasts (zero-crossing guard).
        self.assertEqual(wheels(0.16, 0.0, (0.16, 0.16)), (0.16, 0.16))
        self.assertEqual(wheels(0.0, 1.35, (0.16, 0.16)), (0.0, 0.0))
        self.assertEqual(wheels(0.0, 1.35, (-0.035, 0.05)), spin)
        # Mirror direction (right wheel must reverse): left held.
        node._spin_sync = None
        self.assertEqual(wheels(0.0, -1.35, (0.05, 0.0)), (0.0, -0.16875))
        self.assertEqual(wheels(0.0, -1.35, (0.0, -0.03)), (0.16875, -0.16875))

        # Lagging wheel never turns alone: release after the cap (0.8 s) instead of stalling
        # the spin into Nav2 "Failed to make progress" (2.0 s cap, field 2026-12-11 21:27).
        self.assertEqual(node.spin_sync_max_hold, 0.8)
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), (-0.16875, 0.0))
        node._spin_sync["start"] -= 0.7
        node._spin_sync["clock"] -= 0.7
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), (-0.16875, 0.0))
        node._spin_sync["start"] -= 0.2
        node._spin_sync["clock"] -= 0.2
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), spin)
        self.assertEqual(node.spin_sync_timeouts_total, 1)

        # Out of a forward drive the lagging (left) wheel still rolls forward, so the
        # zero-crossing guard zeroes it: the cap must not run yet (0/194 spins from driving
        # engaged within 0.8 s when it did). Both wheels 0 -> the base brakes straight.
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (0.12, 0.12)), (0.0, 0.0))
        node._spin_sync["start"] -= 0.85
        self.assertEqual(wheels(0.0, 1.35, (0.05, 0.10)), (0.0, 0.0))
        self.assertIsNone(node._spin_sync["clock"])
        # Left wheel stopped: its reverse command now reaches the firmware, the cap starts.
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), (-0.16875, 0.0))
        self.assertIsNotNone(node._spin_sync["clock"])
        node._spin_sync["clock"] -= 0.81
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), spin)
        self.assertEqual(node.spin_sync_timeouts_total, 2)
        # The blocked phase alone is bounded at SPIN_SYNC_BLOCKED_MAX_SEC (1.0 s), not cap + 1.0:
        # a still-blocked lagging wheel is released after 1.0 s.
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (0.12, 0.12)), (0.0, 0.0))
        node._spin_sync["start"] -= 0.95
        self.assertEqual(wheels(0.0, 1.35, (0.10, 0.12)), (0.0, 0.0))
        node._spin_sync["start"] -= 0.10
        # Sync releases the held right wheel; the left one still rolls forward, so the
        # zero-crossing guard (not the sync) keeps it at 0 until it stops.
        self.assertEqual(wheels(0.0, 1.35, (0.08, 0.12)), (0.0, 0.16875))
        self.assertTrue(node._spin_sync["released"])
        self.assertEqual(node.spin_sync_timeouts_total, 3)
        # Unblocked late (0.9 s): the 0.8 s cap runs, but the total stays <= cap + 1.0 s.
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (0.12, 0.12)), (0.0, 0.0))
        node._spin_sync["start"] -= 0.9
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), (-0.16875, 0.0))
        node._spin_sync["start"] -= 0.91
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), spin)
        self.assertEqual(node.spin_sync_timeouts_total, 4)
        # 0 disables the sync: plain spin.
        node.spin_sync_max_hold = 0.0
        node._spin_sync = None
        self.assertEqual(wheels(0.0, 1.35, (0.0, 0.06)), spin)
        node.spin_sync_max_hold = 0.8

        # Stale encoder feedback: plain spin, no hold.
        node._spin_sync = None
        node._raw_wheel_mps = node._est_wheel_mps = (0.0, 0.06)
        node.last_encoder_time = time.monotonic() - 0.3
        node._encoder_online = lambda now: True
        conn.writes.clear()
        node._on_cmd_vel(SimpleNamespace(linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=1.35)))
        vel = [x for x in conn.writes if x.startswith("VEL,")]
        self.assertEqual(tuple(round(float(f), 5) for f in vel[0].strip().split(",")[2:4]), spin)

    def test_firmware_ramp_cfg_sent_at_connect_only_when_configured(self):
        node, conn = self._make_node()
        self.assertFalse(any(",RAMP" in w for w in conn.writes))  # default 0: old firmware safe

        node, conn = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        cfg = [w for w in conn.writes if w.startswith("CFG,")]
        self.assertTrue(any(w.endswith(",RAMP,0.40\n") for w in cfg), cfg)
        self.assertTrue(any(w.endswith(",RAMP_PROP,1\n") for w in cfg), cfg)
        estop = max(i for i, w in enumerate(conn.writes) if w.startswith("ESTOP,"))
        ramp = min(i for i, w in enumerate(conn.writes) if ",RAMP," in w)
        self.assertLess(estop, ramp)  # firmware accepts CFG only while ESTOP is latched

        # Rollback without reflash: legacy ramp, proportional off -> explicit 0.20 / 0.
        node, conn = self._make_node(firmware_ramp_mps2=0.20, firmware_ramp_proportional=False)
        cfg = [w for w in conn.writes if w.startswith("CFG,")]
        self.assertTrue(any(w.endswith(",RAMP,0.20\n") for w in cfg), cfg)
        self.assertTrue(any(w.endswith(",RAMP_PROP,0\n") for w in cfg), cfg)

        for bad in (0.05, 0.41, 0.9, float("nan")):
            with self.assertRaises(ValueError):
                self._make_node(firmware_ramp_mps2=bad)

    def test_breakaway_cfg_is_explicit_and_its_rejection_never_blocks(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()  # off: sent as 0, a service restart does not reset the ESP32
        self.assertTrue(any(w.endswith(",BREAKAWAY,0\n") for w in conn.writes), conn.writes)
        node, conn = self._make_node(firmware_breakaway_assist=True)
        self.assertTrue(any(w.endswith(",BREAKAWAY,1\n") for w in conn.writes), conn.writes)
        seq = node._cfg_seq["BREAKAWAY"]
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq, "key": "BREAKAWAY", "ok": True})
        self.assertEqual(node._cfg_state["BREAKAWAY"], "accepted")
        _, conn = self._make_node(firmware_breakaway_assist=True, firmware_breakaway_hold_pwm=110)
        self.assertTrue(any(w.endswith(",BREAKAWAY,110\n") for w in conn.writes), conn.writes)
        _, conn = self._make_node(firmware_breakaway_hold_pwm=110)  # off wins
        self.assertTrue(any(w.endswith(",BREAKAWAY,0\n") for w in conn.writes), conn.writes)
        with self.assertRaises(ValueError):
            self._make_node(firmware_breakaway_hold_pwm=200)
        # Old firmware (or smooth_pi off) answers REJECTED + NACK: no fault, ESTOP release still works.
        node, conn = self._make_node(firmware_breakaway_assist=True)
        self._sync_stationary_encoders(node)
        seq = node._cfg_seq["BREAKAWAY"]
        for line in (f"ACK,{seq},BREAKAWAY,REJECTED", f"NACK,{seq},CFG_REJECTED"):
            node.reader._accept_line(line.encode("ascii"), time.monotonic_ns())
        node._read_serial()
        self.assertEqual(node._cfg_state["BREAKAWAY"], "rejected")
        self.assertEqual(node.nack_total, 0)
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)
        self.assertEqual(sum(",BREAKAWAY," in w for w in conn.writes), 1)  # answered: not repeated
        # No answer (lost frame): OFF is repeated before the release, or the old assist stays on.
        node, conn = self._make_node()
        self._sync_stationary_encoders(node)
        node._on_emergency_stop(SimpleNamespace(data=False))
        cfg = [i for i, w in enumerate(conn.writes) if w.endswith(",BREAKAWAY,0\n")]
        release = next(i for i, w in enumerate(conn.writes) if w.startswith("ESTOP,") and w.endswith(",0\n"))
        self.assertEqual(len(cfg), 2)
        self.assertLess(cfg[1], release)
        self.assertTrue(node._estop_release_pending)

    def test_ramp_cfg_ack_is_logged_and_tracked(self):
        from unittest.mock import MagicMock

        node, _ = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        logger = MagicMock()
        node.get_logger = lambda: logger
        seq = dict(node._cfg_seq)
        self.assertEqual(node._ramp_cfg_status(), "pending")
        # A reply carrying another sequence (earlier connect / boot) is ignored.
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq["RAMP"] + 100, "key": "RAMP", "ok": True})
        self.assertEqual(node._ramp_cfg_status(), "pending")
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq["RAMP"], "key": "RAMP", "ok": True})
        logger.info.assert_any_call("firmware RAMP accepted: 0.40 m/s^2")
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq["RAMP_PROP"], "key": "RAMP_PROP", "ok": True})
        logger.info.assert_any_call("firmware RAMP_PROP accepted: true")
        self.assertEqual(node._ramp_cfg_status(), "accepted")
        if "IMU" in seq:  # IMU ACK handled too, no "Ignoring stale or unmatched" warning
            node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq["IMU"], "key": "IMU", "ok": True})
        self.assertFalse(any("Ignoring stale" in str(c) for c in logger.warning.call_args_list))

    def _silent_imu_node(self):
        """Connected, ESTOP confirmed, robot still, but the firmware never streamed IMU."""
        import time

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)
        node._diag_query = node._tel_query = None
        node.firmware_estop = node.firmware_estop_confirmed = True
        node.firmware_fault = "STARTUP_ESTOP"
        node._encoder_online = lambda now: True
        now = time.monotonic()
        node._tel_query_time = now
        node._imu_connect_time = now - 10.0
        node._last_imu_time = None
        node._last_wheel_motion_time = now - 5.0
        conn.writes.clear()
        return node, conn

    @staticmethod
    def _calimu_writes(conn):
        return [w for w in conn.writes if w.endswith(",CALIMU,1\n")]

    def test_silent_imu_is_recalibrated_while_estop_is_latched(self):
        import time
        from types import SimpleNamespace

        node, conn = self._silent_imu_node()
        node._watchdog()
        self.assertEqual(len(self._calimu_writes(conn)), 1)
        self.assertTrue(conn.writes[-1].endswith(",IMU,1\n"))  # stream re-enabled afterwards
        self.assertGreater(node.reader.quiet_until, time.monotonic() + 2.0)

        # The ESP32 loop blocks ~1.5 s: no encoder timeout, no disconnect, no ESTOP release.
        node._encoder_online = lambda now: False
        node._watchdog()
        self.assertIsNotNone(node.connection)
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        self.assertIn("calibration running", node.fault_reason)

        # Success: release works again and the next IMU frame ends the recovery.
        node._encoder_online = lambda now: True
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["CALIMU"],
                                  "key": "CALIMU", "ok": True})
        self.assertFalse(node._imu_calibrating(time.monotonic()))
        node._publish_imu(SimpleNamespace(ax=0.1, ay=0.0, az=9.8, gx=0.0, gy=0.0, gz=0.0))
        self.assertEqual(node._imu_cal_attempts, 0)
        conn.writes.clear()
        node._watchdog()
        self.assertEqual(self._calimu_writes(conn), [])
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)

    def test_imu_recalibration_never_runs_when_armed_moving_or_healthy(self):
        import time

        for change in (
            lambda n: n.safety.set_emergency_stop(False),
            lambda n: setattr(n, "firmware_estop", False),
            lambda n: setattr(n, "_estop_release_pending", True),
            lambda n: setattr(n, "_last_wheel_deltas", (1, 0)),
            lambda n: setattr(n, "_last_wheel_motion_time", time.monotonic() - 0.5),
            lambda n: setattr(n, "_last_imu_time", time.monotonic()),
            lambda n: setattr(n, "enable_imu", False),
        ):
            node, conn = self._silent_imu_node()
            change(node)
            self.assertFalse(node._maybe_recalibrate_imu(time.monotonic()))
            self.assertEqual(self._calimu_writes(conn), [])

    def test_failed_imu_recalibration_is_not_a_firmware_fault_and_backs_off(self):
        import time
        from types import SimpleNamespace

        node, conn = self._silent_imu_node()
        t0 = time.monotonic()
        self.assertTrue(node._maybe_recalibrate_imu(t0))
        seq = node._cfg_seq["CALIMU"]
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": seq, "key": "CALIMU", "ok": False})
        node._on_nack(SimpleNamespace(sequence=seq, reject_code="CFG_REJECTED"))
        self.assertEqual(node.firmware_fault, "STARTUP_ESTOP")
        self.assertEqual(node.nack_total, 0)
        self.assertFalse(node._maybe_recalibrate_imu(t0 + 7.9))
        self.assertTrue(node._maybe_recalibrate_imu(t0 + 8.1))
        self.assertFalse(node._maybe_recalibrate_imu(t0 + 8.1 + 12.9))
        self.assertTrue(node._maybe_recalibrate_imu(t0 + 8.1 + 13.1))
        self.assertEqual(node.imu_recalibrations_total, 3)

    def test_sleeping_mpu_zero_frames_are_not_published(self):
        from types import SimpleNamespace

        node, _ = self._silent_imu_node()
        node.imu_publisher.publish.reset_mock()
        node._publish_imu(SimpleNamespace(ax=0.0, ay=0.0, az=0.0, gx=0.0, gy=0.0, gz=-0.02))
        node.imu_publisher.publish.assert_not_called()
        self.assertIsNone(node._last_imu_time)

    def test_reader_tolerates_encoder_gap_only_inside_quiet_window(self):
        from amr_hardware.serial_reader import SerialReader

        reader = SerialReader(None, 32, 5, 0.5, lambda reason: None)
        self.assertFalse(reader._encoder_timed_out(100.0))  # nothing received yet
        reader.last_valid_time = 100.0
        self.assertTrue(reader._encoder_timed_out(101.0))
        reader.quiet_until = 103.0
        self.assertFalse(reader._encoder_timed_out(102.0))
        self.assertTrue(reader._encoder_timed_out(103.0))

    def test_rejected_ramp_cfg_blocks_estop_release(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        self._sync_stationary_encoders(node)
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP"],
                                  "key": "RAMP", "ok": False})
        self.assertEqual(node._ramp_cfg_status(), "rejected")
        conn.writes.clear()
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertFalse(any(w.startswith("ESTOP,") and w.strip().endswith(",0") for w in conn.writes))
        self.assertIn("wheel ramp", node.fault_reason)
        # A DIAG that reports only STARTUP_ESTOP does not unlock it either.
        node.reader._accept_line(
            f"DIAG,{node._diag_query},1,STARTUP_ESTOP,0,0,0,NONE,1,0,0,0".encode("ascii"),
            time.monotonic_ns())
        node._read_serial()
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)

    def test_pending_ramp_cfg_blocks_arming_until_both_acks(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        self._sync_stationary_encoders(node)
        self.assertEqual(node._ramp_cfg_status(), "pending")
        conn.writes.clear()
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertFalse(any(w.startswith("ESTOP,") and w.strip().endswith(",0") for w in conn.writes))
        self.assertIn("waiting for firmware ACK", node.fault_reason)
        # The refused release re-sent the config (a lost ACK must not lock the robot forever).
        self.assertTrue(any(",RAMP," in w for w in conn.writes))
        self.assertTrue(any(",RAMP_PROP," in w for w in conn.writes))
        # One ACK is not enough.
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP"], "key": "RAMP", "ok": True})
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertFalse(node._estop_release_pending)
        # Both ACKs: the release goes through to the firmware.
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP"], "key": "RAMP", "ok": True})
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP_PROP"], "key": "RAMP_PROP", "ok": True})
        self.assertEqual(node._ramp_cfg_status(), "accepted")
        conn.writes.clear()
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)
        self.assertTrue(any(w.startswith("ESTOP,") and w.strip().endswith(",0") for w in conn.writes))
        node.reader._accept_line(
            f"DIAG,{node._diag_query},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"), time.monotonic_ns())
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)

    def test_stop_and_disconnect_clear_spin_sync_and_cfg_state(self):
        node, _ = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        node._spin_sync = {"dir": 1}
        node._send_stop()
        self.assertIsNone(node._spin_sync)
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP"], "key": "RAMP", "ok": True})
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP_PROP"], "key": "RAMP_PROP", "ok": True})
        self.assertEqual(node._ramp_cfg_status(), "accepted")
        node._spin_sync = {"dir": -1}
        node._disconnect("test link loss")
        self.assertIsNone(node._spin_sync)
        self.assertEqual(node._cfg_state, {})
        self.assertEqual(node._cfg_seq, {})
        self.assertEqual(node._ramp_cfg_status(), "pending")  # not "accepted" without a link

    def test_esp32_reboot_resends_ram_only_config(self):
        node, conn = self._make_node(firmware_ramp_mps2=0.40, firmware_ramp_proportional=True)
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP"], "key": "RAMP", "ok": True})
        node._on_firmware_status({"kind": "ACK_CFG", "sequence": node._cfg_seq["RAMP_PROP"], "key": "RAMP_PROP", "ok": True})
        self.assertEqual(node._ramp_cfg_status(), "accepted")
        self._sync_stationary_encoders(node)  # boot_id 99
        conn.writes.clear()
        import time
        now_ns = time.monotonic_ns()
        for seq, ts in ((1, 10), (2, 60)):  # ESP32 rebooted: new boot_id
            node.reader._accept_line(f"ENC,7,{seq},0,0,{ts}".encode("ascii"), now_ns)
        node._read_serial()
        self.assertEqual(node.boot_change_total, 1)
        cfg = [w for w in conn.writes if w.startswith("CFG,")]
        self.assertTrue(any(w.endswith(",RAMP,0.40\n") for w in cfg), cfg)
        self.assertTrue(any(w.endswith(",RAMP_PROP,1\n") for w in cfg), cfg)
        self.assertEqual(node._ramp_cfg_status(), "pending")
        self.assertTrue(node.safety.emergency_stop)
        # /hardware/status carries the ramp handshake + spin-sync counters for the flight recorder
        # (it starts 15-30 s after amr_hardware, so the connect-time ACK log never reaches it).
        from types import SimpleNamespace
        from unittest import mock
        hw_globals = type(node)._publish_status.__globals__  # the stubbed module the node came from

        class _Msg(SimpleNamespace):
            OK, WARN, ERROR = 0, 1, 2

            def __init__(self, **kw):
                super().__init__(header=SimpleNamespace(stamp=None), **kw)
        published = []
        node.status_publisher = SimpleNamespace(publish=published.append)
        with mock.patch.dict(hw_globals, {"DiagnosticStatus": _Msg, "KeyValue": _Msg,
                                          "DiagnosticArray": _Msg}):
            node._publish_status()
        values = {kv.key: kv.value for kv in published[-1].status[0].values}
        self.assertEqual(values["firmware_ramp_mps2"], "0.40")
        self.assertEqual(values["firmware_ramp_proportional"], "true")
        self.assertEqual(values["firmware_ramp_cfg"], "pending")
        for key in ("spin_sync_max_hold_sec", "spin_sync_holds_total", "spin_sync_timeouts_total"):
            self.assertIn(key, values)

    def test_spin_sync_hold_is_live_tunable_and_validated(self):
        from types import SimpleNamespace

        node, _ = self._make_node()
        node._spin_sync = {"dir": 1}
        node._on_set_parameters([SimpleNamespace(name="spin_sync_max_hold_sec", value=0.5)])
        self.assertEqual(node.spin_sync_max_hold, 0.5)
        self.assertIsNone(node._spin_sync)
        for bad in (-0.1, 3.5, float("nan"), True, "0.4"):
            node._on_set_parameters([SimpleNamespace(name="spin_sync_max_hold_sec", value=bad)])
            self.assertEqual(node.spin_sync_max_hold, 0.5)
        before = node.max_wheel_velocity
        node._on_set_parameters([SimpleNamespace(name="max_wheel_velocity", value=0.3)])
        self.assertEqual(node.max_wheel_velocity, before)  # restart-only parameters refused
        node._on_set_parameters([SimpleNamespace(name="max_wheel_velocity", value=0.3),
                                 SimpleNamespace(name="spin_sync_max_hold_sec", value=0.2)])
        self.assertEqual(node.spin_sync_max_hold, 0.5)  # mixed batch refused as a whole
        node._on_set_parameters([SimpleNamespace(name="spin_sync_max_hold_sec", value=0)])
        self.assertEqual(node.spin_sync_max_hold, 0.0)

    def test_nack_recognized_separately_and_never_counted_as_malformed(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)
        self._arm_node(node)
        conn.writes.clear()

        now_ns = time.monotonic_ns()
        node.reader._accept_line(b"NACK,42,ESTOP_ACTIVE", now_ns)
        node._read_serial()

        self.assertEqual(node.nack_total, 1)
        self.assertEqual(node.last_nack_seq, 42)
        self.assertEqual(node.last_nack_code, "ESTOP_ACTIVE")
        self.assertEqual(node.malformed_total + node.reader.malformed_total, 0)
        self.assertEqual(node.malformed_packets, 0)
        self.assertTrue(node.safety.emergency_stop)
        self.assertTrue(node.firmware_estop)
        self.assertIn("NACK seq=42: ESTOP_ACTIVE", node.fault_reason)

        # Any velocity command while faulted/ESTOP must be blocked (STOP sent, never VEL)
        conn.writes.clear()
        twist = SimpleNamespace(
            linear=SimpleNamespace(x=-0.08),
            angular=SimpleNamespace(z=0.0),
        )
        node._on_cmd_vel(twist)
        self.assertTrue(all(not w.startswith("VEL,") for w in conn.writes))

    def test_estop_release_requires_firmware_diag_confirmation_and_blocks_vel_on_mismatch(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)
        conn.writes.clear()

        twist = SimpleNamespace(
            linear=SimpleNamespace(x=-0.08),
            angular=SimpleNamespace(z=0.0),
        )

        # 1. Request ESTOP clear: node must send STOP, ESTOP,0, GET,DIAG,
        #    keep emergency_stop=True, and block VEL before firmware confirms.
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        self.assertTrue(node._estop_release_pending)
        self.assertIsNotNone(node._diag_query)
        self.assertTrue(any(w.startswith("ESTOP,") and w.endswith(",0\n") for w in conn.writes))
        self.assertTrue(any(w.startswith("GET,") and w.endswith(",DIAG\n") for w in conn.writes))

        conn.writes.clear()
        node._on_cmd_vel(twist)
        self.assertTrue(all(not w.startswith("VEL,") for w in conn.writes))

        # 2. Simulate real log mismatch: firmware rejected ESTOP,0 because rosFault=CMD_TIMEOUT_500MS
        #    and DIAG reports rosEStop=1, rosFault=CMD_TIMEOUT_500MS, lastRejectCode=ESTOP_ACTIVE.
        diag_seq = node._diag_query
        now_ns = time.monotonic_ns()
        node.reader._accept_line(b"NACK,3,CMD_TIMEOUT_500MS", now_ns)
        node.reader._accept_line(
            f"DIAG,{diag_seq},2,ESTOP_ACTIVE,1,0,0,CMD_TIMEOUT_500MS,1,0,0,0".encode("ascii"),
            now_ns,
        )
        node._read_serial()

        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertTrue(node.firmware_estop)
        self.assertEqual(node.firmware_fault, "CMD_TIMEOUT_500MS")
        self.assertEqual(node.nack_total, 1)
        self.assertEqual(node.malformed_total + node.reader.malformed_total, 0)

        conn.writes.clear()
        node._on_cmd_vel(twist)
        self.assertTrue(all(not w.startswith("VEL,") for w in conn.writes))

        # 3. Also test when only DIAG arrives showing rosEStop=1 (without a prior NACK)
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        diag_seq = node._diag_query
        node.reader._accept_line(
            f"DIAG,{diag_seq},2,ESTOP_ACTIVE,1,0,0,CMD_TIMEOUT_500MS,1,0,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertIn("CMD_TIMEOUT_500MS", node.fault_reason)

        # 4. Also test DIAG confirmation timeout (>0.3s)
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)
        node._diag_query_time = time.monotonic() - 0.5
        node._watchdog()
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertIn("confirmation timeout", node.fault_reason)

    def test_manual_cmd_timeout_fault_recovery_and_subsequent_confirmed_arm(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)
        node.firmware_estop = True
        node.firmware_fault = "CMD_TIMEOUT_500MS"
        conn.writes.clear()

        # 1. Reject manual FAULT_ACK if wheels are moving
        node._last_wheel_deltas = (15, 15)
        self.assertFalse(node.request_fault_ack("CMD_TIMEOUT_500MS"))
        self.assertIn("wheel motion", node.fault_reason)
        self.assertFalse(any(w.startswith("FAULT_ACK,") for w in conn.writes))

        # 2. Reject manual FAULT_ACK if emergency_stop is not latched
        node._last_wheel_deltas = (0, 0)
        node.safety.set_emergency_stop(False)
        self.assertFalse(node.request_fault_ack("CMD_TIMEOUT_500MS"))
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(any(w.startswith("FAULT_ACK,") for w in conn.writes))

        # 3. Stationary + ESTOP=1 + manual confirmation -> sends STOP, ESTOP,1, FAULT_ACK
        conn.writes.clear()
        node._on_acknowledge_fault(SimpleNamespace(data="CMD_TIMEOUT_500MS"))
        self.assertEqual(node._fault_ack_pending, "CMD_TIMEOUT_500MS")
        self.assertTrue(any(w.startswith("STOP,") for w in conn.writes))
        self.assertTrue(any(w.startswith("ESTOP,") and w.endswith(",1\n") for w in conn.writes))
        self.assertTrue(
            any(
                w.startswith("FAULT_ACK,") and w.endswith(",CMD_TIMEOUT_500MS\n")
                for w in conn.writes
            )
        )

        # 4. Firmware replies ACK,<seq>,FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1 after 250ms quiet check
        ack_seq = node._fault_ack_seq
        self.assertIsNotNone(ack_seq)
        node.reader._accept_line(
            f"ACK,{ack_seq},FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertIsNone(node._fault_ack_pending)
        self.assertIsNone(node._fault_ack_seq)
        self.assertEqual(node.firmware_fault, "NONE")
        self.assertTrue(node.firmware_estop)
        self.assertTrue(node.safety.emergency_stop)  # Must remain in ESTOP until operator clears!

        # 5. Operator explicitly clears emergency stop -> DIAG confirms estop=0, fault=NONE -> VEL allowed
        conn.writes.clear()
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node.safety.emergency_stop)
        diag_seq = node._diag_query
        node.reader._accept_line(
            f"DIAG,{diag_seq},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)
        self.assertFalse(node.firmware_estop)
        self.assertEqual(node.firmware_fault, "NONE")

        conn.writes.clear()
        twist = SimpleNamespace(
            linear=SimpleNamespace(x=-0.08),
            angular=SimpleNamespace(z=0.0),
        )
        node._on_cmd_vel(twist)
        self.assertEqual(len(conn.writes), 1)
        self.assertTrue(conn.writes[0].startswith("VEL,"))
        self.assertIn("-0.080000,-0.080000", conn.writes[0])

    def test_single_process_20hz_pulse_tool_sends_immediate_stop_and_estop(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active and status["firmware_fault"] == "NONE":
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
            elif active:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
        )
        self.assertTrue(ok, summary)
        self.assertEqual(frames, 20)
        # First event clears ESTOP; then 20 Twist frames at 50 ms intervals;
        # then immediate Twist(0, 0) + ESTOP(True) in the same process with 0 ms gap!
        self.assertEqual(events[0][0:2], ("ESTOP", False))
        motion_twists = [e for e in events if e[0] == "TWIST" and e[1] != 0.0]
        self.assertEqual(len(motion_twists), 20)
        for prev, curr in zip(motion_twists, motion_twists[1:]):
            self.assertAlmostEqual(curr[3] - prev[3], 0.05, places=3)
        # Verify final cleanup in `finally:` sent Twist(0,0) and ESTOP(True)
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        self.assertEqual(status["emergency_stop"], "true")

        # Also verify refusal to arm when CMD_TIMEOUT_500MS is latched (no auto-clear!)
        events.clear()
        status["firmware_fault"] = "CMD_TIMEOUT_500MS"
        ok_fault, summary_fault, frames_fault = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=-0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
        )
        self.assertFalse(ok_fault)
        self.assertEqual(frames_fault, 0)
        self.assertIn("--ack-fault CMD_TIMEOUT_500MS", summary_fault)
        # Even on early refusal, finally: block asserts Twist(0,0) and ESTOP(True)
        self.assertTrue(all(e[0] != "ESTOP" or e[1] is True for e in events))

    def test_connect_queries_diag_reports_unknown_until_confirmed_and_distinguishes_fault(self):
        import time
        from types import SimpleNamespace
        from unittest.mock import patch

        node, conn = self._make_node()
        self.assertEqual(node.firmware_fault, "UNKNOWN")
        self.assertTrue(node.firmware_estop)
        self.assertIsNotNone(node._diag_query)
        self.assertTrue(any(w.startswith("GET,") and w.endswith(",DIAG\n") for w in conn.writes))

        self._sync_stationary_encoders(node)
        twist = SimpleNamespace(
            linear=SimpleNamespace(x=0.08),
            angular=SimpleNamespace(z=0.0),
        )

        # While firmware_fault is UNKNOWN, even if software estop were cleared unexpectedly,
        # VEL must stay locked and only STOP may be emitted.
        node.firmware_estop = False
        node.safety.set_emergency_stop(False)
        conn.writes.clear()
        node._on_cmd_vel(twist)
        self.assertEqual(node.firmware_fault, "UNKNOWN")
        self.assertTrue(all(not w.startswith("VEL,") for w in conn.writes))

        # Re-latch ESTOP on connect and test initial DIAG timeout keeping UNKNOWN
        node.safety.set_emergency_stop(True)
        node.firmware_estop = True
        node._diag_query_time = time.monotonic() - 0.5
        node._watchdog()
        self.assertIsNone(node._diag_query)
        self.assertEqual(node.firmware_fault, "UNKNOWN")
        self.assertIn("UNKNOWN", node.fault_reason)
        conn.writes.clear()
        node._on_cmd_vel(twist)
        self.assertTrue(all(not w.startswith("VEL,") for w in conn.writes))

        # Now test reconnect receiving real latched fault vs STARTUP_ESTOP via connect DIAG
        fake_serial_mod = SimpleNamespace(Serial=lambda *a, **kw: conn)
        with patch.dict(node._connect.__globals__, {"serial": fake_serial_mod}):
            node._disconnect("reconnect test")
            self.assertEqual(node.firmware_fault, "UNKNOWN")
            conn.closed = False
            conn.is_open = True
            conn.writes.clear()
            node._connect()
            self.assertEqual(node.firmware_fault, "UNKNOWN")
            diag_seq_1 = node._diag_query
            self.assertIsNotNone(diag_seq_1)
            self.assertTrue(
                any(w == f"GET,{diag_seq_1},DIAG\n" for w in conn.writes)
            )
            self._sync_stationary_encoders(node)
            node.reader._accept_line(
                f"DIAG,{diag_seq_1},4,ESTOP_ACTIVE,1,0,0,CMD_TIMEOUT_500MS,1,0,0,0".encode("ascii"),
                time.monotonic_ns(),
            )
            node._read_serial()
            self.assertEqual(node.firmware_fault, "CMD_TIMEOUT_500MS")
            self.assertTrue(node.firmware_estop)
            self.assertTrue(node.safety.emergency_stop)
            self.assertIn("CMD_TIMEOUT_500MS", node.fault_reason)

            # Contrast with clean boot STARTUP_ESTOP reported by ESP32 DIAG
            node._disconnect("clean boot test")
            conn.closed = False
            conn.is_open = True
            node._connect()
            self._sync_stationary_encoders(node)
            diag_seq_2 = node._diag_query
            node.reader._accept_line(
                f"DIAG,{diag_seq_2},0,NONE,1,0,0,STARTUP_ESTOP,1,0,0,0".encode("ascii"),
                time.monotonic_ns(),
            )
            node._read_serial()
            self.assertEqual(node.firmware_fault, "STARTUP_ESTOP")
            self.assertTrue(node.firmware_estop)
            self.assertTrue(node.safety.emergency_stop)

    def test_on_firmware_status_rejects_stale_or_unmatched_diag_and_fault_ack(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)

        # 1. Request ESTOP release -> waiting on specific _diag_query sequence
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)
        expected_diag_seq = node._diag_query
        stale_seq = str(int(expected_diag_seq) + 999)

        # Mismatched DIAG sequence must be ignored and MUST NOT release ESTOP
        now_ns = time.monotonic_ns()
        node.reader._accept_line(
            f"DIAG,{stale_seq},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"),
            now_ns,
        )
        # TEL / STAT telemetry packets must also NOT substitute for pending DIAG sequence
        node.reader._accept_line(
            f"TEL,{expected_diag_seq},0,0,0,0,0,0,0,0,0,NONE,12.1,0,1000,0,0".encode("ascii"),
            now_ns,
        )
        node._read_serial()
        self.assertTrue(node.safety.emergency_stop)
        self.assertTrue(node._estop_release_pending)
        self.assertEqual(node._diag_query, expected_diag_seq)

        # Exact matching DIAG sequence confirms release
        node.reader._accept_line(
            f"DIAG,{expected_diag_seq},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)
        self.assertFalse(node._estop_release_pending)
        self.assertIsNone(node._diag_query)

        # 2. Latch CMD_TIMEOUT_500MS and verify stale/unmatched ACK_FAULT_ACK is rejected
        node._fault("simulated timeout")
        node.firmware_fault = "CMD_TIMEOUT_500MS"
        node._on_acknowledge_fault(SimpleNamespace(data="CMD_TIMEOUT_500MS"))
        ack_seq = node._fault_ack_seq
        stale_ack_seq = str(int(ack_seq) + 77)

        # Wrong sequence
        node.reader._accept_line(
            f"ACK,{stale_ack_seq},FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1".encode("ascii"),
            time.monotonic_ns(),
        )
        # Wrong fault name even with matching sequence
        node.reader._accept_line(
            f"ACK,{ack_seq},FAULT_ACK,PROFILE_NOT_STARTED,ESTOP_1".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node._fault_ack_pending, "CMD_TIMEOUT_500MS")
        self.assertEqual(node._fault_ack_seq, ack_seq)
        self.assertEqual(node.firmware_fault, "CMD_TIMEOUT_500MS")

        # Matching seq + fault clears firmware_fault while keeping ESTOP=1
        node.reader._accept_line(
            f"ACK,{ack_seq},FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertIsNone(node._fault_ack_pending)
        self.assertIsNone(node._fault_ack_seq)
        self.assertEqual(node.firmware_fault, "NONE")
        self.assertTrue(node.safety.emergency_stop)

        # Unrelated late ACK_FAULT_ACK when nothing is pending is also ignored
        node.firmware_fault = "CMD_TIMEOUT_500MS"
        node.reader._accept_line(
            f"ACK,{ack_seq},FAULT_ACK,CMD_TIMEOUT_500MS,ESTOP_1".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.firmware_fault, "CMD_TIMEOUT_500MS")

    def test_pulse_tool_isolated_topics_and_subscriber_verification_before_arm(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        # 1. Verify CLI topic resolution (default, --isolated, and explicit overrides)
        parser = pulse_mod.build_arg_parser()
        default_topics = pulse_mod.resolve_topics(parser.parse_args(["--status"]))
        self.assertEqual(default_topics["cmd_vel"], "/cmd_vel")
        self.assertEqual(default_topics["estop"], "/hardware/emergency_stop")

        iso_topics = pulse_mod.resolve_topics(
            parser.parse_args(["--isolated", "--linear", "0.08"])
        )
        self.assertEqual(iso_topics["cmd_vel"], "/pi5_test_no_cmd_vel")
        self.assertEqual(iso_topics["estop"], "/pi5_test_no_estop_clear")
        self.assertEqual(iso_topics["ack_fault"], "/hardware/acknowledge_fault")

        custom_topics = pulse_mod.resolve_topics(
            parser.parse_args([
                "--isolated",
                "--cmd-vel-topic", "/custom_cmd",
                "--estop-topic", "/custom_estop",
                "--ack-fault-topic", "/custom_ack",
                "--linear", "0.08",
            ])
        )
        self.assertEqual(custom_topics["cmd_vel"], "/custom_cmd")
        self.assertEqual(custom_topics["estop"], "/custom_estop")
        self.assertEqual(custom_topics["ack_fault"], "/custom_ack")

        events = []
        fake_now = [200.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", lin, ang))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        # 2. Refuse to ARM when subscriber counts != 1 (0 subscribers or 2 subscribers)
        for bad_counts in (
            {"cmd_vel": 0, "estop": 1},
            {"cmd_vel": 1, "estop": 0},
            {"cmd_vel": 2, "estop": 1},
        ):
            events.clear()
            ok, msg, frames = pulse_mod.execute_pulse_sequence(
                publish_estop=publish_estop,
                publish_twist=publish_twist,
                spin_step=spin_step,
                get_status=lambda: dict(status),
                linear_x=0.08,
                angular_z=0.0,
                duration_s=0.5,
                clock=lambda: fake_now[0],
                get_subscriber_counts=lambda c=bad_counts: c,
                cmd_vel_topic="/pi5_test_no_cmd_vel",
                estop_topic="/pi5_test_no_estop_clear",
            )
            self.assertFalse(ok)
            self.assertEqual(frames, 0)
            self.assertIn("subscriber check failed before ARM", msg)
            self.assertIn("/pi5_test_no_cmd_vel", msg)
            self.assertTrue(all(e[0] != "ESTOP" or e[1] is True for e in events))

        # 3. Refuse to ARM when firmware_fault is UNKNOWN
        events.clear()
        status["firmware_fault"] = "UNKNOWN"
        ok_unk, msg_unk, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
            get_subscriber_counts=lambda: {"cmd_vel": 1, "estop": 1},
        )
        self.assertFalse(ok_unk)
        self.assertIn("UNKNOWN", msg_unk)
        self.assertTrue(all(e[0] != "ESTOP" or e[1] is True for e in events))

        # 4. execute_manual_fault_ack also checks subscriber counts before sending FAULT_ACK
        ack_sent = []
        ok_ack, msg_ack = pulse_mod.execute_manual_fault_ack(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            publish_fault_ack=ack_sent.append,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            get_odom_speed=lambda: (0.0, 0.0),
            fault_name="CMD_TIMEOUT_500MS",
            clock=lambda: fake_now[0],
            get_subscriber_counts=lambda: {"cmd_vel": 1, "estop": 1, "ack_fault": 0},
            estop_topic="/pi5_test_no_estop_clear",
            ack_fault_topic="/hardware/acknowledge_fault",
        )
        self.assertFalse(ok_ack)
        self.assertEqual(ack_sent, [])
        self.assertIn("subscriber check failed before FAULT_ACK", msg_ack)

    def test_tel_polling_5hz_sequence_staleness_timeout_and_never_replaces_diag_or_fault_ack(self):
        import json
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)

        # 1. While firmware_fault is UNKNOWN (connect DIAG not yet confirmed),
        #    unsolicited TEL must NEVER clear UNKNOWN and _watchdog does not poll TEL yet.
        connect_diag_seq = node._diag_query
        node.reader._accept_line(
            f"TEL,{connect_diag_seq},0,0,0,0,0,0,0,0,1,STARTUP_ESTOP,11.9,0,1000,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.firmware_fault, "UNKNOWN")
        self.assertEqual(node.tel_stale_total, 1)
        self.assertEqual(node.tel_samples_total, 0)

        # Confirm initial connect DIAG -> firmware_fault becomes STARTUP_ESTOP
        node.reader._accept_line(
            f"DIAG,{connect_diag_seq},0,NONE,1,0,0,STARTUP_ESTOP,1,0,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.firmware_fault, "STARTUP_ESTOP")

        # 2. _watchdog() polls GET,<seq>,TEL at 5 Hz (0.2s) and bounds in-flight queries to 1
        conn.writes.clear()
        node._watchdog()
        self.assertIsNotNone(node._tel_query)
        tel_seq_1 = node._tel_query
        self.assertEqual(conn.writes, [f"GET,{tel_seq_1},TEL\n"])

        # Immediate second _watchdog() call must NOT send another GET,TEL while one is pending
        conn.writes.clear()
        node._watchdog()
        self.assertEqual(conn.writes, [])
        self.assertEqual(node._tel_query, tel_seq_1)

        # 3. Stale/mismatched sequence TEL is rejected and increments tel_stale_total
        wrong_seq = int(tel_seq_1) + 50
        node.reader._accept_line(
            f"TEL,{wrong_seq},0.08,0.08,0.05,0.06,40,42,10,12,0,NONE,11.8,0,1200,0.05,0.06".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.tel_samples_total, 0)
        self.assertEqual(node.tel_stale_total, 2)
        self.assertEqual(node._tel_query, tel_seq_1)

        # 4. Matching TEL response is accepted and published as JSON on /hardware/motor_telemetry
        node.reader._accept_line(
            f"TEL,{tel_seq_1},0.08000,0.08000,0.05500,0.06100,41,43,12,14,1,STARTUP_ESTOP,11.820,0,1300,0.05700,0.06300".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertIsNone(node._tel_query)
        self.assertEqual(node.tel_samples_total, 1)
        self.assertIsNotNone(node.last_telemetry)
        self.assertEqual(node.last_telemetry["sequence"], int(tel_seq_1))
        self.assertAlmostEqual(node.last_telemetry["left_measured_mps"], 0.055)
        self.assertAlmostEqual(node.last_telemetry["right_measured_mps"], 0.061)
        self.assertEqual((node.last_telemetry["left_pwm"], node.last_telemetry["right_pwm"]), (41, 43))
        self.assertEqual((node.last_telemetry["left_delta"], node.last_telemetry["right_delta"]), (12, 14))
        self.assertAlmostEqual(node.last_telemetry["vin"], 11.82)
        published_msg = node.telemetry_publisher.publish.call_args[0][0]
        parsed_json = json.loads(published_msg.data)
        self.assertEqual(parsed_json["sequence"], int(tel_seq_1))
        self.assertEqual(parsed_json["timestamp_ms"], 1300)

        # 5. Backwards timestamp on the same boot_id is rejected as stale
        node._tel_query_time = time.monotonic() - 0.25
        node._watchdog()
        tel_seq_2 = node._tel_query
        self.assertIsNotNone(tel_seq_2)
        node.reader._accept_line(
            f"TEL,{tel_seq_2},0.08,0.08,0.05,0.06,41,43,12,14,1,STARTUP_ESTOP,11.82,0,1250,0.05,0.06".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.tel_samples_total, 1)
        self.assertEqual(node.tel_stale_total, 3)
        self.assertIsNone(node._tel_query)

        # 5b. Duplicate TEL sequence / unsolicited retransmission is rejected as stale
        node._tel_query_time = time.monotonic() - 0.25
        node._watchdog()
        tel_seq_3 = node._tel_query
        self.assertIsNotNone(tel_seq_3)
        node.reader._accept_line(
            f"TEL,{tel_seq_3},0.08,0.08,0.05,0.06,41,43,12,14,1,STARTUP_ESTOP,11.82,0,1400,0.05,0.06".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.tel_samples_total, 2)
        self.assertEqual(node.tel_stale_total, 3)
        self.assertIsNone(node._tel_query)

        # Retransmit the identical tel_seq_3 packet while no query is pending -> rejected!
        node.reader._accept_line(
            f"TEL,{tel_seq_3},0.08,0.08,0.05,0.06,41,43,12,14,1,STARTUP_ESTOP,11.82,0,1400,0.05,0.06".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertEqual(node.tel_samples_total, 2)
        self.assertEqual(node.tel_stale_total, 4)

        # 6. TEL timeout (>=0.4s) increments tel_timeout_total and clears _tel_query
        node._tel_query_time = time.monotonic() - 0.25
        node._watchdog()
        self.assertIsNotNone(node._tel_query)
        node._tel_query_time = time.monotonic() - 0.5
        node._watchdog()
        self.assertEqual(node.tel_timeout_total, 1)

        # 7. TEL must NEVER substitute for ESTOP release DIAG or FAULT_ACK
        node._on_emergency_stop(SimpleNamespace(data=False))
        self.assertTrue(node._estop_release_pending)
        diag_seq = node._diag_query
        node._query_firmware_tel(time.monotonic())
        node.reader._accept_line(
            f"TEL,{node._tel_query},0,0,0,0,0,0,0,0,0,NONE,11.9,0,1500,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertTrue(node.safety.emergency_stop)
        self.assertTrue(node._estop_release_pending)
        self.assertEqual(node._diag_query, diag_seq)

        # 8. If armed and TEL reports firmware fault/ESTOP, node latches ESTOP immediately
        node.reader._accept_line(
            f"DIAG,{diag_seq},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertFalse(node.safety.emergency_stop)

        node._tel_query_time = time.monotonic() - 0.25
        node._watchdog()
        tel_seq_fault = node._tel_query
        node.reader._accept_line(
            f"TEL,{tel_seq_fault},0.08,0.08,0.0,0.0,0,0,0,0,1,CMD_TIMEOUT_500MS,11.8,0,1800,0.0,0.0".encode("ascii"),
            time.monotonic_ns(),
        )
        node._read_serial()
        self.assertTrue(node.safety.emergency_stop)
        self.assertTrue(node.firmware_estop)
        self.assertEqual(node.firmware_fault, "CMD_TIMEOUT_500MS")

    def test_telemetry_csv_export_trial_report_and_motion_verification(self):
        import csv
        import importlib.util
        from pathlib import Path
        import tempfile

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        samples = [
            {
                "host_time_s": 100.1,
                "timestamp_ms": 2000,
                "sequence": 10,
                "left_target_mps": 0.08,
                "right_target_mps": 0.08,
                "left_measured_mps": 0.045,
                "right_measured_mps": 0.052,
                "left_raw_mps": 0.048,
                "right_raw_mps": 0.055,
                "left_pwm": 40,
                "right_pwm": 42,
                "left_delta": 18,
                "right_delta": 22,
                "vin": 11.85,
                "i2c_error": 0,
                "firmware_estop": False,
                "firmware_fault": "NONE",
                "emergency_stop": False,
            },
            {
                "host_time_s": 100.3,
                "timestamp_ms": 2200,
                "sequence": 11,
                "left_target_mps": 0.08,
                "right_target_mps": 0.08,
                "left_measured_mps": 0.055,
                "right_measured_mps": 0.062,
                "left_raw_mps": 0.056,
                "right_raw_mps": 0.063,
                "left_pwm": 44,
                "right_pwm": 46,
                "left_delta": 28,
                "right_delta": 35,
                "vin": 11.80,
                "i2c_error": 0,
                "firmware_estop": False,
                "firmware_fault": "NONE",
                "emergency_stop": False,
            },
            {
                "host_time_s": 100.5,
                "timestamp_ms": 2400,
                "sequence": 12,
                "left_target_mps": 0.08,
                "right_target_mps": 0.08,
                "left_measured_mps": 0.059,
                "right_measured_mps": 0.066,
                "left_raw_mps": 0.060,
                "right_raw_mps": 0.067,
                "left_pwm": 45,
                "right_pwm": 48,
                "left_delta": 29,
                "right_delta": 36,
                "vin": 11.78,
                "i2c_error": 0,
                "firmware_estop": False,
                "firmware_fault": "NONE",
                "emergency_stop": False,
            },
        ]

        # 1. Verify CSV export writes all required columns and rows
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_file = Path(tmpdir) / "motor_trial.csv"
            pulse_mod.write_telemetry_csv(csv_file, samples)
            with csv_file.open("r", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 3)
            for col in (
                "timestamp_ms",
                "left_target_mps",
                "right_target_mps",
                "left_measured_mps",
                "right_measured_mps",
                "left_pwm",
                "right_pwm",
                "left_delta",
                "right_delta",
                "vin",
                "firmware_fault",
            ):
                self.assertIn(col, rows[0])
            self.assertEqual(rows[2]["left_pwm"], "45")
            self.assertEqual(rows[2]["right_pwm"], "48")

        # 2. Verify post-trial report metrics
        initial_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }
        final_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "175",
            "right_encoder_count": "-193",
            "nack_total": "0",
            "malformed_total": "0",
        }
        report = pulse_mod.build_trial_report(
            samples=samples,
            initial_status=initial_status,
            final_status=final_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=True,
        )
        self.assertTrue(report["motion_pass"])
        self.assertTrue(report["motion_confirmed"])
        self.assertTrue(report["post_stop_estop_confirmed"])
        self.assertEqual(report["valid_samples"], 3)
        self.assertAlmostEqual(report["left_mean_measured_mps"], (0.045 + 0.055 + 0.059) / 3)
        self.assertAlmostEqual(report["right_mean_measured_mps"], (0.052 + 0.062 + 0.066) / 3)
        self.assertAlmostEqual(report["left_tail_measured_mps"], 0.059)
        self.assertAlmostEqual(report["right_tail_measured_mps"], 0.066)
        self.assertEqual((report["left_max_pwm"], report["right_max_pwm"]), (45, 48))
        self.assertGreater(report["left_speed_error_mps"], 0.02)
        self.assertEqual((report["tel_left_delta_ticks"], report["tel_right_delta_ticks"]), (75, 93))

        # 3. Verify execute_pulse_sequence MUST NOT report PASS when cmd_vel succeeds
        #    but no telemetry/encoder motion was confirmed!
        fake_now = [300.0]
        live_status = dict(initial_status)

        def publish_estop(active: bool):
            live_status["emergency_stop"] = "true" if active else "false"
            live_status["firmware_estop"] = "true" if active else "false"
            live_status["firmware_estop_confirmed"] = "true"

        def publish_twist(lin: float, ang: float):
            pass

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok_no_tel, msg_no_tel, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(live_status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [],
        )
        self.assertFalse(ok_no_tel)
        self.assertGreater(frames, 0)
        self.assertIn("no valid motor telemetry samples", msg_no_tel)
        self.assertEqual(live_status["emergency_stop"], "true")

        # Also fail if telemetry samples exist but report zero motion (0 ticks, 0 m/s)
        zero_sample = dict(samples[0], left_measured_mps=0.0, right_measured_mps=0.0, left_delta=0, right_delta=0)
        ok_zero_motion, msg_zero_motion, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(live_status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [zero_sample],
        )
        self.assertFalse(ok_zero_motion)
        self.assertIn("wheel did not move", msg_zero_motion)

    def test_motor_pulse_estop_post_stop_status_latency_and_timeout(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        # 1. Latency test: status update delayed by 0.8s (<= 1.5s timeout) -> PASS
        fake_now = [100.0]
        status_rev = [0]
        stop_sent_time = [None]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }

        def publish_estop(active: bool):
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                if stop_sent_time[0] is None:
                    stop_sent_time[0] = fake_now[0]

        def publish_twist(lin: float, ang: float):
            pass

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            # If STOP + ESTOP=1 was sent, delay the status arrival until 0.8s later
            if stop_sent_time[0] is not None and fake_now[0] >= stop_sent_time[0] + 0.8:
                if status["emergency_stop"] != "true":
                    status["emergency_stop"] = "true"
                    status["firmware_estop"] = "true"
                    status["firmware_estop_confirmed"] = "true"
                    status["left_encoder_count"] = "175"
                    status["right_encoder_count"] = "-193"
                    status_rev[0] += 1

        active_sample = {
            "host_time_s": 100.2,
            "timestamp_ms": 1200,
            "sequence": 1,
            "left_target_mps": 0.08,
            "right_target_mps": 0.08,
            "left_measured_mps": 0.055,
            "right_measured_mps": 0.062,
            "left_raw_mps": 0.056,
            "right_raw_mps": 0.063,
            "left_pwm": 42,
            "right_pwm": 44,
            "left_delta": 20,
            "right_delta": 25,
            "vin": 11.8,
            "i2c_error": 0,
            "firmware_estop": False,
            "firmware_fault": "NONE",
            "emergency_stop": False,
        }

        ok_delayed, summary_delayed, frames_delayed = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            post_stop_timeout_s=1.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [active_sample],
            get_status_revision=lambda: status_rev[0],
        )
        self.assertTrue(ok_delayed, summary_delayed)
        self.assertEqual(frames_delayed, 20)
        self.assertIn("completed 20 frames", summary_delayed)
        self.assertEqual(status["emergency_stop"], "true")
        self.assertEqual(status["firmware_estop"], "true")

        # 2. Timeout test: firmware_estop never confirms within 1.5s -> FAIL
        fake_now[0] = 200.0
        status_rev[0] = 0
        status["emergency_stop"] = "true"
        status["firmware_estop"] = "true"

        def publish_estop_timeout(active: bool):
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status_rev[0] += 1
            else:
                # Even if emergency_stop transitions, firmware_estop stays false
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "false"
                status_rev[0] += 1

        def spin_step_timeout(dt: float):
            fake_now[0] += max(0.001, dt)

        ok_timeout, summary_timeout, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop_timeout,
            publish_twist=publish_twist,
            spin_step=spin_step_timeout,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            rate_hz=20.0,
            post_stop_timeout_s=1.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [active_sample],
            get_status_revision=lambda: status_rev[0],
        )
        self.assertFalse(ok_timeout)
        self.assertIn("post-stop ESTOP not confirmed within 1.5s", summary_timeout)
        self.assertIn("firmware_estop=false", summary_timeout)

        # 3. Missing firmware_estop field -> does not default to true, times out -> FAIL
        fake_now[0] = 300.0
        status_rev[0] = 0
        status["emergency_stop"] = "true"
        status["firmware_estop"] = "true"

        def publish_estop_missing_field(active: bool):
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status_rev[0] += 1
            else:
                status["emergency_stop"] = "true"
                status.pop("firmware_estop", None)
                status_rev[0] += 1

        ok_missing, summary_missing, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop_missing_field,
            publish_twist=publish_twist,
            spin_step=spin_step_timeout,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            rate_hz=20.0,
            post_stop_timeout_s=1.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [active_sample],
            get_status_revision=lambda: status_rev[0],
        )
        self.assertFalse(ok_missing)
        self.assertIn("post-stop ESTOP not confirmed within 1.5s", summary_missing)
        self.assertIn("firmware_estop=None", summary_missing)

    def test_motor_pulse_dual_wheel_motion_direction_validation_and_reporting(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        sample = {
            "host_time_s": 100.1,
            "timestamp_ms": 1000,
            "sequence": 1,
            "left_target_mps": 0.08,
            "right_target_mps": 0.08,
            "left_measured_mps": 0.055,
            "right_measured_mps": 0.058,
            "left_raw_mps": 0.055,
            "right_raw_mps": 0.058,
            "left_pwm": 42,
            "right_pwm": 45,
            "left_delta": 20,
            "right_delta": 25,
            "vin": 11.8,
            "i2c_error": 0,
            "firmware_estop": False,
            "firmware_fault": "NONE",
            "emergency_stop": False,
        }
        base_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "nack_total": "0",
            "malformed_total": "0",
        }

        # 1. Forward trial (linear_x = 0.08):
        # 1a. Left only moves (+75), Right stationary (0) -> FAIL (right did not move)
        r_left_only = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="175", right_encoder_count="-100"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_left_only["motion_confirmed"])
        self.assertFalse(r_left_only["motion_pass"])
        self.assertIn("right wheel did not move", r_left_only["failure_reason"])

        # 1b. Right only moves (-93), Left stationary (0) -> FAIL (left did not move)
        r_right_only = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="100", right_encoder_count="-193"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_right_only["motion_confirmed"])
        self.assertFalse(r_right_only["motion_pass"])
        self.assertIn("left wheel did not move", r_right_only["failure_reason"])

        # 1c. Left moves reverse (-75) when forward commanded -> FAIL
        r_left_rev = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="25", right_encoder_count="-193"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_left_rev["motion_confirmed"])
        self.assertFalse(r_left_rev["motion_pass"])
        self.assertIn("left wheel moved in opposite direction", r_left_rev["failure_reason"])

        # 1d. Right moves reverse (+93, ticks increase) when forward commanded -> FAIL
        r_right_rev = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="175", right_encoder_count="-7"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_right_rev["motion_confirmed"])
        self.assertFalse(r_right_rev["motion_pass"])
        self.assertIn("right wheel moved in opposite direction", r_right_rev["failure_reason"])

        # 1e. Both wheels correct forward (Left +75, Right -93) -> PASS
        r_both_fwd = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="175", right_encoder_count="-193"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=True,
        )
        self.assertTrue(r_both_fwd["command_stream_pass"])
        self.assertTrue(r_both_fwd["motion_confirmed"])
        self.assertTrue(r_both_fwd["post_stop_estop_confirmed"])
        self.assertTrue(r_both_fwd["motion_pass"])
        self.assertEqual(r_both_fwd["status_left_delta_ticks"], 75)
        self.assertEqual(r_both_fwd["status_right_delta_ticks"], -93)
        # Measured speed is 0.055 m/s vs 0.080 m/s -> speed tracking is False, but motion_pass is True!
        self.assertFalse(r_both_fwd["speed_tracking_pass"])

        # 2. Reverse trial (linear_x = -0.08):
        # 2a. Both wheels correct reverse (Left -75, Right +64) -> PASS
        rev_sample = dict(sample, left_target_mps=-0.08, right_target_mps=-0.08,
                          left_measured_mps=-0.052, right_measured_mps=-0.054)
        r_both_rev = pulse_mod.build_trial_report(
            samples=[rev_sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="25", right_encoder_count="-36"),
            commanded_linear_x=-0.08,
            commanded_angular_z=0.0,
            command_stream_pass=True,
        )
        self.assertTrue(r_both_rev["command_stream_pass"])
        self.assertTrue(r_both_rev["motion_confirmed"])
        self.assertTrue(r_both_rev["motion_pass"])
        self.assertEqual(r_both_rev["status_left_delta_ticks"], -75)
        self.assertEqual(r_both_rev["status_right_delta_ticks"], 64)

        # 2b. Right wheel moves negative ticks (-64) when reverse commanded -> FAIL
        r_rev_wrong = pulse_mod.build_trial_report(
            samples=[rev_sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="25", right_encoder_count="-164"),
            commanded_linear_x=-0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_rev_wrong["motion_confirmed"])
        self.assertIn("right wheel moved in opposite direction", r_rev_wrong["failure_reason"])

        # 3. Pivot / Differential turn: Left stationary, Right commanded forward (-ticks)
        # linear_x = 0.04, angular_z = 0.32, wheel_separation = 0.25 -> left = 0.04 - 0.04 = 0.0, right = 0.04 + 0.04 = 0.08
        # 3a. Uncommanded Left moves 15 ticks (> noise threshold 4) -> FAIL
        r_uncommanded = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="115", right_encoder_count="-193"),
            commanded_linear_x=0.04,
            commanded_angular_z=0.32,
            wheel_separation=0.25,
            noise_ticks_threshold=4,
        )
        self.assertFalse(r_uncommanded["motion_confirmed"])
        self.assertIn("uncommanded left wheel moved", r_uncommanded["failure_reason"])

        # 3b. Uncommanded Left within noise threshold (2 ticks <= 4), Right moves (-93) -> PASS
        r_pivot_ok = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(base_status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(base_status, left_encoder_count="102", right_encoder_count="-193"),
            commanded_linear_x=0.04,
            commanded_angular_z=0.32,
            wheel_separation=0.25,
            noise_ticks_threshold=4,
            command_stream_pass=True,
        )
        self.assertTrue(r_pivot_ok["motion_confirmed"])
        self.assertTrue(r_pivot_ok["motion_pass"])

    def test_motor_telemetry_missing_samples_and_staleness(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        base_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }

        # 1. Zero telemetry samples during motion trial -> FAIL
        r_empty = pulse_mod.build_trial_report(
            samples=[],
            initial_status=base_status,
            final_status=dict(base_status, left_encoder_count="175", right_encoder_count="-193"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_empty["motion_pass"])
        self.assertIn("no valid motor telemetry samples received", r_empty["failure_reason"])

        # 2. Missing cumulative encoder counts from status -> FAIL
        missing_counts_status = dict(base_status)
        missing_counts_status.pop("left_encoder_count")
        r_missing_counts = pulse_mod.build_trial_report(
            samples=[{"left_target_mps": 0.08, "right_target_mps": 0.08}],
            initial_status=missing_counts_status,
            final_status=missing_counts_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(r_missing_counts["motion_pass"])
        self.assertIn("cumulative encoder counts missing", r_missing_counts["failure_reason"])

    def test_regression_1_estop_triggered_mid_trial(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [0]
        frame_count = [0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))
            if lin != 0.0 or ang != 0.0:
                frame_count[0] += 1
                if frame_count[0] == 5:
                    status["emergency_stop"] = "true"
                    status["firmware_estop"] = "true"
                    status["firmware_estop_confirmed"] = "true"
                    status["fault_reason"] = "hardware emergency button pressed"
                    status_rev[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        self.assertFalse(ok)
        self.assertEqual(frames, 5)
        self.assertIn("emergency_stop tripped during motion", summary)
        self.assertIn("hardware emergency button pressed", summary)
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        self.assertEqual(status["emergency_stop"], "true")
        self.assertEqual(status["firmware_estop"], "true")
        self.assertEqual(status["firmware_estop_confirmed"], "true")
        self.assertNotIn(("ESTOP", False), [e[0:2] for e in events[1:]])

    def test_regression_2_arm_timeout(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            # Keep emergency_stop=true despite release request
            status["emergency_stop"] = "true"
            status["firmware_estop"] = "true"
            status["firmware_estop_confirmed"] = "true"
            status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            arm_timeout_s=0.2,
            post_stop_timeout_s=0.2,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        self.assertFalse(ok)
        self.assertEqual(frames, 0)
        self.assertIn("firmware ESTOP release was not confirmed", summary)
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        self.assertEqual(status["emergency_stop"], "true")

    def test_regression_3_firmware_does_not_confirm_estop_after_stop(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                # Firmware fails to confirm ESTOP (confirmed stays false)
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "false"
                status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            rate_hz=20.0,
            post_stop_timeout_s=0.2,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        self.assertFalse(ok)
        self.assertEqual(frames, 10)
        self.assertIn("post-stop ESTOP not confirmed within 0.2s", summary)
        self.assertIn("firmware_estop_confirmed=false", summary)
        estop_releases = [e for e in events if e[0] == "ESTOP" and not e[1]]
        self.assertEqual(len(estop_releases), 1)
        self.assertEqual(len(estop_releases), 1)

    def test_regression_4_diag_replies_with_wrong_sequence(self):
        import time
        from types import SimpleNamespace

        node, conn = self._make_node()
        self._sync_stationary_encoders(node)

        # Trigger ESTOP assertion
        node._on_emergency_stop(SimpleNamespace(data=True))
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node.firmware_estop_confirmed)
        self.assertIsNotNone(node._diag_query)
        expected_seq = node._diag_query
        wrong_seq = str(int(expected_seq) + 999)

        # DIAG with mismatched sequence must be rejected and must not confirm firmware ESTOP
        now_ns = time.monotonic_ns()
        node.reader._accept_line(
            f"DIAG,{wrong_seq},0,NONE,1,0,0,NONE,1,0,0,0".encode("ascii"),
            now_ns,
        )
        node._read_serial()
        self.assertFalse(node.firmware_estop_confirmed)
        self.assertEqual(node._diag_query, expected_seq)

        # Matching sequence confirms firmware ESTOP
        node.reader._accept_line(
            f"DIAG,{expected_seq},0,NONE,1,0,0,NONE,1,0,0,0".encode("ascii"),
            now_ns,
        )
        node._read_serial()
        self.assertTrue(node.firmware_estop_confirmed)
        self.assertIsNone(node._diag_query)

        # Query DIAG again while holding ESTOP: if firmware reports estop=0, node trips fault
        node._on_emergency_stop(SimpleNamespace(data=True))
        seq_estop0 = node._diag_query
        node.reader._accept_line(
            f"DIAG,{seq_estop0},0,NONE,0,0,0,NONE,1,0,0,0".encode("ascii"),
            now_ns,
        )
        node._read_serial()
        self.assertTrue(node.safety.emergency_stop)
        self.assertFalse(node.firmware_estop_confirmed)
        self.assertIn("firmware reported ESTOP inactive", node.fault_reason)

    def test_regression_5_firmware_fault_exists_after_trial(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        samples = [
            {
                "timestamp_ms": 1000,
                "left_target_mps": 0.08,
                "right_target_mps": 0.08,
                "left_measured_mps": 0.055,
                "right_measured_mps": 0.062,
                "left_pwm": 44,
                "right_pwm": 46,
                "left_delta": 28,
                "right_delta": 35,
                "firmware_fault": "NONE",
            }
        ]

        initial_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }
        final_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "CMD_TIMEOUT_500MS",
            "left_encoder_count": "175",
            "right_encoder_count": "-193",
            "nack_total": "0",
            "malformed_total": "0",
        }

        report = pulse_mod.build_trial_report(
            samples=samples,
            initial_status=initial_status,
            final_status=final_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=True,
        )

        self.assertTrue(report["motion_confirmed"])
        self.assertTrue(report["post_stop_estop_confirmed"])
        self.assertFalse(report["motion_pass"])
        self.assertIn("firmware fault latched (CMD_TIMEOUT_500MS)", report["failure_reason"])

    def test_regression_6_no_valid_telemetry(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        initial_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }
        final_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "175",
            "right_encoder_count": "-193",
            "nack_total": "0",
            "malformed_total": "0",
        }

        report = pulse_mod.build_trial_report(
            samples=[],
            initial_status=initial_status,
            final_status=final_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=True,
        )

        self.assertEqual(report["valid_samples"], 0)
        self.assertFalse(report["speed_tracking_pass"])
        self.assertFalse(report["motion_pass"])
        self.assertIn("no valid motor telemetry samples received", report["failure_reason"])

    def test_regression_7_normal_trial_with_full_confirmation_and_pass(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
                status["left_encoder_count"] = "175"
                status["right_encoder_count"] = "-193"
                status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        sample = {
            "host_time_s": 100.2,
            "timestamp_ms": 1200,
            "sequence": 1,
            "left_target_mps": 0.08,
            "right_target_mps": 0.08,
            "left_measured_mps": 0.055,
            "right_measured_mps": 0.062,
            "left_raw_mps": 0.056,
            "right_raw_mps": 0.063,
            "left_pwm": 42,
            "right_pwm": 44,
            "left_delta": 20,
            "right_delta": 25,
            "vin": 11.8,
            "i2c_error": 0,
            "firmware_estop": False,
            "firmware_fault": "NONE",
            "emergency_stop": False,
        }

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            post_stop_timeout_s=1.5,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [sample],
            get_status_revision=lambda: status_rev[0],
        )

        self.assertTrue(ok, summary)
        self.assertEqual(frames, 20)
        self.assertIn("completed 20 frames", summary)
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        self.assertEqual(status["emergency_stop"], "true")
        self.assertEqual(status["firmware_estop"], "true")
        self.assertEqual(status["firmware_estop_confirmed"], "true")
        self.assertEqual(status["firmware_fault"], "NONE")

        # Verify full report metrics
        report = pulse_mod.build_trial_report(
            samples=[sample],
            initial_status=dict(status, left_encoder_count="100", right_encoder_count="-100"),
            final_status=dict(status, left_encoder_count="175", right_encoder_count="-193"),
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=ok,
        )
        self.assertTrue(report["command_stream_pass"])
        self.assertTrue(report["motion_confirmed"])
        self.assertTrue(report["post_stop_estop_confirmed"])
        self.assertTrue(report["motion_pass"])
        self.assertEqual(report["status_left_delta_ticks"], 75)
        self.assertEqual(report["status_right_delta_ticks"], -93)

    def test_regression_8_exception_at_frame_5_runs_post_stop_confirmation(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [1]
        frame_count = [0]
        post_stop_spins = [0]
        stop_occurred = [False]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                stop_occurred[0] = True

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))
            if lin != 0.0 or ang != 0.0:
                frame_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            if not stop_occurred[0] and frame_count[0] == 5:
                raise RuntimeError("simulated bus exception at frame 5")
            if stop_occurred[0]:
                post_stop_spins[0] += 1
                # Deliver fresh status update on 3rd spin after stop
                if post_stop_spins[0] == 3:
                    status["emergency_stop"] = "true"
                    status["firmware_estop"] = "true"
                    status["firmware_estop_confirmed"] = "true"
                    status_rev[0] += 1

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
            post_stop_timeout_s=1.0,
        )

        # 1. Must report FAIL
        self.assertFalse(ok)
        # 2. Exactly 5 frames published before exception
        self.assertEqual(frames, 5)
        # 3. Exception root cause is preserved in summary
        self.assertIn("RuntimeError: simulated bus exception at frame 5", summary)
        # 4. Mandatory STOP and ESTOP=1 were sent in finally:
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        # 5. Post-stop wait loop was definitely executed and waited for new status revision
        self.assertGreater(post_stop_spins[0], 2)
        # 6. No auto-rearm was attempted after exception
        self.assertNotIn(("ESTOP", False), [e[0:2] for e in events[1:]])
        self.assertEqual(status["emergency_stop"], "true")
        self.assertEqual(status["firmware_estop"], "true")
        self.assertEqual(status["firmware_estop_confirmed"], "true")

    def test_regression_9_exception_at_frame_5_with_unconfirmed_estop_fails_with_both_reasons(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [1]
        frame_count = [0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        stop_occurred = [False]

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                stop_occurred[0] = True
                # Firmware does NOT confirm (stays false, rev does not increment)
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "false"

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))
            if lin != 0.0 or ang != 0.0:
                frame_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            if not stop_occurred[0] and frame_count[0] == 5:
                raise RuntimeError("simulated bus exception at frame 5")

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
            post_stop_timeout_s=0.2,
        )

        self.assertFalse(ok)
        self.assertEqual(frames, 5)
        # Both root cause exception AND post-stop unconfirmed error must be reported
        self.assertIn("RuntimeError: simulated bus exception at frame 5", summary)
        self.assertIn("post-stop ESTOP not confirmed within 0.2s", summary)

    def test_regression_10_stream_failure_with_encoder_motion_reports_fail(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        samples = [
            {
                "timestamp_ms": 1000,
                "left_target_mps": 0.08,
                "right_target_mps": 0.08,
                "left_measured_mps": 0.055,
                "right_measured_mps": 0.062,
                "left_pwm": 44,
                "right_pwm": 46,
                "left_delta": 28,
                "right_delta": 35,
                "firmware_fault": "NONE",
            }
        ]

        initial_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
        }
        # Final status shows actual physical wheel motion occurred (+75, -93)
        final_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "175",
            "right_encoder_count": "-193",
            "nack_total": "0",
            "malformed_total": "0",
        }

        # 1. When stream failed (command_stream_pass=False), motion_pass MUST be False
        report_explicit = pulse_mod.build_trial_report(
            samples=samples,
            initial_status=initial_status,
            final_status=final_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
            command_stream_pass=False,
        )
        self.assertTrue(report_explicit["motion_confirmed"])
        self.assertFalse(report_explicit["command_stream_pass"])
        self.assertFalse(report_explicit["motion_pass"])
        self.assertIn("command stream did not complete successfully", report_explicit["failure_reason"])

        # 2. When command_stream_pass is omitted, default must be False (unproven state)
        report_default = pulse_mod.build_trial_report(
            samples=samples,
            initial_status=initial_status,
            final_status=final_status,
            commanded_linear_x=0.08,
            commanded_angular_z=0.0,
        )
        self.assertFalse(report_default["command_stream_pass"])
        self.assertFalse(report_default["motion_pass"])
        self.assertIn("command stream did not complete successfully", report_default["failure_reason"])

    def test_regression_11_stale_status_revision_cannot_confirm_new_estop(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [5]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] = 6
            else:
                # Even if status dictionary claims emergency_stop=true,
                # simulate a stale subscriber that never increments status_rev beyond pre_stop_rev!
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
                # status_rev[0] remains 6!

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        ok, summary, frames = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.2,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
            post_stop_timeout_s=0.2,
        )

        self.assertFalse(ok)
        self.assertIn("post-stop ESTOP not confirmed within 0.2s", summary)

    def test_regression_12_status_command_displays_firmware_estop_confirmed(self):
        import importlib.util
        from pathlib import Path
        import io
        import sys
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        # Mock rclpy and ROS2 message modules for actual CLI execution test
        mock_rclpy = ModuleType("rclpy")
        mock_rclpy.ok = MagicMock(return_value=True)
        mock_rclpy.init = MagicMock()
        mock_rclpy.shutdown = MagicMock()

        mock_node = MagicMock()
        status_sub_cb = []

        def fake_create_sub(msg_type, topic, cb, qos):
            if topic == "/hardware/status":
                status_sub_cb.append(cb)
            return MagicMock()

        mock_node.create_subscription = fake_create_sub
        mock_node.create_publisher = MagicMock(return_value=MagicMock())
        mock_rclpy.create_node = MagicMock(return_value=mock_node)

        # Build mock DiagnosticArray with firmware_estop_confirmed
        kv_pairs = [
            SimpleNamespace(key="serial_connected", value="true"),
            SimpleNamespace(key="encoder_online", value="true"),
            SimpleNamespace(key="emergency_stop", value="true"),
            SimpleNamespace(key="firmware_estop", value="true"),
            SimpleNamespace(key="firmware_estop_confirmed", value="true"),
            SimpleNamespace(key="firmware_fault", value="NONE"),
            SimpleNamespace(key="nack_total", value="0"),
            SimpleNamespace(key="malformed_total", value="0"),
        ]
        status_item = SimpleNamespace(name="amr_hardware/base", values=kv_pairs)
        diag_msg = SimpleNamespace(status=[status_item])

        def fake_spin_once(node, timeout_sec=0.0):
            if status_sub_cb:
                status_sub_cb[0](diag_msg)

        mock_rclpy.spin_once = fake_spin_once

        fake_diag_msgs = ModuleType("diagnostic_msgs")
        fake_diag_msg_sub = ModuleType("diagnostic_msgs.msg")
        fake_diag_msg_sub.DiagnosticArray = object
        fake_diag_msgs.msg = fake_diag_msg_sub

        fake_geom_msgs = ModuleType("geometry_msgs")
        fake_geom_msg_sub = ModuleType("geometry_msgs.msg")
        fake_geom_msg_sub.Twist = object
        fake_geom_msgs.msg = fake_geom_msg_sub

        fake_nav_msgs = ModuleType("nav_msgs")
        fake_nav_msg_sub = ModuleType("nav_msgs.msg")
        fake_nav_msg_sub.Odometry = object
        fake_nav_msgs.msg = fake_nav_msg_sub

        fake_std_msgs = ModuleType("std_msgs")
        fake_std_msg_sub = ModuleType("std_msgs.msg")
        fake_std_msg_sub.Bool = object
        fake_std_msg_sub.String = object
        fake_std_msgs.msg = fake_std_msg_sub

        modules = {
            "rclpy": mock_rclpy,
            "diagnostic_msgs": fake_diag_msgs,
            "diagnostic_msgs.msg": fake_diag_msg_sub,
            "geometry_msgs": fake_geom_msgs,
            "geometry_msgs.msg": fake_geom_msg_sub,
            "nav_msgs": fake_nav_msgs,
            "nav_msgs.msg": fake_nav_msg_sub,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msg_sub,
        }

        buf = io.StringIO()
        with patch.dict(sys.modules, modules):
            with patch("sys.stdout", buf):
                ret = pulse_mod.main(["--status"])
        self.assertEqual(ret, 0)
        out = buf.getvalue()
        self.assertIn("firmware_estop_confirmed=true", out)
        self.assertIn("serial_connected=true", out)
        self.assertIn("emergency_stop=true", out)

    def test_regression_cli_argparse_contains_all_main_attributes(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        parser = pulse_mod.build_arg_parser()
        args = parser.parse_args(["--linear", "0.08"])
        self.assertTrue(hasattr(args, "wheel_separation"))
        self.assertEqual(args.wheel_separation, 0.25)
        self.assertEqual(args.linear, 0.08)
        self.assertEqual(args.angular, 0.0)
        self.assertEqual(args.duration, 1.5)
        self.assertEqual(args.rate, 20.0)
        self.assertEqual(args.wait_status, 3.0)
        self.assertEqual(args.max_status_age, 1.0)
        self.assertIsNone(args.csv)
        self.assertFalse(args.isolated)
        self.assertFalse(args.status)
        self.assertIsNone(args.ack_fault)

    def test_regression_keyboard_interrupt_at_frame_5_runs_post_stop_confirmation(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        events = []
        fake_now = [100.0]
        status_rev = [1]
        frame_count = [0]
        post_stop_spins = [0]
        stop_occurred = [False]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            events.append(("ESTOP", active, round(fake_now[0], 3)))
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                stop_occurred[0] = True

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", round(lin, 4), round(ang, 4), round(fake_now[0], 3)))
            if lin != 0.0 or ang != 0.0:
                frame_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            if not stop_occurred[0] and frame_count[0] == 5:
                raise KeyboardInterrupt()
            if stop_occurred[0]:
                post_stop_spins[0] += 1
                if post_stop_spins[0] == 3:
                    status["emergency_stop"] = "true"
                    status["firmware_estop"] = "true"
                    status["firmware_estop_confirmed"] = "true"
                    status_rev[0] += 1

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
            post_stop_timeout_s=1.0,
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        self.assertEqual(frames, 5)
        self.assertIn("KeyboardInterrupt", summary)
        self.assertEqual(events[-2][0:3], ("TWIST", 0.0, 0.0))
        self.assertEqual(events[-1][0:2], ("ESTOP", True))
        self.assertGreater(post_stop_spins[0], 2)
        self.assertNotIn(("ESTOP", False), [e[0:2] for e in events[1:]])
        self.assertEqual(status["emergency_stop"], "true")
        self.assertEqual(status["firmware_estop"], "true")
        self.assertEqual(status["firmware_estop_confirmed"], "true")

    def test_regression_command_stream_lag_fails_timing_evaluation(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status_rev = [1]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            pass

        # Simulate laggy spin: each frame takes 150 ms (0.150s), so only ~7 frames fit in 1.0s
        def spin_step(dt: float):
            fake_now[0] += 0.150

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        self.assertIn("command stream timing failed", summary)
        # Verify it reports actual effective rate and does NOT claim 20.0 Hz
        self.assertIn("effective 7.0 Hz", summary)
        self.assertNotIn("completed 20 frames", summary)

    def test_regression_stream_succeeds_but_zero_encoder_motion(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status_rev = [1]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
                status_rev[0] += 1

        def publish_twist(lin: float, ang: float):
            pass

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        # Telemetry samples report zero movement (0 ticks, 0 m/s)
        zero_sample = {
            "host_time_s": 100.2,
            "timestamp_ms": 1200,
            "sequence": 1,
            "left_target_mps": 0.08,
            "right_target_mps": 0.08,
            "left_measured_mps": 0.0,
            "right_measured_mps": 0.0,
            "left_raw_mps": 0.0,
            "right_raw_mps": 0.0,
            "left_pwm": 42,
            "right_pwm": 44,
            "left_delta": 0,
            "right_delta": 0,
            "vin": 11.8,
            "i2c_error": 0,
            "firmware_estop": False,
            "firmware_fault": "NONE",
            "emergency_stop": False,
        }

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_telemetry_samples=lambda: [zero_sample],
            get_status_revision=lambda: status_rev[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        # Command streaming succeeded (20 frames at 20 Hz without timing gap)
        self.assertTrue(result.command_stream_pass)
        self.assertEqual(frames, 20)
        # But motion failed
        self.assertIn("wheel did not move", summary)

    def test_regression_pre_arm_estop_state_validation(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        events = []

        def publish_estop(active: bool):
            events.append(("ESTOP", active))

        def publish_twist(lin: float, ang: float):
            events.append(("TWIST", lin, ang))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        base_status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
        }

        # 1. emergency_stop is false initially
        events.clear()
        bad_estop = dict(base_status, emergency_stop="false")
        ok, msg, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: bad_estop,
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
        )
        self.assertFalse(ok)
        self.assertIn("initial ESTOP state invalid for arming", msg)
        self.assertNotIn(("ESTOP", False), events)

        # 2. firmware_estop is false initially
        events.clear()
        bad_fwestop = dict(base_status, firmware_estop="false")
        ok, msg, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: bad_fwestop,
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
        )
        self.assertFalse(ok)
        self.assertIn("initial ESTOP state invalid for arming", msg)
        self.assertNotIn(("ESTOP", False), events)

        # 3. firmware_estop_confirmed is false initially
        events.clear()
        bad_confirmed = dict(base_status, firmware_estop_confirmed="false")
        ok, msg, _ = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: bad_confirmed,
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.5,
            clock=lambda: fake_now[0],
        )
        self.assertFalse(ok)
        self.assertIn("initial ESTOP state invalid for arming", msg)
        self.assertNotIn(("ESTOP", False), events)

    def test_regression_cleanup_status_revision_exception_still_sends_stop_and_estop(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }
        stop_commands = []
        estop_commands = []

        def publish_estop(active: bool):
            estop_commands.append(active)
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"

        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_commands.append((lin, ang))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        rev_call_count = [0]
        def get_status_revision():
            rev_call_count[0] += 1
            if rev_call_count[0] <= 2:
                return rev_call_count[0]
            # When cleanup starts, status revision raises an exception
            raise RuntimeError("revision boom in cleanup")

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=0.25,
            rate_hz=20.0,
            post_stop_timeout_s=0.1,
            clock=lambda: fake_now[0],
            get_status_revision=get_status_revision,
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        # Even with RuntimeError in revision during cleanup, STOP and ESTOP=1 MUST be sent 3 times each
        self.assertEqual(len(stop_commands), 3)
        self.assertGreaterEqual(estop_commands.count(True), 3)
        self.assertIn("revision boom in cleanup", summary)
        self.assertIn("post-stop ESTOP not confirmed", summary)

    def test_regression_last_vel_to_stop_gap_exceeding_watchdog_fails(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status_rev = [1]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"
            status_rev[0] += 1

        vel_count = [0]
        stop_count = [0]
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_count[0] += 1
            else:
                vel_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            # Stall scheduler 600ms right after the 20th frame before sending STOP
            if vel_count[0] >= 20 and stop_count[0] == 0:
                fake_now[0] += 0.600

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        self.assertGreaterEqual(result.last_vel_to_stop_gap_ms, 600.0)
        self.assertIn("gap from last velocity command to STOP", summary)

    def test_regression_mid_stream_gap_aborts_immediately(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status_rev = [1]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"
            status_rev[0] += 1

        vel_count = [0]
        stop_count = [0]
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_count[0] += 1
            else:
                vel_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)
            # Stall scheduler 300ms after frame 5 before frame 6
            if vel_count[0] == 5:
                fake_now[0] += 0.300

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_revision=lambda: status_rev[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        self.assertEqual(frames, 5)
        self.assertGreaterEqual(stop_count[0], 3)
        self.assertIn("exceeded safe threshold 250ms", summary)

    def test_regression_cli_parameter_validation_rejects_invalid_values(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        # 1. validate_pulse_parameters rejects NaN, Inf, negative wheel_sep, rate out of bounds, wheel overspeed
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=float("nan"), angular_z=0.0, duration_s=1.0, rate_hz=20.0, wheel_separation=0.25
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=float("inf"), duration_s=1.0, rate_hz=20.0, wheel_separation=0.25
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=20.0, wheel_separation=0.0
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=20.0, wheel_separation=-0.25
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=5.0, wheel_separation=0.25
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=40.0, wheel_separation=0.25
            )
        # Wheel overspeed: linear=0.20, angular=0.8, sep=0.25 -> v_right = 0.20 + 0.10 = 0.30 > 0.22 m/s
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.20, angular_z=0.8, duration_s=1.0, rate_hz=20.0, wheel_separation=0.25
            )
        # Status age <= 0.5s rejected to accommodate 0.5s DiagnosticArray cycle
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=20.0, wheel_separation=0.25, max_status_age_s=0.4
            )
        with self.assertRaises(ValueError):
            pulse_mod.validate_pulse_parameters(
                linear_x=0.08, angular_z=0.0, duration_s=1.0, rate_hz=20.0, wheel_separation=0.25, max_status_age_s=0.5
            )

        # 2. main() returns exit code 2 on invalid parameters before rclpy.init()
        bad_arg_lists = [
            ["--linear", "nan"],
            ["--linear", "0.08", "--angular", "inf"],
            ["--linear", "0.08", "--wheel-separation", "0"],
            ["--linear", "0.08", "--wheel-separation", "-0.25"],
            ["--linear", "0.08", "--rate", "5"],
            ["--linear", "0.08", "--rate", "50"],
            ["--linear", "0.20", "--angular", "0.8", "--wheel-separation", "0.25"],
            ["--linear", "0.08", "--max-status-age", "0.4"],
        ]
        for bad_args in bad_arg_lists:
            with self.subTest(bad_args=bad_args):
                ret = pulse_mod.main(bad_args)
                self.assertEqual(ret, 2)

    def test_cli_motor_trial_isolated_successful_run_and_csv_export(self):
        import csv
        import importlib.util
        import io
        from pathlib import Path
        import sys
        import tempfile
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "trial_test.csv"

            status = {
                "serial_connected": "true",
                "encoder_online": "true",
                "emergency_stop": "true",
                "firmware_estop": "true",
                "firmware_estop_confirmed": "true",
                "firmware_fault": "NONE",
                "left_encoder_count": "100",
                "right_encoder_count": "-100",
                "nack_total": "0",
                "malformed_total": "0",
                "last_nack_code": "NONE",
                "fault_reason": "",
            }

            sub_callbacks = {}
            def fake_create_sub(msg_type, topic, cb, qos):
                sub_callbacks[topic] = cb
                return MagicMock()

            mock_cmd_pub = MagicMock()
            mock_cmd_pub.get_subscription_count.return_value = 1
            mock_estop_pub = MagicMock()
            mock_estop_pub.get_subscription_count.return_value = 1
            mock_ack_pub = MagicMock()
            mock_ack_pub.get_subscription_count.return_value = 1

            def fake_create_pub(msg_type, topic, qos):
                if topic == pulse_mod.ISOLATED_CMD_VEL_TOPIC:
                    return mock_cmd_pub
                if topic == pulse_mod.ISOLATED_ESTOP_TOPIC:
                    return mock_estop_pub
                return mock_ack_pub

            mock_node = MagicMock()
            mock_node.create_subscription = fake_create_sub
            mock_node.create_publisher = fake_create_pub

            mock_rclpy = ModuleType("rclpy")
            mock_rclpy.ok = MagicMock(return_value=True)
            mock_rclpy.init = MagicMock()
            mock_rclpy.shutdown = MagicMock()
            mock_rclpy.create_node = MagicMock(return_value=mock_node)

            def fake_estop_publish(msg):
                active = bool(msg.data)
                if not active:
                    status["emergency_stop"] = "false"
                    status["firmware_estop"] = "false"
                    status["firmware_estop_confirmed"] = "true"
                else:
                    status["emergency_stop"] = "true"
                    status["firmware_estop"] = "true"
                    status["firmware_estop_confirmed"] = "true"

            mock_estop_pub.publish.side_effect = fake_estop_publish

            vel_published_count = [0]
            def fake_cmd_publish(msg):
                if msg.linear.x > 0:
                    vel_published_count[0] += 1
                    status["left_encoder_count"] = str(int(status["left_encoder_count"]) + 5)
                    status["right_encoder_count"] = str(int(status["right_encoder_count"]) - 5)

            mock_cmd_pub.publish.side_effect = fake_cmd_publish

            def fake_spin_once(node, timeout_sec=0.0):
                if "/hardware/status" in sub_callbacks:
                    kv = [SimpleNamespace(key=k, value=v) for k, v in status.items()]
                    msg = SimpleNamespace(status=[SimpleNamespace(name="amr_hardware/base", values=kv)])
                    sub_callbacks["/hardware/status"](msg)
                if "/hardware/motor_telemetry" in sub_callbacks and vel_published_count[0] > 0:
                    tel_payload = (
                        f'{{"sequence": {vel_published_count[0]}, "timestamp_ms": 1000, '
                        f'"left_target_mps": 0.08, "right_target_mps": 0.08, '
                        f'"left_measured_mps": 0.078, "right_measured_mps": 0.079, '
                        f'"left_raw_mps": 0.078, "right_raw_mps": 0.079, '
                        f'"left_pwm": 60, "right_pwm": 62, "left_delta": 5, "right_delta": -5, '
                        f'"vin": 12.1, "i2c_error": 0, "firmware_estop": false, "firmware_fault": "NONE"}}'
                    )
                    sub_callbacks["/hardware/motor_telemetry"](SimpleNamespace(data=tel_payload))

            mock_rclpy.spin_once = fake_spin_once

            fake_diag_msgs = ModuleType("diagnostic_msgs")
            fake_diag_msg_sub = ModuleType("diagnostic_msgs.msg")
            fake_diag_msg_sub.DiagnosticArray = object
            fake_diag_msgs.msg = fake_diag_msg_sub

            fake_geom_msgs = ModuleType("geometry_msgs")
            fake_geom_msg_sub = ModuleType("geometry_msgs.msg")
            class MockTwist:
                def __init__(self):
                    self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
                    self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)
            fake_geom_msg_sub.Twist = MockTwist
            fake_geom_msgs.msg = fake_geom_msg_sub

            fake_nav_msgs = ModuleType("nav_msgs")
            fake_nav_msg_sub = ModuleType("nav_msgs.msg")
            fake_nav_msg_sub.Odometry = object
            fake_nav_msgs.msg = fake_nav_msg_sub

            fake_std_msgs = ModuleType("std_msgs")
            fake_std_msg_sub = ModuleType("std_msgs.msg")
            class MockBool:
                def __init__(self):
                    self.data = False
            class MockString:
                def __init__(self):
                    self.data = ""
            fake_std_msg_sub.Bool = MockBool
            fake_std_msg_sub.String = MockString
            fake_std_msgs.msg = fake_std_msg_sub

            modules = {
                "rclpy": mock_rclpy,
                "diagnostic_msgs": fake_diag_msgs,
                "diagnostic_msgs.msg": fake_diag_msg_sub,
                "geometry_msgs": fake_geom_msgs,
                "geometry_msgs.msg": fake_geom_msg_sub,
                "nav_msgs": fake_nav_msgs,
                "nav_msgs.msg": fake_nav_msg_sub,
                "std_msgs": fake_std_msgs,
                "std_msgs.msg": fake_std_msg_sub,
            }

            stdout_buf = io.StringIO()
            with patch.dict(sys.modules, modules):
                with patch("sys.stdout", stdout_buf):
                    ret = pulse_mod.main([
                        "--linear", "0.08",
                        "--duration", "0.25",
                        "--isolated",
                        "--csv", str(csv_path),
                        "--wheel-separation", "0.25",
                    ])

            self.assertEqual(ret, 0)
            out = stdout_buf.getvalue()
            self.assertIn("=== MOTOR TELEMETRY TRIAL REPORT ===", out)
            self.assertIn("PASS:", out)
            self.assertTrue(csv_path.exists())
            with csv_path.open("r", encoding="utf-8") as f:
                reader = csv.reader(f)
                header = next(reader)
                self.assertIn("left_measured_mps", header)
                rows = list(reader)
                self.assertGreaterEqual(len(rows), 1)

    def test_cli_motor_trial_cleanup_when_exception_after_arm(self):
        import importlib.util
        import io
        from pathlib import Path
        import sys
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        sub_callbacks = {}
        def fake_create_sub(msg_type, topic, cb, qos):
            sub_callbacks[topic] = cb
            return MagicMock()

        published_twists = []
        published_estops = []

        mock_cmd_pub = MagicMock()
        mock_cmd_pub.get_subscription_count.return_value = 1
        def fake_pub_cmd(msg):
            published_twists.append((msg.linear.x, msg.angular.z))
        mock_cmd_pub.publish.side_effect = fake_pub_cmd

        mock_estop_pub = MagicMock()
        mock_estop_pub.get_subscription_count.return_value = 1
        def fake_pub_estop(msg):
            published_estops.append(bool(msg.data))
        mock_estop_pub.publish.side_effect = fake_pub_estop

        def fake_create_pub(msg_type, topic, qos):
            if "cmd_vel" in topic:
                return mock_cmd_pub
            return mock_estop_pub

        mock_node = MagicMock()
        mock_node.create_subscription = fake_create_sub
        mock_node.create_publisher = fake_create_pub

        mock_rclpy = ModuleType("rclpy")
        mock_rclpy.ok = MagicMock(return_value=True)
        mock_rclpy.init = MagicMock()
        mock_rclpy.shutdown = MagicMock()
        mock_rclpy.create_node = MagicMock(return_value=mock_node)

        def fake_spin_once(node, timeout_sec=0.0):
            if "/hardware/status" in sub_callbacks:
                kv = [SimpleNamespace(key=k, value=v) for k, v in status.items()]
                msg = SimpleNamespace(status=[SimpleNamespace(name="amr_hardware/base", values=kv)])
                sub_callbacks["/hardware/status"](msg)

        mock_rclpy.spin_once = fake_spin_once

        fake_diag_msgs = ModuleType("diagnostic_msgs")
        fake_diag_msg_sub = ModuleType("diagnostic_msgs.msg")
        fake_diag_msg_sub.DiagnosticArray = object
        fake_diag_msgs.msg = fake_diag_msg_sub

        fake_geom_msgs = ModuleType("geometry_msgs")
        fake_geom_msg_sub = ModuleType("geometry_msgs.msg")
        class MockTwist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        fake_geom_msg_sub.Twist = MockTwist
        fake_geom_msgs.msg = fake_geom_msg_sub

        fake_nav_msgs = ModuleType("nav_msgs")
        fake_nav_msg_sub = ModuleType("nav_msgs.msg")
        fake_nav_msg_sub.Odometry = object
        fake_nav_msgs.msg = fake_nav_msg_sub

        fake_std_msgs = ModuleType("std_msgs")
        fake_std_msg_sub = ModuleType("std_msgs.msg")
        class MockBool:
            def __init__(self):
                self.data = False
        class MockString:
            def __init__(self):
                self.data = ""
        fake_std_msg_sub.Bool = MockBool
        fake_std_msg_sub.String = MockString
        fake_std_msgs.msg = fake_std_msg_sub

        modules = {
            "rclpy": mock_rclpy,
            "diagnostic_msgs": fake_diag_msgs,
            "diagnostic_msgs.msg": fake_diag_msg_sub,
            "geometry_msgs": fake_geom_msgs,
            "geometry_msgs.msg": fake_geom_msg_sub,
            "nav_msgs": fake_nav_msgs,
            "nav_msgs.msg": fake_nav_msg_sub,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msg_sub,
        }

        # Mock execute_pulse_sequence raising an unhandled exception escaping to main()
        with patch.dict(sys.modules, modules):
            with patch.object(pulse_mod, "execute_pulse_sequence", side_effect=RuntimeError("simulated mid-trial crash")):
                stderr_buf = io.StringIO()
                with patch("sys.stderr", stderr_buf):
                    ret = pulse_mod.main([
                        "--linear", "0.08",
                        "--duration", "0.5",
                        "--isolated",
                    ])
                self.assertEqual(ret, 1)
                err_out = stderr_buf.getvalue()
                self.assertIn("Unhandled exception", err_out)
                self.assertIn("simulated mid-trial crash", err_out)
                # Verify that main()'s finally: block asserted STOP (0, 0) and ESTOP=1
                self.assertIn((0.0, 0.0), published_twists)
                self.assertIn(True, published_estops)
                self.assertTrue(mock_node.destroy_node.called)
                self.assertTrue(mock_rclpy.shutdown.called)

    def test_cli_motor_trial_internal_exception_after_arm_sends_stop_and_estop(self):
        import importlib.util
        import io
        from pathlib import Path
        import sys
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        sub_callbacks = {}
        def fake_create_sub(msg_type, topic, cb, qos):
            sub_callbacks[topic] = cb
            return MagicMock()

        published_twists = []
        published_estops = []

        mock_cmd_pub = MagicMock()
        mock_cmd_pub.get_subscription_count.return_value = 1
        def fake_pub_cmd(msg):
            published_twists.append((msg.linear.x, msg.angular.z))
            # After publishing 4 frames of velocity, simulate an internal hardware fault
            vel_frames = [t for t in published_twists if t[0] > 0]
            if len(vel_frames) >= 4:
                status["firmware_fault"] = "CMD_TIMEOUT_500MS"
                status["firmware_estop"] = "true"
        mock_cmd_pub.publish.side_effect = fake_pub_cmd

        mock_estop_pub = MagicMock()
        mock_estop_pub.get_subscription_count.return_value = 1
        def fake_pub_estop(msg):
            active = bool(msg.data)
            published_estops.append(active)
            if not active:
                status["emergency_stop"] = "false"
                status["firmware_estop"] = "false"
                status["firmware_estop_confirmed"] = "true"
            else:
                status["emergency_stop"] = "true"
                status["firmware_estop"] = "true"
                status["firmware_estop_confirmed"] = "true"
        mock_estop_pub.publish.side_effect = fake_pub_estop

        def fake_create_pub(msg_type, topic, qos):
            if "cmd_vel" in topic:
                return mock_cmd_pub
            return mock_estop_pub

        mock_node = MagicMock()
        mock_node.create_subscription = fake_create_sub
        mock_node.create_publisher = fake_create_pub

        mock_rclpy = ModuleType("rclpy")
        mock_rclpy.ok = MagicMock(return_value=True)
        mock_rclpy.init = MagicMock()
        mock_rclpy.shutdown = MagicMock()
        mock_rclpy.create_node = MagicMock(return_value=mock_node)

        def fake_spin_once(node, timeout_sec=0.0):
            if "/hardware/status" in sub_callbacks:
                kv = [SimpleNamespace(key=k, value=v) for k, v in status.items()]
                msg = SimpleNamespace(status=[SimpleNamespace(name="amr_hardware/base", values=kv)])
                sub_callbacks["/hardware/status"](msg)

        mock_rclpy.spin_once = fake_spin_once

        fake_diag_msgs = ModuleType("diagnostic_msgs")
        fake_diag_msg_sub = ModuleType("diagnostic_msgs.msg")
        fake_diag_msg_sub.DiagnosticArray = object
        fake_diag_msgs.msg = fake_diag_msg_sub

        fake_geom_msgs = ModuleType("geometry_msgs")
        fake_geom_msg_sub = ModuleType("geometry_msgs.msg")
        class MockTwist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        fake_geom_msg_sub.Twist = MockTwist
        fake_geom_msgs.msg = fake_geom_msg_sub

        fake_nav_msgs = ModuleType("nav_msgs")
        fake_nav_msg_sub = ModuleType("nav_msgs.msg")
        fake_nav_msg_sub.Odometry = object
        fake_nav_msgs.msg = fake_nav_msg_sub

        fake_std_msgs = ModuleType("std_msgs")
        fake_std_msg_sub = ModuleType("std_msgs.msg")
        class MockBool:
            def __init__(self):
                self.data = False
        class MockString:
            def __init__(self):
                self.data = ""
        fake_std_msg_sub.Bool = MockBool
        fake_std_msg_sub.String = MockString
        fake_std_msgs.msg = fake_std_msg_sub

        modules = {
            "rclpy": mock_rclpy,
            "diagnostic_msgs": fake_diag_msgs,
            "diagnostic_msgs.msg": fake_diag_msg_sub,
            "geometry_msgs": fake_geom_msgs,
            "geometry_msgs.msg": fake_geom_msg_sub,
            "nav_msgs": fake_nav_msgs,
            "nav_msgs.msg": fake_nav_msg_sub,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msg_sub,
        }

        stderr_buf = io.StringIO()
        with patch.dict(sys.modules, modules):
            with patch("sys.stderr", stderr_buf):
                ret = pulse_mod.main([
                    "--linear", "0.08",
                    "--duration", "1.0",
                    "--isolated",
                ])

        self.assertEqual(ret, 1)
        err_out = stderr_buf.getvalue()
        self.assertIn("FAIL", err_out)
        self.assertIn("CMD_TIMEOUT_500MS", err_out)
        # Verify STOP (0, 0) and ESTOP=True were sent
        self.assertIn((0.0, 0.0), published_twists)
        self.assertIn(True, published_estops)
        self.assertTrue(mock_node.destroy_node.called)

    def test_regression_status_lost_or_exception_mid_stream_aborts_and_stops(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"

        vel_count = [0]
        stop_count = [0]
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_count[0] += 1
            else:
                vel_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        def get_status_with_failure():
            # After publishing 4 frames, simulate consecutive status read exceptions
            if vel_count[0] >= 4:
                raise RuntimeError("UART connection dropped / status unreadable")
            return dict(status)

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=get_status_with_failure,
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        # Aborted after 4 frames; did NOT send all 20 frames
        self.assertEqual(frames, 4)
        self.assertGreaterEqual(stop_count[0], 3)
        self.assertIn("hardware status read exception during motion", summary)

    def test_regression_firmware_fault_mid_stream_aborts_and_stops(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"

        vel_count = [0]
        stop_count = [0]
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_count[0] += 1
            else:
                vel_count[0] += 1
                # On frame 5, firmware latches fault CMD_TIMEOUT_500MS
                if vel_count[0] == 5:
                    status["firmware_fault"] = "CMD_TIMEOUT_500MS"
                    status["firmware_estop"] = "true"

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        # Aborted after frame 5
        self.assertEqual(frames, 5)
        self.assertGreaterEqual(stop_count[0], 3)
        self.assertIn("firmware fault occurred during motion: CMD_TIMEOUT_500MS", summary)

    def test_regression_status_stale_age_exceeds_threshold_aborts_and_stops(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"

        vel_count = [0]
        stop_count = [0]
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_count[0] += 1
            else:
                vel_count[0] += 1

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        def get_status_age():
            # Return fresh age (< 1.0s) for first 3 frames, then 1.5s (> max_status_age_s=1.0)
            return 0.1 if vel_count[0] < 3 else 1.5

        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_age=get_status_age,
            max_status_age_s=1.0,
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        self.assertEqual(frames, 3)
        self.assertGreaterEqual(stop_count[0], 3)
        self.assertIn("hardware status stale", summary)

    def test_cli_status_mode_is_pure_readonly_no_publishes(self):
        import importlib.util
        import io
        from pathlib import Path
        import sys
        from types import ModuleType, SimpleNamespace
        from unittest.mock import MagicMock, patch

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        sub_callbacks = {}
        def fake_create_sub(msg_type, topic, cb, qos):
            sub_callbacks[topic] = cb
            return MagicMock()

        mock_cmd_pub = MagicMock()
        mock_cmd_pub.get_subscription_count.return_value = 1
        mock_estop_pub = MagicMock()
        mock_estop_pub.get_subscription_count.return_value = 1
        mock_ack_pub = MagicMock()
        mock_ack_pub.get_subscription_count.return_value = 1

        def fake_create_pub(msg_type, topic, qos):
            if "cmd_vel" in topic:
                return mock_cmd_pub
            if "emergency_stop" in topic:
                return mock_estop_pub
            return mock_ack_pub

        mock_node = MagicMock()
        mock_node.create_subscription = fake_create_sub
        mock_node.create_publisher = fake_create_pub

        mock_rclpy = ModuleType("rclpy")
        mock_rclpy.ok = MagicMock(return_value=True)
        mock_rclpy.init = MagicMock()
        mock_rclpy.shutdown = MagicMock()
        mock_rclpy.create_node = MagicMock(return_value=mock_node)

        def fake_spin_once(node, timeout_sec=0.0):
            if "/hardware/status" in sub_callbacks:
                kv = [SimpleNamespace(key=k, value=v) for k, v in status.items()]
                msg = SimpleNamespace(status=[SimpleNamespace(name="amr_hardware/base", values=kv)])
                sub_callbacks["/hardware/status"](msg)

        mock_rclpy.spin_once = fake_spin_once

        fake_diag_msgs = ModuleType("diagnostic_msgs")
        fake_diag_msg_sub = ModuleType("diagnostic_msgs.msg")
        fake_diag_msg_sub.DiagnosticArray = object
        fake_diag_msgs.msg = fake_diag_msg_sub

        fake_geom_msgs = ModuleType("geometry_msgs")
        fake_geom_msg_sub = ModuleType("geometry_msgs.msg")
        class MockTwist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        fake_geom_msg_sub.Twist = MockTwist
        fake_geom_msgs.msg = fake_geom_msg_sub

        fake_nav_msgs = ModuleType("nav_msgs")
        fake_nav_msg_sub = ModuleType("nav_msgs.msg")
        fake_nav_msg_sub.Odometry = object
        fake_nav_msgs.msg = fake_nav_msg_sub

        fake_std_msgs = ModuleType("std_msgs")
        fake_std_msg_sub = ModuleType("std_msgs.msg")
        class MockBool:
            def __init__(self):
                self.data = False
        class MockString:
            def __init__(self):
                self.data = ""
        fake_std_msg_sub.Bool = MockBool
        fake_std_msg_sub.String = MockString
        fake_std_msgs.msg = fake_std_msg_sub

        modules = {
            "rclpy": mock_rclpy,
            "diagnostic_msgs": fake_diag_msgs,
            "diagnostic_msgs.msg": fake_diag_msg_sub,
            "geometry_msgs": fake_geom_msgs,
            "geometry_msgs.msg": fake_geom_msg_sub,
            "nav_msgs": fake_nav_msgs,
            "nav_msgs.msg": fake_nav_msg_sub,
            "std_msgs": fake_std_msgs,
            "std_msgs.msg": fake_std_msg_sub,
        }

        with patch.dict(sys.modules, modules):
            stdout_buf = io.StringIO()
            with patch("sys.stdout", stdout_buf):
                ret = pulse_mod.main(["--status"])
            self.assertEqual(ret, 0)
            out_str = stdout_buf.getvalue()
            self.assertIn("serial_connected=true", out_str)
            self.assertIn("firmware_fault=NONE", out_str)
            # CRITICAL: Pure read-only status query MUST NOT publish STOP, ESTOP, or VEL commands
            mock_cmd_pub.publish.assert_not_called()
            mock_estop_pub.publish.assert_not_called()
            mock_ack_pub.publish.assert_not_called()
            self.assertTrue(mock_node.destroy_node.called)
            self.assertTrue(mock_rclpy.shutdown.called)

    def test_regression_status_stale_before_first_frame_emits_zero_nonzero_vel(self):
        import importlib.util
        from pathlib import Path

        script_path = (
            Path(__file__).resolve().parents[1] / "scripts" / "ros2_motor_pulse.py"
        )
        spec = importlib.util.spec_from_file_location("ros2_motor_pulse", script_path)
        pulse_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(pulse_mod)

        fake_now = [100.0]
        status = {
            "serial_connected": "true",
            "encoder_online": "true",
            "emergency_stop": "true",
            "firmware_estop": "true",
            "firmware_estop_confirmed": "true",
            "firmware_fault": "NONE",
            "left_encoder_count": "100",
            "right_encoder_count": "-100",
            "nack_total": "0",
            "malformed_total": "0",
            "last_nack_code": "NONE",
            "fault_reason": "",
        }

        def publish_estop(active: bool):
            status["emergency_stop"] = "true" if active else "false"
            status["firmware_estop"] = "true" if active else "false"
            status["firmware_estop_confirmed"] = "true"

        nonzero_vel_calls = []
        stop_calls = []
        def publish_twist(lin: float, ang: float):
            if lin == 0.0 and ang == 0.0:
                stop_calls.append((lin, ang))
            else:
                nonzero_vel_calls.append((lin, ang))

        def spin_step(dt: float):
            fake_now[0] += max(0.001, dt)

        # Status age is already stale (2.0s > max_status_age_s=1.0s) before frame 1
        result = pulse_mod.execute_pulse_sequence(
            publish_estop=publish_estop,
            publish_twist=publish_twist,
            spin_step=spin_step,
            get_status=lambda: dict(status),
            linear_x=0.08,
            angular_z=0.0,
            duration_s=1.0,
            rate_hz=20.0,
            clock=lambda: fake_now[0],
            get_status_age=lambda: 2.0,
            max_status_age_s=1.0,
        )

        ok, summary, frames = result
        self.assertFalse(ok)
        self.assertFalse(result.command_stream_pass)
        # Pre-velocity check prevents frame 1 from being emitted
        self.assertEqual(frames, 0)
        self.assertEqual(len(nonzero_vel_calls), 0, "Nonzero VEL command must NEVER be emitted when status is stale")
        self.assertGreaterEqual(len(stop_calls), 3, "STOP command must be emitted during cleanup")
        self.assertIn("hardware status stale (2.00s > 1.00s)", summary)


if __name__ == "__main__":
    unittest.main()
