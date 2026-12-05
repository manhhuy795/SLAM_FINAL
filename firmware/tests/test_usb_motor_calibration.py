"""Regression tests for Windows USB COM5 and UART encoder diagnostics and motor calibration."""
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import motor_uart as uart
import motor_calibrate as tool


class Clock:
    def __init__(self, start=10.0):
        self.now = start
    def monotonic(self):
        return self.now
    def sleep(self, seconds):
        self.now += seconds


class UsbLinkSimulation:
    def __init__(self, clock=None, issue=None):
        self.clock = clock or Clock()
        self.issue = issue
        self.calls = []
        self.seq = 1000
        self.owned = False
        self.stopped = True
        self.pending = []

    def usb_take(self, timeout=2.0):
        self.send("USB", "TAKE")
        reply = self.wait_reply("USB", self.seq, timeout)
        self.owned = True
        return reply

    def usb_release(self, timeout=2.0):
        self.send("USB", "RELEASE")
        reply = self.wait_reply("USB", self.seq, timeout)
        if len(reply) < 3 or reply[2] != "RELEASED":
            raise RuntimeError("USB motor release denied: " + ",".join(reply[2:]))
        self.owned = False
        return reply

    def send(self, name, *args):
        self.calls.append((name, args))
        self.seq += 1
        seq_str = str(self.seq)
        if name == "ENC_CAPTURE" and len(args) > 0 and args[0] in ("START", "COUNT"):
            self.capture_run = seq_str
        if name in ("STOP", "ESTOP"):
            self.stopped = True
        return seq_str

    def wait_reply(self, selector, seq, timeout=2.0):
        if self.issue == "timeout":
            raise TimeoutError(f"No {selector} response (seq={seq})")
        if self.issue == "nack":
            raise uart.Rejected(f"NACK,{seq},REJECT_TEST")

        last_cmd = self.calls[-1] if self.calls else ("USB", ("STATUS",))
        if self.issue == "session_timeout" and last_cmd[0] in ("MOTOR_DIAG", "PID_TEST"):
            raise TimeoutError(f"No reply for {last_cmd[0]}")
        if self.issue == "session_nack" and last_cmd[0] in ("MOTOR_DIAG", "PID_TEST"):
            raise uart.Rejected(f"NACK,{seq},{last_cmd[0]}_REJECTED")

        if selector == "USB":
            if last_cmd[0] == "MOTOR_DIAG":
                return ["USB", str(seq), "MOTOR_DIAG_ACCEPTED"]
            if last_cmd[0] == "PID_TEST":
                return ["USB", str(seq), "PID_TEST_ACCEPTED"]
            if last_cmd[0] == "STOP":
                if self.issue in ("stop_unconfirmed", "stop_ack_error"):
                    return ["USB", str(seq), "STOP_UNCONFIRMED", "ESTOP_1"]
                return ["USB", str(seq), "STOP_ACK", "ESTOP_1"]
            action = last_cmd[1][0] if len(last_cmd[1]) > 0 else "STATUS"
            if action == "TAKE":
                return ["USB", str(seq), "TAKEN", "V2_1_USB_BENCH"]
            if action == "RELEASE":
                if self.issue == "release_failed":
                    return ["USB", str(seq), "DENIED_STOP_ERROR", "RELEASE_FAILED"]
                return ["USB", str(seq), "RELEASED", "ESTOP_1"]
            return ["USB", str(seq), "OWNER_USB", "ESTOP_1", "NONE", "MKE_1", "MOTION_0", "BENCH_0"]
        if selector == "ENC_CAPTURE":
            if self.calls and self.calls[-1][0] == "GET":
                # ROW reply
                run_id = getattr(self, "capture_run", "1001")
                return ["ENC_CAPTURE", str(seq), "ROW", run_id, "0", "1000", "0", "1"]
            return ["ENC_CAPTURE", str(seq), "ACK"]
        if selector == "ACK":
            key = self.calls[-1][1][0] if len(self.calls[-1][1]) > 0 else "KP"
            return ["ACK", str(seq), str(key), "OK"]
        return [selector, str(seq), "OK"]

    def query(self, selector, *args, timeout=2.0):
        if len(args) == 1 and isinstance(args[0], (int, float)):
            timeout = float(args[0])
            args = ()
        if selector == "USB":
            self.send("USB", *args)
        elif selector == "STAT" and not args:
            self.send("GET")
        else:
            self.send("GET", selector, *args)

        if self.issue == "timeout":
            raise TimeoutError(f"No {selector} response")
        if self.issue == "nack":
            raise uart.Rejected(f"NACK,999,GET_SELECTOR")

        if selector == "TEL":
            if self.issue == "tel_estop_zero":
                return ["TEL", "1", "0.000", "0.000", "0.000", "0.000", "0.00", "0.00", "0.00", "0.00",
                        "0", "NONE", "12.40", "0", "1000", "0.000", "0.000"]
            if self.issue == "tel_motion_nonzero":
                return ["TEL", "1", "0.050", "0.000", "0.000", "0.000", "45.0", "0.00", "0.00", "0.00",
                        "1", "NONE", "12.40", "0", "1000", "0.000", "0.000"]
            return ["TEL", "1", "0.000", "0.000", "0.000", "0.000", "0.00", "0.00", "0.00", "0.00",
                    "1", "NONE", "12.40", "0", "1000", "0.000", "0.000"]
        if selector == "FW":
            return ["FW", "1", "V2_1_BENCH", "1", "2000", "PWM210", "MOTOR_DIAG", "PID_TEST", "PID_TARGET", "PID_TRACE"]
        if selector == "VIN":
            return ["VIN", "1", "12.4", "1", "0"]
        if selector == "DIAG":
            if self.issue == "diag_stop_error":
                return ["DIAG", "1", "0", "NONE", "1", "0", "0", "NONE", "1", "2", "0", "0"]
            return ["DIAG", "1", "0", "NONE", "1", "0", "0", "NONE", "1", "0", "0", "0"]
        if selector == "PID":
            if self.issue == "pid_malformed":
                return ["PID", "1", "MALFORMED"]
            return ["PID", "1", "65.0000", "35.0000", "0.0000", "70.0000", "90.0000", "200.0000",
                    "65.0000", "35.0000", "0.0000", "70.0000", "90.0000", "200.0000", "100.0", "600.0"]
        if selector == "STAT":
            if self.issue == "stat_malformed":
                return ["STAT", "1", "MALFORMED"]
            return ["STAT", "1", "937.0", "0.065", "0.250", "1", "-1", "1", "1", "1", "-1",
                    "65.0", "35.0", "0.0", "70.0", "90.0", "1", "1", "NONE"]
        if selector == "USB":
            return ["USB", "1", "OWNER_USB" if self.owned else "OWNER_PI", "ESTOP_1", "NONE", "MKE_1", "MOTION_0", "BENCH_0"]
        if selector in ("ENC_L_AB", "ENC_R_AB"):
            side = "L" if "L" in selector else "R"
            hex_matrix = "00000000" * 16
            return [selector, "1", "10", "12", "22", "0", "0", "22", "1000", "0", "0", "22", hex_matrix]
        if selector in ("ENC_L_DIAG", "ENC_R_DIAG"):
            return [selector, "1", "10", "12", "22", "0", "0", "22", "1000"]
        if selector == "ENC_CAPTURE":
            # If counting edges (second element of last call was COUNT):
            is_edge = any(c[0] == "ENC_CAPTURE" and len(c[1]) > 0 and c[1][0] == "COUNT" for c in self.calls)
            run_id = getattr(self, "capture_run", "1001")
            if is_edge:
                return ["ENC_CAPTURE", "1", "META", "1", run_id, "DONE", "R", "100", "100000", "0",
                        "0", "0", "0", "0", "0", "-399", "0", "-341", "0", "0", "0"]
            return ["ENC_CAPTURE", "1", "META", "1", run_id, "DONE", "R", "100", "100000", "80000000",
                    "0", "0", "1", "0", "10", "12", "10", "14", "0", "0", "0"]
        if selector == "ENC_EDGE_COUNTS":
            mode = "BOTH"
            for c in self.calls:
                if c[0] == "ENC_CAPTURE" and len(c[1]) >= 4 and c[1][0] == "COUNT":
                    mode = c[1][3]
            err_b = 259 if self.issue == "pcnt_error" else 0
            run_id = getattr(self, "capture_run", "1001")
            return ["ENC_EDGE_COUNTS", "1", "1", run_id, mode, "407", "384", "441", "139", "211", "420", "390", "0", str(err_b)]
        if selector == "MOTOR_DIAG":
            return ["MOTOR_DIAG", "1", "DONE", "B", "CW", "70", "800", "800", "-80", ".10", "12.0", "0", "STOP_ACK", "1", "NONE"]
        if selector == "PID_TEST":
            return ["PID_TEST", "1", "DONE", "LEFT", "0.060000", "0.0601", "0.0602", "48", "14", "840", "3000", "3000", "12.4", "0", "STOP_ACK", "1", "NONE"]
        if selector == "PID_TRACE":
            return ["PID_TRACE", "1", "LEFT", "864", "0", "840", "34", "34", "34",
                    "0.0600", "0.0600", "0.0600", "0.060", "48", "48", "0", "1", "1", "1", "50", "0.06", "0", "0", "0"]
        return [selector, "1", "OK"]


class TestUsbPortValidation(unittest.TestCase):
    def test_is_usb_port_detection(self):
        self.assertTrue(uart.is_usb_port("COM5"))
        self.assertTrue(uart.is_usb_port("com3"))
        self.assertTrue(uart.is_usb_port("/dev/ttyUSB0"))
        self.assertTrue(uart.is_usb_port("/dev/ttyACM1"))
        self.assertFalse(uart.is_usb_port("/dev/ttyAMA0"))
        self.assertFalse(uart.is_usb_port(None))

    def test_validate_port_accepts_com5_and_ttyama0(self):
        parser = Mock()
        uart.validate_port(parser, "COM5")
        parser.error.assert_not_called()
        uart.validate_port(parser, "/dev/ttyAMA0")
        parser.error.assert_not_called()

    def test_ground_and_loaded_tests_rejected_on_usb(self):
        for cmd in ("ground-test", "loaded-characterize"):
            if cmd == "ground-test":
                sub_args = ["--area-clear", "--on-floor", "--emergency-cutoff-ready",
                            "--breakaway-pwm", "45", "--breakaway-reviewed"]
            else:
                sub_args = ["--side", "left", "--start-pwm", "50", "--approved-start-pwm", "50",
                            "--fixture-checked", "--emergency-cutoff-ready"]
            for port_first in (True, False):
                if port_first:
                    argv = ["motor_calibrate.py", "--port", "COM5", cmd, *sub_args]
                else:
                    argv = ["motor_calibrate.py", cmd, "--port", "COM5", *sub_args]
                with patch.object(sys, "argv", argv), \
                     patch.object(tool.serial, "Serial"), \
                     contextlib.redirect_stderr(io.StringIO()) as err:
                    with self.assertRaises(SystemExit) as cm:
                        tool.main()
                    self.assertEqual(cm.exception.code, 2)
                    self.assertIn(f"{cmd} requires Pi GPIO UART; not unlocked on USB", err.getvalue())


class TestUsbEncoderDiagnostics(unittest.TestCase):
    def test_encoder_left_right_matrix_outputs_json(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        enc = uart.EncoderLog()
        link.encoder = enc

        for side in ("left", "right"):
            with patch.object(uart.time, "monotonic", clock.monotonic), \
                 patch.object(tool.serial, "Serial"), \
                 patch.object(tool, "UART", return_value=link), \
                 patch.object(tool, "EncoderLog", return_value=enc), \
                 contextlib.redirect_stdout(io.StringIO()) as out:
                with patch.object(sys, "argv", ["motor_calibrate.py", "--port", "COM5", f"encoder-{side}", "--matrix"]):
                    self.assertEqual(tool.main(), 0)
                output = json.loads(out.getvalue())
                self.assertEqual(output["side"], "L" if side == "left" else "R")
                self.assertEqual(output["valid"], 22)
                self.assertEqual(output["isr_ticks"], 22)
                self.assertEqual(output["pcnt_ticks"], 22)
                self.assertEqual(len(output["transitions"]), 4)

    def test_encoder_left_right_without_matrix_outputs_csv(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        enc = uart.EncoderLog()
        link.encoder = enc

        with patch.object(uart.time, "monotonic", clock.monotonic), \
             patch.object(tool.serial, "Serial"), \
             patch.object(tool, "UART", return_value=link), \
             patch.object(tool, "EncoderLog", return_value=enc), \
             contextlib.redirect_stdout(io.StringIO()) as out:
            with patch.object(sys, "argv", ["motor_calibrate.py", "--port", "COM5", "encoder-left"]):
                self.assertEqual(tool.main(), 0)
            line = out.getvalue().strip()
            self.assertTrue(line.startswith("ENC_L_DIAG,"))

    def test_encoder_diagnostics_never_send_motion_commands(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        enc = uart.EncoderLog()
        link.encoder = enc

        for side in ("left", "right"):
            link.calls.clear()
            with patch.object(uart.time, "monotonic", clock.monotonic), \
                 patch.object(tool.serial, "Serial"), \
                 patch.object(tool, "UART", return_value=link), \
                 patch.object(tool, "EncoderLog", return_value=enc), \
                 contextlib.redirect_stdout(io.StringIO()):
                with patch.object(sys, "argv", ["motor_calibrate.py", "--port", "COM5", f"encoder-{side}", "--matrix"]):
                    tool.main()
            command_names = [call[0] for call in link.calls]
            for forbidden in ("BENCH", "VEL", "MOTOR_DIAG", "PID_TEST", "GROUND_TEST"):
                self.assertNotIn(forbidden, command_names)

    def test_encoder_capture_session_usb_csv_and_json(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out, \
                 contextlib.redirect_stderr(io.StringIO()):
                res = tool.encoder_capture_session(link, "right", 100, tmpdir)
                self.assertEqual(res, 0)
                report = json.loads(out.getvalue())
                self.assertEqual(report["side"], "right")
                self.assertEqual(report["state"], "DONE")
                self.assertTrue(Path(report["csv"]).exists())
                with Path(report["csv"]).open(newline="") as f:
                    rows = list(csv.DictReader(f))
                    self.assertGreater(len(rows), 0)

    def test_encoder_edges_session_usb_csv_and_json(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out, \
                 contextlib.redirect_stderr(io.StringIO()):
                res = tool.encoder_edge_session(link, 100, "both", tmpdir)
                self.assertEqual(res, 0)
                report = json.loads(out.getvalue())
                self.assertEqual(report["side"], "right")
                self.assertEqual(report["edge"], "both")
                self.assertEqual(report["state"], "DONE")
                self.assertTrue(Path(report["csv"]).exists())


class TestUsbMotorCalibration(unittest.TestCase):
    def test_usb_status_queries_usb_status_without_enc_stream(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        enc = uart.EncoderLog()
        link.encoder = enc

        with patch.object(uart.time, "monotonic", clock.monotonic), \
             patch.object(tool.serial, "Serial"), \
             patch.object(tool, "UART", return_value=link), \
             patch.object(tool, "EncoderLog", return_value=enc), \
             contextlib.redirect_stdout(io.StringIO()) as out:
            with patch.object(sys, "argv", ["motor_calibrate.py", "--port", "COM5", "status"]):
                self.assertEqual(tool.main(), 0)
            self.assertIn("OWNER_PI", out.getvalue())

    def test_motor_diag_session_flow_and_exclusive_ownership(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out:
                args = type("Args", (), {
                    "direction": "cw", "pwm": 70, "duration_ms": 800,
                    "channel": "B", "output": tmpdir, "wheels_lifted": True
                })()
                res = tool.motor_diag_session(link, args.direction, args.pwm, args.duration_ms, args.channel, args.output)
                self.assertEqual(res, 0)
                report = json.loads(out.getvalue())
                self.assertEqual(report["command"], "motor-diag")
                self.assertEqual(report["state"], "DONE")
                self.assertEqual(report["stop_ack"], "STOP_ACK")
                self.assertTrue(Path(report["csv"]).exists())

            calls = [c[0] for c in link.calls]
            self.assertIn("USB", calls)
            self.assertIn("MOTOR_DIAG", calls)
            self.assertIn("STOP", calls)
            self.assertEqual(link.calls[-1], ("USB", ("RELEASE",)))

    def test_pid_test_session_flow_and_exclusive_ownership(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out:
                args = type("Args", (), {
                    "side": "left", "target": 0.06, "output": tmpdir, "wheels_lifted": True
                })()
                res = tool.pid_test_session(link, args.side, args.target, args.output)
                self.assertEqual(res, 0)
                report = json.loads(out.getvalue())
                self.assertEqual(report["command"], "pid-test")
                self.assertEqual(report["state"], "DONE")
                self.assertEqual(report["stop_ack"], "STOP_ACK")
                self.assertTrue(Path(report["csv"]).exists())

            calls = [c[0] for c in link.calls]
            self.assertIn("USB", calls)
            self.assertIn("PID_TEST", calls)
            self.assertIn("STOP", calls)
            self.assertEqual(link.calls[-1], ("USB", ("RELEASE",)))

    def test_cfg_session_read_and_confirm(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        # Test read
        with patch.object(tool.time, "monotonic", clock.monotonic), \
             contextlib.redirect_stdout(io.StringIO()) as out:
            res = tool.cfg_session(link, read_only=True)
            self.assertEqual(res, 0)
            report = json.loads(out.getvalue())
            self.assertEqual(report["mode"], "read")
            self.assertIn("active_ram_control", report)
            self.assertIn("runtime_hardware_config", report)
            self.assertIn("left_wheel", report["active_ram_control"])
            self.assertIn("right_wheel", report["active_ram_control"])
            self.assertEqual(report["runtime_hardware_config"]["cpr"], 937.0)
            self.assertEqual(report["runtime_hardware_config"]["motor_signs"]["motor_b"], -1)
            self.assertEqual(report["runtime_hardware_config"]["pid_signs"]["right"], -1)

        # Test write with valid supported key
        with patch.object(tool.time, "monotonic", clock.monotonic), \
             contextlib.redirect_stdout(io.StringIO()) as out:
            res = tool.cfg_session(link, "R_KP", "65")
            self.assertEqual(res, 0)
            report = json.loads(out.getvalue())
            self.assertEqual(report["key"], "R_KP")
            self.assertEqual(report["status"], "OK")
            self.assertIn("runtime_stat", report)

        # Test invalid key raises ValueError
        with self.assertRaises(ValueError):
            tool.cfg_session(link, "invalid_key", "10")

    def test_cfg_cli_requires_confirm_and_rejects_unsupported_key(self):
        # Missing --confirm when writing
        argv = ["motor_calibrate.py", "--port", "COM5", "cfg", "--key", "R_KP", "--value", "65"]
        with patch.object(sys, "argv", argv), \
             patch.object(tool.serial, "Serial"), \
             contextlib.redirect_stderr(io.StringIO()) as err:
            with self.assertRaises(SystemExit):
                tool.main()
            self.assertIn("updates non-volatile NVS flash; pass --confirm", err.getvalue())

        # Unsupported key rejected by choices
        argv = ["motor_calibrate.py", "--port", "COM5", "cfg", "--key", "bogus_key", "--value", "65", "--confirm"]
        with patch.object(sys, "argv", argv), \
             patch.object(tool.serial, "Serial"), \
             contextlib.redirect_stderr(io.StringIO()) as err:
            with self.assertRaises(SystemExit):
                tool.main()
            self.assertIn("invalid choice: 'bogus_key'", err.getvalue())

    def test_cleanup_raises_and_blocks_release_when_stop_ack_fails(self):
        clock = Clock()
        link = UsbLinkSimulation(clock, issue="stop_ack_error")
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()), \
                 contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(RuntimeError) as cm:
                    tool.motor_diag_session(link, "cw", 70, 800, "B", tmpdir)
                self.assertIn("Driver STOP ACK failed", str(cm.exception))
                calls = [c[0] for c in link.calls]
                self.assertIn("STOP", calls)
                self.assertNotIn(("USB", ("RELEASE",)), link.calls)

    def test_cleanup_raises_when_usb_release_denied(self):
        clock = Clock()
        link = UsbLinkSimulation(clock, issue="release_failed")
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()), \
                 contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(RuntimeError) as cm:
                    tool.motor_diag_session(link, "cw", 70, 800, "B", tmpdir)
                self.assertIn("USB motor release denied", str(cm.exception))

    def test_output_file_directory_and_filepath(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            # Test directory: creates timestamped file
            p1, f1 = tool.output_file(tmpdir, "test_prefix")
            f1.close()
            self.assertTrue(p1.exists())
            self.assertTrue(p1.name.startswith("test_prefix_"))
            self.assertTrue(p1.name.endswith(".csv"))

            # Test explicit filepath
            custom_csv = Path(tmpdir) / "sub" / "custom.csv"
            p2, f2 = tool.output_file(str(custom_csv), "ignored_prefix")
            f2.close()
            self.assertEqual(p2, custom_csv)
            self.assertTrue(custom_csv.exists())

    def test_rejections_and_timeouts(self):
        clock = Clock()
        timeout_link = UsbLinkSimulation(clock, issue="timeout")
        with self.assertRaises(TimeoutError):
            tool.motor_diag_session(timeout_link, "cw", 70, 800, "B", "motor_logs")

        nack_link = UsbLinkSimulation(clock, issue="nack")
        with self.assertRaises(uart.Rejected):
            tool.motor_diag_session(nack_link, "cw", 70, 800, "B", "motor_logs")

    def test_pcnt_error_reported_in_edge_session(self):
        clock = Clock()
        link = UsbLinkSimulation(clock, issue="pcnt_error")
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out, \
                 contextlib.redirect_stderr(io.StringIO()):
                res = tool.encoder_edge_session(link, 100, "both", tmpdir)
                self.assertEqual(res, 1) # Non-zero exit on hardware error
                report = json.loads(out.getvalue())
                self.assertEqual(report["gpio5_error"], 259)

    def test_verify_usb_stop_real_firmware_protocol(self):
        clock = Clock()
        # 1. Normal link returns True on STOP_ACK, DIAG ok, TEL ok
        ok_link = UsbLinkSimulation(clock)
        self.assertTrue(uart.verify_usb_stop(ok_link))

        # 2. Firmware returns STOP_UNCONFIRMED,ESTOP_1 on driver error
        unconfirmed_link = UsbLinkSimulation(clock, issue="stop_unconfirmed")
        with self.assertRaises(RuntimeError) as cm:
            uart.verify_usb_stop(unconfirmed_link)
        self.assertIn("Driver STOP ACK failed: STOP_UNCONFIRMED,ESTOP_1", str(cm.exception))

        # 3. Timeout on STOP
        timeout_link = UsbLinkSimulation(clock, issue="timeout")
        with self.assertRaises(TimeoutError):
            uart.verify_usb_stop(timeout_link)

        # 4. DIAG driver error during STOP
        diag_err_link = UsbLinkSimulation(clock, issue="diag_stop_error")
        with self.assertRaises(RuntimeError) as cm:
            uart.verify_usb_stop(diag_err_link)
        self.assertIn("DIAG driver STOP unconfirmed", str(cm.exception))

        # 5. TEL estop zero during STOP
        tel_zero_link = UsbLinkSimulation(clock, issue="tel_estop_zero")
        with self.assertRaises(RuntimeError) as cm:
            uart.verify_usb_stop(tel_zero_link)
        self.assertIn("STOP logic/output not latched", str(cm.exception))

        # 6. TEL motion non-zero during STOP
        tel_motion_link = UsbLinkSimulation(clock, issue="tel_motion_nonzero")
        with self.assertRaises(RuntimeError) as cm:
            uart.verify_usb_stop(tel_motion_link)
        self.assertIn("STOP logic/output not latched", str(cm.exception))

    def test_cfg_session_malformed_stat_and_pid(self):
        clock = Clock()
        pid_bad_link = UsbLinkSimulation(clock, issue="pid_malformed")
        with self.assertRaises(RuntimeError) as cm:
            tool.cfg_session(pid_bad_link, read_only=True)
        self.assertIn("Malformed PID response", str(cm.exception))

        stat_bad_link = UsbLinkSimulation(clock, issue="stat_malformed")
        with self.assertRaises(RuntimeError) as cm:
            tool.cfg_session(stat_bad_link, read_only=True)
        self.assertIn("Malformed STAT response", str(cm.exception))

    def test_output_file_overwrite_prevention_and_format_integrity(self):
        clock = Clock()
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "diag_run.csv"
            json_path = Path(tmpdir) / "diag_run.json"

            # 1. Output as CSV must contain real CSV and not be parseable as root JSON dict
            link1 = UsbLinkSimulation(clock)
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                res = tool.motor_diag_session(link1, "cw", 70, 800, "B", str(csv_path))
                self.assertEqual(res, 0)
            self.assertTrue(csv_path.exists())
            with csv_path.open("r", encoding="utf-8") as f:
                content = f.read()
                self.assertTrue(content.startswith("seq,state,channel,direction,pwm"))
                with self.assertRaises(json.JSONDecodeError):
                    json.loads(content)

            # 2. Re-running with existing file path must raise FileExistsError (never overwrite)
            link2 = UsbLinkSimulation(clock)
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(FileExistsError):
                    tool.motor_diag_session(link2, "cw", 70, 800, "B", str(csv_path))
            self.assertNotIn("MOTOR_DIAG", [c[0] for c in link2.calls])
            self.assertNotIn(("USB", ("TAKE",)), link2.calls)

            # 3. Output as JSON must contain real JSON and parse properly
            link3 = UsbLinkSimulation(clock)
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                res = tool.motor_diag_session(link3, "cw", 70, 800, "B", str(json_path))
                self.assertEqual(res, 0)
            self.assertTrue(json_path.exists())
            with json_path.open("r", encoding="utf-8") as f:
                data = json.load(f)
                self.assertEqual(data["command"], "motor-diag")
                self.assertEqual(data["channel"], "B")
                self.assertIn("rows", data)

            # 4. Re-running with existing json file must raise FileExistsError
            link4 = UsbLinkSimulation(clock)
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(FileExistsError):
                    tool.motor_diag_session(link4, "cw", 70, 800, "B", str(json_path))
            self.assertNotIn("MOTOR_DIAG", [c[0] for c in link4.calls])
            self.assertNotIn(("USB", ("TAKE",)), link4.calls)

    def test_no_motor_command_on_invalid_output_or_permission_error(self):
        clock = Clock()
        with tempfile.TemporaryDirectory() as tmpdir:
            existing_file = Path(tmpdir) / "already_exists.csv"
            existing_file.write_text("dummy", encoding="utf-8")

            # 1. Existing file: motor-diag must never take USB or send MOTOR_DIAG
            link_diag_exist = UsbLinkSimulation(clock)
            with self.assertRaises(FileExistsError):
                tool.motor_diag_session(link_diag_exist, "cw", 70, 800, "B", str(existing_file))
            self.assertNotIn("MOTOR_DIAG", [c[0] for c in link_diag_exist.calls])
            self.assertNotIn(("USB", ("TAKE",)), link_diag_exist.calls)

            # 2. Existing file: pid-test must never take USB or send PID_TEST
            link_pid_exist = UsbLinkSimulation(clock)
            with self.assertRaises(FileExistsError):
                tool.pid_test_session(link_pid_exist, "left", 0.06, str(existing_file))
            self.assertNotIn("PID_TEST", [c[0] for c in link_pid_exist.calls])
            self.assertNotIn(("USB", ("TAKE",)), link_pid_exist.calls)

            # 3. PermissionError on log creation: motor-diag must not run
            link_perm_diag = UsbLinkSimulation(clock)
            with patch.object(tool, "output_file", side_effect=PermissionError("EACCES")):
                with self.assertRaises(PermissionError):
                    tool.motor_diag_session(link_perm_diag, "cw", 70, 800, "B", tmpdir)
            self.assertNotIn("MOTOR_DIAG", [c[0] for c in link_perm_diag.calls])
            self.assertNotIn(("USB", ("TAKE",)), link_perm_diag.calls)

            # 4. PermissionError on log creation: pid-test must not run
            link_perm_pid = UsbLinkSimulation(clock)
            with patch.object(tool, "output_file", side_effect=PermissionError("EACCES")):
                with self.assertRaises(PermissionError):
                    tool.pid_test_session(link_perm_pid, "left", 0.06, tmpdir)
            self.assertNotIn("PID_TEST", [c[0] for c in link_perm_pid.calls])
            self.assertNotIn(("USB", ("TAKE",)), link_perm_pid.calls)

            # 5. OSError / invalid path: motor must not run
            link_os_diag = UsbLinkSimulation(clock)
            with patch.object(tool, "output_file", side_effect=OSError("Invalid path")):
                with self.assertRaises(OSError):
                    tool.motor_diag_session(link_os_diag, "cw", 70, 800, "B", tmpdir)
            self.assertNotIn("MOTOR_DIAG", [c[0] for c in link_os_diag.calls])
            self.assertNotIn(("USB", ("TAKE",)), link_os_diag.calls)

    def test_session_error_preserves_error_log_and_executes_stop_verification(self):
        clock = Clock()
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = Path(tmpdir) / "diag_err.csv"
            json_path = Path(tmpdir) / "pid_err.json"

            # 1. Error during motor_diag_session: preserves CSV log with error row, verifies STOP, releases USB
            link1 = UsbLinkSimulation(clock, issue="session_timeout")
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(TimeoutError):
                    tool.motor_diag_session(link1, "cw", 70, 800, "B", str(csv_path))
            self.assertTrue(csv_path.exists())
            with csv_path.open("r", encoding="utf-8") as f:
                content = f.read()
                self.assertIn("error", content)
                self.assertIn("No reply for MOTOR_DIAG", content)

            # Verify that cleanup STOP verification was attempted despite the error
            self.assertIn("STOP", [c[0] for c in link1.calls])

            # 2. Error during pid_test_session: preserves JSON log with error details, verifies STOP, releases USB
            link2 = UsbLinkSimulation(clock, issue="session_nack")
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(uart.Rejected):
                    tool.pid_test_session(link2, "left", 0.06, str(json_path))
            self.assertTrue(json_path.exists())
            with json_path.open("r", encoding="utf-8") as f:
                data = json.load(f)
                self.assertEqual(data["command"], "pid-test")
                self.assertIn("error", data)
            self.assertIn("STOP", [c[0] for c in link2.calls])

    def test_motor_session_pass_only_after_cleanup(self):
        clock = Clock()
        link = UsbLinkSimulation(clock)
        with tempfile.TemporaryDirectory() as tmpdir:
            with patch.object(tool.time, "monotonic", clock.monotonic), \
                 patch.object(tool.time, "sleep", clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()) as out:
                res = tool.motor_diag_session(link, "cw", 70, 800, "B", tmpdir)
                self.assertEqual(res, 0)
                report = json.loads(out.getvalue())
                self.assertEqual(report["cleanup"], "STOP_VERIFIED_AND_RELEASED")
                # Confirm cleanup sequence in link calls
                call_names = [c[0] for c in link.calls]
                self.assertEqual(call_names[-4:], ["STOP", "GET", "GET", "USB"])
                self.assertEqual(link.calls[-4], ("STOP", ()))
                self.assertEqual(link.calls[-3], ("GET", ("DIAG",)))
                self.assertEqual(link.calls[-2], ("GET", ("TEL",)))
                self.assertEqual(link.calls[-1], ("USB", ("RELEASE",)))



if __name__ == "__main__":
    unittest.main()
