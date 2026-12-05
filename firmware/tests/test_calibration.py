"""Deterministic UART/clock tests. No device is opened and no real motor is run."""
import contextlib
import csv
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import motor_uart as uart
import motor_calibrate as pwm
pi=pwm


class Clock:
    now = 10.0
    def monotonic(self): return self.now
    def sleep(self, seconds): self.now += seconds
    def time_ns(self): return int(self.now*1_000_000_000)


class Link:
    def __init__(self, clock, enc, issue=None, ki=0):
        self.clock, self.enc, self.issue, self.ki = clock, enc, issue, ki
        self.calls = []
        self.targets = [0, 0]
        self.counts = [0, 0]
        self.seq = 0
        self.stopped = True
        self.mode = None
        self.started = None
        self.side, self.pwm, self.duration = 0, 60, 800

    def send(self, command, *args):
        self.calls.append((command, args))
        if command == "ESTOP":
            self.stopped = args[0] == 1 or self.issue == "denied"
            if self.stopped: self.targets = [0, 0]; self.mode = None
        elif command == "BENCH":
            self.mode = "bench"
            self.started = self.clock.now
            self.side, self.pwm, self.duration = (0 if args[0] == "L" else 1), args[1], args[2]
            self.start_count=self.counts[self.side]
        elif command == "VEL":
            self.mode = "pi"
            self.targets = list(args)
            if self.started is None: self.started = self.clock.now
        else:
            raise AssertionError("Unexpected write: " + command)

    def query(self, name, timeout=2):
        self.clock.sleep(0.01)
        if self.issue == "coasting" and not self.mode: self.counts[0] += 4
        age = 0 if self.started is None else self.clock.now - self.started
        if self.issue == "timeout" and self.mode:
            raise TimeoutError("UART lost")
        if self.mode == "bench":
            if self.issue != "no-start":
                self.counts[self.side] += 2 * (1 if self.side == 0 else -1)
            if self.issue == "other-wheel": self.counts[1-self.side] += 8
            if age >= self.duration/1000: self.stopped = True
        elif self.mode == "pi":
            for i in range(2):
                if self.targets[i]: self.counts[i] += 2 * (1 if i == 0 else -1)
        if self.issue != "stale" or not self.mode:
            self.seq += 1
            self.enc.observe(["ENC", "1", str(self.seq), *map(str,self.counts), str(int(self.clock.now*1000))])
        if name == "DIAG": return "DIAG,1,0,NONE,1,0,0,NONE,1,0,0,0".split(",")
        if name == "FW": return "FW,1,V2_1_BENCH,1,2000,PWM210".split(",")
        if name == "STAT": return "STAT,1,897.475,.065,.250,1,-1,1,1,1,-1,65,35,0,70,90,1,1,NONE".split(",")
        if name == "CPR": return ["CPR","1","899.95","895.00"]
        if name == "PID": return f"PID,1,65,{self.ki},0,70,100,200,65,{self.ki},0,70,90,200,100,600".split(",")
        if name == "VIN": return ("VIN,1,0,0,2" if self.issue == "vin" else "VIN,1,12.4,1,0").split(",")
        fault = "RIGHT_WHEEL_STALL" if (self.issue == "fault" and self.mode) or self.issue=="old-fault" else "NONE"
        if name == "BENCH_TRACE":
            if self.issue == "no-start":
                return ["BENCH_TRACE","1",("L","R")[self.side],str(self.pwm),
                        "0","0","50","0","0","0",".30",fault,"0","0","1","0"]
            return ["BENCH_TRACE","1",("L","R")[self.side],str(self.pwm),
                    str(abs(self.counts[self.side]-self.start_count)),"3","50",".06",".06",".06",".30",fault,"0","0","1","0"]
        if name == "BENCH":
            state = "DONE" if self.stopped else "ACTIVE"
            return ["BENCH", "1", state, ("L","R")[self.side], str(self.pwm), str(self.duration),
                    str(min(self.duration,int(age*1000))), str(abs(self.counts[self.side]-self.start_count)),
                    "0" if self.issue == "no-start" else "0.06",
                    "0" if self.issue == "no-start" else "0.06", "12.4", str(int(self.stopped)), fault]
        if name == "TEL":
            speeds = self.targets if self.mode == "pi" else [0, 0]
            outputs = [70 if v else 0 for v in speeds]
            return ["TEL", "1", *map(str,self.targets), *map(str,speeds), *map(str,outputs),
                    "2", "2", str(int(self.stopped)), fault, "12.4", "0", "100", *map(str,speeds)]
        raise AssertionError(name)

    def estop(self):
        self.send("ESTOP", 1)
        return self.query("TEL")


class CalibrationTest(unittest.TestCase):
    def test_encoder_reboot_cannot_advance_active_capture(self):
        enc=uart.EncoderLog()
        enc.observe(["ENC","55","8","24","-24","450"])
        with self.assertRaisesRegex(RuntimeError,"ESP reboot"):
            enc.observe(["ENC","56","1","0","0","50"])
        self.assertEqual(enc.latest,(55,8,24,-24,450))

    def approve_ground_simulation(self):
        approval=patch.object(pwm,"ground_motion_enabled",return_value=True)
        approval.start()
        self.addCleanup(approval.stop)

    def test_ground_and_loaded_locked_before_preflight_or_motion(self):
        for side in (None, "right"):
            with self.subTest(side=side),patch.object(pwm,"preflight") as preflight,contextlib.redirect_stdout(io.StringIO()) as output:
                link=Mock()
                link.query.return_value=["GROUND_SAFETY","1","1","BLOCKED_SAFETY","BLOCKED_SAFETY"]
                kwargs=dict(pulse_pwm=50,loaded_side=side)
                self.assertEqual(pwm.ground_test_session(link,Mock(),"unused",**kwargs),3)
                self.assertIn("BLOCKED_SAFETY",output.getvalue())
                preflight.assert_not_called()
                link.send.assert_not_called()

    def test_floor_probe_dry_run_and_unapproved_cli(self):
        argv=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe"]
        for flags in ([],["--dry-run"]):
            with (patch.object(sys,"argv",argv+flags),patch.object(pwm,"serial"),patch.object(pwm,"UART") as uart_mock,
                  contextlib.redirect_stdout(io.StringIO()) as out):
                link=uart_mock.return_value
                link.query.return_value=["FLOOR_PROBE_V1","1","META","1","42","0","0","IDLE","0","0","0","0","NONE","0"]
                self.assertEqual(pwm.main(),0)
                self.assertEqual(json.loads(out.getvalue())["boot_id"],42)
                link.query.assert_called_once_with("FLOOR_PROBE_V1",timeout=.15)
                link.send.assert_not_called()
        for flags in (["--run"],["--run","--boot-id","42","--approved-pwm","71","--on-floor","--area-clear",
                                  "--emergency-cutoff-ready","--uart-exclusive"]):
            with (patch.object(sys,"argv",argv+flags),patch.object(pwm,"serial") as transport,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                pwm.main()
            transport.Serial.assert_not_called()

    def test_floor_probe_preserves_fault_rows_and_requires_d1(self):
        idle=["FLOOR_PROBE_V1","1","META","1","42","0","0","IDLE","0","0","0","0","NONE","0"]
        enc=SimpleNamespace(latest=(42,1,0,0,25))
        args=SimpleNamespace(run=True,stage="D2",boot_id=42,pwm=55,output="unused")
        link=Mock()
        link.query.return_value=idle
        with patch.object(pwm,"preflight") as preflight,self.assertRaisesRegex(RuntimeError,"D1 has not passed"):
            pwm.floor_probe_session(link,enc,args)
        preflight.assert_not_called()
        link.send.assert_not_called()
        for fault in ("NONE","FLOOR_OVERSPEED"):
            with tempfile.TemporaryDirectory() as directory:
                clock=Clock();link=Mock()
                args=SimpleNamespace(run=True,stage="D1",boot_id=42,pwm=70,output=directory)
                active=idle[:5]+["10","1","ACTIVE","0","0","0","0","NONE","70"]
                terminal=idle[:5]+["10","1","FAULT" if fault!="NONE" else "DONE","1","1","1","1",fault,"70"]
                row=["FLOOR_PROBE_V1","40","ROW","10","0","100","ACTIVE","3",
                     "70","70","0","95","0","0","0","0","-70","-70","0","91","0","0","0","0"]
                link.query.side_effect=[idle,idle,active,terminal,terminal,terminal]
                link.wait_reply.return_value=row
                link.send.return_value="10"
                def stop(target):
                    target.stop_result=dict(command=True,driver_ack=True,mechanical=True)
                with (patch.object(pwm,"time",clock),patch.object(pwm,"encoder_ready"),
                      patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                      patch.object(pwm,"verify_stop",side_effect=stop),contextlib.redirect_stdout(io.StringIO()) as out):
                    self.assertEqual(pwm.floor_probe_session(link,enc,args),int(fault!="NONE"))
                self.assertEqual(link.send.call_args_list[0].args,("FLOOR_PROBE_V1","START","D1",42,70,
                                                                   "FLOOR_CLEAR_CUTOFF_EXCLUSIVE"))
                self.assertEqual(link.send.call_args_list[1].args,("FLOOR_PROBE_V1","HB","10"))
                self.assertEqual(link.send.call_args_list[2].args,("GET","FLOOR_PROBE_V1",0))
                link.wait_reply.assert_called_once_with("FLOOR_PROBE_V1","10",timeout=.2)
                report=json.loads(out.getvalue())
                with Path(report["csv"]).open(newline="") as file:
                    record=next(csv.DictReader(file))
                self.assertEqual((record["right_pwm_ack"],record["right_lease_ms"],record["root_fault"]),
                                 ("-70","91",fault))

    def test_floor_probe_v2_csv_keeps_independent_pwm_and_stop_timing(self):
        selector="FLOOR_PROBE_V2"
        initial=[selector,"1","META","2","42","8","1","DONE","4","1","1","1","NONE","70","80","81","0","0"]
        terminal=initial[:5]+["10","2","FAULT","1","1","1","1","FLOOR_OVERSPEED","60","1200","1203","51","54"]
        row=[selector,"40","ROW","10","0","1000","ACTIVE","1","54","54","0","120","9",".05445",".03",".00204",
             "-60","-60","0","95","5",".02738",".02",".00114","50",".04084","RAW_LEAD",".02282","UNCHANGED","0","26"]
        with tempfile.TemporaryDirectory() as directory:
            args=SimpleNamespace(run=True,stage="D2",boot_id=42,pwm=60,output=directory,left_sustain_pwm=51,right_sustain_pwm=54)
            link=Mock();link.query.side_effect=[initial,initial,["VIN","2","11.934","1","0"],terminal,terminal,terminal]
            link.wait_reply.return_value=row;link.send.return_value="10"
            def stop(target):
                target.stop_result=dict(command=True,driver_ack=True,mechanical=True)
            with (patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                  patch.object(pwm,"verify_stop",side_effect=stop),contextlib.redirect_stdout(io.StringIO()) as out):
                self.assertEqual(pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2),1)
            report=json.loads(out.getvalue())
            self.assertEqual(report["root_fault"],"FLOOR_OVERSPEED")
            self.assertEqual(report["pre_start_vin"],"11.934")
            self.assertEqual(link.send.call_args_list[0].args,(selector,"START","D2",42,60,"FLOOR_CLEAR_CUTOFF_EXCLUSIVE",51,54))
            with Path(report["csv"]).open(newline="") as file:
                record=next(csv.DictReader(file))
        self.assertEqual((record["left_pwm_ack"],record["right_pwm_ack"],record["left_pwm_reason"],record["right_pwm_reason"]),
                         ("54","-60","RAW_LEAD","UNCHANGED"))
        self.assertEqual((record["target_mps"],record["stop_command_esp_ms"],record["stop_return_esp_ms"]),
                         ("0.05","1200","1203"))
        self.assertEqual((record["left_sustain_pwm"],record["right_sustain_pwm"],record["right_no_progress_ms"],record["pre_start_vin"]),
                         ("51","54","26","11.934"))

    def test_floor_probe_v2_requires_both_sustain_limits_before_opening_uart(self):
        common=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe-v2","--stage","D2","--run","--boot-id","42",
                "--pwm","60","--approved-pwm","60","--on-floor","--area-clear","--emergency-cutoff-ready","--uart-exclusive"]
        for floors in ([],["--left-sustain-pwm","51","--right-sustain-pwm","61"]):
            with (patch.object(sys,"argv",common+floors),patch.object(pwm,"serial") as transport,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                pwm.main()
            transport.Serial.assert_not_called()
        # V2 D2 rejects PWM > 65 before opening UART and accepts approved PWM 65.
        bad_d2=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe-v2","--stage","D2","--run","--boot-id","42",
                "--pwm","66","--approved-pwm","66","--left-sustain-pwm","35","--right-sustain-pwm","38",
                "--on-floor","--area-clear","--emergency-cutoff-ready","--uart-exclusive"]
        with (patch.object(sys,"argv",bad_d2),patch.object(pwm,"serial") as transport,
              contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
            pwm.main()
        transport.Serial.assert_not_called()
        ok_d2=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe-v2","--stage","D2","--run","--boot-id","42",
               "--pwm","65","--approved-pwm","65","--left-sustain-pwm","35","--right-sustain-pwm","38",
               "--on-floor","--area-clear","--emergency-cutoff-ready","--uart-exclusive"]
        with (patch.object(sys,"argv",ok_d2),patch.object(pwm,"serial"),patch.object(pwm,"UART"),
              patch.object(pwm,"initialize_encoder"),patch.object(pwm,"floor_probe_session",return_value=0) as session):
            self.assertEqual(pwm.main(),0)
            self.assertEqual(session.call_args.args[2].pwm,65)

    def test_floor_probe_v2_d1_pwm_bounds_approval_and_maxpwm(self):
        base=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe-v2","--stage","D1"]
        # Default D1 PWM stays 70 in dry-run.
        with (patch.object(sys,"argv",base),patch.object(pwm,"serial"),patch.object(pwm,"UART") as uart_mock,
              contextlib.redirect_stdout(io.StringIO()) as out):
            uart_mock.return_value.query.return_value=["FLOOR_PROBE_V2","1","META","2","42","0","0","IDLE","0","0","0","0","NONE","0","0","0","0","0"]
            self.assertEqual(pwm.main(),0)
            self.assertEqual(json.loads(out.getvalue())["pwm"],70)
        # Invalid V2 D1 PWM (<60, >70, mismatched approval) rejected before opening UART.
        safety=["--run","--boot-id","42","--on-floor","--area-clear","--emergency-cutoff-ready","--uart-exclusive"]
        for extra in (["--pwm","59","--approved-pwm","59"],
                      ["--pwm","71","--approved-pwm","71"],
                      ["--pwm","0","--approved-pwm","0"],
                      ["--pwm","65","--approved-pwm","70"],
                      ["--pwm","65"],
                      ["--approved-pwm","65"]):
            with (patch.object(sys,"argv",base+safety+extra),patch.object(pwm,"serial") as transport,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                pwm.main()
            transport.Serial.assert_not_called()
        # V1 D1 remains strictly locked to PWM70.
        v1_base=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe","--stage","D1"]
        with (patch.object(sys,"argv",v1_base+safety+["--pwm","65","--approved-pwm","65"]),
              patch.object(pwm,"serial") as transport,contextlib.redirect_stderr(io.StringIO()),
              self.assertRaises(SystemExit)):
            pwm.main()
        transport.Serial.assert_not_called()
        # Valid V2 D1 PWMs (60, 65, 70) pass CLI validation and reach floor_probe_session.
        for valid_pwm in (60,65,70):
            with (patch.object(sys,"argv",base+safety+["--pwm",str(valid_pwm),"--approved-pwm",str(valid_pwm)]),
                  patch.object(pwm,"serial"),patch.object(pwm,"UART"),patch.object(pwm,"initialize_encoder"),
                  patch.object(pwm,"floor_probe_session",return_value=0) as session):
                self.assertEqual(pwm.main(),0)
                self.assertEqual(session.call_args.args[2].pwm,valid_pwm)
        # Saved MAXPWM cap is still enforced before starting D1.
        idle=["FLOOR_PROBE_V2","1","META","2","42","0","0","IDLE","0","0","0","0","NONE","0","0","0","0","0"]
        link=Mock();link.query.return_value=idle
        args=SimpleNamespace(run=True,stage="D1",boot_id=42,pwm=65,output="unused")
        with (patch.object(pwm,"preflight",return_value=[0]*6+[64]+[0]*5+[90]),
              self.assertRaisesRegex(RuntimeError,"MAXPWM")):
            pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2)
        link.send.assert_not_called()

    def test_floor_probe_v2_d1_records_pre_start_vin_and_rejects_bad_vin(self):
        selector="FLOOR_PROBE_V2"
        idle=[selector,"1","META","2","42","0","0","IDLE","0","0","0","0","NONE","0","0","0","0","0"]
        terminal=idle[:5]+["10","1","DONE","1","1","1","1","NONE","65","1051","1053","0","0"]
        row=[selector,"40","ROW","10","0","1000","ACTIVE","3","65","65","0","95","0","0","0","0",
             "-65","-65","0","95","0","0","0","0","0","0","START","0","START","0","0"]
        # Invalid pre-start VIN aborts before START.
        for bad_vin in (["VIN","2","7.50","1","0"],["VIN","2","12.25","0","1"]):
            link=Mock();link.query.side_effect=[idle,idle,bad_vin]
            args=SimpleNamespace(run=True,stage="D1",boot_id=42,pwm=65,output="unused")
            with (patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                  self.assertRaisesRegex(RuntimeError,"Invalid fresh VIN")):
                pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2)
            link.send.assert_not_called()
        # Valid pre-start VIN is recorded in CSV and JSON summary for V2 D1.
        with tempfile.TemporaryDirectory() as directory:
            args=SimpleNamespace(run=True,stage="D1",boot_id=42,pwm=65,output=directory)
            link=Mock()
            link.query.side_effect=[idle,idle,["VIN","2","12.25","1","0"],terminal,terminal,terminal]
            link.wait_reply.return_value=row;link.send.return_value="10"
            def stop(target):
                target.stop_result=dict(command=True,driver_ack=True,mechanical=True)
            with (patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                  patch.object(pwm,"verify_stop",side_effect=stop),contextlib.redirect_stdout(io.StringIO()) as out):
                self.assertEqual(pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2),0)
            report=json.loads(out.getvalue())
            self.assertEqual(report["result"],"PASS")
            self.assertEqual(report["pre_start_vin"],"12.250")
            self.assertEqual(link.send.call_args_list[0].args,(selector,"START","D1",42,65,"FLOOR_CLEAR_CUTOFF_EXCLUSIVE"))
            with Path(report["csv"]).open(newline="") as file:
                record=next(csv.DictReader(file))
            self.assertEqual((record["left_pwm_ack"],record["right_pwm_ack"],record["pre_start_vin"]),("65","-65","12.250"))

    def test_floor_probe_v2_d1_short_cli_approval_and_session(self):
        v1_base=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe","--stage","D1_SHORT"]
        with (patch.object(sys,"argv",v1_base),patch.object(pwm,"serial") as transport,
              contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
            pwm.main()
        transport.Serial.assert_not_called()

        base=["motor_calibrate.py","--port","/dev/ttyAMA2","floor-probe-v2","--stage","D1_SHORT"]
        safety=["--run","--boot-id","42","--on-floor","--area-clear","--emergency-cutoff-ready","--uart-exclusive"]
        for bad in (["--pwm","65","--approved-pwm","65"],
                    ["--pwm","65","--approved-pwm","65","--pulse-ms","40"],
                    ["--pwm","65","--approved-pwm","65","--pulse-ms","29","--approved-pulse-ms","29"],
                    ["--pwm","65","--approved-pwm","65","--pulse-ms","51","--approved-pulse-ms","51"],
                    ["--pwm","65","--approved-pwm","65","--pulse-ms","40","--approved-pulse-ms","41"],
                    ["--pwm","59","--approved-pwm","59","--pulse-ms","40","--approved-pulse-ms","40"],
                    ["--pulse-ms","40","--approved-pulse-ms","40"]):
            with (patch.object(sys,"argv",base+safety+bad),patch.object(pwm,"serial") as transport,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                pwm.main()
            transport.Serial.assert_not_called()

        valid=base+safety+["--pwm","65","--approved-pwm","65","--pulse-ms","40","--approved-pulse-ms","40"]
        with (patch.object(sys,"argv",valid),patch.object(pwm,"serial"),patch.object(pwm,"UART"),
              patch.object(pwm,"initialize_encoder"),patch.object(pwm,"floor_probe_session",return_value=0) as session):
            self.assertEqual(pwm.main(),0)
            self.assertEqual((session.call_args.args[2].stage,session.call_args.args[2].pwm,session.call_args.args[2].pulse_ms),
                             ("D1_SHORT",65,40))

        selector="FLOOR_PROBE_V2"
        idle=[selector,"1","META","2","42","0","0","IDLE","0","0","0","0","NONE","0","0","0","0","0"]
        coast=idle[:5]+["10","3","PULSE_COAST","1","0","0","0","NONE","65","0","0","0","0"]
        terminal=idle[:5]+["10","3","DONE","1","1","1","1","NONE","65","1070","1072","0","0"]
        row=[selector,"40","ROW","10","0","1070","PULSE_COAST","0","65","65","0","0","9",".04500",".01400",".00204",
             "-65","-65","0","0","9",".04500",".01400",".00205","0","0","STOP","0","STOP","0","0"]
        timing=["FLOOR_PROBE_V2_TIMING","50","10","3","40","1000","1000","1002","40","1","1002","1018","40","1","1058"]
        with tempfile.TemporaryDirectory() as directory:
            clock=Clock();link=Mock()
            args=SimpleNamespace(run=True,stage="D1_SHORT",boot_id=42,pwm=65,pulse_ms=40,output=directory)
            link.query.side_effect=[idle,idle,["VIN","2","12.40","1","0"],coast,terminal,terminal,terminal,timing]
            link.wait_reply.return_value=row;link.send.return_value="10"
            def stop(target):
                self.assertNotEqual(target.query.call_args.args[0],"FLOOR_PROBE_V2_TIMING")
                target.stop_result=dict(command=True,driver_ack=True,mechanical=True)
            with (patch.object(pwm,"time",clock),patch.object(pwm,"encoder_ready"),
                  patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                  patch.object(pwm,"verify_stop",side_effect=stop),contextlib.redirect_stdout(io.StringIO()) as out):
                self.assertEqual(pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2),0)
            report=json.loads(out.getvalue())
            self.assertEqual((report["result"],report["stage"],report["pulse_ms"],report["pre_start_vin"],
                              report["left_i2c_send_ms"],report["left_i2c_ack_ms"],
                              report["right_i2c_send_ms"],report["right_i2c_ack_ms"],report["pulse_coast_esp_ms"]),
                             ("PASS","D1_SHORT","40","12.400","1000","1002","1002","1018","1058"))
            self.assertEqual(link.send.call_args_list[0].args,(selector,"START","D1_SHORT",42,65,"FLOOR_CLEAR_CUTOFF_EXCLUSIVE",40))
            self.assertEqual(link.send.call_args_list[1].args,(selector,"HB","10"))
            self.assertEqual(report["timing_source"],"firmware_inferred_no_pwm_measurement")
            self.assertEqual((report["pwm"],report["host_stop_command"]),(65,1))
            with Path(report["csv"]).open(newline="") as capture:
                record=next(csv.DictReader(capture))
                self.assertEqual((record["pulse_start_esp_ms"],record["left_lease_ms"],record["right_lease_ms"],
                                  record["pwm"],record["host_stop_command"]),("1000","40","40","65","1"))

            for bad_timing in (timing[:-1], timing[:4]+["50"]+timing[5:],
                               timing[:7]+["bad"]+timing[8:],timing[:9]+["0"]+timing[10:],
                               timing[:-1]+["1057"],timing[:11]+["1028","40","1","1068"],
                               timing[:2]+["11"]+timing[3:]):
                with self.subTest(timing=bad_timing):
                    link.query.side_effect=[idle,idle,["VIN","2","12.40","1","0"],terminal,terminal,terminal,bad_timing]
                    with (patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                          patch.object(pwm,"verify_stop",side_effect=stop),contextlib.redirect_stdout(io.StringIO()) as out):
                        self.assertEqual(pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2),1)
                    self.assertIn("timing",json.loads(out.getvalue())["host_error"])

    def test_floor_probe_v2_pre_start_get_retries_once_and_never_retries_motion(self):
        selector="FLOOR_PROBE_V2"
        idle=[selector,"1","META","2","42","0","0","IDLE","0","0","0","0","NONE","0","0","0","0","0"]
        # 1. Single pre-START GET timeout retries once and logs warning to stderr.
        link=Mock()
        link.query.side_effect=[TimeoutError("No FLOOR_PROBE_V2 response (seq=700001)"),idle]
        args=SimpleNamespace(run=False,stage="D1",pwm=70)
        with contextlib.redirect_stdout(io.StringIO()) as out,contextlib.redirect_stderr(io.StringIO()) as err:
            self.assertEqual(pwm.floor_probe_session(link,SimpleNamespace(latest=(42,)),args,version=2),0)
        self.assertEqual(json.loads(out.getvalue())["boot_id"],42)
        self.assertIn("seq=700001",err.getvalue())
        self.assertEqual(link.query.call_count,2)
        link.send.assert_not_called()

        # 2. Second consecutive pre-START GET timeout fails (max 1 retry).
        link2=Mock()
        link2.query.side_effect=[TimeoutError("No FLOOR_PROBE_V2 response (seq=700001)"),
                                 TimeoutError("No FLOOR_PROBE_V2 response (seq=700002)")]
        with contextlib.redirect_stderr(io.StringIO()) as err,self.assertRaises(TimeoutError):
            pwm.floor_probe_session(link2,SimpleNamespace(latest=(42,)),args,version=2)
        self.assertEqual(link2.query.call_count,2)
        link2.send.assert_not_called()

        # 3. Timeout after START never retries START (motion command) and still verifies STOP.
        with tempfile.TemporaryDirectory() as directory:
            link3=Mock()
            args3=SimpleNamespace(run=True,stage="D1_SHORT",boot_id=42,pwm=65,pulse_ms=40,output=directory)
            terminal=idle[:5]+["10","3","FAULT","0","1","1","1","FLOOR_ABORTED","65","1051","1053","0","0"]
            timing3=["FLOOR_PROBE_V2_TIMING","50","10","3","40","1000","1000","1002","40","0","1002","1004","40","0","0"]
            link3.query.side_effect=[idle,idle,["VIN","2","12.40","1","0"],
                                     TimeoutError("No FLOOR_PROBE_V2 response (seq=700030)"),terminal,terminal,timing3]
            link3.send.return_value="10"
            def stop(target):
                target.stop_result=dict(command=True,driver_ack=True,mechanical=True)
            with (patch.object(pwm,"preflight",return_value=[0]*6+[90]+[0]*5+[90]),
                  patch.object(pwm,"verify_stop",side_effect=stop) as stop_mock,
                  contextlib.redirect_stdout(io.StringIO()) as out):
                self.assertEqual(pwm.floor_probe_session(link3,SimpleNamespace(latest=(42,)),args3,version=2),1)
            stop_mock.assert_called_once_with(link3)
            start_calls=[c for c in link3.send.call_args_list if c.args[:2]==(selector,"START")]
            self.assertEqual(len(start_calls),1)
            self.assertIn("No FLOOR_PROBE_V2 response",json.loads(out.getvalue())["host_error"])

    def test_loaded_characterization_confirms_fixture_and_pwm_before_uart(self):
        flags=["--fixture-checked","--emergency-cutoff-ready"]
        for args in ([flags[1],"--start-pwm","50"],[flags[0],"--start-pwm","50"],
                     [*flags,"--start-pwm","50"],[*flags,"--start-pwm","0","--approved-start-pwm","0"],
                     [*flags,"--start-pwm","50","--approved-start-pwm","51"],
                     [*flags,"--start-pwm","121","--approved-start-pwm","121"],
                     [*flags,"--start-pwm","50","--approved-start-pwm","50","--hold-pwm","35"]):
            with (patch.object(sys,"argv",["motor_calibrate.py","loaded-characterize","--side","left",*args]),
                  patch.object(pwm,"serial") as serial_mock,contextlib.redirect_stderr(io.StringIO())):
                with self.assertRaises(SystemExit):
                    pwm.main()
                serial_mock.Serial.assert_not_called()

    def test_loaded_cli_requires_explicit_matching_approval_for_either_wheel(self):
        for side,value in (("left",58),("right",70)):
            args=["motor_calibrate.py","loaded-characterize","--side",side,"--start-pwm",str(value),
                  "--approved-start-pwm",str(value),"--fixture-checked","--emergency-cutoff-ready"]
            with (patch.object(sys,"argv",args),patch.object(pwm,"serial"),patch.object(pwm,"UART"),
                  patch.object(pwm,"ground_test_session",return_value=0) as run):
                self.assertEqual(pwm.main(),0)
            self.assertEqual(run.call_args.args[3:],(value,side))
            self.assertEqual(run.call_args.kwargs,{"approved_start_pwm":value})
            args[7]=str(value+1)
            with (patch.object(sys,"argv",args),patch.object(pwm,"serial") as transport,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                pwm.main()
            transport.Serial.assert_not_called()

    def test_loaded_pwm_requires_version_and_saved_cap(self):
        self.approve_ground_simulation()
        idle=["LOADED","12","META","0","IDLE","0","0","0","1","0","0","0","NONE","3","0","0","-","0"]
        fake_pid=["PID","1",65,35,0,40,90,200,65,35,0,40,70,200,100,120]
        with tempfile.TemporaryDirectory() as directory:
            for version,side in (("3","left"),("5","right"),(None,"left"),("6","left"),
                                 ("6","right"),("used","right")):
                start_pwm=120 if side=="left" else 71
                link=Mock()
                caps=(["LOADED_CAPS","13","6" if version=="used" else version,"120","0","42",str(int(version=="used"))]
                      if version in ("5","6","used")
                      else ["LOADED_CAPS","13","3","120","100"] if version else pwm.Rejected("NACK,13,GET_SELECTOR"))
                link.query.side_effect=[idle,caps]
                supported=version=="6"
                cap=90 if side=="left" else 70
                detail=f"{side.upper()} saved MAXPWM={cap}; requested START={start_pwm}, HOLD=0" if supported else "LOADED_CAPS v6"
                with patch.object(pwm,"preflight",return_value=fake_pid) as preflight,contextlib.redirect_stdout(io.StringIO()):
                    if version=="used":
                        self.assertEqual(pwm.ground_test_session(link,Mock(),directory,start_pwm,side,
                                                                approved_start_pwm=start_pwm),3)
                    else:
                        with self.assertRaisesRegex(RuntimeError,detail):
                            pwm.ground_test_session(link,Mock(),directory,start_pwm,side,approved_start_pwm=start_pwm)
                self.assertEqual(preflight.call_count,int(supported))
                link.send.assert_not_called()

    def test_loaded_characterization_csv_and_fault(self):
        self.approve_ground_simulation()
        hold_pwm=0
        for side,start_pwm,issue in (("left",50,None),("left",50,"missing-encoder"),("left",50,"no-motion"),
                                     ("left",120,None),("left",60,"post-stop-overspeed"),("left",60,"stop-nack"),
                                     ("right",70,None),("right",70,"post-stop-overspeed"),("right",70,"stop-nack")):
            with self.subTest(side=side,start=start_pwm,issue=issue),tempfile.TemporaryDirectory() as directory:
                clock=Clock();link=Mock();active=False
                pid=["PID","1",65,35,0,40,start_pwm,200,65,35,0,40,start_pwm,200,100,120]
                side_code=side[0].upper()
                phases=["BREAKAWAY","QUALIFIED",*(["HOLD"] if hold_pwm else []),"VERIFY_STOP"]
                def send(cmd,*params):
                    nonlocal active
                    if cmd=="GROUND_TEST" and params[0]=="START":active=True
                    return "10"
                def status(selector,timeout):
                    if selector=="LOADED_CAPS":
                        return ["LOADED_CAPS","13","6","120","0","42","0"]
                    if selector=="LOADED_STOP":
                        if issue=="missing-encoder":return ["LOADED_STOP","14","10","0"]
                        if side=="left":
                            snapshots=[11052,6,0,11055,7,0,4 if issue=="stop-nack" else 0,11055,7,0,11057,8,0,0]
                        else:
                            snapshots=[11052,0,6,11055,0,7,0,11055,0,7,11057,0,8,4 if issue=="stop-nack" else 0]
                        return list(map(str,["LOADED_STOP",14,10,1,*snapshots]))
                    self.assertEqual(selector,"LOADED")
                    age=clock.now-10
                    fault={"missing-encoder":"LOADED_NO_PROGRESS","post-stop-overspeed":"GROUND_OVERSPEED",
                           "stop-nack":"MKE_STOP_I2C_ERROR"}.get(issue,"NONE")
                    state=("IDLE" if not active else "BREAKAWAY" if age<.07 else
                           "VERIFY_STOP" if issue=="post-stop-overspeed" and age<.30 else
                           "FAULT" if fault!="NONE" else "DONE")
                    return ["LOADED","12","META","10" if active else "0",state,str(len(phases)),"11000","11600",
                            "1","1","0" if issue=="stop-nack" else "1",
                            str(int(state=="DONE" or state=="FAULT" and issue=="post-stop-overspeed")),
                            fault if state in ("VERIFY_STOP","FAULT") else "NONE",
                            "3",str(start_pwm),"12000",side_code if active else "-",str(hold_pwm)]
                def row(selector,seq,timeout):
                    i=link.send.call_args.args[-1]
                    phase=phases[i]
                    ticks=0 if issue=="no-motion" else (0,6,10,10)[i]
                    selected=start_pwm if phase=="BREAKAWAY" else hold_pwm if phase in ("QUALIFIED","HOLD") else 0
                    lt,rt=(ticks,0) if side=="left" else (0,ticks)
                    lp,rp=(selected,0) if side=="left" else (0,-selected)
                    return list(map(str,[selector,seq,"ROW",10,i,11000+i*50,phase,int(phase=="VERIFY_STOP"),
                        lt,rt,.02,0,.02,0,lp,rp,0,0,ticks*.000218,.02,11000,12000,0,120,0,
                        -32768,lp,0,0,-32768,-rp,0,0,int(phase in ("QUALIFIED","HOLD"))]))
                def stop(_):
                    link.stop_result=dict(command=True,driver_ack=True,mechanical=True)
                link.send.side_effect=send;link.query.side_effect=status;link.wait_reply.side_effect=row
                with (patch.object(pwm,"preflight",return_value=pid),patch.object(pwm,"encoder_ready"),
                      patch.object(pwm,"time",clock),patch.object(pwm,"verify_stop",side_effect=stop),
                      contextlib.redirect_stdout(io.StringIO()) as stdout):
                    self.assertEqual(pwm.ground_test_session(link,Mock(),directory,start_pwm,side,
                                                            approved_start_pwm=start_pwm),1 if issue else 0)
                report=json.loads(stdout.getvalue())
                self.assertEqual(report["qualified"],issue!="no-motion")
                link_calls=[call.args for call in link.send.call_args_list]
                self.assertEqual(link_calls[0],("GROUND_TEST","START","CLEAR","FIXTURE","CUTOFF",
                                               "LOADED",side_code,start_pwm,hold_pwm,f"APPROVED_{side.upper()}",start_pwm,"42"))
                self.assertEqual(sum(args[:2]==("GROUND_TEST","START") for args in link_calls),1)
                with Path(report["csv"]).open(newline="") as file:
                    data=list(csv.DictReader(file))
                self.assertEqual(data[0][f"{side}_pwm_ack"],str(start_pwm if side=="left" else -start_pwm))
                self.assertEqual(data[1]["timer_covered"],"1")
                self.assertTrue(all(r["current_a"]=="" and r["loaded_side"]==side for r in data))
                self.assertTrue(all(r["current_status"]=="UNMEASURED" and r["electrical_safety"]=="UNVERIFIED" for r in data))
                if issue=="missing-encoder":self.assertEqual(data[-1]["fault"],"LOADED_NO_PROGRESS")
                if issue=="post-stop-overspeed":
                    self.assertEqual((report["result"],report["safety_result"]),("FAIL","FAIL"))
                    self.assertEqual((data[-1]["fault"],data[-1]["driver_ack"],data[-1]["encoder_stop"]),
                                     ("GROUND_OVERSPEED","1","1"))
                    if side=="left":
                        self.assertEqual((data[-1]["stop_a_sent_left_ticks"],data[-1]["stop_a_returned_left_ticks"],
                                          data[-1]["left_ticks_after_stop_a_ack"]),("6","7","3"))
                    else:
                        self.assertEqual((data[-1]["stop_b_sent_right_ticks"],data[-1]["stop_b_returned_right_ticks"],
                                          data[-1]["right_ticks_after_stop_b_ack"]),("7","8","2"))
                        self.assertEqual(data[-1]["left_ticks_after_stop_a_ack"],"")
                if issue=="stop-nack":
                    channel="a" if side=="left" else "b"
                    self.assertEqual((data[-1][f"stop_{channel}_i2c"],data[-1][f"{side}_ticks_after_stop_{channel}_ack"]),("4",""))

    def test_loaded_current_merge_is_offline_and_uses_matching_timestamps(self):
        with tempfile.TemporaryDirectory() as directory:
            capture=Path(directory)/"capture.csv";sensor=Path(directory)/"sensor.csv"
            capture.write_text("capture_id,loaded_side,esp_ms,current_a\nfixture,left,100,\nfixture,left,125,\n")
            sensor.write_text("capture_id,esp_ms,current_a\nfixture,101,2.8\nfixture,125,1.25\n")
            with (patch.object(sys,"argv",["motor_calibrate.py","loaded-current",str(capture),str(sensor)]),
                  patch.object(pwm,"serial") as serial_mock,contextlib.redirect_stdout(io.StringIO()) as out):
                self.assertEqual(pwm.main(),0)
                serial_mock.Serial.assert_not_called()
            with Path(out.getvalue().strip()).open(newline="") as file:
                rows=list(csv.DictReader(file))
                self.assertEqual([r["current_a"] for r in rows],["","1.25"])
                self.assertEqual([r["current_status"] for r in rows],["UNMEASURED","MEASURED"])
                self.assertEqual([r["electrical_safety"] for r in rows],["UNVERIFIED"]*2)
            sensor.write_text("capture_id,esp_ms,current_a\nother,125,3\n")
            with self.assertRaisesRegex(ValueError,"capture_id mismatch"):
                pwm.attach_loaded_current(capture,sensor)

    def test_ground_test_target_parser_and_motor_lock(self):
        base=["motor_calibrate.py","ground-test","--area-clear","--on-floor","--emergency-cutoff-ready",
              "--breakaway-pwm","50","--breakaway-reviewed"]
        for target in (None,"0.05","0.10","0.15"):
            args=base if target is None else [*base,"--target",target]
            with (self.subTest(target=target),patch.object(sys,"argv",args),patch.object(pwm,"serial") as port,
                  patch.object(pwm,"UART"),patch.object(pwm,"ground_test_session",return_value=0) as run,
                  contextlib.redirect_stderr(io.StringIO()) as stderr):
                if target in (None,"0.05"):
                    self.assertEqual(pwm.main(),0)
                    self.assertEqual(run.call_args.kwargs["target"],.05)
                    self.assertEqual(run.call_args.args[3],50)
                else:
                    with self.assertRaises(SystemExit):
                        pwm.main()
                    self.assertIn("locked pending measured motor current and stopping distance",stderr.getvalue())
                    port.Serial.assert_not_called()
                    run.assert_not_called()
        for target in (.10,.15):
            link=Mock()
            with self.assertRaisesRegex(RuntimeError,"locked pending measured"):
                pwm.ground_test_session(link,Mock(),"unused",target=target)
            self.assertEqual(link.mock_calls,[])

    def test_ground_test_requires_each_operator_confirmation(self):
        confirmations=["--area-clear","--on-floor","--emergency-cutoff-ready"]
        for missing in confirmations:
            args=["motor_calibrate.py","ground-test","--breakaway-pwm","50","--breakaway-reviewed",
                  *(c for c in confirmations if c!=missing)]
            with (patch.object(sys,"argv",args),patch.object(pwm,"serial") as serial_mock,
                  contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit)):
                try:
                    pwm.main()
                finally:
                    serial_mock.Serial.assert_not_called()
        for pulse in ([],["--breakaway-pwm","50"],["--breakaway-reviewed"],
                      ["--breakaway-pwm","61","--breakaway-reviewed"]):
            with (patch.object(sys,"argv",["motor_calibrate.py","ground-test",*confirmations,*pulse]),
                  patch.object(pwm,"serial") as serial_mock,contextlib.redirect_stderr(io.StringIO())):
                with self.assertRaises(SystemExit):
                    pwm.main()
                serial_mock.Serial.assert_not_called()

    def test_ground_test_rejects_unsupported_or_owned_firmware_before_preflight(self):
        self.approve_ground_simulation()
        idle=["GROUND","20","META","0","IDLE","0","0","0","1","0","0","0","NONE"]
        cases=[
            (idle,50,"requires trace v7"),
            (idle+["5","0","0","-1","-1","0","0","-1"],50,"requires trace v7"),
            (idle+["6","0","0","-1","-1","0","0","-1"],60,"requires trace v7"),
            (pwm.Rejected("NACK,20,GET_SELECTOR"),50,"GET_SELECTOR"),
            (TimeoutError("No GROUND response"),50,"No GROUND response"),
        ]
        for state in ("READY","BREAKAWAY","ACTIVE","VERIFY_STOP"):
            busy=[*idle]
            busy[3:5]=["15",state]
            cases.append((busy+["7","50","12000","-1","-1","0","0","-1"],50,"Another GROUND_TEST session"))
        for response,pulse_pwm,error in cases:
            with self.subTest(response=response),tempfile.TemporaryDirectory() as directory:
                link=Mock()
                if isinstance(response,Exception):
                    link.query.side_effect=response
                else:
                    link.query.return_value=response
                error_type=type(response) if isinstance(response,Exception) else RuntimeError
                with patch.object(pwm,"preflight") as preflight,self.assertRaisesRegex(error_type,error):
                    pwm.ground_test_session(link,Mock(),directory,pulse_pwm)
                link.query.assert_called_once_with("GROUND",timeout=.15)
                link.send.assert_not_called()
                preflight.assert_not_called()
                self.assertEqual(list(Path(directory).iterdir()),[])

    def test_ground_test_failed_preflight_only_sends_safe_stop(self):
        self.approve_ground_simulation()
        with tempfile.TemporaryDirectory() as directory:
            link=Mock()
            link.query.return_value=["GROUND","20","META","0","IDLE","0","0","0","1","0","0","0","NONE",
                                     "7","0","0","-1","-1","0","0","-1"]
            def reject_preflight(uart_link,enc):
                uart_link.send("ESTOP",1)
                raise RuntimeError("Encoder STOP unconfirmed")
            with patch.object(pwm,"preflight",side_effect=reject_preflight):
                with self.assertRaisesRegex(RuntimeError,"Encoder STOP unconfirmed"):
                    pwm.ground_test_session(link,Mock(),directory,50)
            link.send.assert_called_once_with("ESTOP",1)
            self.assertEqual(list(Path(directory).iterdir()),[])

    def test_ground_test_records_track_stop_fault_and_missing_uart(self):
        self.approve_ground_simulation()
        for issue in (None,"slow","fault","missing-uart","unconfirmed-stop","pulse-sag","sustain","trim",
                      "one-wheel","over-travel","stop-nack","drive-nack","short-trace"):
            with self.subTest(issue=issue),tempfile.TemporaryDirectory() as directory:
                clock=Clock();link=Mock();active=False
                pulse_pwm=60 if issue=="trim" else 50
                link.stop_result={}
                def send(cmd,*args):
                    nonlocal active
                    if cmd=="GROUND_TEST" and args[0]=="START":active=True
                    return "10"
                def status(name,timeout):
                    self.assertEqual(name,"GROUND")
                    age=clock.now-10
                    if not active:state="IDLE"
                    elif age<.075:state="READY"
                    elif age<.125:state="BREAKAWAY"
                    elif age<.15:state="ACTIVE"
                    else:state="FAULT" if issue in ("fault","missing-uart","pulse-sag","one-wheel","drive-nack") else "DONE"
                    if issue=="missing-uart" and state=="ACTIVE":
                        raise TimeoutError("No GROUND response")
                    fault={"pulse-sag":"GROUND_BREAKAWAY_VIN_SAG","one-wheel":"GROUND_RIGHT_NO_PROGRESS",
                           "drive-nack":"MKE_I2C_ERROR"}.get(
                        issue,"CMD_TIMEOUT_500MS") if state=="FAULT" else "NONE"
                    return ["GROUND","20","META","10" if active else "0",state,"18","10500","12800",
                            "1","1","1",str(int(state=="DONE")),fault,
                            "7",str(pulse_pwm) if active else "0","12000" if active else "0",
                            "0","4" if issue=="stop-nack" else "0","11000","11400","0"]
                def row(selector,seq,timeout):
                    i=link.send.call_args.args[-1]
                    if issue=="short-trace" and i==14:
                        raise TimeoutError("Lost trace row")
                    stopped=i>=16
                    distance=0 if i==0 else .03+i*.0035 if not stopped else .097 if issue=="over-travel" else .091
                    left_ticks=round(distance/(math.pi*.065/899.95))
                    if stopped and issue=="over-travel":left_ticks+=30
                    right_ticks=0 if issue=="one-wheel" else round(distance/(math.pi*.065/895))
                    filtered=.044 if issue=="slow" else .05
                    trimming=issue=="trim" and i==1
                    state="VERIFY_STOP" if stopped else "BREAKAWAY" if i==0 else "TRIM" if trimming else "ACTIVE"
                    left_pwm=0 if stopped else pulse_pwm if i==0 else 48 if trimming else 33
                    right_pwm=0 if stopped else -pulse_pwm if i==0 else -52 if trimming else -45 if issue=="sustain" and i==1 else -38
                    diag=[-32768,left_pwm,0,0,-32768,-right_pwm,0,0] if state!="ACTIVE" else [342,33,50,1,454,45,0,6]
                    nack=issue=="drive-nack" and i==1
                    right_speed=0 if issue=="one-wheel" else filtered
                    return list(map(str,[selector,seq,"ROW",10,i,11000+i*50,state,int(stopped),left_ticks,right_ticks,.05,right_speed,filtered,
                        right_speed,0 if nack else left_pwm,0 if nack else right_pwm,4 if nack else 0,-1 if nack else 0,distance,0,
                        11000,11250 if issue=="pulse-sag" else 11400,0,120,120,*diag]))
                def stop(_):
                    clock.sleep(.25)
                    link.stop_result=dict(command=True,driver_ack=True,mechanical=issue!="unconfirmed-stop")
                    if issue=="unconfirmed-stop":raise RuntimeError("Encoder STOP unconfirmed")
                link.send.side_effect=send;link.query.side_effect=status;link.wait_reply.side_effect=row
                with (patch.object(pwm,"preflight"),patch.object(pwm,"encoder_ready"),
                      patch.object(pwm,"time",clock),patch.object(pwm,"verify_stop",side_effect=stop),
                      contextlib.redirect_stdout(io.StringIO()) as stdout):
                    self.assertEqual(pwm.ground_test_session(link,Mock(),directory,pulse_pwm),int(issue not in (None,"sustain","trim")))
                self.assertEqual(link.send.call_args_list[0].args,("GROUND_TEST","START","CLEAR","FLOOR","CUTOFF","TARGET",50,
                                                                  "BREAKAWAY",pulse_pwm,"REVIEWED"))
                self.assertIn(("GROUND_TEST","HB","10"),[call.args for call in link.send.call_args_list])
                self.assertFalse(any(call.args[0]=="VEL" for call in link.send.call_args_list))
                report=json.loads(stdout.getvalue())
                self.assertEqual(report["safety_result"],"PASS" if issue in (None,"slow","sustain","trim") else "FAIL")
                tracking="NOT_EVALUATED" if issue=="short-trace" else "FAIL" if issue in ("slow","one-wheel") else "PASS"
                self.assertEqual(report["tracking_result"],tracking)
                with Path(report["csv"]).open(newline="") as file:
                    rows=list(csv.DictReader(file))
                self.assertTrue(all(r["target_mps"]=="0.05" and r["tracking_result"]==tracking and
                                    r["safety_result"]==report["safety_result"] for r in rows))
                if issue=="short-trace":
                    self.assertEqual(len(rows),14)
                    continue
                self.assertEqual(len(rows),18)
                self.assertEqual(rows[0]["target_mps"],"0.05")
                self.assertEqual(rows[-1]["estop"],"1")
                if issue in ("fault","missing-uart"):
                    self.assertEqual(rows[-1]["fault"],"CMD_TIMEOUT_500MS")
                cause=rows[-1]["fault"] if rows[-1]["fault"]!="NONE" else "DISTANCE_TARGET"
                self.assertEqual([rows[-1][f"{side}_stop_reason"] for side in ("left","right")],[cause,cause])
                self.assertEqual(rows[-1]["right_stop_i2c"],"4" if issue=="stop-nack" else "0")
                self.assertEqual(rows[-1]["last_vin_mv"],"11400")
                if issue=="drive-nack":
                    self.assertEqual([rows[1][key] for key in ("left_pwm_sent","left_pwm_ack","left_i2c",
                                                              "right_pwm_sent","right_i2c")],["33","0","4","","-1"])
                self.assertEqual(rows[0]["vin_mv"],"11250" if issue=="pulse-sag" else "11400")
                self.assertEqual(rows[0]["baseline_vin_mv"],"12000")
                self.assertEqual(rows[0]["left_drive_timer_ms"],"120")
                if issue=="pulse-sag":
                    self.assertEqual(rows[-1]["fault"],"GROUND_BREAKAWAY_VIN_SAG")
                if issue=="trim":
                    self.assertEqual([rows[1][k] for k in ("state","left_pwm_sent","right_pwm_sent","left_i2c","right_i2c")],
                                     ["TRIM","48","-52","0","0"])
                if issue=="sustain":
                    self.assertEqual(rows[1],dict(
                        target_mps="0.05",esp_ms="11050",state="ACTIVE",estop="0",left_ticks="148",right_ticks="147",
                        left_raw="0.05",right_raw="0.05",left_filtered="0.05",right_filtered="0.05",
                        left_pwm_ack="33",right_pwm_ack="-45",left_i2c="0",right_i2c="0",
                        odometry_m=str(.03+.0035),speed_delta_mps="0",vin_esp_ms="11000",vin_mv="11400",vin_i2c="0",
                        left_drive_timer_ms="120",right_drive_timer_ms="120",left_pi_pwm="34.2",left_requested_pwm="33",
                        left_no_progress_ms="50",left_increase_blocked="1",left_at_cap="0",left_sustain="0",left_stall="0",
                        right_pi_pwm="45.4",right_requested_pwm="45",right_no_progress_ms="0",right_increase_blocked="0",
                        right_at_cap="1",right_sustain="1",right_stall="0",breakaway_pwm="50",baseline_vin_mv="12000",
                        result_state="DONE",fault="NONE",stop_esp_ms="12800",stop_sent="1",driver_ack="1",
                        encoder_stop="1",host_driver_ack="1",host_encoder_stop="1",host_error="",
                        left_pwm_sent="33",right_pwm_sent="-45",
                        left_stop_reason="DISTANCE_TARGET",right_stop_reason="DISTANCE_TARGET",
                        left_stop_i2c="0",right_stop_i2c="0",last_vin_esp_ms="11000",last_vin_mv="11400",last_vin_i2c="0",
                        safety_result="PASS",tracking_result="PASS"))
                    self.assertEqual([rows[-1]["left_pi_pwm"],rows[-1]["right_pi_pwm"]],["",""])

    def test_both_pi_ram_csv_and_tracking_rejections(self):
        for target in (.08,.10):
            for issue in (None,"speed","stop","fault","startup-peak","warning","feedback-peak","invalid"):
                with self.subTest(target=target,issue=issue),tempfile.TemporaryDirectory() as directory:
                    clock=Clock();link=Mock();link.stop_result={}
                    pid=["PID","1",65,35,0,70,90,200,65,35,0,70,90,200,100,120]
                    before=clock.now
                    def query(selector,timeout):
                        if selector=="PID":return pid
                        age=clock.now-before
                        if age<.02:state="READY";run=count=0
                        elif age<4.95:state="ACTIVE";run=1;count=20
                        else:state="FAULT" if issue=="fault" else "DONE";run=1;count=98
                        return ["RAM_PI_TRACE","2","META",state,str(target),str(run),str(count),str(count),
                                "5950","1","MKE_I2C_ERROR" if state=="FAULT" else "NONE","4" if target==.10 else "3"]
                    def wait_reply(selector,seq,timeout):
                        i=link.send.call_args.args[-1]
                        l=[target,target,35,35,0,35,0,0,18,"FEEDBACK",0,35,"PI",0]
                        r=[*l];r[3]=-39
                        if issue=="speed":r[0]=r[1]=.7*target
                        if issue in ("startup-peak","warning") and i==1:
                            l[0]=.21 if issue=="warning" else .15384
                            l[9]="STARTUP";l[10]=1 if issue=="warning" else 0
                            r[9]="STARTUP"
                        if issue in ("startup-peak","warning") and i==0:l[9]=r[9]="STARTUP"
                        if issue=="feedback-peak" and 30<=i<=32:r[0]=.15384
                        if issue=="invalid" and i==30:r[10]=3
                        if issue is None and i in (20,21):
                            r[3]=0;r[9]="COAST";r[12]="ENTER_RAW" if i==20 else "COAST_HOLD"
                        if issue is None and i in (22,23):
                            r[9]="RESTART";r[12]="RESTART_BEGIN" if i==22 else "RESTART"
                            r[13]=250 if i==22 else 300
                        limits=(290,410,330,450) if target==.10 else ()
                        return list(map(str,[selector,seq,"ROW",1,i,1050+50*i,target,*l,*r,*limits]))
                    def stop(_link):
                        link.stop_result=dict(command=True,driver_ack=True,mechanical=issue!="stop")
                        if issue=="stop":raise RuntimeError("Mechanical STOP unconfirmed")
                        return [""]*11+["NONE"]
                    link.query.side_effect=query;link.wait_reply.side_effect=wait_reply
                    with patch.object(pwm,"preflight",return_value=pid),patch.object(pwm,"encoder_ready"),\
                         patch.object(pwm,"verify_stop",side_effect=stop),patch.object(pwm,"time",clock),\
                         contextlib.redirect_stdout(io.StringIO()) as stdout,contextlib.redirect_stderr(io.StringIO()):
                        result=pwm.ram_pi_session(link,Mock(),directory,target)
                    self.assertEqual(result,int(issue not in (None,"startup-peak","warning")))
                    report=json.loads(stdout.getvalue())
                    self.assertEqual(report["safety_result"],"FAIL" if issue in ("stop","fault","invalid") else "PASS")
                    if issue in ("speed","feedback-peak"):self.assertEqual(report["tracking_result"],"FAIL")
                    if issue=="speed":self.assertAlmostEqual(report["tail_wheel_delta_mps"],.3*target)
                    if issue=="startup-peak":self.assertEqual(report["startup_quality"],"WARN")
                    if issue=="warning":self.assertEqual(report["wheels"]["left"]["raw_warning_ms"],[1100])
                    if issue is None:
                        wheel=report["wheels"]["right"]
                        self.assertEqual((wheel["coast_cycles"],wheel["coast_entries"],wheel["restart_attempts"]),(2,1,1))
                    self.assertEqual(link.send.call_args_list[0].args,("ESTOP",0,"PI08" if target==.08 else "PI10"))
                    with next(Path(directory).glob("*.csv")).open(newline="") as file:
                        rows=list(csv.DictReader(file))
                    self.assertEqual(len(rows),196)
                    self.assertEqual(rows[-1]["acked_mke_pwm"],"-39")
                    self.assertEqual([rows[-2]["lower_pwm"],rows[-2]["upper_pwm"],rows[-1]["lower_pwm"],rows[-1]["upper_pwm"]],
                                     ["29.0","41.0","33.0","45.0"] if target==.10 else [""]*4)
                    self.assertEqual(rows[-1]["mechanical_stop"],str(int(issue!="stop")))
                    if issue=="fault":self.assertEqual(rows[-1]["fault"],"MKE_I2C_ERROR")

    def test_cli_pwm45_50_and_no_start_never_escalates(self):
        class Port:
            def __enter__(self): return self
            def __exit__(self,*args): pass
        for side in ("left","right"):
            for selected in (45,50):
                for issue in (None,"no-start"):
                    with self.subTest(side=side,pwm=selected,issue=issue):
                        clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,issue)
                        transport=Mock();transport.Serial.return_value=Port()
                        with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                             patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                             patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                             patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                             contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","bench", \
                             "--side",side,"--pwm",str(selected),"--repeats","3","--wheels-lifted","--output",directory]):
                            if issue:
                                with self.assertRaisesRegex(RuntimeError,"NOT_STARTED"):pwm.main()
                            else:self.assertEqual(pwm.main(),0)
                            runs=[args for name,args in link.calls if name=="BENCH"]
                            self.assertEqual(len(runs),1 if issue else 3)
                            self.assertTrue(all(args[1]==selected for args in runs))
                            self.assertTrue(link.stopped)
                            with next(Path(directory).glob("*.csv")).open() as source:
                                rows=list(csv.DictReader(source))
                            if issue:
                                self.assertIn("NOT_STARTED",rows[-1]["fault"])
                                with self.assertRaises(ValueError):pwm.report_capture(rows)

    def test_simulated_bench_and_pi(self):
        for side in ("left","right"):
            clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc);link.encoder=enc
            out=io.StringIO();writer=csv.writer(out)
            with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),contextlib.redirect_stdout(io.StringIO()):
                pwm.run_pwm(link,enc,side,60,800,writer,lambda:None)
            self.assertTrue(link.stopped)
    def test_pi_capture_all_targets_and_each_wheel(self):
        for side in ("left","right","both"):
            for target in (.06,.10,.15):
                clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,ki=0);link.encoder=enc
                out=io.StringIO()
                with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),contextlib.redirect_stdout(io.StringIO()):
                    pwm.record(link,enc,side,target,2,"p-only",csv.writer(out),lambda:None)
                self.assertTrue(link.stopped)
                self.assertGreater(len(out.getvalue().splitlines()),20)

    def test_nack_and_reply_correlation(self):
        port=Mock();port.write.side_effect=lambda b:len(b)
        port.readline.side_effect=[b"ENC,1,1,0,0,50\n",b"NACK,700001,BENCH_PARAMS_OR_STATE\n"]
        with self.assertRaises(uart.Rejected): uart.UART(port).query("BENCH",timeout=.15)

    def test_motion_nack_survives_interleaved_get(self):
        port=Mock();port.write.side_effect=lambda b:len(b)
        port.readline.side_effect=[b"NACK,700000,OLD\n",b"NACK,700001,BENCH_PARAMS_OR_STATE\n",
                                   b"BENCH_L60_TRIM38_FIRST,700002,IDLE\n",b"TEL,700003\n"]
        link=uart.UART(port)
        link.send("BENCH","L",60,1825,"LEFT_START60_TRIM38_FIRST")
        with self.assertRaisesRegex(uart.Rejected,"NACK,700001,BENCH_PARAMS_OR_STATE"):
            link.query("BENCH_L60_TRIM38_FIRST")
        self.assertEqual(link.query("TEL"),["TEL","700003"])

    def test_earlier_vel_nack_survives_later_vel_and_get(self):
        port=Mock();port.write.side_effect=len
        port.readline.side_effect=[b"NACK,700000,OLD\n",b"NACK,700001,VEL_PARAMS\n",
                                   b"TEL,700003\n",b"NACK,700002,ESTOP_ACTIVE\n",b"TEL,700004\n"]
        link=uart.UART(port)
        link.send("VEL",.10,.10)
        link.send("VEL",.06,.06)
        with self.assertRaisesRegex(uart.Rejected,"NACK,700001,VEL_PARAMS"):
            link.query("TEL")
        with self.assertRaisesRegex(uart.Rejected,"NACK,700002,ESTOP_ACTIVE"):
            link.query("TEL")

    def test_reply_only_retires_motion_sent_before_its_request(self):
        port=Mock();port.write.side_effect=len
        port.readline.side_effect=[b"TEL,700002\n",b"NACK,700001,OLD\n",
                                   b"NACK,700003,ESTOP_ACTIVE\n"]
        link=uart.UART(port)
        link.send("VEL",.10,.10)
        first_query=link.send("GET","TEL")
        link.send("VEL",.06,.06)
        self.assertEqual(link.wait_reply("TEL",first_query),["TEL","700002"])
        with self.assertRaisesRegex(uart.Rejected,"NACK,700003,ESTOP_ACTIVE"):
            link.query("TEL")

    def test_pending_capacity_refuses_drive_but_allows_stop_and_fresh_motion(self):
        for stop in (("STOP",),("ESTOP",1)):
            with self.subTest(stop=stop):
                port=Mock();port.write.side_effect=len
                link=uart.UART(port)
                for _ in range(link.MAX_PENDING_MOTION):link.send("VEL",.10,.10)
                with self.assertRaisesRegex(RuntimeError,"Too many unconfirmed"):
                    link.send("VEL",.06,.06)
                self.assertEqual(port.write.call_count,link.MAX_PENDING_MOTION)
                link.send(*stop)
                new_seq=link.send("VEL",.06,.06)
                port.readline.side_effect=[b"NACK,700001,OLD\n",f"NACK,{new_seq},ESTOP_ACTIVE\n".encode()]
                with self.assertRaisesRegex(uart.Rejected,f"NACK,{new_seq},ESTOP_ACTIVE"):
                    link.query("TEL")

    def test_mixed_capture_uses_saved_gains_and_bilateral_vel(self):
        for right_ki in (35,0):
            clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,ki=0);link.encoder=enc
            original_query=link.query
            def query(name,timeout=.15):
                row=original_query(name,timeout)
                if name=="PID":row[9]=str(right_ki)
                return row
            link.query=query
            out=io.StringIO()
            with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),\
                 patch.object(link,"send",wraps=link.send) as send,contextlib.redirect_stdout(io.StringIO()):
                if right_ki:
                    pwm.record(link,enc,"both",.10,3,"mixed",csv.writer(out),lambda:None)
                    calls=[call.args for call in send.call_args_list]
                    self.assertIn(("VEL",.10,.10),calls)
                    self.assertTrue(all(call[0] in ("ESTOP","VEL") for call in calls))
                    self.assertTrue(link.stopped)
                else:
                    with self.assertRaisesRegex(RuntimeError,"Saved gains"):
                        pwm.record(link,enc,"both",.10,3,"mixed",csv.writer(out),lambda:None)
                    self.assertTrue(all(call.args==("ESTOP",1) for call in send.call_args_list))
            if right_ki:
                fields=pwm.FIELDS+pwm.ENC_FIELDS
                rows=list(csv.DictReader(io.StringIO(out.getvalue()),fieldnames=fields))
                self.assertEqual({(row["side"],row["ki"]) for row in rows},{("left","0"),("right","35")})
                self.assertTrue(all(row["enc_esp_ms"]!=row["esp_ms"] for row in rows))
                for row in rows:row["event"]="sample"
                rows.append(dict(rows[-1],event="STOP",stop_command="1",driver_ack="1",mechanical_stop="1"))
                self.assertEqual(set(pwm.analyze(rows)),{"left","right"})
                with self.assertRaisesRegex(ValueError,"requires both"):
                    pwm.analyze([row for row in rows if row["event"]=="STOP" or row["side"]=="left"])
    def test_faults_and_loss(self):
        for issue in ("vin","fault","timeout","stale","other-wheel","denied","coasting"):
            clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,issue);link.encoder=enc
            with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),self.assertRaises((RuntimeError,TimeoutError)):
                pwm.run_pwm(link,enc,"left",60,800,csv.writer(io.StringIO()),lambda:None)
    def test_metrics_require_stop_and_ten_percent(self):
        rows=[dict(side="left",phase="pi",target=".06",time_s=str(i*.05),filtered=".067",raw=".067",fault="NONE",estop="0",i2c="0",event="sample") for i in range(1,81)]
        with self.assertRaises(ValueError): pwm.analyze(rows)
        stop=dict(rows[-1],event="STOP",stop_command="1",driver_ack="1",mechanical_stop="1")
        rows.append(stop)
        self.assertFalse(pwm.analyze(rows)["left"]["data_pass"])
        for r in rows:r["filtered"]=r["raw"]=".06"
        self.assertTrue(pwm.analyze(rows)["left"]["data_pass"])
        rows[5]["fault"]="LEFT_STALL"
        with self.assertRaises(ValueError):pwm.analyze(rows)
    def test_two_wheels_must_each_meet_tolerance(self):
        rows=[]
        for side,speed in (("left",".06"),("right",".05")):
            group=[dict(side=side,phase="pi",target=".06",time_s=str(i*.05),filtered=speed,raw=speed,fault="NONE",estop="0",i2c="0",event="sample") for i in range(1,81)]
            rows+=group
        rows.append(dict(rows[-1],event="STOP",stop_command="1",driver_ack="1",mechanical_stop="1"))
        result=pwm.analyze(rows)
        self.assertTrue(result["left"]["data_pass"])
        self.assertFalse(result["right"]["data_pass"])

    def test_unique_files(self):
        with tempfile.TemporaryDirectory() as directory:
            a,f=pwm.output_file(directory,"test");f.close()
            b,f=pwm.output_file(directory,"test");f.close();self.assertNotEqual(a,b)
    def test_cli_status_no_writes_and_preflight_no_files(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        for command,issue in (("status",None),("status","old-fault"),("bench","vin"),("bench","timeout"),("bench",None)):
            clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,issue)
            transport=Mock();transport.Serial.return_value=Port()
            with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                 patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                 patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                 patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()):
                args=["tool",command]
                if command=="bench":args += ["--side","left","--pwm","60","--output",directory,"--wheels-lifted"]
                with patch.object(sys,"argv",args):
                    if command=="status" and issue=="old-fault":self.assertEqual(pwm.main(),1)
                    elif issue:
                        with self.assertRaises((RuntimeError,TimeoutError)):pwm.main()
                    else:self.assertEqual(pwm.main(),0)
                files=list(Path(directory).glob("*.csv"))
                if command=="status":self.assertEqual(link.calls,[])
                if issue=="vin" or command=="status":self.assertEqual(files,[])
                elif files:
                    with files[0].open() as f:rows=list(csv.DictReader(f))
                    if issue:self.assertTrue(any(r["fault"]!="NONE" for r in rows))
                    else:
                        self.assertEqual(rows[-1]["event"],"STOP")
                        self.assertTrue(pwm.report_capture(rows)["pwm"]["data_pass"])

    def test_stop_coast_then_quiet_both_wheels(self):
        class Coast(Link):
            def send(self,name,*args):
                super().send(name,*args)
                if name=="ESTOP" and args==(1,):self.coast_until=self.clock.now+.5
            def query(self,name,timeout=2):
                if self.clock.now<getattr(self,"coast_until",0):self.counts[self.channel]+=4
                return super().query(name,timeout)
        for side in (0,1):
            clock=Clock();enc=uart.EncoderLog();link=Coast(clock,enc);link.channel=side;link.encoder=enc
            with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
                uart.verify_stop(link)
            self.assertTrue(link.stop_result["mechanical"])
            self.assertTrue(link.stop_result["motion_observed"])
            self.assertLess(clock.now-10,2)

    def test_overspeed_cleanup_preserves_root_for_both_sides(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        class FaultLink(Link):
            def query(self,name,timeout=2):
                if getattr(self,"faulted",False) and not self.mode and self.cleanup_issue=="never-stop":
                    self.counts[self.side]+=5
                row=super().query(name,timeout)
                if name=="BENCH" and self.mode=="bench":
                    self.faulted=True;row[2]="FAULT";row[9]=".32049";row[11]="1";row[12]="BENCH_SPEED_OR_DIRECTION"
                if getattr(self,"faulted",False):
                    if name=="TEL":row[11]="BENCH_SPEED_OR_DIRECTION"
                    if name=="BENCH_TRACE":
                        row[7]=".32049";row[8]=".18";row[11]="BENCH_SPEED_OR_DIRECTION"
                    if name=="DIAG" and self.cleanup_issue=="ack-fail":row[9]="2"
                return row
        for side in ("left","right"):
            for issue in ("quiet","never-stop","ack-fail"):
                clock=Clock();enc=uart.EncoderLog();link=FaultLink(clock,enc);link.encoder=enc;link.cleanup_issue=issue
                transport=Mock();transport.Serial.return_value=Port()
                with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                     patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                     patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                     patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                     contextlib.redirect_stderr(io.StringIO()) as log, \
                     patch.object(sys,"argv",["tool","bench","--side",side,"--pwm","60","--repeats","1","--wheels-lifted","--output",directory]):
                    with self.assertRaisesRegex(RuntimeError,"BENCH_SPEED_OR_DIRECTION") as raised:pwm.main()
                    self.assertIn("BENCH_SPEED_OR_DIRECTION",log.getvalue())
                    self.assertEqual(link.stop_result["mechanical"],issue=="quiet")
                    self.assertEqual(link.calls[-1],("ESTOP",(1,)))
                    if issue!="quiet":self.assertTrue(raised.exception.__notes__)
                    with next(Path(directory).glob("*.csv")).open() as f:rows=list(csv.DictReader(f))
                    self.assertEqual(rows[-1]["event"],"ERROR")
                    self.assertIn("BENCH_SPEED_OR_DIRECTION",rows[-1]["fault"])
                    self.assertEqual(rows[-1]["driver_ack"],"0" if issue=="ack-fail" else "1")
                    with self.assertRaises(ValueError):pwm.report_capture(rows)

    def test_stop_requires_driver_and_encoder(self):
        clock=Clock();enc=uart.EncoderLog();link=Link(clock,enc,"coasting");link.encoder=enc
        with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),self.assertRaisesRegex(RuntimeError,"Mechanical"):
            uart.verify_stop(link)

if __name__=="__main__":unittest.main()
