"""Finite LEFT/RIGHT P-only RAM trials; no physical device or NVS writes."""
import contextlib
import csv
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
from test_calibration import Clock, Link, uart, pwm


class TrialLink(Link):
    def __init__(self,clock,enc,outcome):
        super().__init__(clock,enc);self.outcome=outcome
    def send(self,name,*args):
        if name=="BENCH":self.selected=0 if args[0]=="L" else 1
        return super().send(name,*args)
    def query(self,name,timeout=2):
        if name=="BENCH_PROFILE":
            if self.outcome=="timeout":raise TimeoutError("trial UART lost")
            if self.outcome=="interrupt":raise KeyboardInterrupt
            if self.outcome=="other-wheel":self.counts[1-self.selected]+=8
            super().query("BENCH",timeout)
            age=min(3000,int((self.clock.now-self.started)*1000)//50*50)
            phase="START" if age<(200 if self.selected else 100) else "HOLD"
            state="DONE" if age==3000 else "ACTIVE"
            speed=.03 if self.outcome=="bad-tracking" else .10
            fault=("RIGHT_OVERSPEED" if self.selected else "LEFT_OVERSPEED") if self.outcome=="fault" and age>=500 else "NONE"
            if fault!="NONE":state="FAULT"
            if self.outcome=="stale" and age>=500:self.enc.received=self.clock.now-1
            if self.outcome=="startup-fault":
                phase="START"
                if age>=250:
                    age=250;fault="PROFILE_NOT_STARTED";state="FAULT"
                elif age==200:age=201
            return ["BENCH_PROFILE","1",state,phase,str(age),str(age if phase=="START" else age-(200 if self.selected else 100)),
                    str((60 if self.selected else 50) if phase=="START" else (45 if self.selected else 35)),str(age//50*23),"23","50" if age else "0",
                    str(speed),str(speed),"12.4",fault,"1" if state!="ACTIVE" else "0","0","100"]
        row=super().query(name,timeout)
        if name=="FW" and self.outcome!="old-fw":
            row.append("LEFT_P_ONLY010")
            if self.outcome!="left-only-fw":row.append("RIGHT_P_ONLY_START60_010")
        if name=="PID" and (self.mode=="bench" or (self.outcome=="rollback-failed" and self.started is not None)):
            index=2+6*self.selected
            row[index:index+6]=["65","0","0","40" if self.selected else "35", "45" if self.selected and self.clock.now-self.started>=.2 else "60" if self.selected else "50","0"]
        if name=="STAT" and self.outcome=="wrong-sign":row[10]="1"
        if name=="PID" and self.outcome=="cap-low":row[12]="40"
        if name=="DIAG" and self.outcome=="stop-failed" and self.started is not None:row[9]="2"
        return row


class LeftPTrialTest(unittest.TestCase):
    def test_both_calibrated_vel_csv_and_rollback(self):
        class CalLink(Link):
            def __init__(self,*args):
                super().__init__(*args)
                self.prod_terminal=None
                self.last_vel=0

            def send(self, name, *args):
                if name=="CAL_VEL":
                    self.calls.append((name,args));self.mode="ready"
                    return "42"
                if name=="ESTOP" and args==(0,"PROD"):
                    super().send(name,*args);self.mode="ready"
                    return "42"
                if name=="STOP":
                    self.calls.append((name,args));self.mode=None;self.stopped=True
                    self.prod_terminal="ABORTED"
                    return "43"
                if name=="GET" and args[0]=="CAL_TRACE":return str(args[1])
                if name=="VEL":self.last_vel=self.clock.now
                super().send(name,*args)

            def wait_reply(self, name, seq, timeout=2):
                if name!="CAL_TRACE" or outcome!="nack":raise AssertionError(name)
                return [name,seq,"ROW","42",seq,"SAMPLE","L" if seq=="0" else "R","START",
                        "1066","0","66","10" if seq=="0" else "6",".02615","60" if seq=="0" else "-60","0","0"]

            def query(self, name, timeout=2):
                if name=="CAL_TRACE":
                    return [name,"1","META","42" if self.started is not None else "0",
                            "2" if outcome=="nack" and self.started is not None else "0",
                            "RIGHT_PROFILE_NOT_STARTED" if outcome=="nack" and self.started is not None else
                            "RIGHT_VEL_TRIAL_COAST" if outcome=="coast" and self.started is not None else
                            "CMD_TIMEOUT_500MS" if self.prod_terminal=="FAULT" else "NONE",
                            "3736" if outcome=="coast" else "1066","1"]
                if name=="CAL_VEL" and outcome=="nack" and self.mode=="pi":
                    raise uart.Rejected("NACK,700003,ESTOP_ACTIVE")
                row=super().query("TEL" if name=="CAL_VEL" else name,timeout)
                if name=="TEL" and self.prod_terminal=="FAULT":row[11]="CMD_TIMEOUT_500MS"
                if name=="PID" and outcome=="rollback" and self.started is not None:
                    row[6]="36"
                if name!="CAL_VEL":return row
                age=0 if self.started is None else min(3000,int((self.clock.now-self.started)*20)*50)
                if outcome=="coast" and age>=2736:
                    return [name,"1","FAULT","2736","1","RIGHT_VEL_TRIAL_COAST","12.348","0","1",
                            "FEEDBACK",".10256",".10035","33","24",".30974","0",
                            "FEEDBACK",".11110",".11026","37","26","0","1","3736"]
                if outcome=="prod-watchdog" and self.mode=="pi" and self.clock.now-self.last_vel>=.5:
                    self.mode=None;self.stopped=True;self.prod_terminal="FAULT"
                state="DONE" if age==3000 else {None:"IDLE","ready":"READY","pi":"ACTIVE"}[self.mode]
                if self.prod_terminal:state=self.prod_terminal
                if outcome=="fault" and age>=500:state="FAULT"
                channels=[]
                for i,ff in enumerate((33,38)):
                    stage="OFF" if state in ("IDLE","READY") else "TRIM" if age<(150,200)[i] else "FEEDBACK"
                    channels.extend([stage,".10",".10",str(ff if stage=="FEEDBACK" else 38),"23",".04","0"])
                fault="CMD_TIMEOUT_500MS" if self.prod_terminal=="FAULT" else "RIGHT_WHEEL_STALL" if state=="FAULT" else "NONE"
                return [name,"1",state,str(age),str(int(state in ("DONE","ABORTED","FAULT","IDLE"))),
                        fault,"12.4","0",str(int(state in ("DONE","ABORTED") or self.prod_terminal=="FAULT")),
                        *channels,str(1000+age)]

        for outcome in ("pass","fault","rollback","nack","coast","prod-stop","prod-watchdog"):
            production=outcome.startswith("prod-")
            clock=Clock();enc=uart.EncoderLog();link=CalLink(clock,enc);link.encoder=enc
            with self.subTest(outcome=outcome),tempfile.TemporaryDirectory() as directory, \
                 patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                 contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):
                if outcome=="pass" or production:
                    self.assertEqual(pwm.both_cal_vel_session(link,enc,directory,production,outcome=="prod-watchdog"),0)
                else:
                    with self.assertRaisesRegex(RuntimeError,"RIGHT_WHEEL_STALL|rollback|RIGHT_PROFILE_NOT_STARTED|RIGHT_VEL_TRIAL_COAST"):
                        pwm.both_cal_vel_session(link,enc,directory)
                with next(Path(directory).glob("*_vel010_ram_*.csv")).open() as file:
                    rows=list(csv.DictReader(file))
                self.assertEqual(rows[-1]["event"],"WATCHDOG_STOP" if outcome=="prod-watchdog" else
                                 "STOP" if outcome in ("pass","prod-stop") else "ERROR")
                if outcome=="nack":
                    self.assertEqual([(r["event"],r["side"],r["delta"]) for r in rows[:-1]],
                                     [("TRACE_SAMPLE","left","10"),("TRACE_SAMPLE","right","6")])
                    self.assertEqual(rows[-1]["fault"],"RIGHT_PROFILE_NOT_STARTED")
                    self.assertEqual(rows[-1]["esp_ms"],"1066")
                    self.assertIn("ESTOP_ACTIVE",rows[-1]["uart_detail"])
                else:
                    self.assertEqual({(r["side"],r["max_pwm"]) for r in rows if r["control_stage"]=="FEEDBACK"},
                                     {("left","36"),("right","45")})
                if outcome=="coast":
                    terminal=rows[-1]
                    self.assertEqual((terminal["fault"],terminal["esp_ms"]),("RIGHT_VEL_TRIAL_COAST","3736"))
                    self.assertEqual([terminal[k] for k in ("stop_command","driver_ack","mechanical_stop")],["1","1","1"])
                    self.assertIn(".11110,.11026,37",terminal["uart_detail"])
                    self.assertTrue(any(r["event"]=="sample" and r["side"]=="right" for r in rows[:-1]))
            self.assertEqual([args for name,args in link.calls if name=="CAL_VEL"],[] if production else [()])
            self.assertEqual([args for name,args in link.calls if name=="STOP"],[()] if outcome=="prod-stop" else [])
            self.assertTrue(all(args==(.10,.10) for name,args in link.calls if name=="VEL"))
            self.assertFalse(any(name in ("BENCH","CFG") for name,args in link.calls))
            self.assertTrue(link.stopped)

    def test_left_pi_rejects_out_of_range_before_opening_uart(self):
        for option,value in (("--kp","101"),("--ki","0"),("--ff","37")):
            with self.subTest(option=option),patch.object(pwm,"serial") as transport, \
                 patch.object(sys,"argv",["tool","left-vel010-ram","--wheels-lifted",option,value]), \
                 contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as failure:pwm.main()
                self.assertEqual(failure.exception.code,2)
                transport.Serial.assert_not_called()

    def check_vel_only_capture_and_rollback(self, side, gains, cap, late_nack=False, evidence_dir=None, startup_coast=False):
        selected=int(side=="right")
        capability=f"{side.upper()}_VEL_TRIAL010"
        selector=f"{side.upper()}_PI_TRIAL"
        failed=late_nack or startup_coast
        class VelLink(Link):
            def send(self,name,*args):
                if name=="BENCH":
                    self.calls.append((name,args));self.mode="pending"
                    self.pi_gains=tuple(map(str,args[-3:]))
                    return "42"
                else:super().send(name,*args)

            def query(self,name,timeout=2):
                if name=="PI_TRIAL_FAULT":
                    if startup_coast and self.started is not None:
                        return [name,"1","1","42","L","LEFT_VEL_TRIAL_COAST","240083","152","START","38","61","26",
                                "51","0.11568","0.07025","12.461","0.00000","1","1"]
                    if late_nack and self.started is not None:
                        return [name,"1","1","42",side[0].upper(),f"{side.upper()}_VEL_TRIAL_COAST",
                                "2828","1828","FEEDBACK","38","801","26","51",".11110",".10556","12.4",".24","1","1"]
                    return [name,"1","1","0","-","NONE","0","0","START","0","0","0","0","0","0","0","0","0","0"]
                row=super().query("TEL" if name==selector else name,timeout)
                age=0 if self.started is None else min(3000,int((self.clock.now-self.started)*20)*50)
                if name=="PID" and self.mode in ("pending","pi"):
                    kp,ki,ff=self.pi_gains
                    row[2+6*selected:8+6*selected]=[kp,ki,"0",ff,"60" if age<150 else str(cap),"0"]
                if name==selector:
                    if startup_coast and age>=150:raise pwm.Rejected("NACK,700003,ESTOP_ACTIVE")
                    if late_nack and age>=500:raise pwm.Rejected("NACK,700003,ESTOP_ACTIVE")
                    phase="START" if age<150 else "HOLD"
                    return [name,"1","DONE" if age==3000 else "ACTIVE",phase,str(age),str(age),
                            "60" if age<=50 else "38" if age<150 else self.pi_gains[2],str(abs(self.counts[selected])),"23",
                            "50" if age else "0",".10",".10","12.4","NONE",str(int(age==3000)),"0","150",
                            "0.24" if phase=="HOLD" else "0","0"]
                return row

        clock=Clock();enc=uart.EncoderLog();link=VelLink(clock,enc);link.encoder=enc
        capture_dir=tempfile.TemporaryDirectory() if evidence_dir is None else contextlib.nullcontext(evidence_dir)
        with capture_dir as directory, \
             patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
             contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()) as error_output:
            if failed:
                with self.assertRaisesRegex(RuntimeError,f"{side.upper()}_VEL_TRIAL_COAST"):
                    pwm.p_trial_session(link,enc,directory,side,vel=True,pi_gains=gains)
            else:
                self.assertEqual(pwm.p_trial_session(link,enc,directory,side,vel=True,pi_gains=gains),0)
            with next(Path(directory).glob(f"{side}_vel010_ram_*.csv")).open() as file:
                rows=list(csv.DictReader(file))
            if failed:
                self.assertEqual(rows[0]["event"],"sample")
                terminal=rows[-1]
                self.assertEqual((terminal["event"],terminal["fault"],terminal["esp_ms"],terminal["delta"]),
                                 ("FIRMWARE_FAULT",f"{side.upper()}_VEL_TRIAL_COAST",
                                  "240083" if startup_coast else "2828","26"))
                if startup_coast:
                    self.assertEqual(float(terminal["time_s"]),.152)
                    self.assertEqual((terminal["control_stage"],terminal["raw"],terminal["filtered"]),
                                     ("START","0.11568","0.07025"))
                    self.assertTrue(all(row["control_stage"]=="START" for row in rows))
                self.assertEqual([terminal[key] for key in ("stop_command","driver_ack","mechanical_stop")],["1","1","1"])
                self.assertIn('"rollback_confirmed": true',error_output.getvalue())
                self.assertTrue(link.stopped)
                return
            self.assertEqual(rows[-1]["event"],"STOP")
            self.assertEqual({(r["control_stage"],r["max_pwm"]) for r in rows},{("START","60"),("FEEDBACK",str(cap))})
            self.assertEqual({(r["phase"],r["kp"],r["ki"],r["min_pwm"]) for r in rows},{("pi",*map(str,gains))})
            self.assertTrue(any(float(r["integral_pwm"])>0 for r in rows if r["control_stage"]=="FEEDBACK"))
            self.assertTrue(all(r["overspeed_coast"]=="0" for r in rows))
        self.assertEqual([args for name,args in link.calls if name=="BENCH"],[("R" if selected else "L",60,3000,capability,*gains)])
        velocity=[args for name,args in link.calls if name=="VEL"]
        self.assertGreater(len(velocity),1)
        self.assertTrue(all(args==((0,.10) if selected else (.10,0)) for args in velocity))
        self.assertEqual(link.counts[1-selected],0)
        self.assertTrue(link.stopped)

    def test_left_vel_only_capture_and_rollback_gates_report(self):
        self.check_vel_only_capture_and_rollback("left", (70,40,34), 36)

    def test_right_vel_only_capture_and_rollback_gates_report(self):
        self.check_vel_only_capture_and_rollback("right", (65,35,38), 45)

    def test_single_wheel_late_nack_preserves_first_fault_and_samples(self):
        for side,ff,cap in (("left",33,36),("right",38,45)):
            with self.subTest(side=side):
                self.check_vel_only_capture_and_rollback(side,(65,35,ff),cap,late_nack=True)

    def test_left_startup_coast_keeps_measured_fault_without_feedback(self):
        self.check_vel_only_capture_and_rollback("left",(65,35,33),36,startup_coast=True)

    def test_both_requires_phase_a_evidence_before_opening_serial(self):
        for command in ("both-pi-ram","both-vel010-ram"):
            args=["tool",command,"--wheels-lifted"]
            if command=="both-pi-ram":args.extend(("--target","0.10"))
            with self.subTest(command=command),patch.object(pwm,"serial") as transport, \
                 patch.object(sys,"argv",args),contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(pwm.main(),3)
                self.assertIn("BLOCKED_SAFETY",output.getvalue())
                transport.Serial.assert_not_called()

    def test_phase_a_accepts_real_cli_csv_pair_and_rejects_wrong_side(self):
        with tempfile.TemporaryDirectory() as directory:
            for side,ff,cap in (("left",33,36),("right",38,45)):
                self.check_vel_only_capture_and_rollback(side,(65,35,ff),cap,evidence_dir=directory)
            evidence=[next(Path(directory).glob(f"{side}_vel010_ram_*.csv")) for side in ("left","right")]
            pwm.check_phase_a_evidence(evidence)
            with self.assertRaisesRegex(RuntimeError,"Phase A LEFT evidence rejected"):
                pwm.check_phase_a_evidence(evidence[::-1])
            with evidence[0].open(newline="") as file:
                reader=csv.DictReader(file)
                fields=[field for field in reader.fieldnames if field!="encoder_cpr"]
                legacy=list(reader)
            with evidence[0].open("w",newline="") as file:
                writer=csv.DictWriter(file,fieldnames=fields,extrasaction="ignore")
                writer.writeheader()
                writer.writerows(legacy)
            with self.assertRaisesRegex(RuntimeError,"current CPR"):
                pwm.check_phase_a_evidence(evidence)

    def test_trial_has_one_command_and_rolls_back_before_pass(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        for side in ("left","right"):
            for outcome in ("pass","bad-tracking","fault","startup-fault","timeout","stale","rollback-failed","stop-failed","old-fw","left-only-fw","interrupt","other-wheel"):
                supported=outcome!="old-fw" and not (outcome=="left-only-fw" and side=="right")
                successful=supported and outcome in ("pass","bad-tracking","left-only-fw")
                with self.subTest(outcome=outcome,side=side):
                    clock=Clock();enc=uart.EncoderLog();link=TrialLink(clock,enc,outcome)
                    transport=Mock();transport.Serial.return_value=Port()
                    with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                         patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                         patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                         patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                         contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool",f"p-{side}010","--wheels-lifted","--output",directory]):
                        if successful:
                            self.assertEqual(pwm.main(),1 if outcome=="bad-tracking" else 0)
                        else:
                            with self.assertRaises((RuntimeError,TimeoutError,KeyboardInterrupt)):pwm.main()
                        files=list(Path(directory).glob("*.csv"))
                        self.assertEqual(len(files),1 if supported else 0)
                        if files:
                            with files[0].open() as source:rows=list(csv.DictReader(source))
                            self.assertTrue(rows)
                            if successful:
                                self.assertEqual(rows[-1]["event"],"STOP")
                                self.assertTrue(all(r["side"]==side for r in rows))
                                if side=="right":self.assertLess(min(int(r["encoder"]) for r in rows),0)
                                self.assertEqual({r["control_stage"] for r in rows},{"START","FEEDBACK"})
                                caps={"START":"50","FEEDBACK":"50"} if side=="left" else {"START":"60","FEEDBACK":"45"}
                                for row in rows:
                                    self.assertEqual(row["min_pwm"],"35" if side=="left" else "40")
                                    self.assertEqual(row["max_pwm"],caps[row["control_stage"]])
                                    self.assertEqual(row["kv"],"0")
                            else:
                                self.assertEqual(rows[-1]["event"],"ERROR")
                                self.assertEqual(rows[-1]["time_s"],"")
                                self.assertEqual(rows[-1]["esp_ms"],"")
                                self.assertTrue(rows[-1]["received_host_s"])
                            if outcome=="startup-fault":
                                samples=[r for r in rows if r["event"]=="sample"]
                                self.assertTrue(any(r["time_s"]=="0.201" and r["fault"]=="NONE" for r in samples))
                                self.assertEqual(samples[-1]["time_s"],"0.25")
                                self.assertEqual(samples[-1]["fault"],"PROFILE_NOT_STARTED")
                                frame=samples[-1]["profile_frame"].split(",")
                                self.assertEqual(frame[2:5],["FAULT","START","250"])
                                self.assertEqual(frame[13],"PROFILE_NOT_STARTED")
                    commands=[args for name,args in link.calls if name=="BENCH"]
                    self.assertEqual(commands,[("L" if side=="left" else "R",50 if side=="left" else 60,3000,"LEFT_P_ONLY010" if side=="left" else "RIGHT_P_ONLY_START60_010")] if supported else [])
                    self.assertFalse(any(name in ("CFG","VEL") for name,args in link.calls))
                    self.assertTrue(link.stopped)

    def test_right_bad_sign_or_cap_rejected_before_arm(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        for outcome in ("wrong-sign","cap-low"):
            clock=Clock();enc=uart.EncoderLog();link=TrialLink(clock,enc,outcome)
            transport=Mock();transport.Serial.return_value=Port()
            with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                 patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                 patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                 patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                 contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","p-right010","--wheels-lifted","--output",directory]):
                with self.assertRaisesRegex(RuntimeError,"sign|cap"):pwm.main()
                self.assertEqual(list(Path(directory).glob("*.csv")),[])
            self.assertFalse(any(name=="BENCH" or (name=="ESTOP" and args==(0,)) for name,args in link.calls))


if __name__=="__main__":unittest.main()
