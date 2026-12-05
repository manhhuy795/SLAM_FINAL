"""Fixed profile CLI and conservative HOLD assessment; simulated UART/clock only."""
import contextlib
import csv
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
from test_calibration import Clock, Link, uart, pwm


class ProfileLink(Link):
    def __init__(self,clock,enc,outcome):
        super().__init__(clock,enc);self.outcome=outcome
    def send(self,name,*args):
        if name=="BENCH":self.selected_hold={"START_STOP_REF":0,"START_HOLD35":35,"START_HOLD40":40,"START_HOLD":45}[args[-1]]
        return super().send(name,*args)
    def query(self,name,timeout=2):
        if name=="BENCH_PROFILE":
            if self.outcome=="timeout":raise TimeoutError("profile UART lost")
            super().query("BENCH",timeout)
            stamp=int((self.clock.now-self.started)*1000)//50*50
            stamp=min(stamp,650)
            phase="START" if stamp<=100 else ("STOP_REF" if self.selected_hold==0 else "HOLD")
            state="DONE" if stamp==650 else "ACTIVE"
            raw=.06 if self.outcome=="powered" and 150<=stamp-100<=250 else .12
            if self.selected_hold==0 and stamp>100:raw=max(0,.12-(stamp-100)*.0003)
            fault="NONE"
            if self.outcome=="no-start" and stamp>=250:state="FAULT";fault="PROFILE_NOT_STARTED"
            if self.outcome=="hold-fail" and stamp>=150:state="FAULT";fault="PROFILE_HOLD_NO_PROGRESS"
            if self.outcome=="encoder-loss" and stamp>=150:self.enc.received=self.clock.now-1
            return ["BENCH_PROFILE","1",state,phase,str(stamp),str(stamp if phase=="START" else stamp-100),
                    "50" if phase=="START" else str((45 if self.selected_hold==40 else 40) if self.outcome=="wrong-hold" else self.selected_hold),str(stamp//50*14),"14","50" if stamp else "0",
                    str(raw),str(raw),"12.4",fault,"1" if state!="ACTIVE" else "0","0","100" if stamp>=100 else "0"]
        row=super().query(name,timeout)
        if name=="FW" and self.outcome!="old-fw":
            row.append("START_HOLD")
            if self.outcome!="old-45-fw":row.append("START_HOLD40")
            if self.outcome not in ("old-45-fw","old-40-fw"):row.append("START_HOLD35")
        if name=="FW" and self.outcome not in ("old-fw","old-45-fw","old-40-fw"):row.append("START_STOP_REF")
        if name=="DIAG" and self.started is not None and self.outcome=="stop-fail":row[9]="2"
        return row


class StartHoldTest(unittest.TestCase):
    def test_profile_files_verdict_and_cleanup(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        for hold_pwm in (35,40,45):
            for outcome in ("coast-ambiguous","powered","no-start","hold-fail","timeout","encoder-loss","stop-fail","wrong-hold","old-fw","old-45-fw","old-40-fw"):
                supported=outcome!="old-fw" and not (outcome=="old-45-fw" and hold_pwm!=45) and not (outcome=="old-40-fw" and hold_pwm==35)
                successful=supported and outcome in ("powered","coast-ambiguous","old-45-fw","old-40-fw")
                with self.subTest(outcome=outcome,hold=hold_pwm):
                    clock=Clock();enc=uart.EncoderLog();link=ProfileLink(clock,enc,outcome)
                    transport=Mock();transport.Serial.return_value=Port()
                    with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                         patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                         patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                         patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()) as log, \
                         contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","sustain","--wheels-lifted","--output",directory]+(["--hold-pwm",str(hold_pwm)] if hold_pwm!=45 else [])):
                        if successful:
                            self.assertEqual(pwm.main(),0 if outcome=="powered" else 2)
                            self.assertIn('"result": "PASS"' if outcome=="powered" else '"result": "INCONCLUSIVE"',log.getvalue())
                        else:
                            with self.assertRaises((RuntimeError,TimeoutError)):pwm.main()
                        files=list(Path(directory).glob("*.csv"))
                        self.assertEqual(len(files),2 if supported else 0)
                        for file in files:
                            with file.open() as source:rows=list(csv.DictReader(source))
                            self.assertTrue(rows)
                            if successful:
                                self.assertEqual(rows[-1]["event"],"STOP")
                                self.assertEqual(rows[-1]["mechanical_stop"],"1")
                                phase="START" if "_START_" in file.name else "HOLD"
                                self.assertTrue(all(r["phase"]==phase for r in rows))
                                self.assertTrue(all(int(r["pwm_command"])==(50 if phase=="START" else hold_pwm) for r in rows))
                                report=pwm.report_capture(rows)["profile"]
                                self.assertEqual(report["result"],"PASS" if phase=="HOLD" and outcome=="powered" else "INCONCLUSIVE")
                            else:self.assertEqual(rows[-1]["event"],"ERROR")
                    runs=[args for name,args in link.calls if name=="BENCH"]
                    self.assertEqual(runs,[("L",50,800,f"START_HOLD{hold_pwm}" if hold_pwm!=45 else "START_HOLD")] if supported else [])
                    self.assertTrue(link.stopped)
    def test_stop_reference_is_not_sustaining_pass(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        for outcome in ("coast-ambiguous","old-fw","stop-fail","timeout","encoder-loss"):
            clock=Clock();enc=uart.EncoderLog();link=ProfileLink(clock,enc,outcome)
            transport=Mock();transport.Serial.return_value=Port()
            with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                 patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                 patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                 patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()) as log, \
                 contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","stop-reference","--wheels-lifted","--output",directory]):
                if outcome=="coast-ambiguous":
                    self.assertEqual(pwm.main(),2)
                    self.assertIn('"capture_result": "COMPLETE"',log.getvalue())
                    self.assertNotIn('"result": "PASS"',log.getvalue())
                else:
                    with self.assertRaises((RuntimeError,TimeoutError)):pwm.main()
                files=list(Path(directory).glob("*.csv"))
                self.assertEqual(len(files),0 if outcome=="old-fw" else 2)
                if outcome=="coast-ambiguous":
                    file=next(f for f in files if "_STOP_REF_" in f.name)
                    with file.open() as source:rows=list(csv.DictReader(source))
                    self.assertTrue(any(float(r["raw_mps"])==0 for r in rows))
                    self.assertTrue(all(r["pwm_command"]=="0" for r in rows))
                    self.assertEqual(rows[-1]["event"],"STOP")
                    self.assertEqual(pwm.report_capture(rows)["profile"]["result"],"INCONCLUSIVE")
            runs=[args for name,args in link.calls if name=="BENCH"]
            self.assertEqual(runs,[] if outcome=="old-fw" else [("L",50,800,"START_STOP_REF")])
            self.assertTrue(link.stopped)

    def test_stop_event_is_summary_of_last_sample(self):
        output=io.StringIO();writer=pwm.EvidenceWriter(csv.writer(output))
        sample=[0.1,"START",100,100,50,12,6,50,.12,.10,12.4,"ACTIVE","NONE","0","0",0]
        writer.writerow(sample);writer.confirm()
        rows=list(csv.reader(io.StringIO(output.getvalue())))
        self.assertEqual(rows[0][:-4],rows[1][:-4])
        self.assertEqual(rows[1][-4:],["STOP","1","1","1"])
        self.assertEqual(rows[1][1],"START") # Historical phase label, not a phase-boundary STOP.

    def test_hold_insufficient_or_decelerating_not_pass(self):
        self.assertEqual(pwm.assess_hold([])["result"],"INCONCLUSIVE")
        rows=[dict(phase="HOLD",phase_ms=i,fault="NONE",raw_mps=.2-i*.0002) for i in range(50,551,50)]
        self.assertEqual(pwm.assess_hold(rows)["result"],"INCONCLUSIVE")
        rows[-1]["raw_mps"]=0
        self.assertEqual(pwm.assess_hold(rows)["result"],"FAIL")
        rising=[dict(phase="HOLD",phase_ms=i,fault="NONE",raw_mps=.11333+(i-50)/500*(.22229-.11333)) for i in range(50,551,50)]
        self.assertEqual(pwm.assess_hold(rising)["result"],"INCONCLUSIVE")


if __name__=="__main__":unittest.main()
