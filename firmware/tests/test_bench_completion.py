"""Independent BENCH/TEL snapshots across the finite-run completion boundary."""
import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from test_calibration import Clock, Link, uart, pwm


class CompletionLink(Link):
    def __init__(self, clock, enc, outcome):
        super().__init__(clock,enc)
        self.outcome=outcome
        self.transition=False
        self.confirmations=0

    def query(self,name,timeout=2):
        active=self.mode=="bench"
        age=0 if self.started is None else self.clock.now-self.started
        if name=="BENCH" and active and not self.transition and age>=(.20 if self.outcome=="early" else .65):
            stamp=259 if self.outcome=="early" else 759
            self.clock.now=self.started+(stamp-10)/1000
            row=super().query(name,timeout)
            self.transition=True
            self.counts[self.side]=410 if self.side==0 else -410
            row[2]="ACTIVE";row[6]=str(stamp);row[7]="410"
            row[8:11]=["0.11772","0.17947","12.126"]
            row[11:13]=["0","NONE"]
            self.active_snapshot=row.copy()
            return row
        if self.transition and active:
            if name=="TEL": self.clock.now=max(self.clock.now,self.started+(.300 if self.outcome=="early" else .800))
            if name=="BENCH":
                self.confirmations+=1
                if self.outcome=="timeout": raise TimeoutError("BENCH confirmation UART timeout")
        row=super().query(name,timeout)
        if not self.transition: return row
        if name=="TEL":
            row[10]="1"
            if active and self.outcome=="encoder-loss":self.enc.received=self.clock.now-.3
        if name=="DIAG" and self.outcome=="stop-fail": row[9]="2"
        if name=="BENCH" and active:
            row[2]="DONE";row[6]="800";row[7]="440";row[11]="1"
            if self.outcome=="early":row[2]="ABORTED";row[6]="300"
            if self.outcome=="early-done":row[6]="799"
            if self.outcome=="late-done":row[6]="2000"
            if self.outcome=="fault":row[2]="FAULT";row[12]="BENCH_SPEED_OR_DIRECTION"
            if self.outcome=="unconfirmed":row[2]="ACTIVE";row[6]="759";row[11]="0"
        return row


class BenchCompletionTest(unittest.TestCase):
    def test_completion_race_and_failures(self):
        class Port:
            def __enter__(self):return self
            def __exit__(self,*args):pass
        cases=(("done",None),("early","without confirmed DONE"),("early-done","STOP unconfirmed"),
               ("late-done","STOP unconfirmed"),("fault","BENCH_SPEED_OR_DIRECTION"),
               ("timeout","UART timeout"),("stop-fail","Driver STOP ACK failed"),
               ("unconfirmed","without confirmed DONE"),("encoder-loss","Missing/stale ENC"))
        for side in ("left","right"):
            for outcome,message in cases:
                with self.subTest(side=side,outcome=outcome):
                    clock=Clock();enc=uart.EncoderLog();link=CompletionLink(clock,enc,outcome)
                    transport=Mock();transport.Serial.return_value=Port()
                    with tempfile.TemporaryDirectory() as directory,patch.object(pwm,"serial",transport), \
                         patch.object(pwm,"UART",return_value=link),patch.object(pwm,"EncoderLog",return_value=enc), \
                         patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                         patch.object(pwm.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                         contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","bench", \
                         "--side",side,"--pwm","45","--repeats","1","--wheels-lifted","--output",directory]):
                        if message:
                            with self.assertRaisesRegex((RuntimeError,TimeoutError),message):pwm.main()
                        else:self.assertEqual(pwm.main(),0)
                    self.assertEqual(link.active_snapshot[6],"259" if outcome=="early" else "759")
                    self.assertEqual(link.active_snapshot[2],"ACTIVE")
                    self.assertLessEqual(link.confirmations,1)
                    self.assertEqual(sum(name=="BENCH" for name,args in link.calls),1)
                    self.assertTrue(link.stopped)


if __name__=="__main__":unittest.main()
