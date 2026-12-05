"""Real UART reader against a deterministic 20Hz serial simulator; no device access."""
import contextlib
import heapq
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import motor_uart as uart
import motor_calibrate as tool


class Clock:
    now = 10.0
    def monotonic(self): return self.now
    def sleep(self, seconds): self.now += seconds


class Port:
    def __init__(self, clock, first=.05, drop=False):
        self.clock=clock; self.next_enc=clock.now+first if first is not None else float("inf")
        self.drop=drop; self.pending=[]; self.seq=1928; self.ticks=0
        self.started=None; self.stopped=True; self.writes=[]
    def __enter__(self): return self
    def __exit__(self,*args): pass
    def flush(self): pass
    def write(self, data):
        fields=data.decode().strip().split(","); self.writes.append(fields)
        command,seq=fields[:2]
        if command=="ESTOP": self.stopped=fields[2]=="1"
        if command=="BENCH": self.started=self.clock.now; self.stopped=False
        if command!="GET": return len(data)
        name=fields[2] if len(fields)>2 else "STAT"
        elapsed=int((self.clock.now-self.started)*1000) if self.started is not None else 0
        if elapsed>=800: self.stopped=True
        if name=="TEL": body=f"0,0,0,0,0,0,0,0,{int(self.stopped)},NONE,12.4,0,100,0,0"
        elif name=="DIAG": body=f"0,NONE,{int(self.stopped)},0,{int(not self.stopped)},NONE,1,0,0,0"
        elif name=="FW": body="V2_1_BENCH,1,2000,PWM210"
        elif name=="VIN": body="12.4,1,0"
        elif name=="STAT": body="897.475,.065,.250,1,-1,1,1,1,-1,65,35,0,70,90,1,1,NONE"
        elif name=="CPR": body="899.95,895.00"
        elif name=="PID": body="65,35,0,70,100,200,65,35,0,70,90,200,100,600"
        elif name=="BENCH": body=f"{'DONE' if self.stopped else 'ACTIVE'},L,60,800,{min(elapsed,800)},{self.ticks},.06,.06,12.4,{int(self.stopped)},NONE"
        elif name=="BENCH_TRACE": body=f"L,60,{self.ticks},14,50,.06,.06,.06,.30,NONE,0,0,1,0"
        else: raise AssertionError(name)
        heapq.heappush(self.pending,(self.clock.now+.001,f"{name},{seq},{body}\n".encode()))
        return len(data)
    def readline(self):
        if self.drop and self.started is not None and self.next_enc>=self.started+.2:
            self.next_enc=float("inf")
        reply_time=self.pending[0][0] if self.pending else float("inf")
        when=min(reply_time,self.next_enc)
        if when>self.clock.now+.02:
            self.clock.sleep(.02); return b""
        self.clock.now=max(self.clock.now,when)
        if reply_time<=self.next_enc: return heapq.heappop(self.pending)[1]
        self.seq+=1
        if not self.stopped: self.ticks+=14
        stamp=98228+round((self.next_enc-10)*1000)
        self.next_enc+=.05
        return f"ENC,1771804780,{self.seq},{self.ticks},0,{stamp}\n".encode()


class EncoderStartupTest(unittest.TestCase):
    def test_20hz_fast_get_replies_wait_for_three_frames(self):
        clock=Clock();port=Port(clock);enc=uart.EncoderLog()
        link=uart.UART(port,observer=enc.observe);link.encoder=enc
        with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
            link.query("TEL");link.query("DIAG")
            self.assertIsNone(enc.latest) # Both replies precede the first 50ms ENC.
            uart.initialize_encoder(link)
            self.assertTrue(enc.initialized);self.assertGreaterEqual(enc.samples,3)
            self.assertGreaterEqual(clock.now,10.15)
            uart.preflight(link,enc)

    def test_delayed_first_frame_and_absent_stream(self):
        for first in (.4,None):
            clock=Clock();port=Port(clock,first);enc=uart.EncoderLog()
            link=uart.UART(port,observer=enc.observe);link.encoder=enc
            with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
                if first is None:
                    with self.assertRaisesRegex(RuntimeError,"ENC initialization timeout"):
                        uart.initialize_encoder(link)
                    self.assertFalse(enc.initialized)
                else: uart.initialize_encoder(link);self.assertTrue(enc.initialized)
            self.assertTrue(all(row[0]=="GET" for row in port.writes))

    def test_fragmented_enc_and_get_interleaving(self):
        port=Mock();port.write.side_effect=lambda raw:len(raw)
        port.readline.side_effect=[b"ENC,1771804780,1929,0,",b"",b"0,98228\n",
                                  b"ENC,1771804780,1930,0,0,98278\n",b"TEL,700001,ok\n"]
        enc=uart.EncoderLog();link=uart.UART(port,observer=enc.observe)
        self.assertEqual(link.query("TEL"),["TEL","700001","ok"])
        self.assertEqual(enc.samples,2);self.assertEqual(enc.latest[-1],98278)

    def test_timestamp_must_advance(self):
        enc=uart.EncoderLog();enc.observe("ENC,1,1,0,0,100".split(","))
        with self.assertRaisesRegex(RuntimeError,"timestamp"):
            enc.observe("ENC,1,2,0,0,100".split(","))

    def test_bench_20hz_and_loss_mid_run_still_stops(self):
        for drop in (False,True):
            clock=Clock();port=Port(clock,drop=drop);transport=Mock();transport.Serial.return_value=port
            with tempfile.TemporaryDirectory() as directory,patch.object(tool,"serial",transport), \
                 patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                 patch.object(tool.signal,"signal"),contextlib.redirect_stdout(io.StringIO()), \
                 contextlib.redirect_stderr(io.StringIO()),patch.object(sys,"argv",["tool","bench","--side","left","--pwm","60","--repeats","1","--wheels-lifted","--output",directory]):
                if drop:
                    with self.assertRaisesRegex(RuntimeError,"Missing/stale ENC stream"):tool.main()
                else:self.assertEqual(tool.main(),0)
            stops=[row for row in port.writes if row[0]=="ESTOP" and row[2]=="1"]
            self.assertGreaterEqual(len(stops),2);self.assertTrue(port.stopped)


if __name__=="__main__":unittest.main()
