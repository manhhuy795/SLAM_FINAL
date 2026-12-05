"""Production UART/STOP verification against delayed and failed GET replies."""
import heapq
import unittest
from unittest.mock import patch
from test_encoder_startup import Clock, Port, uart


class StartupPort(Port):
    def __init__(self,clock,case):
        super().__init__(clock);self.case=case;self.tel_requests=0
    def write(self,data):
        result=super().write(data)
        fields=data.decode().strip().split(",")
        if fields[0]!="GET":return result
        name=fields[2] if len(fields)>2 else "STAT"
        seq=fields[1]
        if name=="TEL":self.tel_requests+=1
        updated=[]
        for when,packet in self.pending:
            frame=packet.decode().strip().split(",")
            if frame[1]!=seq:updated.append((when,packet));continue
            if name=="TEL":
                frame[11]="STARTUP_ESTOP"
                if self.case=="lost":continue
                if self.tel_requests==1:
                    if self.case=="slow":when=self.clock.now+.2
                    if self.case=="late":when=self.clock.now+.4
                if self.case=="malformed":frame=frame[:4]
            if name=="DIAG":
                frame[7]="STARTUP_ESTOP"
                if self.case=="not-ready":frame[8:10]=["0","0"]
                if self.case=="stop-failed":frame[8:10]=["1","2"]
                if self.case=="nack":frame=["NACK",seq,"GET_SELECTOR"]
            if name=="CPR" and self.case=="cpr-mismatch":frame[2:]=["895.00","899.95"]
            if name=="STAT" and self.case=="cpr-legacy":frame[2]="937.0"
            updated.append((when,(",".join(frame)+"\n").encode()))
        self.pending=updated;heapq.heapify(self.pending)
        return result


class StopPreflightTest(unittest.TestCase):
    def fixture(self,case):
        clock=Clock();port=StartupPort(clock,case);enc=uart.EncoderLog()
        link=uart.UART(port,observer=enc.observe);link.encoder=enc
        return clock,port,enc,link

    def test_startup_estop_and_slow_or_late_get_succeed_without_arming(self):
        for case in ("normal","slow","late"):
            with self.subTest(case=case):
                clock,port,enc,link=self.fixture(case)
                with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
                    uart.preflight(link,enc)
                self.assertEqual(link.stop_result["fault"],"STARTUP_ESTOP")
                self.assertTrue(link.stop_result["driver_ack"] and link.stop_result["mechanical"])
                self.assertTrue(enc.initialized)
                self.assertEqual([r for r in port.writes if r[0]!="GET"],[["ESTOP","700001","1"]])
                seqs=[r[1] for r in port.writes if r[0]=="GET"]
                self.assertEqual(len(seqs),len(set(seqs)))

    def test_missing_tel_is_bounded_and_fail_closed(self):
        clock,port,enc,link=self.fixture("lost")
        with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
            with self.assertRaisesRegex(TimeoutError,"No TEL response"):uart.verify_stop(link)
        self.assertEqual(port.tel_requests,2)
        self.assertLess(clock.now-10,.7)
        self.assertFalse(link.stop_result["driver_ack"] or link.stop_result["mechanical"])

    def test_legacy_or_swapped_cpr_blocks_motor_preflight(self):
        for case in ("cpr-mismatch","cpr-legacy"):
            with self.subTest(case=case):
                clock,port,enc,link=self.fixture(case)
                with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
                    with self.assertRaisesRegex(RuntimeError,"CPR|geometry"):
                        uart.preflight(link,enc)
                self.assertEqual([r for r in port.writes if r[0]!="GET"],[["ESTOP","700001","1"]])

    def test_not_ready_and_failed_stop_ack_are_not_retried_or_bypassed(self):
        for case in ("not-ready","stop-failed","nack","malformed"):
            with self.subTest(case=case):
                clock,port,enc,link=self.fixture(case)
                with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
                    with self.assertRaises(RuntimeError):uart.verify_stop(link)
                self.assertFalse(link.stop_result["driver_ack"] or link.stop_result["mechanical"])
                self.assertLessEqual(sum(r[0]=="GET" and r[2]=="DIAG" for r in port.writes),1)
                self.assertEqual(sum(r[0]=="ESTOP" for r in port.writes),1)

    def test_retry_cannot_extend_overall_stop_budget(self):
        clock,port,enc,link=self.fixture("late")
        with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep):
            with self.assertRaises(TimeoutError):uart.verify_stop(link,timeout=.1)
        self.assertLess(clock.now-10,.15)
        self.assertFalse(link.stop_result["mechanical"])


if __name__=="__main__":unittest.main()
