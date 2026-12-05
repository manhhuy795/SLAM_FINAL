"""Manual ACK via real UART parser with ENC interleaving; no physical UART."""
import contextlib
import heapq
import io
import sys
import unittest
from unittest.mock import Mock, patch
from test_encoder_startup import Clock, Port, uart, tool


class AckPort(Port):
    def __init__(self,clock,case):
        super().__init__(clock);self.case=case
        self.fault=("RIGHT_OVERSPEED" if case=="other-fault" else
                    "CMD_TIMEOUT_500MS" if case=="cmd-timeout" else
                    case if case in ("LEFT_WHEEL_STALL","RIGHT_WHEEL_STALL") else "PROFILE_NOT_STARTED")
    def write(self,data):
        result=super().write(data)
        fields=data.decode().strip().split(",")
        if fields[0]=="FAULT_ACK":
            if self.case=="timeout":return result
            reply=f"NACK,{fields[1]},FAULT_ACK_ENCODER_MOVING" if self.case=="moving" else f"ACK,{fields[1]},FAULT_ACK,{fields[2]},ESTOP_1"
            if self.case=="bad-reply":reply=reply.replace("ESTOP_1","ESTOP_0")
            if self.case not in ("moving","bad-reply"):self.fault="NONE"
            heapq.heappush(self.pending,(self.clock.now+.25,(reply+"\n").encode()))
        if fields[0]=="GET":
            updated=[]
            for when,packet in self.pending:
                frame=packet.decode().strip().split(",")
                if frame[1]==fields[1]:
                    if frame[0]=="TEL":frame[11]=self.fault
                    if frame[0]=="DIAG":frame[7]=self.fault
                updated.append((when,(",".join(frame)+"\n").encode()))
            self.pending=updated;heapq.heapify(self.pending)
        return result


class FaultAckTest(unittest.TestCase):
    def test_manual_ack_and_failures_never_arm_or_retry(self):
        recoverable=("pass","cmd-timeout","LEFT_WHEEL_STALL","RIGHT_WHEEL_STALL")
        for case in (*recoverable,"other-fault","moving","timeout","bad-reply"):
            with self.subTest(case=case):
                clock=Clock();port=AckPort(clock,case);enc=uart.EncoderLog()
                link=uart.UART(port,observer=enc.observe);link.encoder=enc
                with patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                     contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):
                    if case in recoverable:
                        self.assertEqual(tool.acknowledge_fault(link,enc),0)
                        self.assertEqual(port.fault,"NONE");self.assertTrue(port.stopped)
                        self.assertTrue(link.stop_result["driver_ack"] and link.stop_result["mechanical"])
                        with self.assertRaisesRegex(RuntimeError,"got NONE"):tool.acknowledge_fault(link,enc)
                    else:
                        with self.assertRaises((RuntimeError,TimeoutError)):tool.acknowledge_fault(link,enc)
                acks=[f for f in port.writes if f[0]=="FAULT_ACK"]
                self.assertEqual(len(acks),0 if case=="other-fault" else 1)
                self.assertTrue(enc.samples>=3)
                self.assertTrue(all(f[0] in ("GET","ESTOP","FAULT_ACK") for f in port.writes))
                self.assertTrue(all(f[2]=="1" for f in port.writes if f[0]=="ESTOP"))

    def test_cli_requires_explicit_hardware_check_before_opening_uart(self):
        transport=Mock()
        with patch.object(tool,"serial",transport),patch.object(sys,"argv",["tool","ack-fault"]), \
             contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):tool.main()
        transport.Serial.assert_not_called()


if __name__=="__main__":unittest.main()
