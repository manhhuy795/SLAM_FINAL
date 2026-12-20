"""Read-only trace CLI over the production UART parser; no device access."""
import contextlib
import csv
import heapq
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
from test_encoder_startup import Clock, Port, uart, tool


class TracePort(Port):
    def __init__(self,clock,case):
        super().__init__(clock);self.case=case
    def write(self,data):
        f=data.decode().strip().split(",")
        if f[0]!="GET" or f[2] not in ("BUILD","START_TRACE","ENC_R_DIAG","ENC_L_AB","ENC_R_AB","TRIM38_DIAG","VEL_TRACE"):
            return super().write(data)
        self.writes.append(f);seq=f[1]
        if f[2]=="BUILD":reply=f"BUILD,{seq},START_TRACE_V1,Nov 17 2026,12:00:00,123"
        elif f[2]=="ENC_R_DIAG":reply=f"ENC_R_DIAG,{seq},5,5,10,0,0,-10,1000"
        elif f[2] in ("ENC_L_AB","ENC_R_AB"):
            matrix="".join(f"{i:08x}" for i in range(16))
            pcnt="259,0" if f[2]=="ENC_R_AB" else "0,-8"
            if self.case=="malformed":matrix="X"+matrix[1:]
            reply=f"{f[2]},{seq},60,60,60,30,30,-8,1000,1,{pcnt},{matrix}"
        elif f[2]=="TRIM38_DIAG":reply=f"TRIM38_DIAG,{seq},22,15,0,0,50,1,160,160,1851,1852,0,1908,1909,0,1909,1910,0"
        elif self.case=="busy":reply=f"NACK,{seq},TRACE_REQUIRES_STOP"
        elif f[2]=="VEL_TRACE":
            reply=(f"VEL_TRACE,{seq},META,1,22,1,1" if len(f)==3 else
                   f"VEL_TRACE,{seq},ROW,{23 if self.case=='malformed' else 22},0,1000,"
                   ".08,.12,.08,0,0,0,1,ENTER_RAW,0,.08,.06,.06,42,-42,0,0,PI,.1")
        elif self.case in ("LEFT_VEL_TRIAL","RIGHT_VEL_TRIAL"):
            profile=self.case
            channel,mode,pwm,count=("A",106,60,11) if profile=="LEFT_VEL_TRIAL" else ("B",109,-60,-11)
            events=(f"1002,2,{channel},{mode},{pwm},160,0,0,0,0,DRIVE,NONE,1005,0,0.00000,0.00000",
                    f"1050,50,-,0,60,0,-1,1050,{count},11,SAMPLE,NONE,0,50,0.04992,0.01664")
            if len(f)==3:reply=f"START_TRACE,{seq},META,2,22,{profile},2,0,1,1000"
            else:
                index=int(f[3])
                reply=f"START_TRACE,{seq},ROW,{index},{index},22,{profile},{events[index]}"
        elif len(f)==3:reply=f"START_TRACE,{seq},META,1,22,P_ONLY,1,0,1"
        elif self.case=="timeout":return len(data)
        else:
            reply=f"START_TRACE,{seq},ROW,0,0,22,P_ONLY,1000,0,B,109,-45,160,0,1001,-554,0,DRIVE,NONE"
            if self.case=="malformed":reply=reply.replace(",22,P_ONLY,",",23,P_ONLY,")
        heapq.heappush(self.pending,(self.clock.now+.06,(reply+"\n").encode()))
        return len(data)


class StartTraceTest(unittest.TestCase):
    def test_vel_start_trace_checks_profile_and_run_without_writes(self):
        for profile in ("LEFT_VEL_TRIAL","RIGHT_VEL_TRIAL"):
            for expected,run in ((profile,"22"),(profile,"23"),("LEFT_VEL_TRIAL" if profile.startswith("RIGHT")
                                                              else "RIGHT_VEL_TRIAL","22")):
                with self.subTest(profile=profile,expected=expected,run=run):
                    clock=Clock();port=TracePort(clock,profile);transport=Mock();transport.Serial.return_value=port
                    output=io.StringIO()
                    args=["tool","start-trace","--profile",expected,"--run-id",run]
                    with patch.object(tool,"serial",transport),patch.object(tool.signal,"signal"), \
                         patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                         patch.object(sys,"argv",args),contextlib.redirect_stdout(output):
                        if expected==profile and run=="22":
                            self.assertEqual(tool.main(),0)
                            self.assertIn(f",META,2,22,{profile},2,0,1,1000",output.getvalue())
                            self.assertIn(",DRIVE,NONE,1005,0,0.00000,0.00000",output.getvalue())
                            self.assertIn(",SAMPLE,NONE,0,50,0.04992,0.01664",output.getvalue())
                        else:
                            with self.assertRaisesRegex(RuntimeError,"does not match the selected trial"):tool.main()
                            self.assertFalse(any(len(f)==4 for f in port.writes))
                    self.assertTrue(all(f[0]=="GET" for f in port.writes))

    def test_encoder_edges_compares_totals_without_using_net_ticks(self):
        tel=["TEL","1","0","0","0","0","0","0","0","0","1","STARTUP_ESTOP","12.4","0","1000","0","0"]
        for edge,mode in (("both","BOTH"),("rising","RISE"),("falling","FALL")):
            with self.subTest(edge=edge),tempfile.TemporaryDirectory() as directory:
                link=Mock()
                snapshot=list(map(str,["ENC_CAPTURE",92,"META",1,81,"DONE","R",100,100000,0,0,0,0,0,
                                       0,-399,0,-341,0,0,0]))
                idle=snapshot[:];idle[4:7]=["0","IDLE","-"]
                error_b=259 if edge=="falling" else 0
                totals=list(map(str,["ENC_EDGE_COUNTS",93,1,81,mode,407,384,441,139,211,420,390,0,error_b]))
                supported=list(map(str,["ENC_EDGE_COUNTS",91,1,0,"NONE",0,0,0,0,0,0,0,0,0]))
                link.query.side_effect=[tel,idle,supported,snapshot,totals,snapshot]
                link.send.return_value="81"
                link.wait_reply.return_value=["ENC_CAPTURE","81","ACK"]
                clock=Clock();output=io.StringIO()
                with (patch.object(tool.time,"monotonic",clock.monotonic),contextlib.redirect_stdout(output),
                      contextlib.redirect_stderr(io.StringIO())):
                    self.assertEqual(tool.encoder_edge_session(link,100,edge,directory),int(bool(error_b)))
                link.send.assert_called_once_with("ENC_CAPTURE","COUNT","R",100,mode)
                report=json.loads(output.getvalue())
                self.assertEqual((report["isr_delta"],report["quadrature_delta"]),(-399,-341))
                self.assertEqual((report["gpio4_edges"],report["gpio5_edges"]),(420,None if error_b else 390))
                self.assertEqual((report["irq_minus_gpio4_edges"],report["irq_minus_gpio5_edges"]),
                                 (-13,-6) if edge=="both" else (None,None))
                with Path(report["csv"]).open(newline="") as f:
                    self.assertEqual(list(csv.DictReader(f))[0]["invalid"],"139")
        link=Mock()
        link.query.side_effect=[tel,idle,tool.Rejected("NACK,91,GET_SELECTOR")]
        with tempfile.TemporaryDirectory() as directory, self.assertRaises(tool.Rejected):
            tool.encoder_edge_session(link,100,"both",directory)
        link.send.assert_not_called()

    def test_encoder_capture_reorders_wrapping_edges_and_keeps_ties(self):
        for state, events, dropped in (
            ("DONE",[(4,1,1),(2**32-1,0,1),(7,0,0),(9,1,0)],0),
            ("OVERFLOW",[(10,1,1),(10,0,1),(20,1,0),(20,0,0)],2),
        ):
            with self.subTest(state=state),tempfile.TemporaryDirectory() as directory:
                link=Mock()
                tel=["TEL","1","0","0","0","0","0","0","0","0","1","STARTUP_ESTOP","12.4","0","1000","0","0"]
                summary=list(map(str,["ENC_CAPTURE",92,"META",1,81,state,"R",100,100000,80000000,0,0,
                                      len(events),dropped,10,10,12,16,0,0,0]))
                idle=summary[:];idle[4:7]=["0","IDLE","-"]
                link.query.side_effect=[tel,idle,summary,summary]
                link.send.side_effect=["81","93"]
                block=list(map(str,["ENC_CAPTURE",93,"ROW",81,0,*(v for event in events for v in event)]))
                link.wait_reply.side_effect=[["ENC_CAPTURE","81","ACK"],block]
                clock=Clock();output=io.StringIO()
                with (patch.object(tool.time,"monotonic",clock.monotonic),patch.object(tool.time,"sleep",clock.sleep),
                      contextlib.redirect_stdout(output),contextlib.redirect_stderr(io.StringIO())):
                    self.assertEqual(tool.encoder_capture_session(link,"right",100,directory),int(state!="DONE"))
                report=json.loads(output.getvalue())
                self.assertEqual(report["software_dropped"],dropped)
                self.assertEqual(report["hardware_lost_edges"],"UNKNOWN")
                self.assertEqual((report["isr_delta"],report["pcnt_delta"]),(0,4))
                self.assertEqual([call.args for call in link.send.call_args_list],
                                 [("ENC_CAPTURE","START","R",100),("GET","ENC_CAPTURE",0)])
                with Path(report["csv"]).open(newline="") as f:
                    rows=list(csv.DictReader(f))
                if state=="DONE":
                    self.assertEqual([row["ab_after"] for row in rows],["10","11","01","00"])
                    self.assertEqual(report["reconstructed_ticks"],4)
                    self.assertEqual(rows[0]["timestamp_ticks"],str(2**32-1))
                else:
                    self.assertEqual([r["transition"] for r in rows],["two-bit","two-bit"])
                    self.assertEqual(report["min_ab_edge_gap_us"],0)
                    self.assertEqual(report["reconstructed_ticks"],0)

    def test_encoder_capture_refuses_moving_telemetry_before_start(self):
        link=Mock()
        link.query.return_value=["TEL","1",".05","0","0","0","0","0","0","0","0","NONE","12","0","1000","0","0"]
        with tempfile.TemporaryDirectory() as directory, self.assertRaisesRegex(RuntimeError,"E-stop ON"):
            tool.encoder_capture_session(link,"left",100,directory)
        link.send.assert_not_called()

    def test_encoder_matrix_is_readonly_and_reports_pcnt_errors(self):
        for side,case in (("left","pass"),("right","pass"),("right","malformed")):
            with self.subTest(side=side,case=case):
                clock=Clock();port=TracePort(clock,case);transport=Mock();transport.Serial.return_value=port
                output=io.StringIO()
                with (patch.object(tool,"serial",transport),patch.object(tool.signal,"signal"),
                      patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep),
                      patch.object(sys,"argv",["tool",f"encoder-{side}","--matrix"]),contextlib.redirect_stdout(output)):
                    if case=="pass":self.assertEqual(tool.main(),0)
                    else:
                        with self.assertRaisesRegex(RuntimeError,"Malformed ENC_R_AB"):tool.main()
                self.assertEqual([(f[0],f[2]) for f in port.writes],[("GET","TEL"),("GET",f"ENC_{side[0].upper()}_AB")])
                if case=="pass":
                    result=json.loads(output.getvalue())
                    self.assertEqual(result["transitions"],[[0,1,2,3],[4,5,6,7],[8,9,10,11],[12,13,14,15]])
                    self.assertEqual((result["ab"],result["isr_ticks"]),("01",-8))
                    self.assertEqual((result["pcnt_error"],result["pcnt_ticks"]),(0,-8) if side=="left" else (259,None))

    def test_readonly_cli_success_nack_timeout_and_bad_run(self):
        for command,case in (("start-trace","pass"),("start-trace","busy"),
                             ("start-trace","timeout"),("start-trace","malformed"),("encoder-right","pass"),
                             ("trim38-diag","pass"),("vel-trace","pass"),("vel-trace","malformed")):
            with self.subTest(command=command,case=case):
                clock=Clock();port=TracePort(clock,case);transport=Mock();transport.Serial.return_value=port
                output=io.StringIO()
                with patch.object(tool,"serial",transport),patch.object(tool.signal,"signal"), \
                     patch.object(uart.time,"monotonic",clock.monotonic),patch.object(uart.time,"sleep",clock.sleep), \
                     patch.object(sys,"argv",["tool",command]),contextlib.redirect_stdout(output):
                    if case=="pass":self.assertEqual(tool.main(),0)
                    else:
                        with self.assertRaises((RuntimeError,TimeoutError)):tool.main()
                self.assertTrue(port.writes)
                self.assertTrue(all(f[0]=="GET" for f in port.writes))
                if command=="start-trace" and case=="pass":
                    self.assertIn("START_TRACE_V1",output.getvalue())
                    self.assertIn(",109,-45,160,0,1001,-554,0,DRIVE,NONE",output.getvalue())
                if command=="trim38-diag":
                    self.assertIn('"b_success": 15',output.getvalue())
                    self.assertIn('"final_b_ack_esp_ms": 1852',output.getvalue())
                if command=="vel-trace" and case=="pass":
                    self.assertIn("left_requested_pwm,left_acked_mke_pwm",output.getvalue())
                    self.assertIn("ENTER_RAW,0,.08,.06,.06,42,-42,0,0,PI,.1",output.getvalue())


if __name__=="__main__":unittest.main()
