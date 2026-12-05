"""Offline tests for the opt-in RIGHT_START60_HOLD45 host route."""
import contextlib
import csv
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
spec=importlib.util.spec_from_file_location('motor_calibrate',(ROOT/'tools/motor_calibrate.py'))
cal=importlib.util.module_from_spec(spec)
spec.loader.exec_module(cal)

class FakeWriter:
    def __init__(self): self.rows=[]
    def writerow(self,row): self.rows.append(row)

class FakeEnc:
    latest=(1,1,0,0,1)

class FakeLink:
    def __init__(self, bad_hold=False):
        self.sent=[];self.bad_hold=bad_hold;self.pos=0
        self.profiles=[
            ['ACTIVE','START',50,50,60,0,0,50,.0,.0,12.1,'NONE','0','0',0],
            ['ACTIVE','START',101,101,60,5,5,51,.021,.007,12.1,'NONE','0','0',0],
            ['ACTIVE','START',152,152,60,23,18,51,.077,.032,12.1,'NONE','0','0',0],
            ['ACTIVE','START',203,203,60,47,24,51,.103,.055,12.1,'NONE','0','0',0],
            ['ACTIVE','HOLD',253,50,44 if bad_hold else 45,55,8,50,.035,.04,12.1,'NONE','0','0',203],
            ['DONE','HOLD',753,550,45,140,8,50,.035,.035,12.1,'NONE','1','0',203],
        ]
    def send(self,*args): self.sent.append(args)
    def query(self,name,timeout=.15):
        assert name=='BENCH_PROFILE',name
        row=self.profiles[min(self.pos,len(self.profiles)-1)]
        self.pos+=1
        return ['BENCH_PROFILE','700001',*map(str,row)]

class RightStartHoldCliTest(unittest.TestCase):
    def test_single_right_profile_and_no_pid(self):
        link=FakeLink();outs={phase:(FakeWriter(),io.StringIO()) for phase in ('START','HOLD')}
        with patch.object(cal,'arm') as armed,patch.object(cal,'encoder_ready'),\
             patch.object(cal,'verify_stop',return_value=['']*11+['NONE']),\
             patch.object(cal.time,'sleep',return_value=None):
            result=cal.run_start_hold(link,FakeEnc(),outs,45,right=True)
        armed.assert_called_once_with(link)
        self.assertEqual(link.sent,[('BENCH','R',60,800,'RIGHT_START60_HOLD45')])
        self.assertEqual(result['result'],'INCONCLUSIVE')
        self.assertGreaterEqual(len(outs['HOLD'][0].rows),1)

    def test_bad_hold_pwm_rejected_without_false_pass(self):
        link=FakeLink(bad_hold=True)
        outs={phase:(FakeWriter(),io.StringIO()) for phase in ('START','HOLD')}
        with patch.object(cal,'arm'),patch.object(cal,'encoder_ready'),\
             patch.object(cal.time,'sleep',return_value=None):
            with self.assertRaisesRegex(RuntimeError,'PROFILE fault/mismatch'):
                cal.run_start_hold(link,FakeEnc(),outs,45,right=True)

    def test_hold39_sends_one_profile_and_requires_verified_stop(self):
        for stop_fault in ("NONE","MKE_STOP_I2C_ERROR"):
            link=FakeLink()
            for frame in link.profiles:
                if frame[1]=="HOLD":
                    frame[4]=39
            outs={phase:(FakeWriter(),io.StringIO()) for phase in ('START','HOLD')}
            with self.subTest(stop_fault=stop_fault),patch.object(cal,'arm'),\
                 patch.object(cal,'encoder_ready'),patch.object(cal.time,'sleep'),\
                 patch.object(cal,'verify_stop',return_value=['']*11+[stop_fault]) as stop:
                if stop_fault=="NONE":
                    result=cal.run_start_hold(link,FakeEnc(),outs,39,right=True)
                    self.assertEqual(result["result"],"INCONCLUSIVE")
                else:
                    with self.assertRaisesRegex(RuntimeError,"Profile STOP fault"):
                        cal.run_start_hold(link,FakeEnc(),outs,39,right=True)
            stop.assert_called_once_with(link)
            self.assertEqual(link.sent,[('BENCH','R',60,800,'RIGHT_START60_HOLD39')])

    def test_cap_missing_blocks_before_arm_or_files(self):
        link=object()
        pid=['PID','2',65,0,0,40,100,200,65,35,0,40,50,200,100,600]
        with patch.object(cal,'preflight',return_value=pid),\
             patch.object(cal,'arm') as arm,\
             patch.object(cal,'output_file') as output,\
             patch.object(cal,'cleanup_preserving'):
            with self.assertRaisesRegex(RuntimeError,'RIGHT cap below60'):
                cal.profile_session(link,FakeEnc(),'do-not-create',45,right=True)
        arm.assert_not_called();output.assert_not_called()

    def test_long_hold_uses_covered_samples_and_requires_encoder_stop(self):
        self.check_long_hold(39,"BENCH_PROFILE_LONG")

    def test_hold38_long_uses_covered_samples_and_requires_encoder_stop(self):
        self.check_long_hold(38,"BENCH_PROFILE_LONG38")

    def test_left_hold35_long_uses_covered_samples_and_requires_encoder_stop(self):
        self.check_long_hold(35,"BENCH_PROFILE_L35_LONG",right=False)

    def test_sysid_breakaway_finishes_without_entering_hold(self):
        link=FakeLink()
        link.query=lambda name,timeout: list(map(str,[name,3,"DONE","START",250,250,42,24,8,50,
                                            .0348,.03,12.1,"NONE",1,0,0,200,250,0,0]))
        outputs={"START":(FakeWriter(),io.StringIO())}
        with patch.object(cal,"arm"),patch.object(cal,"encoder_ready"),\
             patch.object(cal,"verify_stop",return_value=[""]*11+["NONE"]) as stop:
            result=cal.run_start_hold(link,FakeEnc(),outputs,42,long_hold=True,sysid="breakaway")
        self.assertEqual(link.sent,[("BENCH","L",42,250,"SYSID_START",42)])
        self.assertEqual(result["qualification_ms"],250)
        stop.assert_called_once_with(link)

    def test_pwm3839_metrics_exclude_post_timer_motion(self):
        link=FakeLink()
        frames=[["BENCH_PWM3839","3","ACTIVE","START",150,150,38,67,35,50,.15255,.0789,
            12.1,"NONE",0,0,150,100,150,0,0,.10,.0211,0,1,0,1,160]]
        for age in range(200,1651,50):
            done=age==1650
            speed=.28 if done else .12 if age==200 else .10
            frames.append(["BENCH_PWM3839","3","DONE" if done else "ACTIVE","HOLD",age,
                age-150,38 if age<350 or age>=600 else 39,age,23,50,speed,speed,
                12.1,"NONE",int(done),0,150,age-50,age,150,min(age+50,1640),
                .10,.10-speed,int(age>=350)+int(age>=600),age//50,50,1,160])
        def query(name,timeout=.15):
            self.assertEqual(name,"BENCH_PWM3839")
            return list(map(str,frames.pop(0)))
        link.query=query
        outs={phase:(FakeWriter(),io.StringIO()) for phase in ("START","HOLD")}
        with patch.object(cal,"arm"),patch.object(cal,"encoder_ready"),patch.object(cal.time,"sleep"),\
             patch.object(cal,"verify_stop",return_value=[""]*11+["NONE"]) as stop:
            result=cal.run_start_hold(link,FakeEnc(),outs,38,right=True,long_hold=True,pwm_control=True)
        stop.assert_called_once_with(link)
        self.assertEqual(link.sent,[("BENCH","R",60,1825,"RIGHT_PWM3839_CONTROL010")])
        self.assertEqual(result["result"],"FAIL")
        self.assertEqual(result["tracking_result"],"PASS")
        self.assertAlmostEqual(result["mean_error_pct"],0)
        self.assertAlmostEqual(result["start_overshoot_pct"],52.55)
        self.assertAlmostEqual(result["overshoot_pct"],20)
        self.assertAlmostEqual(result["settling_s"],.10)
        self.assertAlmostEqual(result["switching_hz"],2/1.4)
        self.assertEqual(result["stddev_mps"],0)
        self.assertEqual(result["peak_to_peak_mps"],0)

    def test_first_trim_fixed_hold_acceptance(self):
        for missing in (False,True):
            link=FakeLink()
            def frame(phase,age,pwm,raw,done=False):
                return ["BENCH_TRIM38_FIRST","3","DONE" if done else "ACTIVE",phase,age,
                    age if phase=="START" else age-150,pwm,age,23,50,raw,raw,
                    12.1,"NONE",int(done),0,150,age-50,age,150,min(age+50,1640),.10,.10-raw,0,0,0,1,160]
            frames=[frame("START",50,60,.04),frame("START",100,38,.08),frame("START",150,38,.12)]
            if missing:frames.pop(1)
            frames.extend(frame("HOLD",age,38,.10,age==1650) for age in range(200,1651,50))
            def query(name,timeout=.15):
                self.assertEqual(name,"BENCH_TRIM38_FIRST")
                return list(map(str,frames.pop(0)))
            link.query=query
            outs={phase:(FakeWriter(),io.StringIO()) for phase in ("START","HOLD")}
            with self.subTest(missing=missing),patch.object(cal,"arm"),patch.object(cal,"encoder_ready"),\
                 patch.object(cal.time,"sleep"),patch.object(cal,"verify_stop",return_value=[""]*11+["NONE"]) as stop:
                result=cal.run_start_hold(link,FakeEnc(),outs,38,right=True,long_hold=True,pwm_control=True,first_trim=True)
            stop.assert_called_once_with(link)
            self.assertEqual(link.sent,[("BENCH","R",60,1825,"RIGHT_START60_TRIM38_FIRST")])
            self.assertEqual(result["result"],"INCONCLUSIVE" if missing else "PASS")

    def test_left_first_trim_creates_separate_csv_and_requires_stop(self):
        for stop_ok in (True,False):
            link=FakeLink()
            selector="BENCH_L60_TRIM38_FIRST"

            def frame(phase,age,pwm,raw,done=False):
                return list(map(str,[selector,3,"DONE" if done else "ACTIVE",phase,age,
                    age if phase=="START" else age-150,pwm,age,23,50,raw,raw,
                    12.1,"NONE",int(done),0,150,age-50,age,150,min(age+50,1640),.10,.10-raw,0,age//50,50,1,160]))

            frames=[frame("START",50,60,.04),frame("START",100,38,.08),frame("START",150,38,.10)]
            frames.extend(frame("HOLD",age,38,.10,age==1650) for age in range(200,1651,50))

            def query(name,timeout=.15):
                self.assertEqual(name,selector)
                return frame("START",0,0,0) if not link.sent else frames.pop(0)

            link.query=query
            with self.subTest(stop_ok=stop_ok),tempfile.TemporaryDirectory() as directory,\
                 patch.object(cal,"preflight",return_value=["0"]*6+["100"]),patch.object(cal,"arm"),\
                 patch.object(cal,"encoder_ready"),patch.object(cal.time,"sleep"),\
                 patch.object(cal,"verify_stop",return_value=[""]*11+["NONE"],\
                              side_effect=None if stop_ok else RuntimeError("Unconfirmed STOP")),\
                 patch.object(cal,"cleanup_preserving"),contextlib.redirect_stdout(io.StringIO()) as report:
                if stop_ok:
                    self.assertEqual(cal.profile_session(link,FakeEnc(),directory,38,long_hold=True,
                                                        pwm_control=True,first_trim=True),0)
                    self.assertIn('"result": "PASS"',report.getvalue())
                else:
                    with self.assertRaisesRegex(RuntimeError,"Unconfirmed STOP"):
                        cal.profile_session(link,FakeEnc(),directory,38,long_hold=True,pwm_control=True,first_trim=True)
                self.assertEqual(link.sent,[("BENCH","L",60,1825,"LEFT_START60_TRIM38_FIRST")])
                paths=sorted(Path(directory).glob("left_start60_trim38_first_*"))
                self.assertEqual(len(paths),2)
                for phase,path in zip(("HOLD","START"),paths):
                    with path.open(newline="",encoding="utf-8") as capture:
                        rows=list(csv.DictReader(capture))
                    self.assertTrue(all(row["phase"]==phase for row in rows))
                    self.assertIn("a_acks",rows[0])
                    self.assertEqual(rows[-1]["event"],"STOP" if stop_ok else "ERROR")
                    if not stop_ok:
                        self.assertEqual(rows[-1]["elapsed_ms"],"")
                        self.assertTrue(rows[-1]["host_s"])
                        self.assertEqual(rows[-2]["event"],"sample")

    def test_left_first_trim_requires_its_get_frame_before_arm(self):
        link=FakeLink()
        with tempfile.TemporaryDirectory() as directory,\
             patch.object(cal,"preflight",return_value=["0"]*6+["100"]),\
             patch.object(link,"query",side_effect=cal.Rejected("GET_SELECTOR")) as query,\
             patch.object(cal,"arm") as arm,patch.object(cal,"cleanup_preserving"):
            with self.assertRaisesRegex(RuntimeError,"GET_SELECTOR"):
                cal.profile_session(link,FakeEnc(),directory,38,long_hold=True,pwm_control=True,first_trim=True)
            query.assert_called_once_with("BENCH_L60_TRIM38_FIRST",timeout=.15)
            arm.assert_not_called()
            self.assertFalse(link.sent or list(Path(directory).iterdir()))

    def check_long_hold(self,pwm,selector,right=True):
        outcomes=("stable","decelerating","coverage-gap","stop-unconfirmed")
        if not right:outcomes+=("missing-start",)
        for outcome in outcomes:
            link=FakeLink()
            frames=[]
            if not right and outcome!="missing-start":
                frames.append([selector,"3","ACTIVE","START",250,250,50,18,18,50,.08,.06,
                               12.1,"NONE",0,0,250,200,250,0,0])
            for age in range(300,1751,50):
                done=age==1750
                speed=.28 if done else .08 if outcome!="decelerating" else .16-.05*(age-300)/1000
                coverage_from=1101 if outcome=="coverage-gap" and age>=1150 else 250
                frames.append([selector,"3","DONE" if done else "ACTIVE","HOLD",age,
                    age-250,pwm,age,18,50,speed,speed,12.1,"NONE",int(done),0,250,
                    age-50,age,coverage_from,min(age+50,1725)])
            def query(name,timeout=.15):
                self.assertEqual(name,selector)
                return list(map(str,frames.pop(0)))
            link.query=query
            outs={phase:(FakeWriter(),io.StringIO()) for phase in ("START","HOLD")}
            stop=RuntimeError("Mechanical STOP not confirmed") if outcome=="stop-unconfirmed" else None
            with self.subTest(outcome=outcome),patch.object(cal,'arm'),patch.object(cal,'encoder_ready'),\
                 patch.object(cal.time,'sleep'),patch.object(cal,'verify_stop',side_effect=stop,
                    return_value=['']*11+['NONE']):
                if stop:
                    with self.assertRaisesRegex(RuntimeError,"Mechanical STOP"):
                        cal.run_start_hold(link,FakeEnc(),outs,pwm,right=right,long_hold=True)
                else:
                    result=cal.run_start_hold(link,FakeEnc(),outs,pwm,right=right,long_hold=True)
                    self.assertEqual(result["result"],"PASS" if outcome=="stable" else "INCONCLUSIVE")
                    if outcome=="stable":self.assertAlmostEqual(result["mean_mps"],.08)
            start=60 if right else 50
            self.assertEqual(link.sent,[("BENCH","R" if right else "L",start,1825,
                                         f"{'RIGHT' if right else 'LEFT'}_START{start}_HOLD{pwm}_LONG")])
            if not right and outcome!="missing-start":self.assertEqual(outs["START"][0].rows[0][4],50)

if __name__=='__main__': unittest.main()
