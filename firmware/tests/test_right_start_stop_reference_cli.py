"""Offline tests for opt-in RIGHT_START60_STOP_REF host route."""
import importlib.util
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
spec=importlib.util.spec_from_file_location('motor_calibrate',ROOT/'tools/motor_calibrate.py')
cal=importlib.util.module_from_spec(spec)
spec.loader.exec_module(cal)

class FakeWriter:
    def __init__(self):self.rows=[]
    def writerow(self,row):self.rows.append(row)
class FakeEnc:
    latest=(1,1,0,0,1)
class FakeLink:
    def __init__(self):
        self.sent=[];self.pos=0
        self.profiles=[
            ['ACTIVE','START',50,50,60,0,0,50,.0,.0,12.1,'NONE','0','0',0],
            ['ACTIVE','START',101,101,60,5,5,51,.021,.007,12.1,'NONE','0','0',0],
            ['ACTIVE','START',152,152,60,23,18,51,.077,.032,12.1,'NONE','0','0',0],
            ['ACTIVE','START',203,203,60,47,24,51,.103,.055,12.1,'NONE','0','0',0],
            ['ACTIVE','STOP_REF',253,50,0,48,1,50,.004,.015,12.1,'NONE','0','0',203],
            ['ACTIVE','STOP_REF',503,300,0,48,0,50,.0,.004,12.1,'NONE','0','0',203],
            ['DONE','STOP_REF',753,550,0,48,0,50,.0,.0,12.1,'NONE','1','0',203],
        ]
    def send(self,*args):self.sent.append(args)
    def query(self,name,timeout=.15):
        assert name=='BENCH_PROFILE',name
        row=self.profiles[min(self.pos,len(self.profiles)-1)]
        self.pos+=1
        return ['BENCH_PROFILE','700001',*map(str,row)]

class RightStartStopReferenceCliTest(unittest.TestCase):
    def test_right_stop_reference_and_no_pid(self):
        link=FakeLink();outs={phase:(FakeWriter(),io.StringIO()) for phase in ('START','STOP_REF')}
        with patch.object(cal,'arm') as armed,patch.object(cal,'encoder_ready'), \
             patch.object(cal,'verify_stop',return_value=['']*11+['NONE']), \
             patch.object(cal.time,'sleep',return_value=None):
            result=cal.run_start_hold(link,FakeEnc(),outs,0,right=True)
        armed.assert_called_once_with(link)
        self.assertEqual(link.sent,[('BENCH','R',60,800,'RIGHT_START60_STOP_REF')])
        self.assertEqual(result['result'],'INCONCLUSIVE')
        self.assertEqual(result['capture_result'],'COMPLETE')
        self.assertEqual(result['samples'],3)
        self.assertTrue(outs['STOP_REF'][0].rows)
        self.assertTrue(all(r[4]==0 for r in outs['STOP_REF'][0].rows))

    def test_missing_capability_blocks_before_arm_and_csv(self):
        class Link:
            def query(self,name,timeout=.15):
                if name=='STAT':return ['STAT']*6+['-1']*13
                if name=='FW':return ['FW','2','V2_1_BENCH','1','2000','RIGHT_START60_HOLD45']
                raise AssertionError(name)
        pid=['PID','2',65,0,0,40,100,200,65,35,0,40,90,200,100,600]
        with patch.object(cal,'preflight',return_value=pid), \
             patch.object(cal,'arm') as arm, \
             patch.object(cal,'output_file') as output, \
             patch.object(cal,'cleanup_preserving'):
            with self.assertRaisesRegex(RuntimeError,'Update firmware for RIGHT_START60_STOP_REF'):
                cal.profile_session(Link(),FakeEnc(),'do-not-create',0,right=True)
        arm.assert_not_called();output.assert_not_called()

    def test_bad_pwm_in_stop_reference_rejected(self):
        link=FakeLink();link.profiles[-2][4]=45
        outs={phase:(FakeWriter(),io.StringIO()) for phase in ('START','STOP_REF')}
        with patch.object(cal,'arm'),patch.object(cal,'encoder_ready'), \
             patch.object(cal.time,'sleep',return_value=None):
            with self.assertRaisesRegex(RuntimeError,'PROFILE fault/mismatch'):
                cal.run_start_hold(link,FakeEnc(),outs,0,right=True)

if __name__=='__main__':unittest.main()
