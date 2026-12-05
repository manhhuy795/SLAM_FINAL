"""Host-only safety regressions for opt-in RIGHT_P_ONLY_START60_010."""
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
    def writerow(self,row):self.rows.append(list(row))
class FakeEnc:
    latest=(1,1,0,0,1)

class FakeLink:
    def __init__(self, mode='ok'):
        self.sent=[]; self.pos=0; self.mode=mode
        self.profiles=[
            ['ACTIVE','START',50,50,60,8,8,50,.034,.011,12.1,'NONE','0','0',0],
            ['ACTIVE','START',100,100,60,33,25,50,.109,.044,12.1,'NONE','0','0',0],
            ['ACTIVE','START',150,150,60,67,34,50,.148,.075,12.1,'NONE','0','0',0],
            ['ACTIVE','HOLD',250,50,45,112,20,50,.087,.110,12.1,'NONE','0','0',200],
            ['DONE','HOLD',3000,2800,45,1400,20,50,.087,.10,12.1,'NONE','1','0',200],
        ]
    def send(self,*args):self.sent.append(args)
    def query(self,name,timeout=.15):
        if name=='PID':
            # During feedback, the firmware MUST have reduced maximum to45.
            cap=60 if self.pos<4 else (60 if self.mode=='bad-feedback-cap' else 45)
            return ['PID','1',65,0,0,35,50,0, 65,0,0,40,cap,0,100,600]
        if name=='BENCH_PROFILE':
            row=list(self.profiles[min(self.pos,len(self.profiles)-1)])
            if self.mode=='feedback-pwm60' and self.pos>=3:row[4]=60
            self.pos+=1
            return ['BENCH_PROFILE','700001',*map(str,row)]
        if name=='FW':return ['FW','1','V2_1_BENCH','1','2000'] + ([] if self.mode=='old-fw' else ['RIGHT_P_ONLY_START60_010'])
        if name=='STAT':return ['STAT']*6+['-1']*13
        raise AssertionError(name)

class RightPOnlyStart60CliTest(unittest.TestCase):
    def test_start60_and_feedback_cap45(self):
        link=FakeLink();writer=FakeWriter()
        with patch.object(cal,'arm') as arm,patch.object(cal,'encoder_ready'), \
             patch.object(cal,'verify_stop',return_value=['']*11+['NONE']), \
             patch.object(cal.time,'sleep',return_value=None):
            cal.run_p_trial(link,FakeEnc(),writer,lambda:None,'right')
        arm.assert_called_once_with(link)
        self.assertEqual(link.sent,[('BENCH','R',60,3000,'RIGHT_P_ONLY_START60_010')])
        self.assertGreater(len(writer.rows),0)

    def test_feedback_above45_rejected(self):
        link=FakeLink('feedback-pwm60')
        with patch.object(cal,'arm'),patch.object(cal,'encoder_ready'), \
             patch.object(cal.time,'sleep',return_value=None):
            with self.assertRaisesRegex(RuntimeError,'P-only fault'):
                cal.run_p_trial(link,FakeEnc(),FakeWriter(),lambda:None,'right')

    def test_feedback_config_not_reduced_rejected(self):
        link=FakeLink('bad-feedback-cap')
        with patch.object(cal,'arm'),patch.object(cal,'encoder_ready'), \
             patch.object(cal.time,'sleep',return_value=None):
            with self.assertRaisesRegex(RuntimeError,'FEEDBACK cap45 not confirmed'):
                cal.run_p_trial(link,FakeEnc(),FakeWriter(),lambda:None,'right')

    def test_preflight_requires_saved_cap60_and_new_firmware(self):
        baseline=['PID','2',65,0,0,35,50,200,65,35,0,40,90,200,100,600]
        for mode in ('old-fw','low-cap'):
            link=FakeLink('old-fw' if mode=='old-fw' else 'ok')
            pid=list(baseline)
            if mode=='low-cap': pid[12]=45
            with self.subTest(mode=mode),patch.object(cal,'preflight',return_value=pid), \
                 patch.object(cal,'cleanup_preserving'), \
                 patch.object(cal,'arm') as arm,patch.object(cal,'output_file') as output:
                with self.assertRaisesRegex(RuntimeError, 'Update firmware|cap below60'):
                    cal.p_trial_session(link,FakeEnc(),'no-file','right')
                arm.assert_not_called();output.assert_not_called()

if __name__=='__main__':unittest.main()
