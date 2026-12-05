"""RIGHT opt-in adaptive START60->HOLD40 tests: production C++ harness + host CLI.

Simulation only. Hardware no-load dynamics and physical overshoot cannot be
inferred from encoder replay. Do NOT claim physical qualification.
"""
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tests'))
import test_motor_diag as diag
import test_right_coast_recovery as coast
import test_right_p_only_start60_cli as old
cal=old.cal

SUITE=r"""
int main() {
  // Qualified adaptive scenario reproducing real first 100ms: 11+27>=24.
  // Reduce from PWM60 to PWM40 without MKE STOP at 100ms. A third independent
  // positive sample qualifies at 150ms, then handoff must remain PWM40.
  fresh(); const ControlSettings before=control;
  assert(command("ESTOP,1,0",CommandPort::PiUart));
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  assert(bench.rightAdaptiveStart && mkeLastPwm[1]==-60 && mkeLastPwm[0]==0);
  hostMs=1050;rawR-=11;runRosBench();
  assert(!bench.startTrimmed && bench.startPositiveSamples==1 && mkeLastPwm[1]==-60);
  hostMs=1100;rawR-=27;runRosBench();
  assert(bench.startTrimmed && !bench.holding && bench.pwm==40);
  assert(mkeLastPwm[1]==-40 && mkeLastPwm[0]==0 && !rosEStop);
  hostMs=1150;rawR-=18;runRosBench();
  assert(bench.holding && bench.holdStartMs==150 && rosMotionActive);
  assert(control.wheel[1].minimum==40 && control.wheel[1].maximum==45);
  assert(mkeLastPwm[1]==-40 && mkeLastPwm[0]==0 && wheels[1].coastRecoveryEnabled);
  assert(wheels[1].adaptiveContinuousDrive && !wheels[0].adaptiveContinuousDrive);
  assert(!wheels[0].coastRecoveryEnabled && !wheels[1].overspeedCoast);
  // Every B command in START/trim/handoff must be drive, not STOP. STOP is
  // allowed only for explicit feedback overspeed, faults and final stop.
  bool saw60=false, saw40=false, sawTrim=false, sawFeedback=false;
  for (unsigned i=0;i<startTrace.count;++i) {
    const auto &row=startTrace.rows[(startTrace.head+START_TRACE_CAPACITY-startTrace.count+i)%START_TRACE_CAPACITY];
    if (!strcmp(row.event,"ADAPT_HOLD40")) sawTrim=true;
    if (!strcmp(row.event,"FEEDBACK")) sawFeedback=true;
    if (row.channel=='B') {
      assert(!strcmp(row.event,"DRIVE") && row.mode==109 && row.error==0);
      assert(row.pwm==-60 || row.pwm==-40);
      if (row.pwm==-60) saw60=true;
      if (row.pwm==-40) saw40=true;
    }
  }
  assert(saw60 && saw40 && sawTrim && sawFeedback);
  // RIGHT FEEDBACK never commands above cap45, the original safety envelope.
  for(auto sample : {std::pair<int,int>{200,13},{250,19},{300,23},{350,24}}){
    hostMs=1000+sample.first;rawR-=sample.second;
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
    assert(bench.active && !rosEStop && mkeLastPwm[1]>=-45 && mkeLastPwm[1]<=0 && mkeLastPwm[0]==0);
  }
  rosStop(true);
  assert(rosEStop && !bench.active && stopSent && !stopError);
  assert(!pTrialOverride && !memcmp(&control,&before,sizeof(control)));
  assert(!wheels[1].coastRecoveryEnabled && !wheels[1].adaptiveContinuousDrive);

  // Replay the physical failed H40 sequence (201..301ms). Previously
  // raw 0.1264m/s triggered MKE STOP; the 251ms 0.09589m/s sample was
  // ALSO STOP, despite running below target. Preserve PWM40 over both
  // samples, bounded to 45, with zero output on the LEFT.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=10;runRosBench();
  hostMs=1100;rawR-=26;runRosBench();
  hostMs=1150;rawR-=30;runRosBench();
  assert(bench.holding && mkeLastPwm[1]==-40 && wheels[1].adaptiveContinuousDrive);
  for (auto sample : {std::pair<int,int>{200,29},{250,22},{300,9}}) {
    hostMs=1000+sample.first;rawR-=sample.second;
    runRosBench();runRosMotorAndWatchdog();
    assert(bench.active && !rosEStop && !wheels[1].overspeedCoast);
    assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45 && mkeLastPwm[0]==0);
  }
  rosStop(true);
  assert(!wheels[1].adaptiveContinuousDrive && !pTrialOverride);

  // Adaptive overspeed envelope still removes power BEFORE hard fault.
  // Do not bypass the independent 0.30 m/s raw overspeed latch.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=10;runRosBench();
  hostMs=1100;rawR-=26;runRosBench();
  hostMs=1150;rawR-=30;runRosBench();
  hostMs=1200;rawR-=36;runRosBench();runRosMotorAndWatchdog();
  assert(bench.active && !rosEStop && wheels[1].overspeedCoast && mkeLastPwm[1]==0);
  // Once true speed has fallen back near target, recovery must resume bounded
  // PWM40 rather than waiting for complete standstill / 250ms stall.
  hostMs=1250;rawR-=22;runRosBench();runRosMotorAndWatchdog(); // About 0.100m/s with 895 CPR.
  assert(bench.active && !rosEStop && !wheels[1].overspeedCoast);
  assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45);
  rosStop(true);
  assert(!wheels[1].adaptiveContinuousDrive && !wheels[1].coastRecoveryEnabled);

  // A single pathological speed sample above 0.30 still hard-faults.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=10;runRosBench();
  hostMs=1100;rawR-=26;runRosBench();
  hostMs=1150;rawR-=30;runRosBench();
  hostMs=1200;rawR-=100;runRosBench();runRosMotorAndWatchdog();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"RIGHT_OVERSPEED"));
  assert(!wheels[1].adaptiveContinuousDrive);

  // Closed-loop sustained ticks near the real target, 3 seconds total:
  // no PWM0 discontinuity, correct direction, no false stall, final STOP
  // and full RAM PID rollback. This tests software logic, not real dynamics.
  fresh();const ControlSettings beforeCruise=control;
  command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=10;runRosBench();
  hostMs=1100;rawR-=26;runRosBench();
  hostMs=1150;rawR-=30;runRosBench();
  assert(bench.holding && !rosEStop && wheels[1].adaptiveContinuousDrive);
  for (int age=200;age<=2950;age+=50) {
    hostMs=1000+age;rawR-=23;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
    assert(bench.active && !rosEStop && !strcmp(rosFault,"NONE"));
    assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45 && mkeLastPwm[0]==0);
  }
  hostMs=4000;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
  runRosBench();
  assert(rosEStop && !bench.active && !strcmp(bench.state,"DONE"));
  assert(!strcmp(rosFault,"NONE") && stopSent && !stopError);
  assert(!pTrialOverride && !wheels[1].adaptiveContinuousDrive);
  assert(!memcmp(&control,&beforeCruise,sizeof(control)));

  // Two-sample trim is NOT handoff authorization: third sample missing
  // => HOLD40 stays bounded, no PWM60 restart; deadline fail-closes.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=11;runRosBench();
  hostMs=1100;rawR-=27;runRosBench();
  assert(bench.startTrimmed && !bench.holding && mkeLastPwm[1]==-40);
  hostMs=1150;runRosBench();
  assert(!bench.holding && bench.startPositiveSamples==0 && mkeLastPwm[1]==-40);
  hostMs=1200;runRosBench();assert(!bench.holding && mkeLastPwm[1]==-40);
  hostMs=1250;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"PROFILE_NOT_STARTED"));
  assert(!pTrialOverride && !wheels[1].coastRecoveryEnabled);

  // Encoder noise/insufficient progress does not cause an early trim.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=1;runRosBench();
  hostMs=1100;rawR-=2;runRosBench();
  assert(!bench.startTrimmed && mkeLastPwm[1]==-60);
  rosStop(true);

  // The prior right p-right010 behavior remains unchanged: 60 through 200ms.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,RIGHT_P_ONLY_START60_010",CommandPort::PiUart));
  for(auto sample : {std::pair<int,int>{50,11},{100,27},{150,39}}){
    hostMs=1000+sample.first;rawR-=sample.second;runRosBench();
    assert(!bench.holding && !bench.startTrimmed && mkeLastPwm[1]==-60);
  }
  hostMs=1200;rawR-=48;runRosBench();
  assert(bench.holding && bench.holdStartMs==200 && mkeLastPwm[1]==-45);
  rosStop(true);

  // A failure during the PWM60 -> HOLD40 I2C write latches E-stop.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=11;runRosBench();
  hostMs=1100;rawR-=27;Wire.errors[109]=2;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"MKE_I2C_ERROR"));
  assert(!pTrialOverride && mkeLastPwm[1]==0);

  // A failure exactly at the HOLD40 -> FEEDBACK40 handoff cannot leave an
  // unacknowledged drive command behind. It latches STOP and restores config.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=11;runRosBench();
  hostMs=1100;rawR-=27;runRosBench();
  Wire.errors[109]=2;
  hostMs=1150;rawR-=26;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"MKE_I2C_ERROR"));
  assert(!pTrialOverride && !wheels[1].coastRecoveryEnabled);
  assert(stopSent && !stopError && mkeLastPwm[1]==0);

  // Raw RIGHT feedback speed limit 0.30m/s is not relaxed by new handoff.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=11;runRosBench();
  hostMs=1100;rawR-=27;runRosBench();
  hostMs=1150;rawR-=26;runRosBench();
  assert(bench.holding && mkeLastPwm[1]==-40);
  hostMs=1200;rawR-=100;runRosBench();runRosMotorAndWatchdog();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"RIGHT_OVERSPEED"));
  assert(stopSent && !stopError && mkeLastPwm[1]==0);
  assert(!pTrialOverride && !wheels[1].coastRecoveryEnabled);

  // Original unfiltered 0.30m/s overspeed latch remains active in START.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=100;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));

  // Old STOP-at-100ms and unsafe H40 coast profiles must be rejected.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(!command("BENCH,2,R,60,3000,R_ADAPT010",CommandPort::PiUart));
  assert(!command("BENCH,2,R,60,3000,R_H40_010",CommandPort::PiUart));
  assert(!bench.active && !rosMotionActive && mkeLastPwm[1]==0);

  // Last physical failure replayed as loss of encoder progress under HOLD40:
  // no arbitrary stall timeout relaxation. The 250ms watchdog must still latch.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  hostMs=1050;rawR-=11;runRosBench();
  hostMs=1100;rawR-=27;runRosBench();
  hostMs=1150;rawR-=26;runRosBench();
  assert(bench.holding && !rosEStop);
  for (int age=200;age<=550 && bench.active;age+=50) {
    hostMs=1000+age;command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(rosEStop && !bench.active && !strcmp(rosFault,"RIGHT_WHEEL_STALL"));
  assert(stopSent && !stopError && mkeLastPwm[1]==0 && mkeLastPwm[0]==0);
  assert(!pTrialOverride && !wheels[1].coastRecoveryEnabled);
  // Trim first qualifies at exactly 150ms: current policy permits same-sample
  // handoff. Verify cap, channel isolation and no intermediate B STOP.
  fresh();command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
  const int initialBStops=commands(111);
  hostMs=1050;rawR-=5;runRosBench();
  hostMs=1100;rawR-=6;runRosBench();
  assert(!bench.startTrimmed && !bench.holding);
  hostMs=1150;rawR-=23;runRosBench();
  assert(bench.startTrimmed && bench.holding && bench.holdStartMs==150 && !rosEStop);
  assert(commands(111)==initialBStops && mkeLastPwm[0]==0 && mkeLastPwm[1]==-40);
  assert(control.wheel[1].maximum==45);
  command("ESTOP,3,1",CommandPort::PiUart);
  assert(rosEStop && !bench.active && stopSent && !stopError && bench.stopConfirmed);
  assert(!pTrialOverride && !strcmp(rosFault,"NONE"));

  // No heartbeat after BENCH. With normal scheduling START expires at 250ms.
  // With a delayed loop, the watchdog takes precedence over the START deadline.
  // In FEEDBACK keep encoder progress so stall cannot mask heartbeat loss.
  for (int scenario=0;scenario<3;++scenario) {
    fresh();command("ESTOP,1,0",CommandPort::PiUart);
    assert(command("BENCH,2,R,60,3000,R_H40V2",CommandPort::PiUart));
    if (scenario==0) {
      for(int age=50;age<=250;age+=50) {hostMs=1000+age;runRosBench();}
    } else if (scenario==1) {
      hostMs=1500;runRosBench();
    } else {
      for(int age=50;age<=500;age+=50) {
        hostMs=1000+age;rawR-=23;
        runRosBench();runRosMotorAndWatchdog();
        if (age>=150 && age<500) assert(bench.active && bench.holding && !rosEStop);
      }
    }
    assert(!strcmp(rosFault,scenario==0?"PROFILE_NOT_STARTED":"CMD_TIMEOUT_500MS"));
    assert(rosEStop && !bench.active && !rosMotionActive && stopSent && !stopError && bench.stopConfirmed);
    assert(mkeLastPwm[0]==0 && mkeLastPwm[1]==0 && !pTrialOverride);
    assert(!memcmp(&control,&before,sizeof(control)));
  }
  puts("PASS RIGHT adaptive H40 V2 continuous drive: real stall replay, safe high-speed coast, cap45, rollback, I2C, stall");
}
"""

class AdaptiveFirmwareTest(unittest.TestCase):
    def test_cpp_adaptive_start_and_fail_closed(self):
        build=ROOT/'.pio'/'adaptive-start-tests';build.mkdir(parents=True,exist_ok=True)
        (build/'Arduino.h').write_text('#pragma once\n#include <cstdint>\n#include <cstddef>\ninline void delayMicroseconds(int) {}\n')
        (build/'Wire.h').write_text(diag.WIRE)
        source=diag.firmware_functions()
        globals_=diag.firmware_globals()
        harness=diag.with_ota(diag.HARNESS.split('int main() {')[0])
        harness=harness.replace('@GLOBALS@',globals_).replace('@ENCODER_GLOBALS@',diag.encoder_globals(source))
        harness=harness.replace('@FUNCTIONS@','\n\n'.join(diag.production_function(source,n) for n in coast.NAMES))
        harness=harness.replace('#include <algorithm>','#include <algorithm>\n#include <utility>',1)
        cpp=build/'adaptive.cpp';cpp.write_text(harness+SUITE,encoding='utf-8')
        exe=build/('adaptive.exe' if sys.platform=='win32' else 'adaptive')
        subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror',
                        '-I',str(build),'-I',str(ROOT/'include'),'-I',str(ROOT/'lib/MKE_I2C_MotorDriver/src'),
                        str(cpp),str(ROOT/'lib/MKE_I2C_MotorDriver/src/MKE_I2C_MotorDriver.cpp'),'-o',str(exe)],
                       check=True,capture_output=True,text=True)
        proc=subprocess.run([str(exe)],check=True,capture_output=True,text=True)
        self.assertIn('PASS RIGHT adaptive H40',proc.stdout)

class AdaptiveCliTest(unittest.TestCase):
    def test_adaptive_sends_distinct_profile_and_allows_150ms_handoff(self):
        link=old.FakeLink();link.profiles=[
            ['ACTIVE','START',50,50,60,11,11,50,.047,.017,12.1,'NONE','0','0',0],
            ['ACTIVE','START',100,100,40,38,27,50,.118,.052,12.1,'NONE','0','0',0],
            ['ACTIVE','HOLD',150,0,40,56,18,50,.078,.063,12.1,'NONE','0','0',150],
            ['ACTIVE','HOLD',200,50,40,73,17,50,.074,.070,12.1,'NONE','0','0',150],
            ['DONE','HOLD',3000,2850,40,1320,22,50,.096,.10,12.1,'NONE','1','0',150],
        ]
        # FakeLink's PID cap depends on how many mocked profile frames consumed;
        # with the 150ms handoff, FEEDBACK must have cap45 immediately.
        orig=link.query
        def query(name,timeout=.15):
            if name=='PID':
                cap=45 if link.pos>=3 else 60
                return ['PID','1',65,0,0,35,50,0,65,0,0,40,cap,0,100,600]
            return orig(name,timeout=timeout)
        link.query=query
        writer=old.FakeWriter()
        with patch.object(cal,'arm') as arm,patch.object(cal,'encoder_ready'), \
             patch.object(cal,'verify_stop',return_value=['']*11+['NONE']), \
             patch.object(cal.time,'sleep',return_value=None):
            cal.run_p_trial(link,old.FakeEnc(),writer,lambda:None,'right',adaptive=True)
        arm.assert_called_once()
        self.assertEqual(link.sent,[('BENCH','R',60,3000,'R_H40V2')])
        # Evidence must report FEEDBACK max45, not initial START max60.
        for row in writer.rows:
            self.assertEqual(float(row[18]),45.0 if row[22]=='FEEDBACK' else 60.0)

    def test_adaptive_rejects_early_handoff_and_bad_pwm(self):
        for mode in ('early','cap'):
            link=old.FakeLink()
            link.profiles[0][1]='HOLD'
            link.profiles[0][2]=100 if mode=='early' else 150
            link.profiles[0][4]=40 if mode=='early' else 60
            link.profiles[0][3]=0
            original_query=link.query
            def query(name,timeout=.15):
                if name=='PID':
                    cap=45 if link.pos>=1 else 60
                    return ['PID','1',65,0,0,35,50,0,65,0,0,40,cap,0,100,600]
                return original_query(name,timeout=timeout)
            link.query=query
            with self.subTest(mode=mode),patch.object(cal,'arm'), \
                 patch.object(cal,'encoder_ready'),patch.object(cal.time,'sleep',return_value=None):
                with self.assertRaisesRegex(RuntimeError,'P-only fault'):
                    cal.run_p_trial(link,old.FakeEnc(),old.FakeWriter(),lambda:None,'right',adaptive=True)

    def test_uart_fw_frame_under_256_and_versioned(self):
        import re
        src=(ROOT/'src/uart.cpp').read_text(encoding='utf-8')
        lines=[line for line in src.splitlines() if 'snprintf(reply, sizeof(reply), "FW,' in line]
        self.assertEqual(len(lines),1)
        fmt=re.search(r'"(FW,[^\"]+)"',lines[0]).group(1)
        self.assertIn('R_H40V2',fmt)
        self.assertNotIn('R_H40_010',fmt)
        self.assertNotIn('R_ADAPT010',fmt)
        max_size=len(fmt.replace('%lu','4294967295').replace('%d','1').replace('\\n','\n'))
        self.assertLess(max_size,256)
        code=(ROOT/'tools/motor_calibrate.py').read_text(encoding='utf-8')
        self.assertIn('"R_H40V2" if adaptive',code)
        self.assertNotIn('"R_ADAPT010" if adaptive',code)

    def test_old_h40_firmware_rejected_without_motor_arm_or_csv(self):
        link=old.FakeLink()
        old_query=link.query
        def query(name,timeout=.15):
            if name=='FW':
                return ['FW','1','V2_1_BENCH','1','2000','R_H40_010']
            return old_query(name,timeout=timeout)
        link.query=query
        baseline=['PID','2',65,0,0,35,50,200,65,35,0,40,90,200,100,600]
        with patch.object(cal,'preflight',return_value=baseline), \
             patch.object(cal,'cleanup_preserving'),patch.object(cal,'arm') as arm, \
             patch.object(cal,'output_file') as output:
            with self.assertRaisesRegex(RuntimeError,'Update firmware for R_H40V2'):
                cal.p_trial_session(link,old.FakeEnc(),'no-file','right',adaptive=True)
        arm.assert_not_called();output.assert_not_called()

    def test_adaptive_capability_preflight_denies_before_arm(self):
        link=old.FakeLink();baseline=['PID','2',65,0,0,35,50,200,65,35,0,40,90,200,100,600]
        with patch.object(cal,'preflight',return_value=baseline), \
             patch.object(cal,'cleanup_preserving'),patch.object(cal,'arm') as arm, \
             patch.object(cal,'output_file') as output:
            with self.assertRaisesRegex(RuntimeError,'Update firmware'):
                cal.p_trial_session(link,old.FakeEnc(),'no-file','right',adaptive=True)
        arm.assert_not_called();output.assert_not_called()

if __name__=='__main__':unittest.main()
