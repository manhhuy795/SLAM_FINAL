"""Regression replay of 2026-11-17 RIGHT P-only encoder trace, using real C++ functions.

Host-only C++/I2C/clock simulation; DOES NOT qualify physical robot.
"""
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
import test_motor_diag as diag

NAMES = (*diag.ENCODER_FUNCTIONS,'probe','appendStartTrace','beginStartTrace',
         'stopMotors','writeMkeChannels','resetRosPid','captureUsbPidSample',
         'rosStop','rosFaultStop','parseRosUint32','parseRosFloat',
         'checkReplyTimeout','promoteReply','queueRosReply','serviceUsbTx',
         'queueUsbResult','rejectUsbTest','validControl','loadableControl',
         'configureRos','faultAckReply','faultAckGuard','faultAckVin',
         'serviceFaultAck','beginGroundTrial','executeRosLine','handleRosLine',
         'rosLineHasCommandPrefix','pollRosSerial','runMotorDiag','runRosBench',
         'wheelPid','groundWritePwm','groundStartupVin','serviceGroundTest','serviceFloorProbe','runRosMotorAndWatchdog')

SUITE = r'''
int main() {
  // Replay: the fault was at age 503, after PWM0 coast since ~253ms.
  fresh();
  const ControlSettings original=control;
  assert(command("ESTOP,1,0",CommandPort::PiUart));
  assert(command("BENCH,2,R,60,3000,RIGHT_P_ONLY_START60_010",CommandPort::PiUart));
  assert(mkeLastPwm[1]==-60 && mkeLastPwm[0]==0);
  for (auto sample : {std::pair<int,int>{50,11},{100,27},{150,39},{200,48}}) {
    hostMs=1000+sample.first;
    rawR-=sample.second;
    assert(command("GET,3,BENCH_PROFILE",CommandPort::PiUart));
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(bench.active && bench.holding && bench.holdStartMs==200);
  assert(wheels[1].coastRecoveryEnabled);
  assert(control.wheel[1].maximum==45 && mkeLastPwm[1]==-45);
  assert(!wheels[0].coastRecoveryEnabled);
  for (auto sample : {std::pair<int,int>{250,52},{300,43},{350,27},{400,15},{450,2}}) {
    hostMs=1000+sample.first;
    rawR-=sample.second;
    assert(command("GET,3,BENCH_PROFILE",CommandPort::PiUart));
    runRosBench();runRosMotorAndWatchdog();
    assert(bench.active && !rosEStop);
    assert(mkeLastPwm[0]==0 && mkeLastPwm[1]<=0 && mkeLastPwm[1]>=-45);
    if(sample.first==350) assert(mkeLastPwm[1]==0 && wheels[1].overspeedCoast);
    if(sample.first==400) assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45 && !wheels[1].overspeedCoast);
  }
  // RAW decreases below 0.080m/s by 400ms; the opt-in controller must exit
  // coast BEFORE the ~500ms near-standstill point from the real failure CSV.
  // At 450ms the wheel is already allowed to command bounded drive PWM40..45.
  assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45);
  assert(wheels[1].coastRecoveryEnabled && !wheels[1].overspeedCoast);
  hostMs=1500;
  assert(command("GET,3,BENCH_PROFILE",CommandPort::PiUart));
  runRosBench();runRosMotorAndWatchdog();
  assert(bench.active && !rosEStop && !strcmp(rosFault,"NONE"));
  assert(wheels[1].coastRecoveryEnabled && !wheels[1].overspeedCoast);
  assert(mkeLastPwm[1]<=-40 && mkeLastPwm[1]>=-45);
  assert(mkeLastPwm[0]==0);
  // No progress despite recovery => still fail-closed at original 250ms deadline.
  for(int age=550;age<=850 && bench.active;age+=50) {
    hostMs=1000+age;
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(!bench.active && rosEStop && !strcmp(rosFault,"RIGHT_WHEEL_STALL"));
  assert(stopSent && !stopError && mkeLastPwm[1]==0 && mkeLastPwm[0]==0);
  assert(!pTrialOverride && pTrialSide==-1 && !memcmp(&original,&control,sizeof(control)));
  assert(!wheels[1].coastRecoveryEnabled && !wheels[0].coastRecoveryEnabled);
  assert(prefs.writes==0 && motorBSign==-1 && pidRightSign==-1);

  // Successful feedback after the first coast interruption: don't latch a fake stall.
  fresh();
  command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,RIGHT_P_ONLY_START60_010",CommandPort::PiUart));
  for (auto sample : {std::pair<int,int>{50,11},{100,27},{150,39},{200,48},
                      {250,52},{300,43},{350,27},{400,15},{450,2},{500,0}}) {
    hostMs=1000+sample.first;rawR-=sample.second;
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(bench.active && mkeLastPwm[1]<=-40);
  for (int age=550;age<=950 && bench.active;age+=50) {
    hostMs=1000+age;rawR-=5;
    command("GET,3,BENCH_PROFILE",CommandPort::PiUart);
    runRosBench();runRosMotorAndWatchdog();
  }
  assert(bench.active && !rosEStop && !strcmp(rosFault,"NONE"));
  assert(mkeLastPwm[1]>=-45 && mkeLastPwm[0]==0);
  rosStop(true);
  assert(rosEStop && !bench.active && stopSent && !stopError);
  assert(!wheels[1].coastRecoveryEnabled);

  // Literal gross overspeed (>0.30m/s) still faults at first unsafe sample.
  fresh();const ControlSettings beforeOverspeed=control;
  command("ESTOP,1,0",CommandPort::PiUart);
  assert(command("BENCH,2,R,60,3000,RIGHT_P_ONLY_START60_010",CommandPort::PiUart));
  hostMs=1050;rawR=-100;runRosBench();
  assert(rosEStop && !bench.active && !strcmp(rosFault,"BENCH_SPEED_OR_DIRECTION"));
  assert(!pTrialOverride && !memcmp(&control,&beforeOverspeed,sizeof(control)));

  // Default WheelControl does NOT opt into coast recovery; maintain ordinary 120 PWM/s slew.
  WheelControl normal;
  WheelConfig cfg;
  cfg.minimum=40;cfg.maximum=45;cfg.kv=0;cfg.kp=65;cfg.ki=0;cfg.kd=0;
  normal.direction=1;normal.reference=.1f;normal.measured=.06f;
  normal.overspeedCoast=true;normal.output=0;
  const float legacy=normal.step(cfg,.1f,0,0,.05f,500,100,600);
  assert(!normal.coastRecoveryEnabled && legacy>=0 && legacy<=6.01f);

  puts("PASS: early coast exit before 450ms, no false stall, bounded recovery, timeout fault, STOP rollback, overspeed and LEFT isolation");
}
'''

class RightCoastRecoveryTest(unittest.TestCase):
    def test_production_cpp_trace_replay_and_fail_closed(self):
        import os
        build = ROOT / '.pio' / 'coast-recovery-tests'
        build.mkdir(parents=True,exist_ok=True)
        (build/'Arduino.h').write_text('#pragma once\n#include <cstdint>\n#include <cstddef>\ninline void delayMicroseconds(int) {}\n')
        (build/'Wire.h').write_text(diag.WIRE)
        source=diag.firmware_functions()
        globals_=diag.firmware_globals()
        harness=diag.with_ota(diag.HARNESS.split('int main() {')[0])
        harness=harness.replace('@GLOBALS@',globals_).replace('@ENCODER_GLOBALS@',diag.encoder_globals(source))
        harness=harness.replace('@FUNCTIONS@','\n\n'.join(diag.production_function(source,n) for n in NAMES))
        harness=harness.replace('#include <algorithm>','#include <algorithm>\n#include <utility>',1)
        cpp=build/'coast_recovery.cpp';cpp.write_text(harness+SUITE,encoding='utf-8')
        exe=build/('coast_recovery.exe' if sys.platform=='win32' else 'coast_recovery')
        subprocess.run(['g++','-std=c++11','-Wall','-Wextra','-Werror',
                        '-I',str(build),'-I',str(ROOT/'include'),
                        '-I',str(ROOT/'lib/MKE_I2C_MotorDriver/src'),str(cpp),
                        str(ROOT/'lib/MKE_I2C_MotorDriver/src/MKE_I2C_MotorDriver.cpp'),
                        '-o',str(exe)],check=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        result=subprocess.run([str(exe)],check=True,capture_output=True,text=True)
        self.assertIn('PASS: early coast exit',result.stdout)

    def test_early_exit_needs_forward_ticks_and_falling_filtered_speed(self):
        # Real WheelControl C++ unit test: no fake re-engagement on encoder dropout.
        build = ROOT / '.pio' / 'early-coast-wheel-tests'
        build.mkdir(parents=True, exist_ok=True)
        source = r'''#include <cassert>
#include <cstdio>
#include "wheel_control.h"
static WheelConfig config() {
  WheelConfig c; c.minimum=40;c.maximum=45;c.kp=65;c.ki=0;c.kd=0;c.kv=0;
  return c;
}
static WheelControl start() {
  WheelControl w; w.direction=1;w.reference=.10f;w.measured=.157f;
  w.previous=.173f;w.output=0;w.overspeedCoast=true;
  w.coastQuantum=.00436f;return w;
}
int main() {
  auto c=config();
  // The actual failure was 15+ correctly signed ticks with RAW~0.07m/s
  // while filtered remained above target (0.128m/s). Re-engage at PWM40.
  auto right=start();right.coastRecoveryEnabled=true;
  float actual=right.step(c,.1f,.06974f,16,.05f,1400,100,600);
  assert(actual>=40 && actual<=45 && !right.overspeedCoast);
  // Other wheel/profile: preserve the old filtered-speed release rule.
  auto legacy=start();
  assert(legacy.step(c,.1f,.06974f,16,.05f,1400,100,600)==0);
  assert(legacy.overspeedCoast);
  // Ignore zero / one-tick encoder dropouts while filtered speed is still high.
  auto missing=start();missing.coastRecoveryEnabled=true;
  assert(missing.step(c,.1f,0,0,.05f,1400,100,600)==0);
  assert(missing.overspeedCoast);
  auto oneTick=start();oneTick.coastRecoveryEnabled=true;
  assert(oneTick.step(c,.1f,.00436f,1,.05f,1400,100,600)==0);
  assert(oneTick.overspeedCoast);
  // If the wheel is still running fast (raw>0.08), do not reapply PWM40.
  auto stillFast=start();stillFast.coastRecoveryEnabled=true;
  assert(stillFast.step(c,.1f,.122f,28,.05f,1400,100,600)==0);
  assert(stillFast.overspeedCoast);
  // Never recover early when the filtered estimate is very high.
  auto veryFast=start();veryFast.coastRecoveryEnabled=true;
  veryFast.measured=.30f;veryFast.previous=.32f;
  assert(veryFast.step(c,.1f,.06974f,16,.05f,1400,100,600)==0);
  assert(veryFast.overspeedCoast);
  puts("PASS early-coast RAW gate, dropout rejection, legacy isolation");
}
'''
        cpp = build / 'early_coast.cpp'
        cpp.write_text(source, encoding='utf-8')
        exe = build / ('early_coast.exe' if sys.platform == 'win32' else 'early_coast')
        subprocess.run(['g++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                        '-I', str(ROOT / 'include'), str(cpp), '-o', str(exe)],
                       check=True, capture_output=True, text=True)
        proc = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
        self.assertIn('PASS early-coast RAW gate', proc.stdout)

if __name__=='__main__':
    unittest.main()
