#include "firmware_state.h"
#include "encoder.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "diagnostics.h"

#include <MKE_I2C_MotorDriver.h>

// Channels are explicit: A -> left wheel, B -> right wheel by convention.
// No library return value guarantees that a motor physically rotated.
StartTraceEntry *appendStartTrace(const char *event, uint32_t sentMs, char channel, uint8_t mode,
                                 int pwm, uint32_t duration, int error, const char *fault, uint32_t i2cDoneMs) {
  if (!startTrace.active || startTrace.frozen) return nullptr;
  auto &e=startTrace.rows[startTrace.head];
  e=StartTraceEntry{};
  e.ordinal=startTrace.total++;e.sentMs=sentMs;e.ageMs=sentMs-startTrace.startedMs;
  e.channel=channel;e.mode=mode;e.pwm=pwm;e.duration=duration;e.error=error;e.event=event;
  e.i2cDoneMs=i2cDoneMs;
  if (!startTrace.velTrial) {
    int32_t l,r;counts(l,r);e.sampledMs=millis();e.count=startTrace.left?l:r;
    e.delta=(int32_t)((uint32_t)e.count-(uint32_t)startTrace.previousCount);startTrace.previousCount=e.count;
  }
  if(fault)snprintf(e.fault,sizeof(e.fault),"%s",fault);
  startTrace.head=(startTrace.head+1)%START_TRACE_CAPACITY;
  if(startTrace.count<START_TRACE_CAPACITY)++startTrace.count;
  return &e;
}
void beginStartTrace(uint32_t seq, bool pOnly, const char *event) {
  startTrace=StartTrace{};startTrace.seq=seq;startTrace.pOnly=pOnly;
  startTrace.left=bench.side==0;startTrace.velTrial=bench.velTrial;
  startTrace.active=startTrace.capturing=true;startTrace.startedMs=bench.startedMs;
  if (!startTrace.velTrial) {
    int32_t l,r;counts(l,r);startTrace.previousCount=startTrace.left?l:r;
  }
  appendStartTrace(event,millis(),'-',0,0,0,-1,nullptr);
}
void captureUsbPidSample() {
  if (!bench.active || !bench.closedLoop) return;
  int32_t l, r; counts(l, r);
  const int32_t ctr = bench.side == 0 ?
    (int32_t)((uint32_t)l * (uint32_t)(encLSign * pidLeftSign)) :
    (int32_t)((uint32_t)r * (uint32_t)(encRSign * pidRightSign));
  bench.ticks = (int32_t)((uint32_t)ctr - (uint32_t)bench.startCount);
  bench.elapsedMs = millis() - bench.startedMs;
  bench.lastMps = pidMeasuredMps[bench.side];
  bench.rawMps = pidRawMps[bench.side];
  bench.lastDelta = pidDelta[bench.side];
  bench.pwm = pidOutput[bench.side];
  bench.vin = rosVin;
  bench.rawL = pidRawCount[0]; bench.rawR = pidRawCount[1];
  const int32_t raw = pidRawCount[bench.side];
  bench.rawTotal = (int32_t)((uint32_t)raw - (uint32_t)bench.rawStartCount);
  bench.sourceDelta = pidRawDelta[bench.side]; bench.encoderDelta = pidEncDelta[bench.side];
  bench.sourceMps = pidSourceMps[bench.side];
  bench.encoderSign = bench.side == 0 ? encLSign : encRSign;
  bench.pidSign = bench.side == 0 ? pidLeftSign : pidRightSign;
  bench.motorSign = bench.side == 0 ? motorASign : motorBSign;
  bench.encoderMps = bench.sourceMps * bench.encoderSign;
  bench.referenceMps = wheels[bench.side].reference; bench.coasting = wheels[bench.side].overspeedCoast;
  bench.sampleMs = pidSampleMs;
  for (int i = 0; i < 2; ++i) {
    bench.sentPwm[i] = mkeLastPwm[i]; bench.sentError[i] = mkeChannelError[i];
  }
}

void runMotorDiag() {
  const uint32_t now = millis();
  if (!usbBenchOwner || rosEStop || rosMotionActive) {
    rosFaultStop("MOTOR_DIAG_STATE_INVALID"); return;
  }
  const uint32_t age = now - bench.startedMs;
  if (now - bench.lastUsbMs >= ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("MOTOR_DIAG_USB_TIMEOUT"); return;
  }
  if (age >= bench.requestedMs) {
    bench.state = "DONE";
    rosStop(true);
    return;
  }
  const uint32_t dt = now - bench.lastSampleMs;
  if (dt < ROS2_ENCODER_PERIOD_MS) return;
  int32_t l, r; counts(l, r);
  const int32_t delta = (int32_t)((uint32_t)r - (uint32_t)bench.prevCount);
  bench.prevCount = r;
  bench.ticks = (int32_t)((uint32_t)r - (uint32_t)bench.startCount);
  bench.elapsedMs = age;
  if (dt > 200 || delta < -10000 || delta > 10000) {
    rosFaultStop("MOTOR_DIAG_ENCODER_TIMING"); return;
  }
  bench.lastSampleMs = now;
  bench.lastMps = delta * metresPerTick(1, wheelDiameterM) / (dt * 0.001f);
  bench.maxMps = fmaxf(bench.maxMps, fabsf(bench.lastMps));
  if (fabsf(bench.lastMps) > ROS2_BENCH_MAX_SPEED_MPS) {
    rosFaultStop("MOTOR_DIAG_OVERSPEED"); return;
  }
  bench.vin = rosVin = motor.getVin() / 1000.0f;
  mkeLastError = motor.lastError();
  if (mkeLastError) { rosFaultStop("MKE_I2C_ERROR"); return; }
  if (!isfinite(bench.vin) || bench.vin < 8.0f || bench.vin > 12.9f) {
    rosFaultStop("MOTOR_VIN_OUT_OF_RANGE"); return;
  }
  // Intentionally no motor write: the single timed B command expires on the driver.
}

// Safe, finite-duration direct PWM calibration; separated from closed-loop PID.
// Auto-ESTOP on completion, overspeed, or communication/driver fault.
void runRosBench() {
  if (!bench.active) return;
  if (bench.pOnly && bench.holding) {
    const uint32_t now=millis();
    if (rosEStop || !rosMotionActive) {rosFaultStop("P_TEST_STATE");return;}
    if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return;}
    if (now-bench.startedMs>=bench.requestedMs) {bench.elapsedMs=now-bench.startedMs;bench.state="DONE";rosStop(true);}
    return;
  }
  if (bench.closedLoop) {
    captureUsbPidSample();
    if (!usbBenchOwner || rosEStop || !rosMotionActive) { rosFaultStop("PID_TEST_STATE_INVALID"); return; }
    if (millis() - rosLastVelocityMs >= ROS2_CMD_TIMEOUT_MS) { rosFaultStop("CMD_TIMEOUT_500MS"); return; }
    if (millis() - bench.startedMs >= bench.requestedMs) { bench.state = "DONE"; rosStop(true); }
    return; // loop() calls the existing PID runner; this branch never writes motor PWM.
  }
  if (bench.directB) { runMotorDiag(); return; }
  const uint32_t now = millis();
  if (rosEStop || rosMotionActive) { rosFaultStop("BENCH_STATE_INVALID"); return; }
  if (now - rosLastVelocityMs >= ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("CMD_TIMEOUT_500MS"); return;
  }
  if (bench.waitingVel) {
    if ((bench.side==0?rosLeftMps:rosRightMps)==0) return;
    int32_t l,r;
    counts(l,r);
    bench.startCount=bench.prevCount=bench.side==0 ?
      (int32_t)((uint32_t)l*(uint32_t)(encLSign*pidLeftSign)) :
      (int32_t)((uint32_t)r*(uint32_t)(encRSign*pidRightSign));
    bench.otherStartCount=bench.side?l:r;
    bench.waitingVel=false;
    bench.startedMs=bench.lastDriveMs=bench.lastSampleMs=now;
    beginStartTrace(bench.hold39.seq,true);
    if (!writeMkeChannels(bench.side==0?bench.pwm:0,bench.side==1?bench.pwm:0,ROS2_MKE_RUN_MS) && bench.active)
      rosFaultStop("MKE_I2C_ERROR");
    return;
  }
  const uint32_t age = (uint32_t)(now - bench.startedMs);
  const uint32_t holdEnd=bench.holdStartMs+bench.holdDurationMs();
  const uint32_t stopJitter=bench.longHold?I2C_TIMEOUT_MS:0;
  const bool timedHoldFinishing=(bench.holdPwm==39 || bench.longHold) && bench.holding && age>=holdEnd;
  if ((bench.longHold && age>=bench.longLimitMs()) ||
      (timedHoldFinishing && age>holdEnd+stopJitter)) {
    rosFaultStop("PROFILE_HOLD_DEADLINE");return;
  }
  if (age >= bench.requestedMs && !bench.startHold) {
    int32_t l, r;
    counts(l, r);
    const int32_t ctr = bench.side == 0 ?
      (int32_t)((uint32_t)l * (uint32_t)(encLSign * pidLeftSign)) :
      (int32_t)((uint32_t)r * (uint32_t)(encRSign * pidRightSign));
    bench.ticks = (int32_t)((uint32_t)ctr - (uint32_t)bench.startCount);
    bench.elapsedMs = age;
    bench.state = "DONE";
    rosStop(true);
    return;
  }
  if (!timedHoldFinishing && (uint32_t)(now - rosLastVinCheckMs) >= 250) {
    rosLastVinCheckMs = now;
    bench.vin = rosVin = motor.getVin() / 1000.0f;
    mkeLastError = motor.lastError();
    if (mkeLastError) { rosFaultStop("MKE_I2C_ERROR"); return; }
    if (!isfinite(bench.vin) || bench.vin < 8.0f || bench.vin > 12.9f) {
      rosFaultStop("MOTOR_VIN_OUT_OF_RANGE"); return;
    }
  }
  const bool phaseDue=bench.startHold && !bench.holding && age>=250;
  const bool finished=bench.startHold && ((!bench.longHold && age>=800) || (bench.holding && age>=holdEnd));
  if ((uint32_t)(now - bench.lastDriveMs) < ROS2_ENCODER_PERIOD_MS && !phaseDue && !finished) return;
  int32_t l, r;
  counts(l, r);
  if (bench.velTrialOtherMoved(l,r)) {rosFaultStop(bench.side?"LEFT_UNCOMMANDED_MOTION":"RIGHT_UNCOMMANDED_MOTION");return;}
  if (bench.sysid) {
    const int32_t otherDelta=(int32_t)((uint32_t)(bench.side?l:r)-(uint32_t)bench.otherStartCount);
    if (otherDelta < -5 || otherDelta > 5) {rosFaultStop("SYSID_OTHER_WHEEL_MOVED");return;}
  }
  const uint32_t sampleMs=(bench.longHold || bench.velTrial)?millis():now;
  const int32_t ctr = bench.side == 0 ?
    (int32_t)((uint32_t)l * (uint32_t)(encLSign * pidLeftSign)) :
    (int32_t)((uint32_t)r * (uint32_t)(encRSign * pidRightSign));
  const int32_t stepTicks = (int32_t)((uint32_t)ctr - (uint32_t)bench.prevCount);
  bench.prevCount = ctr;
  bench.ticks = (int32_t)((uint32_t)ctr - (uint32_t)bench.startCount);
  const uint32_t elapsed = (uint32_t)(sampleMs - bench.lastSampleMs);
  if (elapsed == 0 || elapsed > 200 || stepTicks < -10000 || stepTicks > 10000) {
    rosFaultStop("BENCH_ENCODER_TIMING"); return;
  }
  bench.elapsedMs = age;
  bench.sampleHold=bench.holding; bench.samplePwm=bench.pwm;
  if (bench.longHold || bench.velTrial) {
    bench.sampleFrom=bench.lastSampleMs-bench.startedMs;
    bench.sampleAt=sampleMs-bench.startedMs;
    bench.sampleCoverageFrom=bench.coverageFrom;
    bench.sampleCoverageUntil=bench.coverageUntil;
    bench.sampleSwitches=bench.controlSwitches;
  }
  bench.lastSampleMs = sampleMs;
  const float previousRaw=bench.lastMps;
  const float tickSpeed=metresPerTick(bench.side,wheelDiameterM)/(elapsed*.001f);
  bench.lastMps = stepTicks * tickSpeed;
  bench.benchDelta=stepTicks; bench.benchDtMs=elapsed;
  // Observation only: the unfiltered 0.30m/s safety threshold remains unchanged.
  bench.benchFilteredMps += elapsed/(100.0f+elapsed)*(bench.lastMps-bench.benchFilteredMps);
  if (bench.velTrial) {
    if (auto *sample=appendStartTrace("SAMPLE",sampleMs,'-',0,bench.samplePwm,0,-1,nullptr)) {
      sample->sampledMs=sampleMs;sample->sampleDtMs=elapsed;
      sample->count=bench.side==0?l:r;sample->delta=stepTicks;
      sample->rawMps=bench.lastMps;sample->filteredMps=bench.benchFilteredMps;
    }
  }
  if ((bench.pwmControl || bench.sysid) && (!isfinite(bench.lastMps) || !isfinite(bench.benchFilteredMps))) {
    rosFaultStop("PROFILE_ENCODER_INVALID");return;
  }
  bench.maxMps = fmaxf(bench.maxMps, fabsf(bench.lastMps));
  if (fabsf(bench.lastMps) > ROS2_BENCH_MAX_SPEED_MPS || (bench.sysid && fabsf(bench.lastMps)>=RAM_PI_RAW_OVERSPEED_LIMIT) ||
      (bench.lastMps < -0.025f && bench.ticks < -5)) {
    rosFaultStop("BENCH_SPEED_OR_DIRECTION"); return;
  }
  if (bench.startHold && !bench.holding) {
    if (age>250 || ((bench.longHold || bench.velTrial) && bench.sampleAt>250)) {
      rosFaultStop("PROFILE_START_DEADLINE");return;
    }
    // Qualified START uses three consecutive forward samples and >=24 ticks by 250ms.
    // Legacy LEFT/RIGHT_P_ONLY010 profiles remain unchanged.
    if (bench.qualifiedStart) {
      if (stepTicks>=3 && bench.lastMps>0) {
        if (bench.startPositiveSamples<3) ++bench.startPositiveSamples;
      } else bench.startPositiveSamples=0;
    }
    // RIGHT-only adaptive START: two consecutive positive encoder samples
    // and >=24 ticks qualify a one-shot reduction from START60 to PWM40.
    // DO NOT issue MKE STOP here: the physical test showed that STOP at 100ms
    // bled off movement, and PWM40..45 could not restart a stopped wheel.
    // PWM40 was observed to sustain ~0.10m/s in baseline closed-loop feedback.
    // Hold40 is an estimate, not proof of physical performance under load.
    // Handoff still requires 3 samples/24 ticks by 250ms. No repeat START60.
    if (bench.rightAdaptiveStart && !bench.startTrimmed && age>=90 && age<=150 &&
        bench.startPositiveSamples>=2 && bench.ticks>=24 &&
        bench.lastMps>=0.09f) {
      bench.startTrimmed=true;
      bench.pwm=40;  // Positive holding torque; never use stopMotorB at trim.
      appendStartTrace("ADAPT_HOLD40",millis(),'-',0,0,0,-1,nullptr);
    }
    // Reduce drive on evidenced motion; START still needs its independent third sample.
    if (bench.firstTrim38 && !bench.startTrimmed) {
      // Only the first window can authorize the early trim. There is no second kick.
      if (bench.sampleFrom || bench.sampleAt>100 || stepTicks<8 || bench.lastMps<.03f) {
        rosFaultStop("PROFILE_NOT_STARTED");return;
      }
      bench.startTrimmed=true;
      bench.pwm=bench.holdPwm;
      appendStartTrace("START_TRIM38",millis(),'-',0,0,0,-1,nullptr);
    } else if (bench.firstTrim38 && stepTicks<3) {
      rosFaultStop("PROFILE_NOT_STARTED");return;
    } else if (bench.pwmControl && !bench.startTrimmed && age>=100 && age<=150 &&
        bench.startPositiveSamples==2 && bench.ticks>=24 && bench.lastMps>=.09f) {
      bench.startTrimmed=true;
      bench.pwm=bench.holdPwm;
      appendStartTrace("START_TRIM38",millis(),'-',0,0,0,-1,nullptr);
    }
    const bool startQualified = bench.qualifiedStart
      ? (age>=((bench.rightAdaptiveStart || bench.pwmControl || bench.velTrial || bench.sysid3s)?150u:200u) &&
         bench.ticks>=24 && bench.startPositiveSamples>=3 &&
         (!bench.rightAdaptiveStart || bench.startTrimmed))
      : (age>=100 && bench.ticks>=3 && stepTicks>0 && bench.lastMps>0);
    if (startQualified) {
      if (bench.sysidBreakaway) {
        bench.state="DONE";rosStop(true);return;
      }
      if (bench.velTrial && WheelControl::coastAtHandoff(PWM_CONTROL_TARGET,previousRaw,bench.lastMps,bench.benchFilteredMps,tickSpeed)) {
        appendStartTrace("HANDOFF_REJECT",sampleMs,'-',0,bench.samplePwm,0,-1,nullptr);
        bench.piCoasting=true;
        rosFaultStop(bench.side==0?"LEFT_VEL_TRIAL_COAST":"RIGHT_VEL_TRIAL_COAST");return;
      }
      appendStartTrace(bench.pOnly?"FEEDBACK":(bench.qualifiedStart && bench.holdPwm==0 ? "STOP_REF" : "HOLD"),
                       millis(),'-',0,0,0,-1,nullptr);
      // Qualified RIGHT START60 P-only: use verified START60 torque, but the
      // P controller is restricted to <=45 in FEEDBACK. The old handoff must
      // not leave wheel.output=60 when the MKE output is clamped to 45.
      // Keep the RIGHT adaptive handoff continuous: START60 -> HOLD40
      // -> FEEDBACK40. The feedback controller may coast later if overspeed
      // warrants it, but handoff itself must NEVER inject another MKE STOP.
      const int feedbackEntryPwm = bench.velTrial ? (bench.side==0 ? (int)control.wheel[0].minimum : bench.holdPwm) : bench.rightAdaptiveStart ? 40
        : (bench.rightPOnlyStart60 ? 45 :
           (bench.pOnly && bench.side==1 ? bench.pwm : bench.holdPwm));
      if (bench.rightPOnlyStart60) {
        if (!pTrialOverride || pTrialSide!=1 || control.wheel[1].maximum!=60) {
          rosFaultStop("P_TRIAL_STATE_INVALID"); return;
        }
        control.wheel[1].maximum=45; // RAM-only, restored by rosStop/rosFaultStop.
      }
      if (bench.velTrial) control.wheel[bench.side].maximum=VEL_TRIAL_MAX_PWM[bench.side];
      bench.holding=true;bench.holdStartMs=age;bench.pwm=bench.holdPwm;
      if (bench.pwmControl) bench.controlProgressMs=sampleMs;
      if (bench.pOnly) {
        resetRosPid();
        if (!bench.velTrial) {
          rosLeftMps=bench.side==0?.10f:0;rosRightMps=bench.side==1?.10f:0;
        }
        rosMotionActive=true;rosMotionStartMs=now;
        bench.feedbackProgressMs=now;bench.feedbackTicks=0;
        rosLastMotorMs=rosLastVinCheckMs=now;pidPrimed=true;
        pidPrevCount[0]=l;pidPrevCount[1]=r;
        auto &wheel=wheels[bench.side];
        wheel.direction=1;wheel.reference=.10f;wheel.output=feedbackEntryPwm;
        wheel.measured=bench.benchFilteredMps;wheel.previous=wheel.measured;
        if (bench.velTrial) wheel.coastRawAbove=bench.lastMps>1.10f*PWM_CONTROL_TARGET;
        // Keep recovery local to RIGHT_P_ONLY_START60_010. resetRosPid clears it.
        wheel.coastRecoveryEnabled=bench.rightPOnlyStart60;
        // Enable continuous low-speed holding ONLY for the new opt-in adaptive
        // profile. resetRosPid and every STOP/fault return both flags to false.
        wheel.adaptiveContinuousDrive=bench.rightAdaptiveStart;
        // Adaptive entry is positive drive. OverspeedCoast is determined
        // by the real PID sample, not forced during the handoff transition.
        wheel.overspeedCoast=false;
        if (!writeMkeChannels(bench.side==0?feedbackEntryPwm:0,bench.side==1?feedbackEntryPwm:0,ROS2_MKE_RUN_MS)) {
          if (bench.active) rosFaultStop("MKE_I2C_ERROR");
          return;
        }
        startTrace.capturing=false;
        return;
      }
    } else if (phaseDue) {rosFaultStop("PROFILE_NOT_STARTED");return;}
  }
  if (bench.startHold && bench.holding && bench.holdPwm>0 && stepTicks<=0) {
    rosFaultStop("PROFILE_HOLD_NO_PROGRESS");return;
  }
  if (bench.pwmControl && bench.sampleHold) {
    if (bench.lastMps>=.02f) bench.controlProgressMs=sampleMs;
    if (sampleMs-bench.controlProgressMs>=250) {
      rosFaultStop(bench.side==0?"LEFT_WHEEL_STALL":"RIGHT_WHEEL_STALL");return;
    }
  }
  if (finished) {
    if (timedHoldFinishing && millis()-bench.startedMs>holdEnd+stopJitter) {
      rosFaultStop("PROFILE_HOLD_DEADLINE");return;
    }
    bench.state="DONE";rosStop(true);return;
  }
  if (bench.longHold && bench.holding &&
      bench.coverageUntil>=holdEnd-(bench.pwmControl?PWM_CONTROL_B_I2C_MS:I2C_TIMEOUT_MS)) {
    // Final clipped lease is already armed. Observe the tail and STOP; do not re-kick.
    bench.lastDriveMs=now;return;
  }
  if (bench.pwmControl && !bench.firstTrim38 && bench.sampleHold && bench.sampleFrom>=bench.coverageFrom &&
      bench.sampleAt<=bench.coverageUntil && sampleMs-bench.controlSwitchMs>=PWM_CONTROL_DWELL_MS) {
    if (bench.benchFilteredMps<=PWM_CONTROL_LOW) bench.pwm=39;
    else if (bench.benchFilteredMps>=PWM_CONTROL_HIGH) bench.pwm=38;
  }
  const int a = bench.side == 0 ? bench.pwm : 0;
  const int b = bench.side == 1 ? bench.pwm : 0;
  bool acknowledged;
  if (bench.startHold && bench.holding && bench.holdPwm==0) {
    // STOP-command reference only: slave output impedance/braking is not established.
    stopMotors();acknowledged=stopSent && stopError==0;
  } else acknowledged=writeMkeChannels(a,b,ROS2_MKE_RUN_MS);
  if (!acknowledged) {
    if (bench.active) rosFaultStop("MKE_I2C_ERROR");
    return;
  }
  if(bench.holding)startTrace.capturing=false;
  bench.lastDriveMs = now;
}

// One signed PID per wheel, feed-forward plus feedback; no hall-effect current feedback.
