#include "firmware_state.h"
#include "encoder.h"
#include "motor_bus.h"
#include "safety.h"
#include "diagnostics.h"

#include <MKE_I2C_MotorDriver.h>
#include <Wire.h>

bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}
void stopMotors() {
  // DIAG reports whether both writes were attempted and their fresh I2C result.
  stopSent=false;
  stopError=0;
  auto &diag=bench.hold39;
  const bool record=(bench.holdPwm==39 || bench.longHold) && !diag.stopCaptured;
  if (record) diag.stopCaptured=true; // Keep the trial's STOP through host cleanup.
  if (!mkeOK) return;
  const bool capture=ground.loaded() && !ground.holdPwm && ground.owns() &&
    ground.phase!=GroundPhase::READY && !ground.stopTraceCaptured;
  const auto snapshot=[](GroundStopSnapshot &sample) {
    sample.at=millis();
    counts(sample.ticks[0],sample.ticks[1]);
    const int signs[]={encLSign*pidLeftSign,encRSign*pidRightSign};
    for (int i=0;i<2;++i)
      sample.ticks[i]=(int32_t)(((uint32_t)sample.ticks[i]-(uint32_t)ground.origin[i])*(uint32_t)signs[i]);
  };
  if (capture) {ground.stopTraceCaptured=true;snapshot(ground.stopWrites[0].before);}
  uint32_t sentMs=millis();
  motor.stopMotorA();
  if (capture) snapshot(ground.stopWrites[0].after);
  const uint32_t traceDoneA=startTrace.velTrial && !startTrace.frozen?millis():0;
  const uint8_t aError = motor.lastError();
  if (capture) ground.stopWrites[0].error=aError;
  if (calVel.armed()) calVel.addTrace("STOP",0,sentMs,millis(),0,0,aError);
  if (record) {
    diag.stopSendMs[0]=sentMs;diag.stopReturnMs[0]=millis();diag.stopError[0]=aError;
  }
  appendStartTrace("STOP",sentMs,'A',110,0,0,aError,nullptr,traceDoneA);
  mkeLastPwm[0] = 0; mkeChannelError[0] = aError;
  if (capture) snapshot(ground.stopWrites[1].before);
  sentMs=millis();motor.stopMotorB();
  if (capture) {snapshot(ground.stopWrites[1].after);ground.stopWrites[1].error=motor.lastError();}
  const uint32_t traceDoneB=startTrace.velTrial && !startTrace.frozen?millis():0;
  if (calVel.armed()) calVel.addTrace("STOP",1,sentMs,millis(),0,0,motor.lastError());
  if (record) {
    diag.stopSendMs[1]=sentMs;diag.stopReturnMs[1]=millis();diag.stopError[1]=motor.lastError();
  }
  appendStartTrace("STOP",sentMs,'B',111,0,0,motor.lastError(),nullptr,traceDoneB);
  mkeLastPwm[1] = 0; mkeChannelError[1] = motor.lastError();
  mkeLastError = aError ? aError : motor.lastError();
  stopSent=true; stopError=mkeLastError;
}
// Shared MKE I2C mapping, preserving the required B inversion.
bool writeMkeChannels(int a, int b, uint32_t runMs, VelTraceRow *velRow) {
  if (!mkeOK) return false;
  const int limitA = std::min(ROS2_BENCH_MAX_PWM, (int)control.wheel[0].maximum);
  const int limitB = std::min(ROS2_BENCH_MAX_PWM, (int)control.wheel[1].maximum);
  a = constrain(a * motorASign, -limitA, limitA);
  b = constrain(b * motorBSign, -limitB, limitB);
  if ((a || b) && (rosMotionActive || bench.active) && millis()-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("CMD_TIMEOUT_500MS");return false;
  }
  if (calVel.active()) {
    const int mapped[2]={a,b};
    for (int i=0;i<2;++i) {
      auto &w=calVel.wheel[i];
      const uint32_t sent=millis(), age=sent-calVel.startedMs;
      const bool firstDrive=w.stage==CalWheelStage::START && !w.leaseUntil;
      if (firstDrive) w.firstDriveAge=age;
      if (sent-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return false;}
      const bool feedback=w.stage==CalWheelStage::FEEDBACK;
      uint32_t timer=0;
      if (w.enabled()) {
        if (!calVel.production && age>=CAL_VEL_MS) {rosFaultStop("CAL_VEL_DEADLINE");return false;}
        if (!calVel.production && feedback && w.leaseUntil>=CAL_VEL_MS-PWM_CONTROL_B_I2C_MS) {
          pidOutput[i]=w.pwm;
          continue; // The final clipped lease is already on the driver.
        }
        if (calVel.production && feedback && w.leaseUntil==
            rosLastVelocityMs-calVel.startedMs+ROS2_CMD_TIMEOUT_MS-PWM_CONTROL_B_I2C_MS) {
          pidOutput[i]=w.pwm;
          continue; // Wait for a new VEL or timeout without renewing past this heartbeat.
        }
        timer=runMs;
        if (!feedback || !calVel.production) {
          const uint32_t deadline=feedback?CAL_VEL_MS:w.firstDriveAge+250;
          if (age+PWM_CONTROL_B_I2C_MS>=deadline) {
            rosFaultStop(feedback?"CAL_VEL_DEADLINE":"PROFILE_START_DEADLINE");return false;
          }
          timer=std::min(timer,deadline-age-PWM_CONTROL_B_I2C_MS);
        }
        if (!mapped[i] || (!firstDrive && (int32_t)(w.leaseUntil-age)<(int32_t)PWM_CONTROL_B_I2C_MS)) {
          rosFaultStop("CAL_VEL_TIMER_GAP");return false;
        }
        if (calVel.production) {
          const uint32_t remaining=ROS2_CMD_TIMEOUT_MS-(sent-rosLastVelocityMs);
          if (remaining<=PWM_CONTROL_B_I2C_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return false;}
          timer=std::min(timer,remaining-PWM_CONTROL_B_I2C_MS);
        }
      }
      Wire.setTimeOut(PWM_CONTROL_B_I2C_MS);
      if (i==0) {
        if (timer && mapped[i]>0) motor.motorA_CW(mapped[i],timer);
        else if (timer) motor.motorA_CCW(-mapped[i],timer);
        else motor.stopMotorA();
      } else {
        if (timer && mapped[i]<0) motor.motorB_CCW(-mapped[i],timer);
        else if (timer) motor.motorB_CW(mapped[i],timer);
        else motor.stopMotorB();
      }
      const uint32_t completed=millis();
      Wire.setTimeOut(I2C_TIMEOUT_MS);
      mkeLastError=mkeChannelError[i]=motor.lastError();
      mkeLastPwm[i]=timer?mapped[i]:0;
      if (age<300)
        calVel.addTrace(timer?"DRIVE":"STOP",i,sent,completed,mkeLastPwm[i],timer,mkeLastError);
      if (mkeLastError) return false; // A failure must prevent any subsequent B DRIVE.
      if (timer && (completed-sent>PWM_CONTROL_B_I2C_MS || completed-sent>=timer ||
                    (!firstDrive && (int32_t)(w.leaseUntil-(completed-calVel.startedMs))<0))) {
        rosFaultStop("CAL_VEL_TIMER_GAP");return false;
      }
      w.leaseUntil=timer?age+timer:0;
      w.pwm=mkeLastPwm[i]*(i?motorBSign:motorASign);
      if (firstDrive) {
        int32_t l,r;counts(l,r);
        pidPrevCount[i]=i?r:l;
        w.lastSampleMs=millis();
      }
    }
    return true;
  }
  const bool timedHold=bench.holdPwm==39 || bench.longHold || bench.velTrial;
  const bool loadedLeft=a && ground.active() && ground.loadedSide==0;
  const bool leftTimed=loadedLeft || (a && bench.active && bench.side==0 && (bench.firstTrim38 || bench.longHold));
  const int drive=leftTimed?a:b;
  const int channel=leftTimed?0:1;
  const bool controlWrite=drive && bench.active && (bench.pwmControl || bench.velTrial);
  const uint32_t writeBudget=controlWrite?PWM_CONTROL_B_I2C_MS:I2C_TIMEOUT_MS;
  const bool record=drive && bench.active && bench.holding && timedHold && !bench.velTrial;
  auto &diag=bench.hold39;
  const bool carryStartLease=drive && bench.active && bench.sysid3s && !diag.bOk;
  const bool trace=startTrace.active && startTrace.capturing && !startTrace.frozen && millis()-startTrace.startedMs<=250;
  const auto trialLease = [runMs](int side) -> uint32_t {
    const uint32_t now=millis(), age=now-rosMotionStartMs, heartbeatAge=now-rosLastVelocityMs;
    const bool groundDrive=ground.active();
    const uint32_t limit=ground.breaking()?GROUND_PULSE_MS:
      ground.holding()?ground.handoffAt-ground.started+LOADED_HOLD_LIMIT_MS:groundDrive?GROUND_DRIVE_MS:RAM_PI_MS;
    if (heartbeatAge>=ROS2_CMD_TIMEOUT_MS-I2C_TIMEOUT_MS) {
      rosFaultStop(heartbeatAge>=ROS2_CMD_TIMEOUT_MS?"CMD_TIMEOUT_500MS":
                   groundDrive?"GROUND_LEASE_GUARD":"RAM_PI_LEASE_GUARD");return 0;
    }
    if (age>=limit-I2C_TIMEOUT_MS) {
      rosFaultStop(ground.breaking()?"GROUND_BREAKAWAY_DEADLINE":groundDrive?"GROUND_DEADLINE":"RAM_PI_DEADLINE");return 0;
    }
    if (groundDrive && ground.leaseMs[side] &&
        now-ground.leaseStart[side]+I2C_TIMEOUT_MS>ground.leaseMs[side]) {
      rosFaultStop("GROUND_LEASE_GAP");return 0;
    }
    return std::min(runMs,std::min(limit-age,ROS2_CMD_TIMEOUT_MS-heartbeatAge)-I2C_TIMEOUT_MS);
  };
  uint32_t aRunMs=runMs;
  if (!loadedLeft && (ramPi.enabled || ground.active()) && a && !(aRunMs=trialLease(0))) return false;
  uint32_t sentMs=millis();
  if (leftTimed) motor.stopMotorB(); // Confirm the unselected channel before arming the timed drive.
  else if (a > 0) motor.motorA_CW(a, aRunMs);
  else if (a < 0) motor.motorA_CCW(-a, aRunMs);
  else motor.stopMotorA();
  const uint32_t traceOtherDone=trace && startTrace.velTrial?millis():0;
  const uint8_t otherError = motor.lastError();
  if (ground.active() && !loadedLeft && a && !otherError) {
    ground.leaseStart[0]=sentMs;ground.leaseMs[0]=aRunMs;
  }
  if (velRow) {
    velRow->wheel[1-channel].i2c=otherError;
    if (!otherError) velRow->wheel[1-channel].applied=leftTimed?0:a;
  }
  if (ground.active() && (a || b) && !otherError && millis()-sentMs>I2C_TIMEOUT_MS) {
    rosFaultStop("GROUND_I2C_LATENCY");return false;
  }
  if (record) {
    const uint32_t elapsed=millis()-sentMs;
    diag.maxWriteMs=std::max(diag.maxWriteMs,elapsed);
    if (otherError) ++diag.aFailures;
  }
  if (trace) {
    if (leftTimed) appendStartTrace("STOP",sentMs,'B',111,0,0,otherError,nullptr,traceOtherDone);
    else appendStartTrace(a?"DRIVE":"STOP",sentMs,'A',a>0?106:a<0?107:110,a,a?runMs:0,otherError,nullptr,traceOtherDone);
  }
  mkeLastPwm[1-channel] = leftTimed?0:a; mkeChannelError[1-channel] = otherError;
  if (drive && otherError) {
    mkeLastError = otherError;
    return false;
  }
  if (drive && (rosMotionActive || bench.active) && millis()-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("CMD_TIMEOUT_500MS");return false;
  }
  if (drive && bench.active && timedHold) {
    const uint32_t now=millis();
    const uint32_t deadline=!bench.holding ? 250 : bench.velTrial ? bench.requestedMs :
      bench.holdStartMs+bench.holdDurationMs();
    const uint32_t age=now-bench.startedMs;
    // Reserve the transfer budget before the driver's timer starts.
    if (age+writeBudget>=deadline) {
      rosFaultStop(bench.holding ? "PROFILE_HOLD_DEADLINE" : "PROFILE_START_DEADLINE");return false;
    }
    const uint32_t priorExpiry=(controlWrite || carryStartLease)?bench.controlLeaseUntil:bench.coverageUntil;
    if (priorExpiry && (controlWrite || carryStartLease || (bench.longHold && bench.holding && diag.bOk)) &&
        age+writeBudget>priorExpiry) {
      rosFaultStop("PROFILE_HOLD_TIMER_GAP");return false;
    }
    runMs=std::min(runMs,deadline-age-writeBudget);
  }
  const int priorDrive=mkeLastPwm[channel];
  if (loadedLeft) {
    if (!(runMs=trialLease(0))) return false;
  } else if ((ramPi.enabled || ground.active()) && b && !(runMs=trialLease(1))) return false;
  if (controlWrite) Wire.setTimeOut(PWM_CONTROL_B_I2C_MS);
  sentMs=millis();
  if (leftTimed && a > 0) motor.motorA_CW(a, runMs);
  else if (leftTimed) motor.motorA_CCW(-a, runMs);
  else if (b > 0) motor.motorB_CW(b, runMs);
  else if (b < 0) motor.motorB_CCW(-b, runMs);
  else motor.stopMotorB();
  const uint32_t traceDriveDone=trace && startTrace.velTrial?millis():0;
  if (ground.active() && drive && !motor.lastError()) {
    ground.leaseStart[channel]=sentMs;ground.leaseMs[channel]=runMs;
  }
  if (velRow) {
    velRow->wheel[channel].i2c=motor.lastError();
    if (!motor.lastError()) velRow->wheel[channel].applied=drive;
  }
  if (ground.active() && drive && !motor.lastError() && millis()-sentMs>I2C_TIMEOUT_MS) {
    rosFaultStop("GROUND_I2C_LATENCY");return false;
  }
  const uint32_t completedMs=(controlWrite || record || carryStartLease)?millis():sentMs;
  if (controlWrite) Wire.setTimeOut(I2C_TIMEOUT_MS);
  mkeLastPwm[channel] = drive; mkeChannelError[channel] = motor.lastError();
  if (trace && leftTimed)appendStartTrace("DRIVE",sentMs,'A',a>0?106:107,a,runMs,mkeChannelError[0],nullptr,traceDriveDone);
  if (trace && !leftTimed && startTrace.velTrial)
    appendStartTrace(b?"DRIVE":"STOP",sentMs,'B',b>0?108:b<0?109:111,b,b?runMs:0,mkeChannelError[1],nullptr,traceDriveDone);
  if ((controlWrite || carryStartLease) && !mkeChannelError[channel]) {
    const uint32_t ackAge=completedMs-bench.startedMs;
    const uint32_t expires=sentMs-bench.startedMs+runMs;
    if (completedMs-sentMs>writeBudget || ackAge>=expires ||
        (bench.controlLeaseUntil && ackAge>bench.controlLeaseUntil)) {
      rosFaultStop("PROFILE_HOLD_TIMER_GAP");return false;
    }
    bench.controlLeaseUntil=expires;
    if (record && (!diag.bOk || priorDrive!=drive)) {
      if (diag.bOk) ++bench.controlSwitches;
      bench.controlSwitchMs=completedMs;
    }
  }
  if (record) {
    diag.maxWriteMs=std::max(diag.maxWriteMs,completedMs-sentMs);
    diag.minTimerMs=diag.minTimerMs ? std::min(diag.minTimerMs,runMs) : runMs;
    diag.lastTimerMs=runMs;
    if (mkeChannelError[channel]) ++diag.bFailures;
    else {
      if (diag.bOk) {
        const uint32_t gap=completedMs-diag.lastOkMs;
        diag.maxGapMs=std::max(diag.maxGapMs,gap);
        if (gap>diag.lastOkTimerMs) diag.gapOverrunMs=std::max(diag.gapOverrunMs,gap-diag.lastOkTimerMs);
      }
      ++diag.bOk;
      diag.lastOkSendMs=sentMs;diag.lastOkMs=completedMs;diag.lastOkTimerMs=runMs;
      if (bench.longHold) {
        const uint32_t ackAge=completedMs-bench.startedMs;
        if ((bench.sysid3s && completedMs-sentMs>writeBudget) || (diag.bOk>1 && ackAge>bench.coverageUntil)) {
          rosFaultStop("PROFILE_HOLD_TIMER_GAP");return false;
        }
        if (diag.bOk==1) bench.coverageFrom=ackAge;
        // Earliest modeled expiry is send time + timer, latest start is ACK.
        bench.coverageUntil=sentMs-bench.startedMs+runMs;
        if (ackAge>=bench.coverageUntil) {
          rosFaultStop("PROFILE_HOLD_TIMER_GAP");return false;
        }
      }
    }
  }
  if(trace && !leftTimed && !startTrace.velTrial)appendStartTrace(b?"DRIVE":"STOP",sentMs,'B',b>0?108:b<0?109:111,b,b?runMs:0,motor.lastError(),nullptr);
  mkeLastError = otherError ? otherError : motor.lastError();
  return mkeLastError == 0;
}
void motorCommand(int a, int b, uint32_t runMs) {
  if (ROS2_SERIAL_MODE || !armed || !mkeOK) return;
  writeMkeChannels(a, b, runMs);
}

void initMotorBus() {
  Wire.begin(PIN_SDA,PIN_SCL); Wire.setClock(100000);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  mkeOK = probe(MKE_ADDR);
  if (mkeOK) { motor.begin(MKE_ADDR,Wire); stopMotors(); }
}
