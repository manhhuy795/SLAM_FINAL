#include "firmware_state.h"
#include "encoder.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "uart.h"
#include "configuration.h"
#include "diagnostics.h"

#include <MKE_I2C_MotorDriver.h>

void rosStop(bool latch) {
  const bool calArmed=calVel.armed(), calActive=calVel.active();
  const bool ramArmed=ramPi.enabled;
  const bool groundRun=ground.owns();
  const bool floorRun=floorProbe.owns();
  const bool piTrialActive=bench.active && bench.velTrial;
  const bool wasActive = rosMotionActive || bench.active || calArmed || ramArmed || groundRun;
  ramPi.enabled=false;
  const bool completingLongProfile = bench.active && bench.longHold && !strcmp(bench.state,"DONE");
  captureUsbPidSample(); // Preserve the last PID sample before reset clears it.
  if (bench.active) {
    if (bench.directB) {
      int32_t l, r; counts(l, r);
      bench.ticks = (int32_t)((uint32_t)r - (uint32_t)bench.startCount);
      bench.elapsedMs = (uint32_t)(millis() - bench.startedMs);
    }
    bench.active = false;
    if (!strcmp(bench.state, "ACTIVE")) bench.state = "ABORTED";
  }
  rosMotionStartMs = 0;
  rosMotionActive = false;
  rosLeftMps = rosRightMps = 0.0f;
  if (latch || calArmed || ramArmed || groundRun || floorRun) rosEStop = true;
  resetRosPid();
  if (floorRun && !floorProbe.stopRecorded) {
    floorProbe.stopCommandMs=millis();
    if (floorProbe.shortPulse() && floorProbe.phase==FloorProbePhase::VERIFY_STOP &&
        !strcmp(rosFault,"NONE") && floorProbe.stopCommandMs-floorProbe.started>=floorProbe.deadline())
      strcpy(rosFault,"FLOOR_NO_PROGRESS");
  }
  stopMotors();
  finishEncoderCapture("ABORTED");
  if (pTrialOverride) {control.wheel[pTrialSide]=pBeforeTrial;pTrialOverride=false;pTrialSide=-1;}
  const bool driverAck = stopSent && stopError == 0;
  if (calActive)
    for (int i=0;i<2;++i) control.wheel[i]=calVel.saved[i];
  if (calArmed) {
    calVel.stopAck=driverAck;
    calVel.state=driverAck && !strcmp(rosFault,"NONE")?CalVelState::ABORTED:CalVelState::FAULT;
  }
  if (completingLongProfile && millis()-bench.startedMs>bench.longLimitMs()) {
    bench.state="FAULT";
    if (!strcmp(rosFault,"NONE"))
      snprintf(rosFault,sizeof(rosFault),"%s","PROFILE_STOP_DEADLINE");
  }
  if (bench.side >= 0 || bench.directB || bench.closedLoop) {
    bench.stopConfirmed = driverAck;
    if (!driverAck) {
      bench.i2cError = stopError;
      bench.state = "FAULT";
    }
  }
  if (!driverAck && (wasActive || stopSent || !rosEStop)) {
    rosEStop = true;
    if (!strcmp(rosFault, "NONE"))
      snprintf(rosFault, sizeof(rosFault), "%s", stopSent ? "MKE_STOP_I2C_ERROR" : "MKE_NOT_FOUND_0X40");
  }
  if (calArmed) calVel.preserveFault(rosFault,millis());
  if (piTrialActive) bench.preservePiFault(rosFault,millis());
  if (ramArmed) {
    ramPi.stopAck=driverAck;
    ramPi.stopMs=millis();
    snprintf(ramPi.fault,sizeof(ramPi.fault),"%s",rosFault);
  }
  if (groundRun) {
    if (!ground.stopSent) {
      ground.stopMs=ground.quietSince=millis();
      ground.stopSent=stopSent;
      ground.stopAck=driverAck;
      if (stopSent) for (int i=0;i<2;++i) ground.stopI2c[i]=mkeChannelError[i];
    } else {
      ground.stopAck &= driverAck;
      if (stopSent) for (int i=0;i<2;++i)
        if (!ground.stopI2c[i] && mkeChannelError[i]) ground.stopI2c[i]=mkeChannelError[i];
    }
    snprintf(ground.fault,sizeof(ground.fault),"%s",rosFault);
    if (!driverAck || (strcmp(rosFault,"NONE") && !ground.postStopOverspeed)) ground.phase=GroundPhase::FAULT;
    else if (ground.phase!=GroundPhase::VERIFY_STOP) ground.phase=GroundPhase::ABORTED;
  }
  if (floorRun) {
    if (!floorProbe.stopRecorded) {
      floorProbe.stopRecorded=true;
      floorProbe.stopped=floorProbe.quiet=millis();
      floorProbe.stopSent=stopSent;
      floorProbe.stopAck=driverAck;
    } else floorProbe.stopAck &= driverAck;
    if (strcmp(rosFault,"NONE") && strcmp(rosFault,"STARTUP_ESTOP") && !strcmp(floorProbe.fault,"NONE"))
      snprintf(floorProbe.fault,sizeof(floorProbe.fault),"%s",rosFault);
    if (!strcmp(floorProbe.fault,"NONE") && (!driverAck || floorProbe.phase!=FloorProbePhase::VERIFY_STOP))
      snprintf(floorProbe.fault,sizeof(floorProbe.fault),"%s",driverAck?"FLOOR_ABORTED":"FLOOR_STOP_I2C");
    if (strcmp(floorProbe.fault,"NONE")) snprintf(rosFault,sizeof(rosFault),"%s",floorProbe.fault);
    floorProbe.phase=floorProbe.stopAck?FloorProbePhase::VERIFY_STOP:FloorProbePhase::FAULT;
  }
  if(startTrace.active && !startTrace.frozen) {
    appendStartTrace("END",millis(),'-',0,0,0,-1,rosFault);
    startTrace.frozen=true;startTrace.capturing=false;
  }
}

void rosFaultStop(const char *why) {
  const bool followupGroundFault=ground.phase==GroundPhase::VERIFY_STOP && ground.postStopOverspeed &&
    !strcmp(ground.fault,"GROUND_OVERSPEED");
  if (calVel.armed()) calVel.preserveFault(why,millis());
  if (bench.active && bench.velTrial) bench.preservePiFault(why,millis());
  appendStartTrace("FAULT",millis(),'-',0,0,0,-1,why);
  if (bench.active && (bench.directB || bench.closedLoop) && mkeLastError) bench.i2cError = mkeLastError;
  if (bench.active) bench.state = "FAULT";
  if (!followupGroundFault) snprintf(rosFault, sizeof(rosFault), "%s",
    floorProbe.owns() && strcmp(floorProbe.fault,"NONE")?floorProbe.fault:why);
  const uint8_t error = mkeLastError;
  rosStop(true);
  if (followupGroundFault) ground.phase=GroundPhase::FAULT;
  if (error) mkeLastError = error;
  // No unsolicited fault packet: existing host accepts ONLY ENC packets.
  Serial.printf("[ROS FAULT] %s\n", rosFault); // USB debug only.
}

void faultAckReply(uint32_t seq, const char *reason) {
  const CommandPort previous = commandPort;
  commandPort = CommandPort::PiUart;
  char reply[128];
  if (reason) {
    lastRejectSeq = seq;
    snprintf(lastRejectCode, sizeof(lastRejectCode), "%s", reason);
    snprintf(reply, sizeof(reply), "NACK,%lu,%s\n", (unsigned long)seq, reason);
  } else {
    const char *acknowledged = faultAck.fault[0] ? faultAck.fault : "PROFILE_NOT_STARTED";
    snprintf(reply, sizeof(reply), "ACK,%lu,FAULT_ACK,%s,ESTOP_1\n", (unsigned long)seq, acknowledged);
    Serial.printf("[FAULT_ACK] seq=%lu %s acknowledged; ESTOP=1\n", (unsigned long)seq, acknowledged);
  }
  queueRosReply(reply);
  commandPort = previous;
}

const char *faultAckGuard() {
  const char *expected = faultAck.fault[0] ? faultAck.fault : "PROFILE_NOT_STARTED";
  if (!FaultAckState::ackable(rosFault) || strcmp(rosFault, expected)) return "FAULT_ACK_FAULT_MISMATCH";
  if (!rosEStop) return "FAULT_ACK_ESTOP_REQUIRED";
  if (usbBenchOwner) return "FAULT_ACK_OWNER";
  if (armed || motion.mode != Mode::IDLE || rosMotionActive || bench.active || calVel.armed() || ground.owns())
    return "FAULT_ACK_ACTIVE";
  if (rosLeftMps != 0 || rosRightMps != 0 || pidOutput[0] || pidOutput[1] ||
      wheels[0].output != 0 || wheels[1].output != 0 || mkeLastPwm[0] || mkeLastPwm[1])
    return "FAULT_ACK_OUTPUT_NOT_ZERO";
  if (pTrialOverride || pTrialSide != -1) return "FAULT_ACK_RAM_NOT_RESTORED";
  if (!mkeOK || mkeLastError || motor.lastError() || mkeChannelError[0] || mkeChannelError[1] || stopError)
    return "FAULT_ACK_DRIVER_ERROR";
  if (!validControl(control) || wheelDiameterM != .065f || wheelTrackM != .25f ||
      motorASign != 1 || motorBSign != -1 || (encLSign != 1 && encLSign != -1) ||
      (encRSign != 1 && encRSign != -1) || (pidLeftSign != 1 && pidLeftSign != -1) || pidRightSign != -1)
    return "FAULT_ACK_CONFIG";
  return nullptr;
}

const char *faultAckVin() {
  const float vin = motor.getVin() / 1000.0f;
  mkeLastError = motor.lastError();
  if (mkeLastError) return "FAULT_ACK_VIN_I2C";
  if (!isfinite(vin) || vin < 8.0f || vin > 12.9f) return "FAULT_ACK_VIN_RANGE";
  rosVin = vin;
  return nullptr;
}

void serviceFaultAck() {
  if (!faultAck.active) return;
  const uint32_t age = millis() - faultAck.startedMs;
  const char *reason = faultAckGuard();
  int32_t l, r; counts(l, r);
  uint32_t activityL, activityR; encoderActivity(activityL, activityR);
  if (!reason && (l != faultAck.left || r != faultAck.right ||
      activityL != faultAck.activityL || activityR != faultAck.activityR))
    reason = "FAULT_ACK_ENCODER_MOVING";
  if (!reason && (!stopSent || stopError)) reason = "FAULT_ACK_STOP_UNCONFIRMED";
  if (!reason && age > FAULT_ACK_MAX_MS) reason = "FAULT_ACK_TIMEOUT";
  if (!reason && age < FAULT_ACK_QUIET_MS) return;
  if (!reason) reason = faultAckVin(); // Fresh I2C read; never accept the TEL VIN cache.
  // Catch encoder activity during the final I2C transaction, including cancelling +/- ticks.
  encoderActivity(activityL, activityR);
  if (!reason && (activityL != faultAck.activityL || activityR != faultAck.activityR))
    reason = "FAULT_ACK_ENCODER_MOVING";
  if (!reason && millis() - faultAck.startedMs > FAULT_ACK_MAX_MS) reason = "FAULT_ACK_TIMEOUT";
  faultAck.active = false;
  if (!reason) snprintf(rosFault, sizeof(rosFault), "%s", "NONE");
  faultAckReply(faultAck.seq, reason);
}
