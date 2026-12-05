#include "firmware_state.h"
#include "encoder.h"
#include "motor_bus.h"
#include "safety.h"
#include "uart.h"
#include "floor_probe.h"

#include <MKE_I2C_MotorDriver.h>

// Only executeRosLine authorizes external requests. Legacy HOLD scenarios
// can exercise this state machine directly in host simulations.
void beginGroundTrial(uint32_t seq, uint32_t pulsePwm, int loadedSide, uint32_t holdPwm) {
  rosStop(true);
  if (!stopSent || stopError) {rosFaultStop("MKE_STOP_I2C_ERROR");return;}
  if (faultAckVin()) {
    rosFaultStop(mkeLastError?"MKE_I2C_ERROR":"MOTOR_VIN_OUT_OF_RANGE");return;
  }
  ground=GroundTest{};
  ground.vinAt=millis();ground.vinMv=lroundf(rosVin*1000);ground.vinI2c=0;
  ground.pulsePwm=pulsePwm;
  ground.loadedSide=loadedSide;ground.holdPwm=holdPwm;
  ground.run=ground.heartbeatSeq=seq;
  ground.phase=GroundPhase::READY;
  counts(ground.last[0],ground.last[1]);
  encoderActivity(ground.activity[0],ground.activity[1]);
  ground.quietSince=rosLastVelocityMs=millis();
  snprintf(rosFault,sizeof(rosFault),"%s","NONE");
}

void groundWritePwm(GroundSample &row, int left, int right, uint32_t elapsed) {
  row.requested[0]=left;row.requested[1]=right;
  VelTraceRow ack;
  const bool sent=writeMkeChannels(left,right,GROUND_LEASE_MS,&ack);
  for (int i=0;i<2;++i) {
    row.applied[i]=ack.wheel[i].applied;row.i2c[i]=ack.wheel[i].i2c;
    if (row.applied[i]) row.driveMs[i]=ground.leaseMs[i];
    if (!ground.loaded() && (row.phase==GroundPhase::ACTIVE || row.handoff) && row.requested[i]>=GROUND_PI_MAX_PWM[i])
      row.pwmFlags[i]|=GROUND_AT_CAP;
  }
  if (sent) {pidOutput[0]=left;pidOutput[1]=right;pidSampleMs=elapsed;}
  if (sent && ground.loaded() && (!elapsed || row.handoff)) ground.loadedAckAt=millis();
  if (!sent && ground.active()) rosFaultStop("MKE_I2C_ERROR");
}

bool groundStartupVin(GroundSample &row) {
  row.vinMv=motor.getVin();
  row.vinI2c=mkeLastError=motor.lastError();
  row.vinAt=millis();
  ground.vinAt=row.vinAt;ground.vinMv=row.vinMv;ground.vinI2c=row.vinI2c;
  if (row.vinI2c) {rosFaultStop("MKE_I2C_ERROR");return false;}
  if (row.vinMv<8000 || row.vinMv>12900) {rosFaultStop("MOTOR_VIN_OUT_OF_RANGE");return false;}
  if ((ground.breaking() || ground.holding()) && row.vinMv+GROUND_MAX_VIN_DROP_MV<=ground.pulseVinMv) {
    rosFaultStop(ground.holding()?"LOADED_HOLD_VIN_SAG":"GROUND_BREAKAWAY_VIN_SAG");return false;
  }
  rosVin=row.vinMv*.001f;
  return true;
}

void serviceGroundTest() {
  uint32_t now=millis();
  const bool verifying=ground.phase==GroundPhase::VERIFY_STOP;
  const bool breaking=ground.breaking();
  if (!verifying && now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("CMD_TIMEOUT_500MS");return;
  }
  if ((ground.active() && (rosEStop || !rosMotionActive)) ||
      (!ground.active() && (!rosEStop || rosMotionActive))) {
    rosFaultStop("GROUND_CONTROL_STATE");return;
  }
  if (ground.active() && now-ground.started>=GROUND_DRIVE_MS) {
    rosFaultStop("GROUND_DEADLINE");return;
  }
  if (breaking && now-ground.started>=GROUND_PULSE_MS) {
    rosFaultStop("GROUND_BREAKAWAY_NO_PROGRESS");return;
  }
  if (ground.holding() && now-ground.handoffAt>=LOADED_STOP_AT_MS) {
    const int side=ground.loadedSide;
    if (now-ground.handoffAt>=LOADED_HOLD_LIMIT_MS-I2C_TIMEOUT_MS) {rosFaultStop("LOADED_HOLD_TIMEOUT");return;}
    if (now-ground.leaseStart[side]>=ground.leaseMs[side]) {rosFaultStop("GROUND_LEASE_GAP");return;}
    if (now-ground.progress[side]>=LOADED_PROGRESS_MS) {rosFaultStop("LOADED_NO_PROGRESS");return;}
    ground.phase=GroundPhase::VERIFY_STOP;rosStop(true);return;
  }
  if (verifying && now-ground.stopMs>=GROUND_STOP_MS) {
    rosFaultStop("GROUND_STOP_UNCONFIRMED");return;
  }
  if (ground.active() && !breaking && !ground.loaded() && now-rosLastVinCheckMs>=500) {
    rosLastVinCheckMs=now;
    GroundSample vin;
    if (!groundStartupVin(vin)) return;
    now=millis();
    if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return;}
    if (now-ground.started>=GROUND_DRIVE_MS) {rosFaultStop("GROUND_DEADLINE");return;}
  }
  int32_t count[2];
  uint32_t activity[2];
  if (ground.phase!=GroundPhase::READY &&
      now-ground.sample<(breaking?GROUND_PULSE_SAMPLE_MS:ROS2_ENCODER_PERIOD_MS)) return;
  counts(count[0],count[1]);
  encoderActivity(activity[0],activity[1]);
  const bool changed=count[0]!=ground.last[0] || count[1]!=ground.last[1] ||
    activity[0]!=ground.activity[0] || activity[1]!=ground.activity[1];
  if (ground.phase==GroundPhase::READY) {
    if (changed) {rosFaultStop("GROUND_NOT_STATIONARY");return;}
    if (now-ground.quietSince<GROUND_QUIET_MS) return;
    auto &pulse=groundTrace[ground.count++];
    pulse=GroundSample{};pulse.at=now;pulse.phase=GroundPhase::READY;
    if (!groundStartupVin(pulse)) return;
    ground.pulseVinMv=pulse.vinMv;
    counts(count[0],count[1]);
    encoderActivity(activity[0],activity[1]);
    if (count[0]!=ground.last[0] || count[1]!=ground.last[1] ||
        activity[0]!=ground.activity[0] || activity[1]!=ground.activity[1]) {
      rosFaultStop("GROUND_NOT_STATIONARY");return;
    }
    now=millis();
    if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return;}
    ground.started=ground.sample=rosMotionStartMs=rosLastVinCheckMs=now;
    for (int i=0;i<2;++i) {ground.origin[i]=count[i];ground.progress[i]=now;}
    ground.phase=GroundPhase::BREAKAWAY;
    rosMotionActive=true;rosEStop=false;
    if (!ground.loaded()) rosLeftMps=rosRightMps=GROUND_TARGET;
    pulse.at=now;pulse.phase=ground.phase;pulse.estop=false;
    groundWritePwm(pulse,ground.loadedSide==1?0:ground.pulsePwm,ground.loadedSide==0?0:ground.pulsePwm,0);
    return;
  }
  const uint32_t elapsed=now-ground.sample;
  if (elapsed>200 || ground.count>=GROUND_TRACE_CAPACITY) {
    rosFaultStop("GROUND_SAMPLE_TIMING");return;
  }
  ground.sample=now;
  const float dt=elapsed*.001f;
  auto &row=groundTrace[ground.count++];
  row=GroundSample{};row.at=now;row.phase=ground.phase;row.estop=rosEStop;
  if (!ground.loaded()) {row.vinAt=ground.vinAt;row.vinMv=ground.vinMv;row.vinI2c=ground.vinI2c;}
  const int signs[]={encLSign*pidLeftSign,encRSign*pidRightSign};
  int32_t delta[2];
  for (int i=0;i<2;++i) {
    delta[i]=(int32_t)(((uint32_t)count[i]-(uint32_t)ground.last[i])*(uint32_t)signs[i]);
    row.ticks[i]=(int32_t)(((uint32_t)count[i]-(uint32_t)ground.origin[i])*(uint32_t)signs[i]);
    row.raw[i]=delta[i]*metresPerTick(i,wheelDiameterM)/dt;
    const float previous=ground.count>1?groundTrace[ground.count-2].filtered[i]:0;
    row.filtered[i]=previous+dt/(.1f+dt)*(row.raw[i]-previous);
    if (!verifying) {
      pidRawMps[i]=row.raw[i];pidMeasuredMps[i]=row.filtered[i];pidDelta[i]=delta[i];
    }
    ground.last[i]=count[i];ground.activity[i]=activity[i];
  }
  const float l=row.ticks[0]*metresPerTick(0,wheelDiameterM), r=row.ticks[1]*metresPerTick(1,wheelDiameterM);
  const float maxTravel=ground.loaded()?LOADED_MAX_DISTANCE:GROUND_MAX_DISTANCE;
  if (fabsf(l)>=maxTravel || fabsf(r)>=maxTravel) {
    rosFaultStop("GROUND_DISTANCE_LIMIT");return;
  }
  if (ground.loaded()) {
    if (fabsf(row.ticks[1-ground.loadedSide])>5) {rosFaultStop("LOADED_OTHER_WHEEL_MOVED");return;}
  } else if (fabsf(l-r)>GROUND_MAX_IMBALANCE) {rosFaultStop("GROUND_DISTANCE_SKEW");return;}
  for (int i=0;i<2;++i) {
    if ((!ground.loaded() || i==ground.loadedSide) && (delta[i]<=-2 || row.ticks[i]<=-3)) {
      rosFaultStop(i?"GROUND_RIGHT_DIRECTION":"GROUND_LEFT_DIRECTION");return;
    }
    if (fabsf(row.raw[i])>=GROUND_MAX_RAW || fabsf(row.filtered[i])>=GROUND_MAX_FILTERED) {
      if (!verifying || !ground.loaded() || ground.holdPwm || !ground.stopAck) {
        rosFaultStop("GROUND_OVERSPEED");return;
      }
      if (!ground.postStopOverspeed) {
        // Keep the fault and retry STOP once, then observe encoder quiet with DRIVE locked out.
        ground.postStopOverspeed=true;
        rosFaultStop("GROUND_OVERSPEED");
        ground.quietSince=millis();
        return;
      }
    }
  }
  if (verifying) {
    if (changed) ground.quietSince=now;
    if (ground.stopAck && now-ground.quietSince>=GROUND_QUIET_MS) {
      ground.encoderStopConfirmed=true;
      ground.phase=ground.postStopOverspeed?GroundPhase::FAULT:GroundPhase::DONE;
    }
    return;
  }
  if (ground.loaded()) {
    const int side=ground.loadedSide;
    row.loadedCovered=(int32_t)(now-elapsed-ground.loadedAckAt)>=0 &&
      now-ground.leaseStart[side]<ground.leaseMs[side];
    if (ground.holding()) {
      if (row.ticks[side]-ground.progressTicks[side]>=2) {
        ground.progress[side]=now;ground.progressTicks[side]=row.ticks[side];
      }
      row.noProgressMs[side]=now-ground.progress[side];
      if (row.noProgressMs[side]>=LOADED_PROGRESS_MS) {
        row.pwmFlags[side]|=GROUND_STALLED;rosFaultStop("LOADED_NO_PROGRESS");return;
      }
      if (!groundStartupVin(row)) return;
      now=millis();
      if (now-ground.handoffAt>=LOADED_HOLD_LIMIT_MS-I2C_TIMEOUT_MS) {rosFaultStop("LOADED_HOLD_TIMEOUT");return;}
      if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return;}
      if (now-ground.progress[side]>=LOADED_PROGRESS_MS) {
        row.pwmFlags[side]|=GROUND_STALLED;rosFaultStop("LOADED_NO_PROGRESS");return;
      }
      if (now-ground.handoffAt>=LOADED_STOP_AT_MS) {
        if (now-ground.leaseStart[side]>=ground.leaseMs[side]) {rosFaultStop("GROUND_LEASE_GAP");return;}
        ground.phase=GroundPhase::VERIFY_STOP;rosStop(true);return;
      }
      groundWritePwm(row,side?0:ground.holdPwm,side?ground.holdPwm:0,elapsed);
      return;
    }
  }
  const float quantum[]={metresPerTick(0,wheelDiameterM)/dt,metresPerTick(1,wheelDiameterM)/dt};
  const bool bothRolling=elapsed<=100 && delta[0]>=2 && delta[1]>=2;
  const auto sustainEligible = [&](int i) {
    return bothRolling && !ground.sustainUsed[i] &&
      std::max(row.raw[i],row.filtered[i])+quantum[i]<=GROUND_TARGET;
  };
  if (breaking) {
    const auto pulseCovers=[](uint32_t at, uint32_t margin) {
      for (int i=0;i<2;++i) {
        if (ground.loaded() && i!=ground.loadedSide) continue;
        const uint32_t age=at-ground.leaseStart[i];
        if (age>=ground.leaseMs[i] || margin>ground.leaseMs[i]-age) return false;
      }
      return true;
    };
    // Keep logging late counts, but qualify only while both startup commands still cover the sample.
    const bool withinLease=pulseCovers(now,0);
    bool qualified=withinLease;
    for (int i=0;i<2;++i) {
      if (ground.loaded() && i!=ground.loadedSide) continue;
      if (!ground.loaded() && (row.raw[i]>1.25f*GROUND_TARGET || row.filtered[i]>1.25f*GROUND_TARGET)) {
        rosFaultStop("GROUND_COAST");return;
      }
      ground.pulseSamples[i]=(withinLease && elapsed<=50 && delta[i]>=2)?ground.pulseSamples[i]+1:0;
      qualified &= ground.pulseSamples[i]>=2 && row.ticks[i]>=6;
    }
    if (!groundStartupVin(row)) return;
    now=millis();
    if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("CMD_TIMEOUT_500MS");return;}
    if (now-ground.started>=GROUND_PULSE_MS) {rosFaultStop("GROUND_BREAKAWAY_NO_PROGRESS");return;}
    if (!qualified) {
      if (ground.trimmed) rosFaultStop(withinLease?"GROUND_BREAKAWAY_NO_PROGRESS":"GROUND_LEASE_GAP");
      return;
    }
    if (ground.loaded()) {
      const int side=ground.loadedSide;
      row.handoff=true;
      if (!ground.holdPwm) {ground.phase=GroundPhase::VERIFY_STOP;rosStop(true);return;}
      if (!pulseCovers(now,I2C_TIMEOUT_MS)) {
        row.handoff=false;rosFaultStop("GROUND_LEASE_GAP");return;
      }
      ground.phase=GroundPhase::HOLD;
      ground.handoffAt=ground.progress[side]=now;
      ground.progressTicks[side]=row.ticks[side];
      groundWritePwm(row,side?0:ground.holdPwm,side?ground.holdPwm:0,elapsed);
      return;
    }
    if (ground.pulsePwm==GROUND_PULSE_MAX_PWM && !ground.trimmed && sustainEligible(0) && sustainEligible(1)) {
      if (!pulseCovers(now,GROUND_PULSE_SAMPLE_MS+I2C_TIMEOUT_MS)) {rosFaultStop("GROUND_LEASE_GAP");return;}
      ground.trimmed=row.trimmed=true;
      // Lower torque once while keeping the original START epoch and hard deadline.
      groundWritePwm(row,(GROUND_PULSE_MAX_PWM+GROUND_PI_MAX_PWM[0])/2,
                     (GROUND_PULSE_MAX_PWM+GROUND_PI_MAX_PWM[1])/2,elapsed);
      return;
    }
    if (!pulseCovers(now,I2C_TIMEOUT_MS)) {rosFaultStop("GROUND_LEASE_GAP");return;}
    int handoffPwm[2];
    for (int i=0;i<2;++i) {
      auto &w=wheels[i];
      const WheelConfig gains;
      // Retain available torque at handoff only while both encoders confirm rolling below target.
      const int limit=sustainEligible(i)?GROUND_PI_MAX_PWM[i]:GROUND_PI_FF[i];
      handoffPwm[i]=std::min((int)ground.pulsePwm,limit);
      if (handoffPwm[i]>GROUND_PI_FF[i]) {
        ground.sustainUsed[i]=true;row.pwmFlags[i]|=GROUND_SUSTAIN;
      }
      w.direction=1;w.reference=GROUND_TARGET;w.tracking=true;w.output=handoffPwm[i];
      w.measured=w.previous=row.filtered[i];
      w.trialPreviousRaw=row.raw[i];
      const float lead=std::max(w.measured,row.raw[i]-quantum[i]);
      // Start PI from the capped sustaining command, with the corresponding signed P.
      const float cap=GROUND_PI_MAX_PWM[i];
      w.integral=constrain(w.output-GROUND_PI_FF[i]-gains.kp*(GROUND_TARGET-lead),-cap,cap);
      w.driveSince=ground.started;
      w.progressSince=w.trialLastTickMs=now;
      ground.progress[i]=now;ground.progressTicks[i]=row.ticks[i];
    }
    ground.phase=GroundPhase::ACTIVE;
    ground.handoffAt=now;
    row.handoff=true;
    groundWritePwm(row,handoffPwm[0],handoffPwm[1],elapsed);
    return;
  }
  if (fabsf(row.filtered[0]-row.filtered[1])>.030f) {
    if (!ground.skew) {ground.skew=true;ground.skewSince=now;}
    else if (now-ground.skewSince>=150) {rosFaultStop("GROUND_SPEED_SKEW");return;}
  } else ground.skew=false;
  for (int i=0;i<2;++i) {
    if (row.ticks[i]-ground.progressTicks[i]>=2) {
      ground.progress[i]=now;ground.progressTicks[i]=row.ticks[i];
    }
    row.noProgressMs[i]=now-ground.progress[i];
  }
  int pwm[2];
  for (int i=0;i<2;++i) {
    const char *stall=i?"GROUND_RIGHT_NO_PROGRESS":"GROUND_LEFT_NO_PROGRESS";
    if (row.noProgressMs[i]>=GROUND_PROGRESS_MS) {
      row.pwmFlags[i]|=GROUND_STALLED;rosFaultStop(stall);return;
    }
    WheelConfig cfg;
    cfg.minimum=GROUND_PI_FF[i];cfg.maximum=GROUND_PI_MAX_PWM[i];cfg.kv=0;
    auto &w=wheels[i];
    const float prior=w.output, integral=w.integral;
    if (!w.tracking) {rosFaultStop("GROUND_CONTROL_STATE");return;}
    w.coastQuantum=quantum[i];
    w.step(cfg,GROUND_TARGET,row.raw[i],delta[i],dt,now,100,120,true,GROUND_PI_FF[i]);
    if (w.trialRestartUsed) {row.pwmFlags[i]|=GROUND_STALLED;rosFaultStop(stall);return;}
    if (w.overspeedCoast) {rosFaultStop("GROUND_COAST");return;}
    row.piDeciPwm[i]=lroundf(10*(w.feedforwardPwm+w.proportionalPwm+w.integral));
    if (delta[i]<2) {
      w.integral=integral;
      if (w.output>prior) {row.pwmFlags[i]|=GROUND_HELD;w.output=prior;}
    }
    if (now-ground.handoffAt<GROUND_SUSTAIN_MS && sustainEligible(i)) {
      const float support=std::min(w.upperPwm,(float)ground.pulsePwm);
      if (lroundf(support)>lroundf(w.output)) {
        // A single increase within the normal slew/cap while rolling; no lift from zero ticks.
        w.output=support;
        w.integral=std::max(-cfg.maximum,std::min(cfg.maximum,support-w.feedforwardPwm-w.proportionalPwm));
        ground.sustainUsed[i]=true;row.pwmFlags[i]|=GROUND_SUSTAIN;
      }
    }
    pwm[i]=(int)lroundf(w.output);
    if (pwm[i]<=0) {rosFaultStop("GROUND_ZERO_PWM");return;}
  }
  // Reserve distance for sampling, STOP writes and mechanical runoff.
  if (std::max(l,r)>=GROUND_GOAL) {
    ground.phase=GroundPhase::VERIFY_STOP;rosStop(true);return;
  }
  groundWritePwm(row,pwm[0],pwm[1],elapsed);
}

void serviceFloorProbe() {
  auto &p=floorProbe;
  uint32_t now=millis();
  const bool verifying=p.phase==FloorProbePhase::VERIFY_STOP;
  if (verifying && now-p.stopped>=FLOOR_PROBE_STOP_MS) {
    rosFaultStop("FLOOR_STOP_UNCONFIRMED");p.phase=FloorProbePhase::FAULT;return;
  }
  if (!verifying && now-p.heartbeat>=ROS2_CMD_TIMEOUT_MS) {rosFaultStop("FLOOR_HEARTBEAT_TIMEOUT");return;}
  const bool running=p.phase==FloorProbePhase::ACTIVE || p.phase==FloorProbePhase::PULSE_COAST;
  if ((running && (rosEStop || !rosMotionActive)) ||
      (!running && (!rosEStop || rosMotionActive))) {rosFaultStop("FLOOR_STATE");return;}
  const auto refreshVin=[&]() {
    if (faultAckVin() || (p.baselineVin>0 && rosVin+.75f<=p.baselineVin)) {rosFaultStop("FLOOR_VIN");return false;}
    p.vinAt=millis();return true;
  };
  const auto drive=[&](FloorProbeRow &row,uint8_t mask) {
    for (int i=0;i<2;++i) {
      if (!(mask&(1u<<i))) continue;
      const uint32_t sent=millis(), age=sent-p.started, hbAge=sent-p.heartbeat;
      const uint32_t leaseAge=sent-p.leaseStart[i];
      if (hbAge>=ROS2_CMD_TIMEOUT_MS-I2C_TIMEOUT_MS) {rosFaultStop("FLOOR_HEARTBEAT_TIMEOUT");return;}
      const int other=1-i;
      if (age>=p.deadline()-I2C_TIMEOUT_MS ||
          (p.adaptive() && p.leaseMs[other] && sent-p.leaseStart[other]>=p.leaseMs[other]) ||
          (p.leaseMs[i] && (leaseAge>=p.leaseMs[i] || p.leaseMs[i]-leaseAge<=I2C_TIMEOUT_MS))) {
        rosFaultStop("FLOOR_LEASE_MARGIN");return;
      }
      const uint32_t maxTimer=std::min(FLOOR_PROBE_LEASE_MS,
        std::min(p.deadline()-age,ROS2_CMD_TIMEOUT_MS-hbAge)-I2C_TIMEOUT_MS);
      if (p.shortPulse() && maxTimer<p.shortPulseMs) {rosFaultStop("FLOOR_LEASE_MARGIN");return;}
      const uint32_t timer=p.shortPulse()?(uint32_t)p.shortPulseMs:maxTimer;
      const int pwm=row.requested[i];
      const bool changed=pwm!=mkeLastPwm[i];
      row.lease[i]=timer;row.writes|=1<<i;
      if (p.shortPulse()) p.leaseStart[i]=sent;
      if (!i) motor.motorA_CW(pwm,timer);
      else motor.motorB_CCW(-pwm,timer);
      row.i2c[i]=mkeChannelError[i]=mkeLastError=motor.lastError();
      const uint32_t ack=millis();
      row.acknowledged[i]=mkeLastPwm[i]=mkeLastError?0:pwm;
      if (mkeLastError) {rosFaultStop("FLOOR_DRIVE_I2C");return;}
      if (p.shortPulse()) p.leaseAck[i]=ack;
      if (ack-sent>I2C_TIMEOUT_MS) {rosFaultStop("FLOOR_I2C_TIMING");return;}
      p.leaseStart[i]=sent;p.leaseAck[i]=ack;p.leaseMs[i]=timer;pidOutput[i]=abs(pwm);
      if (changed) p.adjusted[i]=sent;
    }
  };

  int32_t raw[2];uint32_t activity[2];
  counts(raw[0],raw[1]);encoderActivity(activity[0],activity[1]);
  const bool changed=raw[0]!=p.last[0] || raw[1]!=p.last[1] || activity[0]!=p.activity[0] || activity[1]!=p.activity[1];
  if (p.phase==FloorProbePhase::READY) {
    if (changed) {rosFaultStop("FLOOR_NOT_STATIONARY");return;}
    if (now-p.quiet<FLOOR_PROBE_QUIET_MS || p.heartbeatSeq==p.run) return;
    if (!refreshVin()) return;
    counts(raw[0],raw[1]);encoderActivity(activity[0],activity[1]);
    if (raw[0]!=p.last[0] || raw[1]!=p.last[1] || activity[0]!=p.activity[0] || activity[1]!=p.activity[1]) {
      rosFaultStop("FLOOR_NOT_STATIONARY");return;
    }
    now=millis();
    p.started=p.sample=p.progress[0]=p.progress[1]=now;p.baselineVin=rosVin;
    p.phase=FloorProbePhase::ACTIVE;rosEStop=false;rosMotionActive=true;
    auto &row=floorProbeTrace[p.count++];row=FloorProbeRow{};row.at=now;row.phase=p.phase;
    const int startPwm=p.adaptive()?std::min((int)p.pwm,60):(int)p.pwm;
    row.requested[0]=startPwm*motorASign;row.requested[1]=startPwm*motorBSign;
    row.reason[0]=row.reason[1]=FloorPwmReason::START;
    drive(row,3);return;
  }

  if (p.shortPulse() && p.phase==FloorProbePhase::ACTIVE) {
    for (int i=0;i<2;++i) {
      if (!p.pulseDone[i] && p.leaseMs[i]==p.shortPulseMs &&
          p.leaseAck[i]-p.leaseStart[i]<=I2C_TIMEOUT_MS &&
          now-p.leaseAck[i]>=p.leaseMs[i]) {
        p.pulseDone[i]=true;
      }
    }
    if (p.pulseDone[0] && p.pulseDone[1]) {
      p.phase=FloorProbePhase::PULSE_COAST;
      p.pulseCoastAt=now;
    }
  }

  const uint32_t elapsed=now-p.sample;
  if (elapsed<FLOOR_PROBE_SAMPLE_MS) {
    if (p.shortPulse() && !verifying && now-p.started>=p.deadline())
      rosFaultStop("FLOOR_NO_PROGRESS");
    return;
  }
  if (elapsed>(verifying?100u:50u) || p.count>=FLOOR_PROBE_TRACE_CAPACITY) {
    rosFaultStop("FLOOR_SAMPLE_TIMING");
    if (verifying) p.phase=FloorProbePhase::FAULT;
    return;
  }
  p.sample=now;
  auto &row=floorProbeTrace[p.count++];row=FloorProbeRow{};row.at=now;row.phase=p.phase;
  const float dt=elapsed*.001f;
  const int signs[]={encLSign*pidLeftSign,encRSign*pidRightSign};
  const auto &previous=floorProbeTrace[p.count-2];
  uint32_t window=p.count-2;
  if (p.adaptive()) {
    while (window && now-floorProbeTrace[window-1].at<=100) --window;
    row.estimateMs=now-floorProbeTrace[window].at;
  }
  float distance[2];int32_t delta[2];
  for (int i=0;i<2;++i) {
    delta[i]=(int32_t)(((uint32_t)raw[i]-(uint32_t)p.last[i])*(uint32_t)signs[i]);
    row.ticks[i]=(int32_t)(((uint32_t)raw[i]-(uint32_t)p.origin[i])*(uint32_t)signs[i]);
    const float scale=metresPerTick(i,wheelDiameterM);
    distance[i]=row.ticks[i]*scale;row.raw[i]=delta[i]*scale/dt;
    row.filtered[i]=previous.filtered[i]+dt/(.1f+dt)*(row.raw[i]-previous.filtered[i]);
    if (p.adaptive())
      row.estimate[i]=((int64_t)row.ticks[i]-floorProbeTrace[window].ticks[i])*scale/(row.estimateMs*.001f);
    if (!verifying) {
      const uint32_t ref=p.shortPulse()?p.leaseAck[i]:p.leaseStart[i];
      const uint32_t age=p.shortPulse()?now-ref:(now>=ref?now-ref:0);
      row.lease[i]=age<p.leaseMs[i]?p.leaseMs[i]-age:0;
      row.acknowledged[i]=mkeLastPwm[i];row.i2c[i]=mkeChannelError[i];
      row.requested[i]=p.adaptive()?row.acknowledged[i]:p.pwm*(i?motorBSign:motorASign);
    } else row.reason[i]=FloorPwmReason::STOP;
    p.last[i]=raw[i];p.activity[i]=activity[i];
  }
  if (verifying && changed) p.quiet=now;
  const char *fault=nullptr;
  if (fabsf(distance[0])>=FLOOR_PROBE_LIMIT || fabsf(distance[1])>=FLOOR_PROBE_LIMIT) fault="FLOOR_DISTANCE_LIMIT";
  else if (delta[0]<=-2 || delta[1]<=-2 || row.ticks[0]<=-3 || row.ticks[1]<=-3) fault="FLOOR_DIRECTION";
  else if (fabsf(distance[0]-distance[1])>FLOOR_PROBE_SKEW) fault="FLOOR_WHEEL_SKEW";
  else if (fabsf(row.raw[0])>=FLOOR_PROBE_RAW || fabsf(row.raw[1])>=FLOOR_PROBE_RAW ||
           fabsf(row.filtered[0])>=FLOOR_PROBE_FILTERED || fabsf(row.filtered[1])>=FLOOR_PROBE_FILTERED) fault="FLOOR_OVERSPEED";
  if (fault && !strcmp(p.fault,"NONE")) {
    row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
    rosFaultStop(fault);return;
  }
  if (verifying) {
    if (p.stopAck && now-p.quiet>=FLOOR_PROBE_QUIET_MS) {
      p.encoderQuiet=true;p.phase=strcmp(p.fault,"NONE")?FloorProbePhase::FAULT:FloorProbePhase::DONE;
    }
    return;
  }
  if (now-p.started>=p.deadline()) {
    rosFaultStop((p.stage==1 || p.stage==3)?"FLOOR_NO_PROGRESS":"FLOOR_DEADLINE_OR_LEASE");return;
  }
  for (int i=0;i<2;++i) {
    if (!row.lease[i] && !(p.shortPulse() && p.pulseDone[i])) {
      rosFaultStop(p.shortPulse()?"FLOOR_LEASE_EXPIRED":(p.stage==1?"FLOOR_NO_PROGRESS":"FLOOR_DEADLINE_OR_LEASE"));return;
    }
  }
  if (p.stage==1) {
    bool qualified=true;
    const int minDelta=p.version==2?1:2;
    for (int i=0;i<2;++i) {
      p.consecutive[i]=delta[i]>=minDelta?p.consecutive[i]+1:0;
      qualified &= p.consecutive[i]>=2 && row.ticks[i]>=6;
    }
    if (!qualified) return;
  } else if (p.stage==3) {
    // Qualify each wheel independently. Encoder samples cannot prove simultaneous PWM or motion.
    for (int i=0;i<2;++i) {
      p.consecutive[i]=delta[i]>=2?p.consecutive[i]+1:0;
      if (p.consecutive[i]>=2) p.shortQualified[i]=true;
    }
    if (p.phase!=FloorProbePhase::PULSE_COAST) return;
    if (!p.shortQualified[0] || !p.shortQualified[1] || row.ticks[0]<6 || row.ticks[1]<6) {
      row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
      rosFaultStop("FLOOR_NO_PROGRESS");return;
    }
  } else {
    for (int i=0;i<2;++i) {
      if (delta[i]>0) p.lastForward[i]=now;
      if ((int64_t)row.ticks[i]-p.progressTicks[i]>=2) {
        p.progress[i]=now;p.progressTicks[i]=row.ticks[i];p.peerAtProgress[i]=row.ticks[1-i];
      }
      row.noProgressMs[i]=now-p.progress[i];
    }
    for (int i=0;i<2;++i) {
      const int peer=1-i;
      const bool peerMoving=p.adaptive() && row.noProgressMs[i]>=FLOOR_PROBE_PEER_STOP_MS &&
        row.noProgressMs[peer]<=50 && (int64_t)row.ticks[peer]-p.peerAtProgress[i]>=6;
      if (peerMoving || row.noProgressMs[i]>=FLOOR_PROBE_PROGRESS_MS) {
        row.reason[0]=row.reason[1]=peerMoving?FloorPwmReason::PEER_STOP:FloorPwmReason::STOP;
        rosFaultStop(i?"FLOOR_RIGHT_STALL":"FLOOR_LEFT_STALL");return;
      }
    }
    if (std::max(distance[0],distance[1])<FLOOR_PROBE_GOAL) {
      if (now-p.vinAt>=100 && !refreshVin()) return;
      if (!p.adaptive()) {
        if (now-p.started>=50 && (now-p.leaseStart[0]>=50 || now-p.leaseStart[1]>=50)) drive(row,3);
        return;
      }
      if (p.recoveryPending) {
        bool recovered=true;
        for (int i=0;i<2;++i)
          if (p.recoveryMask&(1u<<i)) recovered &= (int64_t)row.ticks[i]-p.recoveryOrigin[i]>=6;
        if (recovered && now-p.recoveryAt<=100) p.recoveryPending=false;
        else if (now-p.recoveryAt>=100) {
          row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
          rosFaultStop("FLOOR_RECOVERY_NO_PROGRESS");return;
        }
      }
      const bool bothSlow=row.estimateMs>=75 && row.ticks[0]>=6 && row.ticks[1]>=6 &&
        row.noProgressMs[0]>=FLOOR_PROBE_RECOVERY_WAIT_MS && row.noProgressMs[1]>=FLOOR_PROBE_RECOVERY_WAIT_MS &&
        std::max(fabsf(row.raw[0]),fabsf(row.raw[1]))<=.025f &&
        std::max(fabsf(row.estimate[0]),fabsf(row.estimate[1]))<=.025f;
      if (bothSlow && !p.recoveryUsed) {
        const bool eligible=now-p.lastForward[0]<75 && now-p.lastForward[1]<75 &&
          std::max(row.noProgressMs[0],row.noProgressMs[1])<=FLOOR_PROBE_PROGRESS_MS-100 &&
          now-p.started<=p.deadline()-100 && abs(row.acknowledged[0])<p.pwm && abs(row.acknowledged[1])<p.pwm;
        if (!eligible) {
          row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
          rosFaultStop("FLOOR_RECOVERY_UNAVAILABLE");return;
        }
        p.recoveryUsed=p.recoveryPending=true;p.recoveryAt=now;p.recoveryMask=3;
        for (int i=0;i<2;++i) {
          p.recoveryOrigin[i]=row.ticks[i];
          row.requested[i]=std::min((int)p.pwm,abs(row.acknowledged[i])+4)*(i?motorBSign:motorASign);
          row.reason[i]=FloorPwmReason::RECOVERY;
        }
        drive(row,3);return;
      }
      if (bothSlow && p.recoveryUsed && !p.recoveryPending) {
        row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
        rosFaultStop("FLOOR_RECOVERY_NO_PROGRESS");return;
      }
      if (!p.recoveryUsed && !p.recoveryPending && row.estimateMs>=75) {
        int slowSide=-1;
        for (int i=0;i<2;++i) {
          const bool singleSlow=row.ticks[i]>=6 && row.noProgressMs[i]>=FLOOR_PROBE_RECOVERY_WAIT_MS &&
            fabsf(row.raw[i])<=.025f && fabsf(row.estimate[i])<=.025f &&
            now-p.lastForward[i]<75 && row.noProgressMs[i]<=FLOOR_PROBE_PROGRESS_MS-100 &&
            now-p.started<=p.deadline()-100 && abs(row.acknowledged[i])<p.pwm;
          if (singleSlow) slowSide=i;
        }
        if (slowSide>=0) {
          const int peer=1-slowSide;
          p.recoveryUsed=p.recoveryPending=true;p.recoveryAt=now;p.recoveryMask=1u<<slowSide;
          p.recoveryOrigin[slowSide]=row.ticks[slowSide];
          row.requested[slowSide]=std::min((int)p.pwm,abs(row.acknowledged[slowSide])+4)*(slowSide?motorBSign:motorASign);
          row.reason[slowSide]=FloorPwmReason::RECOVERY;
          row.requested[peer]=row.acknowledged[peer];
          uint8_t rmask=1u<<slowSide;
          if (millis()-p.leaseStart[peer]>=50) {rmask|=1u<<peer;row.reason[peer]=FloorPwmReason::REFRESH;}
          else row.reason[peer]=FloorPwmReason::UNCHANGED;
          drive(row,rmask);return;
        }
      }
      uint8_t mask=0;
      for (int i=0;i<2;++i) {
        const int prior=abs(row.acknowledged[i]);
        const uint32_t dwell=now-p.adjusted[i];
        const float quantum=metresPerTick(i,wheelDiameterM)/dt;
        const bool rawLead=row.raw[i]>=.062f || (row.raw[i]>=.054f && row.raw[i]-previous.raw[i]>1.25f*quantum);
        const float rise=row.estimate[i]-previous.estimate[i];
        const bool rising=row.estimateMs>=75 && previous.estimateMs>=75 &&
          rise>1.25f*metresPerTick(i,wheelDiameterM)/(row.estimateMs*.001f);
        // shortcut: 75 ms motor response is provisional; measure it before claiming physical D2 completion.
        const float horizon=(row.estimateMs*.5f+FLOOR_PROBE_SAMPLE_MS+2*I2C_TIMEOUT_MS+75+(millis()-now))*.001f;
        const float projected=row.estimate[i]+(rising?rise/dt*horizon:0);
        const bool trendLead=rising && row.raw[i]>=std::max(FLOOR_PROBE_TARGET,row.estimate[i]) &&
          row.estimate[i]>=FLOOR_PROBE_TARGET-FLOOR_PROBE_DEADBAND && projected>FLOOR_PROBE_TARGET+FLOOR_PROBE_DEADBAND;
        const uint32_t trendDwell=(row.raw[i]>=.068f || projected>=FLOOR_PROBE_FILTERED)?50u:75u;
        const bool rollingSlow=delta[i]>=1 && row.ticks[i]>=6 && row.estimate[i]>0 &&
          row.noProgressMs[i]<FLOOR_PROBE_PEER_STOP_MS;
        const int peer=1-i;
        const bool skewLead=(int64_t)row.ticks[i]-(int64_t)row.ticks[peer]>=16 &&
          abs(row.acknowledged[peer])>=(int)p.pwm &&
          row.estimate[peer]<FLOOR_PROBE_TARGET-FLOOR_PROBE_DEADBAND;
        int requested=prior;
        if (prior<=(int)p.sustain[i] && trendLead && projected>=FLOOR_PROBE_FILTERED) {
          row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
          rosFaultStop("FLOOR_SPEED_PREDICTED");return;
        }
        if (prior<=(int)p.sustain[i] && row.estimateMs>=75 && row.estimate[i]>=.060f && rawLead) {
          row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
          rosFaultStop("FLOOR_SPEED_AT_SUSTAIN");return;
        }
        const uint32_t aboveDwell=row.estimate[i]>=.060f?50u:75u;
        if (delta[i]>=2 && dwell>=trendDwell && trendLead) {
          requested=std::max((int)p.sustain[i],prior-(projected>=FLOOR_PROBE_FILTERED?4:2));
          row.reason[i]=FloorPwmReason::TREND_TRIM;
          if (requested<prior) p.leadTrimUsed[i]=true;
        } else if (delta[i]>=2 && dwell>=25 && rawLead && !p.leadTrimUsed[i]) {
          requested=std::max((int)p.sustain[i],prior-2);row.reason[i]=FloorPwmReason::RAW_LEAD;
          if (requested<prior) p.leadTrimUsed[i]=true;
        } else if (delta[i]>=2 && dwell>=aboveDwell && row.estimateMs>=75 &&
                   (row.estimate[i]>FLOOR_PROBE_TARGET+FLOOR_PROBE_DEADBAND ||
                    (skewLead && row.estimate[i]>row.estimate[peer]+.010f))) {
          requested=std::max((int)p.sustain[i],prior-2);row.reason[i]=FloorPwmReason::ABOVE_TARGET;
        } else if (!p.recoveryPending && !skewLead && ((delta[i]>=2 && previous.raw[i]>0) || rollingSlow) &&
                   dwell>=75 && row.estimateMs>=75 &&
                   rise<=0 && row.estimate[i]<FLOOR_PROBE_TARGET-FLOOR_PROBE_DEADBAND && row.raw[i]<=FLOOR_PROBE_TARGET) {
          requested=std::min((int)p.pwm,prior+2);row.reason[i]=FloorPwmReason::BELOW_TARGET;
        }
        row.requested[i]=requested*(i?motorBSign:motorASign);
        if (requested!=prior) mask|=1<<i;
        else if (millis()-p.leaseStart[i]>=50) {mask|=1<<i;row.reason[i]=FloorPwmReason::REFRESH;}
        else row.reason[i]=FloorPwmReason::UNCHANGED;
      }
      if (mask) drive(row,mask);
      return;
    }
  }
  row.reason[0]=row.reason[1]=FloorPwmReason::STOP;
  p.phase=FloorProbePhase::VERIFY_STOP;rosStop(true);
}
