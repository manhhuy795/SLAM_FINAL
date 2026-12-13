#include "firmware_state.h"
#include "encoder.h"
#include "imu.h"
#include "motor_bus.h"
#include "control.h"
#include "safety.h"
#include "floor_probe.h"

#include <WiFi.h>
#include <math.h>
#include <MKE_I2C_MotorDriver.h>

float clamp(float v, float lo, float hi) { return fmaxf(lo, fminf(v, hi)); }
float wrap(float a) {
  while (a > PI_F) a -= 2.0f * PI_F;
  while (a < -PI_F) a += 2.0f * PI_F;
  return a;
}
int32_t prevL = 0, prevR = 0;
void updateOdom() {
  const uint32_t now = millis();
  if (lastOdom && (uint32_t)(now - lastOdom) < ODOM_MS) return;
  int32_t l, r; counts(l, r);
  if (!lastOdom) { lastOdom = now; prevL = l; prevR = r; return; }
  const float dt = (uint32_t)(now - lastOdom) / 1000.0f;
  lastOdom = now;
  if (dt <= 0 || dt > 0.5f) { prevL = l; prevR = r; return; }
  const bool noEncoderChange = (l == prevL && r == prevR);
  const float dl = (int32_t)((uint32_t)l - (uint32_t)prevL) * encLSign * pidLeftSign * metresPerTick(0, wheelDiameterM);
  const float dr = (int32_t)((uint32_t)r - (uint32_t)prevR) * encRSign * pidRightSign * metresPerTick(1, wheelDiameterM);
  prevL = l; prevR = r;
  ImuRaw s;
  const bool ok = imuOK && readImu(s);
  float gyroDelta = 0;
  if (ok) {
    lastImuOK = now;
    accelX = s.ax; accelY = s.ay; accelZ = s.az;
    gyroZ = (s.gz - biasZ) * yawSign;
    tempC = s.temperature;
    gyroDelta = gyroZ * PI_F / 180.0f * dt;
    // Small MEMS offset at rest; does not eliminate long-term yaw drift.
    if (noEncoderChange && fabsf(gyroZ) < 0.20f) gyroDelta = 0;
  } else if (imuOK) imuErrors++;
  const float encDelta = (wheelTrackM > 0) ? (dr - dl) / wheelTrackM : 0;
  const float dYaw = ok ? 0.85f * gyroDelta + 0.15f * encDelta : encDelta;
  const float midYaw = yawRad + 0.5f * dYaw;
  const float ds = 0.5f * (dl + dr);
  xM += ds * cosf(midYaw);
  yM += ds * sinf(midYaw);
  unwrappedYaw += dYaw;
  yawRad = wrap(yawRad + dYaw);
}

const char *modeName() {
  switch(motion.mode) {
    case Mode::PULSE: return "PULSE";
    case Mode::DRIVE: return "DRIVE";
    case Mode::TURN: return "TURN";
    default: return "IDLE";
  }
}
void endMotion(const String &why) {
  stopMotors();
  motion.mode = Mode::IDLE;
  lastEvent = why;
  if (!ROS2_SERIAL_MODE) Serial.println("[MOTION] " + why);
}
void disarm(const String &why) {
  endMotion(why);
  armed = false;
}
void startMotion(Mode mode, const String &name, int a, int b, float goal, uint32_t duration) {
  motion = Motion{};
  motion.mode = mode; motion.name = name;
  motion.a = a; motion.b = b; motion.goal = goal; motion.duration = duration;
  motion.started = millis();
  motion.lastLMoved = motion.lastRMoved = millis();
  counts(motion.startL, motion.startR);
  motion.lastL = motion.startL; motion.lastR = motion.startR;
  motion.startYaw = yawRad;
  motion.startUnwrapped = unwrappedYaw;
  lastHeartbeat = millis();
  lastEvent = "RUNNING " + name;
  if (mode == Mode::PULSE) {
    // One command per channel, not redundant I2C writes every 40 ms.
    // MKE firmware auto-stops after the hardware timeout as a second failsafe.
    motorCommand(a, b, duration + 80);
  }
}
void controller() {
  if (motion.mode == Mode::IDLE) return;
  const uint32_t now = millis();
  if (!armed || WiFi.status() != WL_CONNECTED) { disarm("STOP: Wi-Fi lost"); return; }
  if ((uint32_t)(now - motion.started) > MOTION_LIMIT_MS) { endMotion("STOP: motion timeout"); return; }
  if (motion.mode == Mode::PULSE) {
    if ((uint32_t)(now - motion.started) < motion.duration) return;
    int32_t l, r; counts(l, r);
    String msg = "Pulse done";
    // Diagnostics, NOT a proof the driver accepted each I2C command.
    if (motion.a != 0 && l == motion.startL) msg += " | A: no LEFT encoder ticks";
    if (motion.b != 0 && r == motion.startR) msg += " | B: no RIGHT encoder ticks";
    endMotion(msg);
    return;
  }
  if ((uint32_t)(now - lastHeartbeat) > HEARTBEAT_LIMIT_MS) { endMotion("STOP: browser heartbeat lost"); return; }
  if (!imuHealthy()) { endMotion("STOP: MPU6050 data stale"); return; }
  int32_t l, r; counts(l, r);
  if (l != motion.lastL) { motion.lastL = l; motion.lastLMoved = now; }
  if (r != motion.lastR) { motion.lastR = r; motion.lastRMoved = now; }
  if ((uint32_t)(now - motion.lastLMoved) > STALL_MS ||
      (uint32_t)(now - motion.lastRMoved) > STALL_MS) {
    endMotion("STOP: encoder stall (one wheel missing)"); return;
  }
  if (motion.mode == Mode::TURN) {
    const float progress = unwrappedYaw - motion.startUnwrapped;
    const float remain = motion.goal - progress;
    if (fabsf(remain) < 0.055f) { endMotion("TURN finished"); return; }
    if ((uint32_t)(now - motion.started) > 700 && progress * motion.goal < -0.04f) {
      endMotion("STOP: turning wrong direction; check signs"); return;
    }
    const int power = (int)clamp(62 + fabsf(remain)*26, 62, 103);
    const int dir = remain > 0 ? 1 : -1;
    motorCommand(-dir*power, dir*power, 230);
    return;
  }
  const float dL = (int32_t)((uint32_t)l - (uint32_t)motion.startL) * encLSign * pidLeftSign * metresPerTick(0, wheelDiameterM);
  const float dR = (int32_t)((uint32_t)r - (uint32_t)motion.startR) * encRSign * pidRightSign * metresPerTick(1, wheelDiameterM);
  const float traveled = 0.5f * (dL + dR);
  const float remaining = motion.goal - traveled;
  if (fabsf(remaining) < 0.012f) { endMotion("DRIVE finished"); return; }
  if ((uint32_t)(now - motion.started) > 700 && traveled * motion.goal < -0.025f) {
    endMotion("STOP: encoder direction is wrong"); return;
  }
  const int direction = remaining > 0 ? 1 : -1;
  const int base = (int)clamp(60 + fabsf(remaining)*90, 60, 100);
  const int balance = (int)clamp((dL-dR) * direction * 145, -18, 18);
  const int heading = (int)clamp(wrap(motion.startYaw-yawRad)*70, -18, 18);
  motorCommand(direction*(base-balance)-heading,
               direction*(base+balance)+heading, 230);
}

// --- ROS2 GPIO UART; preserve the host ENC protocol unchanged. ---
void resetRosPid() {
  for (int i = 0; i < 2; ++i) {
    const int direction = wheels[i].direction;
    wheels[i] = WheelControl{};
    // STOP clears feedback state, but must not bypass reversal protection on the next VEL.
    wheels[i].direction = direction; wheels[i].stoppedSince = direction ? millis() : 0;
    pidMeasuredMps[i] = pidRawMps[i] = 0; pidDelta[i] = 0;
    pidRawCount[i] = pidRawDelta[i] = pidEncDelta[i] = 0; pidSourceMps[i] = 0;
    pidOutput[i] = 0; pidWrongSince[i] = 0; pidOverspeedSince[i] = 0;
  }
  pidPrimed = false;
  pidSampleMs = 0;
  rosLastMotorMs = 0;
}

float wheelPid(int i, float target, float measured, float dt, uint32_t now) {
  if (ramPi.enabled) {
    WheelConfig trial=control.wheel[i];
    trial.kp=65;trial.ki=35;trial.kd=0;
    trial.maximum=RAM_PI_CAP[i];
    trial.minimum=std::min(trial.minimum,trial.maximum);
    const float ff=ramPi.target==.08f?RAM_PI_FF_08_ESTIMATE[i]:RAM_PI_FF_SLOPE[i]*ramPi.target;
    return wheels[i].step(trial,target,measured,pidDelta[i],dt,now,control.filterMs,control.slew,true,ff,i==1);
  }
  const bool prodVel = !bench.active && !calVel.active();
  return wheels[i].step(control.wheel[i], target, measured, pidDelta[i], dt,
                        now, control.filterMs, control.slew, prodVel, -1, false,
                        prodVel && smoothPiEnabled,
                        prodVel ? rosWheelRampMps2(target, rosLeftMps, rosRightMps,
                                                   rosRampMps2, rosRampProportional)
                                : ROS2_RAMP_DEFAULT_MPS2,
                        prodVel ? rosBreakawayHoldPwm : 0);
}

void runRosMotorAndWatchdog() {
  if (floorProbe.owns()) {serviceFloorProbe();return;}
  if (ground.owns()) {serviceGroundTest();return;}
  uint32_t now = millis();
  if (rosEStop || (!rosMotionActive && !calVel.armed() && !ramPi.enabled)) return;
  if ((uint32_t)(now - rosLastVelocityMs) >= ROS2_CMD_TIMEOUT_MS) {
    rosFaultStop("CMD_TIMEOUT_500MS");
    return;
  }
  if (!rosMotionActive) return; // The opt-in may only wait for a fresh VEL.
  if (ramPi.enabled && now-rosMotionStartMs>=RAM_PI_MS-2*I2C_TIMEOUT_MS) {
    ramPi.done=true;rosStop(true);return;
  }
  if (calVel.active() && !calVel.production && now-calVel.startedMs>=CAL_VEL_MS) {
    calVel.sampleMs=now-calVel.startedMs;
    for (const auto &wheel : calVel.wheel) {
      if (wheel.enabled() && (wheel.stage!=CalWheelStage::FEEDBACK || wheel.leaseUntil<CAL_VEL_MS-PWM_CONTROL_B_I2C_MS)) {
        rosFaultStop("CAL_VEL_TIMER_GAP");return;
      }
    }
    rosStop(true);
    if (calVel.state==CalVelState::ABORTED) calVel.state=CalVelState::DONE;
    return;
  }
  if (!ROS2_ENABLE_BENCH_MOTION) return;
  if ((uint32_t)(now - rosLastVinCheckMs) >= 500) {
    rosLastVinCheckMs = now;
    const float vin = motor.getVin() / 1000.0f;
    rosVin = vin; mkeLastError = motor.lastError();
    if (mkeLastError) { rosFaultStop("MKE_I2C_ERROR"); return; }
    if (!isfinite(vin) || vin < 8.0f || vin > 12.9f) {
      rosFaultStop("MOTOR_VIN_OUT_OF_RANGE"); return;
    }
    if (!bench.active) {
      now = millis(); // Include preceding VIN I2C latency in elapsed dt for encoder acquisition.
      if ((uint32_t)(now - rosLastVelocityMs) >= ROS2_CMD_TIMEOUT_MS) {
        rosFaultStop("CMD_TIMEOUT_500MS"); return;
      }
    }
  }
  if (calVel.active() || ramPi.enabled) now=millis();
  if ((uint32_t)(now - rosLastMotorMs) < ROS2_ENCODER_PERIOD_MS && pidPrimed) return;
  int32_t rawL, rawR;
  counts(rawL, rawR);
  if (ramPi.enabled) {
    now=millis(); // Use acquisition time, including any preceding VIN I2C latency.
    if (now-rosLastVelocityMs>=ROS2_CMD_TIMEOUT_MS) {
      rosFaultStop("CMD_TIMEOUT_500MS");return;
    }
  }
  if (bench.velTrialOtherMoved(rawL,rawR)) {rosFaultStop(bench.side?"LEFT_UNCOMMANDED_MOTION":"RIGHT_UNCOMMANDED_MOTION");return;}
  const int32_t ctr[2] = {rawL, rawR}; // Same signed ISR counts used by MOTOR_DIAG.
  pidRawCount[0] = rawL; pidRawCount[1] = rawR;
  if (!pidPrimed) {
    pidPrevCount[0] = ctr[0]; pidPrevCount[1] = ctr[1];
    pidPrimed = true; rosLastMotorMs = now;
    if (calVel.active()) {
      if (writeMkeChannels(calVel.wheel[0].enabled()?60:0,calVel.wheel[1].enabled()?60:0,ROS2_MKE_RUN_MS))
        rosLastMotorMs=millis(); // First sample occurs after a full window for both acknowledged writes.
      else if (rosMotionActive) rosFaultStop("MKE_I2C_ERROR");
    }
    return;
  }
  const uint32_t elapsed = (uint32_t)(now - rosLastMotorMs);
  if (elapsed < ROS2_ENCODER_PERIOD_MS) return;
  rosLastMotorMs = now;
  if (elapsed > 200 || wheelDiameterM <= 0 || !isfinite(wheelDiameterM)) {
    rosFaultStop("PID_TIMING_OR_CALIBRATION");
    return;
  }
  const float dt = elapsed / 1000.0f;
  pidSampleMs = elapsed;
  const float targets[2] = {rosLeftMps, rosRightMps};
  VelTraceRow *velRow=nullptr;
  if (!calVel.active() && !bench.active) {
    velRow=&velTrace[velTraceTotal++%VEL_TRACE_CAPACITY];
    *velRow=VelTraceRow{};
    velRow->at=now;
    for (int i=0;i<2;++i) {
      velRow->wheel[i].target=targets[i];
      if (ramPi.enabled) velRow->wheel[i].priorPwm=mkeLastPwm[i];
    }
  }
  const int signs[2] = {pidLeftSign, pidRightSign};
  int pwm[2] = {0, 0};
  const uint32_t calAge=now-calVel.startedMs;
  if (calVel.active()) calVel.sampleMs=calAge;
  uint32_t calElapsed[2]={elapsed,elapsed};
  const float previousRaw[2]={calVel.wheel[0].raw,calVel.wheel[1].raw};
  for (int i = 0; i < 2; ++i) {
    const float mPerTick=metresPerTick(i,wheelDiameterM);
    // Unsigned subtraction tolerates 32-bit encoder counter wrap.
    const int32_t delta = (int32_t)((uint32_t)ctr[i] - (uint32_t)pidPrevCount[i]);
    pidPrevCount[i] = ctr[i];
    if (delta < -10000 || delta > 10000) {
      if (ramPi.enabled) {
        velRow->wheel[i].rawAlert=RamPiRawAlert::INVALID;
        velRow->wheel[i].ticks=delta;
      }
      rosFaultStop("ENCODER_RATE_IMPLAUSIBLE"); return;
    }
    // Preserve each stage; neither sign normalization nor telemetry clamps negative ticks.
    pidRawDelta[i] = delta;
    pidEncDelta[i] = delta * (i == 0 ? encLSign : encRSign);
    pidSourceMps[i] = (float)delta * mPerTick / dt;
    pidDelta[i] = pidEncDelta[i] * signs[i];
    pidRawMps[i] = (float)pidDelta[i] * mPerTick / dt;
    if (velRow) velRow->wheel[i].raw=pidRawMps[i];
    if (ramPi.enabled) {
      auto &sample=velRow->wheel[i];
      sample.ticks=pidDelta[i];
      sample.filtered=wheels[i].measured+dt/(control.filterMs*.001f+dt)*(sample.raw-wheels[i].measured);
      const float magnitude=fabsf(sample.raw);
      sample.rawAlert=!isfinite(magnitude) || magnitude>1.2f?RamPiRawAlert::INVALID:ramPiRawAlert(magnitude);
    }
    if (calVel.active()) {
      auto &w=calVel.wheel[i];
      if (w.enabled()) {
        calElapsed[i]=now-w.lastSampleMs;
        w.lastSampleMs=now;
        pidRawMps[i]=pidDelta[i]*mPerTick/(calElapsed[i]*0.001f);
      }
      w.delta=pidDelta[i];w.raw=pidRawMps[i];w.ticks+=w.delta;
      if (calAge<300) calVel.addTrace("SAMPLE",i,now,0,mkeLastPwm[i],0,mkeChannelError[i]);
    }
  }
  if (ramPi.enabled) {
    const auto l=velRow->wheel[0].rawAlert, r=velRow->wheel[1].rawAlert;
    if (l==RamPiRawAlert::INVALID || r==RamPiRawAlert::INVALID) {
      rosFaultStop("ENCODER_RATE_IMPLAUSIBLE");return;
    }
    if (l==RamPiRawAlert::LIMIT || r==RamPiRawAlert::LIMIT) {
      rosFaultStop("RAM_PI_RAW_OVERSPEED");return;
    }
  }
  for (int i = 0; i < 2; ++i) {
    const float mPerTick=metresPerTick(i,wheelDiameterM);
    if (calVel.active()) {
      auto &w=calVel.wheel[i];
      if (!w.enabled()) {
        if (w.ticks < -5 || w.ticks > 5) {
          rosFaultStop(i?"RIGHT_UNCOMMANDED_MOTION":"LEFT_UNCOMMANDED_MOTION");return;
        }
        continue;
      }
      if (fabsf(w.raw)>ROS2_BENCH_MAX_SPEED_MPS) {rosFaultStop(i?"RIGHT_OVERSPEED":"LEFT_OVERSPEED");return;}
      if (w.stage!=CalWheelStage::FEEDBACK) {
        const uint32_t startAge=calAge-w.firstDriveAge;
        const uint32_t wheelDt=calElapsed[i];
        w.filtered+=wheelDt/(100.0f+wheelDt)*(w.raw-w.filtered);
        pidMeasuredMps[i]=w.filtered;
        if (startAge>250) {rosFaultStop("PROFILE_START_DEADLINE");return;}
        if ((w.stage==CalWheelStage::START && (startAge>100 || w.delta<8 || w.raw<.03f)) || w.delta<3) {
          rosFaultStop(i?"RIGHT_PROFILE_NOT_STARTED":"LEFT_PROFILE_NOT_STARTED");return;
        }
        w.stage=CalWheelStage::TRIM;
        if (w.forwardSamples<3) ++w.forwardSamples;
        if (startAge>=150 && w.forwardSamples>=3 && w.ticks>=24) {
          const float tickMps=mPerTick/(wheelDt*0.001f);
          if (WheelControl::coastAtHandoff(PWM_CONTROL_TARGET,previousRaw[i],w.raw,w.filtered,tickMps)) {
            w.coast=true;rosFaultStop(i?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST");return;
          }
          w.stage=CalWheelStage::FEEDBACK;w.lastProgressMs=now;w.ticks=0;
          control.wheel[i].maximum=VEL_TRIAL_MAX_PWM[i];
          auto &wheel=wheels[i];
          wheel.direction=1;wheel.reference=PWM_CONTROL_TARGET;wheel.output=CAL_VEL_FF[i];
          wheel.measured=wheel.previous=w.filtered;
          wheel.coastRawAbove=w.raw>1.10f*PWM_CONTROL_TARGET;
          pwm[i]=CAL_VEL_FF[i];
        } else {
          if (startAge>=250) {rosFaultStop(i?"RIGHT_PROFILE_NOT_STARTED":"LEFT_PROFILE_NOT_STARTED");return;}
          pwm[i]=38;
        }
        pidOutput[i]=pwm[i];
        continue;
      }
      if (w.ticks>=2) {w.lastProgressMs=now;w.ticks=0;}
      if (now-w.lastProgressMs>=250) {rosFaultStop(i?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL");return;}
      wheels[i].coastQuantum=mPerTick/(calElapsed[i]*0.001f);
    }
    if (bench.pOnly && bench.active && i==bench.side && fabsf(pidRawMps[i])>ROS2_BENCH_MAX_SPEED_MPS) {
      rosFaultStop(i?"RIGHT_OVERSPEED":"LEFT_OVERSPEED");return;
    }
    if (fabsf(pidRawMps[i]) > 1.2f) {
      rosFaultStop("ENCODER_RATE_IMPLAUSIBLE"); return;
    }
    if (bench.pOnly && bench.active && i==bench.side) {
      // START already proved motion: no second startup grace, even below MINPWM or in coast.
      bench.feedbackTicks += pidDelta[i];
      if (bench.feedbackTicks >= 2) {bench.feedbackProgressMs=now;bench.feedbackTicks=0;}
      // During RIGHT experimental P-only coast, a single zero-tick interval
      // is expected while braking from START60. Allow the wheel controller
      // to run and attempt bounded feedback re-engagement before declaring
      // stall. The independent 250ms no-progress deadline remains in force.
      const bool coastZeroSample = wheels[i].overspeedCoast && pidDelta[i]<=0;
      const bool progressExpired = (uint32_t)(now-bench.feedbackProgressMs)>=250;
      const bool legacyCoastFault = coastZeroSample && !bench.rightPOnlyStart60;
      if (progressExpired || legacyCoastFault) {
        bench.elapsedMs=now-bench.startedMs;bench.sampleHold=true;bench.samplePwm=mkeLastPwm[i]*(i?motorBSign:motorASign);
        bench.ticks=(int32_t)((uint32_t)ctr[i]*(uint32_t)(i?encRSign*pidRightSign:encLSign*pidLeftSign)-(uint32_t)bench.startCount);
        bench.benchDelta=pidDelta[i];bench.benchDtMs=elapsed;bench.lastMps=pidRawMps[i];
        bench.benchFilteredMps=wheels[i].measured;bench.vin=rosVin;
        rosFaultStop(i?"RIGHT_WHEEL_STALL":"LEFT_WHEEL_STALL");return;
      }
      if(bench.velTrial || i==1)wheels[i].coastQuantum=mPerTick/dt;
    }
    if (!calVel.active() && !bench.active) wheels[i].coastQuantum = mPerTick / dt;
    const float requested = wheelPid(i, targets[i], pidRawMps[i], dt, now);
    pidMeasuredMps[i] = wheels[i].measured;
    pidOutput[i] = pwm[i] = (int)lroundf(requested);
    if (velRow) {
      auto &sample=velRow->wheel[i];
      sample.filtered=pidMeasuredMps[i]; sample.requested=requested;
      sample.integral=wheels[i].integral; sample.decision=wheels[i].decision; sample.coast=wheels[i].overspeedCoast;
      sample.ff=wheels[i].feedforwardPwm;sample.p=wheels[i].proportionalPwm;
      if (ramPi.enabled) {
        sample.lowerDeciPwm=lroundf(10*wheels[i].lowerPwm);
        sample.upperDeciPwm=lroundf(10*wheels[i].upperPwm);
      }
      sample.ticks=pidDelta[i];sample.tracking=wheels[i].tracking;
      sample.restarting=wheels[i].trialRestarting;
      sample.progressAgeMs=wheels[i].driveSince?now-wheels[i].progressSince:0;
    }
    if (calVel.active()) {
      auto &w=calVel.wheel[i];
      w.filtered=wheels[i].measured;w.integral=wheels[i].integral;w.coast=wheels[i].overspeedCoast;
      if (w.coast || pwm[i]==0) {
        rosFaultStop(w.coast?(i?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST"):
                     (i?"RIGHT_VEL_TRIAL_ZERO_PWM":"LEFT_VEL_TRIAL_ZERO_PWM"));return;
      }
    }
    if (bench.active && bench.velTrial && i==bench.side) {
      bench.piIntegralPwm=wheels[i].integral;
      bench.piCoasting=wheels[i].overspeedCoast;
    }
    if (bench.active && bench.velTrial && i==bench.side && (wheels[i].overspeedCoast || pwm[i]==0)) {
      // Once drive is cut, this trial must never re-enter the startup torque range.
      bench.elapsedMs=now-bench.startedMs;bench.sampleHold=true;bench.samplePwm=mkeLastPwm[i]*(i?motorBSign:motorASign);
      bench.ticks=(int32_t)((uint32_t)ctr[i]*(uint32_t)(i?encRSign*pidRightSign:encLSign*pidLeftSign)-(uint32_t)bench.startCount);
      bench.benchDelta=pidDelta[i];bench.benchDtMs=elapsed;bench.lastMps=pidRawMps[i];
      bench.benchFilteredMps=pidMeasuredMps[i];bench.vin=rosVin;
      rosFaultStop(wheels[i].overspeedCoast?(i?"RIGHT_VEL_TRIAL_COAST":"LEFT_VEL_TRIAL_COAST"):
                   (i?"RIGHT_VEL_TRIAL_ZERO_PWM":"LEFT_VEL_TRIAL_ZERO_PWM"));return;
    }
    if (wheels[i].reversing && wheels[i].stoppedSince &&
        now - wheels[i].stoppedSince > ROS2_REVERSAL_STOP_MS) {
      rosFaultStop("REVERSAL_NOT_STOPPED"); return;
    }
    if (!wheels[i].reversing && fabsf(targets[i]) > 0.001f &&
        pidMeasuredMps[i] * (targets[i] > 0 ? 1 : -1) < -0.02f) {
      if (!pidWrongSince[i]) pidWrongSince[i] = now;
      if ((uint32_t)(now - pidWrongSince[i]) > ROS2_WRONG_DIR_MS) {
        rosFaultStop(i ? "RIGHT_ENCODER_SIGN" : "LEFT_ENCODER_SIGN"); return;
      }
    } else pidWrongSince[i] = 0;
    // Conservative overspeed safety latch, independent of PID tuning.
    // Filtered estimate, absolute headroom prevents false trips at near-zero speeds.
    const float speedLimit = fmaxf(smoothPiEnabled ? 0.26f : 0.12f, 2.0f * fabsf(targets[i]));
    if (fabsf(targets[i]) > 0.001f &&
        pidMeasuredMps[i] * (targets[i] > 0 ? 1 : -1) > speedLimit) {
      if (!pidOverspeedSince[i]) pidOverspeedSince[i] = now;
      if ((uint32_t)(now - pidOverspeedSince[i]) >= ROS2_OVERSPEED_CONFIRM_MS) {
        rosFaultStop(i ? "RIGHT_OVERSPEED" : "LEFT_OVERSPEED"); return;
      }
    } else pidOverspeedSince[i] = 0;
    if (ramPi.enabled && wheels[i].trialRestarting && wheels[i].overspeedCoast) {
      // A restart interrupted by overspeed must never re-apply breakaway torque.
      rosFaultStop(i ? "RIGHT_RESTART_OVERSPEED" : "LEFT_RESTART_OVERSPEED"); return;
    }
    const bool restartFailed=ramPi.enabled && (wheels[i].decision==WheelDecision::RESTART_TIMEOUT ||
      wheels[i].decision==WheelDecision::RESTART_EXHAUSTED);
    if (restartFailed || ((uint32_t)(now - rosMotionStartMs) >= ROS2_STALL_STARTUP_GUARD_MS &&
        wheels[i].stalled(now, targets[i], ROS2_STALL_MS))) {
      if (ramPi.enabled && !restartFailed) velRow->wheel[i].decision=WheelDecision::STALL_NO_PROGRESS;
      rosFaultStop(i ? "RIGHT_WHEEL_STALL" : "LEFT_WHEEL_STALL"); return;
    }
  }
  // Post-PI gyro PWM overwrite disabled: keep wheelPid() as the single authority over PWM
  // and slew/reversal guards; Nav2 RegulatedPurePursuit + SLAM close the heading loop.
  (void)wheelTrackM;
  const bool lastTrialLease=bench.active && bench.velTrial &&
    bench.controlLeaseUntil>=bench.requestedMs-PWM_CONTROL_B_I2C_MS;
  if (lastTrialLease) {
    const int i=bench.side;
    pidOutput[i]=pwm[i]=mkeLastPwm[i]*(i?motorBSign:motorASign);
  }
  else if (!writeMkeChannels(pwm[0], pwm[1], ROS2_MKE_RUN_MS, velRow)) {
    if (rosMotionActive) rosFaultStop("MKE_I2C_ERROR");
    return;
  }
  if (bench.pOnly && bench.active && bench.holding) {
    const int selected=bench.side;
    bench.elapsedMs=now-bench.startedMs;bench.sampleHold=true;bench.samplePwm=pwm[selected];
    const int sign=selected==0?encLSign*pidLeftSign:encRSign*pidRightSign;
    bench.ticks=(int32_t)((uint32_t)ctr[selected]*(uint32_t)sign-(uint32_t)bench.startCount);
    bench.benchDelta=pidDelta[selected];bench.benchDtMs=elapsed;
    bench.lastMps=pidRawMps[selected];bench.benchFilteredMps=pidMeasuredMps[selected];bench.vin=rosVin;
  }
}

// Serialize all UART writes through ONE pending packet; never interleave IMU with ENC.
