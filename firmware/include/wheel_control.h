#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>

// Production VEL reference ramp for one wheel. Proportional mode scales the base ramp by
// |target| / max(|left|, |right|) so both wheels reach their targets at the same time and the
// commanded differential (yaw rate) exists from the first sample. Equal targets (straight,
// pure spin) keep the base ramp. Invalid base -> legacy 0.20 m/s^2. The scaled ramp never
// drops below ROS_WHEEL_RAMP_FLOOR_MPS2 (the CFG RAMP minimum): at base 0.10 an inner 0.125
// wheel would otherwise ramp at 0.052 m/s^2 and need 2.4 s, close to the 2 s stall guard.
constexpr float ROS_WHEEL_RAMP_FLOOR_MPS2 = 0.10f;
inline float rosWheelRampMps2(float target, float left, float right, float base, bool proportional) {
  if (!std::isfinite(base) || base <= 0) base = 0.20f;
  if (!proportional) return base;
  const float peak = std::max(std::fabs(left), std::fabs(right));
  if (!std::isfinite(peak) || peak <= 0.001f || !std::isfinite(target)) return base;
  const float scaled = base * std::min(1.0f, std::fabs(target) / peak);
  return std::max(std::min(base, ROS_WHEEL_RAMP_FLOOR_MPS2), scaled);
}

// PWM units are MKE's 0..255 command scale, never percent.
struct WheelConfig {
  float kp = 65, ki = 35, kd = 0;
  float minimum = 70, maximum = 90, kv = 200;
};
// Breakaway assist (CFG BREAKAWAY, production smooth PI only). Flights 2026-12-12: a wheel mostly
// starts to roll at 60..120 PWM and keeps rolling at 85..111, but the 120 PWM/s rise needs ~0.75 s to get
// there and the PI then climbs only ~10 PWM/s. While a driven wheel stands:
//  - START: rise quickly to START_PWM, then at 120 PWM/s again (8..18% of first motions were seen
//    below 75 PWM, so an easy wheel can start during the fast part; it ends on the first moving sample);
//  - KICK: add RATE PWM/s up to CAP (the NVS MAXPWM, 150 on the robot, also limits it).
// Once it rolls (two samples, or one at half the target speed) keep KEEP of the output, at most the
// hold PWM, in the integral, so the PI can take it back. Above target speed the PI alone unwinds
// ~4 PWM/s, so what the assist added is also bled off, at BLEED when OVER above target.
// MAX_MS bounds the push, because with a dead encoder a turning wheel also reads as standing. The
// bare PI then takes over: keeping the hold PWM freed no stuck wheel in simulation and made a
// dead-encoder runaway ~35% longer. Rolling gives push time back at LEAK, so twitches do not
// renew it. A late sample (dt up to 0.2 s) raises the fast part by at most DT_MAX worth of PWM.
// The stall latch keeps its own clock.
constexpr float KICK_MOVING_MPS = 0.03f, KICK_START_PWM = 75, KICK_START_PWM_S = 400, KICK_DT_MAX = 0.06f;
constexpr float KICK_DELAY_MS = 150, KICK_RATE_PWM_S = 100, KICK_MAX_MS = 1500, KICK_LEAK = 1.5f;
constexpr float KICK_CAP_PWM = 190, KICK_KEEP = 0.85f, KICK_HOLD_DEFAULT_PWM = 115;
constexpr float KICK_BLEED_PWM_S = 150, KICK_OVER = 0.3f;
enum class WheelDecision : uint8_t {
  UNSAMPLED, PI_OUTPUT, ZERO_TARGET, REVERSAL, ENTER_RAW, ENTER_FILTERED, ENTER_PERSISTENT,
  COAST_HOLD, EXIT_HYSTERESIS, EXIT_ROLLING, EXIT_TRIAL, PI_HANDOFF, RECOVERY_WAIT, RECOVERY_STARTUP,
  RESTART, RESTART_TIMEOUT, RESTART_EXHAUSTED, STALL_NO_PROGRESS, RESTART_BEGIN
};
struct WheelControl {
  float integral = 0, measured = 0, previous = 0, output = 0;
  float reference = 0;
  float kickPwm = 0, stuckMs = 0;  // breakaway assist: extra PWM, push time used
  float holdExtra = 0;             // part of the integral added by the assist, not yet taken back
  bool kickMoved = false;          // the previous sample was moving
  int direction = 0;
  bool reversing = false, overspeedCoast = false;
  // Enabled ONLY by the opt-in RIGHT P-only START60 experiment; reset on STOP.
  bool coastRecoveryEnabled = false;
  // Opt-in RIGHT adaptive P-only profile only: preserve the calibrated
  // moving-wheel PWM40 instead of commanding an MKE STOP for small speed
  // excursions near 0.10 m/s. Never enabled for LEFT or legacy RIGHT.
  bool adaptiveContinuousDrive = false;
  uint32_t stoppedSince = 0, driveSince = 0, progressSince = 0;
  int64_t progressTicks = 0;
  // Encoder speed quantum in m/s per tick, set by the calling profile.
  float coastQuantum = 0, coastExcessMs = 0;
  float trackingFfOffset = 0;
  float feedforwardPwm = 0, proportionalPwm = 0;
  float lowerPwm = 0, upperPwm = 0;
  bool tracking = false, recovering = false;
  uint8_t forwardSamples = 0, nearStopSamples = 0;
  bool trialRestartUsed = false, trialRestarting = false, trialRestartTrimmed = false;
  uint8_t trialRollingAssists = 0;
  float trialPreviousRaw = 0, trialRollingStableMs = 0;
  uint32_t trialLastTickMs = 0, trialRestartMs = 0, trialRestartProgressMs = 0;
  static bool coastAtHandoff(float target, float priorRaw, float raw, float filtered, float quantum) {
    const float threshold=1.10f*target;
    // A single raw excursion within one tick is ambiguous. Filtered or consecutive excursions still stop.
    return filtered>threshold || (raw>threshold && (priorRaw>threshold || raw>threshold+quantum));
  }
  static constexpr uint32_t TRIAL_RESTART_LIMIT_MS = 500;
  static constexpr uint8_t TRIAL_ROLLING_ASSIST_LIMIT = 2;
  bool coastRawAbove = false;
  WheelDecision decision = WheelDecision::UNSAMPLED;

  void resetTracking() {
    tracking = recovering = false;
    forwardSamples = nearStopSamples = 0;
    trackingFfOffset = 0;
    trialRollingStableMs = 0;
  }

  void updateProgress(int32_t ticks, int wanted, uint32_t now, bool driving, bool preserve) {
    if (!driving && !preserve) { driveSince = progressSince = 0; progressTicks = 0; }
    if (driving && !driveSince) driveSince = progressSince = now;
    if (!driveSince) return;
    if (now - driveSince < 600) progressSince = now;
    progressTicks += static_cast<int64_t>(ticks) * wanted;
    if (progressTicks >= 2) { progressSince = now; progressTicks = 0; }
  }

  bool beginTrialRestart(uint32_t now) {
    if (trialRestartUsed || !driveSince || now - progressSince >= 1200) {
      decision = WheelDecision::RESTART_EXHAUSTED;
      return false;
    }
    trialRestartUsed = trialRestarting = true;
    trialRestartTrimmed = false;
    trialRestartMs = now;
    trialRestartProgressMs = progressSince;
    resetTracking();
    integral = 0;
    decision = WheelDecision::RESTART_BEGIN;
    return true;
  }

  float step(const WheelConfig &c, float target, float rawSpeed, int32_t ticks,
             float dt, uint32_t now, float filterMs, float slew, bool productionVel = false,
             float trialTrackingFf = -1, bool bumplessRestartHandoff = false,
             bool smoothPi = false, float rampMps2 = 0.20f, float breakawayHoldPwm = 0) {
    feedforwardPwm = proportionalPwm = 0;
    lowerPwm = upperPwm = 0;
    measured += dt / (filterMs * 0.001f + dt) * (rawSpeed - measured);
    const int wanted = target > 0.001f ? 1 : target < -0.001f ? -1 : 0;
    const bool piTrial = trialTrackingFf >= 0;
    if (!wanted) {
      decision = WheelDecision::ZERO_TARGET;
      integral = output = reference = 0; reversing = overspeedCoast = false;
      coastExcessMs = 0;
      kickPwm = stuckMs = holdExtra = 0; kickMoved = false;
      coastRawAbove = false;
      resetTracking();
      trialRestartUsed = trialRestarting = false;
      trialRollingAssists = 0; trialPreviousRaw = 0;
      if (direction && !stoppedSince) stoppedSince = now;
      driveSince = progressSince = 0; progressTicks = 0;
      previous = measured;
      return 0;
    }
    if (direction && wanted != direction) {
      reversing = true;
      overspeedCoast = false;
      coastExcessMs = 0;
      coastRawAbove = false;
      resetTracking();
      trialRestartUsed = trialRestarting = false;
      trialRollingAssists = 0; trialPreviousRaw = 0;
    }
    if (reversing) {
      decision = WheelDecision::REVERSAL;
      // Ramp to zero, then hold STOP until motion decays; persistent motion faults outside.
      integral = reference = 0;
      kickPwm = stuckMs = holdExtra = 0; kickMoved = false;
      output = std::copysign(std::max(0.0f, std::fabs(output) - slew * dt), output);
      previous = measured;
      driveSince = progressSince = 0; progressTicks = 0;
      if (output == 0) {
        if (!stoppedSince) stoppedSince = now;
        if (now - stoppedSince >= 150 && std::fabs(measured) < 0.02f && std::fabs(rawSpeed) < 0.02f) {
          direction = wanted; reversing = false; stoppedSince = 0;
        }
      }
      return output;
    }
    direction = wanted;
    stoppedSince = 0;
    // Ramp acceleration at rampMps2 (default 0.20 m/s^2); a lower target takes effect immediately.
    reference = std::min(std::fabs(target), reference + rampMps2 * dt);
    // If the minimum feed-forward is too strong, remove drive instead of
    // keeping an excessive PWM command while the I-term slowly winds down.
    // Use hysteresis to avoid toggling at each 50 ms encoder sample.
    const float forwardSpeed = measured * wanted;
    const float rawForwardSpeed = rawSpeed * wanted;
    const float fastSpeed = std::max(forwardSpeed, rawForwardSpeed);
    const float leadSpeed = std::max(forwardSpeed, rawForwardSpeed - coastQuantum);
    const float nearStop = std::max(2.0f * coastQuantum, 0.25f * std::fabs(target));
    // Project one sample ahead using signed raw acceleration above the encoder quantum.
    const float projectedSpeed = rawForwardSpeed + std::max(0.0f, rawForwardSpeed-trialPreviousRaw-coastQuantum);
    if (piTrial) {
      trialPreviousRaw = rawForwardSpeed;
      if (ticks) trialLastTickMs = now;
      if (trialRestarting && (now-trialRestartMs > TRIAL_RESTART_LIMIT_MS || now-trialRestartProgressMs > 1200)) {
        decision = WheelDecision::RESTART_TIMEOUT;
        output = 0;
        return 0;
      }
    }
    const float configuredFf = c.minimum + c.kv * reference;
    const bool adaptiveCruise = adaptiveContinuousDrive && coastRecoveryEnabled && wanted == 1;
    // In the physical H40 trace, a 0.126 m/s first FEEDBACK sample repeatedly
    // caused an MKE STOP, and the wheel could not restart at PWM40..45.
    // Adaptive-only continuous drive tolerates a small transient and keeps
    // PWM40 alive. Above 1.33*target it still cuts motor drive; the independent
    // 0.30 m/s raw overspeed fault and 250ms progress watchdog are unchanged.
    // RAM PI trims torque inside its 25% transient envelope. The separate
    // raw/filtered overspeed fault checks still run in the motor loop.
    const float engage = std::max(0.02f, std::fabs(target) *
      (smoothPi ? 1.65f : piTrial ? 1.25f : adaptiveCruise ? 1.33f : 1.10f));
    const float release = std::fabs(target) * (smoothPi ? 1.15f : adaptiveCruise ? 1.05f : 0.80f);
    const bool rawAbove = rawSpeed * wanted > engage;
    // The first above-threshold sample starts observation; its preceding interval is unknown.
    coastExcessMs = rawAbove && coastRawAbove ? coastExcessMs + dt * 1000 : 0;
    coastRawAbove = rawAbove;
    // The legacy quantized filter guard must remain unchanged. The adaptive
    // profile has its own deterministic entry threshold; do not accidentally
    // enter STOP merely because raw speed is just above 1.10*target.
    const bool rawTrips = rawSpeed * wanted > engage +
      (smoothPi || piTrial || adaptiveCruise ? 0.0f : std::max(0.0f, coastQuantum));
    const bool persistentTrips = !smoothPi && !adaptiveCruise && coastQuantum > 0 && coastExcessMs >= 100;
    decision = overspeedCoast ? WheelDecision::COAST_HOLD :
      trialRestarting ? WheelDecision::RESTART : WheelDecision::PI_OUTPUT;
    if (!smoothPi && (forwardSpeed > engage || rawTrips || persistentTrips)) {
      if (!overspeedCoast)
        decision = forwardSpeed > engage ? WheelDecision::ENTER_FILTERED :
          rawTrips ? WheelDecision::ENTER_RAW : WheelDecision::ENTER_PERSISTENT;
      overspeedCoast = true;
      recovering = false;
      forwardSamples = nearStopSamples = 0;
      trialRollingStableMs = 0;
    }
    const bool motionQualified = ticks * wanted >= 3 && rawForwardSpeed >= 0.5f * std::fabs(target);
    const bool restartSample = motionQualified && dt <= 0.100f;
    // At the deadline only a fresh, confirmed handoff may proceed; there is no extra restart cycle.
    if (trialRestarting && now-trialRestartMs == TRIAL_RESTART_LIMIT_MS &&
        (overspeedCoast || recovering || output == 0 || !forwardSamples || !restartSample)) {
      decision = WheelDecision::RESTART_TIMEOUT;
      output = 0;
      return 0;
    }
    // RIGHT P-only START60: the 100ms filtered estimate lags real deceleration.
    // In the measured failure, raw=0.070m/s but filtered=0.128m/s at 400ms;
    // waiting for both to fall below 0.080m/s held PWM=0 until near standstill.
    // Re-engage only when raw is ALREADY below release, filtered speed is near
    // target and falling by more than one encoder velocity quantum. Require
    // >=3 correctly signed encoder ticks to ignore one-tick noise/dropouts.
    const bool earlyRightRelease = coastRecoveryEnabled && overspeedCoast &&
      ticks * wanted >= 3 && rawForwardSpeed > 0 && rawForwardSpeed <= release &&
      forwardSpeed <= std::fabs(target) * 1.30f &&
      forwardSpeed + std::max(0.0f, coastQuantum) < previous * wanted;
    // Regular VEL can recover while still rolling, below target and decelerating.
    const bool rollingRelease = productionVel && overspeedCoast &&
      ticks * wanted >= 3 && rawForwardSpeed > 0 && rawForwardSpeed <= release &&
      rawForwardSpeed < forwardSpeed && forwardSpeed <= std::fabs(target);
    const bool leavingCoast = overspeedCoast &&
      (fastSpeed <= release || earlyRightRelease || rollingRelease);
    if (overspeedCoast && !leavingCoast) {
      updateProgress(ticks, wanted, now, productionVel && std::fabs(output) >= 0.5f, productionVel);
      output = 0; integral = 0; previous = measured;
      return 0;
    }
    if (leavingCoast)
      decision = rollingRelease ? WheelDecision::EXIT_ROLLING :
        earlyRightRelease ? WheelDecision::EXIT_TRIAL : WheelDecision::EXIT_HYSTERESIS;
    overspeedCoast = false;
    if (productionVel && !smoothPi && leavingCoast) recovering = true;
    if (recovering) {
      if (ticks * wanted >= 3 && rawForwardSpeed > nearStop && rawForwardSpeed <= release &&
          forwardSpeed <= std::fabs(target)) {
        recovering = false;
        nearStopSamples = 0;
        decision = WheelDecision::EXIT_ROLLING;
      } else {
        const bool near = std::fabs(rawSpeed) <= nearStop && std::fabs(measured) <= nearStop;
        nearStopSamples = near ? nearStopSamples + 1 : 0;
        if (nearStopSamples < 2) {
          decision = WheelDecision::RECOVERY_WAIT;
          updateProgress(ticks, wanted, now, false, true);
          output = 0; integral = 0; previous = measured;
          return 0;
        }
        // A stopped wheel needs breakaway torque again, with the original stall clock.
        if (piTrial && driveSince) {
          if (!beginTrialRestart(now)) {output = 0; return 0;}
        } else {
          resetTracking();
          integral = 0;
          decision = WheelDecision::RECOVERY_STARTUP;
        }
      }
    }
    if (piTrial && tracking && !ticks && std::fabs(measured) <= nearStop && now-trialLastTickMs >= 250) {
      if (!beginTrialRestart(now)) {output = 0; return 0;}
    }
    if (productionVel && !tracking) {
      const bool forward = trialRestarting ? now!=trialRestartMs && restartSample : ticks * wanted > 0;
      forwardSamples = forward ? std::min<int>(forwardSamples + 1, 2) : 0;
    }
    const bool startupMoving = productionVel && !smoothPi && !tracking && std::fabs(output) > 0 &&
      (trialRestarting ? restartSample : motionQualified);
    const bool handoff = startupMoving && forwardSamples >= 2;
    const float slewStep = std::min(slew, 120.0f) * dt;
    const float trackingFf = trialTrackingFf >= 0 ? trialTrackingFf : configuredFf;
    const bool approachingTarget = piTrial && (!tracking || handoff) && ticks*wanted>=3 &&
      (rawForwardSpeed>=release-coastQuantum || projectedSpeed>=std::fabs(target));
    // Drop breakaway torque on fresh motion near target, before the second handoff sample.
    const bool restartTrim = trialRestarting && (trialRestartTrimmed || (startupMoving && approachingTarget));
    if (restartTrim) trialRestartTrimmed = true;
    if (handoff) {
      // A restart already trimmed to sustaining torque needs no second startup trim.
      const bool preservePwm = bumplessRestartHandoff && restartTrim;
      const float trim = !preservePwm && reference >= std::fabs(target) ?
        slewStep * std::min(1.0f, std::max(0.0f, (leadSpeed - release) /
        (std::fabs(target) - release))) : 0.0f;
      const float startupPwm = restartTrim ? std::min(std::fabs(output), trackingFf) : std::fabs(output);
      const float handoffPwm = startupPwm - std::min(trim, 0.5f * startupPwm);
      tracking = true;
      trialRestarting = false;
      decision = WheelDecision::PI_HANDOFF;
      const float p = c.kp * (reference - leadSpeed);
      const float bias = handoffPwm - (preservePwm ? p : std::max(0.0f, p)) - trackingFf;
      trackingFfOffset = piTrial ? 0 : bias;
      integral = piTrial ? std::max(-c.maximum, std::min(c.maximum, bias)) : 0;
    }
    const float error = reference - forwardSpeed;
    const float ff = std::max(0.0f, (tracking || restartTrim ? trackingFf : configuredFf) + trackingFfOffset);
    // Hold the first meaningful motion sample for confirmation before adding more torque.
    const float rise = startupMoving && !handoff ? 0.0f : slewStep;
    const float feedbackSpeed = tracking ? leadSpeed : fastSpeed;
    const bool holdRise = !smoothPi && std::fabs(output) > 0 && feedbackSpeed >= reference;
    const float derivative = (measured - previous) * wanted / dt;
    previous = measured;
    feedforwardPwm = ff;
    proportionalPwm = c.kp * (reference - (tracking || (piTrial && holdRise) ? feedbackSpeed : forwardSpeed));
    const float base = ff + proportionalPwm - c.kd * derivative;
    float allowedRise = std::fabs(output) + rise;
    if (coastRecoveryEnabled && leavingCoast)
      allowedRise = std::max(allowedRise, std::min(c.minimum, c.maximum));
    if (piTrial && dt<=.100f && tracking && !trialRestarting &&
        trialRollingAssists < TRIAL_ROLLING_ASSIST_LIMIT && driveSince && now-progressSince < 1200 &&
        decision==WheelDecision::EXIT_ROLLING &&
        rawForwardSpeed<forwardSpeed && projectedSpeed<=std::fabs(target)) {
      // EXIT_ROLLING already confirms signed motion below release; FF bounds the assist.
      allowedRise = std::max(allowedRise, std::min(c.maximum, trackingFf));
      ++trialRollingAssists;
    }
    float lower = 0, upper = c.maximum;
    if (piTrial) {
      const float prior = std::fabs(output);
      lower = std::max(0.0f, prior - slewStep);
      upper = std::min(c.maximum, allowedRise);
      if (holdRise || handoff) upper = std::min(upper, prior);
      if (restartTrim) {
        upper = std::min(upper, trackingFf);
        lower = std::min(lower, upper);
      }
      if (handoff) lower = std::max(lower, std::min(0.5f, prior));
      // Bound excess torque without subtracting another PWM step on every quantized peak.
      const bool unload = approachingTarget || (tracking && leadSpeed > std::fabs(target));
      if (unload) {
        const float excess = std::min(1.0f, std::max(0.0f,
          (leadSpeed - std::fabs(target)) / (engage - std::fabs(target))));
        upper = std::min(upper, trackingFf - slewStep * excess + std::min(0.0f, proportionalPwm));
      }
      upper = std::max(lower, upper);
      lowerPwm = lower;
      upperPwm = upper;
      if (unload)
        integral = std::max(-c.maximum, std::min(integral, upper-base));
    }
    if (breakawayHoldPwm <= 0 || !productionVel || !smoothPi || piTrial) {
      kickPwm = stuckMs = holdExtra = 0; kickMoved = false;
    } else {
      const bool moving = rawForwardSpeed >= std::min(KICK_MOVING_MPS, 0.5f * std::fabs(target));
      const bool rolling = moving && (kickMoved || rawForwardSpeed >= 0.5f * std::fabs(target));
      kickMoved = moving;
      if (!moving) {
        stuckMs = std::min(stuckMs + dt * 1000, KICK_MAX_MS + 1);
        allowedRise = std::max(allowedRise,
          std::min(std::fabs(output) + std::min(slew, KICK_START_PWM_S) * std::min(dt, KICK_DT_MAX), KICK_START_PWM));
        if (stuckMs >= KICK_DELAY_MS && stuckMs <= KICK_MAX_MS)
          kickPwm = std::min(kickPwm + KICK_RATE_PWM_S * dt,
                             std::max(0.0f, std::min(c.maximum, KICK_CAP_PWM) - base - integral));
        else if (stuckMs > KICK_MAX_MS) kickPwm = 0;
      } else if (!rolling) {
        allowedRise = std::fabs(output);  // first moving sample: wait for the second one
      }
      if (kickPwm > 0 && rolling) {
        const float held = std::min(c.maximum,
          std::max(integral, std::min(KICK_KEEP * std::fabs(output), breakawayHoldPwm) - base));
        holdExtra += held - integral;
        integral = held;
        kickPwm = 0;
      }
      if (rolling) {
        stuckMs = std::max(0.0f, stuckMs - KICK_LEAK * dt * 1000);
        const float over = std::min(1.0f, (rawForwardSpeed / std::fabs(target) - 1) / KICK_OVER);
        const float cut = std::min(holdExtra, KICK_BLEED_PWM_S * std::max(0.0f, over) * dt);
        integral -= cut;
        holdExtra -= cut;
      }
    }
    const float candidate = std::max(-c.maximum, std::min(c.maximum, integral + c.ki * error * dt));
    const float raw = base + candidate;
    // Store integral in PWM units; allow negative correction below the breakaway feed-forward.
    const bool pushesLimit = (raw > upper && error > 0) || (raw < lower && error < 0);
    if (!handoff && !pushesLimit && kickPwm <= 0 && (piTrial || !(error > 0 &&
        (holdRise || std::fabs(output) + rise < std::min(c.maximum, std::max(0.0f, raw)))))) {
      // What the PI takes back by itself must not be bled off a second time.
      holdExtra = std::max(0.0f, holdExtra - std::max(0.0f, integral - candidate));
      integral = candidate;
    }
    float desired = std::max(lower, std::min(upper, base + integral + kickPwm));
    // On the opt-in early release only, RAW is already below 0.8*target while
    // the filtered estimate still reads high. Apply the configured test floor
    // (PWM40) immediately, even if stale filtered error requests PWM<40.
    // This is NOT a general MINPWM clamp and is always limited by maximum=45.
    if (earlyRightRelease)
      desired = std::max(desired, std::min(c.minimum, c.maximum));
    // MINPWM is uncalibrated feed-forward, not permission to add torque at target speed.
    if (holdRise && !piTrial) {
      // Anchor feedback to FF, not last output: repeated quantized peaks must not ratchet PWM down.
      const float fastFeedback = ff + integral + c.kp * (reference - feedbackSpeed) - c.kd * derivative;
      proportionalPwm = c.kp * (reference - feedbackSpeed);
      desired = std::min(desired, std::min(std::fabs(output), std::max(0.0f, fastFeedback)));
    }
    // Only this opt-in no-load adaptive profile retains the proven moving-
    // wheel torque floor while below the adaptive Coast cutoff. The regular
    // P-only and all other wheel controllers retain their original behavior.
    // A true Coast above the cutoff still sends zero to the MKE driver.
    if (adaptiveCruise && !overspeedCoast && fastSpeed <= engage)
      desired = std::max(desired, std::min(c.minimum, c.maximum));
    // P-only RIGHT: after intentional overspeed coast, the usual 120 PWM/s
    // ramp from zero would take ~350ms to reach the known sustain range.
    // Permit bounded re-engagement on coast exit at minimum PWM (40),
    // never exceeding the FEEDBACK cap (45). Production VEL resumes with the normal slew.
    output = wanted * std::min(desired, allowedRise); // reductions remain immediate
    // The tracked or smooth production PI can drive below MINPWM; monitor any non-zero drive command.
    const bool driving = std::fabs(output) >= ((tracking || (productionVel && smoothPi)) ? 0.5f : std::max(1.0f, c.minimum));
    updateProgress(ticks, wanted, now, driving, productionVel);
    if (piTrial && trialRollingAssists) {
      // Re-arm rolling assist only after verified tracking, never the standstill restart.
      const bool stable = tracking && driving && motionQualified && dt<=.100f &&
        rawForwardSpeed >= release && leadSpeed <= 1.10f * std::fabs(target);
      trialRollingStableMs = stable ? trialRollingStableMs + dt * 1000 : 0;
      if (trialRollingStableMs >= 250) trialRollingAssists = 0;
    }
    return output;
  }
  bool stalled(uint32_t now, float target, uint32_t stallMs = 1200) const {
    return std::fabs(target) > 0.001f && driveSince &&
           now - driveSince >= 600 && now - progressSince > stallMs;
  }
};
