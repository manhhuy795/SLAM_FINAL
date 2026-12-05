#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include "wheel_control.h"

static void test_bounded_pid_and_overspeed_coast() {
  WheelConfig c;
  WheelControl w;
  uint32_t now = 1000;
  float out = 0;
  for (int i = 0; i < 5; ++i) {
    now += 50;
    out = w.step(c, 0.06f, 0.0f, 0, 0.05f, now, 100.f, 600.f);
    assert(out >= 0 && out <= 90.f);
  }
  // A left motor that accelerates beyond the target must release PWM rapidly.
  for (int i = 0; i < 8; ++i) {
    now += 50;
    out = w.step(c, 0.06f, 0.21f, 15, 0.05f, now, 100.f, 600.f);
  }
  assert(w.overspeedCoast);
  assert(out == 0);
  for (int i = 0; i < 5; ++i) {
    now += 50;
    out = w.step(c, 0.06f, 0.07f, 3, 0.05f, now, 100.f, 600.f);
    assert(out == 0);
  }
  for (int i = 0; i < 25; ++i) {
    now += 50;
    out = w.step(c, 0.06f, 0.0f, 0, 0.05f, now, 100.f, 600.f);
  }
  assert(!w.overspeedCoast);
  assert(out > 0 && out <= 90);
  out = w.step(c, 0.0f, 0, 0, 0.05f, now + 50, 100, 600);
  assert(out == 0);
}

static void test_stall_timer() {
  WheelConfig c;
  WheelControl w;
  for (uint32_t ms = 50; ms < 600; ms += 50) {
    w.step(c, 0.06f, 0.0f, 0, 0.05f, ms, 100.f, 600.f);
    assert(!w.stalled(ms, 0.06f));
  }
  // The wheel has no encoder activity. It must eventually stall.
  bool detected = false;
  for (uint32_t ms = 600; ms < 3000; ms += 50) {
    w.step(c, 0.06f, 0.0f, 0, 0.05f, ms, 100.f, 600.f);
    if (w.stalled(ms, 0.06f)) { detected = true; break; }
  }
  assert(detected);
}

static void test_raw_peak_replay_ramps_and_antiwindup() {
  WheelConfig c;
  for (int sign : {-1,1}) {
    WheelControl w;
    float prior = 0;
    for (uint32_t now=50; now<=400; now+=50) {
      const float out=w.step(c,sign*.06f,0,0,.05f,now,100,600);
      assert(std::fabs(out-prior)<=6.001f);
      assert(w.reference<=.060001f && w.reference<=now*.0002f+.000001f);
      assert(w.integral==0); // slow applied-output ramp cannot charge the integrator
      prior=out;
    }
    const float before=w.output;
    for(uint32_t now=450;now<=650;now+=50) {
      w.step(c,sign*.06f,sign*.06f,sign*14,.05f,now,100,600);
      assert(std::fabs(w.output)<=std::fabs(before)+.001f);
      assert(w.integral<=0); // filter lag must not wind up while raw speed is at target
    }
    // Cut before the peak: raw0.10 exceeds the goal while the normal filter is still below it.
    w.measured=0;
    assert(w.step(c,sign*.06f,sign*.10f,sign*23,.05f,675,100,600)==0);
    assert(w.measured*sign<.06f && w.overspeedCoast);
    // Reported0.296m/s peak: remain stopped even with a deliberately slow filter.
    w.measured=0;
    assert(w.step(c,sign*.06f,sign*.296f,sign*68,.05f,700,500,600)==0);
    assert(w.measured*sign<.06f && w.overspeedCoast && w.integral==0);
    // Coast latch cannot restart merely because raw speed drops while filtered speed is high.
    w.measured=sign*.15f;
    assert(w.step(c,sign*.06f,0,0,.05f,750,100,600)==0);
    assert(w.step(c,0,0,0,.05f,800,100,600)==0 && w.reference==0);
  }
  WheelControl down; c.minimum=0;c.kv=1000;c.kp=c.ki=c.kd=0;
  for(uint32_t now=50;now<=1000;now+=50) down.step(c,.06f,0,0,.05f,now,100,600);
  assert(std::fabs(down.output-60)<.001f);
  down.step(c,.01f,0,0,.05f,1050,100,600);
  assert(std::fabs(down.output-10)<.001f && down.reference==.01f);
  // A valid opposite target still ramps to STOP and waits before changing direction.
  WheelControl reverse; c=WheelConfig{};
  for(uint32_t now=50;now<=500;now+=50) reverse.step(c,.06f,0,0,.05f,now,100,600);
  uint32_t zeroAt=0, negativeAt=0;
  for(uint32_t now=550;now<=1300;now+=50) {
    float out=reverse.step(c,-.06f,0,0,.05f,now,100,600);
    if(!out&&!zeroAt)zeroAt=now;
    if(out<0&&!negativeAt)negativeAt=now;
  }
  assert(zeroAt && negativeAt>=zeroAt+150);
}

static void test_soft_reduction_before_hard_coast() {
  WheelConfig c;
  c.minimum=0;c.kv=500; // FF within cap, so a near-target P correction is observable.
  for(int sign : {-1,1}) {
    WheelControl w;
    for(uint32_t now=50;now<=1000;now+=50) w.step(c,sign*.15f,0,0,.05f,now,100,600);
    const float before=std::fabs(w.output);
    w.measured=sign*.15f;
    w.step(c,sign*.15f,sign*.157f,sign*36,.05f,1050,100,600);
    assert(!w.overspeedCoast);
    assert(std::fabs(w.output)>0 && std::fabs(w.output)<before);
    assert(std::fabs(w.output)<=before*.15f/.157f+.001f);
  }
}

static void test_quantized_target_does_not_ratchet_output() {
  WheelConfig c;c.minimum=35;c.maximum=50;c.kv=0;c.ki=c.kd=0;
  WheelControl w;w.reference=.10f;w.output=35;w.direction=1;w.measured=.10025f;
  for(uint32_t now=50;now<=5000;now+=50) {
    w.step(c,.10f,.10025f,23,.05f,now,100,600);
    assert(!w.overspeedCoast && w.output>34.9f && w.output<=35);
  }
}

int main() {
  // Exact reported trace: two above-threshold samples at454/504 are only50ms apart.
  WheelConfig replayConfig;replayConfig.minimum=40;replayConfig.maximum=45;
  replayConfig.ki=replayConfig.kd=replayConfig.kv=0;
  WheelControl replay;replay.reference=.1f;replay.direction=1;replay.output=39;replay.measured=.08f;
  const float speeds[]={.10897f,.11110f,.10897f,.11110f,.11333f,.08546f};
  const uint32_t times[]={302,353,403,454,504,555};
  uint32_t previousTime=252;
  for(int i=0;i<6;++i) {
    const float dt=(times[i]-previousTime)/1000.f;previousTime=times[i];
    replay.coastQuantum=3.14159265f*.065f/937/dt;
    replay.step(replayConfig,.1f,speeds[i],(int)std::lround(speeds[i]/replay.coastQuantum),dt,times[i],100,600);
    if(i==2)assert(replay.coastExcessMs==0);
    assert(replay.measured<.11f && !replay.overspeedCoast && replay.output>0);
  }
  // RIGHT trace: 26 ticks/51ms is only ~0.0011m/s above the relative threshold.
  WheelConfig trial;trial.minimum=40;trial.maximum=45;trial.kv=trial.ki=trial.kd=0;
  WheelControl right;right.direction=1;right.reference=.1f;right.output=39;right.measured=.10f;
  right.coastQuantum=3.14159265f*.065f/937/.051f;
  const WheelControl baseline=right;
  right.step(trial,.1f,.11110f,26,.051f,757,100,600);
  assert(!right.overspeedCoast && right.output>0 && right.output<=39);
  right.step(trial,.1f,.10025f,23,.05f,807,100,600);
  assert(!right.overspeedCoast && right.coastExcessMs==0);
  // Persistent excess still cuts, and a peak outside one-tick uncertainty cuts immediately.
  right=baseline;
  right.step(trial,.1f,.11110f,26,.051f,757,100,600);
  assert(right.coastExcessMs==0);
  assert(right.step(trial,.1f,.11110f,26,.051f,808,100,600)>0 && !right.overspeedCoast);
  assert(right.step(trial,.1f,.11110f,26,.051f,859,100,600)==0 && right.overspeedCoast);
  assert(right.step(trial,.1f,.08281f,19,.05f,909,100,600)==0);
  right=baseline;
  assert(right.step(trial,.1f,.12f,28,.05f,757,100,600)==0);
  right=baseline;right.measured=.12f;
  assert(right.step(trial,.1f,.10f,23,.05f,757,100,600)==0);
  right=baseline;right.coastQuantum=0;
  assert(right.step(trial,.1f,.11110f,26,.051f,757,100,600)==0); // Legacy LEFT unchanged.
  right.step(trial,0,0,0,.05f,807,100,600);
  assert(!right.overspeedCoast && !right.coastRawAbove && right.coastExcessMs==0 && right.output==0);
  // Raising only MAXPWM preserves the existing 6PWM/50ms rise and overspeed coast.
  WheelConfig raised; raised.maximum=210;
  WheelControl high;
  float previous=0;
  for(uint32_t now=50;now<=3000;now+=50) {
    float out=high.step(raised,.35f,0,0,.05f,now,100,600);
    assert(out>=0 && out<=210 && out-previous<=6.001f);
    previous=out;
  }
  assert(previous>90);
  assert(high.step(raised,.35f,.8f,180,.05f,3050,100,600)==0);
  assert(high.overspeedCoast);
  test_bounded_pid_and_overspeed_coast();
  test_stall_timer();
  test_raw_peak_replay_ramps_and_antiwindup();
  test_soft_reduction_before_hard_coast();
  test_quantized_target_does_not_ratchet_output();
  std::cout << "PASS wheel_control unit tests\n";
}
