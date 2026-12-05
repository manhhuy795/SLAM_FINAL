// Hypothetical free-wheel plant, not a fitted GA25-370 model or hardware acceptance.
#include <cassert>
#include <cmath>
#include <iostream>
#include "wheel_control.h"

constexpr float dt=.05f, tickM=3.14159265358979323846f*.065f/937;
struct Plant {
  float speed=0, distance=0;
  int32_t count=0;
  bool running=false;
  int32_t advance(float pwm) {
    const float magnitude=std::fabs(pwm);
    if(magnitude>=38)running=true; // assumed breakaway; not measured
    if(magnitude<34)running=false; // assumed running deadband
    const float demand=running?std::copysign((magnitude-34)*(.191f/16),pwm):0;
    speed+=(demand-speed)*(1-std::exp(-dt/.12f));
    distance+=speed*dt;
    const int32_t next=(int32_t)std::lround(distance/tickM);
    const int32_t delta=next-count;count=next;return delta;
  }
};
struct Result { float mean=0, peak=0; int cuts=0; };
static Result response(WheelConfig config,float target,bool noise) {
  Plant plant;WheelControl wheel;int32_t ticks=0;Result result;
  for(uint32_t ms=50;ms<=12000;ms+=50) {
    int32_t sensed=ticks;
    if(noise)sensed+=(ms/50)%4==0?1:(ms/50)%4==2?-1:0;
    const float pwm=wheel.step(config,target,sensed*tickM/dt,sensed,dt,ms,100,600);
    assert(std::fabs(pwm)<=config.maximum && wheel.reference<=std::fabs(target)+1e-6f);
    ticks=plant.advance(pwm);
    result.peak=std::max(result.peak,std::fabs(plant.speed));
    if(ms>8000) {result.mean+=plant.speed/80; if(pwm==0)++result.cuts;}
    assert(!wheel.stalled(ms,target));
  }
  std::cout<<"SIM target="<<target<<" noise="<<noise<<" mean="<<result.mean
           <<" peak="<<result.peak<<" zero-output-tail="<<result.cuts<<"\n";
  return result;
}
static void guards(float target) {
  WheelConfig config;config.minimum=40;config.maximum=100;config.ki=config.kd=0;
  WheelControl wheel;
  for(uint32_t ms=50;ms<=500;ms+=50)wheel.step(config,target,0,0,dt,ms,100,600);
  // One raw peak invokes the existing immediate coast, even with filter lag.
  wheel.measured=0;
  assert(wheel.step(config,target,.31f,71,dt,550,100,600)==0 && wheel.overspeedCoast);
  assert(wheel.step(config,0,.2f,46,dt,600,100,600)==0);
  assert(wheel.integral==0 && wheel.reference==0);
  // Encoder loss/blocked wheel: no progress while torque is commanded must trip.
  WheelControl lost;bool stalled=false;
  for(uint32_t ms=50;ms<=4000;ms+=50) {
    lost.step(config,target,0,0,dt,ms,100,600);
    if(ms>=2000 && lost.stalled(ms,target)) {stalled=true;break;}
  }
  assert(stalled);
  // Reverse only after ramp-down, STOP dwell and low raw+filtered motion.
  WheelControl reverse;
  for(uint32_t ms=50;ms<=500;ms+=50)reverse.step(config,target,0,0,dt,ms,100,600);
  uint32_t zeroAt=0,negativeAt=0;
  for(uint32_t ms=550;ms<=2000;ms+=50) {
    const float pwm=reverse.step(config,-target,0,0,dt,ms,100,600);
    if(pwm==0 && !zeroAt)zeroAt=ms;
    if(pwm<0 && !negativeAt)negativeAt=ms;
  }
  assert(zeroAt && negativeAt>=zeroAt+150);
}
int main() {
  // Measurement-design counterexample: breakaway and sustaining are distinct.
  // These thresholds belong ONLY to the hypothetical plant above, not the robot.
  Plant fromRest, kicked, coastOnly;
  for(int i=0;i<16;++i)assert(fromRest.advance(35)==0);
  for(int i=0;i<4;++i) {kicked.advance(50);coastOnly.advance(50);}
  const int32_t startHold=kicked.count, startCoast=coastOnly.count;
  for(int i=0;i<12;++i) {
    kicked.advance(35);coastOnly.advance(0);
    assert(kicked.speed<.30f && coastOnly.speed<.30f);
  }
  assert((4+12)*dt<=.801f);
  assert(kicked.count>startHold && kicked.speed>.01f);
  // Positive hold-window ticks can also occur with ZERO drive: inertia is not sustaining.
  assert(coastOnly.count>startCoast && coastOnly.speed<.002f);
  assert(kicked.speed>5*coastOnly.speed);
  WheelConfig current;current.kp=65;current.ki=current.kd=0;
  current.minimum=40;current.maximum=100;current.kv=200;
  // One counterexample is enough to refute "logic MUST change"; not to fit hardware.
  WheelConfig matched=current;matched.minimum=34;matched.kv=16/.191f;
  for(float target:{.06f,.10f,.15f}) {
    guards(target);
    Result mismatch=response(current,target,false);
    Result calibrated=response(matched,target,false);
    Result noisy=response(matched,target,true);
    assert(mismatch.cuts>0);
    assert(std::fabs(calibrated.mean-target)<=target*.10f && calibrated.cuts==0);
    assert(std::fabs(noisy.mean-target)<=target*.10f && noisy.peak<.30f);
  }
  // Actual breakaway can still prevent low continuous speed: no inference from one PWM point.
  Plant deadband;for(int i=0;i<20;++i)assert(deadband.advance(35)==0);
  assert(deadband.speed==0);
  Plant bench;for(int i=0;i<200;++i)bench.advance(50);
  assert(std::fabs(bench.speed-.191f)<.0001f);
  std::cout<<"PASS low-speed simulation guards; NOT physical motor qualification\n";
}
