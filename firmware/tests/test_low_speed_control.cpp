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
  // Production ramp: legacy default, proportional mode reaches both targets together.
  assert(rosWheelRampMps2(.125f,.125f,.24f,.20f,false)==.20f);
  assert(rosWheelRampMps2(.24f,.125f,.24f,.40f,true)==.40f);
  assert(std::fabs(rosWheelRampMps2(.125f,.125f,.24f,.40f,true)-.40f*.125f/.24f)<1e-6f);
  assert(rosWheelRampMps2(-.169f,-.169f,.169f,.40f,true)==.40f);   // pure spin unchanged
  assert(rosWheelRampMps2(.16f,.16f,.16f,.40f,true)==.40f);        // straight unchanged
  assert(rosWheelRampMps2(.1f,0,0,.40f,true)==.40f);               // no peak -> base
  assert(rosWheelRampMps2(.1f,.1f,.2f,NAN,true)==.20f*.5f);        // invalid base -> legacy
  assert(rosWheelRampMps2(.125f,.125f,.24f,.10f,true)==.10f);      // floor: never under 0.10
  assert(rosWheelRampMps2(.125f,.125f,.24f,.05f,true)==.05f);      // floor never exceeds base
  {
    WheelConfig config;
    WheelControl inner, outer;
    const float dtR=.05f; float tInner=0, tOuter=0;
    for(int k=1;k<=40;++k){
      const uint32_t ms=k*50;
      inner.step(config,.125f,0,0,dtR,ms,100,600,true,-1,false,false,rosWheelRampMps2(.125f,.125f,.24f,.40f,true));
      outer.step(config,.24f,0,0,dtR,ms,100,600,true,-1,false,false,rosWheelRampMps2(.24f,.125f,.24f,.40f,true));
      if(!tInner&&inner.reference>=.125f-1e-5f)tInner=k*dtR;
      if(!tOuter&&outer.reference>=.24f-1e-5f)tOuter=k*dtR;
      if(k<=10) assert(std::fabs(inner.reference/outer.reference-.125f/.24f)<.02f);  // differential from start
    }
    assert(tInner>0 && std::fabs(tInner-tOuter)<=dtR+1e-6f && tOuter<=.65f);  // together, 0.24 in 0.6 s
    WheelControl legacy; float tLegacy=0;
    for(int k=1;k<=40&&!tLegacy;++k){legacy.step(config,.24f,0,0,dtR,k*50,100,600,true);if(legacy.reference>=.24f-1e-5f)tLegacy=k*dtR;}
    assert(tLegacy>=1.15f);  // default signature keeps the legacy 0.20 m/s^2 ramp
  }
  {
    // Closed loop on the hypothetical plant (not the robot, whose NVS minimum is 62-68): a
    // 0.125/0.24 curve from rest, production PI gains, legacy ramp (0.20, equal) vs the field
    // ramp (0.40, proportional), for both production VEL modes (smooth_pi NVS off/on).
    // Sweep 0.20..0.40 (2026-12-11): without smooth PI the 1.10*target coast guard cycles one
    // wheel on this plant for ANY ramp, the legacy one included (inner mean 0.064); with smooth
    // PI every ramp tracks with zero coasts. So the field ramp must simply be no worse.
    struct Run { float peakIn=0, peakOut=0, meanIn=0, meanOut=0; int coasts=0; };
    WheelConfig pi=matched; pi.ki=35;  // production PI gains (kp 65, ki 35)
    auto curve=[&](float base,bool prop,bool smooth){
      Plant plantIn, plantOut; WheelControl inner, outer; Run r; int32_t ticksIn=0, ticksOut=0;
      for(uint32_t ms=50;ms<=6000;ms+=50) {
        const float pwmIn=inner.step(pi,.125f,ticksIn*tickM/dt,ticksIn,dt,ms,100,600,true,-1,false,smooth,
                                     rosWheelRampMps2(.125f,.125f,.24f,base,prop));
        const float pwmOut=outer.step(pi,.24f,ticksOut*tickM/dt,ticksOut,dt,ms,100,600,true,-1,false,smooth,
                                      rosWheelRampMps2(.24f,.125f,.24f,base,prop));
        ticksIn=plantIn.advance(pwmIn); ticksOut=plantOut.advance(pwmOut);
        r.peakIn=std::max(r.peakIn,plantIn.speed); r.peakOut=std::max(r.peakOut,plantOut.speed);
        r.coasts+=inner.overspeedCoast+outer.overspeedCoast;
        assert(!inner.stalled(ms,.125f) && !outer.stalled(ms,.24f));
        if(ms>3000){r.meanIn+=plantIn.speed/60;r.meanOut+=plantOut.speed/60;}
      }
      std::cout<<"SIM smoothPi="<<smooth<<" ramp="<<base<<" prop="<<prop<<" peak in/out="<<r.peakIn
               <<"/"<<r.peakOut<<" mean in/out="<<r.meanIn<<"/"<<r.meanOut<<" overspeedCoast="<<r.coasts<<"\n";
      // OVERSPEED fault band: measured > max(0.12 or 0.26 smooth, 2*target).
      assert(r.peakIn<2*.125f && r.peakOut<2*.24f);
      return r;
    };
    for(bool smooth:{false,true}) {
      const Run legacy=curve(.20f,false,smooth), field=curve(.40f,true,smooth);
      assert(field.coasts<=legacy.coasts);
      assert(std::fabs(field.meanIn-.125f)<=std::fabs(legacy.meanIn-.125f)+.005f);
      assert(std::fabs(field.meanOut-.24f)<=std::fabs(legacy.meanOut-.24f)+.005f);
      if(smooth) assert(field.coasts==0 && std::fabs(field.meanIn-.125f)<.0125f && std::fabs(field.meanOut-.24f)<.024f);
    }
  }
  {
    // Breakaway assist. minimum 65 / maximum 200 as a raised-cap config; not the NVS values.
    WheelConfig config;config.kp=65;config.ki=35;config.kv=80;config.minimum=65;config.maximum=200;
    float hold=KICK_HOLD_DEFAULT_PWM;
    auto drive=[&](WheelControl &w,float target,int32_t ticks,uint32_t ms,bool assist,bool smooth=true){
      return w.step(config,target,ticks*tickM/dt,ticks,dt,ms,100,600,true,-1,false,smooth,.20f,assist?hold:0);
    };
    for(float target:{.125f,-.125f}) {
      const int sign=target>0?1:-1;
      // Blocked wheel: fast rise only up to START_PWM, then the normal slew, capped; the push ends
      // at the bare PI (a dead encoder looks the same) and the stall latch still trips.
      WheelControl w,legacy;float peak=0,prior=0;uint32_t reached=0,legacyReached=0,latched=0;
      for(uint32_t ms=50;ms<=4500;ms+=50) {
        const float pwm=sign*drive(w,target,0,ms,true),old=sign*drive(legacy,target,0,ms,false);
        assert(pwm>=0 && pwm<=KICK_CAP_PWM+.01f);
        assert(pwm<=std::max(prior+120*dt,std::min(KICK_START_PWM,prior+KICK_START_PWM_S*dt))+.01f);
        if(pwm>=130 && !reached)reached=ms;
        if(old>=130 && !legacyReached)legacyReached=ms;
        if(ms==200)assert(pwm>=70 && old<=24.01f);
        if(ms>KICK_MAX_MS+50)assert(w.kickPwm==0 && w.holdExtra==0 && pwm<=old+.01f);
        if(!latched && ms>=2000 && w.stalled(ms,target,3000))latched=ms;
        peak=std::max(peak,pwm);prior=pwm;
      }
      assert(reached && reached<=900 && (!legacyReached || legacyReached>2500));
      assert(peak>150 && latched && latched<=3700);
      // One slow sample only holds the push; the second one, or one fast sample, ends it.
      WheelControl moving;
      for(uint32_t ms=50;ms<=700;ms+=50)prior=sign*drive(moving,target,0,ms,true);
      assert(prior>115);
      WheelControl fast=moving;
      const float waiting=sign*drive(moving,target,sign*8,750,true);
      assert(moving.kickPwm>0 && waiting<=prior+.01f);
      const float released=sign*drive(moving,target,sign*8,800,true);
      assert(moving.kickPwm==0 && released<=hold+1 && released>=90);
      drive(fast,target,sign*20,750,true);
      assert(fast.kickPwm==0 && moving.holdExtra>0);
      // Above target speed the added part is bled off, in proportion and never more than was added.
      const float extra=moving.holdExtra;
      WheelControl slight=moving;
      drive(slight,target,sign*29,850,true);  // about 2 % above target
      assert(slight.integral>moving.integral-2);
      const float before=moving.integral;float pi=0;int samples=0;uint32_t t_=800;
      while(moving.holdExtra>0 && samples<40){t_+=50;++samples;drive(moving,target,sign*45,t_,true);}
      for(int k=0;k<samples;++k)pi+=config.ki*(45*tickM/dt-target)*dt;
      assert(samples<=(int)std::ceil(extra/(KICK_BLEED_PWM_S*dt))+1);
      assert(moving.integral>=before-extra-pi-1);
      // What the PI takes back by itself is not bled off a second time.
      WheelControl own=fast;own.holdExtra=20;own.integral=25;own.kickPwm=0;own.reference=target;own.measured=1.2f*sign*target;
      const float i0=own.integral,h0=own.holdExtra;
      drive(own,target,sign*27,800,true);
      assert(own.integral<i0 && std::fabs((h0-own.holdExtra)-(i0-own.integral))<.01f);
      // Single twitches do not renew the push time: no endless push on a wheel that only twitches.
      WheelControl twitch;int pushed=0;
      for(uint32_t ms=50;ms<=10000;ms+=50){drive(twitch,target,ms%1200?0:sign*8,ms,true);pushed+=twitch.kickPwm>0;}
      assert(pushed>0 && pushed*50<=KICK_MAX_MS);
      // Nor do two-sample twitches: 100 ms of rolling gives back only LEAK times 100 ms.
      WheelControl pairs;pushed=0;
      for(uint32_t ms=50;ms<=10000;ms+=50){drive(pairs,target,ms%500<100?sign*8:0,ms,true);pushed+=pairs.kickPwm>0;}
      assert(pushed*50<=KICK_MAX_MS+20*KICK_LEAK*100+100);
      // A late sample must not jump to START_PWM; the kept part never exceeds MAXPWM.
      WheelControl late;
      const float jump=sign*late.step(config,target,0,0,.2f,200,100,600,true,-1,false,true,.20f,hold);
      assert(jump<=KICK_START_PWM_S*KICK_DT_MAX+.01f);
      WheelControl negative;negative.direction=sign;negative.output=sign*190;negative.kickPwm=50;negative.kickMoved=true;
      negative.measured=sign*9.0f;  // filtered speed far above target: negative PI base
      drive(negative,target,sign*8,50,true);
      assert(negative.integral<=config.maximum+.01f);
      // A small target still counts as rolling at half its speed: no push on a wheel that follows.
      WheelControl slow;
      for(uint32_t ms=50;ms<=3000;ms+=50)drive(slow,sign*.025f,sign*6,ms,true);
      assert(slow.kickPwm==0 && slow.stuckMs==0);
      // The host-selected hold PWM bounds the release.
      hold=90;WheelControl low;
      for(uint32_t ms=50;ms<=700;ms+=50)drive(low,target,0,ms,true);
      const float lowered=sign*drive(low,target,sign*20,750,true);
      assert(lowered<=91);
      hold=KICK_HOLD_DEFAULT_PWM;
      // STOP is immediate and forgets the push; a reversal ramps down with no push left.
      WheelControl stop;
      for(uint32_t ms=50;ms<=1100;ms+=50)prior=sign*drive(stop,target,0,ms,true);
      WheelControl reverse=stop;
      assert(drive(stop,0,0,1150,true)==0 && stop.kickPwm==0 && stop.stuckMs==0);
      assert(std::fabs(drive(reverse,-target,0,1150,true))<prior && reverse.kickPwm==0);
      // Off, or without smooth PI: exactly the previous controller.
      WheelControl a,b;
      for(uint32_t ms=50;ms<=3000;ms+=50) {
        assert(drive(a,target,0,ms,true,false)==drive(b,target,0,ms,false,false));
        assert(a.kickPwm==0);
      }
    }
    // Never above the configured MAXPWM.
    config.maximum=90;WheelControl capped;
    for(uint32_t ms=50;ms<=3000;ms+=50)assert(drive(capped,.2f,0,ms,true)<=90);
  }
  std::cout<<"PASS low-speed simulation guards; NOT physical motor qualification\n";
}
