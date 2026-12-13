// Stick-slip simulation of ONE wheel used in REVIEW.md. HYPOTHETICAL plant, not a model of the robot:
// friction levels were chosen to resemble the flight logs; kp/ki/kv/min are ESTIMATES of the NVS values.
// Build from the repository root (variants: -DVISC=25 -DKI=55):
//   g++ -std=c++11 -O2 -static -Ifirmware/include docs/review_20261213/sim_breakaway.cpp -o sim.exe
// hold 0 = assist off (old controller). To disable the bleed: set KICK_BLEED_PWM_S to 0 in a header copy.
#ifndef VISC
#define VISC 60
#endif
#ifndef KI
#define KI 35
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>
#include "wheel_control.h"
struct Out{double stand=0,over=0,err=0,cut=0,latch=0,restop=0,rel=0,p90=0;};
static Out run(float target,float fs0,float fsSd,float fkM,float fkSd,float visc,float hold){
  Out o;std::vector<float> d;double drv=0;const int N=300;
  for(int s=0;s<N;s++){std::mt19937 g(s);std::normal_distribution<float> n(0,1);
    WheelConfig c;c.kp=65;c.ki=KI;c.kv=80;c.minimum=65;c.maximum=150;
    WheelControl w;float v=0,est=0,fk=0,fs=fs0+fsSd*std::fabs(n(g));double dist=0;long cnt=0;int tk=0;bool moved=false,lat=false;float last=0;int since=99;
    for(int k=1;k<=160;k++){uint32_t now=1000+k*50;float raw=tk*.00022f/.05f;est+=.18f*(raw-est);float tg=target;
      if(std::max(raw,est)>std::max(.11f,1.45f*target)){tg=0;o.cut+=1.0/N;}
      float pwm=w.step(c,tg,raw,tk,.05f,now,100,600,true,-1,false,true,.20f,hold);
      if(!lat&&k>40&&w.stalled(now,tg,3000)){lat=true;o.latch+=100.0/N;}
      fk=.97f*fk+.243f*fkSd*n(g);   // slow friction drift along the floor
      for(int j=0;j<10;j++){float f=fkM+fk;if(v<=.004f){v=pwm>std::max(fs,f)?.005f:0;}
        if(v>0){v=std::max(0.f,v+(pwm-f-visc*v)*.035f*.005f);if(v<=.004f&&pwm<f){v=0;fs=fs0+fsSd*std::fabs(n(g));}}
        dist+=v*.005;}
      long c2=std::lround(dist/.00022);tk=c2-cnt;cnt=c2;drv+=1;o.stand+=v<.015f;o.over+=v>1.45f*target;
      if(k>30)o.err+=std::fabs(v-target)/target;
      if(last<.015f&&v>=.03f){o.rel++;since=0;}else if(since<15){since++;if(v<.015f){o.restop++;since=99;}}
      last=v;if(!moved&&v>.05f){moved=true;d.push_back(k*.05f);}}
    if(!moved)d.push_back(8);}
  std::sort(d.begin(),d.end());o.p90=d[d.size()*9/10];o.stand*=100/drv;o.over*=100/drv;o.err*=100.0/(N*130);o.restop*=100/std::max(1.0,o.rel);return o;}
int main(){struct{const char*n;float fs,sd,fk,fksd;}L[]={{"light  ",82,13,80,6},{"1.3 kg ",92,20,90,9},{"heavier",100,22,102,8}};
  for(auto&l:L){for(float h:{0.f,100.f,115.f,125.f}){Out t;for(float tg:{.125f,.169f,.24f}){Out r=run(tg,l.fs,l.sd,l.fk,l.fksd,VISC,h);t.stand+=r.stand/3;t.over+=r.over/3;t.err+=r.err/3;t.cut+=r.cut/3;t.latch+=r.latch/3;t.restop+=r.restop/3;t.p90+=r.p90/3;}
    printf("%s hold %.0f | stand %4.1f%% | err %4.1f%% | >1.45x %4.2f%% | guard cuts %4.2f | restop %3.0f%% | p90 start %.2f | latch %.1f%%\n",l.n,h,t.stand,t.err,t.over,t.cut,t.restop,t.p90,t.latch);}}}
