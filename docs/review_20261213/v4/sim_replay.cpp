// Replay simulation used in REVIEW_V4.md: one wheel at a time follows the target speeds recorded in R1 (0 kg) / R3 (1.3 kg).
// HYPOTHETICAL plant: friction, inertia and ki were FITTED to the old firmware and v1 only (fit mode); kp/kv/minimum are guesses.
// v4 is therefore an extrapolation. "heavier" is the 1.3 kg plant with friction raised by hand, "very easy wheel"
// the 0 kg plant with friction lowered by hand; no flight data behind either.
// Run inside docs/review_20261213/v4:   g++ -std=c++11 -O2 -static sim_replay.cpp -o sim_replay.exe ; ./sim_replay.exe
// Refit a plant:                         ./sim_replay.exe <random seed> <0 = 0 kg | 1 = 1.3 kg>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>
namespace v1 {
#include "wheel_control_v1.h"
}
namespace v3 {
#include "wheel_control_v3.h"
}
namespace v4 {
#include "../../../firmware/include/wheel_control.h"
}
struct Cmd{float t,l,r;}; std::vector<Cmd> load(const std::string&p){std::vector<Cmd>o;FILE*f=fopen(p.c_str(),"r");Cmd c;while(fscanf(f,"%f %f %f",&c.t,&c.l,&c.r)==3)o.push_back(c);fclose(f);return o;}
struct Plant{float gap,gapsd,fk,fksd,len,visc,gain;};
struct M{double still=0,over=0,restop=0,rover=0,p50=0,p90=0,roll50=0,roll90=0,latch=0,maxstall=0,err=0,hot=0;};
static double q(std::vector<float>&v,double p){if(v.empty())return 0;std::sort(v.begin(),v.end());return v[std::min(v.size()-1,(size_t)(v.size()*p))];}
template<class W,class C> M run(const std::vector<Cmd>&cmd,const Plant&P,float hold,int seeds,float ki=45){
  M m;long n=0,rel=0,lat=0,tot=0;std::vector<float> st,rollp;double e=0;long en=0,hot=0;
  for(int s=0;s<seeds;s++)for(int side=0;side<2;side++){
    std::mt19937 g(s*2+side);std::normal_distribution<float> N(0,1);
    C c;c.kp=65;c.ki=ki;c.kv=80;c.minimum=65;c.maximum=150;W w;
    float v=0,fkn=N(g)*P.fksd,gap=std::max(2.f,P.gap+P.gapsd*N(g));double x=0,lastx=0;long cnt=0;int tk=0;
    std::vector<float> V,PW,T;float prevT=0;bool latched=false;size_t ci=0;double start=-1;bool moved=true;float stand=0;
    const double end=cmd.back().t;
    for(int k=1;k*.05<end;k++){double t=k*.05;while(ci+1<cmd.size()&&cmd[ci+1].t<=t)ci++;float tg=side?cmd[ci].r:cmd[ci].l;
      uint32_t now=1000+k*50;float raw=tk*.00022f/.05f;float pwm=w.step(c,tg,raw,tk,.05f,now,100,600,true,-1,false,true,.20f,hold);
      if(w.stalled(now,tg,3000)){if(!latched){lat++;latched=true;}int d=w.direction;w=W{};w.direction=d;v=0;}
      for(int j=0;j<10;j++){int dir=v?(v>0?1:-1):(pwm>0?1:-1);float a=std::fabs(pwm),f=std::max(40.f,P.fk+fkn)*1.f,sp=std::fabs(v);
        if(sp<=.004f)sp=(a>f+gap)?.005f:0;
        if(sp>0){float drive=(pwm*dir>0?a:-a*.3f);sp+= (drive-f-P.visc*sp)*P.gain*.005f;if(sp<=.004f){sp=0;gap=std::max(2.f,P.gap+P.gapsd*N(g));}}
        v=sp*dir;x+=v*.005;double dx=std::fabs(x-lastx);if(dx>.002){float r=std::exp(-dx/P.len);fkn=r*fkn+std::sqrt(1-r*r)*P.fksd*N(g);lastx=x;}}
      long c2=std::lround(x/.00022);tk=c2-cnt;cnt=c2;
      if(std::fabs(tg)>.08){float kk=tg>0?1:-1;float vv=v*kk;n++;tot++;hot+=std::fabs(pwm)>=130&&vv<.02f;
        m.still+=vv<.015f;m.over+=vv>1.45f*std::fabs(tg);e+=std::fabs(vv-std::fabs(tg))/std::fabs(tg);en++;
        if(std::fabs(prevT)<.02f){start=t;moved=false;}
        if(!moved&&vv>.05f){st.push_back(t-start);moved=true;}
        if(vv<.015f)stand+=.05f;else stand=0;m.maxstall=std::max(m.maxstall,(double)stand);}
      else{if(!moved&&start>=0&&t-start>1)st.push_back(t-start);start=-1;moved=true;stand=0;}
      prevT=tg;if(k%5==0){V.push_back(v);PW.push_back(pwm);T.push_back(tg);}}
    for(size_t i=1;i+3<V.size();i++)if(std::fabs(T[i])>.08){float kk=T[i]>0?1:-1,a=std::fabs(T[i]);float vv=V[i]*kk,b=V[i-1]*kk;
      if(b<.015f&&vv>=.03f){rel++;float lo=9,hi=0;for(int j=0;j<4;j++){float r=V[i+j]*kk/a;if(j)lo=std::min(lo,r);hi=std::max(hi,r);}m.restop+=lo<.15f;m.rover+=hi>1.45f;}
      if(std::min(vv,b)>.5f*a&&std::fabs(vv-b)<.03f)rollp.push_back(PW[i]*kk);}
  }
  m.still*=100./n;m.over*=100./n;m.restop*=100./std::max(1L,rel);m.rover*=100./std::max(1L,rel);m.err=100*e/en;m.hot=100.*hot/n;
  m.latch=50.*lat/seeds;m.p50=q(st,.5);m.p90=q(st,.9);m.roll50=q(rollp,.5);m.roll90=q(rollp,.9);return m;}
void pr(const char*n,const M&m){printf("%-26s still %4.1f over %4.2f | restop %3.0f rover %3.0f | start p50 %.2f p90 %.2f | roll %3.0f/%3.0f | wheel-runs latched %.1f%% maxstall %.1f | err %4.1f hot %.2f\n",n,m.still,m.over,m.restop,m.rover,m.p50,m.p90,m.roll50,m.roll90,m.latch,m.maxstall,m.err,m.hot);}
static double sc(const M&m,double s,double re,double ro,double a,double b,double r5,double r9){auto f=[](double x,double y,double w){return (x-y)*(x-y)/(w*w);};
  return f(m.still,s,4)+f(m.restop,re,6)+f(m.rover,ro,6)+f(m.p50,a,.1)+f(m.p90,b,.3)+f(m.roll50,r5,4)+f(m.roll90,r9,6);}
int fit(char**argv){auto A=load("targets_R1.txt"),B=load("targets_R3.txt");std::mt19937 g(atoi(argv[1]));auto U=[&](float a,float b){return a+(b-a)*std::uniform_real_distribution<float>(0,1)(g);};
  int load13=atoi(argv[2]);double best=1e9;Plant bp{};float bk=45;
  auto eval=[&](const Plant&p,float ki,int seeds,M*o){auto&D=load13?B:A;o[0]=run<v1::WheelControl,v1::WheelConfig>(D,p,0,seeds,ki);o[1]=run<v1::WheelControl,v1::WheelConfig>(D,p,100,seeds,ki);
    return load13? sc(o[0],35,16,13,.93,2.22,96,111)+sc(o[1],29.5,36,7,1.03,1.95,97,111) : sc(o[0],34,16,23,.90,1.46,90,100)+sc(o[1],31,23,27,.86,1.17,89,98);};
  M o[2];for(int i=0;i<700;i++){Plant p;float ki;if(i<350||best>1e8){p={U(0,35),U(0,30),U(70,100),U(3,25),std::exp(U(-5.3f,-1.5f)),U(20,160),std::exp(U(-4.6f,-1.6f))};ki=U(35,60);}
    else{float s=i<500?.2f:.08f;auto J=[&](float x){return x*(1+s*U(-1,1));};p={J(bp.gap),J(bp.gapsd),J(bp.fk),J(bp.fksd),J(bp.len),J(bp.visc),J(bp.gain)};ki=J(bk);}
    double e=eval(p,ki,2,o);if(e<best){best=e;bp=p;bk=ki;}}
  double e=eval(bp,bk,20,o);printf("cost %.1f PLANT %g,%g,%g,%g,%g,%g,%g ki %g\n",e,bp.gap,bp.gapsd,bp.fk,bp.fksd,bp.len,bp.visc,bp.gain,bk);pr("old",o[0]);pr("v1",o[1]);return 0;}
struct PK{Plant p;float ki;};
int main(int argc,char**argv){if(argc==3)return fit(argv);auto A=load("targets_R1.txt"),B=load("targets_R3.txt");
 std::vector<PK> L={{{11.89,13.76,72.5,6.09,.1757,66.8,.126},68},{{11.6,.32,74.4,6.57,.1196,47.5,.1334},57},{{9.84,5.31,77,3.9,.0113,42.4,.184},66}},
  H={{{5.78,2.6,78.8,7.3,.0695,164.6,.0365},40},{{.54,3.85,73.3,10.95,.06,179.3,.03},43},{{4.82,8.65,79.4,8.22,.0563,142.5,.0315},60}},X=H,E=L;for(auto&x:E)x.p.fk-=15;for(auto&x:X){x.p.fk+=13;x.p.gap+=6;x.p.fksd*=1.2f;}
 auto avg=[&](const char*n,std::vector<PK>&P,std::vector<Cmd>&D,int ver,float hold){M t;for(auto&x:P){M m=ver==1?run<v1::WheelControl,v1::WheelConfig>(D,x.p,hold,40,x.ki):ver==3?run<v3::WheelControl,v3::WheelConfig>(D,x.p,hold,40,x.ki):run<v4::WheelControl,v4::WheelConfig>(D,x.p,hold,40,x.ki);
   double*a=(double*)&t,*b=(double*)&m;for(size_t i=0;i<sizeof(M)/8;i++){if(i==9)a[i]=std::max(a[i],b[i]);else a[i]+=b[i]/P.size();}}pr(n,t);};
 for(int l=0;l<4;l++){auto&P=l==0?L:l==1?H:l==2?X:E;auto&D=l==1||l==2?B:A;puts(l==0?"== 0 kg":l==1?"== 1.3 kg":l==2?"== heavier":"== very easy wheel (0 kg, friction -15 PWM)");avg("old",P,D,1,0);avg("v1 100",P,D,1,100);avg("v3 115",P,D,3,115);avg("v3 125",P,D,3,125);
  avg("v4 115",P,D,4,115);avg("v4 125",P,D,4,125);avg("v4 100",P,D,4,100);}}
