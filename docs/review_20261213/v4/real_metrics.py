"""Per-wheel measures from the flight logs, the fitting targets of sim_replay.cpp.
Run from the repository root: py -3.11 docs/review_20261213/v4/real_metrics.py"""
import sys,io,contextlib
sys.path.insert(0,'docs/review_20261213')
with contextlib.redirect_stdout(io.StringIO()):
    import compare_motion as c
import numpy as np
# per-wheel metrics on 4 Hz data + start-from-zero profile
for name,path,win in c.RUNS:
    R=c.load(path,win); M=[r for r in R if r['type']=='mot']
    n=still=over=0; t0=[];seg=[];rel=[]
    for s in c.SIDES:
        start=None;moved=True
        for i,m in enumerate(M):
            tg=m[s+'_target_mps']; k=np.sign(tg); v=m[s+'_raw_mps']*k; p=m[s+'_pwm']*k
            if abs(tg)<.08: start=None; prevk=0; continue
            n+=1; still+=v<.015; over+=v>1.45*abs(tg)
            if i and abs(M[i-1][s+'_target_mps'])<.02 : start=m['t']; moved=False
            if start is not None and not moved:
                if v>.05: t0.append(m['t']-start); moved=True
                else: seg.append((m['t']-start,p))
            if i and M[i-1][s+'_raw_mps']*k<.015 and v>=.03 and i+3<len(M):
                r=[x[s+'_raw_mps']*k/abs(tg) for x in M[i:i+4]]
                rel.append((min(r[1:])<.15,max(r)>1.45))
    a=np.array(rel).mean(0)*100
    seg=np.array(seg)
    prof=' '.join(f"{b:.2f}s:{np.median(seg[(seg[:,0]>=b)&(seg[:,0]<b+.25),1]):.0f}" for b in np.arange(0,2.5,.25) if ((seg[:,0]>=b)&(seg[:,0]<b+.25)).sum()>2)
    print(f"{name}: wheel still {100*still/n:.0f}% over {100*over/n:.1f}% | any release n={len(rel)} restop {a[0]:.0f}% over {a[1]:.0f}% | start p50 {np.median(t0):.2f} p90 {np.percentile(t0,90):.2f} | pwm while standing {prof}")
    br=[]
    for s in c.SIDES:
        for i,m in enumerate(M):
            tg=m[s+'_target_mps'];k=np.sign(tg)
            if i and abs(tg)>.08 and M[i-1][s+'_target_mps']*k>.08 and abs(M[i-1][s+'_raw_mps'])<.015 and m[s+'_raw_mps']*k>=.03:
                br.append((M[i-1][s+'_pwm']*k,m[s+'_pwm']*k))
    lo,hi=np.array(br).T
    print(f"   first motion, n={len(br)}: PWM of the standing sample before p10/p50/p90 {np.percentile(lo,[10,50,90]).round()}, of the moving sample {np.percentile(hi,[10,50,90]).round()}; moving sample below 75 PWM: {100*np.mean(hi<75):.0f}%")
