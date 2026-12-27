#!/usr/bin/env python3
"""Replay an AT+FREERUN log through timing loops offline.

The free-run log has, per PPS second, the open-loop PPSDIFF (TCXO vs GPSDO)
and the L1 phase errors (station vs TCXO). A loop's correction c(t) built
from those fixes gives the closed-loop PPSDIFF as ppsdiff + c (PPSDIFF and
the L1 phase error have opposite signs). Mirrors `Timebase::discipline_l1`.

    python3 analysis/loopsim.py analysis/ch7-sm-1794804817.log
"""
import re, math, sys
sys.path.insert(0, '.')
from plot_stability import adev_curve
f=sys.argv[1] if len(sys.argv)>1 else 'ch7-sm-1794804817.log'
free=False; fixes=[]; pps=[]; acc=[]
for line in open(f,errors='replace'):
    if line.startswith('FREERUN on'): free=True; continue
    if not free: continue
    if line.startswith('L1 OK'):
        m=re.search(r'phase_us=(-?[\d.]+)',line)
        if m: acc.append(float(m.group(1))*1000)
    elif line.startswith('+PPSDIFF'):
        m=re.search(r'ext-int_ns=(-?\d+), tai=(\d+)',line)
        if m and int(m.group(2))>1e9:
            k=len(pps)
            for j,e in enumerate(acc): fixes.append((k-1+(j+1)/(len(acc)+1), e))
            pps.append(float(m.group(1))); acc=[]
def sim(kind, tau_max=60.0):
    c=0.0; f=0.0; t_prev=None; locked=0.0; noise=100.0; rej=0; gated=0
    out=[]; fi=0
    for k in range(len(pps)):
        while fi<len(fixes) and fixes[fi][0]<=k:
            t,e0=fixes[fi]; fi+=1
            if t_prev is None: t_prev=t; c+=e0; continue  # first fix snaps
            dt=t-t_prev; c+=f*dt; t_prev=t
            e=e0-c
            if kind=='old':
                c+=e/5
                if abs(e)<20000: f+=max(-20,min(20,int(e/200)))
            else:
                tau=8+(tau_max-8)*min(1,locked/300)
                gate=max(6*1.25*noise,250)
                if abs(e)>gate and rej<8: rej+=1; gated+=1; continue
                rej=0; noise+=(min(abs(e),gate)-noise)/64
                d=min(max(dt,0.05),10)
                c+=e*min(2*d/tau,0.5); f+=e*d/tau**2; locked+=d
        # c at PPS time k (advance freq to k)
        cc=c+f*(k-(t_prev if t_prev is not None else k))
        out.append(pps[k]+cc)
    return out

old=dict(adev_curve([int(v) for v in sim('old')[400:]]))
res={f'PI {tm}':dict(adev_curve([int(v) for v in sim('pi',tm)[400:]])) for tm in (15,25,40,60)}
print('tau        old'+''.join(f'{n:>10}' for n in res))
for t in [1,10,20,50,100,200,500,1000,2000]:
    if t in old:
        print(f'{t:5d} {old[t]:9.3f}'+''.join(f'{res[n].get(t,float("nan")):10.3f}' for n in res))
