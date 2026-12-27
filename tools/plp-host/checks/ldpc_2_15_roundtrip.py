import sys; import pathlib; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import plpdec as P, numpy as np
rng=np.random.default_rng(1)
K,N,q1,q2,m1,m2=2160,16200,9,30,3240,10800
tab=P.T['ldpc_tab_2_15S']
info=rng.integers(0,2,K).astype(np.int8)
# gr-atsc3 encoder
buf=np.zeros(m1+m2,np.int8); im=0; aux=[]
for row in tab:
    xs=row[1:1+row[0]]
    for n in range(360):
        for x in xs:
            r=(x+n*q1)%m1 if x<m1 else m1+(x-m1+n*q2)%m2
            if im<K: buf[r]^=info[im]
            else: aux.append((r,im))
        im+=1
for j in range(1,m1): buf[j]^=buf[j-1]
cw=np.zeros(N,np.int8); cw[:K]=info
for t in range(q1):
    for s in range(360): cw[K+360*t+s]=buf[q1*s+t]
for r,i in aux: buf[r]^=cw[i]
for t in range(q2):
    for s in range(360): cw[K+m1+360*t+s]=buf[m1+q2*s+t]
chk,var,M=P.ldpc_H(N,2)
sy=np.bincount(chk,weights=cw[var],minlength=M).astype(int)%2
print('encoded syndrome',sy.sum())
llr=(1-2.0*cw)*rng.uniform(0.5,10,N)
flip=rng.random(N)<0.04; llr[flip]*=-0.3
hb,it,w=P.ldpc_decode(llr,chk,var,M,iters=60)
print('decode synd',w,'iters',it,'bit errors',(hb!=cw).sum())
