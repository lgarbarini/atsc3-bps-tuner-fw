"""airspy packed 12-bit real 20 Msps (channel at Fs/4) -> 6.912 Msps SC16, overlap-discard FFT blocks."""
import sys,numpy as np
raw=np.memmap(sys.argv[1],dtype='<u4',mode='r')
def rms(w):
    w=w[:len(w)//3*3].reshape(-1,3); return float(np.std(np.r_[w[:,0]>>20,(w[:,0]>>8)&0xfff,w[:,2]&0xfff].astype(np.float32)))
# a short USB transfer shifts the 3-word packing: pick the word phase per segment, drop words to realign
S=3*5120; parts=[]; ph=0; st=0; slips=0
for i in range(0,len(raw)-S-3,S):
    r=[rms(np.asarray(raw[i+k:i+k+3072])) for k in range(3)]
    k=int(np.argmin(r))
    if k!=ph and r[k]<0.5*r[ph]:
        e=st+(i+ph-st)//3*3; parts.append((st,e)); st=i+k; ph=k; slips+=1
parts.append((st,st+(len(raw)-st)//3*3))
if slips: raw=np.concatenate([raw[a:b] for a,b in parts])
print('packing slips fixed:',slips); n3=len(raw)//3
N=2_000_000; OV=100_000; M=N*216//625; ov=OV*216//625
assert N*216%625==0 and OV*216%625==0
def samples(s,n):  # s,n multiples of 8
    w=np.asarray(raw[s//8*3:(s+n)//8*3]).reshape(-1,3); a,b,c=w.T
    o=np.empty((len(w),8),np.float32)
    o[:,0]=a>>20; o[:,1]=(a>>8)&0xfff; o[:,2]=((a&0xff)<<4)|(b>>28); o[:,3]=(b>>16)&0xfff
    o[:,4]=(b>>4)&0xfff; o[:,5]=((b&0xf)<<8)|(c>>24); o[:,6]=(c>>12)&0xfff; o[:,7]=c&0xfff
    return o.ravel()-2048
f=open(sys.argv[2],'wb'); scale=None; s=0; tot=n3*8; cen=N//4; h=M//2
while s+N<=tot:
    x=samples(s,N)
    if s==0: print('raw rms',x.std().round(1),'min/max',x.min(),x.max(),'clip frac',np.mean(np.abs(x)>=2047))
    X=np.fft.rfft(x)[cen-h:cen+h]
    y=np.fft.ifft(np.fft.ifftshift(X))*(M/N)
    y=y[ov:M-ov]
    if scale is None: scale=2500/y.std()
    o=np.empty(2*len(y),'<i2'); o[0::2]=np.clip((y.real*scale).round(),-32767,32767); o[1::2]=np.clip((y.imag*scale).round(),-32767,32767)
    o.tofile(f); s+=N-2*OV
f.close()
