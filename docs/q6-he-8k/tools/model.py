# Bit-exact model of stock key_travel() (ILM 0xB088). Defaults = stock OFFSET/MAXV.
import numpy as np, math, struct
C=[3543.8745986388653,-0.3508944499803175,2.7904088559558367e-05,-1.1323419928619666e-09,2.204793294015318e-14,-1.704359892821573e-19]
f32=lambda v: struct.unpack('<f',struct.pack('<f',v))[0]
def model(raw,zero,bottom,off=6,maxv=1758):
    v=min(raw,zero); v=max(v,bottom)
    y=f32(f32(f32(v-bottom)*f32(31509.0))/f32(zero-bottom)); y=f32(y+13651.0)
    y=int(y)
    if y>45160: y=45160
    x=float(y)
    p=C[0]+C[1]*x
    for k in range(2,6): p+= C[k]*x**k
    t=int(p+0.5)
    a=(t-off)&0xffff; m=(maxv-off-75)
    return a if a<m else m
