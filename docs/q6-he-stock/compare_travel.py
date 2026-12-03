# Note: an independent Python re-implementation; verify.py (stock code under emulation) is authoritative.
# Compare stock Q6 HE travel (bit-faithful f32 model of 0x08009CC0) with this repo's LUT approach.
import numpy as np, struct
f=lambda v: np.float32(v)
c0,c1,c2,c3=f(426.88962),f(-0.48358),f(2.04637e-4),f(-2.99368e-8); Z0=f(0.83721923828125)
def P32(x):
    x=f(x); s14=f(c0+x*c1); s14=f(s14+x*f(x*c2)); s13=f(f(x*c3)*x); s14=f(s14+x*s13); return s14
def stock(raw,zero,full):
    x=(raw+3121-zero)&0xffff
    if x>3121: return 0
    scale=f(f(40.0)/f(P32((3121+full-zero)&0xffff)-Z0))
    t=f(f(P32(x)-Z0)*scale); v=int(f(f(0.5)+t*f(6.0)))
    return min(v,245)
P=lambda x: 426.88962-0.48358*x+2.04637e-4*x*x-2.99368e-8*x**3
def repo(raw,zero,full):
    raw=min(max(raw,1200),3500); z=min(max(zero,1200),3500); fu=min(max(full,1200),3500)
    return min(int((P(raw)-P(z))*240/(P(fu)-P(z))),240) if raw<=zero else 0
for zero in (2700,2900,3121,3300,3450,3600):
    full=zero-900
    worst=max(((abs(stock(r,zero,full)-repo(r,zero,full)),r) for r in range(full,zero+1)))
    mid=zero-450
    print(f"zero={zero} full={full}: worst diff {worst[0]} units (1/60 mm) at raw {worst[1]};  mid-stroke stock {stock(mid,zero,full)} vs repo {repo(mid,zero,full)}")
print('---')
for zero in (3000,3050,3200,3250):
  for rng in (800,1000):
    full=zero-rng
    w=max(abs(stock(r,zero,full)-repo(r,zero,full)) for r in range(full,zero+1))
    print(zero,rng,'worst',w)
