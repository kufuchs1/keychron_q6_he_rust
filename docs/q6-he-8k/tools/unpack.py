# Unpack the SEGGER __SEGGER_init_table__ of the Q6 HE 8K stock image.
# usage: unpack.py <stock.bin> <outdir>   (table address is specific to v1.0.1 ANSI)
import sys,struct
d=open(sys.argv[1],'rb').read();B=0x80000400
def rd(a,n=1): return d[a-B:a-B+n]
def w(a): return struct.unpack_from('<I',d,a-B)[0]
mem={}  # addr->byte
def put(a,b): mem[a]=b
def get(a): return mem.get(a,0)
p=0x80012e88; log=[]
while True:
    h=w(p)
    if h==0x80026720:
        dst,n=w(p+4),w(p+8); p+=12
        for i in range(n): put(dst+i,0)
        log.append(('zero',hex(dst),hex(n)))
    elif h==0x80026734:
        dst,src,n=w(p+4),w(p+8),w(p+12); p+=16
        for i in range(n): put(dst+i,d[src-B+i])
        log.append(('copy',hex(dst),hex(src),hex(n)))
    elif h==0x800266c0:
        dst,src=w(p+4),w(p+8); p+=12; a0=dst; a1=src
        while True:
            c=d[a1-B]; a1+=1
            if c==0: break
            if c<0x80:
                for _ in range(c): put(a0,d[a1-B]); a0+=1; a1+=1
            else:
                c-=0x80
                if c==0: break
                o=d[a1-B]; a1+=1
                if o>=0x80: o=((o-0x80)<<8)+d[a1-B]; a1+=1
                s=a0-o
                for _ in range(c): put(a0,get(s)); a0+=1; s+=1
        log.append(('pack',hex(dst),hex(src),hex(a0-dst),'srcend',hex(a1)))
    elif h==0x80026750:
        dst,src,n=w(p+4),w(p+8),w(p+12); p+=16; a0=dst;a1=src;a2=n
        done=False
        while not done:
            a3=d[a1-B];a1+=1;a5=8;a4=0
            while True:
                t=a3&1;a3>>=1
                if not t: a4=d[a1-B];a1+=1
                put(a0,a4);a0+=1;a2-=1
                if a2==0: done=True;break
                a5-=1
                if a5==0: break
        log.append(('zpack',hex(dst),hex(src),hex(n)))
    else:
        log.append(('END',hex(p),hex(h))); break
for l in log: print(*l)
# dump regions
import itertools
addrs=sorted(mem); regions=[]
s=addrs[0];prev=s
for a in addrs[1:]:
    if a!=prev+1: regions.append((s,prev+1)); s=a
    prev=a
regions.append((s,prev+1))
for s,e in regions:
    print('region',hex(s),hex(e))
    open(f"{sys.argv[2]}/ram_{s:08x}.bin",'wb').write(bytes(get(a) for a in range(s,e)))
# merged ILM image (code runs from ILM at 0x0)
ilm_end=max(e for s,e in regions if e<=0x20000)
open(f"{sys.argv[2]}/ilm.bin",'wb').write(bytes(get(a) for a in range(0,ilm_end)))
print('wrote ilm.bin', hex(ilm_end))
