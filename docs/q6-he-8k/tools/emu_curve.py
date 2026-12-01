# Runs stock key_travel() under emulation and checks it against model.py.
exec(open('tools/emu.py').read())
h(0x8027a,6); h(0x8274a,1758)   # stock init values
setkey(0,0,40000,20000)
for raw in range(19000,41001,1000):
    print(raw, call(0xb088,[0,0,raw]))
exec(open('tools/model.py').read())
import random
bad=0
for _ in range(3000):
    z=random.randint(30000,60000); b=random.randint(5000,z-500); raw=random.randint(b-2000,z+2000)
    setkey(0,0,z,b); e=call(0xb088,[0,0,raw]); m=model(raw,z,b)
    if e!=m: bad+=1; 
    if e!=m and bad<5: print('mismatch',z,b,raw,e,m)
print('mismatches',bad)
