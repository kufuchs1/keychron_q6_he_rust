# Run stock Q6 HE v1.2.1 travel code (init 0x08008C4C, per-reading 0x08009CC0) under Unicorn.
import struct, sys
from unicorn import *
from unicorn.arm_const import *
import os
BIN=os.environ.get('Q6HE_BIN','q6he.bin')
d=open(BIN,'rb').read()
mu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
try: mu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
except Exception: pass
mu.mem_map(0x08000000,0x40000); mu.mem_write(0x08000000,d)
mu.mem_map(0x20000000,0x20000)
# isolate the pure travel math: NOP the auto-calibration call (bl 0x0800907C) at 0x08009D20
mu.mem_write(0x08009d20, bytes.fromhex('00bf00bf'))
mu.reg_write(UC_ARM_REG_FPEXC, 0x40000000)   # enable VFP
CAL=0x200055f8; SCALE=0x200031c0; KEYS=0x20004c1c; FLAG=0x200033ba
STOP=0x1ff00
def setcal(r,c,zero,full):
    a=CAL+r*63+c*3
    mu.mem_write(a,bytes([zero&0xff,((zero>>8)&0xf)|((full&0xf)<<4),(full>>4)&0xff]))
def run(fn,args,until=STOP):
    mu.reg_write(UC_ARM_REG_SP,0x2001f000); mu.reg_write(UC_ARM_REG_LR,STOP|1)
    for r,v in zip([UC_ARM_REG_R0,UC_ARM_REG_R1,UC_ARM_REG_R2],args): mu.reg_write(r,v)
    mu.emu_start(fn|1,until,count=100000)
def stock_init(): run(0x08008c4c,[])
def stock_travel(r,c,raw):
    mu.mem_write(FLAG,b'\0')
    a=KEYS+r*0x165+c*17
    mu.mem_write(a+9,b'\0\0')                       # last_raw=0 so the noise gate never skips
    run(0x08009cc0,[r,c,raw],until=0x08009e08)
    return mu.reg_read(UC_ARM_REG_R10)&0xff
if __name__=='__main__':
    setcal(0,0,3121,2221); stock_init()
    print([stock_travel(0,0,r) for r in (3121,3000,2671,2400,2221,2000)])
