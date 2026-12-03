# Unicorn harness: loads the unpacked stock image (expects fw/ilm.bin, fw/ram_*.bin, fw/q6he8k.bin relative to cwd).
import sys,struct,glob
from unicorn import *
from unicorn.riscv_const import *
mu=Uc(UC_ARCH_RISCV,UC_MODE_RISCV32)
fl=open('fw/q6he8k.bin','rb').read()
mu.mem_map(0x80000000,0x40000); mu.mem_write(0x80000400,fl)
mu.mem_map(0,0x20000); mu.mem_write(0,open('fw/ilm.bin','rb').read())
mu.mem_map(0x80000,0x20000)
for f in glob.glob('fw/ram_000*.bin'):
    a=int(f.split('_')[1].split('.')[0],16)
    if 0x80000<=a<0xa0000: mu.mem_write(a,open(f,'rb').read())
mu.mem_map(0xf0400000,0x10000)
# enable FPU state (mstatus.FS) in case
try: mu.reg_write(UC_RISCV_REG_MSTATUS, 0x6000)
except Exception as e: pass
GP=0x88ca8
def call(fn,args,ret=0x1ff00):
    mu.reg_write(UC_RISCV_REG_GP,GP); mu.reg_write(UC_RISCV_REG_SP,0x9f000)
    for r,v in zip([UC_RISCV_REG_A0,UC_RISCV_REG_A1,UC_RISCV_REG_A2,UC_RISCV_REG_A3],args): mu.reg_write(r,v)
    mu.reg_write(UC_RISCV_REG_RA,ret)
    mu.emu_start(fn,ret,count=200000)
    return mu.reg_read(UC_RISCV_REG_A0)
def setkey(r,c,zero,bottom):
    mu.mem_write(0x87b08+(r*22+c)*4,struct.pack('<HH',zero,bottom))
def h(a,v): mu.mem_write(a,struct.pack('<H',v))
