"""Run the stock Q6 HE v1.2.1 auto-calibration (0x0800907C) under Unicorn.

feed(row, col, raw, now_ms) calls it exactly like the per-reading path does (the
|Δraw| > 4 gate is the caller's job). Timer reads are hooked to return `now_ms`;
EEPROM writes and the per-key profile refresh are stubbed out (they don't feed back).
"""
import os, struct
from unicorn import *
from unicorn.arm_const import *
BIN = os.environ.get('Q6HE_BIN', 'q6he.bin')
mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
mu.mem_map(0x08000000, 0x40000); mu.mem_write(0x08000000, open(BIN, 'rb').read())
mu.mem_map(0x20000000, 0x20000)
mu.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
AC, CAL, EEP = 0x200033bc, 0x200055f8, 0x2000547c
STOP = 0x1ff00
NOW = [0]
TIMER_READ, TIMER_ELAPSED = 0x08017dfc, 0x08017ee0
STUBS = {0x08008a10: 0, 0x080083b8: 0, 0x08012130: 1, 0x08012a94: 0, 0x08012b3c: 0}
def hook(uc, addr, size, _):
    a = addr & ~1
    if a in (TIMER_READ, TIMER_ELAPSED) or a in STUBS:
        if a == TIMER_READ: r = NOW[0] & 0xffffffff
        elif a == TIMER_ELAPSED: r = (NOW[0] - uc.reg_read(UC_ARM_REG_R0)) & 0xffffffff
        else: r = STUBS[a]
        uc.reg_write(UC_ARM_REG_R0, r)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))
for a in [TIMER_READ, TIMER_ELAPSED, *STUBS]:
    mu.hook_add(UC_HOOK_CODE, hook, begin=a, end=a + 1)

def _cal_addr(base, r, c): return base + r * 63 + c * 3
def set_cal(base, r, c, zero, full):
    mu.mem_write(_cal_addr(base, r, c), bytes([zero & 0xff, ((zero >> 8) & 0xf) | ((full & 0xf) << 4), (full >> 4) & 0xff]))
def get_cal(base, r, c):
    b = mu.mem_read(_cal_addr(base, r, c), 3)
    return b[0] | (b[1] & 0xf) << 8, b[2] << 4 | b[1] >> 4
def reset_key(r, c, zero, full, eep=None, held=False):
    mu.mem_write(AC + r * 0xd2 + c * 10, bytes([2 if held else 0] + [0] * 9))
    set_cal(CAL, r, c, zero, full)
    ez, ef = eep if eep else (zero, full)
    set_cal(EEP, r, c, ez, ef)
def state(r, c): return mu.mem_read(AC + r * 0xd2 + c * 10, 2)
def feed(r, c, raw, now):
    NOW[0] = now
    mu.reg_write(UC_ARM_REG_SP, 0x2001f000); mu.reg_write(UC_ARM_REG_LR, STOP | 1)
    for reg, v in zip([UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2], [r, c, raw]): mu.reg_write(reg, v)
    mu.emu_start(0x0800907c | 1, STOP, count=2_000_000)
