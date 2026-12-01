# Naive constant propagation; prints loads/stores with resolved addresses and calls with constant args.
# usage: cp2.py <file> <load_base> <start> <end>
import sys,capstone
from capstone import riscv as R
d=open(sys.argv[1],'rb').read();B=int(sys.argv[2],16);S=int(sys.argv[3],16);E_=int(sys.argv[4],16)
md=capstone.Cs(capstone.CS_ARCH_RISCV,capstone.CS_MODE_RISCV32|capstone.CS_MODE_RISCVC);md.detail=True
M=lambda v:v&0xffffffff
CALLER=['ra','t0','t1','t2','a0','a1','a2','a3','a4','a5','a6','a7','t3','t4','t5','t6']
BR=('beq','bne','blt','bge','bltu','bgeu','c.beqz','c.bnez','beqz','bnez','blez','bgez','bltz','bgtz','bgt','ble','bgtu','bleu')
ARITH={'addi':'+','c.addi':'+','c.addi16sp':'+','c.addi4spn':'+','add':'+','c.add':'+','slli':'<<','c.slli':'<<','or':'|','c.or':'|','ori':'|','xori':'^','xor':'^','c.xor':'^','andi':'&','and':'&','c.and':'&','c.andi':'&','sub':'-','c.sub':'-','srli':'>>','c.srli':'>>'}
regs={};o=S-B
while o<E_-B:
    h=d[o]|d[o+1]<<8; ln=2 if (h&3)!=3 else 4
    L=list(md.disasm(d[o:o+ln],B+o,1)); o+=ln
    if not L: regs={}; continue
    i=L[0]; m=i.mnemonic; ops=i.operands
    rn=lambda op:i.reg_name(op.reg)
    def val(op):
        if op.type==R.RISCV_OP_REG: return 0 if rn(op)=='zero' else regs.get(rn(op))
        if op.type==R.RISCV_OP_IMM: return op.imm
    try:
        if m in('lui','c.lui'): regs[rn(ops[0])]=M(ops[1].imm<<12); continue
        if m=='auipc': regs[rn(ops[0])]=M(i.address+(ops[1].imm<<12)); continue
        if m in('li','c.li'): regs[rn(ops[0])]=M(ops[1].imm); continue
        if m in('mv','c.mv'):
            v=val(ops[1]); 
            if v is None: regs.pop(rn(ops[0]),None)
            else: regs[rn(ops[0])]=v
            continue
        if m in ARITH:
            dst=rn(ops[0])
            if len(ops)==2: a=regs.get(dst); b=val(ops[1])
            else: a=val(ops[1]); b=val(ops[2])
            if a is None or b is None: regs.pop(dst,None); continue
            regs[dst]=M(eval(f'a{ARITH[m]}(b&0xffffffff)')) if ARITH[m]!='-' else M(a-b); continue
        if m in('sw','sh','sb','c.sw','c.swsp','lw','lh','lhu','lb','lbu','c.lw','c.lwsp'):
            mem=ops[1]; st=m.startswith(('s','c.s'))
            if mem.type==R.RISCV_OP_MEM:
                b=0 if i.reg_name(mem.mem.base)=='zero' else regs.get(i.reg_name(mem.mem.base))
                if b is not None:
                    ea=M(b+mem.mem.disp)
                    v=val(ops[0]) if st else None
                    print(f"{i.address:08x} {m:5} ea={ea:08x} val={'?' if v is None else hex(v)}")
            if not st: regs.pop(rn(ops[0]),None)
            continue
        if m in('jal','c.jal','jalr','c.jalr','call'):
            if m in('jal','c.jal'):
                tgt=M(i.address+ops[-1].imm); 
                link = (m=='c.jal') or (len(ops)==2 and rn(ops[0])=='ra') or len(ops)==1
            else:
                tgt=regs.get(rn(ops[0])) if m=='c.jalr' else regs.get(rn(ops[1])) if len(ops)>1 else None; link=True
            args=' '.join(f"{r}={hex(regs[r])}" for r in ['a0','a1','a2','a3','a4','a5'] if r in regs)
            print(f"{i.address:08x} CALL {('?' if tgt is None else hex(tgt))} {args}")
            for r in CALLER: regs.pop(r,None)
            continue
        if m in ('j','c.j','ret','c.jr','jr','mret','tail'): regs={}; continue
        if m in BR: continue
        if ops and ops[0].type==R.RISCV_OP_REG: regs.pop(rn(ops[0]),None)
    except Exception as e:
        regs={}
