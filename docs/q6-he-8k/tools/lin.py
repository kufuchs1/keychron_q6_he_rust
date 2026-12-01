# Linear RV32IMAFC disassembly that respects instruction length.
# usage: lin.py <file> <start> <end> [load_base=0x80000400]
import sys,capstone
d=open(sys.argv[1],"rb").read();B=int(sys.argv[4],16) if len(sys.argv)>4 else 0x80000400
md=capstone.Cs(capstone.CS_ARCH_RISCV,capstone.CS_MODE_RISCV32|capstone.CS_MODE_RISCVC)
s=int(sys.argv[2],16)-B;e=int(sys.argv[3],16)-B;o=s
while o<e:
    h=d[o]|d[o+1]<<8; ln=2 if (h&3)!=3 else 4
    ins=list(md.disasm(d[o:o+ln],B+o,1))
    t=f"{ins[0].mnemonic} {ins[0].op_str}" if ins else f".insn {d[o:o+ln][::-1].hex()}"
    print(f"{B+o:08x}: {t}"); o+=ln
