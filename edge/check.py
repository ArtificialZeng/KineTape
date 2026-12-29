"""Execute the same 100 dispatch profiles through C, Thumb and RV32IM."""
from pathlib import Path
import json, struct, subprocess, hashlib, platform
import unicorn as uc
from unicorn import arm_const as arm, riscv_const as riscv
from elftools.elf.elffile import ELFFile

ROOT=Path(__file__).resolve().parents[1]
TARGET=ROOT/"target/edge"
MODEL=ROOT/"edge/platoon.bin"
TABLE,GOALS,RESULT,TOP,END=0x30000,0x31000,0x32000,0x34000,0x18000


def check(rows, results):
    if len(results)!=len(rows):
        raise RuntimeError("incomplete results")
    for row,(mask,loss) in zip(rows,results):
        want=int(row["native_dp_mask_hex"],16),row["plans"]["optimum"]["integer_loss"]
        if (mask,loss)!=want:
            raise RuntimeError(f'seed {row["seed"]} got {(mask,loss)} expected {want}')
    return hashlib.sha256(b''.join(struct.pack("<QQ",m,v) for m,v in results)).hexdigest()


def emulate(name,blob,rows):
    with (TARGET/(name+".elf")).open("rb") as f:
        elf=ELFFile(f)
        entry=elf.header.e_entry
        sections=[(s.header.sh_addr,s.data()) for s in elf.iter_sections()
                  if s.header.sh_size and s.header.sh_flags & 2]
        text=elf.get_section_by_name(".text").data()
    if name=="m4":
        m=uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
        m.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
        regs=[arm.UC_ARM_REG_R0,arm.UC_ARM_REG_R1,arm.UC_ARM_REG_R2,
              arm.UC_ARM_REG_SP,arm.UC_ARM_REG_LR]
        pc=arm.UC_ARM_REG_PC
    else:
        m=uc.Uc(uc.UC_ARCH_RISCV,uc.UC_MODE_RISCV32)
        regs=[riscv.UC_RISCV_REG_A0,riscv.UC_RISCV_REG_A1,riscv.UC_RISCV_REG_A2,
              riscv.UC_RISCV_REG_SP,riscv.UC_RISCV_REG_RA]
        pc=riscv.UC_RISCV_REG_PC
    m.mem_map(0x10000,0x30000)
    for addr,data in sections:
        if addr<0x10000 or addr+len(data)>=TABLE:
            raise ValueError("ELF layout outside code region")
        m.mem_write(addr,data)
    m.mem_write(TABLE,blob)
    m.mem_protect(0x10000,0x20000,uc.UC_PROT_READ|uc.UC_PROT_EXEC)
    m.mem_protect(TABLE,0x1000,uc.UC_PROT_READ)
    out=[]
    for row in rows:
        m.mem_write(GOALS,struct.pack("<64i",*row["advances_um"]))
        m.mem_write(RESULT,b"\xff"*16)
        for r,v in zip(regs,[TABLE,GOALS,RESULT,TOP,END+(name=="m4")]):
            m.reg_write(r,v)
        m.emu_start(entry,END,count=500000)
        if m.reg_read(pc)!=END or m.reg_read(regs[3])!=TOP:
            raise RuntimeError(f"{name} did not return cleanly")
        out.append(struct.unpack("<QQ",m.mem_read(RESULT,16)))
    return dict(code_section_bytes=len(text),allocated_section_bytes=sum(len(b) for a,b in sections),
                code_sha256=hashlib.sha256(text).hexdigest(),profiles=len(out),plans_sha256=check(rows,out))


def main():
    rows=json.loads((ROOT/"results/dispatch.json").read_text())["records"]
    blob=MODEL.read_bytes()
    if len(blob)!=4016 or [r["seed"] for r in rows]!=list(range(3000,3100)):
        raise RuntimeError("wrong test fixture")
    stdin="".join(" ".join(map(str,r["advances_um"]))+"\n" for r in rows)
    text=subprocess.check_output([TARGET/"solve",MODEL],input=stdin,text=True)
    native=[(int(x,16),int(y)) for x,y in (t.split() for t in text.splitlines())]
    report=dict(host_machine=platform.machine(),unicorn_version=uc.__version__,
                table_bytes=len(blob),table_sha256=hashlib.sha256(blob).hexdigest(),
                native_c=dict(profiles=len(native),plans_sha256=check(rows,native)),
                cortex_m4_emulated=emulate("m4",blob,rows),rv32im_emulated=emulate("rv32",blob,rows),
                all_masks_and_integer_losses_match=True,physical_board_tested=False)
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
