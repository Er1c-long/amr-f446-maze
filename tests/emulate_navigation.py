"""Execute the actual ARM C algorithm in Unicorn; not a Python reimplementation.
Requires: pip install unicorn pyelftools. Does not emulate STM32 peripherals/RTOS.
"""
import argparse, json, pathlib, struct, subprocess, sys
ROOT=pathlib.Path(__file__).resolve().parents[1]
ap=argparse.ArgumentParser();ap.add_argument('--toolchain',required=True);ap.add_argument('--testdeps');args=ap.parse_args()
if args.testdeps:sys.path.insert(0,str(pathlib.Path(args.testdeps).resolve()))
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC, UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC
from elftools.elf.elffile import ELFFile
out=ROOT/'tests'/'build';out.mkdir(exist_ok=True)
script=out/'test.ld'
script.write_text('ENTRY(run_tests)\nMEMORY { FLASH(rx): ORIGIN=0x08000000,LENGTH=512K\nRAM(rwx): ORIGIN=0x20000000,LENGTH=128K }\nSECTIONS { .text : { *(.text*) *(.rodata*) } >FLASH\n.data : { *(.data*) } >RAM\n.bss : { *(.bss*) *(COMMON) } >RAM\n}',encoding='ascii')
# GNU linker requires whitespace around assignments in MEMORY.
script.write_text(script.read_text().replace('ORIGIN=','ORIGIN = ').replace('LENGTH=','LENGTH = '),encoding='ascii')
gcc=pathlib.Path(args.toolchain)/'arm-none-eabi-gcc.exe';elf=out/'navigation_tests.elf'
cmd=[str(gcc),'-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O1','-g','-std=c11','-Wall','-Wextra','-Werror=implicit-function-declaration','-ffunction-sections','-fdata-sections','-nostartfiles','--specs=nosys.specs','-I'+str(ROOT/'firmware/Core/Inc'),str(ROOT/'firmware/Core/Src/navigation.c'),str(ROOT/'tests/test_navigation.c'),'-T'+str(script),'-Wl,--gc-sections','-lm','-lc','-o',str(elf)]
subprocess.run(cmd,check=True)
uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
uc.mem_map(0x08000000,512*1024);uc.mem_map(0x20000000,128*1024)
with elf.open('rb') as f:
 e=ELFFile(f);symbols={s.name:s['st_value'] for s in e.get_section_by_name('.symtab').iter_symbols()}
 for seg in e.iter_segments():
  if seg['p_type']=='PT_LOAD' and seg['p_filesz']:uc.mem_write(seg['p_vaddr'],seg.data())
uc.reg_write(UC_ARM_REG_C1_C0_2,0x00f00000);uc.reg_write(UC_ARM_REG_FPEXC,0x40000000)
uc.reg_write(UC_ARM_REG_SP,0x2001fff0);uc.reg_write(UC_ARM_REG_LR,0x0807fff1)
uc.emu_start(symbols['run_tests']|1,0x0807fff0,timeout=60000000,count=150000000)
done=struct.unpack('<I',uc.mem_read(symbols['test_done'],4))[0]
values=struct.unpack('<47I',uc.mem_read(symbols['test_result'],188))
floats=struct.unpack('<16f',uc.mem_read(symbols['test_values'],64))
checks=list(values)
report={'executed':'ARM Cortex-M4 navigation.c via Unicorn','completed':done==0x50415353,'checks':checks,'failed':[i for i,v in enumerate(checks) if v], 'diagnostics':list(floats[:5]),'hardware_validated':False}
(ROOT/'tests'/'navigation_test_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2));sys.exit(0 if report['completed'] and not report['failed'] else 1)
