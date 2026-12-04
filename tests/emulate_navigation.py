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
cmd=[str(gcc),'-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-O1','-g','-std=c11','-Wall','-Wextra','-Werror=implicit-function-declaration','-ffunction-sections','-fdata-sections','-nostartfiles','--specs=nosys.specs','-I'+str(ROOT/'firmware/Core/Inc'),str(ROOT/'firmware/Core/Src/navigation.c'),str(ROOT/'tests/test_navigation.c'),str(ROOT/'tests/test_footprint_replay.c'),'-Wl,-u,footprint_regression','-T'+str(script),'-Wl,--gc-sections','-lm','-lc','-o',str(elf)]
subprocess.run(cmd,check=True)
uc=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
uc.mem_map(0x08000000,512*1024);uc.mem_map(0x20000000,128*1024)
with elf.open('rb') as f:
 e=ELFFile(f);symbols={s.name:s['st_value'] for s in e.get_section_by_name('.symtab').iter_symbols()}
 for seg in e.iter_segments():
  if seg['p_type']=='PT_LOAD' and seg['p_filesz']:uc.mem_write(seg['p_vaddr'],seg.data())
uc.reg_write(UC_ARM_REG_C1_C0_2,0x00f00000);uc.reg_write(UC_ARM_REG_FPEXC,0x40000000)
def execute(name):
    uc.reg_write(UC_ARM_REG_SP, 0x2001fff0)
    uc.reg_write(UC_ARM_REG_LR, 0x0807fff1)
    uc.emu_start(symbols[name] | 1, 0x0807fff0, timeout=120000000, count=1200000000)
    if uc.reg_read(UC_ARM_REG_PC) != 0x0807fff0:
        raise RuntimeError(name + ' did not finish')
    return uc.reg_read(UC_ARM_REG_R0)

execute('run_tests')
checks = struct.unpack('<58I', uc.mem_read(symbols['test_result'], 58*4))
done = struct.unpack('<I', uc.mem_read(symbols['test_done'], 4))[0]
replay_error = execute('footprint_regression')
rows = list(struct.iter_unpack('<4I', uc.mem_read(symbols['replay_result'], 96)))
report = {
    'completed': done == 0x50415353,
    'navigation_checks': len(checks),
    'failed': [i for i, v in enumerate(checks) if v],
    'replay_columns': ['final_state','drive_reason','forward_commands','turn_commands'],
    'runs': dict(zip(['first_start','second_start','second_with_150mm_wall','dec03_170219_start','dec03_front_cable_start','dec03_180002_parked'],rows)),
    'replay_passed': replay_error == 0,
    'moving_cable_replay': dict(zip(
        ['final_state','drive_reason','forward_frames_after_12s','near_cell_occupied'],
        struct.unpack('<4I', uc.mem_read(symbols['moving_replay_result'],16)))),
    'third_outbound_replay': dict(zip(
        ['final_state','drive_reason','forward_frames_after_12s','sample_cell_occupied'],
        struct.unpack('<4I', uc.mem_read(symbols['third_replay_result'],16)))),
    'left_start_replay': dict(zip(
        ['moving_first_3s','moving','total'], struct.unpack('<3I',uc.mem_read(symbols['left_start_commands'],12)))),
    'hardware_validated': False
}
print(json.dumps(report, indent=2))
(out/'field_replay_report.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
sys.exit(0 if report['completed'] and not report['failed'] and not replay_error else 1)
