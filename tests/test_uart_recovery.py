"""Inject a UART error into the linked field ELF. DMA/RTOS calls are simulated."""
import argparse
from pathlib import Path
import struct
import sys

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--testdeps")
args = parser.parse_args()
if args.testdeps:
    sys.path.insert(0, str(Path(args.testdeps).resolve()))

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_SP

uc = Uc(UC_ARCH_ARM, UC_MODE_MCLASS | UC_MODE_THUMB)
for base, size in [(0x08000000, 512*1024), (0x20000000, 128*1024),
                   (0x40011000, 4096), (0xE0001000, 4096)]:
    uc.mem_map(base, size)
with (Path(__file__).resolve().parents[1]/"firmware/build/CodingDay45.elf").open("rb") as f:
    elf = ELFFile(f)
    sym = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
    for seg in elf.iter_segments():
        if seg["p_type"] == "PT_LOAD" and seg["p_filesz"]:
            uc.mem_write(seg["p_vaddr"], seg.data())

def word(name):
    return struct.unpack("<I", uc.mem_read(sym[name], 4))[0]

def finish(value=0):
    uc.reg_write(UC_ARM_REG_R0, value)
    uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

def stub(name, handler):
    address = sym[name] & ~1
    uc.hook_add(UC_HOOK_CODE, lambda *_: handler(), begin=address, end=address)

stop = 0x0807fff0
def invoke(name, argument=0):
    uc.reg_write(UC_ARM_REG_SP, 0x2001fff0)
    uc.reg_write(UC_ARM_REG_LR, stop | 1)
    uc.reg_write(UC_ARM_REG_R0, argument)
    uc.emu_start(sym[name] | 1, stop, count=500000)

attempts = []
def start_dma():
    attempts.append("start")
    finish()
    if attempts == ["start","abort","start"]:
        uc.emu_stop()

reads = 0
def read_queue():
    global reads
    reads += 1
    if reads == 1:
        # One valid descriptor followed by complete normal scan nodes.
        data = bytes.fromhex("A5 5A 05 00 00 40 81") + bytes([6,1,1,32,3])*249
        uc.mem_write(sym["blocks"], data[:1250])
        uc.mem_write(uc.reg_read(UC_ARM_REG_R1), struct.pack("<III",0,0,0))
        finish()
    else:
        finish(1)
        if reads == 2:
            uc.emu_stop()  # Interrupt an already synchronized receiver.

uc.mem_write(sym["huart1"], struct.pack("<I",0x40011000))
stub("osKernelGetTickCount", lambda: finish(100))
stub("HAL_UART_GetError", lambda: finish(8))  # HAL_UART_ERROR_ORE
stub("osDelay", finish)
stub("HAL_UART_Transmit", finish)
stub("HAL_UART_Receive_DMA", start_dma)
stub("HAL_UART_AbortReceive", lambda: (attempts.append("abort"), finish()))
stub("osMessageQueueGet", read_queue)
invoke("lidar_task")
assert reads == 2 and attempts == ["start"] and word("lidar_stamp") == 100
task = uc.context_save()
stack = bytes(uc.mem_read(0x2001e000, 8192))
invoke("HAL_UART_ErrorCallback", sym["huart1"])
assert word("lidar_error_epoch") == 1 and word("lidar_good_epoch") == 0
assert word("faults") == 0 and word("lidar_hal_error") == 8
uc.mem_write(0x2001e000, stack)
uc.context_restore(task)
uc.emu_start(uc.reg_read(UC_ARM_REG_PC) | 1, stop, count=300000)
assert attempts == ["start","abort","start"]
invoke("HAL_UART_ErrorCallback", sym["huart3"])
assert word("faults") == 2 and word("bluetooth_hal_error") == 8
print("PASS: synchronized lidar receiver restarted DMA; Bluetooth error latched fault 2.")
