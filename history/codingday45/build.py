"""Reproducible GNU Arm build; no CubeMX generation required."""
import argparse, concurrent.futures, os, pathlib, shutil, subprocess, sys
ROOT=pathlib.Path(__file__).resolve().parent
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--toolchain',help='directory containing arm-none-eabi-gcc');ap.add_argument('--part1',type=int,choices=range(5),default=0);ap.add_argument('--stationary',action='store_true',help='disable motor PWM for RTOS measurement');args=ap.parse_args()
    gcc=str(pathlib.Path(args.toolchain)/'arm-none-eabi-gcc.exe') if args.toolchain else shutil.which('arm-none-eabi-gcc')
    if not gcc: raise SystemExit('Set --toolchain to STM32CubeIDE GNU tools/bin or add ARM GCC to PATH.')
    os.chdir(ROOT);out=pathlib.Path('build_stationary' if args.stationary else 'build');out.mkdir(exist_ok=True)
    inc=['Core/Inc','Drivers/STM32F4xx_HAL_Driver/Inc','Drivers/STM32F4xx_HAL_Driver/Inc/Legacy','Drivers/CMSIS/Device/ST/STM32F4xx/Include','Drivers/CMSIS/Include','Middlewares/Third_Party/FreeRTOS/Source/include','Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2','Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F']
    flags=['-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-DPART1_MODE='+str(args.part1),'-DUSE_HAL_DRIVER','-DSTM32F446xx','-O1','-g3','-ffunction-sections','-fdata-sections','-Wall','-Wextra']+['-I'+i for i in inc]
    if args.stationary:flags.append('-DMOTOR_ENABLE=0')
    src=list(pathlib.Path('Core/Src').glob('*.c'))
    hal=['hal','hal_cortex','hal_rcc','hal_rcc_ex','hal_flash','hal_flash_ex','hal_flash_ramfunc','hal_gpio','hal_dma','hal_dma_ex','hal_pwr','hal_pwr_ex','hal_tim','hal_tim_ex','hal_uart','hal_i2c','hal_i2c_ex','hal_adc','hal_adc_ex']
    src += [pathlib.Path('Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_'+s+'.c') for s in hal]
    fr=pathlib.Path('Middlewares/Third_Party/FreeRTOS/Source')
    src += [fr/(s+'.c') for s in ['croutine','event_groups','list','queue','stream_buffer','tasks','timers']]
    src += [fr/'CMSIS_RTOS_V2/cmsis_os2.c',fr/'portable/GCC/ARM_CM4F/port.c',fr/'portable/MemMang/heap_4.c',pathlib.Path('Application/User/Startup/startup_stm32f446retx.s')]
    def compile_one(s):
        obj=out/(str(s).replace('/','_').replace('\\','_')+'.o')
        cmd=[gcc]+flags+(['-std=gnu11'] if s.suffix=='.c' else [])+['-c',str(s),'-o',str(obj)]
        r=subprocess.run(cmd,capture_output=True,text=True,errors="replace");return obj,r.returncode,r.stdout+r.stderr
    logs=[];objects=[];failed=False
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        for obj,code,log in pool.map(compile_one,src):
            objects.append(str(obj));logs.append(log);failed|=bool(code)
            if log:print(log)
    if not failed:
        cmd=[gcc]+flags+objects+['-TSTM32F446RETX_FLASH.ld','--specs=nano.specs','--specs=nosys.specs','-Wl,--gc-sections','-Wl,-Map='+str(out/'CodingDay45.map'),'-Wl,--start-group','-lc','-lm','-Wl,--end-group','-o',str(out/'CodingDay45.elf')]
        r=subprocess.run(cmd,capture_output=True,text=True,errors="replace");logs.append(r.stdout+r.stderr);print(r.stdout+r.stderr);failed=bool(r.returncode)
    if not failed:
        suffix='.exe' if gcc.endswith('.exe') else ''
        for fmt,ext in [('ihex','hex'),('binary','bin')]:subprocess.run([str(pathlib.Path(gcc).with_name('arm-none-eabi-objcopy'+suffix)),'-O',fmt,str(out/'CodingDay45.elf'),str(out/('CodingDay45.'+ext))],check=True)
        r=subprocess.run([str(pathlib.Path(gcc).with_name('arm-none-eabi-size'+suffix)),str(out/'CodingDay45.elf')],capture_output=True,text=True,errors="replace");logs.append(r.stdout);print(r.stdout)
    (out/'build_log.txt').write_text(''.join(logs),encoding='utf-8');return int(failed)
if __name__=='__main__':sys.exit(main())
