# Coding Day 4.5　从 main.c 到实车证据

## 在你的电脑上打开

打开 STM32CubeIDE，选 File → Import → General → Existing Projects into Workspace，选择解压后的 CodingDay45_MainInit 目录，勾选同名工程并点 Finish。左侧展开 Core → Src，双击 main.c。按 Ctrl+L 输入下表的行号，Ctrl+O 可按函数名定位。下文 main.c、app.c、board.c 和 part1.c 均在 Core/Src。

当前白板已烧入 build_stationary/CodingDay45.elf 对应的静止演示程序，MOTOR_ENABLE=0。它运行完整的传感、规划、跟踪和遥测任务，关闭电机 PWM 输出。build/CodingDay45.elf 是启用电机的导航程序，两者的变量地址会不同。常规 CubeIDE Debug 默认构建启用电机的版本。演示静止实测时使用静止版 ELF 的符号；仅展示源码直接打开编辑器即可。

## 老师问「初始化在哪里」

从 main.c 第 21 行的 main 开始。它依次初始化 HAL、系统时钟、GPIO、四路电机 PWM、编码器捕获定时器、10 ms 采样定时器、I²C、雷达和蓝牙串口、DMA、ADC。随后初始化 RTOS 内核、创建同步对象、创建一次性 Startup 线程，最后执行 osKernelStart。这个调用让 FreeRTOS 开始挑选就绪线程运行。

接着跳到同文件第 295 行 startup_task。这里按顺序识别和配置 IMU、初始化 OLED、启动雷达、创建七个工作任务、开启蓝牙逐字节接收中断、开启编码器和 TIM7 中断。设备启动需要延时，雷达恢复会使用 RTOS 队列，放在已经启动的内核里可以正确调用这些 API。Startup 优先级高于七个工作任务，完成启动后调用 osThreadExit 释放自身。IMU 静止取样求零偏、雷达运行中断流后的重新启动属于实际运行过程。

|模块|初始化位置（main.c）|工作函数及作用|
|---|---|---|
|系统时钟、引脚、中断优先级|main 第 21 行、init_clocks_and_pins 第 77 行、SystemClock_Config|gpio、irq 配置管脚与中断，板载 HAL 时基使用 TIM6，RTOS tick 为 1 ms|
|电机、编码器|init_motor_pwm 第 102 行、init_encoders 第 117 行、board_start_io 第 193 行|board.c 的 board_motor 第 13 行把左右带符号输出转换成 TIM4 四路 PWM。HAL_TIM_IC_CaptureCallback 第 24 行捕获编码器 A 相上升沿，读取 B 相决定加减。board_encoder_snapshot 第 21 行同时取两侧累计数|
|按钮、电位器、停车|init_clocks_and_pins、init_potentiometer 第 179 行|board.c 的 board_estop、board_pot、board_stop。控制循环读取急停，故障时关闭 PWM。USE_SPEED_POT=0 时使用配置速度|
|I²C 和 IMU|recover_i2c_at_boot 第 48 行、init_i2c 第 142 行、init_imu 第 278 行|app.c 的 imu_task 第 63 行等信号量、持锁读 MPU6500、累计 200 个样本估算陀螺仪零偏，再更新角速度。imu_ready 从 0 变成 1 表示校零完成|
|雷达|init_serial_and_dma 第 150 行、lidar_restart 第 245 行|USART1 以 460800 波特接收。app.c 的 DMA 回调第 135 行区分前、后半区，lidar_half 第 84 行复制数据并投递描述；lidar_task 第 97 行消费数据、解码角度和距离、更新点数及时间戳|
|蓝牙接收|init_serial_and_dma、startup_task 末尾的 HAL_UART_Receive_IT|USART3 以 115200 波特运行。app.c 第 136 行回调写接收环形缓冲并置线程标志；rx_task 第 159 行按换行符拼命令，parse 第 146 行解析 GOTO、STOP、RESET|
|蓝牙发送与电脑|main.c 第 225 行创建 Telemetry|app.c 第 298 行 telemetry_task 每 50 ms 通过 DMA 回传位姿、状态、诊断和雷达扇区；pc/monitor.py 的 connect、reader、goto、draw 负责连接、接收、发目标和绘图；pc/protocol.py 的 parse_line、goto_command 负责帧格式|
|OLED|init_oled 第 286 行|app.c 第 278 行 oled_task 以 50 ms 为周期刷新一页，分四小块发送字模。显示状态、x、y、航向、故障码。多个周期合成一次全屏刷新|
|规划|create_navigation_tasks 第 225 行创建 Planner|app.c 第 195 行 planner_task 取 Q_Cmd，第 172 行 segment 生成路点放进 Q_Path。目标 (0,1.40) 从原点沿 +Y 分段前进|
|位姿、PID 跟踪与停车|同一处创建 Control|app.c 第 217 行 control_task 取左右计数差，用轮周长和每圈计数换算距离，将轮差与陀螺角增量融合。先求航向修正，再求两侧轮速与 PWM；第 51 行 pid 包含限幅和积分处理。末点误差进入 0.035 m 范围后置到达|
|故障、复位与时间统计|main.c 的 Error_Handler、main 内 DWT 计时器|app.c 的 fail 锁停并记录故障，observed 记录运行次数与最大间隔，period 第 46 行按绝对截止时刻调度和记录超期。app_diag 在 Core/Inc/app.h 中定义字段布局|
|Part 1 四个实验|main.c 第 199 行 part1_init，依 PART1_MODE 选择实验|part1.c 第 14 行起的 p1_ 系列线程执行任务周期、生产消费、定时器信号量和互斥锁优先级继承实验；part1/queue_model.py 提供理想队列时间线|

## 老师问「怎样创建并运行任务」

打开 main.c 第 225 行。每一组 osThreadAttr_t 指定名称、优先级和栈字节数。osThreadNew 传入任务入口函数、参数和属性，返回的句柄存在 threads[0..6]。任务被创建后由调度器调度。下面的编号同时对应 app_diag.task_runs、task_gap_ms_max 和 stack_free_bytes。

|编号|任务 / 优先级 / 栈字节|什么时候运行|
|---:|---|---|
|0|Control / High / 2048|每 10 ms 更新位姿、取路点、运行闭环|
|1|IMU / High1 / 1536|TIM7 每 10 ms 发信号，任务被唤醒后读取传感器|
|2|LiDAR / AboveNormal / 1536|DMA 有完成块时，从 Q_Lidar 取数据|
|3|BluetoothRX / AboveNormal1 / 1536|串口收到字符触发线程标志；一次运行可以取多个字符|
|4|Planner / Normal / 3072|有完整合法命令进入 Q_Cmd 后唤醒|
|5|OLED / BelowNormal / 1536|每 50 ms 更新一页|
|6|Telemetry / Low / 2048|每 50 ms 发送一帧位姿与一段雷达数据|

Control、OLED、Telemetry 都调用 period，把下次截止时间加上固定周期并传给 osDelayUntil。这样一次计算花的时间不会逐次叠加到周期里。任务等待队列、信号量或线程标志期间让出 CPU。

## 老师问「三个队列分别传什么」

三个队列在 main.c 第 213 行 create_sync_objects 内用 osMessageQueueNew 创建。第二个参数是队列中每项的字节数。以下生产者与消费者可在 app.c 中按函数名查找。

|队列|容量与消息|谁放入 → 谁取走|满时行为与观察量|
|---|---|---|---|
|Q_Lidar|4 个 Block，内含缓存槽、DMA 半区、序号|lidar_half → lidar_task|ISR 禁止等待。无空槽或投递失败则 lidar_drop 加一。独立槽保证消费者读的是完成块；处理后释放槽。看 lidar_blocks、lidar_points|
|Q_Cmd|8 个 Cmd，内含命令类型、坐标、停止代次|parse → planner_task|投递失败 cmd_drop 增加，普通命令触发故障处理。STOP 先锁停。看 cmd_taken 判断命令被规划任务取走|
|Q_Path|64 个 Point，内含坐标和末点标记|planner_task → control_task|生成或投递失败不启动该段运动，投递失败记录 path_overflow。看 path_sent、path_taken 判断路点是否走完队列|

本次实车用 Windows 蓝牙串口 COM5 发出 GOTO 0.00 0.02。命令前上述三个命令/路点计数均为 0，之后 cmd_taken=1、path_sent=1、path_taken=1，遥测目标 y=20 mm、state=2、fault=0。这个目标本来就在 35 mm 到达容差内，电机已锁定，车保持在原点。这次验证覆盖电脑、主板串口、两个队列、规划和控制消费全过程。雷达队列同时在传真实 DMA 完成块。

## 老师问「为什么 IMU 用信号量，OLED 用互斥锁」

**信号量通知一次采样到期。** main.c 第 213 行的 osSemaphoreNew(1,0,NULL) 创建一个最多保存一次通知、初始为空的信号量。TIM7 的中断处理进入 board.c 的 HAL_TIM_PeriodElapsedCallback，再进入 app.c 第 82 行 app_timer_isr，调用 osSemaphoreRelease。imu_task 用 osSemaphoreAcquire(..., osWaitForever) 等待，收到后在任务上下文读取传感器。若旧通知还未取走，imu_missed 会增加。

**互斥锁约束同一时刻谁能用 I²C。** IMU、OLED 在启动线程中依次完成初始化。进入并发阶段，app.c 第 57 行 i2c_take 调用 osMutexAcquire，imu_task 或 oled_task 完成同步 HAL I²C 事务后调用 osMutexRelease。OLED 每发一小块就释放一次。main.c 给这把锁设置 osMutexPrioInherit；低优先级线程持锁而高优先级线程等待时，前者会临时提升有效优先级，减少中间优先级线程造成的额外等待。imu_locks、oled_locks 是成功进入各自 I²C 临界区的次数，i2c_wait_us_max 记录获取操作的最长耗时。另有 nav_mutex 保护规划与控制共同操作的路点状态。

## 怎样出示实测

1. 在 CubeIDE 使用匹配固件的符号，通过 ST-LINK 的 Live Expressions 观察 app_diag。可展开结构体，也可逐项输入 app_diag.imu_samples、app_diag.task_runs[0]、app_diag.lidar_blocks、app_diag.imu_locks、app_diag.oled_locks。点击运行/Resume 后才能连续取样。调试暂停会改变时序。
2. 展示实际采样文件「实测_静止采样.txt」。两次主板时间相差 3272 ms。IMU 增加 327 个样本，控制循环增加 327 次，OLED、遥测各增加 65 次。换算约 99.9 Hz、99.9 Hz、19.9 Hz、19.9 Hz。雷达处理 65 块，得到 13973 个有效点；这段记录丢块数、IMU 漏通知、I²C 读错、控制超期均为 0。IMU 成功持锁次数增加 327，OLED 增加 260，恰好每页 4 次。
3. 打开「实测_蓝牙命令后.txt」「实测_蓝牙遥测.txt」。前者是首次命令后的 RAM 快照，后者来自恢复静止固件后再次通过 COM5 发送同一命令；两次运行的 tick 分别从各自启动时计算。遥测 P 行先给 tick、x、y、航向、状态、故障、目标 x、目标 y。本次使用 Windows 蓝牙串口通道。电脑的监控界面可以在设备框填 COM5，波特率填 115200。
4. 打开「实测_Part1四模式.txt」。每行轨迹按 tick、event、value、waiting 排列。模式 1 在 0、10、20… ms 运行任务 A，在 0、50、100… ms 运行任务 B。模式 2 中 S1/S2/S3 在 0/47/94 ms 被取走，第 120 ms 的 S7 被拒绝，此时等待队列已有 3 项。模式 3 能看到 TIM7 将信号送达线程。模式 4 首条低优先级持锁记录为 8，第 30 ms 释放前已升至 40，高优先级任务记录等待了 25 ms。这是板上测到的优先级继承。文件开头几个累计变量是依次读取，各自的采样时刻略有差别；按时间比对请用同一条轨迹。
5. 代码能直接导入 CubeIDE，Debug 已构建验证。命令行用 python build.py --toolchain "<ARM GCC 的 bin 目录>" 构建导航版，追加 --stationary 构建静止版；--part1 1 到 4 选择实验模式。电脑端依赖见 pc/requirements.txt，安装后执行 python pc/monitor.py。项目包内提供编译好的两种导航固件及 ELF。

## 今天可以怎样讲直行

“我给电脑输入一次目标 (0,1.40)，蓝牙接收线程把它送入命令队列，规划线程生成沿正 Y 的路点。控制线程每 10 ms 结合轮子计数和陀螺航向估计位姿，再调整左右轮 PWM。运行中雷达继续采集，OLED 继续刷新，电脑收到实时遥测。”

本版已测 RTOS 和通信；1.40 m 自主落地直行、终点位置与航向误差还需实测。此前架空左右轮各转 5 秒。手转一圈分别测出约 391、381 个计数，配置仍为 330，左轮手转与电机测试方向尚待地面核实。这些会影响里程换算和停车精度。
