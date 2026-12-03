# F446 自主往返迷宫小车

组员从仓库根目录开始。2026-12-03 版在去程使用雷达导航，记录车轴的估计位置，到出口后沿记录的轨迹倒车返回。返航使用编码器和 IMU，现场需要保持回程通道畅通。历史版本在 `history/`。

## 第一次接手

1. 在 Windows 安装 Git、带 Tk 的 Python 3、STM32CubeIDE。克隆本仓库，打开 PowerShell，执行下列命令。监控窗口会尝试连接 COM5，若本机分配了其他端口，填入 HC-04 出站串口后点击「连接」。
2. 先静置车身，看界面在线、故障 0、IMU 和雷达计数持续增长。左图是板载估算轨迹与占据栅格，右图以雷达为中心，车头朝上。
3. 正式已知路线为格子 (0,1) → (2,3) → (0,1)。把驱动轮轴中点放在起点格中心，车头朝地图 +Y，再点「对齐起点（停车）」。每格 0.70 m，格号 (x,y) 对应中心 ((x+0.5)×0.70, (y+0.5)×0.70) 米。例如 (0,0) 应回读 (0.350,0.350) 米。
4. 起点回读正确、场地就绪后，由现场人员点击「开始自动往返」。车端执行导航。保留当次 `maze_logs/` 文件，记录实物到达位置、往返用时与是否碰墙。考核另有现场指定起终点的一轮。

```powershell
git clone https://github.com/Er1c-long/amr-f446-maze.git
cd amr-f446-maze
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python maze_monitor.pyw
```

## 代码与实物对照

| 文件或目录 | 用途 |
|---|---|
| `firmware/Core/Src/board.c` | 板级接口、电机和传感器接线。实物照片在 `docs/wiring/` |
| `firmware/Core/Src/app.c` | 控制任务、位姿、串口命令、故障和电机保护 |
| `firmware/Core/Src/navigation.c` | 雷达匹配、占据栅格、路径规划与往返状态切换 |
| `maze_monitor.pyw`、`static_check.py` | 迷宫 GUI、串口帧解析。终端入口为 `maze_trial.py` |
| `prebuilt/` | 本次迷宫 HEX 和 SHA-256。与发布源码独立重编译所得 HEX 逐字节一致 |
| `tests/` | ARM 导航仿真、台架脚本的串口模拟测试及报告 |
| `history/straight/` | 地面直行验证时的源代码和现场工具 |
| `history/codingday45/` | CodingDay 4.5 固件、PC 监控、六人 Word 讲稿和验收流程 |
| `docs/history/` | 按日期保存的早期接手说明，引用的是当时的目录和进度；当前入口见本页 |
| `evidence/` | 直行、轮向和迷宫实测。maze 子目录保存 24 份按时间命名的原始 GUI 遥测，用 7-Zip 打开 .txt.gz |

现场已确认蓝板 5 V 接白板 CN7-6，JP5 跳帽连接中间针与 E5V；雷达红黑供电线接蓝板，A01 一侧为左轮。最近一次外供加 ST-LINK 操作记录为断电取下 JP1、JP5 在 E5V、先上外部稳压 5 V、LD3 亮后接 USB。改接线前先断电。历史材料中的早期电源配置对应早期实物。

## 构建与校验

CubeIDE 通过 File → Import → Existing Projects into Workspace 选择根目录下的 `firmware`。命令行复现使用 Windows Arm GNU 14.3.1；先把 CubeIDE 插件中的 GNU tools/bin 加到 PATH，再在仓库根目录运行：

```powershell
$gccBin = Split-Path (Get-Command arm-none-eabi-gcc.exe).Source
.\.venv\Scripts\python firmware/build.py --toolchain $gccBin
Get-FileHash firmware/build/CodingDay45.hex,prebuilt/maze-f446.hex
.\.venv\Scripts\python -m pip install -r requirements-test.txt
.\.venv\Scripts\python tests/emulate_navigation.py --toolchain $gccBin
.\.venv\Scripts\python tests/test_uart_recovery.py
.\.venv\Scripts\python -m unittest discover -s tests -p test_turn_serial.py
```

烧录入口为 STM32CubeProgrammer。两轮架空后选择 ST-LINK / SWD，连接 F446RE，选择 Intel HEX 文件，执行写入并勾选校验。开发时使用本次构建的 HEX，需要回到本次快照时使用 prebuilt 下的 HEX。

## 现场进度与下一项

- 当前候选固件按实车行驶日志补充随车短距回波，去程在约 32° 至 60° 航向误差且净空足够时可用低速圆弧修正。返航最后左转时也给静止的右轮一次正向起转辅助。18:16 和 18:19 两份日志均显示左轮有反馈、右轮目标 +87 mm/s 而实测为 0，触发 1.5 秒堵转保护。50 项 ARM 导航检查通过；成功去程回放第 12 秒后的前进指令由车上版本的 15 帧增至 90 帧，另一次回放末尾仍等待路径。已将提交 `2971c41` 写入 STM32F446，Flash 回读校验通过。复位后 24 秒时停车、故障 0、IMU 2389 个样本，雷达累计有效点为 0。待雷达持续更新后验证落地左转往返。
- 先前候选固件增加左前电源线的角度和距离过滤。按 18:00 停车日志标定，回放截图时刻（IMU 5874、雷达 202972）时左前占据格消失，右侧墙仍可见。49 项导航检查与 6 组回放通过；上一轮起步日志仍报路径受阻。此版待实车烧录。
- 先前实车固件以车身圆心过滤前方 180° 半径 10 cm、后方 180° 半径 15 cm 的回波，半径含边界。真实障碍进入相应区域也会被忽略。49 项导航检查与 5 组 ARM 回放通过。最近一次 (0,0) 到 (0,2) 的实车日志中，左前方占据格中心距车身圆心约 13.5 cm，附近可用于建图的回波约 12.5 cm。用该记录回放新版，仍然受阻，前进和转向指令均为 0。已将提交 `caa182f` 的新版写入 STM32F446，并通过 Flash 回读校验。复位后架空停车、故障 0，IMU 样本由 1159 增至 1929，同期雷达有效点累计为 0。故障 64 仍待落地验证。
- 上一版按车身圆心过滤后方 180°、半径 15 cm（含边界）内的雷达回波。该区域内的真实物体也会被忽略。12 月 3 日 17:02 的起步日志回放中，左后方约 13.2 cm 的占据格消失，主板算法输出了 5 帧前进指令，片段末尾仍在等待净空。49 项导航检查和 4 组回放已通过，提交 `b836869` 的固件已烧录到 STM32F446 并通过回读校验。复位后蓝牙在线、主板停车、故障 0，IMU 计数增长，架空静置时雷达有效点累计仍为 0。待恢复持续扫描后再落地复测故障 64。
- 直行、左右轮方向和双轮倒车已有现场观察。一次 (0,0) → (0,3) 试跑中，现场观察车停在出口格中心附近，屏幕估算轨迹出现明显横向偏移。正式已知和随机坐标的完整计时往返仍待现场验证。
- 上一版实车固件为 `prebuilt/maze-f446-reverse-trace.hex`。12 月 3 日从 (0,0) 到 (0,3) 的试跑在去程触发串口故障 2。最后一帧左右轮目标均为 +280 mm/s，随后蓝牙遥测继续，雷达累计点数停在 447273。取证片段见 `evidence/maze/fault2-20261203.txt`。
- 12 月 3 日 16:47 已将提交 `2467ec1` 的 `prebuilt/maze-f446.hex` 烧录到 STM32F446，并完成 Flash 回读校验。复位后主板停车、故障 0，蓝牙与 IMU 持续更新。架空检查时雷达串口收到 7 字节扫描应答，尚待确认测距点持续增长后再落地试跑。这版为雷达串口单独恢复 DMA，去程等待新的有效扫描；超时会停车报 16。蓝牙控制串口错误仍停车报 2。`U` 帧依次记录雷达串口错误次数、已恢复有效扫描对应的错误次数、雷达 HAL 错误位、蓝牙 HAL 错误位、蓝牙接收溢出次数、命令队列丢弃次数。
- 已通过 49 项 ARM 导航检查、3 组回放、雷达与蓝牙串口故障注入和 7 项串口脚本测试。故障恢复及完整倒车往返仍待落地验证。先试 (0,0) → (0,1) → (0,0)，看是否直接倒车并停回起点，再试三格和正式路线。
- 组员先核对停车对齐后箭头、坐标和按钮，再复测 (0,0) → (0,3) → (0,0)，同时记下车轴在地面的实际位置。回到起点并停车后再记作往返完成。保留急停、障碍与传感器保护。
- 两人并行改动可分别用分支。例如 `git switch -c field/maze-localization`，提交后执行 `git push -u origin HEAD`，通过 Pull Request 合并。两台电脑使用各自的出站串口。

