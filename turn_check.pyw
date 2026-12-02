"""Run one supervised AMR rotation test and record the raw Bluetooth telemetry."""

from datetime import datetime
from math import degrees, hypot, remainder, tau
from pathlib import Path
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic
import tkinter as tk
from tkinter import ttk

from static_check import decode


COMMANDS = {
    ("bench", "reverse"): ("TEST REVERSE", 18),
    ("bench", "left"): ("TEST SPIN LEFT", 14),
    ("bench", "right"): ("TEST SPIN RIGHT", 15),
    ("ground", "left"): ("TEST TURN LEFT", 16),
    ("ground", "right"): ("TEST TURN RIGHT", 17),
}


def measure(port_name, phase, direction, log, cancel, report):
    import serial

    command, code = COMMANDS[phase, direction]
    sign = 1 if direction == "left" else -1
    left_sign = -1 if direction == "reverse" else -sign
    with serial.Serial(port_name, 115200, timeout=.1, write_timeout=.3) as port:
        def record(line):
            print(datetime.now().isoformat(timespec="milliseconds"), line, file=log, flush=True)

        def send(line):
            record("TX " + line)
            port.write((line + "\n").encode("ascii"))

        imu_errors = None

        def frames(seconds):
            nonlocal imu_errors
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                if cancel.is_set():
                    raise RuntimeError("现场中止")
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="backslashreplace").rstrip("\r\n")
                record(line)
                frame = decode(line) if raw.endswith(b"\n") else None
                if frame is None:
                    continue
                kind, row = frame
                if kind == "P" and row[5]:
                    raise RuntimeError(f"主板故障码 {row[5]}")
                if kind == "D":
                    if not row[5]:
                        raise RuntimeError("IMU 未就绪")
                    if imu_errors is None:
                        imu_errors = row[6]
                    elif row[6] != imu_errors:
                        raise RuntimeError("IMU 错误计数变化")
                yield kind, row

        def ack(line, cmd_code, armed):
            if cancel.is_set():
                raise RuntimeError("现场中止")
            send(line)
            for kind, row in frames(1.5):
                if kind == "N" and row[10] == cmd_code:
                    if row[9:12] != (armed, cmd_code, 1):
                        raise RuntimeError(f"{line} 回执异常")
                    return
            raise RuntimeError(f"{line} 回执超时")

        try:
            record(f"TEST {phase} {direction} {port_name} 115200")
            first = last = encoders = None
            locked = False
            for kind, row in frames(2.5):
                if kind == "P":
                    if row[4] != 0:
                        raise RuntimeError("主板未处于空闲状态")
                    if first is None:
                        first = row
                    last = row
                elif kind == "D":
                    if row[2:4] != (0, 0) or (encoders is not None and row[:2] != encoders):
                        raise RuntimeError("起测前车轮未停稳")
                    encoders = row[:2]
                elif kind == "N":
                    if row[9]:
                        raise RuntimeError("起测前主板已经解锁")
                    locked = True
            if (first is None or encoders is None or not locked or last[0] - first[0] < 500
                    or last[8] <= first[8] or last[9] <= first[9]):
                raise RuntimeError("未取得完整静止遥测或传感器计数未增长")

            ack("STOP", 2, 0)
            ack("ARM", 4, 1)
            ack(command, code, 1)
            report("运行中，请观察轮向与自动停车。")
            active = auto_stop = False
            direction_samples = 0
            zero_since = None
            for kind, row in frames(4.0 if phase == "bench" else 6.5):
                if kind == "N" and row[9:12] == (0, code, 1):
                    auto_stop = True
                elif kind == "D":
                    left, right = row[2:4]
                    if not auto_stop:
                        if left * left_sign < -15 or right * sign < -15:
                            raise RuntimeError("遥测轮速方向异常")
                        if left * left_sign > 15 and right * sign > 15:
                            direction_samples += 1
                    elif (left, right) != (0, 0):
                        zero_since = None
                    elif zero_since is None:
                        zero_since = monotonic()
                elif kind == "P":
                    active |= row[4] == 1
                    if (auto_stop and row[4] == 0 and zero_since is not None
                            and monotonic() - zero_since >= .25):
                        stop_pose = row
                        break
            else:
                raise RuntimeError("未确认自动撤销 ARM 和双轮持续归零")
            if not active or direction_samples < 2:
                raise RuntimeError("双轮运动样本不足")
            angle = degrees(remainder((stop_pose[3] - last[3]) / 1000, tau))
            shift = hypot(stop_pose[1] - last[1], stop_pose[2] - last[2]) / 10
            record(f"RESULT signed_deg={angle:.2f} axle_shift_cm={shift:.2f} samples={direction_samples}")
            if phase == "ground" and (abs(angle - sign * 90) > 10 or shift > 5):
                raise RuntimeError(f"车载角度 {angle:+.1f}°，轴心位移 {shift:.1f} cm，超出本轮复核范围")
            ack("STOP", 2, 0)
            if phase == "ground":
                return f"车载角度 {angle:+.1f}°，轴心位移 {shift:.1f} cm。请关电机板并量取实物读数。"
            return "双轮速度有反馈，已自动停机。左轮 B 相异常时方向由右轮推算，请目视确认两轮实际方向。"
        except Exception:
            try:
                send("STOP")
            except Exception as stop_error:
                record(f"STOP 写入失败 {stop_error}")
            raise


def display():
    root = tk.Tk()
    root.title("AMR 原地转向复核")
    events = Queue()
    port = tk.StringVar(value="COM5")
    phase = tk.StringVar(value="bench")
    direction = tk.StringVar(value="left")
    status = tk.StringVar(value=(
        "先垫稳车身，让两轮完全悬空，分别复核左转和右转。\n"
        "确认架空结果后再落地。落地时车身四周各留至少 1 米，现场人员站在侧面。"
    ))
    cancel = Event()
    worker = None

    def run(port_name, chosen_phase, chosen_direction):
        name = datetime.now().strftime(f"{chosen_phase}-turn-{chosen_direction}-%Y%m%d-%H%M%S-%f.txt")
        path = Path(__file__).resolve().with_name(name)
        try:
            with path.open("x", encoding="utf-8") as log:
                try:
                    message = measure(port_name, chosen_phase, chosen_direction, log, cancel, events.put)
                except Exception as exc:
                    print(f"ERROR {exc}", file=log)
                    raise
        except Exception as exc:
            message = f"测试中止，请关电机板电源。{exc}"
        events.put(f"{message}\n日志位置 {path}")

    def start():
        nonlocal worker
        if phase.get() == "ground" and direction.get() == "reverse":
            status.set("倒车短测请选择两轮架空。")
            return
        cancel.clear()
        button.state(["disabled"])
        stop.state(["!disabled"])
        status.set("正在读取静止遥测。通过后执行所选方向一次。")
        worker = Thread(target=run, args=(port.get().strip(), phase.get(), direction.get()))
        worker.start()

    def close():
        if worker and worker.is_alive():
            cancel.set()
            status.set("正在中止，请关闭电机板电源。")
        else:
            root.destroy()

    def poll():
        try:
            while True:
                status.set(events.get_nowait())
        except Empty:
            pass
        if worker and not worker.is_alive():
            button.state(["!disabled"])
            stop.state(["disabled"])
        root.after(80, poll)

    ttk.Label(root, textvariable=status, wraplength=570, justify="left").pack(padx=16, pady=12)
    ttk.Label(root, text="HC-04 出站端口").pack()
    ttk.Entry(root, textvariable=port).pack()
    ttk.Radiobutton(root, text="两轮架空", variable=phase, value="bench").pack()
    ttk.Radiobutton(root, text="架空已复核，落地量 90° 转向", variable=phase, value="ground").pack()
    ttk.Radiobutton(root, text="左转", variable=direction, value="left").pack()
    ttk.Radiobutton(root, text="右转", variable=direction, value="right").pack()
    ttk.Radiobutton(root, text="架空倒车 2 秒", variable=direction, value="reverse").pack()
    button = ttk.Button(root, text="已确认测试姿态，执行一次", command=start)
    button.pack(pady=10)
    stop = ttk.Button(root, text="中止并发送 STOP", command=cancel.set, state="disabled")
    stop.pack(pady=8)
    root.protocol("WM_DELETE_WINDOW", close)
    poll()
    root.mainloop()


if __name__ == "__main__":
    display()
