import threading
import queue
import tkinter as tk
from tkinter import ttk
from pathlib import Path
from datetime import datetime
from time import monotonic

events = queue.Queue()
cancel = threading.Event()
lengths = {"P": 14, "N": 15, "D": 7}


def measure(port_name, log):
    import serial
    with serial.Serial(port_name, 115200, timeout=.1, write_timeout=.3) as port:
        def record(line):
            print(datetime.now().isoformat(timespec="milliseconds"), line, file=log, flush=True)

        def send(cmd):
            port.write((cmd + "\n").encode("ascii"))
            record("TX " + cmd)

        def frames(seconds):
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                if cancel.is_set():
                    raise RuntimeError("现场中止")
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="backslashreplace").rstrip()
                record(line)
                fields = line.split(",")
                kind = fields[0]
                if len(fields)-1 != lengths.get(kind):
                    continue
                try:
                    row = tuple(map(int, fields[1:]))
                except ValueError:
                    continue
                if kind == "P" and row[5]:
                    raise RuntimeError(f"主板故障 {row[5]}")
                if kind == "D" and not row[5]:
                    raise RuntimeError("IMU 未就绪")
                yield kind, row

        def ack(cmd, code, armed):
            send(cmd)
            for kind, row in frames(1.5):
                if kind == "N" and row[10] == code:
                    if row[11] != 1 or row[9] != armed:
                        raise RuntimeError(cmd + " 回执异常")
                    return
            raise RuntimeError(cmd + " 回执超时")

        try:
            start = None
            ready = False
            stationary = False
            locked = False
            for kind, row in frames(2.5):
                if kind == "P":
                    if row[4] != 0:
                        raise RuntimeError("主板未处于空闲状态")
                    if start is None:
                        start = row
                    ready = row[0]-start[0] >= 500 and row[8]>start[8] and row[9]>start[9]
                elif kind == "D":
                    if row[2:4] != (0, 0):
                        raise RuntimeError("起测前轮速未归零")
                    stationary = True
                elif kind == "N":
                    if row[9]:
                        raise RuntimeError("起测前主板已经解锁")
                    locked = True
            if not (ready and stationary and locked):
                raise RuntimeError("未取得完整静止遥测或传感器计数未增长")
            ack("STOP", 2, 0)
            ack("ARM", 4, 1)
            ack("TEST STRAIGHT", 13, 1)
            events.put("小车运行中，观察前进方向与自动停车")
            auto_stop = False
            zero = False
            active = False
            for kind, row in frames(4):
                if kind == "P" and row[4] == 1:
                    active = True
                if kind == "N" and row[9:12] == (0, 13, 1):
                    auto_stop = True
                if auto_stop and kind == "D" and row[2:4] == (0, 0):
                    zero = True
                    break
            if not (active and auto_stop and zero):
                raise RuntimeError("未确认运行、自动撤销 ARM 和双轮归零")
            ack("STOP", 2, 0)
        except Exception:
            send("STOP")
            raise


def run(port, phase):
    path = Path(__file__).with_name(datetime.now().strftime(phase + "-straight-%Y%m%d-%H%M%S-%f.txt"))
    try:
        with path.open("x", encoding="utf-8") as log:
            try:
                measure(port, log)
            except Exception as exc:
                print(str(exc), file=log)
                raise
        message = "已确认自动停车、双轮归零及最终 STOP 回执。关闭电机电源，量取轮轴中点的前进距离和侧偏。"
    except Exception as exc:
        message = "测试中止，请关闭电机电源。 " + str(exc)
    events.put(message + "\n日志位置：" + str(path))
    events.put(None)


if __name__ == "__main__":
    root = tk.Tk()
    root.title("AMR 航向保持直行复测")
    port = tk.StringVar(value="COM5")
    status = tk.StringVar(value=(
        "先架空复核前转和自动停机，通过后再落地测一次。\n"
        "落地时前方至少 2 米、左右各 0.5 米空地，无台阶、人员和障碍。\n"
        "目标最高 0.28 m/s，限时 2.5 秒，记录起步航向并回正；只在空地执行，未启用按障碍距离停车。\n"
        "现场人员站在侧面，随时可关闭电机电源。"))
    phase = tk.StringVar(value="bench")
    ttk.Radiobutton(root,text="两轮架空",variable=phase,value="bench").pack()
    ttk.Radiobutton(root,text="已完成架空复核，落地量行程和侧偏",variable=phase,value="ground").pack()
    ttk.Label(root,textvariable=status,wraplength=560).pack(padx=12,pady=12)
    ttk.Label(root,text="HC-04 传出端口").pack()
    ttk.Entry(root,textvariable=port).pack()
    def start():
        button.state(["disabled"])
        status.set("正在读取静止遥测，通过后自动执行一次航向保持测试")
        threading.Thread(target=run,args=(port.get().strip(),phase.get())).start()
    button = ttk.Button(root,text="已确认测试姿态和供电，执行一次",command=start)
    button.pack(padx=16,pady=10)
    ttk.Button(root,text="中止并发送 STOP",command=cancel.set).pack(pady=8)
    def close():
        cancel.set()
        if not button.instate(["disabled"]):
            root.destroy()
        else:
            status.set("正在中止；请关闭电机电源")
    root.protocol("WM_DELETE_WINDOW",close)
    def poll():
        while not events.empty():
            message = events.get()
            if message is None:
                root.protocol("WM_DELETE_WINDOW",root.destroy)
            else:
                status.set(message)
        root.after(80,poll)
    poll()
    root.mainloop()
