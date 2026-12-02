import contextlib
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
import prepare_static
import static_check


ROOT = Path(__file__).resolve().parent
EVENTS = queue.Queue()


def offset(angle, reference):
    return (angle - reference + 180) % 360 - 180


def hold_at_target(window, tick, error):
    window.append((tick, error))
    while len(window) > 1 and tick - window[1][0] >= 2500:
        window.popleft()
    values = [e for _, e in window]
    return (tick - window[0][0] >= 2500 and max(map(abs, values)) <= 12
            and max(values) - min(values) <= 1)


def manual_test(port, log, stationary):
    poses = stationary["P"]
    ref = math.degrees(poses[-1][1][3] / 1000)
    counts = stationary["D"][-1][1][:2]
    initial_lidar = poses[-1][1][9]
    tick = poses[-1][0]
    imu_count, imu_tick = poses[-1][1][8], tick
    for target, instruction in [(90, "从上方看，手扶车身向左转 90°，对齐桌面标记后保持。"),
                                (0, "现在向右转回起始标记，保持车头静止。")]:
        EVENTS.put(("status", instruction))
        log.write(f"STEP {instruction}\n")
        window = deque()
        last_d = last_n = tick
        for kind, r in static_check.read_frames(port, log, 100):
            if kind == "D":
                last_d = tick
                if r[:2] != counts or r[2:4] != (0, 0) or r[5] != 1:
                    raise RuntimeError("编码器出现运动或 IMU 未就绪。请让轮子悬空、不碰轮胎再复测。")
            elif kind == "N":
                last_n = tick
                if r[9] or r[4] != stationary["N"][-1][1][4]:
                    raise RuntimeError("解锁状态或雷达位姿修正计数发生变化。")
            elif kind == "P":
                if r[0] <= tick or r[0]-tick > 1000 or r[0]-min(last_d,last_n)>1000:
                    raise RuntimeError("遥测中断或主板复位，请检查 COM5。")
                tick = r[0]
                if r[8] < imu_count or tick-imu_tick > 500:
                    raise RuntimeError("IMU 采样计数停滞或被重置。")
                if r[8] > imu_count:
                    imu_count, imu_tick = r[8], tick
                if r[1:3] != (0,0) or r[4:6] != (0,0):
                    raise RuntimeError("位置、停止状态或故障码发生变化。")
                angle = math.degrees(r[3]/1000)
                delta = offset(angle, ref)
                EVENTS.put(("angle", angle, delta))
                if hold_at_target(window, tick, offset(delta, target)):
                    log.write(f"HOLD target={target} delta={delta:.2f} tick={tick}\n")
                    break
        else:
            raise RuntimeError("未在规定时间内测到目标方向并保持 2.5 秒。已保存转动过程。")
    return r[9] > initial_lidar


def measure():
    path = ROOT / f"yaw-field-{datetime.now():%Y%m%d-%H%M%S-%f}.txt"
    with path.open("x", encoding="utf-8", buffering=1) as log, contextlib.redirect_stdout(log):
        try:
            EVENTS.put(("status", "正在编译、识别白板并写入校验，请保持车身静止。"))
            digest = prepare_static.program()
            log.write(f"VERIFIED {digest}\n")
            time.sleep(4)
            EVENTS.put(("status", "已烧录。正在归零并测量静止 30 秒，请保持不动。"))
            with serial.Serial("COM5",115200,timeout=.25,write_timeout=1) as port:
                rows = static_check.capture(port,log)
                errors = static_check.evaluate(rows)
                radar_issue = False
                for error in errors:
                    if error == "lidar counter reset or stalled":
                        radar_issue = True
                    elif error == "unexpected ICP adjustment or no map updates" and len({r[4] for _,r in rows["N"]}) == 1:
                        radar_issue = True
                    else:
                        raise RuntimeError("静止检查未通过：" + error)
                lidar_moved = manual_test(port,log,rows)
            result = "航向验收通过。静止、左转和转回均已记录。"
            if radar_issue or not lidar_moved:
                result += " 雷达数据有停滞，双轮测速仍需等待雷达恢复。"
        except Exception as exc:
            result = f"验收未完成。{exc}"
        log.write(result+"\n")
        EVENTS.put(("done", result))


def display():
    root = tk.Tk()
    root.title("小车航向验收")
    root.geometry("650x390")
    status = tk.StringVar(value="蓝板断电、两轮架空，白板 USB 接电脑。关闭占用 COM5 的监控。\n在桌面标出当前车头方向及其左侧 90°。")
    ttk.Label(root,textvariable=status,wraplength=610,justify="center",font=("Microsoft YaHei UI",13)).pack(pady=10)
    canvas=tk.Canvas(root,width=210,height=210,background="white",highlightthickness=0)
    canvas.pack()
    canvas.create_oval(15,15,195,195,outline="#bbc8d2")
    arrow=canvas.create_line(105,105,105,25,width=5,fill="#1372aa",arrow=tk.LAST)
    reading=tk.StringVar(value="等待主板航向")
    ttk.Label(root,textvariable=reading).pack(pady=5)
    def start():
        button.state(["disabled"])
        threading.Thread(target=measure,daemon=True).start()
    button=ttk.Button(root,text="开始烧录并验收",command=start)
    button.pack()
    def refresh():
        while not EVENTS.empty():
            msg=EVENTS.get()
            if msg[0]=="angle":
                a=math.radians(msg[1])
                canvas.coords(arrow,105,105,105+80*math.cos(a),105-80*math.sin(a))
                reading.set(f"主板航向 {msg[1]:.1f}°    相对起点 {msg[2]:+.1f}°")
            else:
                status.set(msg[1])
                if msg[0]=="done": button.state(["!disabled"])
        root.after(60,refresh)
    root.protocol("WM_DELETE_WINDOW",lambda: None if button.instate(["disabled"]) else root.destroy())
    refresh()
    root.mainloop()


if __name__ == "__main__":
    display()
