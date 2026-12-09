"""Bluetooth field monitor for the F446 maze firmware."""
from collections import deque
from datetime import datetime
from math import cos, sin, radians, degrees, pi
from pathlib import Path
from statistics import median
import re
import sys
import time
import tkinter as tk
from tkinter import messagebox, ttk

ROOT = Path(__file__).resolve().parent
import serial
from static_check import decode

STATES = ["空闲", "探索", "驶向出口", "已到出口", "返回起点", "往返完成", "路径受阻", "已停止"]


IMU_REASON = ("正常", "获取 I²C 互斥锁失败", "I²C 总线忙", "启动读取失败", "等待读取完成超时", "中断或等待异常", "样本超时或未就绪")
DRIVE_REASON = ("就绪", "等待有效扫描", "等待可通行路径", "未选出可行运动", "原地调整朝向", "15 秒未获得足够位移", "单程超时")

def observed_panels(grid):
    """Segments of adjoining occupied bins along the six possible panel axes."""
    for edge in range(6):
        boundary = 7 + 10 * edge
        for vertical in (True, False):
            start = None
            for along in range(51):
                hit = False
                if along < 50:
                    for across in (boundary - 1, boundary):
                        x, y = (across, along + 7) if vertical else (along + 7, across)
                        row = grid.get(y)
                        if row and row[x] == "2":
                            hit = True
                            break
                if hit and start is None:
                    start = along
                if not hit and start is not None:
                    # A double hit across a grid intersection can be the two
                    # faces of the perpendicular wall. Keep it as raw evidence.
                    crosses_axis = along - start == 2 and along % 10 == 1
                    if along - start >= 2 and not crosses_axis:
                        lo, hi, axis = start * .07, along * .07, edge * .70
                        yield (axis, lo, axis, hi) if vertical else (lo, axis, hi, axis)
                    start = None


class Monitor:
    def __init__(self, root):
        self.root = root
        root.title("STM32 迷宫试跑 · 蓝牙监控")
        root.geometry("1180x730")
        root.minsize(860, 480)
        self.port = None
        self.log = None
        self.port_name = tk.StringVar(value="COM5")
        self.status = tk.StringVar(value="等待连接")
        self.notice = tk.StringVar(value="")
        top = ttk.Frame(root, padding=8)
        top.pack(fill="x")
        ttk.Label(top, text="蓝牙串口").pack(side="left")
        ttk.Entry(top, textvariable=self.port_name, width=8).pack(side="left", padx=4)
        ttk.Button(top, text="连接", command=self.connect).pack(side="left")
        ttk.Button(top, text="断开", command=self.disconnect).pack(side="left", padx=4)
        self.cells = []
        for text, value in zip(("起点 X", "Y", "出口 X", "Y"), ("0","1","0","2")):
            ttk.Label(top,text=text).pack(side="left",padx=(10,2))
            var = tk.StringVar(value=value)
            ttk.Spinbox(top, from_=0,to=4,width=3,textvariable=var).pack(side="left")
            self.cells.append(var)
        self.home_button = ttk.Button(top,text="对齐起点（停车）",command=self.align_home)
        self.home_button.pack(side="left",padx=4)
        self.go = ttk.Button(top,text="开始自动往返",command=self.start)
        self.go.pack(side="left",padx=12)
        tk.Button(top,text="STOP 急停",bg="#af2634",fg="white",command=self.stop).pack(side="left")
        ttk.Label(root,textvariable=self.status,padding=6).pack(fill="x")
        self.drive_info=tk.StringVar(value="等待 V2 主板诊断")
        ttk.Label(root,textvariable=self.drive_info,padding=(8,2)).pack(fill="x")
        field = ttk.Frame(root, padding=(8, 2))
        field.pack(fill="x")
        self.measurement = tk.StringVar(value="停车后可核对雷达正前方距离")
        for cm in (40, 70):
            ttk.Button(field, text=f"记录 {cm} cm 靶板", command=lambda d=cm: self.begin_range(d)).pack(side="left")
        ttk.Label(field, textvariable=self.measurement).pack(side="left", padx=8)
        plots=ttk.Frame(root)
        plots.pack(fill="both",expand=True)
        self.map,self.radar=[tk.Canvas(plots,width=520,height=500,bg=bg,highlightthickness=0) for bg in ("#f4f6fa","#101e29")]
        for cv in (self.map,self.radar):cv.pack(side="left",fill="both",expand=True,padx=3)
        ttk.Label(root,textvariable=self.notice,padding=6).pack(fill="x")
        self.reset_view()
        root.protocol("WM_DELETE_WINDOW",self.close)
        root.after(100,self.connect)
        root.after(30,self.poll)
        root.after(180,self.draw)

    def reset_view(self):
        self.drive_info.set("等待 V2 主板诊断")
        self.buf=bytearray()
        self.pose=self.nav=None
        self.tpose=self.tnav=self.timu=self.tlidar=0
        self.steps=[]
        self.waiting=None
        self.deadline=0
        self.target=None
        self.active=False
        self.confirmed_home=None
        self.pending_home=None
        self.trail=deque(maxlen=12000)
        self.grid={}
        self.ranges={}
        self.panorama=[]
        self.next_send=0
        self.range_cm=None
        self.range_samples=[]
        self.encoder=None
        self.encoder_stamp=0
        self.range_deadline=0

    def stationary(self,now):
        return (self.port and self.healthy(now) and self.pose[4]==0 and self.nav[9]==0
                and self.encoder is not None and now-self.encoder_stamp<1 and self.encoder[2:4]==(0,0)
                and not (self.waiting or self.active or self.steps or self.pending_home))

    def begin_range(self,cm):
        now=time.monotonic()
        if not self.stationary(now):
            self.measurement.set("请先停车，等主板锁定、双轮速度为零且遥测正常。")
            return
        self.range_cm=cm
        self.range_samples=[]
        self.range_ticks=self.encoder[:2]
        self.range_deadline=now+10
        self.log.write(f"{time.time():.3f} FIELD range_start_cm={cm}\n")
        self.measurement.set(f"记录 {cm} cm 靶板中，请保持车和靶板静止。")

    def sample_range(self,bins,now):
        if self.range_cm is None or not self.stationary(now):
            return
        # In sector 180, the first bin points along the vehicle's forward axis.
        if bins[0]<=0:return
        self.range_samples.append(bins[0])
        if len(self.range_samples)<10:return
        cm=self.range_cm
        self.range_cm=None
        middle=median(self.range_samples)
        low,high=min(self.range_samples),max(self.range_samples)
        self.measurement.set(f"尺量 {cm} cm，雷达中位 {middle/10:.1f} cm，范围 {low/10:.1f}～{high/10:.1f} cm")
        self.log.write(f"{time.time():.3f} FIELD ref_mm={cm*10} forward_bin=180 samples_mm={self.range_samples} median_mm={middle}\n")

    def connect(self):
        if self.port:return
        try:
            self.reset_view()
            self.port=serial.Serial(self.port_name.get().strip(),115200,timeout=0,write_timeout=.3)
            folder=ROOT/"maze_logs"
            folder.mkdir(exist_ok=True)
            path=folder/(datetime.now().strftime("%Y%m%d-%H%M%S-%f")+".txt")
            self.log=path.open("x",encoding="utf-8",buffering=1)
            self.notice.set(f"只读监控中　日志 {path.name}")
        except Exception as e:
            self.disconnect()
            self.notice.set(f"连接失败　{e}")

    def send(self,cmd):
        self.port.write((cmd+"\n").encode("ascii"))
        self.log.write(f"{time.time():.3f} TX {cmd}\n")

    def stop(self,reason="已发送 STOP"):
        self.steps.clear()
        self.waiting=None
        self.active=False
        self.pending_home=None
        if self.port:
            try:self.send("STOP")
            except Exception as e:reason=f"STOP 发送失败　{e}"
        self.notice.set(reason)

    def disconnect(self):
        if self.port:
            self.stop()
            self.port.close()
            self.port=None
        if self.log:self.log.close();self.log=None
        self.status.set("未连接")

    def close(self):
        self.disconnect()
        self.root.destroy()

    def healthy(self,now):
        return (self.pose and self.nav and self.pose[5]==0 and
                now-min(self.tpose,self.tnav,self.timu)<1 and
                now-self.tlidar<1)

    def at_home(self,cell):
        return (self.pose and self.pose[4]==0 and abs(self.pose[3]-1571)<=50 and
                all(abs(p-(i+.5)*700)<=20 for p,i in zip(self.pose[1:3],cell)))

    def align_home(self):
        try:
            cell=tuple(int(v.get()) for v in self.cells[:2])
            if any(i not in range(5) for i in cell):raise ValueError
        except ValueError:
            self.notice.set("起点 X、Y 应为 0 至 4 的整数");return
        if not messagebox.askokcancel("对齐起点",f"请把车轴放在 {cell} 格中心，车头朝 +Y。确认后清除上轮地图，开始本轮扫描。",parent=self.root):return
        if (not self.healthy(time.monotonic()) or self.nav[9] or self.pose[4]==1 or
                self.active or self.waiting or self.pending_home or self.steps):return
        self.confirmed_home=None
        self.target=None
        self.steps=[("STOP",2,0)]
        self.steps.append((f"HOME {cell[0]} {cell[1]}",19,0))
        self.notice.set("正在对齐，等待主板回传起点位姿")

    def start(self):
        if self.active or self.waiting or self.steps or self.pending_home:return
        try:
            coords=tuple(int(v.get()) for v in self.cells)
            if any(i not in range(5) for i in coords) or coords[:2]==coords[2:]:raise ValueError
        except ValueError:
            self.notice.set("请输入 0 至 4 的整数，起点和出口应当不同。");return
        sx,sy,gx,gy=coords
        if not messagebox.askokcancel("确认发车",f"车已放在 ({sx},{sy}) 格中心，车头朝 +Y？\n确认后小车将自动前往 ({gx},{gy}) 并返航。",parent=self.root):return
        if not self.healthy(time.monotonic()) or self.nav[9] or self.pose[4]==1:
            self.notice.set("请等主板空闲、锁定，且雷达和 IMU 持续更新。");return
        self.target=coords
        self.steps=[("STOP",2,0)]
        if self.confirmed_home!=(sx,sy) or not self.at_home((sx,sy)):
            self.steps.append((f"HOME {sx} {sy}",19,0))
        self.steps.extend([(f"GOAL {gx} {gy}",8,0),("ARM",4,1),("START",5,1)])
        self.notice.set("正在配置起终点并核对主板回执")

    def receive(self,line,now):
        f=decode(line)
        if f:
            kind,row=f
            if kind=="P":
                if self.pose:
                    if row[0]<self.pose[0]:self.confirmed_home=None
                    if row[8]>self.pose[8]:self.timu=now
                    if row[9]>self.pose[9]:self.tlidar=now
                self.pose=row;self.tpose=now
                xy=row[1:3]
                if self.confirmed_home and not self.at_home(self.confirmed_home):self.confirmed_home=None
                if self.pending_home:
                    if not self.at_home(self.pending_home):return
                    self.confirmed_home=self.pending_home;self.pending_home=None
                    self.trail.clear();self.grid.clear()
                    self.notice.set(f"主板已对齐起点 {self.confirmed_home}　X {xy[0]/1000:.3f} m　Y {xy[1]/1000:.3f} m")
                if not self.trail or self.trail[-1]!=xy:self.trail.append(xy)
            elif kind=="D":
                self.encoder=row
                self.encoder_stamp=now
                if self.range_cm is not None and (row[:2]!=self.range_ticks or row[2:4]!=(0,0)):
                    self.range_cm=None
                    self.measurement.set("检测到轮子移动，请停稳后重新记录。")
            elif kind=="N":
                self.nav=row;self.tnav=now
                if self.waiting and row[10]==self.waiting[1]:
                    cmd,code,armed=self.waiting
                    if row[9:12]!=(armed,code,1):
                        self.stop(f"{cmd} 被主板拒绝，已发送 STOP");return
                    self.waiting=None
                    if code==19:
                        self.pending_home=tuple(map(int,cmd.split()[1:]))
                        self.deadline=now+2
                        self.next_send=now+.35
                    if code==5:self.active=True;self.notice.set("自动往返中")
                if self.active and (row[0] in (5,6,7) or not row[9]):
                    self.active=False
                    if row[0]==6:
                        self.notice.set("主板已停车：导航未找到可通行路径或长时间未能前进。")
                    else:
                        self.notice.set(f"{STATES[row[0]]}　去程 {row[7]/1000:.1f} 秒　返程 {row[8]/1000:.1f} 秒" if row[0] in range(8) else "主板已停止")
            return
        fields=line.split(",")
        if fields[:2]==["J","2"] and len(fields)==5:
            reason,hal,nav=map(int,fields[2:])
            imu_text=IMU_REASON[reason] if 0<=reason<len(IMU_REASON) else str(reason)
            nav_text=DRIVE_REASON[nav] if 0<=nav<len(DRIVE_REASON) else str(nav)
            self.drive_info.set(f"V2 主板　导航：{nav_text}　IMU：{imu_text}　HAL 0x{hal:X}")
            return
        if fields[0]=="G" and len(fields)==4 and re.fullmatch("[012]{64}",fields[3]):
            i=int(fields[2])
            if 0<=i<64:self.grid[i]=fields[3]
        if fields[0]=="L" and len(fields)==38:
            first=int(fields[1])
            if first in range(0,360,36):
                bins=list(map(int,fields[2:]))
                if first==0:self.panorama=[]
                if len(self.panorama)==first:
                    self.panorama.extend(bins)
                    if len(self.panorama)==360:
                        self.ranges={i:(v,now) for i,v in enumerate(self.panorama)}
                else:self.panorama=[]
                if first==180:self.sample_range(bins,now)

    def poll(self):
        try:
            if self.port:
                now=time.monotonic()
                self.buf.extend(self.port.read(min(self.port.in_waiting,32768)))
                while b"\n" in self.buf:
                    raw,_,self.buf=self.buf.partition(b"\n")
                    line=raw.decode("ascii",errors="replace").strip()
                    self.log.write(f"{time.time():.3f} {line}\n")
                    try:self.receive(line,now)
                    except ValueError:pass
                if self.range_cm is not None and (now>self.range_deadline or not self.stationary(now)):
                    self.range_cm=None
                    self.measurement.set("采样中断或数据不足，请核对停车状态和靶板后重测。")
                if len(self.buf)>8192:self.buf.clear()
                if self.steps or self.active or self.waiting or self.pending_home:
                    if self.pose and self.pose[5]==64:self.stop("路径受阻或净空不足（故障 64），已发送 STOP")
                    elif self.pose and self.pose[5]&1:self.stop("IMU 通信或采样故障（1），已发送 STOP，请查看 IMU 和 HAL 诊断")
                    elif self.pose and self.pose[5]&2:self.stop("主板串口故障（2），已发送 STOP；请查看日志中的 U 帧")
                    elif self.pose and self.pose[5]&16:self.stop("雷达数据超时（16），已发送 STOP")
                    elif not self.healthy(now):self.stop("遥测或传感器异常，已发送 STOP")
                    elif self.waiting and now>self.deadline:self.stop("指令回执超时，已发送 STOP")
                    elif self.pending_home and now>self.deadline:self.stop("起点位姿回读超时，已发送 STOP")
                    elif self.steps and not self.waiting and not self.pending_home and now>=self.next_send:
                        cmd,code,armed=self.steps.pop(0)
                        if code==4 and not self.at_home(self.target[:2]):
                            self.stop("起点位姿未确认，已停止")
                        else:
                            if code==5:self.confirmed_home=None
                            self.waiting=(cmd,code,armed);self.deadline=now+2;self.send(cmd)
        except (OSError,serial.SerialException) as e:
            self.disconnect();self.notice.set(str(e))
        self.root.after(30,self.poll)

    def draw(self):
        now=time.monotonic()
        p=self.pose;n=self.nav
        online=self.port and now-self.tpose<1
        ready=bool(online and self.healthy(now) and p[4]!=1 and not n[9] and not (self.steps or self.waiting or self.active or self.pending_home))
        self.home_button.state(["!disabled" if ready and self.range_cm is None else "disabled"])
        self.go.state(["!disabled" if ready and self.range_cm is None else "disabled"])
        if self.port and p:
            state=STATES[n[0]] if n and n[0] in range(8) else "等待导航数据"
            detail=""
            if online and not p[5]:
                if now-self.tnav>=1:detail="　等待导航遥测"
                elif now-self.timu>=1:detail="　等待 IMU 计数更新"
                elif n and n[0]==4:detail="　雷达规划倒车返航"
                elif now-self.tlidar>=1 and n and n[0]!=3:detail="　等待雷达点数更新"
            self.status.set(f"{'在线' if online else '数据陈旧'}　{state}　 X {p[1]/1000:.3f} m　 Y {p[2]/1000:.3f} m　 航向 {degrees(p[3]/1000):.1f}°　 故障 {p[5]}　 IMU {p[8]}　 雷达 {p[9]} 点{detail}")
        c=self.map;c.delete("all")
        w,h=c.winfo_width(),c.winfo_height()
        side=max(1,min(w-76,h-98));left=(w-side)/2;bottom=(h+side)/2+4
        def xy(x,y):return left+x*side/3.5,bottom-y*side/3.5
        c.create_text(12,16,text="迷宫地图与轨迹    +X 向右    +Y 向上",anchor="w")
        c.create_rectangle(*xy(0,0),*xy(3.5,3.5),fill="white",outline="")
        for j,row in self.grid.items():
            y=round(-.49+j*.07,4)
            if not 0<=y<3.5:continue
            for run in re.finditer(r"1+",row):
                x0=max(0,-.49+run.start()*.07);x1=min(3.5,-.49+run.end()*.07)
                if x1>x0:c.create_rectangle(*xy(x0,y),*xy(x1,y+.07),fill="#e4efe8",outline="")
        for i in range(6):
            v=i*.7
            c.create_line(*xy(v,0),*xy(v,3.5),fill="#9aa9ba")
            c.create_line(*xy(0,v),*xy(3.5,v),fill="#9aa9ba")
            if i<5:
                c.create_text(xy(v+.35,0)[0],bottom+12,text=str(i))
                c.create_text(left-13,xy(0,v+.35)[1],text=str(i))
        # Keep isolated/off-grid hits visible. A confirmed panel is drawn once.
        panel_cells=set()
        for x0, y0, x1, y1 in observed_panels(self.grid):
            vertical=x0==x1
            boundary=7+round((x0 if vertical else y0)/.07)
            lo,hi=(y0,y1) if vertical else (x0,x1)
            for along in range(7+round(lo/.07),7+round(hi/.07)):
                for across in (boundary-1,boundary):
                    panel_cells.add((across,along) if vertical else (along,across))
            c.create_line(*xy(x0,y0), *xy(x1,y1), fill="#263747", width=max(1,side*.005/3.5))
        for j,row in self.grid.items():
            if 7<=j<57:
                for i in range(7,57):
                    if row[i]=="2" and (i,j) not in panel_cells:
                        px,py=xy((i-6.5)*.07,(j-6.5)*.07)
                        c.create_rectangle(px-2,py-2,px+2,py+2,fill="#526171",outline="")
        try:
            cells=(self.target if self.target is not None and (self.active or self.waiting or self.steps)
                   else tuple(int(v.get()) for v in self.cells))
            for (x,y),label,color in zip((cells[:2],cells[2:]),("起","终"),("#197247","#c24b31")):
                if x in range(5) and y in range(5):
                    a,b=xy((x+.5)*.7,(y+.5)*.7)
                    c.create_oval(a-7,b-7,a+7,b+7,outline=color,width=2)
                    c.create_text(a+10,b-10,text=label,fill=color)
        except ValueError:pass
        if len(self.trail)>1:
            pts=[v for x,y in self.trail for v in xy(x/1000,y/1000)]
            c.create_line(*pts,fill="#176bc2",width=2)
        if p:
            x,y=xy(p[1]/1000,p[2]/1000);a=p[3]/1000
            c.create_line(x,y,x+15*cos(a),y-15*sin(a),arrow="last",fill="#ca4727",width=3)
        c.create_text(w/2,h-10,text="蓝线：实走轨迹（车载估计）　深线：墙板　灰点：独立占据格　浅绿：空闲　白色：未知")
        c=self.radar;c.delete("all");w,h=c.winfo_width(),c.winfo_height()
        x,y=w/2,h/2+8;r=max(1,min(w-40,h-70)/2)
        c.create_text(12,16,text="实时雷达    车头朝上    车右朝右",anchor="w",fill="white")
        for m in (1,2,3):
            a=m*r/3;c.create_oval(x-a,y-a,x+a,y+a,outline="#385265")
            c.create_text(x+4,y-a+8,text=f"{m} m",anchor="w",fill="#92aeba")
        for i,(mm,t) in self.ranges.items():
            if not 0<mm<=3000 or now-t>1.5:continue
            a=pi-radians(i);d=mm*r/3000
            px=x-d*sin(a);py=y-d*cos(a)
            c.create_oval(px-2,py-2,px+2,py+2,fill="#68dfbb",outline="")
        c.create_line(x,y+4,x,y-9,arrow="last",fill="white",width=2)
        self.root.after(180,self.draw)


if __name__=="__main__":
    root=tk.Tk()
    Monitor(root)
    root.mainloop()
