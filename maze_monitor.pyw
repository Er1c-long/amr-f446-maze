"""Bluetooth field monitor for the F446 maze firmware."""
from collections import deque
from datetime import datetime
from math import cos, sin, radians, degrees, pi
from pathlib import Path
import re
import sys
import time
import tkinter as tk
from tkinter import messagebox, ttk

ROOT = Path(__file__).resolve().parent
import serial
from static_check import decode

STATES = ["空闲", "探索", "驶向出口", "已到出口", "返回起点", "往返完成", "路径受阻", "已停止"]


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
        for text, value in zip(("起点 X", "Y", "出口 X", "Y"), ("0","1","2","3")):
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
        self.next_send=0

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
                now-min(self.tpose,self.tnav,self.timu,self.tlidar)<1)

    def at_home(self,cell):
        return (self.pose and self.pose[4]==0 and abs(self.pose[3]-1571)<=50 and
                all(abs(p-(i+.5)*700)<=20 for p,i in zip(self.pose[1:3],cell)))

    def align_home(self):
        try:
            cell=tuple(int(v.get()) for v in self.cells[:2])
            if any(i not in range(5) for i in cell):raise ValueError
        except ValueError:
            self.notice.set("起点 X、Y 应为 0 至 4 的整数");return
        if not messagebox.askokcancel("对齐起点",f"请把车轴中点放在 {cell} 格中心，车头朝 +Y。\n确认将重设主板位姿并重新建图，车辆保持停车。",parent=self.root):return
        if (not self.healthy(time.monotonic()) or self.nav[9] or self.pose[4]==1 or
                self.active or self.waiting or self.pending_home or self.steps):return
        self.confirmed_home=None
        self.target=None
        self.steps=[("STOP",2,0),(f"HOME {cell[0]} {cell[1]}",19,0)]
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
        if fields[0]=="G" and len(fields)==4 and re.fullmatch("[012]{64}",fields[3]):
            i=int(fields[2])
            if 0<=i<64:self.grid[i]=fields[3]
        if fields[0]=="L" and len(fields)==38:
            first=int(fields[1])
            if first in range(0,360,36):
                for i,v in enumerate(fields[2:],first):self.ranges[i]=(int(v),now)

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
                if len(self.buf)>8192:self.buf.clear()
                if self.steps or self.active or self.waiting or self.pending_home:
                    if self.pose and self.pose[5]==64:self.stop("路径受阻或净空不足（故障 64），已发送 STOP")
                    elif not self.healthy(now):self.stop("遥测或传感器异常，已发送 STOP")
                    elif self.waiting and now>self.deadline:self.stop("指令回执超时，已发送 STOP")
                    elif self.pending_home and now>self.deadline:self.stop("起点位姿回读超时，已发送 STOP")
                    elif self.steps and not self.waiting and not self.pending_home and now>=self.next_send:
                        cmd,code,armed=self.steps.pop(0)
                        if code==4 and not self.at_home(self.target[:2]):
                            self.stop("起点位姿未确认，已停止")
                        else:
                            self.waiting=(cmd,code,armed);self.deadline=now+2;self.send(cmd)
        except (OSError,serial.SerialException) as e:
            self.disconnect();self.notice.set(str(e))
        self.root.after(30,self.poll)

    def draw(self):
        now=time.monotonic()
        p=self.pose;n=self.nav
        online=self.port and now-self.tpose<1
        ready=bool(online and self.healthy(now) and p[4]!=1 and not n[9] and not (self.steps or self.waiting or self.active or self.pending_home))
        self.home_button.state(["!disabled" if ready else "disabled"])
        self.go.state(["!disabled" if ready else "disabled"])
        if self.port and p:
            state=STATES[n[0]] if n and n[0] in range(8) else "等待导航数据"
            detail=""
            if online and not p[5]:
                if now-self.tnav>=1:detail="　等待导航遥测"
                elif now-self.timu>=1:detail="　等待 IMU 计数更新"
                elif now-self.tlidar>=1:detail="　等待雷达点数更新"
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
            for run in re.finditer(r"1+|2+",row):
                x0=max(0,-.49+run.start()*.07);x1=min(3.5,-.49+run.end()*.07)
                if x1>x0:c.create_rectangle(*xy(x0,y),*xy(x1,y+.07),fill="#404f64" if run[0][0]=="2" else "#e4efe8",outline="")
        for i in range(6):
            v=i*.7
            c.create_line(*xy(v,0),*xy(v,3.5),fill="#9aa9ba")
            c.create_line(*xy(0,v),*xy(3.5,v),fill="#9aa9ba")
            if i<5:
                c.create_text(xy(v+.35,0)[0],bottom+12,text=str(i))
                c.create_text(left-13,xy(0,v+.35)[1],text=str(i))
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
        c.create_text(w/2,h-10,text="蓝线：实走轨迹（车载估计）　深灰：占据　浅绿：空闲　白色：未知")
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
