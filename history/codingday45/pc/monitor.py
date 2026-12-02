"""Display and log STM32 telemetry; all navigation runs on the MCU."""
import asyncio
import csv
import math
import queue
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from protocol import DIAG_FIELDS, POSE_FIELDS, parse_line, goto_command

class RfcommTransport:
    """Serial-like adapter for a paired classic Bluetooth SPP device."""
    def __init__(self,target,timeout=15.0):
        self.target=target.strip()
        self._buffer=bytearray(); self._condition=threading.Condition()
        self._ready=threading.Event(); self._closing=threading.Event()
        self._error=None; self._socket=None; self._reader=None; self._writer=None
        self._write_lock=None; self._loop=asyncio.new_event_loop()
        self._thread=threading.Thread(target=self._run,daemon=True,name=f'RFCOMM {target}')
        self._thread.start()
        if not self._ready.wait(timeout):
            self.close()
            raise TimeoutError(f'连接 {target} 超时')
        if self._error:
            error=self._error; self.close()
            raise OSError(f'蓝牙连接失败：{error}')

    def _run(self):
        asyncio.set_event_loop(self._loop)
        try:
            self._loop.run_until_complete(self._session())
        except Exception as exc:
            self._error=exc
            self._ready.set()
            with self._condition:self._condition.notify_all()
        finally:
            self._ready.set()
            self._loop.close()

    async def _find_device(self):
        from winrt.windows.devices.bluetooth import BluetoothDevice
        from winrt.windows.devices.enumeration import DeviceInformation, DeviceInformationKind
        selector=BluetoothDevice.get_device_selector_from_pairing_state(True)
        devices=await DeviceInformation.find_all_async(
            selector,[],DeviceInformationKind.ASSOCIATION_ENDPOINT)
        wanted=''.join(ch for ch in self.target.lower() if ch.isalnum())
        for info in devices:
            identity=''.join(ch for ch in info.id.lower() if ch.isalnum())
            if info.name.casefold()==self.target.casefold() or wanted in identity:
                return await BluetoothDevice.from_id_async(info.id)
        raise OSError(f'未找到已配对设备“{self.target}”，请先在 Windows 中完成配对')

    async def _session(self):
        from winrt.windows.devices.bluetooth.rfcomm import RfcommServiceId
        from winrt.windows.networking.sockets import StreamSocket
        from winrt.windows.storage.streams import DataReader, DataWriter, InputStreamOptions, UnicodeEncoding
        device=await self._find_device()
        result=await device.get_rfcomm_services_for_id_async(RfcommServiceId.serial_port)
        services=list(result.services)
        if not services:
            raise OSError('设备没有可用的蓝牙串口服务')
        service=services[0]
        socket=StreamSocket()
        await socket.connect_async(service.connection_host_name,service.connection_service_name)
        reader=DataReader(socket.input_stream)
        reader.input_stream_options=InputStreamOptions.PARTIAL
        reader.unicode_encoding=UnicodeEncoding.UTF8
        writer=DataWriter(socket.output_stream)
        self._socket=socket; self._reader=reader; self._writer=writer
        self._write_lock=asyncio.Lock(); self._ready.set()
        try:
            while not self._closing.is_set():
                try:
                    count=await asyncio.wait_for(reader.load_async(4096),timeout=1.0)
                except asyncio.TimeoutError:
                    continue
                if count:
                    chunk=reader.read_string(count).encode('utf-8')
                    with self._condition:
                        self._buffer.extend(chunk)
                        self._condition.notify_all()
        finally:
            try:reader.close()
            except Exception:pass
            try:socket.close()
            except Exception:pass

    @property
    def in_waiting(self):
        with self._condition:return len(self._buffer)

    def read(self,size=1,timeout=.1):
        if size<=0:return b''
        deadline=time.monotonic()+timeout
        with self._condition:
            while not self._buffer:
                if self._error:raise OSError(str(self._error))
                if self._closing.is_set():return b''
                remaining=deadline-time.monotonic()
                if remaining<=0:return b''
                self._condition.wait(remaining)
            count=min(size,len(self._buffer))
            data=bytes(self._buffer[:count]);del self._buffer[:count]
            return data

    async def _write(self,data):
        if self._write_lock is None or self._writer is None:
            raise OSError('蓝牙链路尚未连接')
        async with self._write_lock:
            self._writer.write_bytes(data)
            await self._writer.store_async()

    def write(self,data):
        if self._closing.is_set() or self._error:
            raise OSError(str(self._error or '蓝牙链路已关闭'))
        future=asyncio.run_coroutine_threadsafe(self._write(bytes(data)),self._loop)
        future.result(timeout=3)
        return len(data)

    def close(self):
        if self._closing.is_set():return
        self._closing.set()
        with self._condition:self._condition.notify_all()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=2)

class Monitor:
    def __init__(self, root):
        self.root = root; root.title('CodingDay 4.5 | STM32 蓝牙监控')
        self.ser = None; self.worker = None; self.stop_event = threading.Event()
        self.events = queue.Queue(2000); self.errors = 0; self.last_rx = 0
        self.pose = None; self.ranges = [0]*360; self.range_times = [0.0]*360; self.trail = []
        self.awaiting_reset_pose = False
        self.files = []; self.writers = {}; self.connected_at = 0
        bar = ttk.Frame(root); bar.pack(fill='x',padx=6,pady=6)
        ttk.Label(bar,text='蓝牙设备/COM').pack(side='left')
        self.port = ttk.Entry(bar,width=20); self.port.insert(0,'HC-04'); self.port.pack(side='left')
        ttk.Label(bar,text='波特率').pack(side='left')
        self.baud = ttk.Entry(bar,width=9); self.baud.insert(0,'115200'); self.baud.pack(side='left')
        ttk.Button(bar,text='连接并记录',command=self.connect).pack(side='left')
        ttk.Button(bar,text='断开（发送 STOP）',command=self.disconnect).pack(side='left')
        bar2=ttk.Frame(root); bar2.pack(fill='x',padx=6)
        ttk.Label(bar2,text='目标 x,y / 米').pack(side='left')
        self.x=tk.StringVar(value='0.00');self.y=tk.StringVar(value='1.40')
        ttk.Entry(bar2,textvariable=self.x,width=8).pack(side='left');ttk.Entry(bar2,textvariable=self.y,width=8).pack(side='left')
        ttk.Button(bar2,text='单次 GOTO',command=self.goto).pack(side='left')
        ttk.Button(bar2,text='STOP 急停',command=lambda:self.send(b'STOP\n')).pack(side='left')
        ttk.Button(bar2,text='原点 RESET',command=self.reset).pack(side='left')
        for label,x,y in [('试验1',0,1.4),('试验2',-.7,.7),('试验3',.7,-.7)]:
            ttk.Button(bar2,text=label,command=lambda x=x,y=y:self.preset(x,y)).pack(side='left')
        self.status=tk.StringVar(value='未连接；画面和轨迹均为监控数据，不向下位机连续发送控制量。')
        ttk.Label(root,textvariable=self.status,wraplength=1050).pack(fill='x',padx=6,pady=6)
        tabs=ttk.Notebook(root)
        tabs.pack(fill='both',expand=True)
        panels=ttk.Frame(tabs)
        tabs.add(panels,text='轨迹与雷达')
        evidence=ttk.Frame(tabs,padding=12)
        tabs.add(evidence,text='验收数据')
        self.evidence_vars=[]
        topics=[
            ('整车应用','OLED 编号 0 至 4 对应状态、X、Y、航向、故障。坐标单位为毫米。'),
            ('任务调度','历史静止实测 · 3.272 秒内 Control 运行 327 次，OLED 和 Telemetry 各 65 次。'),
            ('三个队列','历史 Part 1 队列实验 · 120 ms 时队列已有 3 项，第 7 个产品入队被拒。'),
            ('IMU 信号量','历史导航实测 · TIM7 唤醒采样线程，10.650 秒内增加 1065 个样本，约 100 Hz。'),
            ('I²C 互斥锁','历史静止实测 · IMU 取锁 327 次，OLED 取锁 260 次。Part 1 实测持锁线程优先级从 8 升至 40。'),
            ('蓝牙导航','状态 0 停止，1 导航，2 到达，3 故障。地面停车误差由现场尺量。')]
        for row,(topic,caption) in enumerate(topics):
            box=ttk.LabelFrame(evidence,text=topic,padding=(8,3))
            box.pack(fill='x',pady=2)
            value=tk.StringVar(value='等待读数')
            self.evidence_vars.append(value)
            ttk.Label(box,textvariable=value,wraplength=960).pack(anchor='w')
            ttk.Label(box,text=caption,foreground='#48646b',wraplength=960).pack(anchor='w')
        self.clear_evidence()
        self.map=tk.Canvas(panels,width=530,height=520,bg='white');self.map.pack(side='left',fill='both',expand=True)
        self.scan=tk.Canvas(panels,width=530,height=520,bg='#101b25');self.scan.pack(side='left',fill='both',expand=True)
        self.note=tk.StringVar(value='日志保存在 pc/logs；断开或关闭窗口会尝试发送 STOP，但无线断线不能保证送达。')
        ttk.Label(root,textvariable=self.note,wraplength=1050).pack(fill='x',padx=6,pady=6)
        root.protocol('WM_DELETE_WINDOW',self.close);root.after(50,self.update)

    def clear_evidence(self):
        self.diag=None
        self.sample_base=None
        self.imu_rate=None
        self.pose_at=self.diag_at=0
        self.last_goto='本次尚未发送 GOTO'

    def show_evidence(self):
        now=time.monotonic()
        p=self.pose
        d=self.diag
        waiting='等待主板诊断帧（需要支持 D 帧的固件）'
        values=['等待位姿遥测',waiting,waiting,'等待 IMU 遥测',waiting,self.last_goto]
        if p:
            prefix='实时' if self.ser and now-self.pose_at<1 else '最后读数（未更新）'
            values[0]=f"{prefix}　状态 {p['state']}　故障 {p['fault']}　X {p['x_mm']} mm　Y {p['y_mm']} mm　航向 {math.degrees(p['theta_mrad']/1000):.1f}°　雷达 {p['lidar_points']} 点"
            freq='计算中' if self.imu_rate is None else f'{self.imu_rate:.1f} Hz'
            values[3]=f"{prefix}　样本 {p['imu_samples']}　实际采样率 {freq}　漏通知 {p['imu_missed']}"
            err=math.hypot(p['x_mm']-p['target_x_mm'],p['y_mm']-p['target_y_mm'])/10
            values[5]=f"{self.last_goto}　{prefix}目标 ({p['target_x_mm']}, {p['target_y_mm']}) mm　状态 {p['state']}　估算距目标 {err:.1f} cm"
        if d:
            prefix='实时' if self.ser and now-self.diag_at<2 else '最后读数（未更新）'
            values[1]=prefix+'　任务累计运行次数　'+'　'.join(f'{k} {d[k]}' for k in DIAG_FIELDS[1:8])
            values[2]=f"{prefix}　Q_Lidar 已处理 {d['lidar_blocks']} 块　Q_Cmd 已取 {d['cmd_taken']} / 丢弃 {d['cmd_drop']}　Q_Path 已发 {d['path_sent']} / 已取 {d['path_taken']} / 溢出 {d['path_overflow']}"
            values[4]=f"{prefix}　IMU 取锁 {d['imu_locks']} 次　OLED 取锁 {d['oled_locks']} 次　最长取锁耗时 {d['i2c_wait_us_max']} μs"
        for var,value in zip(self.evidence_vars,values):
            if var.get()!=value:var.set(value)

    def preset(self,x,y):
        self.x.set(str(x));self.y.set(str(y))

    def connect(self):
        if self.ser is not None:
            if time.monotonic()-max(self.last_rx,self.connected_at)<=1:return
            self.disconnect()
        try:
            port=self.port.get().strip();baud=int(self.baud.get())
            if re.fullmatch(r'COM\d+',port,re.I):
                import serial
                ser=serial.Serial(port,baud,timeout=.1,write_timeout=.3)
                transport='串口'
            else:
                ser=RfcommTransport(port)
                transport='蓝牙直连'
            logdir=Path(__file__).parent/'logs';logdir.mkdir(exist_ok=True)
            stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            for kind,header in [('diagnostics',['host_time',*DIAG_FIELDS]),('pose',['host_time']+list(POSE_FIELDS)),('lidar',['host_time','start_bin']+[f'd{i}_mm' for i in range(36)]),('commands',['host_time','command']),('encoders',['host_time','tick_ms','left_raw','right_raw','left_edges','right_edges'])]:
                f=(logdir/f'{stamp}_{kind}.csv').open('w',newline='',encoding='utf-8-sig');self.files.append(f)
                self.writers[kind]=csv.writer(f);self.writers[kind].writerow(header)
            self.clear_evidence()
            self.ser=ser; self.errors=0;self.last_rx=0;self.pose=None;self.trail=[];self.range_times=[0.0]*360
            self.awaiting_reset_pose = False
            while not self.events.empty():self.events.get_nowait()
            self.stop_event.clear();self.connected_at=time.monotonic()
            self.worker=threading.Thread(target=self.reader,args=(ser,),daemon=True);self.worker.start()
            self.note.set(f'{transport}已连接；记录目录：{logdir}；日志前缀：{stamp}')
            self.send(b'ENC ON\n')
        except Exception as exc:
            if 'ser' in locals():ser.close()
            for f in self.files:f.close()
            self.files=[];self.writers={};messagebox.showerror('连接失败',str(exc))

    def reader(self,ser):
        buf=bytearray()
        try:
            while not self.stop_event.is_set():
                data=ser.read(max(1,min(ser.in_waiting,4096)))
                if not data:continue
                buf.extend(data)
                while b'\n' in buf:
                    line,_,buf=buf.partition(b'\n')
                    try:event=('data',parse_line(line.decode('ascii')))
                    except (ValueError,UnicodeError):event=('invalid',None)
                    try:self.events.put_nowait(event)
                    except queue.Full:pass
                if len(buf)>4096:
                    buf.clear()
                    try:self.events.put_nowait(('invalid',None))
                    except queue.Full:pass
        except Exception as exc:
            if not self.stop_event.is_set():
                try:self.events.put_nowait(('error',str(exc)))
                except queue.Full:pass

    def send(self,data):
        if self.ser is None:
            messagebox.showerror('未连接','先连接蓝牙串口。');return False
        try:
            self.ser.write(data)
            self.writers['commands'].writerow([datetime.now().isoformat(),data.decode().strip()])
            return True
        except Exception as exc:
            messagebox.showerror('发送失败',str(exc));return False

    def goto(self):
        try:data=goto_command(self.x.get(),self.y.get())
        except ValueError as exc:messagebox.showerror('目标无效',str(exc));return
        if self.send(data):
            self.last_goto=datetime.now().strftime('%H:%M:%S')+' 已发 '+data.decode().strip()
            self.note.set('已发送一条目标命令；需从状态和目标遥测确认下位机是否接受。')

    def reset(self):
        if messagebox.askyesno('确认原点','小车已停在原点并朝向 +Y 吗？确认后请保持车身和车轮静止约 3 秒，让主板校准陀螺仪，再推车或发送目标。'):
            if self.send(b'RESET\n'):
                self.awaiting_reset_pose = True

    def disconnect(self):
        if self.ser is not None:
            try:self.ser.write(b'STOP\n')
            except Exception:pass
            try:self.ser.write(b'ENC OFF\n')
            except Exception:pass
            self.stop_event.set()
            if self.worker:self.worker.join(timeout=.5)
            self.ser.close();self.ser=None
        for f in self.files:f.close()
        self.files=[];self.writers={}

    def close(self):self.disconnect();self.root.destroy()

    def update(self):
        for _ in range(600):
            try:kind,value=self.events.get_nowait()
            except queue.Empty:break
            if kind=='error':self.note.set('串口错误：'+value);self.disconnect();break
            if kind=='invalid':self.errors+=1;continue
            kind,data=value;now=datetime.now().isoformat();self.last_rx=time.monotonic()
            if kind=='P':
                if self.pose and data['tick_ms']<self.pose['tick_ms']:
                    self.clear_evidence()
                    self.trail.clear()
                    self.awaiting_reset_pose = False
                    self.send(b'ENC ON\n')
                if self.awaiting_reset_pose and data['x_mm']==0 and data['y_mm']==0 and data['state']==0:
                    self.trail.clear()
                    self.awaiting_reset_pose = False
                self.pose_at=time.monotonic()
                base=self.sample_base
                if base is None:
                    self.sample_base=data
                elif data['tick_ms']-base['tick_ms']>=1000:
                    self.imu_rate=1000*(data['imu_samples']-base['imu_samples'])/(data['tick_ms']-base['tick_ms'])
                    self.sample_base=data
                self.pose=data
                point=(data['x_mm']/1000,data['y_mm']/1000)
                if not self.trail or self.trail[-1]!=point:
                    self.trail.append(point)
                    if len(self.trail)>5000:del self.trail[0]
                if self.writers:self.writers['pose'].writerow([now]+[data[k] for k in POSE_FIELDS])
            elif kind=='D':
                self.diag=data
                self.diag_at=time.monotonic()
                if self.writers:self.writers['diagnostics'].writerow([now,*[data[k] for k in DIAG_FIELDS]])
            elif kind=='E':
                if self.writers:self.writers['encoders'].writerow([now,*data])
            else:
                start,distances=data;self.ranges[start:start+36]=distances;self.range_times[start:start+36]=[time.monotonic()]*36
                if self.writers:self.writers['lidar'].writerow([now,start]+distances)
        for f in self.files:f.flush()
        stale=self.ser is None or time.monotonic()-max(self.last_rx,self.connected_at)>1
        if self.pose:
            p=self.pose;self.status.set(f"{'数据已陈旧/断开' if stale else '在线'} | 位姿 ({p['x_mm']/1000:.3f}, {p['y_mm']/1000:.3f}) m, {p['theta_mrad']*.180/math.pi:.1f}° | 状态 {p['state']} (0停止/1导航/2到达/3故障) | 故障 {p['fault']} | IMU {p['imu_samples']} 雷达点 {p['lidar_points']} 丢块 {p['lidar_drop']} | 周期超时计数 {p['control_late']} 最长控制 {p['control_us_max']} μs | 格式错误 {self.errors}")
        else:self.status.set('等待下位机遥测' if self.ser else '未连接')
        self.show_evidence()
        self.draw();self.root.after(50,self.update)

    def draw(self):
        c=self.map;c.delete('all');w=max(c.winfo_width(),100);h=max(c.winfo_height(),100);scale=min(w,h)/4.5
        def xy(x,y):return w/2+x*scale,h/2-y*scale
        for n in range(-4,5):
            x=n*.5;c.create_line(*xy(x,-2),*xy(x,2),fill='#e6e6e6');c.create_line(*xy(-2,x),*xy(2,x),fill='#e6e6e6')
        c.create_line(*xy(-2,0),*xy(2,0),arrow='last');c.create_line(*xy(0,-2),*xy(0,2),arrow='last')
        c.create_text(10,12,text='世界坐标轨迹 / 米；+X 向右，+Y 向上',anchor='w')
        if len(self.trail)>1:c.create_line(*[v for point in self.trail for v in xy(*point)],fill='#247db4',width=2)
        if self.pose:
            p=self.pose;x,y=p['x_mm']/1000,p['y_mm']/1000;a=p['theta_mrad']/1000
            c.create_line(*xy(x,y),*xy(x+.15*math.cos(a),y+.15*math.sin(a)),arrow='last',fill='#dc4339',width=3)
            tx,ty=xy(p['target_x_mm']/1000,p['target_y_mm']/1000);c.create_oval(tx-5,ty-5,tx+5,ty+5,outline='#dc4339',width=2)
        c=self.scan;c.delete('all');w=max(c.winfo_width(),100);h=max(c.winfo_height(),100);scale=min(w,h)/6.4
        c.create_text(10,12,text='雷达半径 3 米 · 车头朝上，车右朝右 · 圆心为雷达',fill='white',anchor='w')
        for r in (1,2,3):c.create_oval(w/2-r*scale,h/2-r*scale,w/2+r*scale,h/2+r*scale,outline='#395066')
        for deg,d in enumerate(self.ranges):
            if 0<d<=3000 and time.monotonic()-self.range_times[deg]<1.5:
                # The sensor reports 180 degrees forward and 270 degrees to the right.
                bearing = math.radians(deg - 180)
                radius = d / 1000 * scale
                x = w / 2 + radius * math.sin(bearing)
                y = h / 2 - radius * math.cos(bearing)
                c.create_oval(x-2,y-2,x+2,y+2,fill='#6ce3bb',outline='')

if __name__=='__main__':
    root=tk.Tk();app=Monitor(root)
    if '--connect' in sys.argv:root.after(250,app.connect)
    root.mainloop()
