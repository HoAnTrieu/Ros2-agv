import tkinter as tk
from tkinter import ttk, messagebox
import serial
from serial.tools import list_ports
import threading, queue, time

WHEELS = ('FL','FR','RL','RR')
MODES = ('FWD','BACK','LEFT','RIGHT','SPINL','SPINR','ARCL','ARCR')
LABELS = ('Tiến','Lùi','Ngang trái','Ngang phải','Xoay tại chỗ TRÁI','Xoay tại chỗ PHẢI','Rẽ cung TRÁI','Rẽ cung PHẢI')
DEFAULT_PAT = [[1,1,1,1],[-1,-1,-1,-1],[-1,1,1,-1],[1,-1,-1,1],[-1,1,-1,1],[1,-1,1,-1],[1,1,1,1],[1,1,1,1]]
class App:
    def __init__(self,root):
        self.root=root;root.title('ROBOT MECANUM - UART CALIBRATION');root.geometry('1100x840')
        self.ser=None;self.rx=queue.Queue();self.running=False;self.held=None;self.last_ping=0
        self.port=tk.StringVar();self.speed=tk.IntVar(value=60);self.minp=tk.IntVar(value=26)
        self.mode=tk.StringVar(value='FWD');self.amount=tk.StringVar(value='200')
        self.inv=[tk.IntVar(value=x) for x in [-1,1,1,-1]]
        self.einv=[tk.IntVar(value=1) for _ in range(4)]
        self.patterns=[[tk.IntVar(value=x) for x in row] for row in DEFAULT_PAT]
        self.geo={k:tk.StringVar(value=v) for k,v in [('CPR','1320'),('DIA','80'),('WB','200'),('TW','200'),('SF','1'),('TF','1')]}
        self.telemetry=[tk.StringVar(value='0') for _ in range(12)]
        self.state=tk.StringVar(value='Chưa kết nối')
        self.draw();self.refresh();root.after(60,self.tick);root.protocol('WM_DELETE_WINDOW',self.close)

    def draw(self):
        main=ttk.Frame(self.root,padding=10);main.pack(fill='both',expand=True)
        top=ttk.Frame(main);top.pack(fill='x')
        ttk.Label(top,text='Bluetooth không dùng. Kết nối USB / UART0, 230400 baud.').pack(side='left')
        self.combo=ttk.Combobox(top,textvariable=self.port,width=13,state='readonly');self.combo.pack(side='left',padx=5)
        ttk.Button(top,text='Quét cổng',command=self.refresh).pack(side='left')
        ttk.Button(top,text='Kết nối / Ngắt',command=self.toggle).pack(side='left',padx=6)
        ttk.Label(top,textvariable=self.state).pack(side='left',padx=8)
        ttk.Button(top,text='DỪNG KHẨN',command=self.stop).pack(side='right')
        info=ttk.LabelFrame(main,text='Thiết lập chạy thử',padding=8);info.pack(fill='x',pady=7)
        ttk.Label(info,text='Tốc độ PWM (%)').grid(row=0,column=0)
        ttk.Scale(info,from_=15,to=100,variable=self.speed,orient='horizontal',length=230).grid(row=0,column=1)
        ttk.Label(info,textvariable=self.speed).grid(row=0,column=2)
        ttk.Button(info,text='Áp dụng tốc độ',command=lambda:self.send(f'SPD,{self.speed.get()}')).grid(row=0,column=3,padx=6)
        ttk.Label(info,text='Min PWM gần đích').grid(row=0,column=4)
        ttk.Spinbox(info,from_=0,to=70,textvariable=self.minp,width=5).grid(row=0,column=5)
        ttk.Button(info,text='Áp dụng',command=lambda:self.send(f'MIN,{self.minp.get()}')).grid(row=0,column=6)
        ttk.Label(info,text='Không nhấc xe khỏi mặt đất khi test hướng lần đầu.',foreground='#b45309').grid(row=1,column=0,columnspan=7,sticky='w')
        tabs=ttk.Notebook(main);tabs.pack(fill='both',expand=True)
        t1=ttk.Frame(tabs,padding=10);t2=ttk.Frame(tabs,padding=10);t3=ttk.Frame(tabs,padding=10)
        tabs.add(t1,text='CHẠY THỬ');tabs.add(t2,text='ĐẢO CHIỀU + PRESET');tabs.add(t3,text='HÌNH HỌC / HIỆU CHUẨN')
        man=ttk.LabelFrame(t1,text='Nhấn giữ để chạy, nhả để dừng. Deadman 350 ms khi mất lệnh.',padding=8);man.pack(fill='x')
        for i,(mode,label) in enumerate(zip(MODES,LABELS)):
            btn=ttk.Button(man,text=label,width=22)
            btn.grid(row=i//4,column=i%4,padx=6,pady=8,ipady=12)
            btn.bind('<ButtonPress-1>',lambda e,m=mode:self.press(m))
            btn.bind('<ButtonRelease-1>',lambda e:self.release())
            btn.bind('<Leave>',lambda e:self.release())
        single=ttk.LabelFrame(t1,text='Thử 1 bánh tại một thời điểm (nhấn giữ)',padding=8);single.pack(fill='x',pady=7)
        for i,w in enumerate(WHEELS):
            ttk.Label(single,text=w).grid(row=i,column=0,padx=8)
            for j,d in enumerate((1,-1)):
                b=ttk.Button(single,text='+' if d==1 else '-',width=11);b.grid(row=i,column=j+1,padx=3,pady=3)
                b.bind('<ButtonPress-1>',lambda e,i=i,d=d:self.press_wheel(i,d))
                b.bind('<ButtonRelease-1>',lambda e:self.release())
                b.bind('<Leave>',lambda e:self.release())
        cmd=ttk.LabelFrame(t1,text='Di chuyển quãng đường / góc có giảm tốc theo encoder (chỉ thử sau khi chỉnh đúng hướng)',padding=8);cmd.pack(fill='x',pady=7)
        ttk.Combobox(cmd,values=MODES,textvariable=self.mode,state='readonly',width=13).pack(side='left',padx=4)
        ttk.Label(cmd,text='mm hoặc độ (SPINL/R):').pack(side='left')
        ttk.Entry(cmd,textvariable=self.amount,width=10).pack(side='left',padx=4)
        ttk.Button(cmd,text='THỰC THI',command=self.execute).pack(side='left',padx=8)
        ttk.Button(cmd,text='STOP',command=self.stop).pack(side='left')
        ttk.Label(cmd,text='ARC chỉ dùng dạng giữ nút; không có lệnh quãng đường ARC.').pack(side='left',padx=8)
        tel=ttk.LabelFrame(t1,text='Telemetry: count / RPM / PWM',padding=8);tel.pack(fill='x',pady=7)
        for j,h in enumerate(('Bánh','Encoder count','RPM đã chuẩn hóa','PWM %')):ttk.Label(tel,text=h).grid(row=0,column=j,padx=16)
        for i,w in enumerate(WHEELS):
            ttk.Label(tel,text=w).grid(row=i+1,column=0)
            for j in range(3):ttk.Label(tel,textvariable=self.telemetry[i+j*4],width=17).grid(row=i+1,column=j+1)
        ttk.Label(t2,text='INV: -1 đảo motor, +1 giữ nguyên. EINV: -1 đảo dấu encoder. Không nhầm hai loại này!').pack(anchor='w')
        invframe=ttk.LabelFrame(t2,text='Đảo chiều từng bánh (chỉ đổi khi xe đã dừng)',padding=8);invframe.pack(fill='x',pady=8)
        for i,w in enumerate(WHEELS):
            ttk.Label(invframe,text=w).grid(row=i,column=0,padx=10)
            ttk.Label(invframe,text='Motor').grid(row=i,column=1)
            ttk.Combobox(invframe,textvariable=self.inv[i],values=(-1,1),width=5,state='readonly').grid(row=i,column=2)
            ttk.Label(invframe,text='Encoder').grid(row=i,column=3,padx=(24,2))
            ttk.Combobox(invframe,textvariable=self.einv[i],values=(-1,1),width=5,state='readonly').grid(row=i,column=4)
        ttk.Button(invframe,text='Áp dụng INV/EINV',command=self.apply_inv).grid(row=5,column=0,columnspan=5,pady=8)
        pat=ttk.LabelFrame(t2,text='Preset dấu bánh theo mỗi động tác (-1, 0, +1). Motor INV áp dụng sau preset.',padding=8);pat.pack(fill='x',pady=8)
        ttk.Label(pat,text='Chuyển động').grid(row=0,column=0)
        for j,w in enumerate(WHEELS):ttk.Label(pat,text=w).grid(row=0,column=j+1,padx=15)
        for i,m in enumerate(MODES):
            ttk.Label(pat,text=m).grid(row=i+1,column=0,sticky='w')
            for j in range(4):ttk.Combobox(pat,textvariable=self.patterns[i][j],values=(-1,0,1),width=5,state='readonly').grid(row=i+1,column=j+1,padx=5,pady=3)
        ttk.Button(pat,text='Áp dụng tất cả preset',command=self.apply_patterns).grid(row=9,column=0,columnspan=5,pady=9)
        ttk.Label(t2,text='Lưu preset vào NVS chỉ sau khi thử thực tế. DEFAULT chỉ đưa về bộ dấu mặc định trong RAM.').pack(anchor='w')
        btns=ttk.Frame(t2);btns.pack(fill='x',pady=8)
        ttk.Button(btns,text='Đọc cấu hình ESP32',command=lambda:self.send('STATUS')).pack(side='left',padx=4)
        ttk.Button(btns,text='LƯU VÀO ESP32',command=lambda:self.send('SAVE')).pack(side='left',padx=4)
        ttk.Button(btns,text='RESET PRESET',command=lambda:self.send('DEFAULT')).pack(side='left',padx=4)
        for i,(key,title) in enumerate([('CPR','Count / 1 vòng bánh'),('DIA','Đường kính bánh mm'),('WB','Wheelbase mm'),('TW','Track width mm'),('SF','Hệ số đi ngang'),('TF','Hệ số quay')]):
            ttk.Label(t3,text=title).grid(row=i,column=0,sticky='w',pady=9)
            ttk.Entry(t3,textvariable=self.geo[key],width=15).grid(row=i,column=1,padx=10)
            ttk.Button(t3,text='Áp dụng',command=lambda k=key:self.send('SET,'+k+','+self.geo[k].get())).grid(row=i,column=2)
        ttk.Label(t3,text='CPR 1320 chỉ là lý thuyết. Đo một vòng bánh. Giá trị WB/TW=200 chỉ là giả định.').grid(row=7,column=0,columnspan=3,sticky='w',pady=12)
        ttk.Button(t3,text='ZERO ENCODER',command=lambda:self.send('ZERO')).grid(row=8,column=0,pady=8)
        ttk.Button(t3,text='Lưu cấu hình',command=lambda:self.send('SAVE')).grid(row=8,column=1)
        ttk.Label(t3,text='BRAKE,1 thử phanh điện chưa xác minh: KHÔNG bật mặc định. Xem README để kiểm tra driver.').grid(row=9,column=0,columnspan=3,sticky='w')
        logs=ttk.LabelFrame(main,text='Nhật ký UART (giới hạn 300 dòng)',padding=5);logs.pack(fill='both',expand=False,pady=7)
        self.log=tk.Text(logs,height=8);self.log.pack(fill='both')

    def logline(self,line):
        self.log.insert('end',line+'\n');self.log.see('end')
        if int(self.log.index('end-1c').split('.')[0])>300:self.log.delete('1.0','101.0')
    def refresh(self):
        vals=[p.device for p in list_ports.comports()];self.combo['values']=vals
        if vals and self.port.get() not in vals:self.port.set(vals[0])
    def toggle(self):
        if self.ser:self.disconnect();return
        try:
            self.ser=serial.Serial(self.port.get(),230400,timeout=.05,write_timeout=.2)
            self.running=True
            threading.Thread(target=self.reader,daemon=True).start()
            self.state.set('Đã kết nối '+self.port.get());self.send('STATUS')
        except Exception as e:self.ser=None;messagebox.showerror('COM',str(e))
    def disconnect(self):
        self.stop();self.running=False
        if self.ser:
            try:self.ser.close()
            except Exception:pass
        self.ser=None;self.state.set('Chưa kết nối')
    def reader(self):
        while self.running:
            try:
                s=self.ser.readline()
                if s:self.rx.put(s.decode('utf-8',errors='replace').strip())
            except Exception as e:self.rx.put('ERR,COM,'+str(e));break
    def send(self,text):
        if self.ser:
            try:self.ser.write((text+'\n').encode('ascii'));return True
            except Exception as e:self.logline('TX ERROR: '+str(e))
        return False
    def stop(self):self.held=None;self.send('STOP')
    def press(self,mode):
        self.send('SPD,'+str(self.speed.get()))
        if self.send('MAN,'+mode):self.held=mode;self.last_ping=0
    def press_wheel(self,i,d):
        self.send('SPD,'+str(self.speed.get()))
        if self.send(f'WHEEL,{i},{d}'):self.held=f'WHEEL{i}';self.last_ping=0
    def release(self):
        if self.held:self.stop()
    def execute(self):
        if self.held:self.stop()
        try:
            x=float(self.amount.get())
            if not 0<x<10000:raise ValueError()
        except ValueError:messagebox.showerror('Giá trị','Nhập số dương nhỏ hơn 10000');return
        if self.mode.get() in ('ARCL','ARCR'):messagebox.showwarning('ARC','Chỉ thử ARC ở nút nhấn giữ.');return
        self.send('SPD,'+str(self.speed.get()));self.send(f'GO,{self.mode.get()},{x:g}')
    def apply_inv(self):
        self.stop();self.send('INV,'+','.join(str(v.get()) for v in self.inv))
        self.send('EINV,'+','.join(str(v.get()) for v in self.einv))
    def apply_patterns(self):
        self.stop()
        for name,row in zip(MODES,self.patterns):self.send('PAT,'+name+','+','.join(str(v.get()) for v in row))
    def parse(self,s):
        parts=s.split(',')
        if parts[0]=='TEL' and len(parts)>=14:
            for i in range(4):
                self.telemetry[i].set(parts[i+1]);self.telemetry[i+4].set(parts[i+5]);self.telemetry[i+8].set(parts[i+9])
            return
        if parts[0]=='INV' and len(parts)==5:
            for i in range(4):self.inv[i].set(int(parts[i+1]))
        if parts[0]=='EINV' and len(parts)==5:
            for i in range(4):self.einv[i].set(int(parts[i+1]))
        if parts[0]=='PAT' and len(parts)==6 and parts[1] in MODES:
            idx=MODES.index(parts[1]);
            for i in range(4):self.patterns[idx][i].set(int(parts[i+2]))
        if parts[0]=='CFG':
            try:
                d=dict(zip(parts[1::2],parts[2::2]))
                for k in self.geo:
                    if k in d:self.geo[k].set(d[k])
                if 'SPEED' in d:self.speed.set(int(d['SPEED']))
                if 'MIN' in d:self.minp.set(int(d['MIN']))
            except Exception:pass
        self.logline('RX '+s)
    def tick(self):
        for _ in range(60):
            try:self.parse(self.rx.get_nowait())
            except queue.Empty:break
        if self.held and time.monotonic()-self.last_ping>.12:
            self.send('PING');self.last_ping=time.monotonic()
        self.root.after(60,self.tick)
    def close(self):self.disconnect();self.root.destroy()
if __name__=='__main__':
    root=tk.Tk();App(root);root.mainloop()
