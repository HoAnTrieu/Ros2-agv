"""Tk calibration console for the ESP32 Mecanum endpoint.

The protocol helpers are deliberately importable and have no Tk side effects.
Run this file from the repository root or from this directory.
"""
import csv
import json
import queue
import socket
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial  # optional pyserial UART rescue channel
except ImportError:
    serial = None

try:
    from .calibration_core import (WHEEL_LABELS, normalize_sample, count_delta,
        counts_per_rev, empirical_forward_scale, empirical_strafe_scale,
        empirical_yaw_scale, stationary_noise_summary, build_profile, cpp_constants)
except ImportError:
    from calibration_core import (WHEEL_LABELS, normalize_sample, count_delta,
        counts_per_rev, empirical_forward_scale, empirical_strafe_scale,
        empirical_yaw_scale, stationary_noise_summary, build_profile, cpp_constants)


def crc8_maxim(data):
    crc = 0
    for byte in data.encode("ascii") if isinstance(data, str) else data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def encode_frame(body):
    raw = "@" + body
    return (raw + "*%02X\n" % crc8_maxim(raw)).encode("ascii")


def parse_frame(line):
    """Validate one complete frame and return (TYPE, key/value dict, raw)."""
    if isinstance(line, bytes):
        line = line.decode("ascii", "strict")
    line = line.rstrip("\r\n")
    if not line.startswith("@") or "*" not in line:
        raise ValueError("malformed frame")
    raw, supplied = line.rsplit("*", 1)
    if len(supplied) != 2:
        raise ValueError("bad CRC field")
    try:
        actual = int(supplied, 16)
    except ValueError:
        raise ValueError("bad CRC hex")
    if crc8_maxim(raw) != actual:
        raise ValueError("CRC mismatch")
    fields = raw[1:].split(",")
    if not fields or not fields[0]:
        raise ValueError("missing frame type")
    values = {}
    for field in fields[1:]:
        if "=" not in field:
            raise ValueError("malformed field")
        key, value = field.split("=", 1)
        values[key] = value
    return fields[0], values, line


def normalize_gui_sample(frame):
    """Convert a validated TEL/RAW mapping to calibration_core's sample."""
    kind, values, raw = frame if isinstance(frame, tuple) else parse_frame(frame)
    if kind not in ("TEL", "RAW"):
        raise ValueError("not telemetry")
    def number(key):
        try:
            return int(values[key])
        except (KeyError, ValueError):
            raise ValueError("telemetry missing numeric " + key)
    sample = {"esp_timestamp": number("ts"),
              "FL": number("fl"), "FR": number("fr"),
              "RR": number("rr"), "RL": number("rl")}
    return normalize_sample(sample), raw


def build_export_profile(samples, entered, fitted, runs=None, warnings=None):
    measured = {"sample_count": len(samples), "runs": runs or []}
    return build_profile(measured=measured, entered=entered, fitted=fitted,
                         raw_samples=samples, warnings=warnings or [],
                         firmware="robot_4wheel_calibration_tcp")


class Transport:
    def __init__(self, on_frame, on_event):
        self.on_frame, self.on_event = on_frame, on_event
        self.sock = self.conn = self.ser = None
        self.stop = threading.Event()
        self.tx = self.rx = self.crc_errors = self.parse_errors = 0

    def start_server(self, host, port):
        self.stop.clear()
        threading.Thread(target=self._server, args=(host, int(port)), daemon=True).start()

    def _server(self, host, port):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind((host, port)); self.sock.listen(1); self.sock.settimeout(1)
            self.on_event("TCP listening on %s:%d" % (host, port))
            while not self.stop.is_set():
                try: conn, addr = self.sock.accept()
                except socket.timeout: continue
                if self.conn: self.conn.close()
                self.conn = conn; self.conn.settimeout(1)
                self.on_event("TCP connected: %s" % (addr[0],)); self._read(conn)
                self.conn = None; self.on_event("TCP disconnected")
        except OSError as exc:
            self.on_event("TCP error: %s" % exc)

    def _read(self, stream):
        pending = b""
        while not self.stop.is_set() and stream is self.conn:
            try: chunk = stream.recv(4096)
            except socket.timeout: continue
            except OSError: break
            if not chunk: break
            pending += chunk
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                if not line: continue
                self.rx += 1
                try: self.on_frame(parse_frame(line + b"\n"))
                except ValueError as exc:
                    self.parse_errors += 1
                    if "CRC" in str(exc): self.crc_errors += 1
                    self.on_event("Rejected frame: %s" % exc)

    def send(self, body):
        data = encode_frame(body)
        try:
            if self.conn:
                self.conn.sendall(data); self.tx += 1; return True
            elif self.ser:
                if self.ser.write(data) != len(data): raise OSError('short UART write')
                self.tx += 1; return True
        except (OSError, serial.SerialException if serial else OSError) as exc:
            self.on_event("TX error: %s" % exc)
        return False

    def open_uart(self, device):
        if serial is None: raise RuntimeError("pyserial is not installed")
        self.ser = serial.Serial(device, 115200, timeout=1)
        threading.Thread(target=self._uart_read, daemon=True).start()
        self.on_event("UART connected: %s" % device)

    def _uart_read(self):
        while self.ser and not self.stop.is_set():
            try: line = self.ser.readline()
            except Exception as exc:
                self.on_event("UART loss: %s" % exc); break
            if not line: continue
            self.rx += 1
            try: self.on_frame(parse_frame(line))
            except ValueError as exc:
                self.parse_errors += 1
                if "CRC" in str(exc): self.crc_errors += 1
                self.on_event("Rejected frame: %s" % exc)

    def close(self):
        self.stop.set()
        for obj in (self.conn, self.sock, self.ser):
            try:
                if obj: obj.close()
            except OSError: pass
        self.conn = self.sock = self.ser = None


class App:
    def __init__(self, root):
        self.root = root; root.title("Mecanum Calibration Console")
        self.transport = Transport(self.receive, self.log)
        self.events = queue.Queue(); self.samples = []; self.raw = []; self.run_samples = []
        self.last_ts = None; self.armed = False; self.seq = 0; self.run_mode = tk.StringVar(value="stationary")
        self.vars = {k: tk.StringVar(value=v) for k, v in {
            "listen_ip":"0.0.0.0", "port":"5000", "uart":"", "diameter":"100", "wheelbase":"200", "track":"150",
            "turns":"1", "distance":"1000", "angle":"1.5708", "status":"TCP: stopped | UART: off",
            "latest":"No valid telemetry", "counters":"CRC 0  Parse 0  TX 0  RX 0", "result":""}.items()}
        self._layout(); self._pump()

    def _layout(self):
        top = ttk.Frame(self.root); top.pack(fill="x", padx=6, pady=4)
        ttk.Label(top, text="Listen IP").pack(side="left")
        ttk.Entry(top, textvariable=self.vars["listen_ip"], width=16).pack(side="left")
        ttk.Label(top, text=" Port").pack(side="left"); ttk.Entry(top, textvariable=self.vars["port"], width=6).pack(side="left")
        ttk.Button(top, text="Start TCP", command=self.start_tcp).pack(side="left"); ttk.Button(top, text="STOP", command=lambda:self.command("STOP")).pack(side="left", padx=8)
        ttk.Label(top, textvariable=self.vars["status"]).pack(side="left")
        links = ttk.LabelFrame(self.root, text="UART fallback (115200)"); links.pack(fill="x", padx=6)
        ttk.Entry(links, textvariable=self.vars["uart"], width=18).pack(side="left"); ttk.Button(links, text="Open UART", command=self.open_uart).pack(side="left")
        ttk.Label(self.root, textvariable=self.vars["latest"]).pack(anchor="w", padx=8)
        ttk.Label(self.root, textvariable=self.vars["counters"]).pack(anchor="w", padx=8)
        nb = ttk.Notebook(self.root); nb.pack(fill="both", expand=True, padx=6, pady=4)
        controls = ttk.Frame(nb); nb.add(controls, text="Controls / workflow")
        mech = ttk.LabelFrame(controls, text="Mechanical inputs (entered, mm/rad)"); mech.pack(fill="x")
        labels = [("diameter","Diameter under load"),("wheelbase","Wheelbase"),("track","Track width"),("turns","Marked turns"),("distance","Measured distance"),("angle","Measured angle")]
        for i,(key,label) in enumerate(labels): ttk.Label(mech,text=label).grid(row=i//3*2,column=i%3*2,sticky="w"); ttk.Entry(mech,textvariable=self.vars[key],width=12).grid(row=i//3*2+1,column=i%3*2,sticky="w")
        safety = ttk.LabelFrame(controls, text="Safety and manual test"); safety.pack(fill="x", pady=4)
        ttk.Button(safety,text="ARM (confirm)",command=self.arm).pack(side="left"); ttk.Button(safety,text="DISARM",command=lambda:self.command("DISARM")).pack(side="left")
        ttk.Button(safety,text="SPEED 30%",command=lambda:self.command("SPEED,pct=30")).pack(side="left")
        for vector in ("FWD","BACK","LEFT","RIGHT","CW","CCW"):
            ttk.Button(safety,text=vector,command=lambda v=vector:self.manual(v)).pack(side="left")
        ttk.Label(controls,text="Test surface:").pack(anchor="w"); self.surface=tk.StringVar(value="lifted wheels")
        ttk.Radiobutton(controls,text="Lifted-wheel test",variable=self.surface,value="lifted wheels").pack(anchor="w"); ttk.Radiobutton(controls,text="Real table (physical cutoff confirmed)",variable=self.surface,value="real table").pack(anchor="w")
        workflow=ttk.LabelFrame(controls,text="Calibration workflow"); workflow.pack(fill="x",pady=4)
        ttk.OptionMenu(workflow,self.run_mode,"stationary","stationary","wheel CPR","forward scale","strafe scale","yaw scale").pack(side="left")
        for text,cmd in (("Prepare",self.prepare),("Zero",lambda:self.command("ZERO")),("Start capture",self.start_capture),("Stop",self.stop_capture),("Save result",self.save_result),("Reset",self.reset_run)):
            ttk.Button(workflow,text=text,command=cmd).pack(side="left")
        ttk.Label(controls,textvariable=self.vars["result"],wraplength=850).pack(anchor="w",pady=4)
        exports=ttk.Frame(nb); nb.add(exports,text="Exports / log")
        ttk.Button(exports,text="Export raw CSV",command=self.export_csv).pack(anchor="w"); ttk.Button(exports,text="Export JSON profile",command=self.export_json).pack(anchor="w"); ttk.Button(exports,text="Export C++ constants",command=self.export_cpp).pack(anchor="w")
        self.logbox=tk.Text(exports,height=18,width=110,state="disabled"); self.logbox.pack(fill="both",expand=True)

    def log(self,msg):
        if "TCP disconnected" in msg or "UART loss" in msg:
            self.armed = False
            self.run_samples = []
        self.events.put(msg)
    def _pump(self):
        while True:
            try: msg=self.events.get_nowait()
            except queue.Empty: break
            self.logbox_insert(msg)
        self.vars["counters"].set("CRC %d  Parse %d  TX %d  RX %d" % (self.transport.crc_errors,self.transport.parse_errors,self.transport.tx,self.transport.rx))
        self.root.after(100,self._pump)
    def logbox_insert(self,msg):
        self.logbox.configure(state="normal"); self.logbox.insert("end",time.strftime("%H:%M:%S ")+msg+"\n")
        lines=int(self.logbox.index("end-1c").split(".")[0]);
        if lines>500: self.logbox.delete("1.0","2.0")
        self.logbox.see("end"); self.logbox.configure(state="disabled")
    def start_tcp(self):
        try:
            host = self.vars["listen_ip"].get().strip()
            socket.inet_pton(socket.AF_INET, host)
            port = int(self.vars["port"].get())
            if not 1 <= port <= 65535: raise ValueError("port must be 1–65535")
            self.transport.start_server(host, port)
            self.vars["status"].set("TCP: starting | UART: off")
        except (OSError, ValueError) as exc:
            messagebox.showerror("TCP", "Invalid listen IP or port: %s" % exc)
    def open_uart(self):
        try: self.transport.open_uart(self.vars["uart"].get()); self.vars["status"].set("TCP: fallback | UART: connected")
        except Exception as exc: messagebox.showerror("UART",str(exc))
    def receive(self, frame):
        kind, values, raw=frame
        if kind in ("TEL","RAW"):
            try:
                sample, raw=normalize_gui_sample(frame)
                if self.last_ts is not None and sample["esp_timestamp"] <= self.last_ts: return
                self.last_ts=sample["esp_timestamp"]; self.samples.append(sample); self.raw.append(raw)
                if self.run_samples is not None: self.run_samples.append(sample)
                self.vars["latest"].set("TEL ts=%s | FL %s FR %s RR %s RL %s | GPIO %s/%s %s/%s %s/%s %s/%s" % (values.get("ts"),values.get("fl"),values.get("fr"),values.get("rr"),values.get("rl"),values.get("fla","-"),values.get("flb","-"),values.get("fra","-"),values.get("frb","-"),values.get("rra","-"),values.get("rrb","-"),values.get("rla","-"),values.get("rlb","-")))
            except ValueError as exc: self.log(str(exc))
        elif kind=="EVENT" and values.get("event") in ("WATCHDOG","REJECT"): self.armed=False; self.log("Safety event: "+values.get("event"))
    def command(self, body): self.seq+=1; self.transport.send(body+",seq="+str(self.seq))
    def arm(self):
        if not messagebox.askyesno("ARM confirmation","Confirm %s and physical cutoff available?" % self.surface.get()): return
        self.command("ARM"); self.armed=True
    def manual(self,v):
        if not self.armed: messagebox.showwarning("Not armed","ARM explicitly before manual motion"); return
        if messagebox.askyesno("Motion confirmation","Send %s on %s?"%(v,self.surface.get())): self.command("MAN,vector="+v)
    def prepare(self): self.run_samples=[]; self.vars["result"].set("Prepared %s; check labels and safety."%self.run_mode.get()); self.command("STATUS")
    def start_capture(self): self.run_samples=[]; self.vars["result"].set("Capturing valid frames only (%s)."%self.run_mode.get())
    def stop_capture(self):
        self.command("STOP");
        try: self.calculate()
        except Exception as exc: self.vars["result"].set("Validation error: "+str(exc))
    def save_result(self):
        try:
            result = self.calculate()
            self.log("Saved %s result: %s" % (self.run_mode.get(), json.dumps(result, sort_keys=True)))
        except Exception as exc:
            self.vars["result"].set("Validation error: "+str(exc))
    def reset_run(self): self.run_samples=[]; self.vars["result"].set("")
    def calculate(self):
        if len(self.run_samples)<2: raise ValueError("at least two valid samples required")
        a,b=self.run_samples[0],self.run_samples[-1]; delta=count_delta(a,b); mode=self.run_mode.get()
        if mode=="stationary": result=stationary_noise_summary(self.run_samples)
        elif mode=="wheel CPR": result=counts_per_rev(delta,float(self.vars["turns"].get()))
        elif mode=="forward scale": result=empirical_forward_scale(delta,float(self.vars["distance"].get()),float(self.vars["turns"].get()))
        elif mode=="strafe scale": result=empirical_strafe_scale(delta,float(self.vars["distance"].get()),float(self.vars["turns"].get()))
        else: result=empirical_yaw_scale(delta,float(self.vars["angle"].get()),float(self.vars["wheelbase"].get()),float(self.vars["track"].get()),float(self.vars["turns"].get()))
        self.vars["result"].set(json.dumps(result,sort_keys=True)); return result
    def entered(self): return {"diameter_mm":float(self.vars["diameter"].get()),"wheelbase_mm":float(self.vars["wheelbase"].get()),"track_width_mm":float(self.vars["track"].get())}
    def profile(self):
        fitted={}
        for mode,key in (("forward scale","forward_scale"),("strafe scale","strafe_scale"),("yaw scale","yaw_scale")):
            if self.run_mode.get()==mode:
                try: fitted[key]=self.calculate()
                except Exception: pass
        return build_export_profile(self.samples,self.entered(),fitted,[{"mode":self.run_mode.get(),"sample_count":len(self.run_samples)}])
    def export_csv(self):
        path=filedialog.asksaveasfilename(defaultextension=".csv")
        if path:
            with open(path,"w",newline="") as f:
                w=csv.DictWriter(f,fieldnames=["esp_timestamp",*WHEEL_LABELS]); w.writeheader(); w.writerows(self.samples)
    def export_json(self):
        path=filedialog.asksaveasfilename(defaultextension=".json")
        if path:
            with open(path,"w") as f: json.dump(self.profile(),f,indent=2)
    def export_cpp(self):
        path=filedialog.asksaveasfilename(defaultextension=".hpp")
        if path:
            with open(path,"w") as f: f.write(cpp_constants(self.profile())+"\n")


if __name__ == "__main__":
    root=tk.Tk(); App(root); root.mainloop()
