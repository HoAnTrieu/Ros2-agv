import tkinter as tk
from tkinter import ttk, messagebox
import threading
import queue
import time

import serial
from serial.tools import list_ports


class RobotGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("ROBOT 4-WHEEL Bluetooth Controller")
        self.root.geometry("980x720")
        self.root.minsize(900, 650)

        self.ser = None
        self.rx_queue = queue.Queue()
        self.reader_thread = None
        self.reader_running = False

        self.speed_var = tk.IntVar(value=60)
        self.distance_var = tk.StringVar(value="1000")
        self.angle_var = tk.StringVar(value="45")
        self.port_var = tk.StringVar()

        self.telemetry_vars = {}
        for name in ("FL_COUNT", "FR_COUNT", "RL_COUNT", "RR_COUNT",
                     "FL_RPM", "FR_RPM", "RL_RPM", "RR_RPM"):
            self.telemetry_vars[name] = tk.StringVar(value="0")

        self.status_var = tk.StringVar(value="Chưa kết nối")
        self.motion_var = tk.StringVar(value="IDLE")

        self.build_ui()
        self.refresh_ports()
        self.root.after(50, self.process_rx_queue)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def build_ui(self):
        main = ttk.Frame(self.root, padding=12)
        main.pack(fill="both", expand=True)

        # Connection
        conn = ttk.LabelFrame(main, text="Bluetooth / COM", padding=10)
        conn.pack(fill="x")

        ttk.Label(conn, text="COM Port:").pack(side="left")
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var, width=18, state="readonly")
        self.port_combo.pack(side="left", padx=6)

        ttk.Button(conn, text="Refresh", command=self.refresh_ports).pack(side="left", padx=3)
        self.connect_btn = ttk.Button(conn, text="Connect", command=self.toggle_connection)
        self.connect_btn.pack(side="left", padx=3)

        ttk.Label(conn, textvariable=self.status_var).pack(side="left", padx=16)

        # Speed
        speed_box = ttk.LabelFrame(main, text="Tốc độ bánh", padding=10)
        speed_box.pack(fill="x", pady=(10, 0))

        ttk.Scale(
            speed_box,
            from_=20,
            to=100,
            orient="horizontal",
            variable=self.speed_var,
            command=self.on_speed_move
        ).pack(side="left", fill="x", expand=True)

        self.speed_label = ttk.Label(speed_box, text="60 %", width=8)
        self.speed_label.pack(side="left", padx=8)

        ttk.Button(speed_box, text="Gửi tốc độ", command=self.send_speed).pack(side="left")

        # Manual
        manual = ttk.LabelFrame(main, text="Điều khiển realtime - giữ nút để chạy", padding=10)
        manual.pack(fill="x", pady=(10, 0))

        grid = ttk.Frame(manual)
        grid.pack()

        self.make_hold_button(grid, "↖ CCW", "CCW", 0, 0)
        self.make_hold_button(grid, "↑ Tiến", "FWD", 0, 1)
        self.make_hold_button(grid, "↗ CW", "CW", 0, 2)

        self.make_hold_button(grid, "← Trái", "LEFT", 1, 0)

        stop_btn = tk.Button(
            grid, text="STOP", width=14, height=3,
            bg="#b00020", fg="white",
            font=("Segoe UI", 12, "bold"),
            command=self.stop
        )
        stop_btn.grid(row=1, column=1, padx=6, pady=6)

        self.make_hold_button(grid, "Phải →", "RIGHT", 1, 2)
        self.make_hold_button(grid, "", None, 2, 0)
        self.make_hold_button(grid, "↓ Lùi", "BACK", 2, 1)
        self.make_hold_button(grid, "", None, 2, 2)

        # Precise move
        precise = ttk.LabelFrame(main, text="Di chuyển theo encoder", padding=10)
        precise.pack(fill="x", pady=(10, 0))

        row1 = ttk.Frame(precise)
        row1.pack(fill="x", pady=4)

        ttk.Label(row1, text="Khoảng cách (mm):").pack(side="left")
        ttk.Entry(row1, textvariable=self.distance_var, width=12).pack(side="left", padx=5)

        ttk.Button(row1, text="Tiến", command=lambda: self.send_move("FWD")).pack(side="left", padx=3)
        ttk.Button(row1, text="Lùi", command=lambda: self.send_move("BACK")).pack(side="left", padx=3)
        ttk.Button(row1, text="Trái", command=lambda: self.send_move("LEFT")).pack(side="left", padx=3)
        ttk.Button(row1, text="Phải", command=lambda: self.send_move("RIGHT")).pack(side="left", padx=3)

        row2 = ttk.Frame(precise)
        row2.pack(fill="x", pady=4)

        ttk.Label(row2, text="Góc (độ):").pack(side="left")
        ttk.Entry(row2, textvariable=self.angle_var, width=12).pack(side="left", padx=5)

        ttk.Button(row2, text="↺ Quay trái", command=lambda: self.send_turn("CCW")).pack(side="left", padx=3)
        ttk.Button(row2, text="↻ Quay phải", command=lambda: self.send_turn("CW")).pack(side="left", padx=3)

        ttk.Button(row2, text="Zero encoder", command=lambda: self.send_line("ZERO")).pack(side="left", padx=15)
        ttk.Button(row2, text="Status", command=lambda: self.send_line("STATUS")).pack(side="left", padx=3)

        # Telemetry
        tel = ttk.LabelFrame(main, text="Telemetry encoder", padding=10)
        tel.pack(fill="x", pady=(10, 0))

        headers = ("Bánh", "Count", "RPM")
        for c, h in enumerate(headers):
            ttk.Label(tel, text=h, font=("Segoe UI", 10, "bold")).grid(row=0, column=c, padx=14, pady=3)

        wheels = ("FL", "FR", "RL", "RR")
        for r, wheel in enumerate(wheels, start=1):
            ttk.Label(tel, text=wheel).grid(row=r, column=0, padx=14)
            ttk.Label(tel, textvariable=self.telemetry_vars[f"{wheel}_COUNT"], width=14).grid(row=r, column=1)
            ttk.Label(tel, textvariable=self.telemetry_vars[f"{wheel}_RPM"], width=14).grid(row=r, column=2)

        ttk.Label(tel, text="Motion:", font=("Segoe UI", 10, "bold")).grid(row=1, column=3, padx=(35, 5))
        ttk.Label(tel, textvariable=self.motion_var, width=16).grid(row=1, column=4)

        # Log
        log_box = ttk.LabelFrame(main, text="Log", padding=8)
        log_box.pack(fill="both", expand=True, pady=(10, 0))

        self.log = tk.Text(log_box, height=10, wrap="word")
        self.log.pack(side="left", fill="both", expand=True)

        scroll = ttk.Scrollbar(log_box, command=self.log.yview)
        scroll.pack(side="right", fill="y")
        self.log.configure(yscrollcommand=scroll.set)

    def make_hold_button(self, parent, text, command, row, col):
        if command is None:
            ttk.Label(parent, text="").grid(row=row, column=col, padx=6, pady=6)
            return

        btn = ttk.Button(parent, text=text, width=16)
        btn.grid(row=row, column=col, padx=6, pady=6, ipady=8)

        btn.bind("<ButtonPress-1>", lambda e, c=command: self.manual_start(c))
        btn.bind("<ButtonRelease-1>", lambda e: self.stop())

    def refresh_ports(self):
        ports = list(list_ports.comports())
        values = [p.device for p in ports]
        self.port_combo["values"] = values

        if values and self.port_var.get() not in values:
            self.port_var.set(values[0])

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Bluetooth", "Chưa chọn COM port.")
            return

        try:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
            time.sleep(0.3)

            self.reader_running = True
            self.reader_thread = threading.Thread(target=self.reader_loop, daemon=True)
            self.reader_thread.start()

            self.status_var.set(f"Đã kết nối {port}")
            self.connect_btn.configure(text="Disconnect")
            self.append_log(f"Connected: {port}")

            self.send_speed()
            self.send_line("STATUS")

        except Exception as exc:
            self.ser = None
            messagebox.showerror("Không kết nối được", str(exc))

    def disconnect(self):
        self.reader_running = False

        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass

        self.ser = None
        self.status_var.set("Chưa kết nối")
        self.connect_btn.configure(text="Connect")
        self.append_log("Disconnected")

    def reader_loop(self):
        while self.reader_running:
            try:
                if self.ser and self.ser.is_open:
                    raw = self.ser.readline()
                    if raw:
                        line = raw.decode("utf-8", errors="replace").strip()
                        if line:
                            self.rx_queue.put(line)
                else:
                    break
            except Exception as exc:
                self.rx_queue.put(f"__ERR__:{exc}")
                break

    def process_rx_queue(self):
        try:
            while True:
                line = self.rx_queue.get_nowait()

                if line.startswith("__ERR__:"):
                    self.append_log(line)
                    self.disconnect()
                    continue

                self.handle_line(line)

        except queue.Empty:
            pass

        self.root.after(50, self.process_rx_queue)

    def handle_line(self, line):
        if line.startswith("TEL,"):
            parts = line.split(",")

            if len(parts) >= 11:
                try:
                    counts = parts[1:5]
                    rpms = parts[5:9]
                    speed = parts[9]
                    motion = int(parts[10])

                    for i, wheel in enumerate(("FL", "FR", "RL", "RR")):
                        self.telemetry_vars[f"{wheel}_COUNT"].set(counts[i])
                        self.telemetry_vars[f"{wheel}_RPM"].set(rpms[i])

                    motion_names = {
                        0: "IDLE",
                        1: "DISTANCE",
                        2: "TURN",
                    }
                    self.motion_var.set(motion_names.get(motion, str(motion)))

                    self.speed_label.configure(text=f"{speed} %")

                except Exception:
                    pass
            return

        self.append_log("RX: " + line)

    def send_line(self, line):
        if not self.ser or not self.ser.is_open:
            self.status_var.set("Chưa kết nối")
            return False

        try:
            self.ser.write((line + "\n").encode("utf-8"))
            return True
        except Exception as exc:
            self.append_log(f"TX ERROR: {exc}")
            return False

    def manual_start(self, cmd):
        self.send_line(f"MAN,{cmd}")

    def stop(self):
        self.send_line("STOP")

    def on_speed_move(self, value):
        v = int(float(value))
        self.speed_label.configure(text=f"{v} %")

    def send_speed(self):
        v = int(self.speed_var.get())
        self.send_line(f"SPD,{v}")

    def send_move(self, direction):
        try:
            mm = float(self.distance_var.get())
            if mm <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Khoảng cách", "Nhập khoảng cách > 0 mm.")
            return

        self.send_speed()
        self.send_line(f"MOVE,{direction},{mm}")

    def send_turn(self, direction):
        try:
            deg = float(self.angle_var.get())
            if deg <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Góc", "Nhập góc > 0 độ.")
            return

        self.send_speed()
        self.send_line(f"TURN,{direction},{deg}")

    def append_log(self, text):
        self.log.insert("end", text + "\n")
        self.log.see("end")

    def on_close(self):
        try:
            self.stop()
        except Exception:
            pass

        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = RobotGUI(root)
    root.mainloop()
