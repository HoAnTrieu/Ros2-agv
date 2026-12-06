#!/usr/bin/env python3
"""
Robot ESP32 Live Serial Tester
Compatible with firmware: robot-esp32-1.0
Protocol baud: 230400

Controls:
  W / Up       : forward
  S / Down     : backward
  A / Left     : strafe left
  D / Right    : strafe right
  Q            : rotate left
  E            : rotate right
  Space        : emergency stop

Dependencies:
  pip install pyserial
Tkinter is included with the normal Windows Python installer.
"""

import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    raise SystemExit(
        "Missing pyserial.\n"
        "Install with:\n"
        "  py -m pip install pyserial"
    )


BAUD = 230400
SEND_HZ = 30.0
SEND_PERIOD_MS = int(1000 / SEND_HZ)

KEY_ACTIONS = {
    "w": "forward",
    "Up": "forward",
    "s": "backward",
    "Down": "backward",
    "a": "left",
    "Left": "left",
    "d": "right",
    "Right": "right",
    "q": "rot_left",
    "e": "rot_right",
}

MOTOR_NAMES = ["FL", "FR", "RL", "RR"]


class RobotTester(tk.Tk):
    def __init__(self):
        super().__init__()

        self.title("ESP32 Mecanum Robot - Live Serial Tester")
        self.geometry("1040x760")
        self.minsize(940, 680)

        self.ser = None
        self.serial_lock = threading.Lock()
        self.rx_queue = queue.Queue()
        self.reader_thread = None
        self.reader_running = False

        self.actions = set()
        self.motor_test = None  # (motor_id, value)

        self.last_drive_command = None
        self.last_motor_command = None

        self.connected = False

        self.port_var = tk.StringVar()
        self.connection_var = tk.StringVar(value="DISCONNECTED")
        self.status_var = tk.StringVar(value="Chưa kết nối ESP32")
        self.command_var = tk.StringVar(value="VEL,0,0,0")
        self.speed_var = tk.DoubleVar(value=35.0)

        self.motor_vars = [tk.StringVar(value="0") for _ in range(4)]
        self.imu_var = tk.StringVar(value="Roll 0.00°   Pitch 0.00°   Yaw 0.00°")
        self.accel_var = tk.StringVar(value="Accel: 0.000  0.000  0.000 g")
        self.gyro_var = tk.StringVar(value="Gyro: 0.000  0.000  0.000 °/s")
        self.flags_var = tk.StringVar(value="Flags: 0 = OK")
        self.fw_var = tk.StringVar(value="Firmware: ?")

        self._build_ui()
        self.refresh_ports()

        self.bind_all("<KeyPress>", self.on_key_press)
        self.bind_all("<KeyRelease>", self.on_key_release)

        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self.after(20, self.process_rx_queue)
        self.after(SEND_PERIOD_MS, self.control_tick)

    # =========================================================
    # UI
    # =========================================================

    def _build_ui(self):
        main = ttk.Frame(self, padding=10)
        main.pack(fill="both", expand=True)

        # ---------------- Connection ----------------
        conn = ttk.LabelFrame(main, text="Serial Connection", padding=10)
        conn.pack(fill="x")

        ttk.Label(conn, text="Port:").grid(row=0, column=0, sticky="w")

        self.port_combo = ttk.Combobox(
            conn,
            textvariable=self.port_var,
            state="readonly",
            width=28
        )
        self.port_combo.grid(row=0, column=1, padx=6, sticky="w")

        ttk.Button(
            conn,
            text="Refresh",
            command=self.refresh_ports
        ).grid(row=0, column=2, padx=4)

        self.connect_btn = ttk.Button(
            conn,
            text="Connect",
            command=self.toggle_connection
        )
        self.connect_btn.grid(row=0, column=3, padx=4)

        ttk.Label(conn, text=f"Baud: {BAUD}").grid(
            row=0, column=4, padx=(15, 4)
        )

        ttk.Label(
            conn,
            textvariable=self.connection_var
        ).grid(row=0, column=5, padx=12)

        ttk.Label(
            conn,
            textvariable=self.fw_var
        ).grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 0))

        ttk.Label(
            conn,
            textvariable=self.status_var
        ).grid(row=1, column=3, columnspan=3, sticky="w", pady=(8, 0))

        # ---------------- Speed ----------------
        speed_frame = ttk.LabelFrame(main, text="Speed / Output Limit", padding=10)
        speed_frame.pack(fill="x", pady=(10, 0))

        ttk.Label(speed_frame, text="ESP32 SPEED limit:").pack(side="left")

        self.speed_scale = ttk.Scale(
            speed_frame,
            from_=10,
            to=100,
            variable=self.speed_var,
            orient="horizontal",
            command=self.on_speed_change
        )
        self.speed_scale.pack(side="left", fill="x", expand=True, padx=10)

        self.speed_label = ttk.Label(speed_frame, text="35%")
        self.speed_label.pack(side="left", padx=8)

        ttk.Label(
            speed_frame,
            text="(Không SAVE nên reboot ESP32 sẽ về cấu hình đã lưu)"
        ).pack(side="left", padx=10)

        # ---------------- Body ----------------
        body = ttk.Frame(main)
        body.pack(fill="both", expand=True, pady=(10, 0))
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        right = ttk.Frame(body)
        right.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        # ---------------- Drive ----------------
        drive = ttk.LabelFrame(left, text="Live Drive", padding=12)
        drive.pack(fill="x")

        ttk.Label(
            drive,
            text="Giữ phím/nút để chạy. Thả ra = STOP.\n"
                 "WASD / Arrow = di chuyển, Q/E = xoay, SPACE = Emergency Stop.",
            justify="center"
        ).grid(row=0, column=0, columnspan=3, pady=(0, 10))

        self.make_hold_button(drive, "↺ Q\nRotate Left", "rot_left", 1, 0)
        self.make_hold_button(drive, "↑ W\nForward", "forward", 1, 1)
        self.make_hold_button(drive, "E ↻\nRotate Right", "rot_right", 1, 2)

        self.make_hold_button(drive, "← A\nStrafe Left", "left", 2, 0)

        stop_btn = tk.Button(
            drive,
            text="STOP\nSPACE",
            width=14,
            height=4,
            font=("Segoe UI", 11, "bold"),
            command=self.emergency_stop
        )
        stop_btn.grid(row=2, column=1, padx=5, pady=5)

        self.make_hold_button(drive, "D →\nStrafe Right", "right", 2, 2)
        self.make_hold_button(drive, "↓ S\nBackward", "backward", 3, 1)

        ttk.Label(
            drive,
            textvariable=self.command_var,
            font=("Consolas", 11)
        ).grid(row=4, column=0, columnspan=3, pady=(10, 0))

        # ---------------- Wheel Test ----------------
        wheels = ttk.LabelFrame(left, text="Test từng bánh", padding=10)
        wheels.pack(fill="x", pady=(10, 0))

        ttk.Label(
            wheels,
            text="Giữ +/- để quay riêng bánh. Thả chuột = STOP."
        ).grid(row=0, column=0, columnspan=4, pady=(0, 8))

        for i, name in enumerate(MOTOR_NAMES):
            box = ttk.LabelFrame(wheels, text=name, padding=5)
            box.grid(row=1, column=i, padx=4, sticky="nsew")

            bplus = tk.Button(box, text="+", width=5, height=2)
            bplus.pack(pady=2)
            bplus.bind(
                "<ButtonPress-1>",
                lambda e, mid=i: self.start_motor_test(mid, +1.0)
            )
            bplus.bind("<ButtonRelease-1>", self.stop_motor_test)

            bminus = tk.Button(box, text="-", width=5, height=2)
            bminus.pack(pady=2)
            bminus.bind(
                "<ButtonPress-1>",
                lambda e, mid=i: self.start_motor_test(mid, -1.0)
            )
            bminus.bind("<ButtonRelease-1>", self.stop_motor_test)

        # ---------------- Utilities ----------------
        utils = ttk.LabelFrame(left, text="ESP32 Commands", padding=10)
        utils.pack(fill="x", pady=(10, 0))

        ttk.Button(utils, text="HELLO", command=lambda: self.send_line("HELLO")).pack(
            side="left", padx=3
        )
        ttk.Button(utils, text="STATUS", command=lambda: self.send_line("STATUS")).pack(
            side="left", padx=3
        )
        ttk.Button(utils, text="PING", command=lambda: self.send_line("PING")).pack(
            side="left", padx=3
        )
        ttk.Button(utils, text="ZERO YAW", command=lambda: self.send_line("ZEROYAW")).pack(
            side="left", padx=3
        )
        ttk.Button(utils, text="CAL IMU", command=self.calibrate_imu).pack(
            side="left", padx=3
        )

        # ---------------- Telemetry ----------------
        telemetry = ttk.LabelFrame(right, text="Telemetry", padding=10)
        telemetry.pack(fill="x")

        motor_grid = ttk.Frame(telemetry)
        motor_grid.pack(fill="x")

        for i, name in enumerate(MOTOR_NAMES):
            card = ttk.LabelFrame(motor_grid, text=name, padding=8)
            card.grid(row=0, column=i, padx=4, sticky="nsew")
            motor_grid.columnconfigure(i, weight=1)

            ttk.Label(
                card,
                textvariable=self.motor_vars[i],
                font=("Consolas", 16, "bold")
            ).pack()

            ttk.Label(card, text="PWM").pack()

        ttk.Separator(telemetry).pack(fill="x", pady=10)

        ttk.Label(
            telemetry,
            textvariable=self.imu_var,
            font=("Consolas", 11)
        ).pack(anchor="w", pady=2)

        ttk.Label(
            telemetry,
            textvariable=self.accel_var,
            font=("Consolas", 10)
        ).pack(anchor="w", pady=2)

        ttk.Label(
            telemetry,
            textvariable=self.gyro_var,
            font=("Consolas", 10)
        ).pack(anchor="w", pady=2)

        ttk.Label(
            telemetry,
            textvariable=self.flags_var,
            font=("Consolas", 10)
        ).pack(anchor="w", pady=(8, 2))

        # ---------------- Log ----------------
        log_frame = ttk.LabelFrame(right, text="Serial Log", padding=8)
        log_frame.pack(fill="both", expand=True, pady=(10, 0))

        self.log = tk.Text(
            log_frame,
            height=18,
            wrap="none",
            font=("Consolas", 9)
        )
        self.log.pack(side="left", fill="both", expand=True)

        scroll = ttk.Scrollbar(
            log_frame,
            orient="vertical",
            command=self.log.yview
        )
        scroll.pack(side="right", fill="y")
        self.log.configure(yscrollcommand=scroll.set)

        bottom = ttk.Frame(right)
        bottom.pack(fill="x", pady=(6, 0))

        ttk.Button(
            bottom,
            text="Clear Log",
            command=lambda: self.log.delete("1.0", "end")
        ).pack(side="right")

    def make_hold_button(self, parent, text, action, row, col):
        btn = tk.Button(
            parent,
            text=text,
            width=14,
            height=3,
            font=("Segoe UI", 10)
        )
        btn.grid(row=row, column=col, padx=5, pady=5)

        btn.bind(
            "<ButtonPress-1>",
            lambda e, a=action: self.press_action(a)
        )
        btn.bind(
            "<ButtonRelease-1>",
            lambda e, a=action: self.release_action(a)
        )

    # =========================================================
    # Serial
    # =========================================================

    def refresh_ports(self):
        ports = list(list_ports.comports())
        values = []

        for p in ports:
            desc = p.description or ""
            values.append(f"{p.device} | {desc}")

        self.port_combo["values"] = values

        if values:
            current = self.port_var.get()
            if current not in values:
                self.port_var.set(values[0])
        else:
            self.port_var.set("")

    def selected_port(self):
        value = self.port_var.get().strip()
        if not value:
            return None
        return value.split("|", 1)[0].strip()

    def toggle_connection(self):
        if self.connected:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.selected_port()

        if not port:
            messagebox.showerror("Serial", "Không tìm thấy COM port.")
            return

        try:
            self.ser = serial.Serial(
                port=port,
                baudrate=BAUD,
                timeout=0.08,
                write_timeout=0.2
            )

            # Many ESP32 USB-UART boards reset when port opens.
            time.sleep(0.35)
            self.ser.reset_input_buffer()

        except Exception as exc:
            self.ser = None
            messagebox.showerror("Serial", f"Không mở được {port}\n\n{exc}")
            return

        self.connected = True
        self.connection_var.set(f"CONNECTED: {port}")
        self.status_var.set("Đang giao tiếp với ESP32")
        self.connect_btn.configure(text="Disconnect")

        self.reader_running = True
        self.reader_thread = threading.Thread(
            target=self.serial_reader,
            daemon=True
        )
        self.reader_thread.start()

        self.append_log(f">>> CONNECT {port} @ {BAUD}")

        # Safe startup.
        self.send_line("STOP")
        self.send_line("TELEM,20")
        self.send_line(f"SPEED,{self.speed_var.get()/100.0:.3f}")
        self.send_line("HELLO")
        self.send_line("STATUS")

    def disconnect(self):
        self.actions.clear()
        self.motor_test = None

        if self.connected:
            try:
                self.send_line("STOP")
                time.sleep(0.03)
            except Exception:
                pass

        self.reader_running = False
        self.connected = False

        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass

        self.ser = None

        self.connection_var.set("DISCONNECTED")
        self.status_var.set("Đã ngắt kết nối")
        self.connect_btn.configure(text="Connect")
        self.command_var.set("VEL,0,0,0")

        self.append_log("<<< DISCONNECTED")

    def serial_reader(self):
        while self.reader_running:
            ser = self.ser
            if ser is None:
                break

            try:
                raw = ser.readline()

                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").strip()

                if line:
                    self.rx_queue.put(("line", line))

            except Exception as exc:
                self.rx_queue.put(("error", str(exc)))
                break

    def send_line(self, line, log_tx=True):
        if not self.connected or self.ser is None:
            return False

        payload = (line.strip() + "\n").encode("ascii", errors="ignore")

        try:
            with self.serial_lock:
                self.ser.write(payload)

            if log_tx:
                self.rx_queue.put(("tx", line.strip()))

            return True

        except Exception as exc:
            self.rx_queue.put(("error", str(exc)))
            return False

    # =========================================================
    # Control
    # =========================================================

    def press_action(self, action):
        self.motor_test = None
        self.actions.add(action)

    def release_action(self, action):
        self.actions.discard(action)

    def on_key_press(self, event):
        if event.keysym == "space":
            self.emergency_stop()
            return

        action = KEY_ACTIONS.get(event.keysym)

        if action is None:
            action = KEY_ACTIONS.get(event.keysym.lower())

        if action:
            self.press_action(action)

    def on_key_release(self, event):
        action = KEY_ACTIONS.get(event.keysym)

        if action is None:
            action = KEY_ACTIONS.get(event.keysym.lower())

        if action:
            self.release_action(action)

    def compute_velocity(self):
        vx = 0.0
        vy = 0.0
        wz = 0.0

        if "forward" in self.actions:
            vx += 1.0
        if "backward" in self.actions:
            vx -= 1.0

        if "right" in self.actions:
            vy += 1.0
        if "left" in self.actions:
            vy -= 1.0

        if "rot_right" in self.actions:
            wz += 1.0
        if "rot_left" in self.actions:
            wz -= 1.0

        vx = max(-1.0, min(1.0, vx))
        vy = max(-1.0, min(1.0, vy))
        wz = max(-1.0, min(1.0, wz))

        return vx, vy, wz

    def control_tick(self):
        try:
            if self.connected:
                if self.motor_test is not None:
                    motor_id, value = self.motor_test
                    cmd = f"MOTOR,{motor_id},{value:.3f}"

                    # Must stream because ESP32 watchdog is 300 ms.
                    self.send_line(cmd, log_tx=False)
                    self.command_var.set(cmd)
                    self.last_motor_command = cmd

                else:
                    vx, vy, wz = self.compute_velocity()

                    cmd = f"VEL,{vx:.3f},{vy:.3f},{wz:.3f}"

                    # Stream continuously at 30 Hz so the ESP32 watchdog
                    # proves the same behavior expected from Raspberry Pi.
                    self.send_line(cmd, log_tx=False)
                    self.command_var.set(cmd)
                    self.last_drive_command = cmd

        finally:
            self.after(SEND_PERIOD_MS, self.control_tick)

    def emergency_stop(self):
        self.actions.clear()
        self.motor_test = None
        self.command_var.set("STOP")
        self.send_line("STOP")

    def start_motor_test(self, motor_id, value):
        self.actions.clear()
        self.motor_test = (motor_id, value)

    def stop_motor_test(self, _event=None):
        self.motor_test = None
        self.send_line("STOP")

    def on_speed_change(self, _value=None):
        percent = int(round(self.speed_var.get()))
        self.speed_label.configure(text=f"{percent}%")

        # Avoid sending dozens of SPEED commands while disconnected.
        if self.connected:
            self.send_line(
                f"SPEED,{self.speed_var.get()/100.0:.3f}",
                log_tx=False
            )

    def calibrate_imu(self):
        self.emergency_stop()

        if messagebox.askokcancel(
            "CAL IMU",
            "Đặt robot đứng yên hoàn toàn rồi bấm OK.\n"
            "Trong lúc cân chỉnh gyro không được rung hoặc di chuyển robot."
        ):
            self.send_line("CALIMU")

    # =========================================================
    # RX / Telemetry
    # =========================================================

    def process_rx_queue(self):
        while True:
            try:
                kind, data = self.rx_queue.get_nowait()
            except queue.Empty:
                break

            if kind == "line":
                self.handle_line(data)

            elif kind == "tx":
                self.append_log(f"> {data}")

            elif kind == "error":
                self.append_log(f"SERIAL ERROR: {data}")
                self.status_var.set("Serial error")
                self.after(10, self.disconnect)

        self.after(20, self.process_rx_queue)

    def handle_line(self, line):
        # High-rate TEL lines are parsed but not dumped into the log,
        # otherwise the text widget becomes the bottleneck.
        if line.startswith("TEL,"):
            self.parse_telemetry(line)
            return

        self.append_log(f"< {line}")

        if line.startswith("HELLO,"):
            parts = line.split(",")
            if len(parts) >= 2:
                self.fw_var.set(f"Firmware: {parts[1]}")

        elif line.startswith("READY,"):
            parts = line.split(",")
            if len(parts) >= 2:
                self.fw_var.set(f"Firmware: {parts[1]}")
            self.status_var.set("ESP32 READY")

        elif line.startswith("STATUS,"):
            self.status_var.set(line)

        elif line.startswith("FATAL,"):
            self.status_var.set(line)

        elif line.startswith("ERR,"):
            self.status_var.set(line)

    def parse_telemetry(self, line):
        # TEL,ms,flags,fl,fr,rl,rr,ax,ay,az,gx,gy,gz,roll,pitch,yaw
        p = line.split(",")

        if len(p) != 16:
            return

        try:
            flags = int(p[2])

            motor = [int(p[3]), int(p[4]), int(p[5]), int(p[6])]

            ax = float(p[7])
            ay = float(p[8])
            az = float(p[9])

            gx = float(p[10])
            gy = float(p[11])
            gz = float(p[12])

            roll = float(p[13])
            pitch = float(p[14])
            yaw = float(p[15])

        except ValueError:
            return

        for i in range(4):
            self.motor_vars[i].set(str(motor[i]))

        self.imu_var.set(
            f"Roll {roll:7.2f}°   Pitch {pitch:7.2f}°   Yaw {yaw:7.2f}°"
        )

        self.accel_var.set(
            f"Accel: {ax:7.3f}  {ay:7.3f}  {az:7.3f} g"
        )

        self.gyro_var.set(
            f"Gyro: {gx:7.3f}  {gy:7.3f}  {gz:7.3f} °/s"
        )

        self.flags_var.set(
            f"Flags: {flags} = {self.decode_flags(flags)}"
        )

    @staticmethod
    def decode_flags(flags):
        if flags == 0:
            return "OK"

        names = []

        if flags & 0x01:
            names.append("IMU missing")
        if flags & 0x02:
            names.append("IMU read error")
        if flags & 0x04:
            names.append("command timeout")
        if flags & 0x08:
            names.append("RX overflow")

        unknown = flags & ~0x0F
        if unknown:
            names.append(f"unknown 0x{unknown:X}")

        return " | ".join(names)

    # =========================================================
    # Log / Close
    # =========================================================

    def append_log(self, text):
        timestamp = time.strftime("%H:%M:%S")
        self.log.insert("end", f"[{timestamp}] {text}\n")
        self.log.see("end")

        # Keep the GUI from becoming a historical archive of human suffering.
        try:
            line_count = int(self.log.index("end-1c").split(".")[0])
            if line_count > 700:
                self.log.delete("1.0", "200.0")
        except Exception:
            pass

    def on_close(self):
        try:
            self.emergency_stop()
            time.sleep(0.03)
        except Exception:
            pass

        self.reader_running = False

        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass

        self.destroy()


if __name__ == "__main__":
    app = RobotTester()
    app.mainloop()
