"""Tkinter control panel for the four-wheel UART debug firmware."""
from __future__ import annotations

import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports

BAUDRATE = 230400
# Display/protocol labels only; firmware motor/vector logic is unchanged.
WHEELS = ("FL", "FR", "RR", "RL")
VECTORS = ("FWD", "BACK", "CCW", "CW", "RIGHT", "LEFT")
VECTOR_BUTTONS = (("FWD", "FWD"), ("BACK", "BACK"), ("CCW", "CCW"),
                  ("CW", "CW"), ("RIGHT", "RIGHT"), ("LEFT", "LEFT"))


def parse_telemetry(text: str) -> dict:
    """Parse TEL/RAW frames into a stable, smoke-testable dictionary."""
    result = {"tag": "", "speed": None, "command": None,
              "wheels": {w: {"count": None, "a": None, "b": None} for w in WHEELS}}
    parts = [p.strip() for p in text.strip().split(",")]
    if not parts or parts[0] not in ("TEL", "RAW"):
        return result
    result["tag"] = parts[0]
    for field in parts[1:]:
        if "=" not in field:
            continue
        key, value = field.split("=", 1)
        if key == "SPD":
            try:
                result["speed"] = int(value)
            except ValueError:
                pass
        elif key == "CMD":
            result["command"] = value
        else:
            for wheel in WHEELS:
                prefix = wheel + "_"
                channel = key[len(prefix):].lower() if key.startswith(prefix) else ""
                if channel in ("count", "a", "b"):
                    try:
                        result["wheels"][wheel][channel] = int(value)
                    except ValueError:
                        pass
    return result


class DebugGui:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title("MECANUM · Bàn điều khiển UART debug")
        root.geometry("1180x780")
        root.minsize(900, 620)
        root.configure(bg="#102334")
        self.serial = None
        self.serial_lock = threading.Lock()
        self.rx_queue = queue.Queue()
        self.reader_running = False
        self.reader_thread = None
        self.log_lines = []
        self.motor_widgets = []
        self.port = tk.StringVar()
        self.connection = tk.StringVar(value="Chưa kết nối")
        self.speed = tk.IntVar(value=30)
        self.safety_ack = tk.BooleanVar(value=False)
        self.log_filter = tk.StringVar()
        self.command_state = tk.StringVar(value="—")
        self.last_update = tk.StringVar(value="Cập nhật cuối: —")
        self.latest_telemetry = None
        self._telemetry_revision = 0
        self._rendered_telemetry_revision = -1
        self.show_telemetry_log = tk.BooleanVar(value=False)
        self._configure_style()
        self._build_ui()
        self.refresh_ports()
        root.after(60, self._process_queue)
        root.after(280, self._render_telemetry)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def _configure_style(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        style.configure("TFrame", background="#102334")
        style.configure("Panel.TFrame", background="#173148")
        style.configure("TLabel", background="#102334", foreground="#e7f0f5")
        style.configure("Panel.TLabel", background="#173148", foreground="#e7f0f5")
        style.configure("Header.TLabel", background="#102334", foreground="#f5c451", font=("Segoe UI", 18, "bold"))
        style.configure("Subheader.TLabel", background="#173148", foreground="#61d4b5", font=("Segoe UI", 10, "bold"))
        style.configure("TLabelframe", background="#173148", foreground="#f5c451")
        style.configure("TLabelframe.Label", background="#173148", foreground="#f5c451", font=("Segoe UI", 10, "bold"))
        style.configure("TButton", padding=(9, 6), background="#2c526b", foreground="#f5f8fa")
        style.map("TButton", background=[("active", "#39718b"), ("disabled", "#294050")], foreground=[("disabled", "#8296a2")])
        style.configure("Accent.TButton", background="#1f9d86", foreground="#ffffff", font=("Segoe UI", 10, "bold"))
        style.configure("Danger.TButton", background="#c84b3f", foreground="#ffffff", font=("Segoe UI", 14, "bold"), padding=(18, 12))
        style.map("Danger.TButton", background=[("active", "#ef6254")])
        style.configure("Treeview", background="#102334", fieldbackground="#102334", foreground="#e7f0f5", rowheight=28)
        style.configure("Treeview.Heading", background="#24465d", foreground="#f5c451", font=("Segoe UI", 10, "bold"))
        style.configure("TCheckbutton", background="#173148", foreground="#f5c451")

    def _build_ui(self):
        main = ttk.Frame(self.root, padding=14)
        main.pack(fill="both", expand=True)
        main.columnconfigure(0, weight=3); main.columnconfigure(1, weight=2); main.rowconfigure(2, weight=1)
        header = ttk.Frame(main); header.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 10)); header.columnconfigure(1, weight=1)
        ttk.Label(header, text="MECANUM · UART DEBUG", style="Header.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(header, text="ESP32 / UART0 · 230400 baud · line ending LF").grid(row=1, column=0, sticky="w")
        ttk.Button(header, text="STOP  ·  DỪNG NGAY", style="Danger.TButton", command=self.stop).grid(row=0, column=2, rowspan=2, sticky="e")

        connection = ttk.Frame(main, style="Panel.TFrame", padding=10); connection.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(0, 10))
        ttk.Label(connection, text="Cổng COM", style="Panel.TLabel").pack(side="left")
        self.port_combo = ttk.Combobox(connection, textvariable=self.port, width=14, state="readonly"); self.port_combo.pack(side="left", padx=7)
        ttk.Button(connection, text="Quét lại", command=self.refresh_ports).pack(side="left")
        self.connect_button = ttk.Button(connection, text="Kết nối", style="Accent.TButton", command=self.toggle_connection); self.connect_button.pack(side="left", padx=8)
        ttk.Label(connection, textvariable=self.connection, style="Panel.TLabel").pack(side="left")

        left = ttk.Frame(main); left.grid(row=2, column=0, sticky="nsew", padx=(0, 8)); left.columnconfigure(0, weight=1); left.rowconfigure(2, weight=1)
        setup = ttk.LabelFrame(left, text="Thiết lập và an toàn", padding=10); setup.grid(row=0, column=0, sticky="ew", pady=(0, 8)); setup.columnconfigure(1, weight=1)
        ttk.Label(setup, text="Tốc độ PWM (%)").grid(row=0, column=0, sticky="w")
        self.speed_scale = ttk.Scale(setup, from_=20, to=100, variable=self.speed, orient="horizontal"); self.speed_scale.grid(row=0, column=1, sticky="ew", padx=10)
        ttk.Label(setup, textvariable=self.speed, width=4).grid(row=0, column=2)
        self.speed_button = ttk.Button(setup, text="Gửi SPD", command=self.send_speed); self.speed_button.grid(row=0, column=3, padx=8)
        self.safety_check = ttk.Checkbutton(setup, text="Đã nâng bánh khỏi mặt đất và sẵn sàng ngắt nguồn motor", variable=self.safety_ack); self.safety_check.grid(row=1, column=0, columnspan=4, sticky="w", pady=(9, 0))
        ttk.Label(setup, text="MAN và WHEEL FWD/BACK chỉ gửi khi ô an toàn đã được tick.", foreground="#f5c451").grid(row=2, column=0, columnspan=4, sticky="w", pady=(5, 0))

        motion = ttk.LabelFrame(left, text="Điều khiển vector · click một lần để duy trì, bấm STOP để dừng", padding=10); motion.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        for index, (label, vector) in enumerate(VECTOR_BUTTONS):
            button = ttk.Button(motion, text=label, command=lambda value=vector: self.send_motor("MAN," + value)); button.grid(row=index // 3, column=index % 3, sticky="ew", padx=4, pady=4, ipady=7); motion.columnconfigure(index % 3, weight=1); self.motor_widgets.append(button)
        wheel_frame = ttk.LabelFrame(left, text="Điều khiển từng bánh", padding=10); wheel_frame.grid(row=2, column=0, sticky="nsew", pady=(0, 8))
        for col, heading in enumerate(("Bánh", "Tiến", "Lùi", "Dừng")): ttk.Label(wheel_frame, text=heading, style="Subheader.TLabel").grid(row=0, column=col, padx=10)
        for row, wheel in enumerate(WHEELS, start=1):
            ttk.Label(wheel_frame, text=wheel, style="Subheader.TLabel").grid(row=row, column=0, padx=10, sticky="w")
            for col, action in ((1, "FWD"), (2, "BACK"), (3, "STOP")):
                button = ttk.Button(wheel_frame, text=action, command=lambda w=wheel, a=action: self.send_wheel(w, a)); button.grid(row=row, column=col, padx=4, pady=4, sticky="ew"); wheel_frame.columnconfigure(col, weight=1); self.motor_widgets.append(button)

        right = ttk.Frame(main); right.grid(row=2, column=1, sticky="nsew"); right.columnconfigure(0, weight=1); right.rowconfigure(2, weight=1)
        commands = ttk.LabelFrame(right, text="Lệnh chẩn đoán", padding=10); commands.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        for index, command in enumerate(("HELP", "STATUS", "SELFTEST", "ZERO", "RAW")):
            button = ttk.Button(commands, text=command, command=lambda value=command: self.send(value)); button.grid(row=index // 3, column=index % 3, sticky="ew", padx=3, pady=3); commands.columnconfigure(index % 3, weight=1); self.motor_widgets.append(button)
        ttk.Label(commands, text="Lệnh hiện tại:", style="Panel.TLabel").grid(row=2, column=0, sticky="w", pady=(7, 0)); ttk.Label(commands, textvariable=self.command_state, style="Panel.TLabel").grid(row=2, column=1, columnspan=2, sticky="w", pady=(7, 0))

        telemetry = ttk.LabelFrame(right, text="Telemetry realtime · TEL / RAW", padding=8); telemetry.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        ttk.Label(telemetry, textvariable=self.last_update).pack(anchor="w", pady=(0, 4))
        self.telemetry_tree = ttk.Treeview(telemetry, columns=("wheel", "count", "a", "b"), show="headings", height=4)
        for column, title, width in (("wheel", "BÁNH", 60), ("count", "COUNT", 100), ("a", "A", 50), ("b", "B", 50)): self.telemetry_tree.heading(column, text=title); self.telemetry_tree.column(column, width=width, anchor="center")
        for wheel in WHEELS: self.telemetry_tree.insert("", "end", iid=wheel, values=(wheel, "—", "—", "—"))
        self.telemetry_tree.pack(fill="x")
        log_frame = ttk.LabelFrame(right, text="Nhật ký UART", padding=8); log_frame.grid(row=2, column=0, sticky="nsew"); log_frame.rowconfigure(1, weight=1); log_frame.columnconfigure(0, weight=1)
        toolbar = ttk.Frame(log_frame, style="Panel.TFrame"); toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 5)); ttk.Label(toolbar, text="Lọc", style="Panel.TLabel").pack(side="left")
        ttk.Entry(toolbar, textvariable=self.log_filter, width=14).pack(side="left", padx=5); self.log_filter.trace_add("write", lambda *_: self._render_log())
        ttk.Button(toolbar, text="Xóa", command=self.clear_log).pack(side="left", padx=2); ttk.Button(toolbar, text="Lưu…", command=self.save_log).pack(side="left", padx=2); ttk.Checkbutton(toolbar, text="Hiện telemetry trong log", variable=self.show_telemetry_log).pack(side="left", padx=8)
        self.log_text = tk.Text(log_frame, height=12, wrap="none", state="disabled", background="#0c1a28", foreground="#cfe4ec", insertbackground="#ffffff", relief="flat", padx=6, pady=5); self.log_text.grid(row=1, column=0, sticky="nsew")
        self._set_motor_controls(False)

    def _set_motor_controls(self, enabled):
        state = "normal" if enabled else "disabled"
        for widget in self.motor_widgets: widget.configure(state=state)
        self.speed_scale.configure(state=state); self.safety_check.configure(state=state); self.speed_button.configure(state=state)

    def refresh_ports(self):
        try: ports = [p.device for p in list_ports.comports()]
        except Exception as exc: self._log("PORT ERROR: " + str(exc)); ports = []
        self.port_combo["values"] = ports
        if ports and self.port.get() not in ports: self.port.set(ports[0])
        elif not ports: self.port.set("")

    def toggle_connection(self):
        if self.serial is not None: self.disconnect(); return
        if not self.port.get(): messagebox.showwarning("Chưa chọn cổng", "Hãy quét và chọn một cổng COM trước khi kết nối."); return
        try:
            self.serial = serial.Serial(self.port.get(), BAUDRATE, timeout=0.1, write_timeout=0.3)
            self.reader_running = True; self.reader_thread = threading.Thread(target=self._reader, daemon=True); self.reader_thread.start()
            self.connection.set("Đã kết nối · " + self.port.get()); self.connect_button.configure(text="Ngắt kết nối"); self._set_motor_controls(True); self._log("INFO: connected " + self.port.get())
        except Exception as exc:
            self.serial = None; self.connection.set("Không kết nối được"); messagebox.showerror("Kết nối COM", str(exc))

    def disconnect(self):
        self.reader_running = False; ser = self.serial
        if ser is not None:
            try:
                with self.serial_lock: ser.write(b"STOP\n")
            except Exception: pass
            try: ser.close()
            except Exception: pass
        self.serial = None; self.connect_button.configure(text="Kết nối"); self.connection.set("Chưa kết nối"); self._set_motor_controls(False)

    def _reader(self):
        while self.reader_running:
            try:
                raw = self.serial.readline() if self.serial is not None else b""
                if raw: self.rx_queue.put(("line", raw.decode("utf-8", errors="replace").strip()))
            except Exception as exc: self.rx_queue.put(("lost", "Mất COM: " + str(exc))); break

    def send(self, command):
        if self.serial is None: self._log("NOT SENT (chưa kết nối): " + command); return False
        try:
            with self.serial_lock: self.serial.write((command + "\n").encode("ascii"))
            self._log("TX  " + command); return True
        except Exception as exc: self._log("TX ERROR: " + str(exc)); self.rx_queue.put(("lost", str(exc))); return False

    def _requires_safety(self):
        if self.safety_ack.get(): return True
        messagebox.showwarning("Chưa xác nhận an toàn", "Không gửi lệnh motor: hãy kê cả 4 bánh khỏi mặt đất và tick ô xác nhận an toàn."); return False

    def send_motor(self, command):
        if self._requires_safety(): self.send_speed(); self.send(command)

    def send_wheel(self, wheel, action):
        if action in ("FWD", "BACK") and not self._requires_safety(): return
        if action in ("FWD", "BACK"): self.send_speed()
        self.send("WHEEL," + wheel + "," + action)

    def send_speed(self): self.send("SPD," + str(max(20, min(100, int(self.speed.get())))))
    def stop(self): self.send("STOP")

    def _process_queue(self):
        # Drain queued frames; telemetry remains a single newest snapshot.
        drained = 0
        while drained < 1000:
            try: kind, payload = self.rx_queue.get_nowait()
            except queue.Empty: break
            drained += 1
            if kind == "lost": self._log("ERROR: " + payload); self.disconnect(); self.refresh_ports(); continue
            parsed = parse_telemetry(payload)
            if parsed["tag"]:
                if self.show_telemetry_log.get() or parsed["tag"] == "RAW":
                    self._log("RX  " + payload)
                self.latest_telemetry = parsed
                self._telemetry_revision += 1
                if parsed["speed"] is not None: self.speed.set(parsed["speed"])
                if parsed["command"] is not None: self.command_state.set(parsed["command"])
            elif payload.startswith(("EVENT,", "ERR,", "STATUS,", "VEC,")):
                self._log("RX  " + payload)
        self.root.after(60, self._process_queue)

    def _render_telemetry(self):
        if self.latest_telemetry is not None and self._telemetry_revision != self._rendered_telemetry_revision:
            parsed = self.latest_telemetry
            for wheel in WHEELS:
                values = parsed["wheels"][wheel]
                self.telemetry_tree.item(wheel, values=(wheel, *(values[c] if values[c] is not None else "—" for c in ("count", "a", "b"))))
            self.last_update.set("Cập nhật cuối: " + time.strftime("%H:%M:%S"))
            self._rendered_telemetry_revision = self._telemetry_revision
        self.root.after(280, self._render_telemetry)

    def _log(self, line):
        self.log_lines.append("[" + time.strftime("%H:%M:%S") + "] " + line); self.log_lines = self.log_lines[-500:]; self._render_log()

    def _render_log(self):
        query = self.log_filter.get().strip().lower(); lines = [line for line in self.log_lines if not query or query in line.lower()]
        self.log_text.configure(state="normal"); self.log_text.delete("1.0", "end"); self.log_text.insert("end", "\n".join(lines) + ("\n" if lines else "")); self.log_text.see("end"); self.log_text.configure(state="disabled")

    def clear_log(self): self.log_lines.clear(); self._render_log()

    def save_log(self):
        filename = filedialog.asksaveasfilename(title="Lưu nhật ký UART", defaultextension=".log", filetypes=(("Log text", "*.log"), ("All files", "*.*")))
        if filename: Path(filename).write_text("\n".join(self.log_lines) + "\n", encoding="utf-8")

    def close(self): self.stop(); self.disconnect(); self.root.destroy()


def main():
    root = tk.Tk(); DebugGui(root); root.mainloop()


if __name__ == "__main__": main()
