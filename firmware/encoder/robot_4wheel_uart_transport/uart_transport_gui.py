"""Small, safety-oriented framed UART test GUI (not a ROS node)."""
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # Keep protocol helpers importable on a development machine.
    serial = None
    list_ports = None


def crc8_maxim(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def encode_frame(body: str) -> bytes:
    if not isinstance(body, str) or not body or "\n" in body or "\r" in body:
        raise ValueError("invalid frame body")
    raw = ("@" + body).encode("ascii")
    return raw + ("*%02X\n" % crc8_maxim(raw)).encode("ascii")


def command_body(body: str, sequence: int) -> str:
    if not body or body.startswith("@") or ",seq=" in body:
        raise ValueError("invalid or already sequenced command")
    command, *fields = body.split(",")
    return ",".join([command, "seq=%d" % sequence] + fields)


def wheel_command_body(name: str, power: float, sequence: int) -> str:
    if name not in ("FL", "FR", "RR", "RL") or not -100 <= power <= 100:
        raise ValueError("invalid wheel command")
    direction = "FWD" if power > 0 else "BACK" if power < 0 else "STOP"
    return "WHEEL,seq=%d,name=%s,dir=%s" % (sequence, name, direction)


def decode_frame(line: bytes):
    try:
        if not isinstance(line, bytes) or not line.endswith(b"\n") or not line.endswith(b"*" + line[-3:-1] + b"\n"):
            return None
        raw = line[:-1]
        star = raw.rfind(b"*")
        if star <= 1 or len(raw) - star != 3 or raw[0:1] != b"@":
            return None
        supplied = raw[star + 1:]
        if any(c not in b"0123456789abcdefABCDEF" for c in supplied):
            return None
        if crc8_maxim(raw[:star]) != int(supplied, 16):
            return None
        body = raw[1:star].decode("ascii")
        fields = body.split(",")
        if not fields[0] or any("=" not in item or not item.split("=", 1)[0] for item in fields[1:]):
            return None
        result = {"type": fields[0]}
        for item in fields[1:]:
            key, value = item.split("=", 1)
            if not key or value == "":
                return None
            result[key] = value
        return result
    except (UnicodeError, ValueError, IndexError, TypeError):
        return None


class LatestTelemetry:
    def __init__(self):
        self.values = {}
        self.gpio = {}

    def update(self, frame):
        if frame and frame.get("type") == "TEL":
            self.values = {wheel.upper(): frame[wheel] for wheel in ("fl", "fr", "rr", "rl") if wheel in frame}
            self.gpio = {key: frame[key] for key in ("fla", "flb", "fra", "frb", "rra", "rrb", "rla", "rlb") if key in frame}


class UARTGui(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("4-Wheel UART Transport Test")
        self.ser = None
        self.lock = threading.Lock()
        self.stop_reader = threading.Event()
        self.armed = False
        self.sequence = 0
        self.latest = LatestTelemetry()
        self.counts = {name: 0 for name in ("TX", "RX", "CRC", "parse")}
        self._build()
        self.refresh_ports()
        self.after(100, self._heartbeat)
        self.after(100, self._render)
        self.protocol("WM_DELETE_WINDOW", self.disconnect)

    def _build(self):
        top = ttk.Frame(self); top.pack(fill="x", padx=8, pady=5)
        self.port = ttk.Combobox(top, width=18, state="readonly"); self.port.pack(side="left")
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.connect_button = ttk.Button(top, text="Connect", command=self.connect); self.connect_button.pack(side="left")
        ttk.Button(top, text="Disconnect", command=self.disconnect).pack(side="left")
        self.status = ttk.Label(top, text="Disconnected"); self.status.pack(side="left", padx=10)
        self.table = ttk.Treeview(self, columns=("FL", "FR", "RR", "RL"), show="headings", height=2)
        for col in self.table["columns"]: self.table.heading(col, text=col); self.table.column(col, width=75)
        self.table.pack(fill="x", padx=8)
        self.counter = ttk.Label(self, text="TX 0  RX 0  CRC 0  parse 0"); self.counter.pack(anchor="w", padx=8)
        controls = ttk.Frame(self); controls.pack(fill="x", padx=8, pady=6)
        ttk.Button(controls, text="ARM", command=lambda: self.command("ARM")).pack(side="left")
        ttk.Button(controls, text="DISARM", command=lambda: self.command("DISARM")).pack(side="left")
        ttk.Button(controls, text="STOP (immediate)", command=lambda: self.command("STOP")).pack(side="left")
        ttk.Button(controls, text="STATUS", command=lambda: self.command("STATUS")).pack(side="left")
        ttk.Button(controls, text="RAW", command=lambda: self.command("RAW")).pack(side="left")
        ttk.Button(controls, text="SELFTEST", command=lambda: self.command("SELFTEST")).pack(side="left")
        ttk.Button(controls, text="ZERO", command=lambda: self.command("ZERO")).pack(side="left")
        wheel = ttk.LabelFrame(self, text="WHEEL test (requires ARM; verify robot is lifted)"); wheel.pack(fill="x", padx=8, pady=4)
        self.wheel = ttk.Combobox(wheel, values=("FL", "FR", "RR", "RL"), state="readonly", width=6); self.wheel.set("FL"); self.wheel.pack(side="left")
        self.power = ttk.Entry(wheel, width=8); self.power.insert(0, "20"); self.power.pack(side="left")
        self.confirm = tk.BooleanVar(); ttk.Checkbutton(wheel, text="I confirm safe test", variable=self.confirm).pack(side="left")
        ttk.Button(wheel, text="Send WHEEL", command=self.send_wheel).pack(side="left")
        vel = ttk.LabelFrame(self, text="VEL transport-only test (does not command motors or provide odometry)"); vel.pack(fill="x", padx=8, pady=4)
        self.vel = ttk.Entry(vel, width=35); self.vel.insert(0, "vx=0,vy=0,wz=0"); self.vel.pack(side="left")
        ttk.Button(vel, text="Send VEL", command=self.send_vel).pack(side="left")
        self.log = tk.Text(self, height=8, state="disabled"); self.log.pack(fill="both", expand=True, padx=8, pady=5)

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()] if list_ports else []
        self.port["values"] = ports
        if ports and not self.port.get(): self.port.set(ports[0])

    def _log(self, text):
        self.log.configure(state="normal"); self.log.insert("end", text + "\n")
        lines = self.log.get("1.0", "end-1c").splitlines()[-200:]
        self.log.delete("1.0", "end"); self.log.insert("end", "\n".join(lines) + ("\n" if lines else "")); self.log.configure(state="disabled")

    def connect(self):
        if serial is None: self._log("pyserial is not installed"); return
        try:
            self.ser = serial.Serial(self.port.get(), 115200, timeout=.1)
            self.stop_reader.clear(); threading.Thread(target=self._reader, daemon=True).start(); self.status["text"] = "Connected"
        except Exception as exc: self._log("Connect failed: " + str(exc)); self.ser = None

    def disconnect(self):
        self.armed = False; self.stop_reader.set()
        if self.ser:
            try: self.ser.close()
            except Exception: pass
        self.ser = None; self.status["text"] = "Disconnected"

    def command(self, typ, extra=""):
        self._send(command_body(typ + (("," + extra) if extra else ""), self._next_sequence()))
        if typ in ("DISARM", "STOP"): self.armed = False
        if typ == "ARM": self.armed = True

    def _send(self, body):
        if not self.ser: return
        try:
            packet = encode_frame(body)
            with self.lock: self.ser.write(packet)
            self.counts["TX"] += 1
        except Exception as exc: self._log("Send failed: " + str(exc)); self.disconnect()

    def _next_sequence(self):
        self.sequence += 1
        return self.sequence

    def send_wheel(self):
        if not self.armed or not self.confirm.get(): messagebox.showwarning("Safety", "ARM and confirm the safe lifted-robot test first"); return
        try: power = float(self.power.get())
        except ValueError: messagebox.showerror("Input", "Power must be numeric"); return
        if not -100 <= power <= 100: messagebox.showerror("Input", "Power must be -100..100"); return
        self._send(wheel_command_body(self.wheel.get(), power, self._next_sequence()))

    def send_vel(self):
        parts = [x.strip() for x in self.vel.get().split(",")]
        if len(parts) != 3 or any("=" not in x for x in parts): messagebox.showerror("Input", "Use vx=0,vy=0,wz=0"); return
        try: [float(x.split("=", 1)[1]) for x in parts]
        except ValueError: messagebox.showerror("Input", "VEL values must be numeric"); return
        self._send(command_body("VEL," + ",".join(parts), self._next_sequence()))

    def _reader(self):
        while not self.stop_reader.is_set() and self.ser:
            try:
                line = self.ser.readline()
                if not line: continue
                self.counts["RX"] += 1; frame = decode_frame(line)
                if frame is None:
                    if line.startswith(b"@") and b"*" in line: self.counts["CRC"] += 1
                    else: self.counts["parse"] += 1
                    continue
                self.latest.update(frame)
            except Exception as exc: self._log("Serial lost: " + str(exc)); self.disconnect(); break

    def _heartbeat(self):
        if self.armed and self.ser: self._send(command_body("PING", self._next_sequence()))
        self.after(100, self._heartbeat)

    def _render(self):
        vals = [self.latest.values.get(w, "-") for w in ("FL", "FR", "RR", "RL")]
        for item in self.table.get_children(): self.table.delete(item)
        self.table.insert("", "end", values=vals)
        self.counter["text"] = "  ".join("%s %d" % (k, self.counts[k]) for k in self.counts)
        self.after(100, self._render)


if __name__ == "__main__":
    UARTGui().mainloop()
