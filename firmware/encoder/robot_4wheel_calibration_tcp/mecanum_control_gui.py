"""TCP/UART hold-to-move console and one-run CSV logger. No odometry."""
import queue
import socket
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from control_core import HoldController, CaptureRun, speed_command
from mecanum_calibration_gui import Transport, normalize_gui_sample


class ControlApp:
    def __init__(self, root):
        self.root = root
        root.title('Mecanum | Control & CSV')
        self.events = queue.Queue()
        self.transport = Transport(lambda frame: self.events.put(('frame', frame)), lambda text: self.events.put(('event', text)))
        self.hold = HoldController()
        self.run = CaptureRun()
        self.connected = False
        self.seq = 0
        self.pending_arm = None
        self.pending_direction = None
        self.motion_enabled = False
        self.arm_deadline = 0
        self.ip = tk.StringVar(value='0.0.0.0')
        self.port = tk.StringVar(value='5000')
        self.com = tk.StringVar(value='')  # serial port is a per-machine deployment value
        self.speed = tk.StringVar(value='30')
        self.mode = tk.StringVar(value='forward')
        self.surface = tk.StringVar(value='')
        self.status = tk.StringVar(value='Disconnected | Disarmed')
        self.counts = tk.StringVar(value='FL —     FR —     RR —     RL —')
        self.capture = tk.StringVar(value='No run')
        self._layout()
        root.bind_all('<ButtonRelease-1>', self._release)
        root.bind('<FocusOut>', self._focus_out)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.tick_job = root.after(50, self._tick)

    def _layout(self):
        frame = ttk.Frame(self.root, padding=12)
        frame.pack(fill='both', expand=True)
        row = ttk.Frame(frame); row.pack(fill='x')
        for label, var, width in [('Listen IP', self.ip, 16), ('Port', self.port, 7), ('USB COM', self.com, 10)]:
            ttk.Label(row, text=label).pack(side='left')
            ttk.Entry(row, textvariable=var, width=width).pack(side='left', padx=4)
        ttk.Button(row, text='Start TCP', command=self.start_tcp).pack(side='left', padx=4)
        ttk.Button(row, text='Open UART', command=self.open_uart).pack(side='left')
        ttk.Button(row, text='Read STATUS', command=lambda: self.send('STATUS')).pack(side='left', padx=4)
        ttk.Label(frame, textvariable=self.status).pack(anchor='w', pady=5)
        ttk.Label(frame, textvariable=self.counts, font=('Consolas', 16)).pack(anchor='w', pady=8)
        row = ttk.Frame(frame); row.pack(fill='x', pady=6)
        ttk.Button(row, text='ARM (lift wheels first)', command=self.arm).pack(side='left')
        ttk.Button(row, text='DISARM', command=self.disarm).pack(side='left', padx=6)
        ttk.Label(row, text='Speed % (20–100)').pack(side='left', padx=(14, 3))
        ttk.Entry(row, textvariable=self.speed, width=5).pack(side='left')
        ttk.Button(row, text='Set speed', command=self.set_speed).pack(side='left', padx=4)
        ttk.Button(row, text='EMERGENCY STOP', command=self.emergency_stop).pack(side='right')
        directions = ttk.LabelFrame(frame, text='Hold a button to move · release to STOP', padding=8)
        directions.pack(fill='x', pady=6)
        self.direction_buttons = []
        for direction in ('FWD', 'BACK', 'LEFT', 'RIGHT', 'CW', 'CCW'):
            btn = ttk.Button(directions, text=direction, width=12)
            self.direction_buttons.append(btn)
            btn.pack(side='left', padx=3)
            btn.bind('<ButtonPress-1>', lambda event, d=direction: self._press(d))
            btn.bind('<ButtonRelease-1>', self._release)
            btn.bind('<Leave>', self._release)
        row = ttk.LabelFrame(frame, text='Record one measurement (encoder only)', padding=8)
        row.pack(fill='x', pady=8)
        ttk.Label(row, text='Run').pack(side='left')
        ttk.Combobox(row, textvariable=self.mode, values=('wheel', 'forward', 'back', 'strafe_right', 'strafe_left', 'yaw_ccw', 'yaw_cw'), width=14).pack(side='left')
        ttk.Label(row, text='Floor / note').pack(side='left', padx=6)
        ttk.Entry(row, textvariable=self.surface, width=16).pack(side='left')
        ttk.Button(row, text='Zero', command=lambda: self.send('ZERO')).pack(side='left', padx=4)
        ttk.Button(row, text='Start recording', command=self.start_run).pack(side='left')
        ttk.Button(row, text='End', command=self.end_run).pack(side='left')
        ttk.Button(row, text='Save CSV', command=self.save_csv).pack(side='left')
        ttk.Label(frame, textvariable=self.capture).pack(anchor='w')
        self.log = tk.Text(frame, height=7, width=100, state='disabled')
        self.log.pack(fill='both', expand=True, pady=8)

    def _log(self, text):
        self.log.configure(state='normal')
        self.log.insert('end', text + '\n')
        if int(self.log.index('end-1c').split('.')[0]) > 150:
            self.log.delete('1.0', '2.0')
        self.log.see('end')
        self.log.configure(state='disabled')

    def send(self, body):
        if not self.connected:
            self._log('Not sent: disconnected (' + body + ')')
            return False
        self.seq += 1
        payload = body + ',seq=' + str(self.seq)
        success = self.transport.send(payload)
        if body != 'PING':
            self._log(('TX ' if success else 'TX FAILED ') + payload)
        return success

    def start_tcp(self):
        try:
            socket.inet_pton(socket.AF_INET, self.ip.get().strip())
            port = int(self.port.get())
            if not 1 <= port <= 65535:
                raise ValueError('Port must be 1..65535')
            self.transport.start_server(self.ip.get().strip(), port)
        except (OSError, ValueError) as exc:
            messagebox.showerror('TCP', str(exc))

    def open_uart(self):
        try:
            self.transport.open_uart(self.com.get().strip())
            self.connected = True
        except Exception as exc:
            messagebox.showerror('UART', str(exc))

    def arm(self):
        if not self.connected:
            return
        if messagebox.askyesno('Motor safety', 'Lift wheels for initial test. Is physical motor power cutoff ready?'):
            self.motion_enabled = True
            if self.send('ARM'):
                self.pending_arm = self.seq
                self.arm_deadline = time.monotonic() + 1
                self._log('ARM sent; waiting for ACK before enabling motion')

    def set_speed(self):
        try:
            command = speed_command(self.speed.get())
        except ValueError as exc:
            messagebox.showerror('Speed', str(exc))
            return
        if not self.send(command):
            messagebox.showerror('Speed', 'Connect to ESP32 first')
        else:
            self._log('Sent ' + command + ' (check ACK)')

    def disarm(self):
        self.emergency_stop()
        self.send('DISARM')
        self.pending_arm = None
        self.motion_enabled = False
        self.hold.disconnect()

    def emergency_stop(self):
        self.pending_arm = None
        self.pending_direction = None
        self.hold.disconnect()
        self.send('STOP')

    def _press(self, direction):
        if not self.connected or not self.motion_enabled:
            self._log('Motion blocked: ' + ('disconnected' if not self.connected else 'ARM not acknowledged; check ACK ARM / REJECT'))
            return
        if not self.hold.armed:
            self.pending_direction = direction
            if self.send('ARM'):
                self.pending_arm = self.seq
                self.arm_deadline = time.monotonic() + 1
            else:
                self.pending_direction = None
            return
        command = self.hold.press(direction, time.monotonic_ns() // 1_000_000) if self.connected else None
        if command and not self.send(command):
            self.hold.disconnect()

    def _release(self, event=None):
        if self.hold.direction or self.pending_direction:
            self.emergency_stop()

    def _focus_out(self, event=None):
        # A child button taking keyboard focus is not a window deactivation.
        if event is not None and event.widget is not self.root:
            return
        if self.root.focus_displayof() is None:
            self._release()

    def start_run(self):
        if not self.connected:
            messagebox.showwarning('Capture', 'Connect and check telemetry first')
            return
        try:
            self.run.start(self.mode.get(), self.surface.get())
            self.capture.set('Recording; move the robot, then End')
        except ValueError as exc:
            messagebox.showerror('Capture', str(exc))

    def end_run(self):
        self.emergency_stop()
        try:
            self.run.finish()
            self.capture.set('Run finished: %d samples; save CSV' % len(self.run.rows))
        except ValueError as exc:
            self.capture.set(str(exc))

    def save_csv(self):
        if not self.run.finished:
            messagebox.showerror('CSV', 'Finish a valid run first')
            return
        path = filedialog.asksaveasfilename(defaultextension='.csv', filetypes=[('CSV', '*.csv')])
        if path:
            with open(path, 'w', newline='', encoding='utf-8') as file:
                self.run.write_csv(file)
            self.capture.set('Saved ' + path)

    def _tick(self):
        self.tick_job = None
        while True:
            try:
                kind, data = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'event':
                self._log(data)
                if data.startswith('TCP connected') or data.startswith('UART connected'):
                    self.connected = True
                if data.startswith(('TCP disconnected', 'UART loss', 'TCP error', 'TX error')):
                    self.hold.disconnect()
                    self.pending_arm = None
                    self.pending_direction = None
                    self.motion_enabled = False
                    self.run.invalidate()
                    self.connected = False
                    self.capture.set('Connection lost; run invalid')
            else:
                name, values, _ = data
                if name in ('HELLO', 'STATUS'):
                    self._log(name + ' ' + str(values))
                if name in ('TEL', 'RAW'):
                    try:
                        sample, _ = normalize_gui_sample(data)
                        self.run.add(sample)
                        self.counts.set('   '.join('%s %+d' % (w, sample[w]) for w in ('FL', 'FR', 'RR', 'RL')))
                    except ValueError as exc:
                        self._log('Rejected sample: ' + str(exc))
                elif name == 'EVENT' and values.get('event') in ('WATCHDOG', 'REJECT'):
                    self.hold.disconnect()
                    self.pending_arm = None
                    self.pending_direction = None
                    self.motion_enabled = False
                    self._log('Safety event: ' + values['event'] + ' reason=' + values.get('reason', 'not supplied by firmware'))
                elif name == 'ACK' and values.get('cmd') in ('ARM', 'SPEED', 'MAN', 'STOP', 'DISARM'):
                    self._log('ACK ' + values['cmd'] + ' seq=' + values.get('seq', '?'))
                    if values['cmd'] == 'ARM' and values.get('seq') == str(self.pending_arm):
                        self.pending_arm = None
                        self.hold.arm(time.monotonic_ns() // 1_000_000)
                        direction = self.pending_direction
                        self.pending_direction = None
                        if direction:
                            self._press(direction)
        if self.pending_arm is not None and time.monotonic() > self.arm_deadline:
            self.emergency_stop()
            self.motion_enabled = False
            self._log('ARM timeout: no matching ACK; motion disabled')
        self.status.set('%s | %s | RX %d CRC %d Parse %d' % ('Connected' if self.connected else 'Disconnected', 'Armed' if self.hold.armed else 'Disarmed', self.transport.rx, self.transport.crc_errors, self.transport.parse_errors))
        command = self.hold.tick(time.monotonic_ns() // 1_000_000) if self.connected else None
        if command and not self.send(command):
            self.hold.disconnect()
        self.tick_job = self.root.after(50, self._tick)

    def close(self):
        self.emergency_stop()
        if self.tick_job is not None:
            self.root.after_cancel(self.tick_job)
        self.transport.close()
        self.root.destroy()


if __name__ == '__main__':
    window = tk.Tk()
    ControlApp(window)
    window.mainloop()
