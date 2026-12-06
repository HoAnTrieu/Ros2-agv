"""Offline-only wheel calibration calculator; never connects to the vehicle."""
import json
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from calibration_core import WHEEL_LABELS
from offline_calibration import wheel_calibration, fit_run, load_run


class CalculatorApp:
    def __init__(self, root):
        root.title('Mecanum | Offline calculator')
        self.vars = {k: tk.StringVar(value=v) for k, v in {
            'diameter': '80', 'wheelbase': '160', 'track': '190', 'turns': '7',
            'distance': '', 'mode': 'forward', 'surface': '', 'file': '',
        }.items()}
        self.forward = {w: tk.StringVar() for w in WHEEL_LABELS}
        self.reverse = {w: tk.StringVar() for w in WHEEL_LABELS}
        self.delta = {w: tk.StringVar() for w in WHEEL_LABELS}
        self.cpr = None
        self.signs = None
        self.results = []
        self.output = tk.StringVar(value='Enter wheel turns first; then load a CSV or enter run counts.')
        frame = ttk.Frame(root, padding=14); frame.pack(fill='both', expand=True)
        mech = ttk.LabelFrame(frame, text='Measured dimensions (mm)', padding=8); mech.pack(fill='x')
        for key, label in [('diameter','Wheel diameter'), ('wheelbase','Front–rear centers'), ('track','Left–right centers'), ('turns','Wheel test turns')]:
            ttk.Label(mech, text=label).pack(side='left')
            ttk.Entry(mech, textvariable=self.vars[key], width=8).pack(side='left', padx=7)
        wheels = ttk.LabelFrame(frame, text='Wheel test: count after forward and reverse marked turns', padding=8); wheels.pack(fill='x', pady=8)
        for i, w in enumerate(WHEEL_LABELS):
            ttk.Label(wheels, text=w).grid(row=i+1, column=0, padx=5)
            ttk.Entry(wheels, textvariable=self.forward[w], width=12).grid(row=i+1, column=1)
            ttk.Entry(wheels, textvariable=self.reverse[w], width=12).grid(row=i+1, column=2)
        ttk.Label(wheels, text='Forward').grid(row=0, column=1)
        ttk.Label(wheels, text='Reverse').grid(row=0, column=2)
        ttk.Button(wheels, text='Calculate CPR + signs', command=self.calc_wheels).grid(row=2, column=3, padx=10)
        run = ttk.LabelFrame(frame, text='Travel run: first-to-last encoder delta', padding=8); run.pack(fill='x')
        ttk.Button(run, text='Open run CSV', command=self.open_csv).grid(row=0, column=0)
        ttk.Label(run, textvariable=self.vars['file']).grid(row=0, column=1, columnspan=4, sticky='w')
        for i, w in enumerate(WHEEL_LABELS):
            ttk.Label(run, text=w).grid(row=1, column=i)
            ttk.Entry(run, textvariable=self.delta[w], width=12).grid(row=2, column=i, padx=4)
        ttk.Label(run, text='Direction').grid(row=3, column=0)
        ttk.Combobox(run, textvariable=self.vars['mode'], values=('forward','strafe_right','yaw_ccw'), width=14).grid(row=4, column=0)
        ttk.Label(run, text='Measured mm (yaw: radians)').grid(row=3, column=1)
        ttk.Entry(run, textvariable=self.vars['distance'], width=15).grid(row=4, column=1)
        ttk.Label(run, text='Floor/surface').grid(row=3, column=2)
        ttk.Entry(run, textvariable=self.vars['surface'], width=18).grid(row=4, column=2)
        ttk.Button(run, text='Calculate this run', command=self.calc_run).grid(row=4, column=3)
        ttk.Label(frame, textvariable=self.output, wraplength=800).pack(anchor='w', pady=10)
        ttk.Button(frame, text='Save measured profile JSON', command=self.export_json).pack(anchor='w')

    def calc_wheels(self):
        try:
            self.cpr, self.signs = wheel_calibration({w:int(self.forward[w].get()) for w in WHEEL_LABELS}, {w:int(self.reverse[w].get()) for w in WHEEL_LABELS}, float(self.vars['turns'].get()))
            self.output.set('CPR: ' + ', '.join('%s %.2f (%+d)' % (w,self.cpr[w],self.signs[w]) for w in WHEEL_LABELS))
        except (ValueError, KeyError) as exc:
            messagebox.showerror('Wheel test', str(exc))

    def open_csv(self):
        path = filedialog.askopenfilename(filetypes=[('CSV files','*.csv')])
        if not path: return
        try:
            with open(path, newline='', encoding='utf-8') as file:
                delta, mode, surface, count = load_run(file)
            for w in WHEEL_LABELS: self.delta[w].set(str(delta[w]))
            if mode in ('forward','strafe_right','yaw_ccw'):
                self.vars['mode'].set(mode)
            self.vars['surface'].set(surface)
            self.vars['file'].set(path)
            self.output.set('Loaded %d samples. Enter actual measured distance/angle.' % count)
        except (OSError, ValueError) as exc:
            messagebox.showerror('CSV', str(exc))

    def calc_run(self):
        if self.cpr is None:
            messagebox.showerror('Calibration', 'Calculate CPR and signs first')
            return
        try:
            result = fit_run({w:int(self.delta[w].get()) for w in WHEEL_LABELS}, float(self.vars['distance'].get()), self.vars['mode'].get(), float(self.vars['diameter'].get()), float(self.vars['wheelbase'].get()), float(self.vars['track'].get()), self.cpr, self.signs)
            result['surface'] = self.vars['surface'].get().strip()
            result['source_csv'] = self.vars['file'].get()
            result['encoder_delta'] = {w:int(self.delta[w].get()) for w in WHEEL_LABELS}
            self.results.append(result)
            self.output.set('%s: nominal %.3f; measured %.3f; scale %.5f (run %d)' % (result['mode'], result['predicted'], result['measured'], result['scale'], len(self.results)))
        except (ValueError, KeyError) as exc:
            messagebox.showerror('Run', str(exc))

    def export_json(self):
        if self.cpr is None or not self.results:
            messagebox.showerror('Profile', 'Calculate wheels and at least one run first')
            return
        path = filedialog.asksaveasfilename(defaultextension='.json')
        if not path: return
        data = {'entered': {'diameter_mm':float(self.vars['diameter'].get()),'wheelbase_mm':float(self.vars['wheelbase'].get()),'track_mm':float(self.vars['track'].get())}, 'measured': {'cpr':self.cpr,'encoder_sign_forward':self.signs,'runs':self.results}, 'fitted': {}}
        with open(path, 'w', encoding='utf-8') as file:
            json.dump(data, file, indent=2, ensure_ascii=False)


if __name__ == '__main__':
    window = tk.Tk()
    CalculatorApp(window)
    window.mainloop()
