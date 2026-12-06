#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
BNO055 ADVANCED CALIBRATION & PROFILE MANAGER GUI
================================================================================
Giao diện Python/Tkinter trực quan hóa hiệu chuẩn 9-DOF BNO055:
- Kết nối Serial ESP32 (baud 115200)
- Giám sát 4 chỉ số Calib (SYS, GYR, ACC, MAG: 0..3) với thanh đo màu động
- Hướng dẫn thao tác hiệu chuẩn từng bước theo thời gian thực
- La bàn số Heading (Yaw) & Đồng hồ góc nghiêng (Roll/Pitch)
- Đọc, xuất, nạp và lưu 22-byte Calibration Offsets vào NVS / File JSON
================================================================================
"""

import sys
import os
import time
import json
import threading
import math
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Vui lòng cài đặt pyserial: pip install pyserial")
    sys.exit(1)

# Color Palette (Dark High-Tech Theme)
BG_DARK = "#181a20"
BG_CARD = "#232630"
BG_CARD_LIGHT = "#2b2f3d"
ACCENT_BLUE = "#3498db"
ACCENT_GREEN = "#2ecc71"
ACCENT_ORANGE = "#e67e22"
ACCENT_RED = "#e74c3c"
ACCENT_YELLOW = "#f1c40f"
TEXT_MAIN = "#f5f6fa"
TEXT_MUTED = "#8c92a4"

LEVEL_COLORS = {
    0: ACCENT_RED,
    1: ACCENT_ORANGE,
    2: ACCENT_YELLOW,
    3: ACCENT_GREEN
}
LEVEL_TEXTS = {
    0: "0/3 - Chưa calib",
    1: "1/3 - Đang đo...",
    2: "2/3 - Gần xong",
    3: "3/3 - HOÀN TẤT"
}

class BNO055CalibGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("BNO055 IMU Advanced Calibration Studio — Robot Mecanum")
        self.root.geometry("1020x720")
        self.root.minsize(960, 680)
        self.root.configure(bg=BG_DARK)

        # State Variables
        self.ser = None
        self.is_connected = False
        self.reader_thread = None
        self.stop_event = threading.Event()

        # Telemetry Data
        self.heading = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.sys_cal = 0
        self.gyr_cal = 0
        self.acc_cal = 0
        self.mag_cal = 0
        self.nvs_saved = False
        self.offsets = None

        self._build_ui()
        self._refresh_ports()

        # Periodic UI update for gauges
        self.root.after(50, self._update_gauges)

    def _build_ui(self):
        # 1. Top Header Bar & Connection
        top_frame = tk.Frame(self.root, bg=BG_CARD, padx=15, pady=10)
        top_frame.pack(fill=tk.X, side=tk.TOP)

        title_lbl = tk.Label(top_frame, text="BNO055 CALIBRATION STUDIO", font=("Segoe UI", 14, "bold"),
                             fg=ACCENT_BLUE, bg=BG_CARD)
        title_lbl.pack(side=tk.LEFT, padx=(0, 20))

        tk.Label(top_frame, text="Cổng COM:", font=("Segoe UI", 10), fg=TEXT_MUTED, bg=BG_CARD).pack(side=tk.LEFT, padx=5)
        self.port_combo = ttk.Combobox(top_frame, width=15, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=5)

        ref_btn = tk.Button(top_frame, text="🔄 Quét lại", font=("Segoe UI", 9), bg=BG_CARD_LIGHT, fg=TEXT_MAIN,
                            activebackground=ACCENT_BLUE, relief=tk.FLAT, command=self._refresh_ports)
        ref_btn.pack(side=tk.LEFT, padx=5)

        tk.Label(top_frame, text="Baud:", font=("Segoe UI", 10), fg=TEXT_MUTED, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.baud_combo = ttk.Combobox(top_frame, width=8, values=["115200", "230400", "9600"], state="readonly")
        self.baud_combo.set("115200")
        self.baud_combo.pack(side=tk.LEFT, padx=5)

        self.btn_connect = tk.Button(top_frame, text="⚡ Kết Nối", font=("Segoe UI", 10, "bold"),
                                     bg=ACCENT_BLUE, fg="white", activebackground="#2980b9",
                                     relief=tk.FLAT, padx=15, pady=2, command=self._toggle_connection)
        self.btn_connect.pack(side=tk.LEFT, padx=15)

        self.lbl_status = tk.Label(top_frame, text="Chưa kết nối", font=("Segoe UI", 10, "italic"),
                                   fg=ACCENT_RED, bg=BG_CARD)
        self.lbl_status.pack(side=tk.RIGHT, padx=10)

        # 2. Main Content Split (Left: Gauges & Status, Right: Offsets & Instructions)
        content_frame = tk.Frame(self.root, bg=BG_DARK, padx=12, pady=10)
        content_frame.pack(fill=tk.BOTH, expand=True)

        left_pane = tk.Frame(content_frame, bg=BG_DARK)
        left_pane.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(0, 6))

        right_pane = tk.Frame(content_frame, bg=BG_DARK, width=380)
        right_pane.pack(side=tk.RIGHT, fill=tk.BOTH, padx=(6, 0))

        # --- LEFT PANE: 4-Level Calibration Meters ---
        calib_card = tk.LabelFrame(left_pane, text="  TIẾN TRÌNH HIỆU CHUẨN (CALIBRATION STAT)  ",
                                   font=("Segoe UI", 10, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=12, pady=10)
        calib_card.pack(fill=tk.X, pady=(0, 10))

        # 4 Calibration Meter Bars
        self.bars = {}
        self.bar_labels = {}
        meter_data = [
            ("GYR", "Gyroscope (Con quay)", "Đặt xe đứng yên tĩnh trên sàn"),
            ("MAG", "Magnetometer (Từ kế)", "Xoay xe vẽ hình số 8 trong không gian"),
            ("ACC", "Accelerometer (Gia tốc)", "Nghiêng xe theo 6 mặt phẳng (1-2s/mặt)"),
            ("SYS", "System (Toàn hệ thống)", "Tự động đạt khi 3 mục trên hoàn tất")
        ]

        for idx, (key, title, hint) in enumerate(meter_data):
            row = tk.Frame(calib_card, bg=BG_CARD)
            row.pack(fill=tk.X, pady=4)

            name_lbl = tk.Label(row, text=f"{title}:", font=("Segoe UI", 9, "bold"),
                                fg=TEXT_MAIN, bg=BG_CARD, width=22, anchor="w")
            name_lbl.pack(side=tk.LEFT)

            # Canvas progress bar (4 blocks)
            can = tk.Canvas(row, width=160, height=22, bg=BG_CARD_LIGHT, highlightthickness=0)
            can.pack(side=tk.LEFT, padx=8)
            self.bars[key] = can

            val_lbl = tk.Label(row, text="0/3 - Chưa calib", font=("Segoe UI", 9, "bold"),
                               fg=ACCENT_RED, bg=BG_CARD, width=16, anchor="w")
            val_lbl.pack(side=tk.LEFT, padx=5)
            self.bar_labels[key] = val_lbl

        # Live Guide Prompt
        self.guide_box = tk.Label(calib_card, text="👉 Vui lòng kết nối cổng COM để bắt đầu hiệu chuẩn.",
                                  font=("Segoe UI", 10, "bold"), fg=ACCENT_YELLOW, bg=BG_CARD_LIGHT,
                                  padx=10, pady=8, wraplength=480, justify="left", relief=tk.RIDGE)
        self.guide_box.pack(fill=tk.X, pady=(8, 2))

        # --- Attitude Visualizer (Heading Compass + Roll/Pitch Horizon) ---
        vis_card = tk.LabelFrame(left_pane, text="  TƯ THẾ & GÓC XOAY THỜI GIAN THỰC  ",
                                 font=("Segoe UI", 10, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=10, pady=10)
        vis_card.pack(fill=tk.BOTH, expand=True)

        gauges_box = tk.Frame(vis_card, bg=BG_CARD)
        gauges_box.pack(fill=tk.BOTH, expand=True)

        # Compass Canvas
        compass_frame = tk.Frame(gauges_box, bg=BG_CARD)
        compass_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        tk.Label(compass_frame, text="LA BÀN SỐ (HEADING/YAW)", font=("Segoe UI", 9, "bold"),
                 fg=TEXT_MUTED, bg=BG_CARD).pack(pady=(0, 2))
        self.canvas_compass = tk.Canvas(compass_frame, width=190, height=190, bg=BG_CARD, highlightthickness=0)
        self.canvas_compass.pack()
        self.lbl_heading = tk.Label(compass_frame, text="0.00°", font=("Segoe UI", 13, "bold"),
                                    fg=ACCENT_BLUE, bg=BG_CARD)
        self.lbl_heading.pack()

        # Horizon Canvas
        horizon_frame = tk.Frame(gauges_box, bg=BG_CARD)
        horizon_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
        tk.Label(horizon_frame, text="ĐỒNG HỒ ĐỘ NGHIÊNG (ROLL / PITCH)", font=("Segoe UI", 9, "bold"),
                 fg=TEXT_MUTED, bg=BG_CARD).pack(pady=(0, 2))
        self.canvas_horizon = tk.Canvas(horizon_frame, width=190, height=190, bg=BG_CARD, highlightthickness=0)
        self.canvas_horizon.pack()
        self.lbl_roll_pitch = tk.Label(horizon_frame, text="Roll: 0.00° | Pitch: 0.00°", font=("Segoe UI", 10, "bold"),
                                       fg=ACCENT_GREEN, bg=BG_CARD)
        self.lbl_roll_pitch.pack()

        # --- RIGHT PANE: Offsets Manager & NVS ---
        profile_card = tk.LabelFrame(right_pane, text="  QUẢN LÝ CALIBRATION OFFSETS  ",
                                     font=("Segoe UI", 10, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=12, pady=10)
        profile_card.pack(fill=tk.X, pady=(0, 10))

        tk.Label(profile_card, text="Trạng thái Flash NVS ESP32:", font=("Segoe UI", 9),
                 fg=TEXT_MUTED, bg=BG_CARD).grid(row=0, column=0, sticky="w", pady=2)
        self.lbl_nvs_status = tk.Label(profile_card, text="Chưa có dữ liệu", font=("Segoe UI", 9, "bold"),
                                       fg=ACCENT_RED, bg=BG_CARD)
        self.lbl_nvs_status.grid(row=0, column=1, sticky="w", pady=2)

        # Action Buttons
        btn_box = tk.Frame(profile_card, bg=BG_CARD)
        btn_box.grid(row=1, column=0, columnspan=2, sticky="we", pady=(8, 4))

        self.btn_fetch = tk.Button(btn_box, text="📥 1. Đọc 22-Byte Offset từ BNO055", font=("Segoe UI", 9, "bold"),
                                   bg=ACCENT_BLUE, fg="white", activebackground="#2980b9", relief=tk.FLAT,
                                   pady=4, command=self._fetch_offsets)
        self.btn_fetch.pack(fill=tk.X, pady=3)

        self.btn_save_nvs = tk.Button(btn_box, text="💾 2. Ghi đè vào NVS ESP32 (Vĩnh viễn)", font=("Segoe UI", 9, "bold"),
                                      bg=ACCENT_GREEN, fg="white", activebackground="#27ae60", relief=tk.FLAT,
                                      pady=4, command=self._save_to_nvs)
        self.btn_save_nvs.pack(fill=tk.X, pady=3)

        self.btn_export_json = tk.Button(btn_box, text="📁 3. Xuất ra File Profile (.json)", font=("Segoe UI", 9),
                                         bg=BG_CARD_LIGHT, fg=TEXT_MAIN, activebackground=ACCENT_BLUE, relief=tk.FLAT,
                                         pady=3, command=self._export_json)
        self.btn_export_json.pack(fill=tk.X, pady=3)

        self.btn_import_json = tk.Button(btn_box, text="📤 4. Nạp Profile từ File JSON vào Chip", font=("Segoe UI", 9),
                                         bg=BG_CARD_LIGHT, fg=TEXT_MAIN, activebackground=ACCENT_BLUE, relief=tk.FLAT,
                                         pady=3, command=self._import_json)
        self.btn_import_json.pack(fill=tk.X, pady=3)

        self.btn_clear_nvs = tk.Button(btn_box, text="🗑️ Xóa Calibration trong NVS", font=("Segoe UI", 8),
                                       bg=BG_CARD, fg=ACCENT_RED, activebackground=ACCENT_RED, relief=tk.FLAT,
                                       pady=2, command=self._clear_nvs)
        self.btn_clear_nvs.pack(fill=tk.X, pady=(6, 0))

        # Offsets Hex Display Box
        tk.Label(profile_card, text="Dữ liệu 22-byte Offset hiện tại:", font=("Segoe UI", 8),
                 fg=TEXT_MUTED, bg=BG_CARD).grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 2))
        self.txt_offsets = tk.Text(profile_card, height=4, width=38, bg=BG_CARD_LIGHT, fg=TEXT_MAIN,
                                   font=("Consolas", 8), relief=tk.FLAT)
        self.txt_offsets.grid(row=3, column=0, columnspan=2, sticky="we")

        # Serial Log Console
        log_card = tk.LabelFrame(right_pane, text="  NHẬT KÝ SERIAL (LOG)  ",
                                 font=("Segoe UI", 10, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=8, pady=8)
        log_card.pack(fill=tk.BOTH, expand=True)

        self.txt_log = tk.Text(log_card, bg=BG_DARK, fg=TEXT_MUTED, font=("Consolas", 8),
                               relief=tk.FLAT, wrap="word", height=8)
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    def _log(self, msg):
        self.txt_log.insert(tk.END, f"{time.strftime('%H:%M:%S')} {msg}\n")
        self.txt_log.see(tk.END)

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)
            self._log(f"Đã tìm thấy {len(ports)} cổng COM: {', '.join(ports)}")
        else:
            self.port_combo.set("")
            self._log("Không tìm thấy cổng COM nào.")

    def _toggle_connection(self):
        if not self.is_connected:
            port = self.port_combo.get()
            baud = self.baud_combo.get()
            if not port:
                messagebox.showwarning("Chưa chọn cổng", "Vui lòng chọn cổng COM của ESP32!")
                return

            try:
                self.ser = serial.Serial(port, int(baud), timeout=1)
                self.is_connected = True
                self.stop_event.clear()
                self.reader_thread = threading.Thread(target=self._serial_reader, daemon=True)
                self.reader_thread.start()

                self.btn_connect.config(text="❌ Ngắt Kết Nối", bg=ACCENT_RED)
                self.lbl_status.config(text=f"Đã kết nối: {port}", fg=ACCENT_GREEN)
                self._log(f"Đã mở cổng {port} ở {baud} baud.")

                # Handshake
                self._send_cmd("PING")
                self._send_cmd("INFO")
                self._send_cmd("TELEM,1")
            except Exception as e:
                messagebox.showerror("Lỗi kết nối", f"Không thể mở cổng {port}:\n{e}")
        else:
            self._disconnect()

    def _disconnect(self):
        self.stop_event.set()
        if self.ser and self.ser.is_open:
            try:
                self._send_cmd("TELEM,0")
                self.ser.close()
            except:
                pass
        self.ser = None
        self.is_connected = False
        self.btn_connect.config(text="⚡ Kết Nối", bg=ACCENT_BLUE)
        self.lbl_status.config(text="Đã ngắt kết nối", fg=ACCENT_RED)
        self._log("Đã đóng kết nối Serial.")

    def _send_cmd(self, cmd_str):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write((cmd_str + "\n").encode('utf-8'))
            except Exception as e:
                self._log(f"Lỗi gửi lệnh: {e}")

    def _serial_reader(self):
        while not self.stop_event.is_set() and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if line:
                    self.root.after(0, self._process_line, line)
            except Exception as e:
                if not self.stop_event.is_set():
                    self.root.after(0, self._log, f"Lỗi đọc Serial: {e}")
                break

    def _process_line(self, line):
        if line.startswith("BNO,"):
            # Format: BNO,heading,roll,pitch,sys,gyr,acc,mag,saved_nvs
            parts = line.split(',')
            if len(parts) >= 9:
                try:
                    self.heading = float(parts[1])
                    self.roll = float(parts[2])
                    self.pitch = float(parts[3])
                    self.sys_cal = int(parts[4])
                    self.gyr_cal = int(parts[5])
                    self.acc_cal = int(parts[6])
                    self.mag_cal = int(parts[7])
                    self.nvs_saved = (int(parts[8]) == 1)

                    self._update_calib_ui()
                except ValueError:
                    pass
        elif line.startswith("CALIB_DATA,"):
            # Format: CALIB_DATA,b0,b1,b2,...,b21
            parts = line.split(',')[1:]
            if len(parts) == 22:
                self.offsets = [int(p) for p in parts]
                hex_str = " ".join([f"{b:02X}" for b in self.offsets])
                self.txt_offsets.delete("1.0", tk.END)
                self.txt_offsets.insert(tk.END, hex_str)
                self._log(f"Đã nhận 22 byte Offset: {hex_str}")
                messagebox.showinfo("Đã nhận Offset", "Đã lấy 22 bytes hiệu chuẩn từ BNO055 thành công!")
        elif line.startswith("ACK,"):
            self._log(f"ESP32: {line}")
            if "CALIB_SAVED_NVS" in line or "SAVED_NVS" in line:
                self.nvs_saved = True
                self.lbl_nvs_status.config(text="ĐÃ LƯU PROFILE", fg=ACCENT_GREEN)
                messagebox.showinfo("Lưu thành công", "Đã lưu Calibration Offset vĩnh viễn vào Flash NVS!")
            elif "NVS_CLEARED" in line:
                self.nvs_saved = False
                self.lbl_nvs_status.config(text="Đã xoá trống", fg=ACCENT_RED)
        elif line.startswith("READY") or line.startswith("EVT,NVS_LOADED_OK"):
            self._log(f"ESP32: {line}")
            if "NVS_LOADED_OK" in line:
                self.nvs_saved = True
                self.lbl_nvs_status.config(text="ĐÃ LOAD TỪ NVS", fg=ACCENT_GREEN)
        else:
            self._log(f"ESP32: {line}")

    def _update_calib_ui(self):
        # Update progress meters
        calibs = [
            ("SYS", self.sys_cal),
            ("GYR", self.gyr_cal),
            ("ACC", self.acc_cal),
            ("MAG", self.mag_cal)
        ]
        for key, val in calibs:
            can = self.bars[key]
            can.delete("all")
            # Draw 3 segments
            w = 160
            h = 22
            seg_w = (w - 6) / 3
            color = LEVEL_COLORS[val]
            for s in range(3):
                x0 = s * (seg_w + 2) + 2
                x1 = x0 + seg_w
                seg_color = color if s < val else BG_CARD
                can.create_rectangle(x0, 2, x1, h - 2, fill=seg_color, outline="")

            self.bar_labels[key].config(text=LEVEL_TEXTS[val], fg=color)

        # Update NVS label
        if self.nvs_saved:
            self.lbl_nvs_status.config(text="ĐÃ LƯU TRONG FLASH", fg=ACCENT_GREEN)
        else:
            self.lbl_nvs_status.config(text="Chưa lưu NVS", fg=ACCENT_RED)

        # Update Dynamic Guidance Box
        if self.gyr_cal < 3:
            self.guide_box.config(
                text="📍 [BƯỚC 1]: Hãy ĐẶT XE ĐỨNG YÊN HOÀN TOÀN trên mặt phẳng tĩnh trong 2-3 giây để Gyro tự cân bằng (cần đạt 3/3)...",
                fg=ACCENT_ORANGE
            )
        elif self.mag_cal < 3:
            self.guide_box.config(
                text="🔄 [BƯỚC 2]: Hãy NHẤC XE LÊN VÀ XOAY VẼ HÌNH SỐ 8 trong không gian vài vòng để từ kế khử từ trường môi trường (cần đạt 3/3)...",
                fg=ACCENT_YELLOW
            )
        elif self.acc_cal < 3:
            self.guide_box.config(
                text="📐 [BƯỚC 3]: Hãy NGHIÊNG XE LẦN LƯỢT THEO 6 HƯỚNG CHÍNH (úp, ngửa, nghiêng trái, phải, dựng đầu, dựng đuôi) giữ yên 1-2 giây mỗi góc...",
                fg=ACCENT_BLUE
            )
        elif self.sys_cal < 3:
            self.guide_box.config(
                text="⏳ [BƯỚC 4]: Đang chờ hệ thống đồng bộ toàn cục SYS đạt 3/3...",
                fg=ACCENT_YELLOW
            )
        else:
            self.guide_box.config(
                text="🎉 HOÀN THÀNH 100%! BNO055 đã đạt chuẩn 3/3/3/3!\n👉 Hãy nhấn nút '[Đọc 22-Byte Offset]' rồi '[Ghi đè vào NVS ESP32]' để lưu lại vĩnh viễn!",
                fg=ACCENT_GREEN
            )

    def _update_gauges(self):
        # 1. Update text displays
        self.lbl_heading.config(text=f"{self.heading:6.2f}°")
        self.lbl_roll_pitch.config(text=f"Roll: {self.roll:+6.2f}° | Pitch: {self.pitch:+6.2f}°")

        # 2. Draw Compass
        c = self.canvas_compass
        c.delete("all")
        cx, cy, r = 95, 95, 80

        # Dial Circle
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=BG_CARD_LIGHT, width=3)
        c.create_oval(cx - r + 15, cy - r + 15, cx + r - 15, cy + r - 15, outline=BG_CARD_LIGHT, width=1)

        # Cardinal Points (rotate with heading)
        rad = math.radians(self.heading)
        cardinals = [("N", 0, ACCENT_RED), ("E", 90, TEXT_MUTED), ("S", 180, TEXT_MUTED), ("W", 270, TEXT_MUTED)]
        for name, deg, col in cardinals:
            ang = math.radians(deg - self.heading)
            tx = cx + (r - 25) * math.sin(ang)
            ty = cy - (r - 25) * math.cos(ang)
            c.create_text(tx, ty, text=name, font=("Segoe UI", 9, "bold"), fill=col)

        # Needle Pointer (fixed up)
        c.create_line(cx, cy, cx, cy - r + 8, fill=ACCENT_BLUE, width=3, arrow=tk.LAST, arrowshape=(10, 12, 4))
        c.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=ACCENT_BLUE, outline="")

        # 3. Draw Attitude Horizon
        h = self.canvas_horizon
        h.delete("all")
        hx, hy, hr = 95, 95, 80

        # Mask Circle
        h.create_oval(hx - hr, hy - hr, hx + hr, hy + hr, outline=BG_CARD_LIGHT, width=3)

        # Horizon line rotated by Roll and shifted by Pitch
        roll_rad = math.radians(-self.roll)
        pitch_pix = max(-hr + 10, min(hr - 10, self.pitch * 1.5))

        x_span = hr - 5
        x0 = -x_span
        y0 = pitch_pix
        x1 = x_span
        y1 = pitch_pix

        # Rotate line points
        rx0 = hx + x0 * math.cos(roll_rad) - y0 * math.sin(roll_rad)
        ry0 = hy + x0 * math.sin(roll_rad) + y0 * math.cos(roll_rad)
        rx1 = hx + x1 * math.cos(roll_rad) - y1 * math.sin(roll_rad)
        ry1 = hy + x1 * math.sin(roll_rad) + y1 * math.cos(roll_rad)

        h.create_line(rx0, ry0, rx1, ry1, fill=ACCENT_GREEN, width=3)

        # Center Aircraft Symbol
        h.create_line(hx - 25, hy, hx - 8, hy, fill=ACCENT_YELLOW, width=2)
        h.create_line(hx + 8, hy, hx + 25, hy, fill=ACCENT_YELLOW, width=2)
        h.create_oval(hx - 3, hy - 3, hx + 3, hy + 3, fill=ACCENT_YELLOW, outline="")

        # Schedule next animation frame
        self.root.after(40, self._update_gauges)

    # --- Button Commands ---
    def _fetch_offsets(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        self._send_cmd("GET_CALIB")

    def _save_to_nvs(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        self._send_cmd("SAVE_TO_NVS")

    def _clear_nvs(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        if messagebox.askyesno("Xác nhận", "Bạn có chắc muốn xoá Calibration Offsets trong Flash NVS của ESP32?"):
            self._send_cmd("CLEAR_NVS")

    def _export_json(self):
        if not self.offsets:
            messagebox.showwarning("Chưa có Offsets", "Hãy bấm '[Đọc 22-Byte Offset]' từ BNO055 trước khi xuất file!")
            return

        filepath = filedialog.asksaveasfilename(
            defaultextension=".json",
            filetypes=[("JSON Files", "*.json")],
            initialfile=f"bno055_offsets_{time.strftime('%Y%m%d_%H%M%S')}.json",
            title="Lưu BNO055 Calibration Profile"
        )
        if not filepath:
            return

        profile = {
            "sensor": "BNO055",
            "timestamp": time.time(),
            "date": time.strftime("%Y-%m-%d %H:%M:%S"),
            "offsets_hex": [f"0x{b:02X}" for b in self.offsets],
            "offsets_dec": self.offsets,
            "status": {
                "sys": self.sys_cal,
                "gyr": self.gyr_cal,
                "acc": self.acc_cal,
                "mag": self.mag_cal
            }
        }
        try:
            with open(filepath, 'w', encoding='utf-8') as f:
                json.dump(profile, f, indent=2)
            self._log(f"Đã xuất profile ra: {filepath}")
            messagebox.showinfo("Thành công", f"Đã lưu profile thành công vào:\n{filepath}")
        except Exception as e:
            messagebox.showerror("Lỗi lưu file", str(e))

    def _import_json(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return

        filepath = filedialog.askopenfilename(
            filetypes=[("JSON Files", "*.json")],
            title="Chọn BNO055 Calibration Profile (.json)"
        )
        if not filepath:
            return

        try:
            with open(filepath, 'r', encoding='utf-8') as f:
                profile = json.load(f)

            raw_offsets = profile.get("offsets_dec", [])
            if len(raw_offsets) != 22:
                messagebox.showerror("Lỗi Profile", "File JSON không hợp lệ (cần đúng 22 bytes offset)!")
                return

            cmd = "SET_CALIB," + ",".join(str(b) for b in raw_offsets)
            self._send_cmd(cmd)
            self._log(f"Đang nạp 22 bytes từ file {os.path.basename(filepath)} vào ESP32...")
        except Exception as e:
            messagebox.showerror("Lỗi đọc file", str(e))

def main():
    root = tk.Tk()
    app = BNO055CalibGUI(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app._disconnect(), root.destroy()))
    root.mainloop()

if __name__ == "__main__":
    main()
