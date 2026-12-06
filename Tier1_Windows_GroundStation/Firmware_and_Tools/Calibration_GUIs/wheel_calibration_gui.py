#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
AGV 4-WHEEL MECANUM ADVANCED CALIBRATION & MOTION STUDIO
================================================================================
- Hệ tọa độ Oxy chuẩn xe:
    + Chiều tiến (sau xe nhìn tới trước): Trục DƯƠNG của Y (+Y = 0°)
    + Chiều ngang (từ trái nhìn sang phải): Trục DƯƠNG của X (+X = +90°)
- CƠ CHẾ ĐẶT HƯỚNG Y+ ĐA VỊ TRÍ ĐỊA LÝ (DYNAMIC MULTI-LOCATION CALIBRATION):
    + Khi mang xe sang phòng mới / sân thi đấu mới / địa điểm mới:
      Bấm 1 nút [🎯 ĐẶT HƯỚNG XE HIỆN TẠI LÀM TRỤC TIẾN +Y (0.00°)] là xong ngay!
    + Nhập góc tùy ý: Ô nhập góc mốc Y+ (0 - 360°) với nút [Áp Dụng].
    + Vi chỉnh góc: Các nút xoay ±1°, ±10°, ±90° hoặc click trực tiếp lên vòng tọa độ Oxy.
    + Quản lý Profile Địa Điểm: Lưu & chuyển đổi linh hoạt (Phòng Lab, Sân 1, Sân 2...).
    + Khởi động lại giao diện: Tự động nạp mốc đã lưu, hiển thị đúng góc xe và mũi tên Oxy.
    + Tự động đồng bộ góc mốc Y+ xuống Flash NVS của ESP32 qua lệnh SET_REF_YAW.
- Nút 1-click xuất toàn bộ thông số Calib (Cơ khí, Xung, Trượt, Vector, IMU) ra JSON.
- Logic điều khiển 4 bánh chuẩn 100% theo robot_4wheel_uart_debug.
================================================================================
"""

import sys
import os
import time
import math
import threading
import json
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Vui lòng cài đặt pyserial: pip install pyserial")
    sys.exit(1)

# Color Scheme (Modern Dark Industrial Theme)
BG_DARK = "#181a20"
BG_CARD = "#232630"
BG_CARD_LIGHT = "#2c303e"
ACCENT_BLUE = "#3498db"
ACCENT_GREEN = "#2ecc71"
ACCENT_ORANGE = "#e67e22"
ACCENT_RED = "#e74c3c"
ACCENT_PURPLE = "#9b59b6"
ACCENT_YELLOW = "#f1c40f"
TEXT_MAIN = "#f5f6fa"
TEXT_MUTED = "#8c92a4"

PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(PROJECT_DIR, "robot_heading_reference.json")
FULL_CALIB_FILE = os.path.join(PROJECT_DIR, "robot_calibration_complete.json")

class MecanumStudio:
    def __init__(self, root):
        self.root = root
        self.root.title("AGV 4-Wheel Mecanum & IMU Calibration Studio — Hệ Trục Oxy (+Y Hướng Tiến)")
        self.root.geometry("1180x840")
        self.root.minsize(1080, 750)
        self.root.configure(bg=BG_DARK)

        # Serial State
        self.ser = None
        self.is_connected = False
        self.stop_event = threading.Event()
        self.reader_thread = None

        # Telemetry State
        self.counts = [0, 0, 0, 0] # FL, FR, RL, RR
        self.heading = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.current_mode = 0

        # Rate tracking
        self.last_heading = 0.0
        self.last_imu_time = time.time()
        self.gyro_z = 0.0

        # Telemetry Hz & Streaming State
        self.telem_count = 0
        self.last_hz_time = time.time()
        self.telem_hz = 0.0
        self.is_streaming_motors = False
        self.stream_thread = None

        # Calibration Reference Database (Multi-Location)
        self.location_profiles = {}
        self.current_location_name = "Vị Trí Hiện Tại"
        self.yaw_reference_zero = 0.0
        self._load_all_profiles()

        # Calibration Constants
        self.cpr = 1320.0
        self.counts_per_m = 5173.75
        self.wheel_diam_m = 0.080
        self.track_width_m = 0.190
        self.wheelbase_m = 0.160
        self.trims = [1.0087, 1.0056, 0.9956, 0.9903]

        # Build UI
        self._build_header()
        self._build_main_layout()
        self._refresh_ports()

        # Periodic Loop
        self.root.after(40, self._ui_periodic_update)

    # --- PROFILE & REFERENCE DATABASE ---
    def _load_all_profiles(self):
        if os.path.exists(CONFIG_FILE):
            try:
                with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                    data = json.load(f)
                    self.location_profiles = data.get("profiles", {})
                    self.current_location_name = data.get("active_profile", "Vị Trí Hiện Tại")
                    if self.current_location_name in self.location_profiles:
                        self.yaw_reference_zero = float(self.location_profiles[self.current_location_name].get("reference_base_yaw", 0.0))
                    elif "reference_base_yaw" in data:
                        self.yaw_reference_zero = float(data.get("reference_base_yaw", 0.0))
            except Exception as e:
                print("Lỗi đọc config:", e)

        if not self.location_profiles:
            self.location_profiles["Vị Trí Hiện Tại"] = {
                "reference_base_yaw": self.yaw_reference_zero,
                "description": "Vị trí hoạt động hiện tại",
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")
            }

    def _save_profiles_to_disk(self):
        data = {
            "project": "4-Wheel Mecanum AGV Multi-Location Coordinate Reference",
            "active_profile": self.current_location_name,
            "profiles": self.location_profiles,
            "coordinate_convention": {
                "forward": "+Y (0.00 deg) - Nhìn từ sau xe tới trước",
                "right": "+X (+90.00 deg) - Nhìn từ trái sang phải",
                "backward": "-Y (180.00 deg)",
                "left": "-X (-90.00 deg)"
            }
        }
        try:
            with open(CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2, ensure_ascii=False)
            self._log(f"💾 Đã lưu Profile '{self.current_location_name}' (Mốc: {self.yaw_reference_zero:.2f}°) vào {CONFIG_FILE}")
        except Exception as e:
            messagebox.showerror("Lỗi lưu file", str(e))

    # --- TOP HEADER BAR ---
    def _build_header(self):
        hdr = tk.Frame(self.root, bg=BG_CARD, padx=15, pady=8)
        hdr.pack(fill=tk.X, side=tk.TOP)

        title = tk.Label(hdr, text="AGV MECANUM CALIBRATION STUDIO", font=("Segoe UI", 13, "bold"),
                         fg=ACCENT_BLUE, bg=BG_CARD)
        title.pack(side=tk.LEFT, padx=(0, 15))

        tk.Label(hdr, text="Cổng COM:", font=("Segoe UI", 9), fg=TEXT_MUTED, bg=BG_CARD).pack(side=tk.LEFT, padx=3)
        self.port_combo = ttk.Combobox(hdr, width=10, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=3)

        btn_ref = tk.Button(hdr, text="🔄", font=("Segoe UI", 8), bg=BG_CARD_LIGHT, fg=TEXT_MAIN,
                            relief=tk.FLAT, command=self._refresh_ports)
        btn_ref.pack(side=tk.LEFT, padx=2)

        self.btn_connect = tk.Button(hdr, text="⚡ Kết Nối", font=("Segoe UI", 9, "bold"),
                                     bg=ACCENT_BLUE, fg="white", activebackground="#2980b9",
                                     relief=tk.FLAT, padx=12, pady=2, command=self._toggle_connection)
        self.btn_connect.pack(side=tk.LEFT, padx=8)

        # 1-Click Export JSON
        btn_export = tk.Button(hdr, text="📁 XUẤT FILE JSON CALIB", font=("Segoe UI", 9, "bold"),
                               bg=ACCENT_PURPLE, fg="white", activebackground="#8e44ad",
                               relief=tk.FLAT, padx=12, pady=2, command=self._export_full_calibration_json)
        btn_export.pack(side=tk.LEFT, padx=10)

        # Emergency STOP
        self.btn_stop = tk.Button(hdr, text="🛑 DỪNG KHẨN CẤP", font=("Segoe UI", 9, "bold"),
                                  bg=ACCENT_RED, fg="white", activebackground="#c0392b",
                                  relief=tk.FLAT, padx=12, pady=2, command=self._emergency_stop)
        self.btn_stop.pack(side=tk.LEFT, padx=10)

        self.lbl_conn_status = tk.Label(hdr, text="Chưa kết nối", font=("Segoe UI", 9, "bold"),
                                        fg=ACCENT_RED, bg=BG_CARD)
        self.lbl_conn_status.pack(side=tk.RIGHT, padx=(4, 10))

        self.lbl_mode = tk.Label(hdr, text="Chế độ: --", font=("Segoe UI", 9, "bold"),
                                 fg=TEXT_MUTED, bg=BG_CARD)
        self.lbl_mode.pack(side=tk.RIGHT, padx=6)

        self.lbl_hz = tk.Label(hdr, text="TELEM: -- Hz", font=("Consolas", 9, "bold"),
                               fg=TEXT_MUTED, bg=BG_CARD)
        self.lbl_hz.pack(side=tk.RIGHT, padx=6)

    # --- MAIN CONTENT LAYOUT ---
    def _build_main_layout(self):
        container = tk.Frame(self.root, bg=BG_DARK, padx=10, pady=8)
        container.pack(fill=tk.BOTH, expand=True)

        # Left Column: Dashboard (Encoders + Dynamic Oxy Heading Manager)
        left_col = tk.Frame(container, bg=BG_DARK, width=500)
        left_col.pack(side=tk.LEFT, fill=tk.BOTH, padx=(0, 6))

        # Right Column: Motion & Calibration Test Suites
        right_col = tk.Frame(container, bg=BG_DARK)
        right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=(6, 0))

        self._build_dashboard(left_col)
        self._build_calibration_suite(right_col)

    def _build_dashboard(self, parent):
        # 1. 4 Wheel Cards
        wh_box = tk.LabelFrame(parent, text="  TRẠNG THÁI 4 ENCODER BÁNH XE  ", font=("Segoe UI", 10, "bold"),
                               fg=TEXT_MAIN, bg=BG_CARD, padx=8, pady=5)
        wh_box.pack(fill=tk.X, pady=(0, 6))

        grid = tk.Frame(wh_box, bg=BG_CARD)
        grid.pack(fill=tk.X)

        self.lbl_counts = {}
        self.lbl_revs = {}
        self.lbl_dists = {}

        wheels = [("FL", "Trước Trái", 0, 0), ("FR", "Trước Phải", 0, 1),
                  ("RL", "Sau Trái", 1, 0),   ("RR", "Sau Phải", 1, 1)]

        for key, name, r, c in wheels:
            card = tk.Frame(grid, bg=BG_CARD_LIGHT, padx=6, pady=4, relief=tk.RIDGE)
            card.grid(row=r, column=c, padx=3, pady=3, sticky="nsew")
            grid.grid_columnconfigure(c, weight=1)

            tk.Label(card, text=f"Bánh {key} ({name})", font=("Segoe UI", 9, "bold"),
                     fg=ACCENT_BLUE if "L" in key else ACCENT_ORANGE, bg=BG_CARD_LIGHT).pack(anchor="w")

            cnt_lbl = tk.Label(card, text="0 xung", font=("Consolas", 11, "bold"), fg=TEXT_MAIN, bg=BG_CARD_LIGHT)
            cnt_lbl.pack(anchor="w")
            self.lbl_counts[key] = cnt_lbl

            rev_lbl = tk.Label(card, text="0.00 vòng", font=("Segoe UI", 8), fg=TEXT_MUTED, bg=BG_CARD_LIGHT)
            rev_lbl.pack(anchor="w")
            self.lbl_revs[key] = rev_lbl

            dst_lbl = tk.Label(card, text="0.000 m", font=("Segoe UI", 8, "bold"), fg=ACCENT_GREEN, bg=BG_CARD_LIGHT)
            dst_lbl.pack(anchor="w")
            self.lbl_dists[key] = dst_lbl

        btn_zero = tk.Button(wh_box, text="🔄 Reset Về 0 (Zero Encoders)", font=("Segoe UI", 8, "bold"),
                             bg=BG_CARD_LIGHT, fg=TEXT_MAIN, activebackground=ACCENT_BLUE,
                             relief=tk.FLAT, pady=2, command=self._zero_encoders)
        btn_zero.pack(fill=tk.X, pady=(4, 0))

        # 2. DYNAMIC HEADING & OXY COORDINATE MANAGER (ĐA VỊ TRÍ ĐỊA LÝ)
        coord_box = tk.LabelFrame(parent, text="  CÀI ĐẶT HỆ TỌA ĐỘ OXY & MỐC HƯỚNG TIẾN +Y (ĐA VỊ TRÍ)  ",
                                  font=("Segoe UI", 10, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=8, pady=6)
        coord_box.pack(fill=tk.BOTH, expand=True)

        # Profile Location Bar
        loc_bar = tk.Frame(coord_box, bg=BG_CARD)
        loc_bar.pack(fill=tk.X, pady=(0, 4))

        tk.Label(loc_bar, text="Vị trí / Địa điểm:", font=("Segoe UI", 9, "bold"),
                 fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(0, 4))

        self.loc_combo = ttk.Combobox(loc_bar, width=15, values=list(self.location_profiles.keys()))
        self.loc_combo.set(self.current_location_name)
        self.loc_combo.pack(side=tk.LEFT, padx=2)
        self.loc_combo.bind("<<ComboboxSelected>>", self._on_location_selected)

        btn_add_loc = tk.Button(loc_bar, text="➕ Mới", font=("Segoe UI", 8, "bold"),
                                bg=BG_CARD_LIGHT, fg=ACCENT_GREEN, activebackground=ACCENT_GREEN,
                                relief=tk.FLAT, padx=5, pady=1, command=self._add_location_dialog)
        btn_add_loc.pack(side=tk.LEFT, padx=2)

        btn_save_loc = tk.Button(loc_bar, text="💾 Lưu", font=("Segoe UI", 8, "bold"),
                                 bg=BG_CARD_LIGHT, fg=TEXT_MAIN, activebackground=ACCENT_BLUE,
                                 relief=tk.FLAT, padx=5, pady=1, command=self._save_location_button)
        btn_save_loc.pack(side=tk.LEFT, padx=2)

        btn_del_loc = tk.Button(loc_bar, text="🗑️", font=("Segoe UI", 8),
                                bg=BG_CARD_LIGHT, fg=ACCENT_RED, activebackground=ACCENT_RED,
                                relief=tk.FLAT, padx=4, pady=1, command=self._delete_location_button)
        btn_del_loc.pack(side=tk.LEFT, padx=1)

        # Primary Big Action Button: Set Current Heading as Y+ (0, 0)
        btn_set_fwd = tk.Button(coord_box, text="🎯 ĐẶT HƯỚNG XE HIỆN TẠI LÀM TRỤC TIẾN +Y (0.00°)",
                                font=("Segoe UI", 10, "bold"), bg=ACCENT_GREEN, fg="white",
                                activebackground="#27ae60", relief=tk.FLAT, pady=5,
                                command=self._set_current_as_y_positive)
        btn_set_fwd.pack(fill=tk.X, pady=(2, 4))

        # Real-time Telemetry Status
        info_frame = tk.Frame(coord_box, bg=BG_CARD_LIGHT, padx=6, pady=4, relief=tk.RIDGE)
        info_frame.pack(fill=tk.X, pady=(0, 4))

        r1 = tk.Frame(info_frame, bg=BG_CARD_LIGHT)
        r1.pack(fill=tk.X)
        tk.Label(r1, text="Góc So Với Y+:", font=("Segoe UI", 9, "bold"),
                 fg=TEXT_MUTED, bg=BG_CARD_LIGHT, width=14, anchor="w").pack(side=tk.LEFT)
        self.lbl_yaw_rel = tk.Label(r1, text="0.00°", font=("Segoe UI", 12, "bold"),
                                    fg=ACCENT_YELLOW, bg=BG_CARD_LIGHT, width=10, anchor="w")
        self.lbl_yaw_rel.pack(side=tk.LEFT)
        self.lbl_vector = tk.Label(r1, text="Vector: X=+0.00, Y=+1.00", font=("Consolas", 9, "bold"),
                                   fg=ACCENT_GREEN, bg=BG_CARD_LIGHT)
        self.lbl_vector.pack(side=tk.RIGHT)

        r2 = tk.Frame(info_frame, bg=BG_CARD_LIGHT)
        r2.pack(fill=tk.X, pady=(2, 0))
        self.lbl_status_text = tk.Label(r2, text="🟢 Xe đang chỉ thẳng trục tiến (+Y)", font=("Segoe UI", 9, "bold"),
                                        fg=ACCENT_GREEN, bg=BG_CARD_LIGHT)
        self.lbl_status_text.pack(side=tk.LEFT)
        self.lbl_raw_heading = tk.Label(r2, text="La bàn gốc: 0.0°", font=("Segoe UI", 8),
                                        fg=TEXT_MUTED, bg=BG_CARD_LIGHT)
        self.lbl_raw_heading.pack(side=tk.RIGHT)

        # Row: Direct angle input for Y+ reference
        ang_row = tk.Frame(coord_box, bg=BG_CARD)
        ang_row.pack(fill=tk.X, pady=(2, 2))

        tk.Label(ang_row, text="Góc mốc Y+ (0-360°):", font=("Segoe UI", 8, "bold"),
                 fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(0, 2))

        self.ent_ref_angle = ttk.Entry(ang_row, width=7)
        self.ent_ref_angle.insert(0, f"{self.yaw_reference_zero:.1f}")
        self.ent_ref_angle.pack(side=tk.LEFT, padx=3)

        btn_apply_ang = tk.Button(ang_row, text="✔️ Áp Dụng", font=("Segoe UI", 8, "bold"),
                                  bg=ACCENT_BLUE, fg="white", activebackground="#2980b9",
                                  relief=tk.FLAT, padx=6, pady=1, command=self._apply_custom_reference_angle)
        btn_apply_ang.pack(side=tk.LEFT, padx=2)

        btn_raw = tk.Button(ang_row, text="🌐 Bỏ Mốc (North)", font=("Segoe UI", 8), bg=BG_CARD_LIGHT, fg=TEXT_MUTED,
                            relief=tk.FLAT, padx=4, pady=1, command=self._reset_to_raw)
        btn_raw.pack(side=tk.RIGHT)

        # Interactive Heading Tuning Tool (Nút vi chỉnh mốc Y+)
        tune_frame = tk.Frame(coord_box, bg=BG_CARD)
        tune_frame.pack(fill=tk.X, pady=2)

        tk.Label(tune_frame, text="Vi chỉnh mốc:", font=("Segoe UI", 8), fg=TEXT_MUTED, bg=BG_CARD).pack(side=tk.LEFT, padx=(0, 2))

        # Quick turn buttons
        step_btns = [
            ("↶ -90°", -90.0), ("↶ -10°", -10.0), ("↶ -1°", -1.0),
            ("↷ +1°", +1.0),   ("↷ +10°", +10.0),  ("↷ +90°", +90.0)
        ]
        for t, val in step_btns:
            b = tk.Button(tune_frame, text=t, font=("Segoe UI", 8), bg=BG_CARD_LIGHT, fg=TEXT_MAIN,
                          activebackground=ACCENT_BLUE, relief=tk.FLAT, padx=4, pady=1,
                          command=lambda v=val: self._adjust_reference_angle(v))
            b.pack(side=tk.LEFT, padx=1)

        # Checkbox Closed-loop Heading Lock
        self.var_heading_lock = tk.BooleanVar(value=False)
        chk_lock = tk.Checkbutton(coord_box, text="🔒 KHÓA HƯỚNG MŨI XE (HEADING LOCK) — CHỐNG LỆCH ĐI THẲNG",
                                  variable=self.var_heading_lock, font=("Segoe UI", 9, "bold"),
                                  fg=ACCENT_GREEN, bg=BG_CARD, selectcolor=BG_CARD_LIGHT,
                                  activebackground=BG_CARD, command=self._toggle_heading_lock)
        chk_lock.pack(anchor="w", pady=(3, 2))

        # Dynamic 2D Cartesian Coordinate Visualizer (+Y UP, +X RIGHT)
        self.can_visualizer = tk.Canvas(coord_box, width=240, height=190, bg=BG_DARK, highlightthickness=1,
                                        highlightbackground=BG_CARD_LIGHT)
        self.can_visualizer.pack(fill=tk.BOTH, expand=True, pady=2)
        # Allow user to click directly on canvas to point target Y+ direction!
        self.can_visualizer.bind("<Button-1>", self._on_canvas_click)

    # --- CALIBRATION SUITE NOTEBOOK ---
    def _build_calibration_suite(self, parent):
        notebook = ttk.Notebook(parent)
        notebook.pack(fill=tk.BOTH, expand=True)

        # Tab 1: Manual Jogpad (Move first so it's most accessible)
        tab_jog = tk.Frame(notebook, bg=BG_CARD, padx=12, pady=10)
        notebook.add(tab_jog, text=" 🎮 1. Điều Khiển Jogpad (Chuẩn debug) ")
        self._build_tab_jog(tab_jog)

        # Tab 2: Linear Distance & Slip Scale
        tab_dist = tk.Frame(notebook, bg=BG_CARD, padx=12, pady=10)
        notebook.add(tab_dist, text=" 📏 2. Test Chạy 1m (Đo độ trượt) ")
        self._build_tab_dist(tab_dist)

        # Tab 3: CPR Verification
        tab_cpr = tk.Frame(notebook, bg=BG_CARD, padx=12, pady=10)
        notebook.add(tab_cpr, text=" 🎯 3. Test CPR (Quay N vòng) ")
        self._build_tab_cpr(tab_cpr)

        # Tab 4: Rotation
        tab_rot = tk.Frame(notebook, bg=BG_CARD, padx=12, pady=10)
        notebook.add(tab_rot, text=" 🔄 4. Test Xoay Góc ")
        self._build_tab_rot(tab_rot)

        # Tab 5: ROS 2 Direct Motors & Watchdog Test
        tab_ros = tk.Frame(notebook, bg=BG_CARD, padx=12, pady=10)
        notebook.add(tab_ros, text=" 🤖 5. Test ROS 2 (MOTORS) ")
        self._build_tab_ros(tab_ros)

        # Bottom Log Frame
        log_box = tk.LabelFrame(parent, text="  NHẬT KÝ HOẠT ĐỘNG (LOG)  ", font=("Segoe UI", 9, "bold"),
                                fg=TEXT_MAIN, bg=BG_CARD, padx=8, pady=4)
        log_box.pack(fill=tk.X, pady=(6, 0))

        self.txt_log = tk.Text(log_box, height=5, bg=BG_DARK, fg=TEXT_MUTED, font=("Consolas", 8),
                               relief=tk.FLAT, wrap="word")
        self.txt_log.pack(fill=tk.BOTH, expand=True)

    # --- TAB 1: JOGPAD (STRICTLY FROM robot_4wheel_uart_debug) ---
    def _build_tab_jog(self, parent):
        tk.Label(parent, text="BÀN PHÍM ĐIỀU KHIỂN ROBOT CHUẨN ĐỘNG HỌC (robot_4wheel_uart_debug)",
                 font=("Segoe UI", 10, "bold"), fg=ACCENT_BLUE, bg=BG_CARD).pack(anchor="w", pady=(0, 6))

        jog_box = tk.Frame(parent, bg=BG_CARD)
        jog_box.pack(pady=4)

        # 3x3 Layout with exact directional vectors from robot_4wheel_uart_debug
        btn_cfg = [
            ("🔄 Quay Trái (CCW)", "ROT_L", 0, 0), ("⬆️ TIẾN (+Y)", "FWD", 0, 1),       ("🔄 Quay Phải (CW)", "ROT_R", 0, 2),
            ("⬅️ Dạt Trái (-X)", "LEFT", 1, 0),    ("⏹️ DỪNG", "STOP", 1, 1),            ("➡️ Dạt Phải (+X)", "RIGHT", 1, 2),
            ("", "", 2, 0),                        ("⬇️ LÙI (-Y)", "BACK", 2, 1),       ("", "", 2, 2)
        ]

        for text, cmd_dir, r, c in btn_cfg:
            if not text:
                continue
            is_stop = (cmd_dir == "STOP")
            color = ACCENT_RED if is_stop else BG_CARD_LIGHT
            btn = tk.Button(jog_box, text=text, font=("Segoe UI", 9, "bold"), bg=color, fg=TEXT_MAIN,
                            activebackground=ACCENT_BLUE, relief=tk.FLAT, width=16, height=2,
                            command=lambda d=cmd_dir: self._send_jog(d))
            btn.grid(row=r, column=c, padx=5, pady=5)

        # Speed Slider & Floor Presets
        spd_frame = tk.Frame(parent, bg=BG_CARD)
        spd_frame.pack(fill=tk.X, pady=(10, 0))
        tk.Label(spd_frame, text="Tốc độ (%):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT)
        self.slider_speed = tk.Scale(spd_frame, from_=20, to=100, orient=tk.HORIZONTAL, bg=BG_CARD,
                                     fg=TEXT_MAIN, highlightthickness=0, troughcolor=BG_CARD_LIGHT, length=200)
        self.slider_speed.set(35)
        self.slider_speed.pack(side=tk.LEFT, padx=6)

        # Quick Floor Friction Presets
        presets = [("Thẳng (25%)", 25), ("Xoay (42%)", 42), ("Dạt (65%)", 65)]
        for lbl, val in presets:
            btn_p = tk.Button(spd_frame, text=lbl, font=("Segoe UI", 8, "bold"),
                              bg=BG_CARD_LIGHT, fg=TEXT_MAIN, relief=tk.FLAT, padx=6, pady=2,
                              command=lambda v=val: self.slider_speed.set(v))
            btn_p.pack(side=tk.LEFT, padx=3)

        btn_quick_stream = tk.Button(spd_frame, text="🚀 Test Stream MOTORS 1s", font=("Segoe UI", 8, "bold"),
                                     bg=ACCENT_PURPLE, fg="white", activebackground="#8e44ad",
                                     relief=tk.FLAT, padx=6, pady=2,
                                     command=self._quick_stream_test_tab1)
        btn_quick_stream.pack(side=tk.LEFT, padx=6)

    # --- TAB 2: DISTANCE & SLIP ---
    def _build_tab_dist(self, parent):
        tk.Label(parent, text="HIỆU CHUẨN KHOẢNG CÁCH CHẠY THẲNG THEO TRỤC +Y & ĐỘ TRƯỢT", font=("Segoe UI", 10, "bold"),
                 fg=ACCENT_BLUE, bg=BG_CARD).pack(anchor="w", pady=(0, 6))

        row = tk.Frame(parent, bg=BG_CARD)
        row.pack(fill=tk.X, pady=4)

        tk.Label(row, text="Quãng đường (m):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT)
        self.ent_dist_val = ttk.Entry(row, width=6)
        self.ent_dist_val.insert(0, "1.0")
        self.ent_dist_val.pack(side=tk.LEFT, padx=6)

        tk.Label(row, text="Tốc độ (%):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.ent_dist_speed = ttk.Entry(row, width=5)
        self.ent_dist_speed.insert(0, "35")
        self.ent_dist_speed.pack(side=tk.LEFT, padx=4)

        btn_fwd = tk.Button(row, text="⬆️ Chạy Tiến (+Y)", font=("Segoe UI", 9, "bold"),
                            bg=ACCENT_BLUE, fg="white", activebackground="#2980b9",
                            relief=tk.FLAT, padx=10, pady=2, command=lambda: self._run_dist_test(+1))
        btn_fwd.pack(side=tk.LEFT, padx=8)

        btn_back = tk.Button(row, text="⬇️ Chạy Lùi (-Y)", font=("Segoe UI", 9, "bold"),
                             bg=BG_CARD_LIGHT, fg=TEXT_MAIN, activebackground=ACCENT_BLUE,
                             relief=tk.FLAT, padx=10, pady=2, command=lambda: self._run_dist_test(-1))
        btn_back.pack(side=tk.LEFT, padx=4)

        self.lbl_dist_result = tk.Label(parent, text="Chưa có dữ liệu chạy test 1m.", font=("Consolas", 9),
                                        fg=ACCENT_YELLOW, bg=BG_CARD_LIGHT, padx=10, pady=8, justify="left", relief=tk.RIDGE)
        self.lbl_dist_result.pack(fill=tk.X, pady=8)

        btn_save_calib = tk.Button(parent, text="💾 Ghi Đè Hệ Số Scale & Trim Vào NVS ESP32", font=("Segoe UI", 9, "bold"),
                                   bg=ACCENT_GREEN, fg="white", activebackground="#27ae60",
                                   relief=tk.FLAT, pady=4, command=self._save_scale_to_nvs)
        btn_save_calib.pack(fill=tk.X, pady=2)

    # --- TAB 3: CPR ---
    def _build_tab_cpr(self, parent):
        tk.Label(parent, text="KIỂM CHỨNG SỐ XUNG / 1 VÒNG QUAY (CPR) TỪNG BÁNH", font=("Segoe UI", 10, "bold"),
                 fg=ACCENT_BLUE, bg=BG_CARD).pack(anchor="w", pady=(0, 6))

        row1 = tk.Frame(parent, bg=BG_CARD)
        row1.pack(fill=tk.X, pady=4)

        tk.Label(row1, text="Bánh cần quay:", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT)
        self.combo_cpr_wheel = ttk.Combobox(row1, width=8, values=["ALL", "FL", "FR", "RL", "RR"], state="readonly")
        self.combo_cpr_wheel.set("ALL")
        self.combo_cpr_wheel.pack(side=tk.LEFT, padx=6)

        tk.Label(row1, text="Số vòng:", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.ent_cpr_turns = ttk.Entry(row1, width=6)
        self.ent_cpr_turns.insert(0, "7.0")
        self.ent_cpr_turns.pack(side=tk.LEFT, padx=4)

        tk.Label(row1, text="Tốc độ (%):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.ent_cpr_speed = ttk.Entry(row1, width=5)
        self.ent_cpr_speed.insert(0, "35")
        self.ent_cpr_speed.pack(side=tk.LEFT, padx=4)

        btn_run = tk.Button(row1, text="▶️ Chạy Test CPR", font=("Segoe UI", 9, "bold"),
                            bg=ACCENT_GREEN, fg="white", activebackground="#27ae60",
                            relief=tk.FLAT, padx=12, pady=2, command=self._run_cpr_test)
        btn_run.pack(side=tk.LEFT, padx=12)

        self.lbl_cpr_result = tk.Label(parent, text="Chưa có dữ liệu chạy test.", font=("Consolas", 9),
                                       fg=ACCENT_YELLOW, bg=BG_CARD_LIGHT, padx=10, pady=8, justify="left", relief=tk.RIDGE)
        self.lbl_cpr_result.pack(fill=tk.X, pady=10)

    # --- TAB 4: ROTATION ---
    def _build_tab_rot(self, parent):
        tk.Label(parent, text="KIỂM CHỨNG XOAY GÓC TẠI CHỖ THEO HỆ TRỤC OXY", font=("Segoe UI", 10, "bold"),
                 fg=ACCENT_BLUE, bg=BG_CARD).pack(anchor="w", pady=(0, 6))

        btn_frame = tk.Frame(parent, bg=BG_CARD)
        btn_frame.pack(fill=tk.X, pady=6)

        rots = [("+90° (Sang Phải +X)", 90), ("-90° (Sang Trái -X)", -90),
                ("180° (Quay Đầu -Y)", 180), ("360° (1 Vòng tròn)", 360)]
        for text, deg in rots:
            b = tk.Button(btn_frame, text=text, font=("Segoe UI", 9, "bold"), bg=BG_CARD_LIGHT, fg=TEXT_MAIN,
                          activebackground=ACCENT_BLUE, relief=tk.FLAT, padx=8, pady=4,
                          command=lambda d=deg: self._run_rotate_test(d))
            b.pack(side=tk.LEFT, padx=4)

    # --- TAB 5: ROS 2 PROTOCOL & WATCHDOG VERIFICATION ---
    def _build_tab_ros(self, parent):
        tk.Label(parent, text="KIỂM THỬ GIAO THỨC ROS 2: LỆNH 'MOTORS' & WATCHDOG 400MS",
                 font=("Segoe UI", 10, "bold"), fg=ACCENT_BLUE, bg=BG_CARD).pack(anchor="w", pady=(0, 6))

        # Card 1: 20Hz Stream Test
        stream_card = tk.LabelFrame(parent, text="  1. BẮN LUỒNG LỆNH STREAM 20Hz (MÔ PHỎNG ROS 2 BASE NODE)  ",
                                    font=("Segoe UI", 9, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=10, pady=8)
        stream_card.pack(fill=tk.X, pady=(0, 10))

        row1 = tk.Frame(stream_card, bg=BG_CARD)
        row1.pack(fill=tk.X, pady=4)

        tk.Label(row1, text="Hướng di chuyển:", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT)
        self.combo_ros_dir = ttk.Combobox(row1, width=16, state="readonly", values=[
            "Tiến (+Y)", "Lùi (-Y)", "Dạt Trái (-X)", "Dạt Phải (+X)", "Xoay CW (+Yaw)", "Xoay CCW (-Yaw)"
        ])
        self.combo_ros_dir.set("Tiến (+Y)")
        self.combo_ros_dir.pack(side=tk.LEFT, padx=6)

        tk.Label(row1, text="Tốc độ (%):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.ent_ros_speed = ttk.Entry(row1, width=5)
        self.ent_ros_speed.insert(0, "30")
        self.ent_ros_speed.pack(side=tk.LEFT, padx=4)

        tk.Label(row1, text="Thời gian (s):", font=("Segoe UI", 9), fg=TEXT_MAIN, bg=BG_CARD).pack(side=tk.LEFT, padx=(10, 2))
        self.combo_ros_dur = ttk.Combobox(row1, width=6, state="readonly", values=["0.5", "1.0", "1.5", "2.0"])
        self.combo_ros_dur.set("1.0")
        self.combo_ros_dur.pack(side=tk.LEFT, padx=4)

        self.btn_ros_stream = tk.Button(row1, text="🚀 BẮT ĐẦU STREAM 20Hz", font=("Segoe UI", 9, "bold"),
                                        bg=ACCENT_GREEN, fg="white", activebackground="#27ae60",
                                        relief=tk.FLAT, padx=10, pady=2, command=self._start_ros_stream_test)
        self.btn_ros_stream.pack(side=tk.LEFT, padx=10)

        self.lbl_ros_stream_status = tk.Label(stream_card,
                                              text="Sẵn sàng test luồng lệnh MOTORS (ESP32 sẽ tự phanh sau 400ms khi ngừng stream).",
                                              font=("Segoe UI", 9, "italic"), fg=TEXT_MUTED, bg=BG_CARD)
        self.lbl_ros_stream_status.pack(anchor="w", pady=(4, 0))

        # Card 2: Direct PWM per wheel
        wheel_card = tk.LabelFrame(parent, text="  2. ĐIỀU KHIỂN TRỰC TIẾP PWM TỪNG BÁNH (MOTORS,fl,fr,rl,rr)  ",
                                   font=("Segoe UI", 9, "bold"), fg=TEXT_MAIN, bg=BG_CARD, padx=10, pady=8)
        wheel_card.pack(fill=tk.X, pady=(0, 6))

        grid_pwm = tk.Frame(wheel_card, bg=BG_CARD)
        grid_pwm.pack(fill=tk.X, pady=4)

        self.ent_pwm = {}
        wh_labels = [("FL (Trước Trái)", "fl", 0), ("FR (Trước Phải)", "fr", 1),
                     ("RL (Sau Trái)", "rl", 2),   ("RR (Sau Phải)", "rr", 3)]

        for lbl_text, key, col in wh_labels:
            f = tk.Frame(grid_pwm, bg=BG_CARD_LIGHT, padx=6, pady=4)
            f.grid(row=0, column=col, padx=4, sticky="nsew")
            grid_pwm.grid_columnconfigure(col, weight=1)

            tk.Label(f, text=lbl_text, font=("Segoe UI", 8, "bold"), fg=TEXT_MAIN, bg=BG_CARD_LIGHT).pack()
            ent = ttk.Entry(f, width=6, justify="center")
            ent.insert(0, "0")
            ent.pack(pady=2)
            self.ent_pwm[key] = ent

            btn_test = tk.Button(f, text="Test 25% (0.5s)", font=("Segoe UI", 7, "bold"),
                                 bg=BG_CARD, fg=TEXT_MAIN, relief=tk.FLAT,
                                 command=lambda k=key: self._test_single_wheel_motors(k))
            btn_test.pack(pady=2)

        row_send = tk.Frame(wheel_card, bg=BG_CARD)
        row_send.pack(fill=tk.X, pady=(6, 0))

        btn_send_custom = tk.Button(row_send, text="⚡ Gửi Lệnh MOTORS", font=("Segoe UI", 9, "bold"),
                                    bg=ACCENT_BLUE, fg="white", activebackground="#2980b9",
                                    relief=tk.FLAT, padx=12, pady=3, command=self._send_custom_motors_cmd)
        btn_send_custom.pack(side=tk.LEFT)

        btn_zero_pwm = tk.Button(row_send, text="⏹️ Dừng Bánh (0,0,0,0)", font=("Segoe UI", 9, "bold"),
                                 bg=ACCENT_RED, fg="white", activebackground="#c0392b",
                                 relief=tk.FLAT, padx=12, pady=3, command=lambda: self._send_cmd("MOTORS,0,0,0,0"))
        btn_zero_pwm.pack(side=tk.LEFT, padx=10)

    # --- LOCATION & DYNAMIC REFERENCE ACTIONS ---
    def _set_current_as_y_positive(self):
        """Sets wherever the robot is currently physically pointing as the +Y (0.00 deg) axis!"""
        self.yaw_reference_zero = self.heading
        self.ent_ref_angle.delete(0, tk.END)
        self.ent_ref_angle.insert(0, f"{self.yaw_reference_zero:.1f}")

        loc = self.loc_combo.get().strip() or "Vị Trí Hiện Tại"
        self.current_location_name = loc
        if loc not in self.location_profiles:
            self.location_profiles[loc] = {}
        self.location_profiles[loc]["reference_base_yaw"] = self.yaw_reference_zero
        self.location_profiles[loc]["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")

        self.loc_combo['values'] = list(self.location_profiles.keys())
        self.loc_combo.set(loc)
        self._save_profiles_to_disk()

        if self.is_connected:
            self._send_cmd(f"SET_REF_YAW,{self.yaw_reference_zero:.2f}")

        self._log(f"🎯 ĐÃ CÀI ĐẶT HƯỚNG HIỆN TẠI ({self.heading:.2f}°) LÀM TRỤC TIẾN +Y CHO '{loc}'!")
        messagebox.showinfo("Cài Đặt Thành Công",
                            f"Đã chốt hướng xe hiện tại làm mốc Trục Tiến +Y (0.00°)!\n\n"
                            f"📍 Địa điểm: {loc}\n"
                            f"🧭 Góc la bàn BNO055 mốc: {self.heading:.2f}°\n"
                            f"✅ Từ nay hướng này luôn là 0.00° (Tiến +Y).\n"
                            f"Đã tự động lưu vào file cấu hình và nạp vào ESP32.")

    def _apply_custom_reference_angle(self):
        try:
            val = float(self.ent_ref_angle.get())
            while val >= 360.0: val -= 360.0
            while val < 0.0:    val += 360.0
            self.yaw_reference_zero = val
            loc = self.loc_combo.get().strip() or "Vị Trí Hiện Tại"
            self.current_location_name = loc
            if loc not in self.location_profiles:
                self.location_profiles[loc] = {}
            self.location_profiles[loc]["reference_base_yaw"] = self.yaw_reference_zero
            self.location_profiles[loc]["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")

            self.loc_combo['values'] = list(self.location_profiles.keys())
            self.loc_combo.set(loc)
            self._save_profiles_to_disk()

            if self.is_connected:
                self._send_cmd(f"SET_REF_YAW,{self.yaw_reference_zero:.2f}")

            self._log(f"🎯 Đã đặt góc mốc Y+ = {self.yaw_reference_zero:.2f}° cho '{loc}'")
        except ValueError:
            messagebox.showerror("Lỗi nhập liệu", "Vui lòng nhập một số góc hợp lệ (0 - 360)!")

    def _adjust_reference_angle(self, delta):
        self.yaw_reference_zero += delta
        while self.yaw_reference_zero >= 360.0: self.yaw_reference_zero -= 360.0
        while self.yaw_reference_zero < 0.0:    self.yaw_reference_zero += 360.0

        self.ent_ref_angle.delete(0, tk.END)
        self.ent_ref_angle.insert(0, f"{self.yaw_reference_zero:.1f}")

        loc = self.current_location_name
        if loc not in self.location_profiles:
            self.location_profiles[loc] = {}
        self.location_profiles[loc]["reference_base_yaw"] = self.yaw_reference_zero
        self.location_profiles[loc]["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")

        self._save_profiles_to_disk()
        if self.is_connected:
            self._send_cmd(f"SET_REF_YAW,{self.yaw_reference_zero:.2f}")
        self._log(f"Chỉnh mốc Y+ ({delta:+.1f}°) -> Mốc mới: {self.yaw_reference_zero:.2f}°")

    def _reset_to_raw(self):
        self.yaw_reference_zero = 0.0
        self.ent_ref_angle.delete(0, tk.END)
        self.ent_ref_angle.insert(0, "0.0")
        if self.is_connected:
            self._send_cmd("SET_REF_YAW,0.0")
        self._log("🌐 Đã bỏ mốc, hiển thị góc la bàn địa từ tuyệt đối (North = 0°).")

    def _on_location_selected(self, event=None):
        loc = self.loc_combo.get()
        if loc in self.location_profiles:
            self.current_location_name = loc
            self.yaw_reference_zero = float(self.location_profiles[loc].get("reference_base_yaw", 0.0))
            self.ent_ref_angle.delete(0, tk.END)
            self.ent_ref_angle.insert(0, f"{self.yaw_reference_zero:.1f}")
            self._save_profiles_to_disk()
            if self.is_connected:
                self._send_cmd(f"SET_REF_YAW,{self.yaw_reference_zero:.2f}")
            self._log(f"Đã chuyển sang Profile: '{loc}' (Mốc Y+: {self.yaw_reference_zero:.2f}°)")

    def _add_location_dialog(self):
        name = simpledialog.askstring("Thêm Vị Trí Mới",
                                      "Nhập tên địa điểm / phòng / sân mới:\n(Ví dụ: Sân Thi Đấu A, Phòng Lab 2, Nhà Kho)")
        if name and name.strip():
            name = name.strip()
            self.current_location_name = name
            self.location_profiles[name] = {
                "reference_base_yaw": self.yaw_reference_zero,
                "description": f"Mốc tọa độ tại {name}",
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")
            }
            self.loc_combo['values'] = list(self.location_profiles.keys())
            self.loc_combo.set(name)
            self._save_profiles_to_disk()
            self._log(f"➕ Đã thêm địa điểm mới: '{name}' (Mốc Y+: {self.yaw_reference_zero:.2f}°)")

    def _save_location_button(self):
        loc = self.loc_combo.get().strip()
        if not loc:
            messagebox.showwarning("Thiếu tên", "Vui lòng nhập tên vị trí/địa điểm!")
            return
        self.current_location_name = loc
        self.location_profiles[loc] = {
            "reference_base_yaw": self.yaw_reference_zero,
            "description": f"Mốc tọa độ tại {loc}",
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")
        }
        self.loc_combo['values'] = list(self.location_profiles.keys())
        self.loc_combo.set(loc)
        self._save_profiles_to_disk()
        messagebox.showinfo("Đã lưu", f"Đã lưu mốc vị trí '{loc}' ({self.yaw_reference_zero:.2f}°) thành công!")

    def _delete_location_button(self):
        loc = self.loc_combo.get()
        if len(self.location_profiles) <= 1:
            messagebox.showwarning("Không thể xóa", "Cần giữ lại ít nhất 1 Profile!")
            return
        if messagebox.askyesno("Xác nhận xóa", f"Bạn có chắc muốn xóa Profile '{loc}'?"):
            del self.location_profiles[loc]
            self.current_location_name = list(self.location_profiles.keys())[0]
            self.yaw_reference_zero = float(self.location_profiles[self.current_location_name].get("reference_base_yaw", 0.0))
            self.ent_ref_angle.delete(0, tk.END)
            self.ent_ref_angle.insert(0, f"{self.yaw_reference_zero:.1f}")
            self.loc_combo['values'] = list(self.location_profiles.keys())
            self.loc_combo.set(self.current_location_name)
            self._save_profiles_to_disk()

    def _on_canvas_click(self, event):
        """User clicks on coordinate plane to define target Y+ angle directly!"""
        cx = self.can_visualizer.winfo_width() / 2
        cy = self.can_visualizer.winfo_height() / 2
        dx = event.x - cx
        dy = -(event.y - cy) # Screen Y inverted
        if dx == 0 and dy == 0:
            return
        click_deg = math.degrees(math.atan2(dx, dy))
        self._adjust_reference_angle(click_deg)
        self._log(f"🎯 Bạn đã click định hướng mốc Y+ trên mặt phẳng Oxy (Góc: {click_deg:+.1f}°)")

    # --- SERIAL COMMUNICATION ---
    def _log(self, msg):
        self.txt_log.insert(tk.END, f"{time.strftime('%H:%M:%S')} {msg}\n")
        self.txt_log.see(tk.END)

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            self.port_combo.current(0)
            self._log(f"Tìm thấy các cổng: {', '.join(ports)}")
        else:
            self.port_combo.set("")

    def _toggle_connection(self):
        if not self.is_connected:
            port = self.port_combo.get()
            if not port:
                messagebox.showwarning("Cảnh báo", "Vui lòng chọn cổng COM của ESP32!")
                return
            try:
                self.ser = serial.Serial(port, 115200, timeout=1)
                self.is_connected = True
                self.stop_event.clear()
                self.reader_thread = threading.Thread(target=self._serial_reader, daemon=True)
                self.reader_thread.start()

                self.btn_connect.config(text="❌ Ngắt Kết Nối", bg=ACCENT_RED)
                self.lbl_conn_status.config(text=f"Đã kết nối {port}", fg=ACCENT_GREEN)
                self._log(f"Đã kết nối thành công tới {port}!")

                self._send_cmd("PING")
                self._send_cmd("INFO")
                # Sync active Y+ reference to ESP32
                self._send_cmd(f"SET_REF_YAW,{self.yaw_reference_zero:.2f}")
            except Exception as e:
                messagebox.showerror("Lỗi kết nối", f"Không thể mở cổng {port}:\n{e}")
        else:
            self._disconnect()

    def _disconnect(self):
        self.stop_event.set()
        if self.ser and self.ser.is_open:
            try:
                self._send_cmd("STOP")
                self.ser.close()
            except:
                pass
        self.ser = None
        self.is_connected = False
        self.btn_connect.config(text="⚡ Kết Nối", bg=ACCENT_BLUE)
        self.lbl_conn_status.config(text="Chưa kết nối", fg=ACCENT_RED)
        self.lbl_hz.config(text="TELEM: -- Hz", fg=TEXT_MUTED)
        self.lbl_mode.config(text="Chế độ: --", fg=TEXT_MUTED)
        self._log("Đã ngắt kết nối Serial.")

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
                    self.root.after(0, self._log, f"Lỗi đọc: {e}")
                break

    def _process_line(self, line):
        if line.startswith("TELEM,"):
            self.telem_count += 1
            parts = line.split(',')
            if len(parts) >= 9:
                try:
                    self.counts[0] = int(parts[1])
                    self.counts[1] = int(parts[2])
                    self.counts[2] = int(parts[3])
                    self.counts[3] = int(parts[4])
                    self.heading   = float(parts[5])
                    self.roll      = float(parts[6])
                    self.pitch     = float(parts[7])
                    self.current_mode = int(parts[8])
                except ValueError:
                    pass
        elif line.startswith("EVT,"):
            self._log(f"ESP32 Sự Kiện: {line}")
            if "RUN_TURNS_DONE" in line:
                self._evaluate_cpr_test()
            elif "RUN_DIST_DONE" in line:
                self._evaluate_dist_test()
            elif "ROTATE_DONE" in line:
                messagebox.showinfo("Hoàn tất xoay", "Robot đã xoay góc theo IMU thành công!")
        elif line.startswith("ACK,"):
            self._log(f"ESP32: {line}")
        else:
            self._log(f"ESP32: {line}")

    # --- UI UPDATE & DYNAMIC ARROW DRAWING ---
    def _ui_periodic_update(self):
        # 1. Encoders
        keys = ["FL", "FR", "RL", "RR"]
        for idx, key in enumerate(keys):
            cnt = self.counts[idx]
            rev = cnt / self.cpr
            dst = cnt / self.counts_per_m
            self.lbl_counts[key].config(text=f"{cnt:+d} xung")
            self.lbl_revs[key].config(text=f"{rev:+6.2f} vòng")
            self.lbl_dists[key].config(text=f"{dst:+6.3f} m")

        # Telemetry Frequency
        now = time.time()
        dt_hz = now - self.last_hz_time
        if dt_hz >= 1.0:
            self.telem_hz = self.telem_count / dt_hz
            self.telem_count = 0
            self.last_hz_time = now
            if self.is_connected:
                color_hz = ACCENT_GREEN if self.telem_hz >= 18.0 else (ACCENT_YELLOW if self.telem_hz >= 10.0 else ACCENT_RED)
                self.lbl_hz.config(text=f"TELEM: {self.telem_hz:4.1f} Hz", fg=color_hz)
            else:
                self.lbl_hz.config(text="TELEM: -- Hz", fg=TEXT_MUTED)

        # Firmware Motion Mode
        if self.is_connected:
            mode_names = {
                0: ("IDLE (Dừng)", TEXT_MUTED),
                1: ("MANUAL JOG", ACCENT_BLUE),
                2: ("RUN TURNS", ACCENT_PURPLE),
                3: ("RUN DIST", ACCENT_PURPLE),
                4: ("ROTATE IMU", ACCENT_ORANGE),
                5: ("ROS MOTORS", ACCENT_GREEN)
            }
            mode_str, mode_color = mode_names.get(self.current_mode, (f"MODE_{self.current_mode}", TEXT_MAIN))
            self.lbl_mode.config(text=f"Chế độ: {mode_str}", fg=mode_color)
        else:
            self.lbl_mode.config(text="Chế độ: --", fg=TEXT_MUTED)

        # 2. Angle relative to +Y Axis
        rel_yaw = self.heading - self.yaw_reference_zero
        while rel_yaw > 180.0:  rel_yaw -= 360.0
        while rel_yaw < -180.0: rel_yaw += 360.0

        rad = math.radians(rel_yaw)
        vx = math.sin(rad) # +X is right
        vy = math.cos(rad) # +Y is forward

        # Angular rate
        now = time.time()
        dt = now - self.last_imu_time
        if dt >= 0.05:
            d_yaw = self.heading - self.last_heading
            while d_yaw > 180.0:  d_yaw -= 360.0
            while d_yaw < -180.0: d_yaw += 360.0
            self.gyro_z = d_yaw / dt
            self.last_heading = self.heading
            self.last_imu_time = now

        # Update Text Readouts
        self.lbl_yaw_rel.config(text=f"{rel_yaw:+6.2f}°")
        self.lbl_vector.config(text=f"Vector: X={vx:+5.2f}, Y={vy:+5.2f}")
        self.lbl_raw_heading.config(text=f"Mốc Y+: {self.yaw_reference_zero:5.1f}° | Gốc: {self.heading:5.1f}°")

        if abs(rel_yaw) <= 10.0:
            dir_text = "🟢 Xe đang nhìn thẳng trục tiến (+Y)"
            dir_color = ACCENT_GREEN
        elif 75.0 <= rel_yaw <= 105.0:
            dir_text = "🟡 Xe đang quay vuông góc sang Phải (+X)"
            dir_color = ACCENT_YELLOW
        elif -105.0 <= rel_yaw <= -75.0:
            dir_text = "🟡 Xe đang quay vuông góc sang Trái (-X)"
            dir_color = ACCENT_YELLOW
        elif abs(rel_yaw) >= 165.0:
            dir_text = "🔴 Xe đang quay ngược về sau (-Y)"
            dir_color = ACCENT_RED
        elif rel_yaw > 0:
            dir_text = f"↗️ Lệch sang Phải (+X) góc {rel_yaw:+.1f}°"
            dir_color = ACCENT_ORANGE
        else:
            dir_text = f"↖️ Lệch sang Trái (-X) góc {abs(rel_yaw):.1f}°"
            dir_color = ACCENT_ORANGE

        self.lbl_status_text.config(text=dir_text, fg=dir_color)

        # 3. Draw Dynamic Coordinate Plane with Heading Arrow
        self._draw_cartesian_plane(rel_yaw, vx, vy)

        self.root.after(40, self._ui_periodic_update)

    def _draw_cartesian_plane(self, rel_yaw, vx, vy):
        c = self.can_visualizer
        c.delete("all")

        w = c.winfo_width()
        h = c.winfo_height()
        if w < 50 or h < 50:
            w, h = 240, 190

        cx = w / 2
        cy = h / 2
        axis_len = min(cx, cy) - 25

        # Background Grid Rings & Crosshairs
        c.create_oval(cx - axis_len, cy - axis_len, cx + axis_len, cy + axis_len, outline=BG_CARD_LIGHT, width=1)
        c.create_oval(cx - axis_len/2, cy - axis_len/2, cx + axis_len/2, cy + axis_len/2, outline=BG_CARD_LIGHT, width=1, dash=(2, 2))
        c.create_line(cx, 10, cx, h - 10, fill=BG_CARD_LIGHT, width=1, dash=(3, 3))
        c.create_line(10, cy, w - 10, cy, fill=BG_CARD_LIGHT, width=1, dash=(3, 3))

        # Angle degree marks on ring (0°, 45°, 90°, 135°, 180°, 225°, 270°, 315°)
        ticks = [
            (0, "0°"), (45, "+45°"), (90, "+90°"), (135, "+135°"),
            (180, "180°"), (-135, "-135°"), (-90, "-90°"), (-45, "-45°")
        ]
        for ang, label in ticks:
            trad = math.radians(ang)
            tx = cx + (axis_len + 12) * math.sin(trad)
            ty = cy - (axis_len + 12) * math.cos(trad)
            c.create_text(tx, ty, text=label, font=("Segoe UI", 6), fill=TEXT_MUTED)

        # +Y Axis (Upward - Forward)
        c.create_line(cx, cy, cx, cy - axis_len, fill=ACCENT_BLUE, width=2, arrow=tk.LAST, arrowshape=(8, 10, 3))
        c.create_text(cx + 30, cy - axis_len + 4, text="+Y (TIẾN)", font=("Segoe UI", 8, "bold"), fill=ACCENT_BLUE)

        # -Y Axis (Downward - Backward)
        c.create_line(cx, cy, cx, cy + axis_len, fill=TEXT_MUTED, width=1, arrow=tk.LAST, arrowshape=(6, 8, 3))
        c.create_text(cx + 25, cy + axis_len - 4, text="-Y (LÙI)", font=("Segoe UI", 7), fill=TEXT_MUTED)

        # +X Axis (Rightward - Right)
        c.create_line(cx, cy, cx + axis_len, cy, fill=ACCENT_GREEN, width=2, arrow=tk.LAST, arrowshape=(8, 10, 3))
        c.create_text(cx + axis_len - 6, cy - 12, text="+X (PHẢI)", font=("Segoe UI", 8, "bold"), fill=ACCENT_GREEN)

        # -X Axis (Leftward - Left)
        c.create_line(cx, cy, cx - axis_len, cy, fill=TEXT_MUTED, width=1, arrow=tk.LAST, arrowshape=(6, 8, 3))
        c.create_text(cx - axis_len + 25, cy - 12, text="-X (TRÁI)", font=("Segoe UI", 7), fill=TEXT_MUTED)

        # Mini Robot Chassis
        bw, bh = 34, 44
        c.create_rectangle(cx - bw/2, cy - bh/2, cx + bw/2, cy + bh/2,
                           outline=BG_CARD_LIGHT, width=2, fill="#1c202a")

        # 4 Mecanum wheels
        ww, wh = 6, 12
        for wx, wy in [(-bw/2, -bh/3), (bw/2, -bh/3), (-bw/2, bh/3), (bw/2, bh/3)]:
            c.create_rectangle(cx + wx - ww/2, cy + wy - wh/2,
                               cx + wx + ww/2, cy + wy + wh/2, fill=TEXT_MUTED, outline="")

        # Dynamic Heading Arrow (Mũi tên chỉ hướng xe thời gian thực)
        arrow_len = axis_len - 4
        ax = cx + arrow_len * vx
        ay = cy - arrow_len * vy # Inverted screen Y

        c.create_line(cx, cy, ax, ay, fill=ACCENT_ORANGE, width=4,
                      arrow=tk.LAST, arrowshape=(12, 16, 5))
        c.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=ACCENT_ORANGE, outline="")

        # Angle Text at tip
        c.create_text(ax, ay - 12, text=f"{rel_yaw:+5.1f}°", font=("Segoe UI", 9, "bold"), fill=ACCENT_YELLOW)

    # --- ACTIONS & JOG COMMANDS (EXACTLY MATCHING robot_4wheel_uart_debug) ---
    def _emergency_stop(self):
        self._send_cmd("STOP")
        self._log("🛑 ĐÃ GỬI LỆNH DỪNG KHẨN CẤP (STOP)!")

    def _zero_encoders(self):
        self._send_cmd("ZERO")
        self._log("Đã reset 4 Encoder về 0.")

    def _toggle_heading_lock(self):
        val = 1 if self.var_heading_lock.get() else 0
        self._send_cmd(f"SET_LOCK,{val}")
        self._log(f"Đã đặt Khóa hướng mũi xe: {'BẬT (ON)' if val else 'TẮT (OFF)'}")

    def _send_jog(self, direction):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        spd = self.slider_speed.get()
        self._send_cmd(f"JOG,dir={direction},speed={spd}")
        self._log(f"Gửi lệnh di chuyển: {direction} ở {spd}%")

    def _run_cpr_test(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        wh = self.combo_cpr_wheel.get()
        try:
            turns = float(self.ent_cpr_turns.get())
            spd = int(self.ent_cpr_speed.get())
        except ValueError:
            messagebox.showerror("Lỗi", "Vui lòng nhập đúng số vòng và tốc độ!")
            return

        self.test_cpr_turns = turns
        self.test_cpr_start_counts = list(self.counts)
        self._send_cmd(f"RUN_TURNS,wheel={wh},turns={turns},speed={spd}")
        self._log(f"Bắt đầu quay bánh {wh} trong {turns} vòng...")

    def _evaluate_cpr_test(self):
        keys = ["FL", "FR", "RL", "RR"]
        deltas = [abs(self.counts[i] - self.test_cpr_start_counts[i]) for i in range(4)]
        turns = self.test_cpr_turns

        lines = [f"📊 KẾT QUẢ ĐO CPR ({turns:.1f} VÒNG):"]
        for i, k in enumerate(keys):
            d = deltas[i]
            meas_cpr = d / turns if turns != 0 else 0
            err = (meas_cpr - self.cpr) / self.cpr * 100
            lines.append(f"  • {k}: Đo={d} xung -> CPR={meas_cpr:.2f} xung/vòng (Sai số: {err:+.2f}%)")

        result_txt = "\n".join(lines)
        self.lbl_cpr_result.config(text=result_txt)
        self._log("Đã tính toán xong kết quả CPR!")

    def _run_dist_test(self, direction):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        try:
            dist = float(self.ent_dist_val.get()) * direction
            spd = int(self.ent_dist_speed.get())
        except ValueError:
            messagebox.showerror("Lỗi", "Vui lòng nhập đúng khoảng cách và tốc độ!")
            return

        self.test_dist_val = dist
        self.test_dist_start_counts = list(self.counts)
        self.test_dist_start_yaw = self.heading
        self._send_cmd(f"RUN_DIST,dist={dist},speed={spd}")
        self._log(f"Bắt đầu chạy khoảng cách {dist:.2f} m...")

    def _evaluate_dist_test(self):
        deltas = [abs(self.counts[i] - self.test_dist_start_counts[i]) for i in range(4)]
        avg_counts = sum(deltas) / 4.0
        dist = abs(self.test_dist_val)
        theo_counts = (dist / (math.pi * self.wheel_diam_m)) * self.cpr

        scale = avg_counts / theo_counts if theo_counts != 0 else 1.0
        yaw_drift = self.heading - self.test_dist_start_yaw
        while yaw_drift > 180:  yaw_drift -= 360
        while yaw_drift < -180: yaw_drift += 360

        trims = [avg_counts / d if d != 0 else 1.0 for d in deltas]

        txt = (f"📊 KẾT QUẢ TEST {dist:.2f}m (Trục +Y):\n"
               f"  • Xung TB 4 bánh: {avg_counts:.1f} (Lý thuyết: {theo_counts:.1f})\n"
               f"  • Hệ số trượt (Scale Factor): {scale:.4f} (Đường kính hiệu dụng: {self.wheel_diam_m*scale*1000:.2f}mm)\n"
               f"  • Độ lệch hướng IMU (Yaw drift): {yaw_drift:+.2f}°\n"
               f"  • Trim đề xuất: FL={trims[0]:.4f}, FR={trims[1]:.4f}, RL={trims[2]:.4f}, RR={trims[3]:.4f}")
        self.lbl_dist_result.config(text=txt)
        self.latest_suggested_scale = avg_counts / dist if dist != 0 else self.counts_per_m
        self.latest_suggested_trims = trims
        self._log("Đã tính toán xong kết quả chạy 1m!")

    def _save_scale_to_nvs(self):
        if not hasattr(self, 'latest_suggested_scale'):
            messagebox.showwarning("Chưa có dữ liệu", "Vui lòng chạy bài test khoảng cách trước khi lưu!")
            return
        cmd_scale = f"SET_SCALE,{self.latest_suggested_scale:.2f}"
        t = self.latest_suggested_trims
        cmd_trim = f"SET_TRIM,fl={t[0]:.4f},fr={t[1]:.4f},rl={t[2]:.4f},rr={t[3]:.4f}"
        self._send_cmd(cmd_scale)
        time.sleep(0.05)
        self._send_cmd(cmd_trim)
        self.counts_per_m = self.latest_suggested_scale
        self.trims = t
        self._log("Đã gửi lệnh lưu Scale Factor và Trim Multipliers vào Flash NVS của ESP32!")
        messagebox.showinfo("Thành công", "Đã lưu thông số hiệu chuẩn vào Flash NVS của ESP32!")

    def _run_rotate_test(self, degrees):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        spd = max(self.slider_speed.get(), 42)
        self._send_cmd(f"ROTATE,deg={degrees},speed={spd}")
        self._log(f"Bắt đầu xoay robot {degrees}° ở tốc độ {spd}%...")

    def _quick_stream_test_tab1(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        spd = self.slider_speed.get()
        self._log(f"[QUICK TEST] Đang stream MOTORS,{spd},{spd},{spd},{spd} ở 20Hz trong 1.0s...")
        def worker():
            t_end = time.time() + 1.0
            while time.time() < t_end:
                self._send_cmd(f"MOTORS,{spd},{spd},{spd},{spd}")
                time.sleep(0.05)
            self._log("[QUICK TEST] Dừng stream. Watchdog 400ms sẽ tự phanh xe.")
        threading.Thread(target=worker, daemon=True).start()

    def _start_ros_stream_test(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        if self.is_streaming_motors:
            self.is_streaming_motors = False
            return

        try:
            spd = int(self.ent_ros_speed.get().strip())
        except ValueError:
            spd = 30
        spd = max(15, min(spd, 80))

        try:
            duration = float(self.combo_ros_dur.get().strip())
        except ValueError:
            duration = 1.0

        direction = self.combo_ros_dir.get()
        if "Tiến" in direction:
            pwms = (spd, spd, spd, spd)
        elif "Lùi" in direction:
            pwms = (-spd, -spd, -spd, -spd)
        elif "Dạt Trái" in direction:
            pwms = (-spd, spd, -spd, spd)
        elif "Dạt Phải" in direction:
            pwms = (spd, -spd, spd, -spd)
        elif "Xoay CW" in direction:
            pwms = (spd, -spd, -spd, spd)
        elif "Xoay CCW" in direction:
            pwms = (-spd, spd, spd, -spd)
        else:
            pwms = (spd, spd, spd, spd)

        def stream_worker():
            self.is_streaming_motors = True
            self.root.after(0, lambda: self.btn_ros_stream.config(text="⏹️ ĐANG STREAM (Bấm để hủy)", bg=ACCENT_RED))
            self.root.after(0, lambda: self.lbl_ros_stream_status.config(
                text=f"Đang phát luồng MOTORS,{pwms[0]},{pwms[1]},{pwms[2]},{pwms[3]} ở 20Hz trong {duration}s...",
                fg=ACCENT_GREEN
            ))
            self._log(f"[ROS 2 TEST] Bắt đầu stream MOTORS ({direction}, {spd}%) trong {duration}s @ 20Hz")

            t_end = time.time() + duration
            while self.is_streaming_motors and time.time() < t_end:
                cmd = f"MOTORS,{pwms[0]},{pwms[1]},{pwms[2]},{pwms[3]}"
                self._send_cmd(cmd)
                time.sleep(0.05)

            self.is_streaming_motors = False
            self.root.after(0, lambda: self.btn_ros_stream.config(text="🚀 BẮT ĐẦU STREAM 20Hz", bg=ACCENT_GREEN))
            self.root.after(0, lambda: self.lbl_ros_stream_status.config(
                text="Đã ngắt stream! Quan sát Watchdog 400ms: Robot tự ngắt điện dừng hẳn an toàn.",
                fg=ACCENT_YELLOW
            ))
            self._log("[ROS 2 TEST] Đã ngừng stream lệnh. Watchdog 400ms tự động ngắt PWM.")

        self.stream_thread = threading.Thread(target=stream_worker, daemon=True)
        self.stream_thread.start()

    def _test_single_wheel_motors(self, wheel_key):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        pwms = {"fl": 0, "fr": 0, "rl": 0, "rr": 0}
        pwms[wheel_key] = 25

        def single_worker():
            self._log(f"[TEST BÁNH] Quay bánh {wheel_key.upper()} ở 25% trong 0.5s qua lệnh MOTORS...")
            t_end = time.time() + 0.5
            while time.time() < t_end:
                self._send_cmd(f"MOTORS,{pwms['fl']},{pwms['fr']},{pwms['rl']},{pwms['rr']}")
                time.sleep(0.05)
            self._send_cmd("MOTORS,0,0,0,0")
            self._log(f"[TEST BÁNH] Hoàn tất test bánh {wheel_key.upper()}.")

        threading.Thread(target=single_worker, daemon=True).start()

    def _send_custom_motors_cmd(self):
        if not self.is_connected:
            messagebox.showwarning("Chưa kết nối", "Vui lòng kết nối ESP32 trước!")
            return
        try:
            fl = int(self.ent_pwm["fl"].get().strip())
            fr = int(self.ent_pwm["fr"].get().strip())
            rl = int(self.ent_pwm["rl"].get().strip())
            rr = int(self.ent_pwm["rr"].get().strip())
        except ValueError:
            messagebox.showerror("Lỗi nhập liệu", "Giá trị PWM phải là số nguyên từ -100 đến +100!")
            return

        cmd = f"MOTORS,{fl},{fr},{rl},{rr}"
        self._send_cmd(cmd)
        self._log(f"Đã gửi: {cmd} (Lưu ý: Watchdog sẽ ngắt sau 400ms nếu không gửi tiếp)")

    # --- 1-CLICK EXPORT COMPLETE CALIBRATION JSON ---
    def _export_full_calibration_json(self):
        rel_yaw = self.heading - self.yaw_reference_zero
        while rel_yaw > 180.0:  rel_yaw -= 360.0
        while rel_yaw < -180.0: rel_yaw += 360.0
        rad = math.radians(rel_yaw)

        config_data = {
            "project": "4-Wheel Mecanum AGV Calibration & Kinematics",
            "export_timestamp": time.time(),
            "date": time.strftime("%Y-%m-%d %H:%M:%S"),
            "active_location": self.current_location_name,
            "coordinate_system": {
                "convention": "Right-hand vehicle frame (Oxy)",
                "forward_axis": "+Y (0.00 deg) - Nhìn từ sau xe tới trước",
                "right_axis": "+X (+90.00 deg) - Nhìn từ trái sang phải",
                "backward_axis": "-Y (180.00 deg)",
                "left_axis": "-X (-90.00 deg)",
                "reference_base_yaw_deg": self.yaw_reference_zero,
                "current_relative_yaw_deg": round(rel_yaw, 2),
                "current_vector": {
                    "x": round(math.sin(rad), 4),
                    "y": round(math.cos(rad), 4)
                }
            },
            "saved_location_profiles": self.location_profiles,
            "chassis_dimensions": {
                "chassis_length_mm": 280.0,
                "chassis_width_mm": 229.0,
                "ground_clearance_mm": 85.0,
                "wheelbase_2x_mm": 160.0,
                "half_wheelbase_lx_m": 0.080,
                "track_width_2y_mm": 190.0,
                "half_track_ly_m": 0.095,
                "kinematic_sum_lx_plus_ly_m": 0.175,
                "wheel_diameter_mm": 80.0,
                "wheel_radius_m": 0.040
            },
            "encoder_odometry": {
                "cpr_counts_per_revolution": self.cpr,
                "counts_per_meter": self.counts_per_m,
                "slip_scale_factor": round(self.counts_per_m / 5252.11, 5),
                "effective_wheel_radius_m": round(0.040 * (self.counts_per_m / 5252.11), 5),
                "wheel_trim_multipliers": {
                    "fl": round(self.trims[0], 5),
                    "fr": round(self.trims[1], 5),
                    "rl": round(self.trims[2], 5),
                    "rr": round(self.trims[3], 5)
                },
                "encoder_polarity_signs": {
                    "fl": +1,
                    "fr": -1,
                    "rl": +1,
                    "rr": -1
                }
            },
            "motion_vectors_verified": {
                "reference_file": "robot_4wheel_uart_debug.ino",
                "fwd":  [+1, +1, +1, +1],
                "back": [-1, -1, -1, -1],
                "right": [+1, -1, +1, -1],
                "left":  [-1, +1, -1, +1],
                "cw_rotate_right": [+1, -1, -1, +1],
                "ccw_rotate_left": [-1, +1, +1, -1]
            },
            "imu_bno055_offsets": {
                "chip_id": "0xA0",
                "active_i2c_address": "0x29",
                "calibration_status": {"sys": 3, "gyr": 3, "acc": 3, "mag": 3},
                "offsets_hex": [
                    "0xF1", "0xFF", "0xF5", "0xFF", "0x03", "0x00",
                    "0xB8", "0xFF", "0x67", "0xFE", "0x21", "0xFD",
                    "0xFF", "0xFF", "0x00", "0x00", "0x00", "0x00",
                    "0xE8", "0x03", "0x86", "0x02"
                ]
            }
        }

        try:
            with open(FULL_CALIB_FILE, "w", encoding="utf-8") as f:
                json.dump(config_data, f, indent=2, ensure_ascii=False)
            self._log(f"📁 ĐÃ XUẤT TOÀN BỘ FILE JSON CALIBRATION RA: {FULL_CALIB_FILE}")
            messagebox.showinfo("Xuất JSON Thành Công",
                                f"Đã lưu toàn bộ thông số hiệu chuẩn vào thư mục dự án:\n\n"
                                f"📂 {FULL_CALIB_FILE}\n\n"
                                f"Bao gồm: Kích thước cơ khí, CPR, Hệ số trượt, Trim 4 bánh, Vector động học, Vị trí địa lý và 22-byte BNO055!")
        except Exception as e:
            messagebox.showerror("Lỗi xuất file", str(e))

def main():
    root = tk.Tk()
    app = MecanumStudio(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app._disconnect(), root.destroy()))
    root.mainloop()

if __name__ == "__main__":
    main()
