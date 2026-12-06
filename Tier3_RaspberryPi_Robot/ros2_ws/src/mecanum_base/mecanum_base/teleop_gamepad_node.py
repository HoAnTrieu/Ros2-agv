#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
TELEOP GAMEPAD NODE FOR 4-WHEEL MECANUM AGV (ROS 2 HUMBLE)
Hỗ trợ tự động nhận diện Layout: PS4 (DualShock 4) và Xbox (X-Input)
- Nút 4 hướng D-Pad (Phím thập): Tự động khóa tốc độ chính xác 0.08 m/s (KHÔNG CẦN ĐẠP GA)
- Cần Analog (LS/RS): Điều khiển ga qua cò RT từ 5% đến 55%
Tuân thủ chuẩn toạ độ ROS REP-103
===============================================================================
"""

import os
import sys
import time
import fcntl
import struct
import threading
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

# Joystick ioctl commands
JSIOCGNAME_128 = 0x80806a13
JSIOCGAXES = 0x80016a11
JSIOCGBUTTONS = 0x80016a12

class MecanumGamepadTeleop(Node):
    def __init__(self):
        super().__init__('teleop_gamepad_node')

        # Khai báo parameters
        self.declare_parameter('js_device', '/dev/input/js0')
        self.declare_parameter('max_vx', 0.50)         # Vận tốc tịnh tiến tối đa (m/s)
        self.declare_parameter('max_vy', 0.35)         # Vận tốc trượt ngang tối đa (m/s)
        self.declare_parameter('max_wz', 2.00)         # Vận tốc xoay tối đa (rad/s)
        self.declare_parameter('dpad_speed', 0.08)     # Vận tốc cố định khi bấm nút 4 hướng D-Pad (m/s)
        self.declare_parameter('min_speed_pct', 5.0)  # Tốc độ nhỏ nhất khi bóp nhẹ RT (%)
        self.declare_parameter('max_speed_pct', 55.0)  # Tốc độ lớn nhất khi bóp hết RT (%)
        self.declare_parameter('stick_deadzone', 0.12) # Ngưỡng chết cần gạt
        self.declare_parameter('trigger_threshold', 0.05) # Ngưỡng nhận diện bóp cò RT

        self.js_device = self.get_parameter('js_device').value
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_wz = float(self.get_parameter('max_wz').value)
        self.dpad_speed = float(self.get_parameter('dpad_speed').value)
        self.min_pct = float(self.get_parameter('min_speed_pct').value)
        self.max_pct = float(self.get_parameter('max_speed_pct').value)
        self.deadzone = float(self.get_parameter('stick_deadzone').value)
        self.trigger_thresh = float(self.get_parameter('trigger_threshold').value)

        # Publisher /cmd_vel
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # Client Reset Odometry
        self.cli_reset_odom = self.create_client(Trigger, '/reset_odometry')

        # Trạng thái tay cầm
        self.fd = -1
        self.dev_name = "Chưa kết nối"
        self.layout_mode = "DETECTING" # "PS4" hoặc "XBOX"
        self.num_axes = 8
        self.num_buttons = 16

        self.axes = [0.0] * 16
        self.buttons = [0] * 32
        self.prev_buttons = [0] * 32

        # Trạng thái điều khiển
        self.is_running = True
        self.e_stop = False
        self.is_dpad_mode = False
        self.current_speed_pct = 0.0
        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.stop_pub_count = 0
        self.last_service_msg = ""
        self.last_service_time = 0.0

        # Phím ánh xạ động
        self.btn_map = {}
        self.setup_mappings("XBOX")

        # Thread đọc sự kiện Joystick
        self.reader_thread = threading.Thread(target=self.joystick_worker, daemon=True)
        self.reader_thread.start()

        # Timer phát /cmd_vel @ 25Hz (chu kỳ 40ms)
        self.publish_timer = self.create_timer(0.04, self.publish_loop)

        # Timer cập nhật Dashboard Terminal @ 10Hz
        self.ui_timer = self.create_timer(0.10, self.render_dashboard)

        self.get_logger().info("Đã khởi tạo Node Teleop Gamepad cho AGV Mecanum!")

    def setup_mappings(self, layout: str):
        self.layout_mode = layout
        if layout == "PS4":
            self.btn_map = {
                'A_RESET_ODOM': 0,   # Cross (Nút dưới)
                'B_ESTOP': 1,        # Circle (Nút phải)
                'Y_INFO': 2,         # Triangle (Nút trên)
                'X_MODE': 3,         # Square (Nút trái)
                'LB': 4,             # L1
                'RB': 5,             # R1
                'BACK': 8,           # Share
                'START': 9,          # Options
                'GUIDE': 10,         # PS Home
                'L3': 11,
                'R3': 12
            }
        else: # XBOX
            self.layout_mode = "XBOX"
            self.btn_map = {
                'A_RESET_ODOM': 0,   # Nút A (Dưới)
                'B_ESTOP': 1,        # Nút B (Phải)
                'X_MODE': 2,         # Nút X (Trái)
                'Y_INFO': 3,         # Nút Y (Trên)
                'LB': 4,             # LB
                'RB': 5,             # RB
                'BACK': 6,           # View/Back
                'START': 7,          # Menu/Start
                'GUIDE': 8,          # Xbox Logo
                'L3': 9,
                'R3': 10
            }

    def detect_layout(self, dev_name: str, num_buttons: int) -> str:
        name_lower = dev_name.lower()
        if any(w in name_lower for w in ["sony", "dualshock", "playstation", "ps4", "ps3", "ps5"]):
            return "PS4"
        if any(w in name_lower for w in ["xbox", "x-box", "microsoft", "xinput"]):
            return "XBOX"
        if num_buttons >= 13:
            return "PS4"
        return "XBOX"

    def open_joystick(self) -> bool:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = -1

        candidate_devs = [self.js_device, '/dev/input/js0', '/dev/input/js1', '/dev/input/js2']
        found_path = None
        for p in candidate_devs:
            if os.path.exists(p):
                found_path = p
                break

        if not found_path:
            self.dev_name = "CHƯA KẾT NỐI TAY CẦM"
            return False

        try:
            fd = os.open(found_path, os.O_RDONLY | os.O_NONBLOCK)
            buf_name = bytearray(128)
            try:
                fcntl.ioctl(fd, JSIOCGNAME_128, buf_name)
                name = buf_name.decode('utf-8', errors='ignore').strip('\x00')
            except Exception:
                name = "Generic Gamepad"

            buf_axes = bytearray(1)
            fcntl.ioctl(fd, JSIOCGAXES, buf_axes)
            num_axes = buf_axes[0]

            buf_btn = bytearray(1)
            fcntl.ioctl(fd, JSIOCGBUTTONS, buf_btn)
            num_btn = buf_btn[0]

            self.fd = fd
            self.dev_name = name
            self.num_axes = num_axes
            self.num_buttons = num_btn
            
            # Tự động nhận diện layout
            detected = self.detect_layout(name, num_btn)
            self.setup_mappings(detected)
            return True
        except Exception as e:
            self.dev_name = f"Lỗi mở thiết bị: {e}"
            return False

    def joystick_worker(self):
        EVENT_SIZE = struct.calcsize("IhBB")
        while self.is_running:
            if self.fd < 0:
                if not self.open_joystick():
                    time.sleep(1.0)
                    continue

            try:
                data = os.read(self.fd, EVENT_SIZE)
                if not data or len(data) < EVENT_SIZE:
                    time.sleep(0.005)
                    continue

                t_ms, val, ev_type, num = struct.unpack("IhBB", data)
                
                # Trục Analog (Axis event: type 0x02)
                if ev_type & 0x02:
                    if num < len(self.axes):
                        self.axes[num] = val / 32767.0

                # Nút bấm (Button event: type 0x01)
                elif ev_type & 0x01:
                    if num < len(self.buttons):
                        prev = self.buttons[num]
                        self.buttons[num] = val
                        # Sự kiện nhấn nút (0 -> 1)
                        if prev == 0 and val == 1:
                            self.handle_button_press(num)

            except BlockingIOError:
                time.sleep(0.005)
            except (OSError, Exception):
                # Rút tay cầm hoặc lỗi kết nối
                try:
                    os.close(self.fd)
                except Exception:
                    pass
                self.fd = -1
                time.sleep(1.0)

    def handle_button_press(self, btn_index: int):
        # 1. Nút B (Circle trên PS4) -> PHANH KHẨN CẤP / MỞ PHANH
        if btn_index == self.btn_map.get('B_ESTOP'):
            self.e_stop = not self.e_stop
            if self.e_stop:
                self.last_service_msg = "!!! KÍCH HOẠT PHANH KHẨN CẤP (E-STOP) !!!"
            else:
                self.last_service_msg = "ĐÃ MỞ PHANH - SẴN SÀNG ĐIỀU KHIỂN"
            self.last_service_time = time.time()

        # 2. Nút BACK (Select / Share) -> RESET ODOMETRY (Chỉ khi xe dừng yên, chống bấm nhầm làm chồng map)
        elif btn_index == self.btn_map.get('BACK'):
            if abs(self.target_vx) < 0.02 and abs(self.target_vy) < 0.02 and abs(self.target_wz) < 0.02:
                self.trigger_reset_odometry()
            else:
                self.last_service_msg = "CHẶN RESET: AGV phải dừng hẳn mới được đặt lại Odometry!"
                self.last_service_time = time.time()
        elif btn_index == self.btn_map.get('A_RESET_ODOM'):
            self.last_service_msg = "GỢI Ý: Bấm nút BACK / SHARE khi AGV đứng yên để Reset Odom"
            self.last_service_time = time.time()

        # 3. Nút Start -> Hủy E-STOP nếu đang kẹt
        elif btn_index == self.btn_map.get('START'):
            self.e_stop = False
            self.last_service_msg = "SẴN SÀNG LÁI XE"
            self.last_service_time = time.time()

    def trigger_reset_odometry(self):
        if not self.cli_reset_odom.service_is_ready():
            self.last_service_msg = "Service /reset_odometry chưa sẵn sàng"
            self.last_service_time = time.time()
            return

        req = Trigger.Request()
        future = self.cli_reset_odom.call_async(req)
        def done_cb(fut):
            try:
                res = fut.result()
                self.last_service_msg = f"Reset Odom: {res.message}"
            except Exception as e:
                self.last_service_msg = f"Reset Odom lỗi: {e}"
            self.last_service_time = time.time()

        future.add_done_callback(done_cb)

    def apply_deadzone(self, val: float) -> float:
        if abs(val) < self.deadzone:
            return 0.0
        sign = 1.0 if val > 0 else -1.0
        return sign * (abs(val) - self.deadzone) / (1.0 - self.deadzone)

    def publish_loop(self):
        msg = Twist()

        if self.e_stop:
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_wz = 0.0
            self.current_speed_pct = 0.0
            self.is_dpad_mode = False
            # Khi kích hoạt E-Stop, liên tục phát 0 m/s @ 25Hz để chặn đứng mọi nguồn điều khiển (kể cả Nav2)
            self.pub_cmd_vel.publish(msg)
            return

        if self.fd < 0:
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_wz = 0.0
            self.current_speed_pct = 0.0
            self.is_dpad_mode = False
            if self.stop_pub_count < 5:
                self.pub_cmd_vel.publish(msg)
                self.stop_pub_count += 1
            return

        # Cò RT (Axis 5): Thả = -1.0, Bóp hết = +1.0
        raw_rt = self.axes[5] if len(self.axes) > 5 else -1.0
        rt_ratio = (raw_rt + 1.0) / 2.0
        rt_ratio = max(0.0, min(1.0, rt_ratio))

        # Đọc D-Pad 4 hướng (Hat Axes: 6 là ngang X, 7 là dọc Y)
        dpad_x = self.axes[6] if len(self.axes) > 6 else 0.0
        dpad_y = self.axes[7] if len(self.axes) > 7 else 0.0

        dpad_up = (dpad_y < -0.5)
        dpad_down = (dpad_y > 0.5)
        dpad_left = (dpad_x < -0.5)
        dpad_right = (dpad_x > 0.5)
        is_dpad_active = dpad_up or dpad_down or dpad_left or dpad_right
        self.is_dpad_mode = is_dpad_active

        # Cần Analog Trái (LS): Tịnh tiến đa hướng
        raw_ls_x = self.axes[0] if len(self.axes) > 0 else 0.0
        raw_ls_y = self.axes[1] if len(self.axes) > 1 else 0.0
        ls_x = self.apply_deadzone(raw_ls_x)
        ls_y = self.apply_deadzone(raw_ls_y)

        # Cần Analog Phải (RS): Xoay tròn tại chỗ
        raw_rs_x = self.axes[3] if len(self.axes) > 3 else 0.0
        rs_x = self.apply_deadzone(raw_rs_x)

        is_trigger_active = (rt_ratio >= self.trigger_thresh)

        if not is_trigger_active and not is_dpad_active:
            # Chưa bóp ga và không bấm D-pad -> Dừng hoàn toàn (0%)
            self.current_speed_pct = 0.0
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_wz = 0.0
            # Phát lệnh dừng 5 lần (200ms) để xe dừng hẳn, sau đó nhường kênh /cmd_vel
            if self.stop_pub_count < 5:
                self.pub_cmd_vel.publish(msg)
                self.stop_pub_count += 1
            return

        # Đang vào ga hoặc bấm phím -> Reset cờ dừng
        self.stop_pub_count = 0

        if is_dpad_active:
            # =========================================================================
            # CHẾ ĐỘ NÚT 4 HƯỚNG D-PAD (KHÔNG CẦN BÓP CÒ GA RT)
            # Khóa cứng tốc độ di chuyển chính xác 0.08 m/s bò chậm chuẩn mực SLAM quét mượt mà
            # =========================================================================
            cmd_x = 0.0
            cmd_y = 0.0

            if dpad_up:
                cmd_x += 1.0    # Tiến (+x)
            if dpad_down:
                cmd_x -= 1.0    # Lùi (-x)
            if dpad_left:
                cmd_y += 1.0    # Trượt trái (+y theo chuẩn REP-103)
            if dpad_right:
                cmd_y -= 1.0    # Trượt phải (-y theo chuẩn REP-103)

            # Chuẩn hóa vector khi bấm chéo 2 nút để tổng vận tốc không vượt 0.15 m/s
            magnitude = (cmd_x ** 2 + cmd_y ** 2) ** 0.5
            if magnitude > 0.0:
                self.target_vx = (cmd_x / magnitude) * self.dpad_speed
                self.target_vy = (cmd_y / magnitude) * self.dpad_speed
            else:
                self.target_vx = 0.0
                self.target_vy = 0.0

            self.target_wz = 0.0
            self.current_speed_pct = (self.dpad_speed / self.max_vx) * 100.0

        else:
            # =========================================================================
            # CHẾ ĐỘ CẦN ANALOG XOAY (LS / RS): BẮT BUỘC ĐẠP GA QUA CÒ RT
            # Điều tốc tuyến tính từ 5% đến 55%
            # =========================================================================
            effective_rt = (rt_ratio - self.trigger_thresh) / (1.0 - self.trigger_thresh)
            self.current_speed_pct = self.min_pct + (self.max_pct - self.min_pct) * effective_rt
            
            # Tỉ lệ nhân tốc độ (5% -> 55%)
            speed_scale = self.current_speed_pct / 100.0
            norm_throttle = speed_scale / (self.max_pct / 100.0)

            # Tính toán vận tốc theo REP-103
            self.target_vx = -ls_y * norm_throttle * self.max_vx
            self.target_vy = -ls_x * norm_throttle * self.max_vy
            self.target_wz = -rs_x * norm_throttle * self.max_wz

            # Giới hạn an toàn
            self.target_vx = max(-self.max_vx, min(self.max_vx, self.target_vx))
            self.target_vy = max(-self.max_vy, min(self.max_vy, self.target_vy))
            self.target_wz = max(-self.max_wz, min(self.max_wz, self.target_wz))

        msg.linear.x = self.target_vx
        msg.linear.y = self.target_vy
        msg.angular.z = self.target_wz
        self.pub_cmd_vel.publish(msg)

    def render_dashboard(self):
        # Tạo thanh đo lực bóp ga RT
        bar_len = 16
        pct_norm = self.current_speed_pct / self.max_pct if self.current_speed_pct > 0 else 0.0
        pct_norm = max(0.0, min(1.0, pct_norm))
        filled = int(pct_norm * bar_len)
        bar_rt = "█" * filled + "░" * (bar_len - filled)

        # Trạng thái hướng di chuyển
        dir_hints = []
        if self.target_vx > 0.02: dir_hints.append("TIẾN ▲")
        elif self.target_vx < -0.02: dir_hints.append("LÙI ▼")
        if self.target_vy > 0.02: dir_hints.append("TRƯỢT TRÁI ◄")
        elif self.target_vy < -0.02: dir_hints.append("TRƯỢT PHẢI ►")
        if self.target_wz > 0.05: dir_hints.append("XOAY TRÁI ↺")
        elif self.target_wz < -0.05: dir_hints.append("XOAY PHẢI ↻")
        dir_str = " | ".join(dir_hints) if dir_hints else "ĐỨNG YÊN"

        # Kiểm tra cần gạt có đang bị lệch tâm không
        raw_ls_x = self.axes[0] if len(self.axes) > 0 else 0.0
        raw_ls_y = self.axes[1] if len(self.axes) > 1 else 0.0
        ls_x = self.apply_deadzone(raw_ls_x)
        ls_y = self.apply_deadzone(raw_ls_y)
        raw_rs_x = self.axes[3] if len(self.axes) > 3 else 0.0
        rs_x = self.apply_deadzone(raw_rs_x)
        has_stick = (abs(ls_x) > 0.001 or abs(ls_y) > 0.001 or abs(rs_x) > 0.001)

        # Trạng thái hệ thống
        if self.e_stop:
            status_tag = "!!! PHANH KHẨN CẤP (E-STOP BẬT) !!!"
        elif self.fd < 0:
            status_tag = "CHƯA KẾT NỐI TAY CẦM (Cắm cáp USB hoặc bật Bluetooth)"
        elif self.is_dpad_mode:
            status_tag = f"NÚT 4 HƯỚNG D-PAD [{self.dpad_speed:.2f} m/s] - KHÔNG CẦN ĐẠP GA"
        elif self.current_speed_pct > 0.0:
            if abs(self.target_vx) > 0.01 or abs(self.target_vy) > 0.01 or abs(self.target_wz) > 0.01:
                status_tag = f"ĐANG CHẠY (Ga: {self.current_speed_pct:4.1f}%)"
            else:
                status_tag = f"GIỮ GA {self.current_speed_pct:4.1f}% -> GẠT CẦN LS/RS ĐỂ CHẠY"
        elif has_stick:
            status_tag = "CHƯA BÓP GA RT -> BÓP CÒ RT ĐỂ CHẠY CẦN ANALOG"
        else:
            status_tag = "ĐÃ THẢ GA - PHANH AN TOÀN"

        # In thông tin cập nhật lên 1 dòng Terminal
        out = (
            f"\r\033[K[{self.layout_mode}] RT:[{bar_rt}] {self.current_speed_pct:4.1f}% | "
            f"Vx:{self.target_vx:+.2f} Vy:{self.target_vy:+.2f} Wz:{self.target_wz:+.2f} | "
            f"{dir_str:18s} | {status_tag} "
        )
        sys.stdout.write(out)
        sys.stdout.flush()

        # Hiển thị thông báo Service nếu có
        if self.last_service_msg and (time.time() - self.last_service_time < 3.0):
            print(f"\n[THÔNG BÁO] {self.last_service_msg}")
            self.last_service_msg = ""

    def destroy_node(self):
        self.is_running = False
        try:
            # Gửi dừng xe trước khi tắt
            stop_msg = Twist()
            self.pub_cmd_vel.publish(stop_msg)
            if self.fd >= 0:
                os.close(self.fd)
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    print("=" * 76)
    print("  ĐIỀU KHIỂN AGV 4 BÁNH MECANUM BẰNG TAY CẦM (PS4 / XBOX AUTO-DETECT)")
    print("=" * 76)
    print("  • Nút 4 hướng D-Pad     : KHÓA TỐC ĐỘ 0.08 m/s (KHÔNG CẦN ĐẠP GA RT)")
    print("  • Cò RT (Right Trigger) : Chân ga điều tốc cần xoay Analog từ 5% đến 55%")
    print("  • Cần Analog Trái (LS)  : Tiến / Lùi / Trượt ngang (Holonomic Strafe)")
    print("  • Cần Analog Phải (RS)  : Xoay tròn thân xe tại chỗ")
    print("  • Nút B (Circle trên PS): PHANH KHẨN CẤP (E-STOP)")
    print("  • Nút BACK (Select)     : Đặt lại toạ độ gốc (Reset Odometry) khi xe dừng")
    print("=" * 76)

    node = MecanumGamepadTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("\n\nĐang tắt Teleop Gamepad và dừng xe...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

if __name__ == '__main__':
    main()
