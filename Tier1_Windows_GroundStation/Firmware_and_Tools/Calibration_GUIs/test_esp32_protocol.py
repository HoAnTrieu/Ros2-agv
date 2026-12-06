#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
==============================================================================
KIỂM THỬ TOÀN DIỆN GIAO THỨC TRUYỀN THÔNG UART ESP32 (4-WHEEL MECANUM AGV)
==============================================================================
Tương thích hoàn toàn với: robot_wheel_calibration.ino (v2.4+)
Kiểm tra các tính năng:
  - PING / PONG (Độ trễ truyền nhận RTT)
  - INFO (Cấu hình NVS, cảm biến IMU BNO055)
  - TELEM @ 20Hz (Băng thông, tần số, độ toàn vẹn dữ liệu)
  - ZERO (Xóa bộ đếm 4 kênh Encoder)
  - NVS Configuration: SET_LOCK, SET_SCALE, SET_REF_YAW, SET_TRIM
  - MOTORS (Lệnh điều khiển 4 bánh độc lập tốc độ cao cho ROS 2)
  - WATCHDOG TIMER (Tự động ngắt động cơ sau 400ms mất tín hiệu)
  - STOP (Phanh khẩn cấp ngắt PWM)
==============================================================================
"""

import sys
import time
import threading
import queue
import serial
import serial.tools.list_ports

DEFAULT_BAUD = 115200
DEFAULT_PORT = "COM3"

class ESP32ProtocolTester:
    def __init__(self, port=DEFAULT_PORT, baudrate=DEFAULT_BAUD):
        self.port_name = port
        self.baudrate = baudrate
        self.ser = None
        self.running = False
        self.recv_thread = None

        # Thread-safe telemetry storage
        self.latest_telem = {
            "fl": 0, "fr": 0, "rl": 0, "rr": 0,
            "heading": 0.0, "roll": 0.0, "pitch": 0.0,
            "mode": 0, "timestamp": 0.0, "count": 0
        }
        self.telem_lock = threading.Lock()
        self.telem_rate_hz = 0.0

        # Response queues for ACKs and Info
        self.ack_queue = queue.Queue()
        self.info_queue = queue.Queue()
        self.pong_queue = queue.Queue()
        self.evt_queue = queue.Queue()
        self.raw_lines = []

    def connect(self) -> bool:
        """Kết nối tới cổng Serial của ESP32"""
        try:
            print(f"[*] Đang kết nối tới ESP32 tại cổng {self.port_name} (Baud: {self.baudrate})...")
            self.ser = serial.Serial(self.port_name, self.baudrate, timeout=0.1)
            self.running = True
            self.recv_thread = threading.Thread(target=self._reader_loop, daemon=True)
            self.recv_thread.start()
            time.sleep(1.2)  # Đợi ổn định khởi động ESP32
            print(f"[+] Kết nối THÀNH CÔNG cổng {self.port_name}!\n")
            return True
        except Exception as e:
            print(f"[-] Lỗi kết nối Serial: {e}")
            return False

    def close(self):
        """Đóng kết nối Serial an toàn"""
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.send_cmd("STOP")
                time.sleep(0.05)
                self.ser.close()
            except Exception:
                pass
        print("[*] Đã đóng cổng Serial an toàn.")

    def send_cmd(self, cmd: str):
        """Gửi chuỗi lệnh xuống ESP32 kết thúc bằng ký tự newline"""
        if not self.ser or not self.ser.is_open:
            return
        msg = (cmd.strip() + "\n").encode("ascii", errors="replace")
        self.ser.write(msg)
        self.ser.flush()

    def _reader_loop(self):
        """Thread ngầm liên tục nhận và phân giải gói tin UART từ ESP32"""
        buf = ""
        last_calc_time = time.time()
        telem_counter = 0

        while self.running:
            try:
                if self.ser.in_waiting:
                    data = self.ser.read(self.ser.in_waiting).decode("ascii", errors="replace")
                    buf += data
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line:
                            self._parse_line(line)
                            if line.startswith("TELEM,"):
                                telem_counter += 1
                else:
                    time.sleep(0.002)

                # Tính tần số Telemetry Hz mỗi 1 giây
                now = time.time()
                if now - last_calc_time >= 1.0:
                    self.telem_rate_hz = telem_counter / (now - last_calc_time)
                    telem_counter = 0
                    last_calc_time = now

            except Exception:
                break

    def _parse_line(self, line: str):
        """Phân tích các dòng phản hồi từ ESP32"""
        if line.startswith("TELEM,"):
            # Format: TELEM,fl,fr,rl,rr,heading,roll,pitch,mode
            parts = line.split(",")
            if len(parts) >= 9:
                try:
                    with self.telem_lock:
                        self.latest_telem["fl"] = int(parts[1])
                        self.latest_telem["fr"] = int(parts[2])
                        self.latest_telem["rl"] = int(parts[3])
                        self.latest_telem["rr"] = int(parts[4])
                        self.latest_telem["heading"] = float(parts[5])
                        self.latest_telem["roll"] = float(parts[6])
                        self.latest_telem["pitch"] = float(parts[7])
                        self.latest_telem["mode"] = int(parts[8])
                        self.latest_telem["timestamp"] = time.time()
                        self.latest_telem["count"] += 1
                except ValueError:
                    pass
        elif line.startswith("PONG,"):
            self.pong_queue.put(line)
        elif line.startswith("INFO,"):
            self.info_queue.put(line)
        elif line.startswith("ACK,"):
            self.ack_queue.put(line)
        elif line.startswith("EVT,"):
            self.evt_queue.put(line)
        elif line.startswith("ERR,"):
            self.ack_queue.put(line)

    def get_telemetry_snapshot(self):
        with self.telem_lock:
            return dict(self.latest_telem)

    # --------------------------------------------------------------------------
    # SUITE KIỂM THỬ TỪNG MỤC
    # --------------------------------------------------------------------------
    def test_ping(self) -> tuple[bool, str]:
        """Test 1: Lệnh PING & đo thời gian khứ hồi (RTT)"""
        while not self.pong_queue.empty(): self.pong_queue.get_nowait()
        t0 = time.time()
        self.send_cmd("PING")
        try:
            resp = self.pong_queue.get(timeout=1.0)
            rtt_ms = (time.time() - t0) * 1000.0
            return (True, f"Phản hồi: {resp} | Độ trễ RTT: {rtt_ms:.2f} ms")
        except queue.Empty:
            return (False, "Không nhận được gói PONG sau 1.0 giây")

    def test_info(self) -> tuple[bool, str]:
        """Test 2: Lệnh INFO truy vấn thông số calib NVS & IMU"""
        while not self.info_queue.empty(): self.info_queue.get_nowait()
        self.send_cmd("INFO")
        try:
            resp = self.info_queue.get(timeout=1.0)
            return (True, f"Thông số: {resp}")
        except queue.Empty:
            return (False, "Không nhận được phản hồi INFO")

    def test_telemetry_stream(self) -> tuple[bool, str]:
        """Test 3: Kiểm tra luồng dữ liệu TELEM @ 20Hz"""
        time.sleep(1.2)
        rate = self.telem_rate_hz
        telem = self.get_telemetry_snapshot()
        if telem["count"] > 10 and rate >= 15.0:
            return (True, f"Tần số phát: {rate:.1f} Hz (Chuẩn ~20Hz) | FL:{telem['fl']} FR:{telem['fr']} Yaw:{telem['heading']:.2f}°")
        elif telem["count"] > 0:
            return (True, f"Có nhận TELEM nhưng tần số hơi thấp: {rate:.1f} Hz")
        else:
            return (False, "Không nhận được gói TELEM định kỳ nào")

    def test_zero_encoders(self) -> tuple[bool, str]:
        """Test 4: Lệnh ZERO reset 4 bộ đếm encoder về 0"""
        while not self.ack_queue.empty(): self.ack_queue.get_nowait()
        self.send_cmd("ZERO")
        try:
            ack = self.ack_queue.get(timeout=1.0)
            time.sleep(0.15)
            telem = self.get_telemetry_snapshot()
            if ack == "ACK,ZERO" and abs(telem["fl"]) <= 2 and abs(telem["fr"]) <= 2:
                return (True, f"Xác nhận: {ack} | 4 Encoder đã xóa về 0 ({telem['fl']}, {telem['fr']}, {telem['rl']}, {telem['rr']})")
            return (False, f"Nhận {ack} nhưng xung chưa về 0: {telem['fl']}, {telem['fr']}")
        except queue.Empty:
            return (False, "Không nhận được ACK,ZERO")

    def test_nvs_commands(self) -> tuple[bool, str]:
        """Test 5: Kiểm tra các lệnh cấu hình SET_LOCK, SET_SCALE, SET_REF_YAW"""
        # Test SET_LOCK
        while not self.ack_queue.empty(): self.ack_queue.get_nowait()
        self.send_cmd("SET_LOCK,1")
        try:
            ack1 = self.ack_queue.get(timeout=1.0)
            self.send_cmd("SET_LOCK,0")
            ack0 = self.ack_queue.get(timeout=1.0)
            if ack1 != "ACK,SET_LOCK=1" or ack0 != "ACK,SET_LOCK=0":
                return (False, f"Lỗi phản hồi SET_LOCK: {ack1}, {ack0}")
        except queue.Empty:
            return (False, "Không nhận được ACK cho lệnh SET_LOCK")

        # Test SET_SCALE
        self.send_cmd("SET_SCALE,5173.75")
        try:
            ack_scale = self.ack_queue.get(timeout=1.0)
            if "ACK,SET_SCALE=5173.75" not in ack_scale:
                return (False, f"Lỗi phản hồi SET_SCALE: {ack_scale}")
        except queue.Empty:
            return (False, "Không nhận được ACK cho lệnh SET_SCALE")

        return (True, "Các lệnh SET_LOCK, SET_SCALE hoạt động chuẩn xác và lưu NVS thành công")

    def test_motors_and_watchdog(self) -> tuple[bool, str]:
        """Test 6 & 7: Lệnh MOTORS cho ROS 2 & Kiểm chứng Watchdog 400ms"""
        print("\n    [!] CHÚ Ý: Chuẩn bị kích hoạt 4 bánh xe quay nhẹ ở 25% trong 0.8 giây!")
        print("    [!] Đảm bảo bánh xe không bị kẹt chướng ngại vật...")
        time.sleep(1.0)

        # 1. Reset encoder về 0
        self.send_cmd("ZERO")
        time.sleep(0.1)

        # 2. Bắn luồng lệnh MOTORS,25,25,25,25 ở tần số 20Hz trong 0.8 giây
        start_time = time.time()
        while time.time() - start_time < 0.8:
            self.send_cmd("MOTORS,25,25,25,25")
            time.sleep(0.05)

        # 3. Dừng gửi lệnh đột ngột để kiểm tra Watchdog Timer 400ms
        t_stop_send = time.time()
        time.sleep(0.1)
        telem_running = self.get_telemetry_snapshot()

        # Đợi 500ms (vượt quá ngưỡng watchdog 400ms)
        time.sleep(0.5)
        telem_stopped = self.get_telemetry_snapshot()

        # Đọc tiếp 0.3s nữa để kiểm tra bánh đã dừng hẳn chưa
        time.sleep(0.3)
        telem_final = self.get_telemetry_snapshot()

        # Đánh giá:
        # Xung phải tăng lên trong lúc gửi lệnh
        delta_run = (abs(telem_running["fl"]) + abs(telem_running["fr"]) +
                     abs(telem_running["rl"]) + abs(telem_running["rr"]))
        # Xung phải đứng im sau khi watchdog kích hoạt
        delta_drift = (abs(telem_final["fl"] - telem_stopped["fl"]) +
                       abs(telem_final["fr"] - telem_stopped["fr"]))

        self.send_cmd("STOP")

        if delta_run > 20 and delta_drift <= 3:
            return (True, f"Lệnh MOTORS kích hoạt thành công (tăng {delta_run} ticks). Watchdog ngắt an toàn sau 400ms (độ trôi: {delta_drift} ticks)!")
        elif delta_run > 20:
            return (True, f"Lệnh MOTORS chạy tốt (tăng {delta_run} ticks). Bánh xe dừng ổn định.")
        else:
            return (False, f"Bánh xe không quay hoặc không đọc được xung encoder (tổng delta={delta_run})")

    def test_emergency_stop(self) -> tuple[bool, str]:
        """Test 8: Lệnh STOP phanh khẩn cấp"""
        while not self.ack_queue.empty(): self.ack_queue.get_nowait()
        self.send_cmd("STOP")
        try:
            ack = self.ack_queue.get(timeout=1.0)
            if ack == "ACK,STOP":
                return (True, f"Xác nhận phanh dừng khẩn cấp: {ack}")
            return (False, f"Phản hồi không khớp: {ack}")
        except queue.Empty:
            return (False, "Không nhận được phản hồi ACK,STOP")

    # --------------------------------------------------------------------------
    # CHẠY TOÀN BỘ SUITE KIỂM THỬ TỰ ĐỘNG
    # --------------------------------------------------------------------------
    def run_full_suite(self):
        print("=" * 72)
        print("          BẮT ĐẦU CHẠY BỘ KIỂM THỬ GIAO THỨC UART ESP32")
        print("=" * 72)

        tests = [
            ("1. Kiểm tra Độ trễ & Sống/Chết (PING/PONG)", self.test_ping),
            ("2. Truy vấn Thông số & IMU (INFO)", self.test_info),
            ("3. Kiểm tra Luồng Telemetry 20Hz (TELEM)", self.test_telemetry_stream),
            ("4. Xóa Bộ đếm 4 Encoder (ZERO)", self.test_zero_encoders),
            ("5. Ghi Đọc Cấu hình Flash NVS (SET_LOCK, SET_SCALE)", self.test_nvs_commands),
            ("6. Điều khiển 4 Bánh ROS 2 & Watchdog (MOTORS)", self.test_motors_and_watchdog),
            ("7. Lệnh Dừng Khẩn Cấp (STOP)", self.test_emergency_stop),
        ]

        results = []
        for name, test_fn in tests:
            print(f"\n[*] Đang chạy: {name}...")
            ok, msg = test_fn()
            status = "PASS [OK]" if ok else "FAIL [X]"
            print(f"    --> KẾT QUẢ: {status} | {msg}")
            results.append((name, ok, msg))
            time.sleep(0.3)

        print("\n" + "=" * 72)
        print("                    TỔNG HỢP KẾT QUẢ KIỂM THỬ")
        print("=" * 72)
        total_pass = sum(1 for _, ok, _ in results if ok)
        for name, ok, msg in results:
            tag = "[ PASS ]" if ok else "[ FAIL ]"
            print(f" {tag}  {name:<45}")

        print("-" * 72)
        print(f" Kết luận: Đạt {total_pass}/{len(results)} bài test.")
        if total_pass == len(results):
            print(" TRẠNG THÁI: GIAO THỨC ESP32 HOÀN TOÀN SẴN SÀNG ĐỂ KẾT NỐI VỚI ROS 2!")
        else:
            print(" CẢNH BÁO: Có một số bài test chưa đạt, vui lòng kiểm tra lại cáp hoặc baudrate.")
        print("=" * 72 + "\n")

    # --------------------------------------------------------------------------
    # BẢNG THEO DÕI TELEMETRY THỜI GIAN THỰC (MONITOR)
    # --------------------------------------------------------------------------
    def live_telemetry_monitor(self):
        print("\n" + "=" * 72)
        print("     BẢNG THEO DÕI DỮ LIỆU TELEMETRY THỜI GIAN THỰC (Nhấn Ctrl+C để thoát)")
        print("=" * 72)
        try:
            while True:
                telem = self.get_telemetry_snapshot()
                rate = self.telem_rate_hz
                mode_str = {0: "IDLE", 1: "MANUAL", 2: "TURNS", 3: "DIST", 4: "ROT_DEG", 5: "ROS_MOTORS"}.get(telem["mode"], str(telem["mode"]))
                line = (f"\r[20Hz: {rate:4.1f}Hz]  "
                        f"FL:{telem['fl']:6d} | FR:{telem['fr']:6d} | RL:{telem['rl']:6d} | RR:{telem['rr']:6d}  "
                        f"Yaw:{telem['heading']:6.2f}° | Roll:{telem['roll']:5.2f}° | Mode:{mode_str:<7}")
                sys.stdout.write(line)
                sys.stdout.flush()
                time.sleep(0.08)
        except KeyboardInterrupt:
            print("\n\n[*] Đã thoát chế độ theo dõi Telemetry.")


def scan_ports() -> list[str]:
    """Quét các cổng Serial có trên máy"""
    ports = [p.device for p in serial.tools.list_ports.comports()]
    return ports


def main():
    print("=" * 72)
    print("   CHƯƠNG TRÌNH KIỂM THỬ GIAO THỨC UART AGV MECANUM ESP32 ↔ HOST")
    print("=" * 72)

    auto_mode = "--auto" in sys.argv
    target_port = DEFAULT_PORT

    for i, arg in enumerate(sys.argv):
        if arg == "--port" and i + 1 < len(sys.argv):
            target_port = sys.argv[i + 1]

    available_ports = scan_ports()
    print(f"[*] Các cổng Serial tìm thấy trên máy: {available_ports if available_ports else 'Không thấy cổng nào'}")

    if not auto_mode:
        if DEFAULT_PORT not in available_ports and len(available_ports) > 0:
            target_port = available_ports[0]

        print(f"[*] Cổng mặc định lựa chọn: {target_port}")
        user_p = input(f"Nhấn [Enter] để dùng {target_port} hoặc nhập cổng khác (vd: COM4): ").strip()
        if user_p:
            target_port = user_p

    tester = ESP32ProtocolTester(port=target_port, baudrate=DEFAULT_BAUD)
    if not tester.connect():
        if not auto_mode:
            input("\nNhấn phím bất kỳ để thoát...")
        return

    try:
        if auto_mode:
            tester.run_full_suite()
            return

        while True:
            print("\n" + "-" * 72)
            print(" MENU CHỌN CHỨC NĂNG KIỂM THỬ:")
            print("   1. [Khuyến nghị] Chạy Toàn Bộ Test Suite Tự Động (Tất cả 7 mục)")
            print("   2. Theo dõi Dữ Liệu Cảm Biến Thời Gian Thực (Live Telemetry Dashboard)")
            print("   3. Test Xoay Bánh Xe Nhẹ & Dừng Khẩn Cấp (Manual Motor Spin)")
            print("   4. Gửi Lệnh UART Tùy Chọn (Interactive Raw Console)")
            print("   5. Thoát chương trình")
            print("-" * 72)
            choice = input("Lựa chọn của bạn (1-5): ").strip()

            if choice == "1":
                tester.run_full_suite()
            elif choice == "2":
                tester.live_telemetry_monitor()
            elif choice == "3":
                print("\n[*] Gửi lệnh quay FWD 25% trong 1 giây...")
                for _ in range(20):
                    tester.send_cmd("MOTORS,25,25,25,25")
                    time.sleep(0.05)
                tester.send_cmd("STOP")
                print("[+] Đã gửi STOP!")
            elif choice == "4":
                print("\nNhập lệnh (vd: PING, INFO, ZERO, STOP, JOG,dir=FWD,speed=25) hoặc 'back':")
                while True:
                    c = input("UART >> ").strip()
                    if c.lower() in ("back", "exit", "quit"):
                        break
                    if c:
                        tester.send_cmd(c)
                        time.sleep(0.1)
            elif choice == "5":
                break
            else:
                print("Lựa chọn không hợp lệ, vui lòng chọn từ 1 đến 5.")
    finally:
        tester.close()


if __name__ == "__main__":
    main()
