#!/usr/bin/env python3
"""
Mecanum AGV Base Node for ROS 2 Humble
------------------------------------------------------------------------
- Giao tiếp trực tiếp với ESP32 HAL qua UART (/dev/esp32 hoặc ttyUSB)
- Xử lý động học ngược (Inverse Kinematics): Twist (vx, vy, wz) -> MOTORS,fl,fr,rl,rr
- Bù ma sát vùng chết đa hướng (Directional Deadband Compensation):
    + Tịnh tiến (FWD/BACK): ~12%
    + Xoay tại chỗ (ROT_L/ROT_R): ~18%
    + Trượt ngang (LEFT/RIGHT): ~25%
- Giới hạn tốc độ PWM tối đa: 55% để bảo vệ nguồn điện không bị sụt áp (Undervoltage)
- Khởi động mềm (Slew Rate Limiter): Chống giật dòng khởi động của 4 động cơ
- Xử lý động học thuận (Forward Kinematics): 20Hz TELEM -> /wheel/odom_raw
- Xử lý IMU BNO055: TELEM heading -> /imu/data_raw (REP-103 standard)
- Quản lý Watchdog an toàn: Tự động phát lệnh MOTORS,0,0,0,0 nếu mất cmd_vel > 350ms
"""

import math
import os
import sys
import threading
import time
from typing import Optional, Tuple, List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist, Quaternion, TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger

try:
    from mecanum_base.adaptive_velocity_math import calculate_amcl_adaptive_scale, apply_s_curve_slew
except ImportError:
    from adaptive_velocity_math import calculate_amcl_adaptive_scale, apply_s_curve_slew

try:
    import serial
except ImportError:
    serial = None


class MecanumBaseNode(Node):
    def __init__(self):
        super().__init__('mecanum_base_node')

        # --- Parameters ---
        self.declare_parameter('serial_port', '/dev/esp32')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('counts_per_meter', 5173.75)
        self.declare_parameter('cpr', 1320.0)
        self.declare_parameter('half_wheelbase_lx', 0.080)   # Wheelbase 160mm -> Lx = 80mm
        self.declare_parameter('half_track_ly', 0.095)       # Track 190mm -> Ly = 95mm
        self.declare_parameter('wheel_radius', 0.0394)       # Effective radius ~39.4mm
        self.declare_parameter('max_vx', 0.50)               # m/s
        self.declare_parameter('max_vy', 0.65)               # m/s (mở rộng để thích ứng mọi loại sàn, kể cả sàn gym)
        self.declare_parameter('max_wz', 2.00)               # rad/s
        self.declare_parameter('deadband_trans', 12.0)       # PWM %
        self.declare_parameter('deadband_rot', 24.0)         # PWM %
        self.declare_parameter('deadband_strafe', 28.0)      # PWM %
        self.declare_parameter('linear_correction_factor', 1.0) # Hệ số bù tỉ lệ khi đi thẳng (Trục X)
        self.declare_parameter('strafe_correction_factor', 1.0) # Hệ số bù ma sát trượt khi đi ngang (Trục Y)
        self.declare_parameter('angular_correction_factor', 1.0) # Hệ số bù ma sát xoắn khi quay tròn (Trục Z)
        self.declare_parameter('max_pwm', 75.0)              # Giới hạn PWM an toàn mở rộng 75% cho mọi mặt sàn
        self.declare_parameter('pwm_slew_rate', 6.0)         # Max PWM % thay đổi mỗi chu kỳ 40ms (Soft start S-Curve)
        self.declare_parameter('enable_amcl_adaptive_scaling', True) # Bật tính năng tự động hãm tốc độ theo AMCL
        self.declare_parameter('amcl_cov_low', 0.015)        # Ngưỡng hiệp phương sai góc an toàn (rad²)
        self.declare_parameter('amcl_cov_high', 0.080)       # Ngưỡng hiệp phương sai góc nguy hiểm bắt đầu bóp ga
        self.declare_parameter('amcl_min_scale', 0.45)       # Giới hạn sàn tốc độ tối thiểu khi AMCL loãng hạt
        self.declare_parameter('cmd_vel_timeout', 0.35)      # seconds
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')

        self.port_name = self.get_parameter('serial_port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.counts_per_m = float(self.get_parameter('counts_per_meter').value)
        self.cpr = float(self.get_parameter('cpr').value)
        self.lx = float(self.get_parameter('half_wheelbase_lx').value)
        self.ly = float(self.get_parameter('half_track_ly').value)
        self.lx_plus_ly = self.lx + self.ly  # 0.175m
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)

        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_wz = float(self.get_parameter('max_wz').value)

        self.db_trans = float(self.get_parameter('deadband_trans').value)
        self.db_rot = float(self.get_parameter('deadband_rot').value)
        self.db_strafe = float(self.get_parameter('deadband_strafe').value)
        self.linear_correction_factor = float(self.get_parameter('linear_correction_factor').value)
        if self.linear_correction_factor <= 0.1:
            self.linear_correction_factor = 1.0
        self.strafe_correction_factor = float(self.get_parameter('strafe_correction_factor').value)
        if self.strafe_correction_factor <= 0.1:
            self.strafe_correction_factor = 1.0
        self.angular_correction_factor = float(self.get_parameter('angular_correction_factor').value)
        if self.angular_correction_factor <= 0.1:
            self.angular_correction_factor = 1.0
        self.max_pwm = float(self.get_parameter('max_pwm').value)
        self.pwm_slew_rate = float(self.get_parameter('pwm_slew_rate').value)
        self.enable_amcl_adaptive_scaling = bool(self.get_parameter('enable_amcl_adaptive_scaling').value)
        self.amcl_cov_low = float(self.get_parameter('amcl_cov_low').value)
        self.amcl_cov_high = float(self.get_parameter('amcl_cov_high').value)
        self.amcl_min_scale = float(self.get_parameter('amcl_min_scale').value)
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value

        # --- State Variables ---
        self.serial_conn: Optional[serial.Serial] = None
        self.serial_lock = threading.Lock()
        self.is_running = True

        self.target_vx = 0.0
        self.target_vy = 0.0
        self.target_wz = 0.0
        self.last_cmd_vel_time = time.time()
        self.last_sent_pwm = (0, 0, 0, 0)
        self.current_pwm = [0.0, 0.0, 0.0, 0.0]

        # AMCL Adaptive Scaling State
        self.latest_amcl_cov_yaw: Optional[float] = None
        self.latest_amcl_cov_xy: Optional[float] = None
        self.last_amcl_time = 0.0
        self.current_adaptive_scale = 1.0

        # Odometry Integration
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.last_encoder_counts: Optional[Tuple[int, int, int, int]] = None
        self.last_odom_time = time.time()

        # IMU State
        self.initial_heading: Optional[float] = None
        self.last_imu_yaw = 0.0
        self.last_imu_time = time.time()
        self.last_telem_recv_time = time.time()

        # --- Publishers & Subscribers ---
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.pub_odom = self.create_publisher(Odometry, '/wheel/odom_raw', odom_qos)
        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', imu_qos)
        self.pub_joints = self.create_publisher(JointState, '/joint_states', 10)

        self.sub_cmd_vel = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.on_cmd_vel,
            10
        )

        amcl_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.on_amcl_pose,
            amcl_qos
        )

        self.srv_reset_odom = self.create_service(
            Trigger,
            '/reset_odometry',
            self.on_reset_odometry
        )

        # Timers
        # 1. Watchdog & Command Stream Timer (25 Hz)
        self.timer_cmd = self.create_timer(0.04, self.control_loop)

        # Serial Reader Thread
        self.reader_thread = threading.Thread(target=self.serial_worker, daemon=True)
        self.reader_thread.start()

        self.get_logger().info(
            "┌────────────────────────────────────────────────────────┐\n"
            "│   MECANUM AGV BASE NODE KHỞI ĐỘNG THÀNH CÔNG           │\n"
            "├────────────────────────────────────────────────────────┤\n"
            f"│ Cổng Serial       : {self.port_name:<34} │\n"
            f"│ Tỉ lệ Encoder     : {self.counts_per_m:.2f} ticks/m, CPR={self.cpr:.1f}      │\n"
            f"│ Hình học (Lx, Ly) : Lx={self.lx*1000:.1f}mm, Ly={self.ly*1000:.1f}mm (Lx+Ly={self.lx_plus_ly*1000:.1f}mm) │\n"
            f"│ Giới hạn PWM      : Khởi động={self.db_trans:.0f}%, Max={self.max_pwm:.0f}% (Slew={self.pwm_slew_rate:.0f}%)   │\n"
            f"│ Giới hạn Tốc độ   : Vx={self.max_vx:.2f}m/s, Vy={self.max_vy:.2f}m/s, Wz={self.max_wz:.2f}r/s │\n"
            f"│ Bù động học 3 trục: k_lin={self.linear_correction_factor:.3f}, k_str={self.strafe_correction_factor:.3f}, k_ang={self.angular_correction_factor:.3f}  │\n"
            "└────────────────────────────────────────────────────────┘"
        )

    # -------------------------------------------------------------------------
    # SERIAL WORKER & AUTO-RECONNECT
    # -------------------------------------------------------------------------
    def get_candidate_ports(self) -> List[str]:
        rplidar_real = None
        if os.path.exists('/dev/rplidar'):
            try:
                rplidar_real = os.path.realpath('/dev/rplidar')
            except Exception:
                pass

        candidates = [self.port_name, '/dev/esp32', '/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyUSB2', '/dev/ttyACM0', '/dev/ttyACM1']
        valid_ports = []
        for p in candidates:
            if not p or not os.path.exists(p):
                continue
            try:
                real_p = os.path.realpath(p)
                # Tuyệt đối không chiếm nhầm cổng của RPLidar C1
                if rplidar_real and real_p == rplidar_real:
                    continue
                if p not in valid_ports:
                    valid_ports.append(p)
            except Exception:
                pass
        return valid_ports

    def open_serial(self) -> bool:
        if serial is None:
            self.get_logger().error("[!] Thư viện pyserial chưa được cài đặt!")
            return False

        ports_to_try = self.get_candidate_ports()
        if not ports_to_try:
            return False

        for port in ports_to_try:
            try:
                s = serial.Serial(port, self.baudrate, timeout=0.1)
                time.sleep(0.1)
                s.reset_input_buffer()
                s.reset_output_buffer()
                with self.serial_lock:
                    self.serial_conn = s
                self.port_name = port
                self.get_logger().info(f"[+] Kết nối UART thành công tới ESP32 tại cổng: {port}")
                return True
            except (serial.SerialException, OSError):
                continue
        return False

    def send_line(self, line: str):
        with self.serial_lock:
            if self.serial_conn and self.serial_conn.is_open:
                try:
                    payload = (line.strip() + "\n").encode('utf-8')
                    self.serial_conn.write(payload)
                    self.serial_conn.flush()
                except Exception as e:
                    self.get_logger().warn(f"[!] Gửi Serial thất bại: {e}")

    def serial_worker(self):
        buf = bytearray()
        self.last_telem_recv_time = time.time()
        while self.is_running and rclpy.ok():
            if self.serial_conn is None or not self.serial_conn.is_open:
                buf.clear()
                if not self.open_serial():
                    time.sleep(1.0)
                    continue
                self.last_telem_recv_time = time.time()

            # Watchdog: phát hiện treo cổng Serial / URB stall nếu quá 1.5s không có TELEM
            now = time.time()
            if now - self.last_telem_recv_time > 1.5:
                self.get_logger().warn(
                    f"[!] Mất tín hiệu Telemetry từ ESP32 quá {now - self.last_telem_recv_time:.1f}s "
                    "(nghi vấn URB stall / ngắt kết nối). Đang reset UART..."
                )
                with self.serial_lock:
                    try:
                        if self.serial_conn:
                            self.serial_conn.close()
                    except Exception:
                        pass
                    self.serial_conn = None
                self.last_telem_recv_time = time.time()
                buf.clear()
                time.sleep(0.5)
                continue

            try:
                available = 1
                try:
                    if hasattr(self.serial_conn, 'in_waiting') and self.serial_conn.in_waiting:
                        available = max(1, int(self.serial_conn.in_waiting))
                except Exception:
                    available = 1
                chunk = self.serial_conn.read(available)
                if not chunk:
                    time.sleep(0.01)
                    continue
                buf.extend(chunk)
                while b'\n' in buf:
                    pos = buf.index(b'\n')
                    raw_line = buf[:pos].decode('utf-8', errors='ignore').strip()
                    buf = buf[pos + 1:]
                    if raw_line:
                        self.process_incoming_line(raw_line)
            except Exception as e:
                self.get_logger().warn(f"[!] Lỗi cổng Serial: {e}. Đang thử kết nối lại...")
                with self.serial_lock:
                    try:
                        if self.serial_conn:
                            self.serial_conn.close()
                    except Exception:
                        pass
                    self.serial_conn = None
                buf.clear()
                self.last_telem_recv_time = time.time()
                time.sleep(1.0)

    # -------------------------------------------------------------------------
    # TELEMETRY & SENSOR FUSION PARSING
    # -------------------------------------------------------------------------
    def process_incoming_line(self, line: str):
        # Format: TELEM,fl,fr,rl,rr,heading,roll,pitch,mode
        if line.startswith("TELEM,"):
            self.last_telem_recv_time = time.time()
            parts = line.split(',')
            if len(parts) >= 9:
                try:
                    fl = int(parts[1])
                    fr = int(parts[2])
                    rl = int(parts[3])
                    rr = int(parts[4])
                    heading = float(parts[5])
                    roll = float(parts[6])
                    pitch = float(parts[7])
                    mode = int(parts[8])
                    self.update_odometry(fl, fr, rl, rr)
                    self.update_imu(heading, roll, pitch)
                except ValueError:
                    pass
        elif line.startswith("ACK,") or line.startswith("INFO,") or line.startswith("EVT,"):
            self.get_logger().debug(f"[ESP32] {line}")

    def update_odometry(self, fl: int, fr: int, rl: int, rr: int):
        now = time.time()
        dt = now - self.last_odom_time

        if self.last_encoder_counts is None or dt <= 1e-4:
            self.last_encoder_counts = (fl, fr, rl, rr)
            self.last_odom_time = now
            return

        # Tính toán sai phân ticks
        d_fl_ticks = fl - self.last_encoder_counts[0]
        d_fr_ticks = fr - self.last_encoder_counts[1]
        d_rl_ticks = rl - self.last_encoder_counts[2]
        d_rr_ticks = rr - self.last_encoder_counts[3]

        self.last_encoder_counts = (fl, fr, rl, rr)
        self.last_odom_time = now

        # Chuyển đổi ticks -> mét cho từng bánh xe
        d_fl = d_fl_ticks / self.counts_per_m
        d_fr = d_fr_ticks / self.counts_per_m
        d_rl = d_rl_ticks / self.counts_per_m
        d_rr = d_rr_ticks / self.counts_per_m

        # Động học thuận Mecanum (Forward Kinematics) trong hệ quy chiếu xe (base_footprint)
        dx_robot = (d_fl + d_fr + d_rl + d_rr) / (4.0 * self.linear_correction_factor)
        # Hiệu chỉnh độ trượt con lăn khi dạt ngang bằng strafe_correction_factor
        dy_robot = (-d_fl + d_fr - d_rl + d_rr) / (4.0 * self.strafe_correction_factor)
        dtheta = (-d_fl + d_fr + d_rl - d_rr) / (4.0 * self.lx_plus_ly * self.angular_correction_factor)

        vx = dx_robot / dt
        vy = dy_robot / dt
        wz = dtheta / dt

        # Tích lũy vị thế toàn cục (Global Frame Integration)
        # Ưu tiên sử dụng trực tiếp góc Yaw từ IMU BNO055 để không bao giờ bị lệch góc do trượt con lăn Mecanum
        if self.last_imu_yaw is not None:
            heading = self.last_imu_yaw
            self.pose_yaw = self.last_imu_yaw
        else:
            heading = self.pose_yaw + (dtheta / 2.0)
            self.pose_yaw += dtheta
            self.pose_yaw = math.atan2(math.sin(self.pose_yaw), math.cos(self.pose_yaw))

        dx_world = dx_robot * math.cos(heading) - dy_robot * math.sin(heading)
        dy_world = dx_robot * math.sin(heading) + dy_robot * math.cos(heading)

        self.pose_x += dx_world
        self.pose_y += dy_world

        # Xuất thông điệp Odometry
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.pose.pose.position.x = self.pose_x
        msg.pose.pose.position.y = self.pose_y
        msg.pose.pose.position.z = 0.0

        half_yaw = self.pose_yaw * 0.5
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(half_yaw)
        msg.pose.pose.orientation.w = math.cos(half_yaw)

        msg.pose.covariance = [
            0.001, 0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.001, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   1e6, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 1e6, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 1e6, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.05
        ]

        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.linear.z = 0.0
        msg.twist.twist.angular.x = 0.0
        msg.twist.twist.angular.y = 0.0
        msg.twist.twist.angular.z = wz

        msg.twist.covariance = [
            0.002, 0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.002, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   1e6, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 1e6, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 1e6, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.02
        ]

        self.pub_odom.publish(msg)

        # Xuất Joint States (cho 4 bánh xe)
        js = JointState()
        js.header.stamp = msg.header.stamp
        js.name = [
            'joint_wheel_front_left',
            'joint_wheel_front_right',
            'joint_wheel_rear_left',
            'joint_wheel_rear_right'
        ]
        js.position = [
            (fl / self.cpr) * 2.0 * math.pi,
            (fr / self.cpr) * 2.0 * math.pi,
            (rl / self.cpr) * 2.0 * math.pi,
            (rr / self.cpr) * 2.0 * math.pi
        ]
        js.velocity = [
            (d_fl / self.wheel_radius) / dt,
            (d_fr / self.wheel_radius) / dt,
            (d_rl / self.wheel_radius) / dt,
            (d_rr / self.wheel_radius) / dt
        ]
        self.pub_joints.publish(js)

    def update_imu(self, heading_deg: float, roll_deg: float, pitch_deg: float):
        now = time.time()
        dt = now - self.last_imu_time

        if self.initial_heading is None:
            self.initial_heading = heading_deg
            self.last_imu_time = now
            return

        delta_h = heading_deg - self.initial_heading
        while delta_h > 180.0:
            delta_h -= 360.0
        while delta_h < -180.0:
            delta_h += 360.0

        imu_yaw = -math.radians(delta_h)
        d_yaw = imu_yaw - self.last_imu_yaw
        while d_yaw > math.pi:
            d_yaw -= 2.0 * math.pi
        while d_yaw < -math.pi:
            d_yaw += 2.0 * math.pi
        wz_imu = d_yaw / dt if dt > 1e-4 else 0.0
        wz_imu = max(-4.0, min(4.0, wz_imu))
        self.last_imu_yaw = imu_yaw
        self.last_imu_time = now

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame

        r_rad = math.radians(roll_deg)
        p_rad = math.radians(pitch_deg)

        cy = math.cos(imu_yaw * 0.5)
        sy = math.sin(imu_yaw * 0.5)
        cp = math.cos(p_rad * 0.5)
        sp = math.sin(p_rad * 0.5)
        cr = math.cos(r_rad * 0.5)
        sr = math.sin(r_rad * 0.5)

        msg.orientation.w = cr * cp * cy + sr * sp * sy
        msg.orientation.x = sr * cp * cy - cr * sp * sy
        msg.orientation.y = cr * sp * cy + sr * cp * sy
        msg.orientation.z = cr * cp * sy - sr * sp * cy

        msg.orientation_covariance = [
            1e-4, 0.0,  0.0,
            0.0,  1e-4, 0.0,
            0.0,  0.0,  1e-4
        ]

        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = wz_imu
        msg.angular_velocity_covariance = [
            1e-3, 0.0,  0.0,
            0.0,  1e-3, 0.0,
            0.0,  0.0,  1e-3
        ]

        msg.linear_acceleration_covariance[0] = -1.0
        self.pub_imu.publish(msg)

    # -------------------------------------------------------------------------
    # CMD_VEL SUBSCRIPTION & INVERSE KINEMATICS WITH DEADBAND COMPENSATION
    # -------------------------------------------------------------------------
    def on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        # Covariance matrix 6x6 (36 elements):
        # [0]: x_var, [7]: y_var, [35]: yaw_var
        if len(msg.pose.covariance) >= 36:
            self.latest_amcl_cov_xy = float(msg.pose.covariance[0] + msg.pose.covariance[7])
            self.latest_amcl_cov_yaw = float(msg.pose.covariance[35])
            self.last_amcl_time = time.time()

    def on_cmd_vel(self, msg: Twist):
        self.target_vx = max(-self.max_vx, min(self.max_vx, msg.linear.x))
        self.target_vy = max(-self.max_vy, min(self.max_vy, msg.linear.y))
        self.target_wz = max(-self.max_wz, min(self.max_wz, msg.angular.z))
        self.last_cmd_vel_time = time.time()

    def control_loop(self):
        now = time.time()
        # Watchdog: Tự động ngắt nếu mất luồng lệnh > cmd_vel_timeout
        if now - self.last_cmd_vel_time > self.cmd_vel_timeout:
            self.target_vx = 0.0
            self.target_vy = 0.0
            self.target_wz = 0.0

        if abs(self.target_vx) < 1e-4 and abs(self.target_vy) < 1e-4 and abs(self.target_wz) < 1e-4:
            if self.last_sent_pwm != (0, 0, 0, 0):
                self.send_line("MOTORS,0,0,0,0")
                self.last_sent_pwm = (0, 0, 0, 0)
                self.current_pwm = [0.0, 0.0, 0.0, 0.0]
            return

        # Thuật toán Adaptive Velocity Scaling dựa trên sức khỏe hạt AMCL
        if self.enable_amcl_adaptive_scaling and (now - self.last_amcl_time < 2.0):
            self.current_adaptive_scale = calculate_amcl_adaptive_scale(
                self.latest_amcl_cov_yaw,
                self.latest_amcl_cov_xy,
                self.amcl_cov_low,
                self.amcl_cov_high,
                self.amcl_min_scale
            )
        else:
            self.current_adaptive_scale = 1.0

        # Áp dụng hệ số suy giảm thích nghi k_scale vào vận tốc góc wz và dạt ngang vy (chống văng hạt)
        effective_wz = self.target_wz * self.current_adaptive_scale
        effective_vy = (self.target_vy * self.strafe_correction_factor) * self.current_adaptive_scale
        rot_component = self.lx_plus_ly * self.angular_correction_factor * effective_wz
        effective_vx = self.target_vx * self.linear_correction_factor

        # Inverse Kinematics cho Mecanum 4 bánh (Khớp phần cứng ESP32 HAL)
        v_fl = effective_vx - effective_vy - rot_component
        v_fr = effective_vx + effective_vy + rot_component
        v_rl = effective_vx - effective_vy + rot_component
        v_rr = effective_vx + effective_vy - rot_component

        wheel_vels = [v_fl, v_fr, v_rl, v_rr]

        # Tính toán Deadband đa hướng
        mag_trans = abs(self.target_vx)
        mag_strafe = abs(effective_vy)
        mag_rot = abs(rot_component)
        total_mag = mag_trans + mag_strafe + mag_rot

        if total_mag > 1e-4:
            base_deadband = (
                (mag_trans * self.db_trans) +
                (mag_strafe * self.db_strafe) +
                (mag_rot * self.db_rot)
            ) / total_mag
            if mag_rot > 0.01:
                base_deadband = max(base_deadband, min(self.db_rot, 24.0))
        else:
            base_deadband = self.db_trans

        # Giới hạn deadband hợp lý
        base_deadband = max(5.0, min(self.max_pwm - 5.0, base_deadband))

        # Nhu cầu công suất chuẩn hóa theo trục vận hành để đáp ứng mọi loại sàn (kể cả sàn gym 70%+)
        norm_vx = abs(self.target_vx) / self.max_vx if self.max_vx > 1e-4 else 0.0
        norm_vy = abs(effective_vy) / self.max_vy if self.max_vy > 1e-4 else 0.0
        norm_wz = abs(effective_wz) / self.max_wz if self.max_wz > 1e-4 else 0.0
        motion_demand = min(1.0, max(norm_vx, norm_vy, norm_wz))

        max_wheel_req = max(abs(v) for v in wheel_vels)
        scale_factor = 1.0
        v_peak_limit = self.max_vx + self.max_vy + (self.lx_plus_ly * self.max_wz)
        if max_wheel_req > v_peak_limit and v_peak_limit > 1e-4:
            scale_factor = v_peak_limit / max_wheel_req

        pwm_list = []
        for i, v in enumerate(wheel_vels):
            v_scaled = v * scale_factor
            if abs(v_scaled) < 1e-4:
                target_p = 0.0
            else:
                sign = 1.0 if v_scaled > 0 else -1.0
                ratio = abs(v_scaled) / max_wheel_req if max_wheel_req > 1e-4 else 1.0
                wheel_demand = min(1.0, motion_demand * ratio)
                # Ánh xạ tuyến tính từ deadband khởi động đến max_pwm (hỗ trợ tới 75% cho mọi mặt sàn)
                target_p = sign * (base_deadband + (self.max_pwm - base_deadband) * wheel_demand)

            # Khởi động mềm S-Curve Slew Rate Limiter: chống sụt áp và triệt tiêu giật ma sát Stribeck
            target_p = apply_s_curve_slew(self.current_pwm[i], target_p, self.pwm_slew_rate)

            self.current_pwm[i] = target_p
            pwm_int = int(round(target_p))
            pwm_int = max(-int(self.max_pwm), min(int(self.max_pwm), pwm_int))
            pwm_list.append(pwm_int)

        cmd_pwm = (pwm_list[0], pwm_list[1], pwm_list[2], pwm_list[3])
        self.send_line(f"MOTORS,{cmd_pwm[0]},{cmd_pwm[1]},{cmd_pwm[2]},{cmd_pwm[3]}")
        self.last_sent_pwm = cmd_pwm

    # -------------------------------------------------------------------------
    # RESET ODOMETRY SERVICE
    # -------------------------------------------------------------------------
    def on_reset_odometry(self, request, response):
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0
        self.initial_heading = None
        self.last_encoder_counts = None
        self.current_pwm = [0.0, 0.0, 0.0, 0.0]
        self.last_sent_pwm = (0, 0, 0, 0)
        self.send_line("ZERO")
        response.success = True
        response.message = "Đã xóa bộ đếm Encoder ESP32 và đặt lại Odometry về gốc (0, 0, 0)!"
        self.get_logger().info(f"[+] Service: {response.message}")
        return response

    def destroy_node(self):
        self.is_running = False
        self.send_line("MOTORS,0,0,0,0")
        with self.serial_lock:
            if self.serial_conn:
                try:
                    self.serial_conn.close()
                except Exception:
                    pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MecanumBaseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
