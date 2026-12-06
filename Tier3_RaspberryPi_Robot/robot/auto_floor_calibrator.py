#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
AUTO-FLOOR CALIBRATOR NODE FOR MECANUM AGV (ROS 2 HUMBLE) - PRODUCTION VERSION
===============================================================================
Node tự động 100% hiệu chuẩn sai số trượt và đo tốc độ bánh xe khi đổi sàn:
- TUYỆT ĐỐI KHÔNG THAY ĐỔI THÔNG SỐ ĐỘNG HỌC CƠ KHÍ BẤT BIẾN CỦA XE:
  (Lx=0.080m, Ly=0.095m, R=0.0394m, counts_per_meter=5173.75, cpr=1320.0)
- Tự động quét an toàn vật cản trước & xung quanh qua RPLIDAR C1 (/scan)
- Tự động phát chuỗi xung chuyển động ngắn có định thời (/cmd_vel)
- Kiểm tra Stall Guard an toàn thời gian thực (chống kẹt bánh / cháy cầu H)
- Tách biệt độ trượt bánh cơ học khỏi IMU BNO055 (tính góc quay từ ticks 4 bánh)
- Tính hệ số bù chuẩn xác: k_new = k_curr * (d_odom / d_real)
- Tự động xuất Profile mặt sàn (JSON) & cập nhật an toàn nguyên tử (atomic) kinematics.yaml
- Hỗ trợ MultiThreadedExecutor chống deadlock khi gọi ROS 2 Service (/trigger_auto_floor_calib)
===============================================================================
"""

import os
import sys
import time
import math
import json
import argparse
import threading
from datetime import datetime
from typing import Optional, Tuple, Dict, Any, List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import LaserScan, JointState, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

# Import module toán học lọc LiDAR và trượt
try:
    from floor_calib_math import (
        extract_wall_distance,
        extract_wall_heading_deg,
        compute_slip_factors,
        compute_wheel_speed_and_rpm
    )
except ImportError:
    from .floor_calib_math import (
        extract_wall_distance,
        extract_wall_heading_deg,
        compute_slip_factors,
        compute_wheel_speed_and_rpm
    )

ROBOT_DIR = os.environ.get("AGV_ROBOT_DIR", os.path.expanduser("~/robot"))
CONFIG_DIR = os.environ.get("AGV_ROBOT_CONFIG_DIR", os.path.join(ROBOT_DIR, "config"))
KINEMATICS_FILE = os.path.join(CONFIG_DIR, "kinematics.yaml")
FLOOR_PROFILES_DIR = os.path.join(CONFIG_DIR, "floor_profiles")

# THÔNG SỐ CƠ KHÍ BẤT BIẾN (INVARIANTS - KHÔNG BAO GIỜ THAY ĐỔI)
MECHANICAL_INVARIANTS = {
    "half_wheelbase_lx": 0.080,   # Lx = 80mm
    "half_track_ly": 0.095,       # Ly = 95mm
    "wheel_radius": 0.0394,       # R = 39.4mm (Bánh 80mm)
    "counts_per_meter": 5173.75,  # Ticks/m
    "cpr": 1320.0                 # Ticks/vòng
}
LX_PLUS_LY = MECHANICAL_INVARIANTS["half_wheelbase_lx"] + MECHANICAL_INVARIANTS["half_track_ly"] # 0.175m

# RPLIDAR C1 được gắn xoay 180 độ so với base_link (theo URDF: rpy="0 0 3.1415926")
# Mắt quang học 0 rad quay về đuôi xe, tia góc pi (-pi) hướng về phía trước mũi xe.
LIDAR_MOUNT_OFFSET = math.pi

def euler_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)

def load_current_factors() -> Tuple[float, float, float]:
    """Đọc 3 hệ số hiện tại từ file config/kinematics.yaml."""
    k_lin = 1.0
    k_str = 1.0
    k_ang = 1.0
    if os.path.exists(KINEMATICS_FILE):
        try:
            with open(KINEMATICS_FILE, 'r', encoding='utf-8') as f:
                for line in f:
                    line_s = line.strip()
                    if line_s.startswith('linear_correction_factor:'):
                        k_lin = float(line_s.split(':')[1].split('#')[0].strip())
                    elif line_s.startswith('strafe_correction_factor:'):
                        k_str = float(line_s.split(':')[1].split('#')[0].strip())
                    elif line_s.startswith('angular_correction_factor:'):
                        k_ang = float(line_s.split(':')[1].split('#')[0].strip())
        except Exception:
            pass
    k_lin = max(0.5, min(2.5, k_lin))
    k_str = max(0.5, min(2.5, k_str))
    k_ang = max(0.5, min(2.5, k_ang))
    return (k_lin, k_str, k_ang)

class AutoFloorCalibrator(Node):
    def __init__(self, floor_name: str = "default_floor"):
        super().__init__('auto_floor_calibrator_node')
        self.floor_name = floor_name

        self.cb_group = ReentrantCallbackGroup()

        self.latest_scan: Optional[LaserScan] = None
        self.latest_scan_time: float = 0.0
        self.latest_odom: Optional[Odometry] = None
        self.latest_odom_time: float = 0.0
        self.latest_imu: Optional[Imu] = None
        self.latest_imu_time: float = 0.0
        self.latest_joint_positions: Optional[List[float]] = None
        self.data_lock = threading.Lock()

        # Cumulative wheel-only kinematics (tính trực tiếp từ tích lũy góc quay 4 bánh, độc lập IMU)
        self.accum_wheel_yaw_rad: float = 0.0
        self.accum_wheel_strafe_m: float = 0.0
        self.last_wheel_positions: Optional[List[float]] = None

        # Cumulative IMU yaw tracking (theo dõi góc xoay thực tế liên tục của robot)
        self.accum_imu_yaw_rad: float = 0.0
        self.last_imu_yaw_rad: Optional[float] = None

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, scan_qos, callback_group=self.cb_group)
        self.sub_odom = self.create_subscription(
            Odometry, '/wheel/odom_raw', self.odom_cb, odom_qos, callback_group=self.cb_group)
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data_raw', self.imu_cb, 10, callback_group=self.cb_group)
        self.sub_joints = self.create_subscription(
            JointState, '/joint_states', self.joints_cb, 10, callback_group=self.cb_group)

        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # Service dành cho Web SCADA kích hoạt 1-click
        self.srv_calib = self.create_service(
            Trigger,
            '/trigger_auto_floor_calib',
            self.service_trigger_calib,
            callback_group=self.cb_group
        )

        self.is_calibrating = False
        self.get_logger().info(f"[+] AutoFloorCalibratorNode khởi tạo thành công cho mặt sàn: [{self.floor_name}]")

    def scan_cb(self, msg: LaserScan):
        with self.data_lock:
            self.latest_scan = msg
            self.latest_scan_time = time.time()

    def odom_cb(self, msg: Odometry):
        with self.data_lock:
            self.latest_odom = msg
            self.latest_odom_time = time.time()

    def imu_cb(self, msg: Imu):
        with self.data_lock:
            self.latest_imu = msg
            self.latest_imu_time = time.time()
            ox = msg.orientation.x
            oy = msg.orientation.y
            oz = msg.orientation.z
            ow = msg.orientation.w
            current_yaw = euler_from_quaternion(ox, oy, oz, ow)
            if self.last_imu_yaw_rad is not None:
                dyaw = current_yaw - self.last_imu_yaw_rad
                # Unwrapped cumulative yaw tracking
                dyaw = math.atan2(math.sin(dyaw), math.cos(dyaw))
                self.accum_imu_yaw_rad += dyaw
            self.last_imu_yaw_rad = current_yaw

    def joints_cb(self, msg: JointState):
        with self.data_lock:
            # msg.position chứa rad của 4 bánh [FL, FR, RL, RR]
            if msg.position and len(msg.position) >= 4:
                curr_pos = list(msg.position[:4])
                self.latest_joint_positions = curr_pos
                if self.last_wheel_positions is not None:
                    # Delta rad của 4 bánh
                    d_fl_rad = curr_pos[0] - self.last_wheel_positions[0]
                    d_fr_rad = curr_pos[1] - self.last_wheel_positions[1]
                    d_rl_rad = curr_pos[2] - self.last_wheel_positions[2]
                    d_rr_rad = curr_pos[3] - self.last_wheel_positions[3]

                    # Chuyển đổi sang mét di chuyển của từng bánh xe
                    r = MECHANICAL_INVARIANTS["wheel_radius"]
                    d_fl = d_fl_rad * r
                    d_fr = d_fr_rad * r
                    d_rl = d_rl_rad * r
                    d_rr = d_rr_rad * r

                    # Công thức Forward Kinematics Mecanum chuẩn cơ khí (Khớp phần cứng ESP32 HAL)
                    dtheta_wheel = (-d_fl + d_fr + d_rl - d_rr) / (4.0 * LX_PLUS_LY)
                    dy_wheel = (-d_fl + d_fr - d_rl + d_rr) / 4.0
                    self.accum_wheel_yaw_rad += dtheta_wheel
                    self.accum_wheel_strafe_m += dy_wheel
                self.last_wheel_positions = curr_pos

    def reset_accum_wheel_yaw(self):
        """Đặt lại bộ tích lũy góc quay bánh xe cơ học."""
        with self.data_lock:
            self.accum_wheel_yaw_rad = 0.0
            if self.latest_joint_positions:
                self.last_wheel_positions = list(self.latest_joint_positions)
            else:
                self.last_wheel_positions = None

    def reset_accum_wheel_strafe(self):
        """Đặt lại bộ tích lũy dạt ngang bánh xe cơ học."""
        with self.data_lock:
            self.accum_wheel_strafe_m = 0.0
            if self.latest_joint_positions:
                self.last_wheel_positions = list(self.latest_joint_positions)
            else:
                self.last_wheel_positions = None

    def reset_accum_imu_yaw(self):
        """Đặt lại bộ tích lũy góc quay thân xe đo từ IMU BNO055."""
        with self.data_lock:
            self.accum_imu_yaw_rad = 0.0
            if self.latest_imu is not None:
                ox = self.latest_imu.orientation.x
                oy = self.latest_imu.orientation.y
                oz = self.latest_imu.orientation.z
                ow = self.latest_imu.orientation.w
                self.last_imu_yaw_rad = euler_from_quaternion(ox, oy, oz, ow)
            else:
                self.last_imu_yaw_rad = None

    def stop_robot(self):
        """Phát lệnh dừng khẩn cấp/chủ động."""
        stop_twist = Twist()
        for _ in range(5):
            self.pub_cmd_vel.publish(stop_twist)
            time.sleep(0.04)

    def publish_twist_timed_with_guard(self, vx: float, vy: float, wz: float, duration_s: float) -> bool:
        """
        Phát luồng vận tốc /cmd_vel ở tần số 25Hz trong duration_s.
        Tích hợp Stall Guard an toàn thời gian thực: nếu phát xung mà bánh kẹt > 0.5s thì lập tức ngắt.
        """
        t_start = time.time()
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(wz)

        rate_dt = 0.04  # 25Hz
        last_check_time = time.time()
        guard_timeout = min(0.8, max(0.4, duration_s * 0.7))
        with self.data_lock:
            start_joint_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None

        while (time.time() - t_start) < duration_s and rclpy.ok():
            self.pub_cmd_vel.publish(cmd)
            time.sleep(rate_dt)

            # Stall Guard: Kiểm tra sau guard_timeout xem bánh xe có nhích không
            now = time.time()
            if (now - t_start) >= guard_timeout and (now - last_check_time) >= guard_timeout:
                with self.data_lock:
                    curr_joint_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None
                if start_joint_pos and curr_joint_pos:
                    delta_rads = [abs(c - s) for c, s in zip(curr_joint_pos, start_joint_pos)]
                    if sum(delta_rads) < 0.04:  # Không có bánh nào quay
                        self.get_logger().error("[!] STALL GUARD KÍCH HOẠT: Bánh xe bị kẹt hoặc không đủ lực kéo! Đã phanh dừng.")
                        self.stop_robot()
                        return False
                last_check_time = now

        self.stop_robot()
        return True

    def publish_spin_until_angle(self, wz: float, target_angle_deg: float = 360.0, max_duration_s: float = 14.0) -> bool:
        """
        Quay xe với vận tốc wz cho đến khi góc xoay thực tế đo bởi IMU BNO055 đạt đủ target_angle_deg (~355°).
        Tích hợp Stall Guard an toàn và thời gian chờ tối đa.
        """
        t_start = time.time()
        cmd = Twist()
        cmd.angular.z = float(wz)
        rate_dt = 0.04
        last_check_time = time.time()
        guard_timeout = 0.8
        with self.data_lock:
            start_joint_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None

        while (time.time() - t_start) < max_duration_s and rclpy.ok():
            self.pub_cmd_vel.publish(cmd)
            time.sleep(rate_dt)

            with self.data_lock:
                imu_deg = math.degrees(abs(self.accum_imu_yaw_rad))
            if imu_deg >= (target_angle_deg - 5.0):  # Đã hoàn thành gần 360 độ (355°)
                break

            now = time.time()
            if (now - t_start) >= guard_timeout and (now - last_check_time) >= guard_timeout:
                with self.data_lock:
                    curr_joint_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None
                if start_joint_pos and curr_joint_pos:
                    delta_rads = [abs(c - s) for c, s in zip(curr_joint_pos, start_joint_pos)]
                    if sum(delta_rads) < 0.04:
                        self.get_logger().error("[!] STALL GUARD KÍCH HOẠT: Bánh xe bị kẹt khi xoay!")
                        self.stop_robot()
                        return False
                last_check_time = now

        self.stop_robot()
        return True

    def body_to_laser_angle(self, body_angle: float) -> float:
        """
        Chuyển đổi góc từ hệ quy chiếu thân xe (base_link, REP-103)
        sang hệ quy chiếu quang học của cảm biến LiDAR (laser frame).
        base_link: 0.0 là phía trước, +pi/2 là bên trái, -pi/2 là bên phải, pi là phía sau.
        """
        laser_ang = body_angle + LIDAR_MOUNT_OFFSET
        return math.atan2(math.sin(laser_ang), math.cos(laser_ang))

    def get_body_lidar_distance(self, body_angle: float) -> Optional[float]:
        """Đo khoảng cách vuông góc từ tường theo hướng thân xe body_angle (rad)."""
        laser_ang = self.body_to_laser_angle(body_angle)
        return self.get_lidar_distance(laser_ang)

    def get_body_lidar_heading(self, body_angle: float = 0.0) -> Optional[float]:
        """
        Đo góc hướng thân xe so với pháp tuyến bức tường mốc theo hướng thân xe body_angle (rad).
        Mặc định body_angle = 0.0 là bức tường phía trước mũi xe.
        """
        laser_ang = self.body_to_laser_angle(body_angle)
        samples = []
        for _ in range(5):
            with self.data_lock:
                scan = self.latest_scan
            if scan is not None and scan.ranges:
                h = extract_wall_heading_deg(
                    list(scan.ranges),
                    scan.angle_min,
                    scan.angle_increment,
                    target_angle=laser_ang
                )
                if h is not None:
                    samples.append(h)
            time.sleep(0.08)

        if not samples:
            return None
        samples.sort()
        return samples[len(samples) // 2]

    def get_lidar_distance(self, target_angle: float) -> Optional[float]:
        """Đọc khoảng cách vuông góc từ LiDAR với 5 lần đọc lấy trung vị lọc nhiễu."""
        samples = []
        for _ in range(5):
            with self.data_lock:
                scan = self.latest_scan
            if scan is not None and scan.ranges:
                d = extract_wall_distance(
                    list(scan.ranges),
                    scan.angle_min,
                    scan.angle_increment,
                    target_angle=target_angle
                )
                if d is not None:
                    samples.append(d)
            time.sleep(0.08)

        if not samples:
            return None
        samples.sort()
        return samples[len(samples) // 2]

    def get_lidar_heading(self) -> Optional[float]:
        """Đọc góc hướng so với bức tường phẳng từ LiDAR với trung vị lọc nhiễu."""
        samples = []
        for _ in range(5):
            with self.data_lock:
                scan = self.latest_scan
            if scan is not None and scan.ranges:
                h = extract_wall_heading_deg(
                    list(scan.ranges),
                    scan.angle_min,
                    scan.angle_increment
                )
                if h is not None:
                    samples.append(h)
            time.sleep(0.08)

        if not samples:
            return None
        samples.sort()
        return samples[len(samples) // 2]

    def get_odom_pose(self) -> Optional[Tuple[float, float, float]]:
        """Trả về (x, y, yaw_deg) từ Odometry."""
        with self.data_lock:
            odom = self.latest_odom
        if odom is None:
            return None
        px = odom.pose.pose.position.x
        py = odom.pose.pose.position.y
        ox = odom.pose.pose.orientation.x
        oy = odom.pose.pose.orientation.y
        oz = odom.pose.pose.orientation.z
        ow = odom.pose.pose.orientation.w
        yaw_rad = euler_from_quaternion(ox, oy, oz, ow)
        return (px, py, math.degrees(yaw_rad))

    def run_safety_precheck(self) -> Tuple[bool, str]:
        """Kiểm tra điều kiện an toàn không gian xung quanh trước khi xe tự chạy."""
        self.get_logger().info("[1/4] Đang quét kiểm tra an toàn mặt bằng xung quanh...")
        t_wait = time.time()
        while time.time() - t_wait < 3.0:
            with self.data_lock:
                scan_fresh = (time.time() - self.latest_scan_time) < 1.0 if self.latest_scan_time > 0 else False
                odom_fresh = (time.time() - self.latest_odom_time) < 1.0 if self.latest_odom_time > 0 else False
            if scan_fresh and odom_fresh:
                break
            time.sleep(0.1)

        with self.data_lock:
            now = time.time()
            if self.latest_scan is None or (now - self.latest_scan_time) > 1.5:
                return False, "Không có dữ liệu LiDAR /scan tươi mới! Hãy khởi động sllidar_node trước."
            if self.latest_odom is None or (now - self.latest_odom_time) > 1.5:
                return False, "Không có dữ liệu Odometry /wheel/odom_raw tươi mới! Hãy kiểm tra mecanum_base_node."

        # Kiểm tra khoảng cách phía trước mũi xe (body_angle = 0.0)
        front_dist = self.get_body_lidar_distance(0.0)
        if front_dist is None or front_dist < 0.65:
            return False, f"Vật cản phía trước quá gần ({front_dist if front_dist else 'None'}m < 0.65m). Cần tối thiểu 0.65m để test an toàn!"

        return True, "Không gian an toàn, đủ điều kiện tự động hiệu chuẩn."

    def calibrate_linear_x(self, k_curr_lin: float) -> Optional[Dict[str, float]]:
        """
        Tự động kiểm thử Trục X (Đi thẳng) và đo tốc độ bánh xe.
        Nhịp tiến ngắn an toàn (~0.2m) trong 1.0s, sau đó tự lùi về vị trí cũ để không áp sát tường trước.
        """
        self.get_logger().info("\n>>> BẮT ĐẦU TỰ ĐỘNG HIỆU CHUẨN TRỤC X (TIẾN THẲNG NGẮN AN TOÀN)...")

        test_speeds = [0.15, 0.18]
        duration = 1.0

        for attempt_idx, v_target in enumerate(test_speeds, start=1):
            dist_start = self.get_body_lidar_distance(0.0)
            pose_start = self.get_odom_pose()
            if dist_start is None or pose_start is None:
                self.get_logger().error("[!] Không thể chốt mốc xuất phát Mốc A trục X.")
                return None

            if attempt_idx > 1:
                self.get_logger().warn(
                    f"[!] Sàn ma sát cao. Tự động thử mức {attempt_idx}: {v_target:.2f} m/s trong {duration:.1f}s..."
                )
            else:
                self.get_logger().info(f"[+] Thử tiến nhịp ngắn {v_target:.2f} m/s trong {duration:.1f}s (~0.2m)...")

            ok = self.publish_twist_timed_with_guard(vx=v_target, vy=0.0, wz=0.0, duration_s=duration)
            if not ok:
                return None

            time.sleep(1.0)

            dist_end = self.get_body_lidar_distance(0.0)
            pose_end = self.get_odom_pose()
            if dist_end is None or pose_end is None:
                self.get_logger().error("[!] Không thể chốt mốc kết thúc Mốc B trục X.")
                return None

            d_real = abs(dist_end - dist_start)
            dx_w = pose_end[0] - pose_start[0]
            dy_w = pose_end[1] - pose_start[1]
            yaw_rad = math.radians(pose_start[2])
            dx_body = dx_w * math.cos(yaw_rad) + dy_w * math.sin(yaw_rad)
            d_odom = abs(dx_body)

            if d_real >= 0.08:
                # Đã nhích thành công
                k_lin, err_pct = compute_slip_factors(d_real, d_odom, current_factor=k_curr_lin)
                measured_speed = d_real / duration
                wheel_rpm = (measured_speed / (2.0 * math.pi * MECHANICAL_INVARIANTS["wheel_radius"])) * 60.0

                self.get_logger().info(
                    f"[KẾT QUẢ TRỤC X - THÀNH CÔNG]\n"
                    f" • Hệ số k_lin hiện tại      : {k_curr_lin:.3f}\n"
                    f" • Quãng đường LiDAR đo chuẩn : {d_real:.3f} m\n"
                    f" • Quãng đường Encoder báo   : {d_odom:.3f} m\n"
                    f" • Sai số quãng đường        : {err_pct:+.1f}%\n"
                    f" • Tốc độ xe thực tế trên sàn: {measured_speed:.3f} m/s (Lệnh: {v_target:.2f} m/s)\n"
                    f" • Tốc độ quay bánh xe       : {wheel_rpm:.1f} RPM\n"
                    f" • Hệ số bù trục X đề xuất   : {k_lin:.3f}"
                )

                # Tự động lùi về vị trí mốc cũ để giữ khoảng cách an toàn với tường trước
                self.get_logger().info("[+] Đang lùi về vị trí xuất phát để giữ khoảng cách an toàn với tường...")
                self.publish_twist_timed_with_guard(vx=-v_target, vy=0.0, wz=0.0, duration_s=duration)
                time.sleep(1.0)

                return {
                    "d_real": d_real,
                    "d_odom": d_odom,
                    "factor": k_lin,
                    "error_pct": err_pct,
                    "measured_speed": measured_speed,
                    "wheel_rpm": wheel_rpm,
                    "tested_speed": v_target
                }

        self.get_logger().error("[!] Xe không đủ lực kéo trên trục X sau các mức thử. Hủy chu trình!")
        return None

    def calibrate_strafe_y(self, k_curr_str: float) -> Optional[Dict[str, float]]:
        """
        Tự động kiểm thử Trục Y (Dạt ngang) và đo độ trượt con lăn 45°.
        Tích hợp Adaptive Effort Ramp: Tự động nâng tốc độ dạt nếu sàn cao su/gym cản con lăn.
        """
        self.get_logger().info("\n>>> BẮT ĐẦU TỰ ĐỘNG HIỆU CHUẨN TRỤC Y (DẠT NGANG)...")
        # Quét cả 2 bên hông theo hệ quy chiếu thân xe (base_link):
        # +pi/2 là Bên Trái xe (+Y), -pi/2 là Bên Phải xe (-Y)
        d_left = self.get_body_lidar_distance(math.pi / 2.0)
        d_right = self.get_body_lidar_distance(-math.pi / 2.0)

        # Chọn tường gần hơn làm mốc và kiểm tra xem phía đối diện có đủ chỗ dạt không
        if d_left is not None and (d_right is None or d_left <= d_right):
            if d_right is not None and d_right < 0.50:
                self.get_logger().error(f"[!] Không gian phía bên phải quá hẹp ({d_right:.2f}m < 0.50m) để dạt ra xa tường trái!")
                return None
            nominal_body_angle = math.pi / 2.0
            sign_strafe = -1.0  # Dạt phải (ra xa tường trái)
            dist_start = d_left
            side_desc = "BÊN TRÁI"
        elif d_right is not None:
            if d_left is not None and d_left < 0.50:
                self.get_logger().error(f"[!] Không gian phía bên trái quá hẹp ({d_left:.2f}m < 0.50m) để dạt ra xa tường phải!")
                return None
            nominal_body_angle = -math.pi / 2.0
            sign_strafe = +1.0  # Dạt trái (ra xa tường phải)
            dist_start = d_right
            side_desc = "BÊN PHẢI"
        else:
            self.get_logger().error("[!] Không tìm thấy bức tường hông nào (trái/phải) để đo khoảng cách dạt ngang.")
            return None

        self.get_logger().info(f"[+] Chọn mốc tường {side_desc} (Khoảng cách ban đầu: {dist_start:.3f}m)")

        # Các nấc tốc độ thích ứng lũy tiến (Adaptive Multi-Floor Effort Ramp):
        # Tự động phát hiện và bứt phá trên mọi loại mặt sàn (sàn trơn, sàn gỗ, bê tông, sàn gym/thảm cao su)
        test_strafe_configs = [
            {"speed": 0.35, "duration": 1.2, "pwm_desc": "48% PWM (Sàn trơn)"},
            {"speed": 0.48, "duration": 1.4, "pwm_desc": "58% PWM (Sàn bê tông/nhựa)"},
            {"speed": 0.58, "duration": 1.5, "pwm_desc": "68% PWM (Sàn gym/cao su)"},
            {"speed": 0.65, "duration": 1.6, "pwm_desc": "75% PWM (Kịch trần an toàn)"}
        ]

        for attempt_idx, cfg in enumerate(test_strafe_configs, start=1):
            spd_val = cfg["speed"]
            duration = cfg["duration"]
            pwm_desc = cfg["pwm_desc"]
            v_strafe = sign_strafe * spd_val
            self.reset_accum_wheel_strafe()
            pose_start = self.get_odom_pose()
            d_start_attempt = self.get_body_lidar_distance(nominal_body_angle)
            if pose_start is None or d_start_attempt is None:
                return None

            if attempt_idx > 1:
                self.get_logger().warn(
                    f"[!] Sàn ma sát cao (sàn gym/thảm cao su). Đang tự động nâng công suất lên Nấc {attempt_idx}: {pwm_desc} ({spd_val:.2f} m/s) trong {duration:.1f}s..."
                )
            else:
                self.get_logger().info(f"[+] Thử dạt ngang ở mức Nấc 1: {spd_val:.2f} m/s ({pwm_desc}) trong {duration:.1f}s...")

            ok = self.publish_twist_timed_with_guard(vx=0.0, vy=v_strafe, wz=0.0, duration_s=duration)
            if not ok:
                if attempt_idx < len(test_strafe_configs):
                    time.sleep(1.0)
                    continue
                return None

            time.sleep(1.0)

            dist_end = self.get_body_lidar_distance(nominal_body_angle)
            pose_end = self.get_odom_pose()
            if dist_end is None or pose_end is None:
                self.get_logger().error("[!] Không đọc được mốc kết thúc trục Y.")
                return None

            d_real = abs(dist_end - d_start_attempt)
            with self.data_lock:
                d_wheel_raw = abs(self.accum_wheel_strafe_m)

            dx_w = pose_end[0] - pose_start[0]
            dy_w = pose_end[1] - pose_start[1]
            yaw_rad = math.radians(pose_start[2])
            dy_body = -dx_w * math.sin(yaw_rad) + dy_w * math.cos(yaw_rad)
            d_odom = abs(dy_body) if abs(dy_body) > 1e-4 else d_wheel_raw

            # Ngưỡng nhận diện cự ly tối thiểu: >= 0.04m (4cm) với độ chính xác milimet của LiDAR
            if d_real >= 0.04:
                k_str, err_pct = compute_slip_factors(d_real, d_odom, current_factor=k_curr_str)
                slip_pct = (1.0 - (d_real / d_odom)) * 100.0 if d_odom > 0 else 0.0

                # Đề xuất deadband strafe thích ứng tối ưu cho từng loại mặt sàn
                if attempt_idx == 1:
                    suggested_db_strafe = 25.0
                elif attempt_idx == 2:
                    suggested_db_strafe = 28.0
                elif attempt_idx == 3:
                    suggested_db_strafe = 32.0
                else:
                    suggested_db_strafe = 35.0

                self.get_logger().info(
                    f"[KẾT QUẢ TRỤC Y - DẠT NGANG THÀNH CÔNG]\n"
                    f" • Mức vận tốc hiệu chuẩn    : {spd_val:.2f} m/s ({pwm_desc})\n"
                    f" • Hệ số k_str hiện tại       : {k_curr_str:.3f}\n"
                    f" • Quãng đường LiDAR đo chuẩn  : {d_real:.3f} m\n"
                    f" • Quãng đường Encoder báo    : {d_odom:.3f} m\n"
                    f" • Độ trượt con lăn 45 độ     : {slip_pct:.1f}%\n"
                    f" • Hệ số bù trục Y đề xuất    : {k_str:.3f}\n"
                    f" • Đề xuất deadband_strafe    : {suggested_db_strafe:.1f}% PWM"
                )

                # Tự động dạt ngược về vị trí cũ để trả lại không gian an toàn
                self.get_logger().info("[+] Đang dạt về vị trí xuất phát để duy trì cự ly an toàn...")
                self.publish_twist_timed_with_guard(vx=0.0, vy=-v_strafe, wz=0.0, duration_s=duration)
                time.sleep(1.0)

                return {
                    "d_real": d_real,
                    "d_odom": d_odom,
                    "factor": k_str,
                    "slip_pct": slip_pct,
                    "suggested_db_strafe": suggested_db_strafe,
                    "tested_speed": spd_val
                }

        self.get_logger().error("[!] Xe không đủ lực kéo dạt ngang sau cả 4 nấc thử công suất. Hủy chu trình!")
        return None

    def calibrate_angular_z(self, k_curr_ang: float) -> Optional[Dict[str, float]]:
        """
        Tự động kiểm thử Trục Z:
        - Xoay tròn 360 độ có giám sát góc tích lũy thời gian thực qua IMU BNO055.
        - Kết hợp LiDAR tinh chỉnh góc mốc bức tường trước mặt đạt độ chính xác milimet.
        - Đo góc quay bánh xe cơ học thuần túy từ ticks 4 bánh (cách ly khỏi IMU BNO055).
        - So sánh góc thật (LiDAR + IMU) với góc bánh xe (Wheel Odometry).
        """
        self.get_logger().info("\n>>> BẮT ĐẦU TỰ ĐỘNG HIỆU CHUẨN TRỤC Z (XOAY TRÒN 360 ĐỘ TẠI CHỖ)...")
        heading_start = self.get_body_lidar_heading(0.0)
        if heading_start is None:
            self.get_logger().error("[!] Không nhận diện được bức tường phẳng trước mặt để đo góc.")
            return None

        # Nấc tốc độ xoay thích ứng: 0.75 rad/s và 0.90 rad/s (đảm bảo đủ momen xoắn trên mọi sàn)
        test_angular_speeds = [0.75, 0.90]
        for attempt_idx, w_target in enumerate(test_angular_speeds, start=1):
            self.reset_accum_wheel_yaw()
            self.reset_accum_imu_yaw()
            duration_est = (2.0 * math.pi) / w_target
            if attempt_idx > 1:
                self.get_logger().warn(
                    f"[!] Sàn ma sát xoay cao (sàn gym/thảm). Tự động nâng tốc độ xoay góc lên mức {attempt_idx}: {w_target:.2f} rad/s..."
                )
            else:
                self.get_logger().info(f"[+] Bắt đầu xoay tròn 360 độ ở tốc độ {w_target:.2f} rad/s (Thời lượng ước tính: {duration_est:.1f}s)...")

            ok = self.publish_spin_until_angle(wz=w_target, target_angle_deg=360.0, max_duration_s=duration_est * 1.5 + 2.0)
            if not ok:
                if attempt_idx < len(test_angular_speeds):
                    time.sleep(1.0)
                    continue
                return None

            time.sleep(1.5)

            heading_end = self.get_body_lidar_heading(0.0)
            with self.data_lock:
                imu_yaw_deg = math.degrees(abs(self.accum_imu_yaw_rad))
                wheel_yaw_deg = math.degrees(abs(self.accum_wheel_yaw_rad))

            if heading_end is not None:
                d_heading = heading_end - heading_start
                d_heading = (d_heading + 180.0) % 360.0 - 180.0
                if 280.0 <= imu_yaw_deg <= 440.0 and abs(d_heading) < 35.0:
                    real_yaw_deg = 360.0 + d_heading
                else:
                    real_yaw_deg = imu_yaw_deg
            else:
                d_heading = 0.0
                real_yaw_deg = imu_yaw_deg

            real_abs = abs(real_yaw_deg)
            wheel_abs = abs(wheel_yaw_deg)

            if wheel_abs < 180.0 or real_abs < 180.0:
                if attempt_idx < len(test_angular_speeds):
                    self.get_logger().warn(f"[!] Góc xoay còn nhỏ ({wheel_abs:.1f}°). Thử lại với mức công suất cao hơn...")
                    time.sleep(1.0)
                    continue
                self.get_logger().error(f"[!] Góc xoay quá nhỏ ({wheel_abs:.1f}°). Hủy kết quả!")
                return None

            # Hệ số bù trục Z: k_new = k_curr * (wheel_abs / real_abs)
            k_ang = k_curr_ang * (wheel_abs / real_abs)
            error_pct = ((wheel_abs - real_abs) / real_abs) * 100.0

            self.get_logger().info(
                f"[KẾT QUẢ TRỤC Z - XOAY 360 ĐỘ]\n"
                f" • Hệ số k_ang hiện tại       : {k_curr_ang:.3f}\n"
                f" • Góc xoay thực tế đo        : {real_abs:.2f}° (Lệch tinh chỉnh LiDAR: {d_heading:+.2f}°)\n"
                f" • Góc quay 4 bánh tính từ ticks : {wheel_abs:.2f}°\n"
                f" • Sai lệch góc xoay cơ khí   : {error_pct:+.1f}%\n"
                f" • Hệ số bù trục Z đề xuất    : {k_ang:.3f}"
            )
            return {
                "real_deg": real_abs,
                "wheel_deg": wheel_abs,
                "factor": k_ang,
                "error_pct": error_pct
            }

        return None

    def save_floor_profile(self, res_x: Dict, res_y: Dict, res_z: Dict) -> bool:
        """Lưu toàn bộ kết quả vào Profile JSON và cập nhật kinematics.yaml bằng Atomic Write."""
        k_lin = round(res_x.get("factor", 1.0), 3)
        k_str = round(res_y.get("factor", 1.2), 3)
        k_ang = round(res_z.get("factor", 1.0), 3)
        db_strafe = round(res_y.get("suggested_db_strafe", 28.0), 1)

        # KIỂM TRA BIÊN AN TOÀN VẬT LÝ HỢP LÝ CHO MECANUM AGV
        if not (0.45 <= k_lin <= 2.5):
            self.get_logger().error(f"[!] NGUY HIỂM: k_lin={k_lin} nằm ngoài ngưỡng an toàn [0.45, 2.5]. HỦY LƯU CẤU HÌNH!")
            return False
        if not (0.45 <= k_str <= 2.5):
            self.get_logger().error(f"[!] NGUY HIỂM: k_str={k_str} nằm ngoài ngưỡng an toàn [0.45, 2.5]. HỦY LƯU CẤU HÌNH!")
            return False
        if not (0.45 <= k_ang <= 2.5):
            self.get_logger().error(f"[!] NGUY HIỂM: k_ang={k_ang} nằm ngoài ngưỡng an toàn [0.45, 2.5]. HỦY LƯU CẤU HÌNH!")
            return False

        profile_data = {
            "floor_profile_name": self.floor_name,
            "timestamp": datetime.now().isoformat(),
            "status": "CALIBRATED_VERIFIED",
            "mechanical_invariants": MECHANICAL_INVARIANTS,
            "calibrated_parameters": {
                "linear_correction_factor": k_lin,
                "strafe_correction_factor": k_str,
                "angular_correction_factor": k_ang,
                "deadband_trans": 12.0,
                "deadband_strafe": db_strafe,
                "deadband_rot": 24.0
            },
            "performance_on_floor": {
                "measured_speed_m_s": res_x.get("measured_speed", 0.15),
                "wheel_rpm": res_x.get("wheel_rpm", 36.0),
                "linear_error_pct": res_x.get("error_pct", 0.0),
                "strafe_slip_pct": res_y.get("slip_pct", 0.0),
                "rotation_accuracy_deg": abs(res_z.get("real_deg", 360.0) - 360.0)
            }
        }

        try:
            os.makedirs(FLOOR_PROFILES_DIR, exist_ok=True)
            profile_path = os.path.join(FLOOR_PROFILES_DIR, f"{self.floor_name}.json")
            profile_tmp = profile_path + ".tmp"
            with open(profile_tmp, 'w', encoding='utf-8') as f:
                json.dump(profile_data, f, indent=2, ensure_ascii=False)
            os.replace(profile_tmp, profile_path)
            self.get_logger().info(f"[SUCCESS] Đã lưu Floor Profile vào: {profile_path}")

            # Ghi đè cấu hình kinematics.yaml bằng Atomic Write (F-08)
            yaml_content = (
                "### Cấu hình Tham số Động học Mecanum AGV (Tự động cập nhật bởi AutoFloorCalibrator) ###\n"
                "mecanum_base_node:\n"
                "  ros__parameters:\n"
                f"    # Mặt sàn áp dụng: {self.floor_name}\n"
                f"    # Ngày hiệu chuẩn: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n"
                f"    linear_correction_factor: {k_lin:.3f}\n"
                f"    strafe_correction_factor: {k_str:.3f}\n"
                f"    angular_correction_factor: {k_ang:.3f}\n"
                f"    deadband_strafe: {db_strafe:.1f}\n"
                "    deadband_rot: 24.0\n"
            )
            yaml_tmp = KINEMATICS_FILE + ".tmp"
            with open(yaml_tmp, 'w', encoding='utf-8') as f:
                f.write(yaml_content)
            os.replace(yaml_tmp, KINEMATICS_FILE)
            self.get_logger().info(f"[SUCCESS] Đã ghi đè tham số an toàn vào: {KINEMATICS_FILE}")
            return True
        except Exception as e:
            self.get_logger().error(f"[!] Lỗi khi lưu cấu hình: {e}")
            return False

    def execute_full_auto_calibration(self) -> Tuple[bool, str]:
        """Thực thi toàn bộ chu trình 1-click tự động."""
        if self.is_calibrating:
            return False, "Chu trình hiệu chuẩn đang chạy!"

        self.is_calibrating = True
        try:
            k_curr_lin, k_curr_str, k_curr_ang = load_current_factors()
            self.get_logger().info(
                f"[+] Cấu hình hiện tại nạp từ xe: k_lin={k_curr_lin:.3f}, k_str={k_curr_str:.3f}, k_ang={k_curr_ang:.3f}"
            )

            ok, msg = self.run_safety_precheck()
            if not ok:
                self.is_calibrating = False
                return False, f"Kiểm tra an toàn thất bại: {msg}"

            res_x = self.calibrate_linear_x(k_curr_lin)
            if res_x is None:
                self.is_calibrating = False
                return False, "Hiệu chuẩn Trục X thất bại!"

            time.sleep(1.0)
            res_y = self.calibrate_strafe_y(k_curr_str)
            if res_y is None:
                self.is_calibrating = False
                return False, "Hiệu chuẩn Trục Y thất bại!"

            time.sleep(1.0)
            res_z = self.calibrate_angular_z(k_curr_ang)
            if res_z is None:
                self.is_calibrating = False
                return False, "Hiệu chuẩn Trục Z thất bại!"

            saved = self.save_floor_profile(res_x, res_y, res_z)
            self.is_calibrating = False
            if saved:
                summary = (
                    f"Hiệu chuẩn sàn [{self.floor_name}] hoàn tất!\n"
                    f"k_lin={res_x['factor']:.3f}, k_str={res_y['factor']:.3f}, k_ang={res_z['factor']:.3f}"
                )
                return True, summary
            else:
                return False, "Hệ số tính toán nằm ngoài biên an toàn vật lý hoặc lỗi ghi file!"
        except Exception as e:
            self.stop_robot()
            self.is_calibrating = False
            return False, f"Lỗi ngoại lệ trong quá trình chạy: {e}"

    def service_trigger_calib(self, request, response):
        """Handler cho ROS 2 Service /trigger_auto_floor_calib chạy không nghẽn."""
        success, message = self.execute_full_auto_calibration()
        response.success = success
        response.message = message
        return response

def main():
    parser = argparse.ArgumentParser(description="Auto-Floor Calibrator Node for Mecanum AGV")
    parser.add_argument("--floor", type=str, default="san_moi", help="Tên phân loại mặt sàn (ví dụ: san_gach, san_be_tong)")
    parser.add_argument("--auto", action="store_true", help="Chạy tự động ngay khi khởi động node")
    args, unknown = parser.parse_known_args()

    rclpy.init()
    node = AutoFloorCalibrator(floor_name=args.floor)

    # Sử dụng MultiThreadedExecutor để xử lý đa luồng callback đồng thời (F-01)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    exit_code = 0
    if args.auto:
        print("\n" + "=" * 76)
        print(f"   BẮT ĐẦU CHU TRÌNH TỰ ĐỘNG HIỆU CHUẨN SÀN: [{args.floor.upper()}]")
        print("   (Xe sẽ tự động kiểm tra an toàn, tự nhích trục X, Y và xoay Z)")
        print("=" * 76)
        success, msg = node.execute_full_auto_calibration()
        if success:
            print(f"\n[HOÀN TẤT XUẤT SẮC]\n{msg}")
            exit_code = 0
        else:
            print(f"\n[THẤT BẠI] {msg}")
            exit_code = 1
    else:
        print("\n[+] Node đang chạy ở chế độ Service Standby (MultiThreaded).")
        print("    Bạn có thể kích hoạt từ Web SCADA hoặc gọi lệnh:")
        print("    ros2 service call /trigger_auto_floor_calib std_srvs/srv/Trigger\n")
        try:
            while rclpy.ok():
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass

    node.stop_robot()
    try:
        executor.shutdown()
        spin_thread.join(timeout=0.5)
    except Exception:
        pass

    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass

    os._exit(exit_code)

if __name__ == '__main__':
    main()
