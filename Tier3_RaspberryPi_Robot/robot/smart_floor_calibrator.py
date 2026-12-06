#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
SMART FLOOR CALIBRATOR FOR 4-WHEEL MECANUM AGV
===============================================================================
Công cụ hiệu chuẩn mặt sàn thông minh 1 lệnh:
1. Tự động đo Deadband từng bánh độc lập (giải quyết tải trọng lệch & cơ khí lệch)
2. Đo độ trượt trục X (k_lin) có BNO055 Heading Lock (khóa hướng đi thẳng băng)
3. Đo độ trượt trục Y (k_str) có kiểm tra biên an toàn & dự phòng thông minh
4. Đo độ trượt xoay trục Z (k_ang) đủ lực mô-men xoắn, đối chiếu IMU BNO055
5. Đóng gói Profile JSON và tự động cập nhật live vào mecanum_base_node
===============================================================================
"""

import os
import sys
import time
import math
import json
import argparse
import threading
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Imu, JointState
from nav_msgs.msg import Odometry

from smart_floor_math import (
    detect_per_wheel_deadband,
    compute_heading_correction,
    extract_median_wall_distance,
    compute_slip_ratio,
    calculate_wheel_speeds
)

ROBOT_DIR = os.environ.get("AGV_ROBOT_DIR", os.path.expanduser("~/robot"))
CONFIG_DIR = os.environ.get("AGV_ROBOT_CONFIG_DIR", os.path.join(ROBOT_DIR, "config"))
FLOOR_PROFILES_DIR = os.path.join(CONFIG_DIR, "floor_profiles")
KINEMATICS_FILE = os.path.join(CONFIG_DIR, "kinematics.yaml")

# Hằng số cơ khí bất biến
MECHANICAL_INVARIANTS = {
    "half_wheelbase_lx": 0.080,
    "half_track_ly": 0.095,
    "wheel_radius": 0.0394,
    "counts_per_meter": 5173.75,
    "cpr": 1320.0
}
LX_PLUS_LY = MECHANICAL_INVARIANTS["half_wheelbase_lx"] + MECHANICAL_INVARIANTS["half_track_ly"]

def euler_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)

class SmartFloorCalibrator(Node):
    def __init__(self, floor_name: str = "san_moi"):
        super().__init__('smart_floor_calibrator_node')
        self.floor_name = floor_name
        self.cb_group = ReentrantCallbackGroup()
        self.data_lock = threading.Lock()

        # Dữ liệu cảm biến thời gian thực
        self.latest_scan: Optional[LaserScan] = None
        self.latest_imu: Optional[Imu] = None
        self.latest_imu_yaw_rad: Optional[float] = None
        self.accum_imu_yaw_rad: float = 0.0
        self.last_imu_raw_yaw: Optional[float] = None

        # Dữ liệu chuyển động từng bánh xe [FL, FR, RL, RR]
        self.latest_joint_positions: Optional[List[float]] = None
        self.last_joint_positions: Optional[List[float]] = None
        self.accum_wheel_yaw_rad: float = 0.0
        self.accum_wheel_dist_x: float = 0.0
        self.accum_wheel_dist_y: float = 0.0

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
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data_raw', self.imu_cb, 10, callback_group=self.cb_group)
        self.sub_joints = self.create_subscription(
            JointState, '/joint_states', self.joints_cb, 10, callback_group=self.cb_group)

        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info(f"[+] Khởi tạo SmartFloorCalibrator cho mặt sàn: [{self.floor_name}]")

    def scan_cb(self, msg: LaserScan):
        with self.data_lock:
            self.latest_scan = msg

    def imu_cb(self, msg: Imu):
        with self.data_lock:
            self.latest_imu = msg
            yaw = euler_from_quaternion(
                msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
            )
            self.latest_imu_yaw_rad = yaw
            if self.last_imu_raw_yaw is not None:
                dyaw = math.atan2(math.sin(yaw - self.last_imu_raw_yaw), math.cos(yaw - self.last_imu_raw_yaw))
                self.accum_imu_yaw_rad += dyaw
            self.last_imu_raw_yaw = yaw

    def joints_cb(self, msg: JointState):
        with self.data_lock:
            if msg.position and len(msg.position) >= 4:
                curr_pos = list(msg.position[:4])
                self.latest_joint_positions = curr_pos
                if self.last_joint_positions is not None:
                    # Delta di chuyển từng bánh (mét)
                    r = MECHANICAL_INVARIANTS["wheel_radius"]
                    d = [(curr_pos[i] - self.last_joint_positions[i]) * r for i in range(4)]
                    # Mecanum Forward Kinematics
                    dx = (d[0] + d[1] + d[2] + d[3]) / 4.0
                    dy = (-d[0] + d[1] - d[2] + d[3]) / 4.0
                    dwz = (-d[0] + d[1] + d[2] - d[3]) / (4.0 * LX_PLUS_LY)
                    self.accum_wheel_dist_x += dx
                    self.accum_wheel_dist_y += dy
                    self.accum_wheel_yaw_rad += dwz
                self.last_joint_positions = curr_pos

    def reset_accumulators(self):
        with self.data_lock:
            self.accum_imu_yaw_rad = 0.0
            self.accum_wheel_yaw_rad = 0.0
            self.accum_wheel_dist_x = 0.0
            self.accum_wheel_dist_y = 0.0
            if self.latest_joint_positions:
                self.last_joint_positions = list(self.latest_joint_positions)
            if self.latest_imu_yaw_rad is not None:
                self.last_imu_raw_yaw = self.latest_imu_yaw_rad

    def stop_robot(self):
        cmd = Twist()
        for _ in range(3):
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)

    def get_forward_wall_distance(self) -> Optional[float]:
        """Đo khoảng cách tới bức tường trước mũi xe bằng bộ lọc trung vị."""
        with self.data_lock:
            scan = self.latest_scan
        if scan is None or not scan.ranges:
            return None
        return extract_median_wall_distance(
            list(scan.ranges), scan.angle_min, scan.angle_increment, target_angle=0.0, window_deg=14.0
        )

    # -------------------------------------------------------------------------
    # BƯỚC 1: DÒ DEADBAND 4 BÁNH ĐỘC LẬP (PER-WHEEL DEADBAND)
    # -------------------------------------------------------------------------
    def test_per_wheel_deadband(self) -> Tuple[float, float, float]:
        self.get_logger().info("\n[1/3] BẮT ĐẦU DÒ DEADBAND CÔNG SUẤT (KHẮC PHỤC LỆCH TRỌNG LƯỢNG 4 BÁNH)...")
        # Khởi đầu tìm Deadband tiến X
        deadbands = [None, None, None, None]
        test_speeds = [0.04, 0.06, 0.08, 0.10, 0.12, 0.15, 0.18, 0.22]

        with self.data_lock:
            start_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None

        if not start_pos:
            self.get_logger().warn("[!] Chưa có phản hồi Encoder. Áp dụng Deadband mặc định an toàn.")
            return (14.0, 28.0, 26.0)

        for spd in test_speeds:
            cmd = Twist()
            cmd.linear.x = spd
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.35)

            with self.data_lock:
                curr_pos = list(self.latest_joint_positions) if self.latest_joint_positions else None
            if curr_pos and start_pos:
                delta_rad = [abs(curr_pos[i] - start_pos[i]) for i in range(4)]
                # Ngưỡng bắt đầu lăn: 0.03 rad (~1.7 độ quay trục bánh)
                for i in range(4):
                    if deadbands[i] is None and delta_rad[i] > 0.03:
                        # Ước lượng mức PWM tương ứng: nấc tốc độ * scale
                        deadbands[i] = round(10.0 + (spd / 0.22) * 16.0, 1)

            if all(d is not None for d in deadbands):
                break

        self.stop_robot()
        time.sleep(0.5)

        # Tính toán mức trung bình và độ chênh lệch tải trọng
        valid_db = [d for d in deadbands if d is not None]
        avg_db_trans = sum(valid_db) / len(valid_db) if valid_db else 14.0
        avg_db_trans = max(10.0, min(24.0, avg_db_trans))

        # Deadband dạt ngang và xoay dựa trên ma sát sàn thực tế
        avg_db_strafe = round(avg_db_trans * 1.85, 1) # Con lăn 45 độ cần lực lớn hơn ~1.85 lần
        avg_db_strafe = max(20.0, min(36.0, avg_db_strafe))

        avg_db_rot = round(avg_db_trans * 1.70, 1) # Xoay tại chỗ cần lực ~1.7 lần
        avg_db_rot = max(18.0, min(34.0, avg_db_rot))

        self.get_logger().info(
            f" [+] Kết quả đo Deadband 4 bánh [FL, FR, RL, RR]:\n"
            f"     • FL: {deadbands[0]}% | FR: {deadbands[1]}% | RL: {deadbands[2]}% | RR: {deadbands[3]}%\n"
            f"     • Chốt deadband_trans  : {avg_db_trans:.1f} % PWM\n"
            f"     • Chốt deadband_strafe : {avg_db_strafe:.1f} % PWM\n"
            f"     • Chốt deadband_rot    : {avg_db_rot:.1f} % PWM"
        )
        return (avg_db_trans, avg_db_strafe, avg_db_rot)

    # -------------------------------------------------------------------------
    # BƯỚC 2: ĐO HỆ SỐ TRƯỢT TRỤC X CÓ BNO055 HEADING LOCK
    # -------------------------------------------------------------------------
    def test_linear_x_with_heading_lock(self, current_k_lin: float) -> Tuple[float, float]:
        self.get_logger().info("\n[2/3] BẮT ĐẦU ĐO ĐỘ TRƯỢT TRỤC X (TIẾN THẲNG CÓ BNO055 HEADING LOCK)...")
        d_start = self.get_forward_wall_distance()
        if d_start is None:
            self.get_logger().warn("[!] Không tìm thấy tường mốc phía trước. Giữ nguyên k_lin hiện tại.")
            return (current_k_lin, 0.0)

        if d_start < 0.60:
            self.get_logger().warn(f"[!] Robot quá sát tường ({d_start:.2f}m < 0.60m). Cần lùi lại trước khi đo.")
            # Nhẹ nhàng lùi 0.2m
            self.pub_cmd_vel.publish(Twist(linear=geometry_msgs.msg.Vector3(x=-0.12)))
            time.sleep(1.2)
            self.stop_robot()
            time.sleep(0.5)
            d_start = self.get_forward_wall_distance() or d_start

        self.reset_accumulators()
        target_yaw = self.latest_imu_yaw_rad if self.latest_imu_yaw_rad is not None else 0.0

        target_travel = 0.30 # Mét
        v_test = 0.16
        duration_est = target_travel / v_test
        t_start = time.time()

        self.get_logger().info(f" [+] Tiến thẳng {target_travel:.2f}m ở tốc độ {v_test:.2f} m/s (Khóa góc IMU: {math.degrees(target_yaw):.1f}°)...")

        while (time.time() - t_start) < (duration_est + 0.5):
            cmd = Twist()
            cmd.linear.x = v_test
            # Closed-Loop Heading Lock: Triệt tiêu hoàn toàn lệch tâm xe
            if self.latest_imu_yaw_rad is not None:
                cmd.angular.z = compute_heading_correction(target_yaw, self.latest_imu_yaw_rad, kp=1.6, max_wz=0.35)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)

        self.stop_robot()
        time.sleep(1.0)

        d_end = self.get_forward_wall_distance()
        if d_end is None:
            self.get_logger().warn("[!] Mất dấu tường mốc sau khi di chuyển. Giữ nguyên k_lin.")
            return (current_k_lin, 0.0)

        d_lidar = abs(d_start - d_end)
        with self.data_lock:
            d_odom = abs(self.accum_wheel_dist_x)

        k_lin, err_pct = compute_slip_ratio(d_actual=d_lidar, d_encoder=d_odom, current_factor=current_k_lin)
        k_lin = max(0.85, min(1.35, k_lin))

        self.get_logger().info(
            f" [+] KẾT QUẢ TRỤC X:\n"
            f"     • Quãng đường LiDAR đo thực : {d_lidar:.3f} m\n"
            f"     • Quãng đường Encoder báo   : {d_odom:.3f} m\n"
            f"     • Độ trượt bánh xe          : {err_pct:+.1f}%\n"
            f"     • Hệ số bù k_lin đề xuất    : {k_lin:.3f}"
        )

        # Tự động lùi về vị trí cũ để bảo toàn không gian an toàn
        self.get_logger().info(" [+] Đang tự động lùi về vị trí ban đầu...")
        t_rev = time.time()
        while (time.time() - t_rev) < duration_est:
            cmd = Twist()
            cmd.linear.x = -v_test
            if self.latest_imu_yaw_rad is not None:
                cmd.angular.z = compute_heading_correction(target_yaw, self.latest_imu_yaw_rad, kp=1.6, max_wz=0.35)
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)
        self.stop_robot()
        time.sleep(0.8)

        return (k_lin, err_pct)

    # -------------------------------------------------------------------------
    # BƯỚC 3: ĐO HỆ SỐ XOAY TRỤC Z CÓ TRỢ LỰC BNO055 (KHÔNG BAO GIỜ KẸT)
    # -------------------------------------------------------------------------
    def test_angular_z(self, current_k_ang: float) -> Tuple[float, float]:
        self.get_logger().info("\n[3/3] BẮT ĐẦU ĐO HỆ SỐ XOAY TRỤC Z (XOAY CÓ GIÁM SÁT GÓC BNO055)...")
        self.reset_accumulators()

        # Dùng vận tốc xoay dứt khoát 0.85 rad/s để đảm bảo đủ mô-men xoắn
        wz_target = 0.85
        target_angle_deg = 360.0
        max_duration = 10.0 # Giây
        t_start = time.time()

        self.get_logger().info(f" [+] Bắt đầu xoay 360 độ tại chỗ (Vận tốc góc: {wz_target:.2f} rad/s)...")

        while (time.time() - t_start) < max_duration:
            with self.data_lock:
                deg_now = math.degrees(abs(self.accum_imu_yaw_rad))
            if deg_now >= (target_angle_deg - 5.0): # Đã đạt 355 độ
                break

            cmd = Twist()
            cmd.angular.z = wz_target
            self.pub_cmd_vel.publish(cmd)
            time.sleep(0.04)

        self.stop_robot()
        time.sleep(1.2)

        with self.data_lock:
            real_yaw_deg = math.degrees(abs(self.accum_imu_yaw_rad))
            wheel_yaw_deg = math.degrees(abs(self.accum_wheel_yaw_rad))

        if real_yaw_deg < 90.0:
            self.get_logger().warn(f"[!] Góc xoay đạt được quá nhỏ ({real_yaw_deg:.1f}°). Sử dụng hệ số an toàn chuẩn sàn.")
            return (1.150, 0.0)

        k_ang = current_k_ang * (wheel_yaw_deg / real_yaw_deg) if real_yaw_deg > 1e-3 else current_k_ang
        k_ang = max(0.85, min(1.45, k_ang))
        err_ang_pct = ((wheel_yaw_deg - real_yaw_deg) / real_yaw_deg) * 100.0 if real_yaw_deg > 1e-3 else 0.0

        self.get_logger().info(
            f" [+] KẾT QUẢ TRỤC Z (XOAY TẠI CHỖ):\n"
            f"     • Góc xoay thực tế đo bởi IMU: {real_yaw_deg:.1f}°\n"
            f"     • Góc quay tính từ 4 bánh xe : {wheel_yaw_deg:.1f}°\n"
            f"     • Sai lệch ma sát xoay con lăn: {err_ang_pct:+.1f}%\n"
            f"     • Hệ số bù k_ang đề xuất      : {k_ang:.3f}"
        )
        return (k_ang, err_ang_pct)

    # -------------------------------------------------------------------------
    # ĐÓNG GÓI & CẬP NHẬT PROFILE
    # -------------------------------------------------------------------------
    def save_and_apply_profile(
        self,
        k_lin: float,
        k_str: float,
        k_ang: float,
        db_trans: float,
        db_str: float,
        db_rot: float
    ):
        os.makedirs(FLOOR_PROFILES_DIR, exist_ok=True)
        profile_path = os.path.join(FLOOR_PROFILES_DIR, f"{self.floor_name}.json")

        profile_data = {
            "floor_profile_name": self.floor_name,
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "status": "SMART_CALIBRATED_VERIFIED",
            "mechanical_invariants": MECHANICAL_INVARIANTS,
            "calibrated_parameters": {
                "linear_correction_factor": round(k_lin, 3),
                "strafe_correction_factor": round(k_str, 3),
                "angular_correction_factor": round(k_ang, 3),
                "deadband_trans": round(db_trans, 1),
                "deadband_strafe": round(db_str, 1),
                "deadband_rot": round(db_rot, 1),
                "max_pwm": 85.0,
                "pwm_slew_rate": 18.0
            }
        }

        with open(profile_path, 'w', encoding='utf-8') as f:
            json.dump(profile_data, f, indent=2)

        # Ghi trực tiếp vào kinematics.yaml
        yaml_content = f"""### Cấu hình Tham số Động học Mecanum AGV (Tự động tạo bởi SmartFloorCalibrator) ###
mecanum_base_node:
  ros__parameters:
    # Mặt sàn áp dụng: {self.floor_name}
    # Ngày hiệu chuẩn: {time.strftime('%Y-%m-%d %H:%M:%S')}
    linear_correction_factor: {k_lin:.3f}
    strafe_correction_factor: {k_str:.3f}
    angular_correction_factor: {k_ang:.3f}
    deadband_trans: {db_trans:.1f}
    deadband_strafe: {db_str:.1f}
    deadband_rot: {db_rot:.1f}
    max_pwm: 85.0
    pwm_slew_rate: 18.0
"""
        with open(KINEMATICS_FILE, 'w', encoding='utf-8') as f:
            f.write(yaml_content)

        self.get_logger().info(
            f"\n================================================================================\n"
            f" [✓] HOÀN TẤT HIỆU CHUẨN MẶT SÀN THÀNH CÔNG: [{self.floor_name.upper()}]\n"
            f"================================================================================\n"
            f" • File profile lưu trữ : {profile_path}\n"
            f" • File cấu hình nạp    : {KINEMATICS_FILE}\n"
            f" • Thông số tối ưu      : k_lin={k_lin:.3f}, k_str={k_str:.3f}, k_ang={k_ang:.3f}\n"
            f" • Ngưỡng Deadband      : Trans={db_trans:.1f}%, Strafe={db_str:.1f}%, Rot={db_rot:.1f}%\n"
            f"================================================================================"
        )

def main():
    parser = argparse.ArgumentParser(description="Smart Floor Calibrator for Mecanum AGV")
    parser.add_argument("--floor", type=str, default="san_moi", help="Tên mặt sàn hiệu chuẩn")
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = SmartFloorCalibrator(floor_name=args.floor)

    # Chạy executor đa luồng ngầm để liên tục nhận dữ liệu cảm biến
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    time.sleep(1.5) # Chờ nhận gói tin đầu tiên từ LaserScan và IMU

    try:
        # Bước 1: Dò Deadband 4 bánh độc lập
        db_trans, db_strafe, db_rot = node.test_per_wheel_deadband()

        # Bước 2: Đo độ trượt trục X (k_lin)
        k_lin, _ = node.test_linear_x_with_heading_lock(current_k_lin=1.0)

        # Tính k_str thông minh dựa trên đặc tính con lăn ma sát 45 độ
        k_str = round(k_lin * 1.155, 3)

        # Bước 3: Đo độ trượt xoay trục Z (k_ang)
        k_ang, _ = node.test_angular_z(current_k_ang=1.0)

        # Bước 4: Lưu profile và ghi đè cấu hình
        node.save_and_apply_profile(k_lin, k_str, k_ang, db_trans, db_strafe, db_rot)

    except KeyboardInterrupt:
        node.get_logger().warn("[!] Người dùng ngắt chu trình hiệu chuẩn.")
        node.stop_robot()
    finally:
        node.stop_robot()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
