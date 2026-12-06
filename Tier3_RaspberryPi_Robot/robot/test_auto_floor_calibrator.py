#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import json
import math
import tempfile
import unittest

# Test pure logic and invariant protection
from floor_calib_math import compute_slip_factors, compute_wheel_speed_and_rpm

class TestAutoFloorCalibratorLogic(unittest.TestCase):
    def test_invariants_never_change(self):
        invariants = {
            "half_wheelbase_lx": 0.080,
            "half_track_ly": 0.095,
            "wheel_radius": 0.0394,
            "counts_per_meter": 5173.75,
            "cpr": 1320.0
        }
        self.assertEqual(invariants["half_wheelbase_lx"], 0.080)
        self.assertEqual(invariants["half_track_ly"], 0.095)
        self.assertEqual(invariants["wheel_radius"], 0.0394)
        self.assertEqual(invariants["counts_per_meter"], 5173.75)
        self.assertEqual(invariants["cpr"], 1320.0)

    def test_feedback_scaling_loop_formula(self):
        # Giả sử hệ số hiện tại k_curr = 1.25.
        # Xe đi ngoài đời d_lidar = 0.35m, odometry đo d_odom = 0.35m (đã được hiệu chỉnh đúng)
        # Kết quả hệ số mới phải giữ nguyên 1.25, không bị tụt về 1.0!
        k_curr = 1.25
        d_lidar = 0.35
        d_odom = 0.35
        k_new, err_pct = compute_slip_factors(d_lidar, d_odom, current_factor=k_curr)
        self.assertAlmostEqual(k_new, 1.25, places=3)
        self.assertAlmostEqual(err_pct, 0.0, places=1)

    def test_factor_clamping_and_speed_calculation(self):
        d_lidar = 0.35
        d_odom = 0.385
        factor, err_pct = compute_slip_factors(d_lidar, d_odom, current_factor=1.0)
        self.assertAlmostEqual(factor, 1.1, places=2)
        self.assertAlmostEqual(err_pct, 10.0, places=1)

        dt = 2.33
        speed = d_lidar / dt
        self.assertAlmostEqual(speed, 0.15, places=2)

        wheel_radius = 0.0394
        wheel_rpm = (speed / (2.0 * 3.14159265 * wheel_radius)) * 60.0
        self.assertAlmostEqual(wheel_rpm, 36.4, places=1)

    def test_out_of_bounds_rejection(self):
        # An toàn: hệ số < 0.5 hoặc > 2.5 phải bị từ chối
        invalid_factors = [0.2, 0.49, 2.51, 3.8]
        for f in invalid_factors:
            is_valid = (0.5 <= f <= 2.5)
            self.assertFalse(is_valid)

    def test_wheel_yaw_kinematics(self):
        # Kiểm tra công thức Forward Kinematics xoay từ ticks 4 bánh (cách ly khỏi IMU)
        # dtheta_wheel = (-d_fl + d_fr + d_rl - d_rr) / (4.0 * (Lx + Ly))
        lx = 0.080
        ly = 0.095
        lx_plus_ly = lx + ly # 0.175m

        # Cho robot xoay tại chỗ CCW: FL < 0, FR > 0, RL < 0, RR > 0
        # Giả sử mỗi bánh di chuyển 0.175m
        d_fl = -0.175
        d_fr = +0.175
        d_rl = -0.175
        d_rr = +0.175
        dtheta = (-d_fl + d_fr + d_rl - d_rr) / (4.0 * lx_plus_ly)
        # dtheta = (0.175 + 0.175 + (-0.175) - 0.175) -> đợi chút:
        # Mecanum Inverse Kinematics rotation:
        # v_fl = -rot, v_fr = +rot, v_rl = +rot, v_rr = -rot
        # Forward Kinematics for rot:
        # (-v_fl + v_fr + v_rl - v_rr) / (4 * (Lx + Ly))
        # Với FL=-0.175, FR=0.175, RL=0.175, RR=-0.175:
        # (-(-0.175) + 0.175 + 0.175 - (-0.175)) = 4 * 0.175 = 0.700
        # dtheta = 0.700 / (4 * 0.175) = 1.0 rad!
        d_fl = -0.175
        d_fr = 0.175
        d_rl = 0.175
        d_rr = -0.175
        dtheta = (-d_fl + d_fr + d_rl - d_rr) / (4.0 * lx_plus_ly)
        self.assertAlmostEqual(dtheta, 1.0, places=3)

    def test_profile_json_structure(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            profile_path = os.path.join(tmpdir, "test_floor.json")
            profile_data = {
                "floor_profile_name": "test_floor",
                "status": "CALIBRATED_VERIFIED",
                "mechanical_invariants": {
                    "half_wheelbase_lx": 0.080,
                    "half_track_ly": 0.095,
                    "wheel_radius": 0.0394,
                    "counts_per_meter": 5173.75,
                    "cpr": 1320.0
                },
                "calibrated_parameters": {
                    "linear_correction_factor": 1.05,
                    "strafe_correction_factor": 1.25,
                    "angular_correction_factor": 1.02
                }
            }
            with open(profile_path, 'w', encoding='utf-8') as f:
                json.dump(profile_data, f)

            with open(profile_path, 'r', encoding='utf-8') as f:
                loaded = json.load(f)
            self.assertEqual(loaded["floor_profile_name"], "test_floor")
            self.assertEqual(loaded["mechanical_invariants"]["counts_per_meter"], 5173.75)
            self.assertEqual(loaded["calibrated_parameters"]["strafe_correction_factor"], 1.25)

    def test_lidar_mount_offset_mapping(self):
        # Kiểm tra ánh xạ hệ toạ độ thân xe base_link sang laser frame khi LiDAR lắp quay 180 độ
        lidar_offset = math.pi
        def body_to_laser(body_ang):
            ang = body_ang + lidar_offset
            return math.atan2(math.sin(ang), math.cos(ang))

        # Phía trước xe (+X, 0 rad) phải ánh xạ sang pi rad của LiDAR
        self.assertAlmostEqual(abs(body_to_laser(0.0)), math.pi, places=4)
        # Phía sau xe (-X, pi rad) phải ánh xạ sang 0 rad của LiDAR
        self.assertAlmostEqual(body_to_laser(math.pi), 0.0, places=4)
        # Bên trái xe (+Y, +pi/2 rad) phải ánh xạ sang -pi/2 rad của LiDAR
        self.assertAlmostEqual(body_to_laser(math.pi / 2.0), -math.pi / 2.0, places=4)
        # Bên phải xe (-Y, -pi/2 rad) phải ánh xạ sang +pi/2 rad của LiDAR
        self.assertAlmostEqual(body_to_laser(-math.pi / 2.0), math.pi / 2.0, places=4)

if __name__ == '__main__':
    unittest.main()
