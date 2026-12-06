#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math
import unittest
from smart_floor_math import (
    detect_per_wheel_deadband,
    compute_heading_correction,
    extract_median_wall_distance,
    compute_slip_ratio,
    calculate_wheel_speeds
)

class TestSmartFloorMath(unittest.TestCase):

    def test_per_wheel_deadband_detection(self):
        # 4 bánh: FL, FR, RL, RR
        # Giả lập: Bánh FL nhẹ tải quay sớm ở PWM 14, bánh RR nặng tải quay ở PWM 20
        recorded = [None, None, None, None]
        threshold = 30 # ticks

        # Tại PWM 12: chưa bánh nào quay
        ticks_12 = [5, 2, 0, 1]
        recorded = detect_per_wheel_deadband(ticks_12, current_pwm=12, recorded_deadbands=recorded, threshold=threshold)
        self.assertEqual(recorded, [None, None, None, None])

        # Tại PWM 14: bánh FL quay (35 ticks)
        ticks_14 = [35, 10, 8, 5]
        recorded = detect_per_wheel_deadband(ticks_14, current_pwm=14, recorded_deadbands=recorded, threshold=threshold)
        self.assertEqual(recorded, [14, None, None, None])

        # Tại PWM 18: bánh FR và RL quay
        ticks_18 = [90, 45, 40, 12]
        recorded = detect_per_wheel_deadband(ticks_18, current_pwm=18, recorded_deadbands=recorded, threshold=threshold)
        self.assertEqual(recorded, [14, 18, 18, None])

        # Tại PWM 20: bánh RR chịu tải nặng cuối cùng quay
        ticks_20 = [150, 80, 75, 42]
        recorded = detect_per_wheel_deadband(ticks_20, current_pwm=20, recorded_deadbands=recorded, threshold=threshold)
        self.assertEqual(recorded, [14, 18, 18, 20])

    def test_heading_lock_pid(self):
        # Target = 0 rad, Current = +0.1 rad (lệch trái 5.7 độ) -> Cần bù wz âm (quay phải)
        wz_corr = compute_heading_correction(target_yaw=0.0, current_yaw=0.1, kp=1.5, max_wz=0.4)
        self.assertAlmostEqual(wz_corr, -0.15, places=3)

        # Target = 0 rad, Current = -0.1 rad -> Cần bù wz dương
        wz_corr = compute_heading_correction(target_yaw=0.0, current_yaw=-0.1, kp=1.5, max_wz=0.4)
        self.assertAlmostEqual(wz_corr, 0.15, places=3)

        # Giới hạn max_wz
        wz_corr = compute_heading_correction(target_yaw=0.0, current_yaw=1.0, kp=1.5, max_wz=0.4)
        self.assertEqual(wz_corr, -0.4)

    def test_extract_median_wall_distance(self):
        # Tạo 360 tia laser: góc 0 là thẳng trước mặt cách tường 1.25m
        ranges = [10.0] * 360
        # Tại góc 0 độ (+/- 10 độ): khoảng cách là 1.25m với một vài tia nhiễu 0.0 hoặc 5.0 (lọt khe cửa)
        for deg in range(-10, 11):
            idx = deg % 360
            ranges[idx] = 1.25
        # Giả lập tia nhiễu lọt khe cửa
        ranges[2] = 5.40
        ranges[358] = 0.05

        d = extract_median_wall_distance(
            ranges=ranges,
            angle_min=0.0,
            angle_inc=math.radians(1.0),
            target_angle=0.0,
            window_deg=10.0
        )
        self.assertIsNotNone(d)
        self.assertAlmostEqual(d, 1.25, places=2)

    def test_compute_slip_ratio(self):
        # Robot đi thực tế d_actual = 0.30m, nhưng encoder báo 0.33m (bánh trượt lăn quá 10%)
        k_factor, err_pct = compute_slip_ratio(d_actual=0.30, d_encoder=0.33, current_factor=1.0)
        self.assertAlmostEqual(k_factor, 1.10, places=2)
        self.assertAlmostEqual(err_pct, 10.0, places=1)

if __name__ == '__main__':
    unittest.main()
