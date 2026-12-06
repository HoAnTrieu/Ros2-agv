#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math
import unittest

# Import from floor_calib_math
from floor_calib_math import (
    extract_wall_distance,
    extract_wall_heading_deg,
    compute_slip_factors,
    compute_wheel_speed_and_rpm
)

class TestFloorCalibMath(unittest.TestCase):
    def test_extract_wall_distance_flat_wall(self):
        # Simulate a flat wall 1.0m ahead (target_angle = 0)
        num_pts = 360
        angle_min = -math.pi
        angle_inc = 2 * math.pi / num_pts
        ranges = []
        for i in range(num_pts):
            theta = angle_min + i * angle_inc
            if abs(theta) <= math.radians(20):
                r = 1.0 / math.cos(theta)
                ranges.append(r)
            else:
                ranges.append(5.0)

        dist = extract_wall_distance(ranges, angle_min, angle_inc, target_angle=0.0, window_rad=math.radians(15))
        self.assertIsNotNone(dist)
        self.assertAlmostEqual(dist, 1.0, places=2)

    def test_extract_wall_heading_deg(self):
        num_pts = 360
        angle_min = -math.pi
        angle_inc = 2 * math.pi / num_pts
        ranges = []
        for i in range(num_pts):
            theta = angle_min + i * angle_inc
            if abs(theta) <= math.radians(30):
                r = 1.2 / math.cos(theta)
                ranges.append(r)
            else:
                ranges.append(5.0)

        heading = extract_wall_heading_deg(ranges, angle_min, angle_inc, window_rad=math.radians(25))
        self.assertIsNotNone(heading)
        self.assertLess(abs(heading), 0.5)

    def test_extract_wall_heading_deg_with_target_angle(self):
        # Simulate a flat wall behind the robot (target_angle = pi)
        num_pts = 360
        angle_min = -math.pi
        angle_inc = 2 * math.pi / num_pts
        ranges = []
        for i in range(num_pts):
            theta = angle_min + i * angle_inc
            diff = math.atan2(math.sin(theta - math.pi), math.cos(theta - math.pi))
            if abs(diff) <= math.radians(30):
                r = 1.5 / math.cos(diff)
                ranges.append(r)
            else:
                ranges.append(6.0)

        heading = extract_wall_heading_deg(ranges, angle_min, angle_inc, target_angle=math.pi, window_rad=math.radians(25))
        self.assertIsNotNone(heading)
        self.assertLess(abs(heading), 0.5)

    def test_compute_slip_factors(self):
        k_factor, error_pct = compute_slip_factors(d_lidar=1.0, d_odom=1.2, current_factor=1.0)
        self.assertAlmostEqual(k_factor, 1.2, places=3)
        self.assertAlmostEqual(error_pct, 20.0, places=1)

    def test_compute_wheel_speed_and_rpm(self):
        cpr = 1320.0
        counts_per_m = 5173.75
        linear_speed_m_s, rpm = compute_wheel_speed_and_rpm(ticks_delta=1320, dt=1.0, cpr=cpr, counts_per_m=counts_per_m)
        self.assertAlmostEqual(rpm, 60.0, places=1)
        self.assertAlmostEqual(linear_speed_m_s, 1320.0 / counts_per_m, places=3)

if __name__ == '__main__':
    unittest.main()
