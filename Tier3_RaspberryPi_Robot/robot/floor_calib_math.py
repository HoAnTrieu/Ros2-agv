#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Floor Calibration Math Utilities
Chứa các thuật toán xử lý hình học LiDAR, hồi quy tường chuẩn milimet
và tính toán tốc độ bánh xe / hệ số trượt đa hướng cho Mecanum AGV.
"""

import math
from typing import List, Optional, Tuple

def extract_wall_distance(
    ranges: List[float],
    angle_min: float,
    angle_inc: float,
    target_angle: float = 0.0,
    window_rad: float = math.radians(15.0),
    min_dist: float = 0.05,
    max_dist: float = 12.0
) -> Optional[float]:
    """
    Tính khoảng cách vuông góc từ tâm robot tới bức tường mốc theo hướng target_angle (radian).
    Sử dụng bộ lọc trung vị (Median Filter) để loại bỏ tia phản xạ nhiễu.
    """
    if not ranges:
        return None

    d_candidates = []
    for i, r in enumerate(ranges):
        if math.isinf(r) or math.isnan(r) or r < min_dist or r > max_dist:
            continue

        angle = angle_min + (i * angle_inc)
        diff = math.atan2(math.sin(angle - target_angle), math.cos(angle - target_angle))
        if abs(diff) <= window_rad:
            d_perp = r * math.cos(diff)
            if min_dist < d_perp < max_dist:
                d_candidates.append(d_perp)

    if len(d_candidates) < 5:
        return None

    d_candidates.sort()
    mid = len(d_candidates) // 2
    return d_candidates[mid]

def extract_wall_heading_deg(
    ranges: List[float],
    angle_min: float,
    angle_inc: float,
    target_angle: float = 0.0,
    window_rad: float = math.radians(35.0),
    min_dist: float = 0.15,
    max_dist: float = 4.0
) -> Optional[float]:
    """
    Trích xuất góc hướng thân xe (độ) so với pháp tuyến bức tường phẳng
    tại hướng target_angle (radian) sử dụng hồi quy tuyến tính trên đám mây điểm LiDAR.
    """
    if not ranges:
        return None

    pts = []
    for i, r in enumerate(ranges):
        if math.isinf(r) or math.isnan(r) or r < min_dist or r > max_dist:
            continue

        angle = angle_min + (i * angle_inc)
        diff = math.atan2(math.sin(angle - target_angle), math.cos(angle - target_angle))
        if abs(diff) <= window_rad:
            # Chiếu về hệ toạ độ vuông góc với target_angle
            x = r * math.cos(diff)
            y = r * math.sin(diff)
            pts.append((x, y))

    if len(pts) < 12:
        return None

    # Lọc nhiễu theo trung vị trục X (khoảng cách pháp tuyến tới tường)
    x_vals = sorted([p[0] for p in pts])
    med_x = x_vals[len(x_vals) // 2]
    wall_pts = [p for p in pts if abs(p[0] - med_x) < 0.25]

    if len(wall_pts) < 10:
        return None

    mean_x = sum(p[0] for p in wall_pts) / len(wall_pts)
    mean_y = sum(p[1] for p in wall_pts) / len(wall_pts)

    num = sum((p[1] - mean_y) * (p[0] - mean_x) for p in wall_pts)
    den = sum((p[1] - mean_y) ** 2 for p in wall_pts)

    if abs(den) < 1e-6:
        return None

    slope = num / den
    heading_deg = math.degrees(-math.atan(slope))
    return heading_deg

def compute_slip_factors(
    d_lidar: float,
    d_odom: float,
    current_factor: float = 1.0
) -> Tuple[float, float]:
    """
    Tính hệ số bù trượt ma sát mặt sàn mới và phần trăm sai số.
    correction_factor = current_factor * (d_odom / d_lidar)
    error_pct = ((d_odom - d_lidar) / d_lidar) * 100.0
    """
    if d_lidar <= 1e-4:
        return (current_factor, 0.0)

    new_factor = current_factor * (d_odom / d_lidar)
    error_pct = ((d_odom - d_lidar) / d_lidar) * 100.0
    return (new_factor, error_pct)

def compute_wheel_speed_and_rpm(
    ticks_delta: float,
    dt: float,
    cpr: float = 1320.0,
    counts_per_m: float = 5173.75
) -> Tuple[float, float]:
    """
    Tính vận tốc tuyến tính (m/s) và tốc độ quay vòng (RPM) của bánh xe.
    """
    if dt <= 1e-4:
        return (0.0, 0.0)

    linear_speed = (ticks_delta / counts_per_m) / dt
    revs = ticks_delta / cpr
    rpm = (revs / dt) * 60.0
    return (linear_speed, rpm)
