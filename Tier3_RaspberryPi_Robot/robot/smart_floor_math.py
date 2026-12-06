#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
SMART FLOOR CALIBRATION MATHEMATICAL ENGINE
===============================================================================
Cung cấp các thuật toán toán học cốt lõi:
1. Dò Deadband đa kênh độc lập cho 4 bánh (FL, FR, RL, RR)
2. Bộ điều khiển khóa góc IMU BNO055 Heading Lock (triệt tiêu lệch trọng tâm)
3. Bộ lọc trung vị (Median Filter) trích xuất khoảng cách tường LiDAR chống lọt khe
4. Tính toán hệ số trượt động học (Slip Ratio) và tốc độ vòng quay bánh xe
===============================================================================
"""

import math
from typing import List, Optional, Tuple

def detect_per_wheel_deadband(
    tick_deltas: List[int],
    current_pwm: int,
    recorded_deadbands: List[Optional[int]],
    threshold: int = 30
) -> List[Optional[int]]:
    """
    Dò và ghi nhận ngưỡng Deadband độc lập cho từng bánh xe.
    Khi xung của bánh vượt ngưỡng threshold, ghi nhận mức current_pwm nếu chưa có.
    """
    updated = list(recorded_deadbands)
    for i in range(len(tick_deltas)):
        if updated[i] is None and abs(tick_deltas[i]) >= threshold:
            updated[i] = int(current_pwm)
    return updated

def compute_heading_correction(
    target_yaw: float,
    current_yaw: float,
    kp: float = 1.5,
    max_wz: float = 0.4
) -> float:
    """
    Tính vận tốc góc bù trừ (wz) để khóa hướng thân xe bằng con quay hồi chuyển BNO055.
    e_yaw = target - current (chuẩn hóa về [-pi, +pi])
    wz = kp * e_yaw, chặn trong [-max_wz, +max_wz]
    """
    error = math.atan2(math.sin(target_yaw - current_yaw), math.cos(target_yaw - current_yaw))
    wz = kp * error
    return max(-max_wz, min(max_wz, wz))

def extract_median_wall_distance(
    ranges: List[float],
    angle_min: float,
    angle_inc: float,
    target_angle: float = 0.0,
    window_deg: float = 12.0,
    min_dist: float = 0.08,
    max_dist: float = 10.0
) -> Optional[float]:
    """
    Trích xuất khoảng cách vuông góc tới bức tường mốc sử dụng bộ lọc trung vị (Median Filter).
    Loại bỏ hoàn toàn tia lọt khe cửa, khoảng trống hoặc góc nội thất.
    """
    if not ranges or angle_inc <= 0.0:
        return None

    window_rad = math.radians(window_deg)
    candidates = []

    for i, r in enumerate(ranges):
        if math.isinf(r) or math.isnan(r) or r < min_dist or r > max_dist:
            continue

        ray_angle = angle_min + (i * angle_inc)
        diff = math.atan2(math.sin(ray_angle - target_angle), math.cos(ray_angle - target_angle))

        if abs(diff) <= window_rad:
            # Chiếu vuông góc tia laser về phương target_angle
            d_perp = r * math.cos(diff)
            if min_dist <= d_perp <= max_dist:
                candidates.append(d_perp)

    if len(candidates) < 5:
        return None

    candidates.sort()
    mid = len(candidates) // 2
    median_val = candidates[mid]

    # Kiểm tra phương sai cục bộ: Nếu các tia quá phân tán (> 0.25m), nghi ngờ góc tường
    inliers = [c for c in candidates if abs(c - median_val) < 0.15]
    if len(inliers) < 4:
        return None

    return median_val

def compute_slip_ratio(
    d_actual: float,
    d_encoder: float,
    current_factor: float = 1.0
) -> Tuple[float, float]:
    """
    Tính hệ số bù trượt ma sát cho Odometry:
    k_new = current_factor * (d_encoder / d_actual)
    err_pct = ((d_encoder - d_actual) / d_actual) * 100.0
    """
    if d_actual <= 1e-4:
        return (current_factor, 0.0)

    k_factor = current_factor * (d_encoder / d_actual)
    err_pct = ((d_encoder - d_actual) / d_actual) * 100.0
    return (k_factor, err_pct)

def calculate_wheel_speeds(
    ticks_per_wheel: List[int],
    dt: float,
    counts_per_m: float = 5173.75,
    cpr: float = 1320.0
) -> Tuple[List[float], List[float]]:
    """
    Tính vận tốc tuyến tính (m/s) và RPM của từng bánh xe.
    """
    if dt <= 1e-4:
        return [0.0] * len(ticks_per_wheel), [0.0] * len(ticks_per_wheel)

    speeds_m_s = []
    rpms = []
    for ticks in ticks_per_wheel:
        v = (ticks / counts_per_m) / dt
        rpm = ((ticks / cpr) / dt) * 60.0
        speeds_m_s.append(v)
        rpms.append(rpm)

    return speeds_m_s, rpms
