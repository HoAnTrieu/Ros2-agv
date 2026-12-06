#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
ADAPTIVE VELOCITY SCALING & S-CURVE PROFILER FOR MECANUM AGV
===============================================================================
Module toán học hỗ trợ:
1. Tính toán hệ số suy giảm vận tốc thích nghi (Adaptive Scaling) dựa trên độ
   bất định (Covariance) của AMCL Pose.
2. Bộ lọc đường cong dốc gia tốc mềm (S-Curve Slew Rate Filter) triệt tiêu
   hiện tượng vọt tốc ma sát Stribeck khi con lăn Mecanum khởi hành.
===============================================================================
"""

from typing import Optional

def calculate_amcl_adaptive_scale(
    yaw_variance: Optional[float],
    xy_variance: Optional[float] = None,
    cov_low: float = 0.015,
    cov_high: float = 0.080,
    min_scale: float = 0.45
) -> float:
    """
    Tính toán hệ số thích nghi k_scale thuộc [min_scale, 1.0].
    - Khi yaw_variance <= cov_low: AMCL hội tụ chặt -> k_scale = 1.0 (chạy tốc độ tối đa).
    - Khi yaw_variance >= cov_high: AMCL bắt đầu loãng -> k_scale = min_scale (bóp ga đến 55%).
    - Khi cov_low < yaw_variance < cov_high: Nội suy tuyến tính mềm.
    """
    if yaw_variance is None or yaw_variance < 0.0:
        return 1.0

    # Phạt thêm nếu độ bất định vị trí XY cũng lớn
    effective_cov = yaw_variance
    if xy_variance is not None and xy_variance > 0.04:
        effective_cov += (xy_variance - 0.04) * 0.5

    if effective_cov <= cov_low:
        return 1.0
    elif effective_cov >= cov_high:
        return min_scale
    else:
        ratio = (effective_cov - cov_low) / (cov_high - cov_low)
        return 1.0 - ratio * (1.0 - min_scale)

def apply_s_curve_slew(
    current_pwm: float,
    target_pwm: float,
    max_slew: float = 6.0,
    immediate_zero: bool = False
) -> float:
    """
    Bộ lọc giới hạn tốc độ biến thiên PWM (Slew Rate Limiter) chống giật bánh.
    Nếu immediate_zero=True và target_pwm == 0.0, ngắt công suất lập tức.
    """
    if immediate_zero and abs(target_pwm) < 1e-4:
        return 0.0

    diff = target_pwm - current_pwm
    if abs(diff) <= max_slew:
        return target_pwm
    elif diff > 0.0:
        return current_pwm + max_slew
    else:
        return current_pwm - max_slew
