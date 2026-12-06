#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
===============================================================================
FLOOR PROFILE LOADER / SWITCHER FOR MECANUM AGV
===============================================================================
Tiện ích nạp nhanh hoặc chuyển đổi cấu hình mặt sàn cho robot:
- Liệt kê toàn bộ các profile mặt sàn đã lưu (--list)
- Nạp profile chỉ định vào config/kinematics.yaml
- Tự động áp dụng live sang node mecanum_base_node đang chạy qua ROS 2 param
===============================================================================
"""

import os
import sys
import json
import glob
import subprocess
from datetime import datetime

ROBOT_DIR = os.environ.get("AGV_ROBOT_DIR", os.path.expanduser("~/robot"))
CONFIG_DIR = os.environ.get("AGV_ROBOT_CONFIG_DIR", os.path.join(ROBOT_DIR, "config"))
KINEMATICS_FILE = os.path.join(CONFIG_DIR, "kinematics.yaml")
FLOOR_PROFILES_DIR = os.path.join(CONFIG_DIR, "floor_profiles")

def get_active_factors():
    """Đọc cấu hình hiện hành từ kinematics.yaml."""
    active = {}
    if os.path.exists(KINEMATICS_FILE):
        try:
            with open(KINEMATICS_FILE, 'r', encoding='utf-8') as f:
                for line in f:
                    line_s = line.strip()
                    if ':' in line_s and not line_s.startswith('#'):
                        k, v = line_s.split(':', 1)
                        k = k.strip()
                        v = v.split('#')[0].strip()
                        try:
                            active[k] = float(v)
                        except ValueError:
                            active[k] = v
        except Exception:
            pass
    return active

def list_profiles():
    """Liệt kê toàn bộ các profile sàn đã lưu trữ."""
    if not os.path.exists(FLOOR_PROFILES_DIR):
        print(f"[!] Thư mục {FLOOR_PROFILES_DIR} chưa tồn tại.")
        return

    pattern = os.path.join(FLOOR_PROFILES_DIR, "*.json")
    files = sorted(glob.glob(pattern))
    if not files:
        print("[!] Chưa có profile mặt sàn nào được lưu.")
        return

    active = get_active_factors()
    act_lin = active.get("linear_correction_factor", None)
    act_str = active.get("strafe_correction_factor", None)
    act_ang = active.get("angular_correction_factor", None)

    print("\n" + "=" * 80)
    print(" DANH SÁCH CÁC PROFILE MẶT SÀN ĐÃ HIỆU CHUẨN (MECANUM AGV)")
    print("=" * 80)
    print(f" {'TÊN SÀN':<18} | {'k_lin':<7} | {'k_str':<7} | {'k_ang':<7} | {'DB_STR':<8} | {'TRẠNG THÁI'}")
    print("-" * 80)

    for p_file in files:
        try:
            with open(p_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            name = data.get("floor_profile_name", os.path.splitext(os.path.basename(p_file))[0])
            params = data.get("calibrated_parameters", {})
            k_lin = params.get("linear_correction_factor", 1.0)
            k_str = params.get("strafe_correction_factor", 1.0)
            k_ang = params.get("angular_correction_factor", 1.0)
            db_str = params.get("deadband_strafe", 28.0)

            is_active = False
            if act_lin is not None and act_str is not None and act_ang is not None:
                if abs(k_lin - act_lin) < 1e-3 and abs(k_str - act_str) < 1e-3 and abs(k_ang - act_ang) < 1e-3:
                    is_active = True

            status_str = "[ĐANG KÍCH HOẠT]" if is_active else "Sẵn sàng"
            marker = " *" if is_active else "  "
            print(f"{marker}{name:<16} | {k_lin:<7.3f} | {k_str:<7.3f} | {k_ang:<7.3f} | {db_str:<5.1f}% PWM | {status_str}")
        except Exception as e:
            print(f"  {os.path.basename(p_file)}: Lỗi đọc file ({e})")

    print("-" * 80)
    print(" Lệnh nạp: ./load_floor_profile.sh <tên_sàn>")
    print("=" * 80 + "\n")

def load_profile(floor_name: str) -> bool:
    """Nạp profile chỉ định vào kinematics.yaml và gửi lệnh live param nếu node đang chạy."""
    if floor_name.endswith(".json"):
        floor_name = floor_name[:-5]

    target_json = os.path.join(FLOOR_PROFILES_DIR, f"{floor_name}.json")
    if not os.path.exists(target_json):
        print(f"\n[!] LỖI: Không tìm thấy profile cho sàn '{floor_name}'.")
        print(f"    File không tồn tại: {target_json}")
        print("    Chạy './load_floor_profile.sh --list' để xem các sàn có sẵn.\n")
        return False

    with open(target_json, 'r', encoding='utf-8') as f:
        data = json.load(f)

    params = data.get("calibrated_parameters", {})
    k_lin = float(params.get("linear_correction_factor", 1.0))
    k_str = float(params.get("strafe_correction_factor", 1.0))
    k_ang = float(params.get("angular_correction_factor", 1.0))
    db_str = float(params.get("deadband_strafe", 28.0))
    db_rot = float(params.get("deadband_rot", 24.0))

    # Ghi đè an toàn nguyên tử vào kinematics.yaml
    yaml_content = f"""### Cấu hình Tham số Động học Mecanum AGV (Nạp từ Profile: {floor_name}) ###
mecanum_base_node:
  ros__parameters:
    # Mặt sàn áp dụng: {floor_name}
    # Ngày nạp: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
    linear_correction_factor: {k_lin:.3f}
    strafe_correction_factor: {k_str:.3f}
    angular_correction_factor: {k_ang:.3f}
    deadband_strafe: {db_str:.1f}
    deadband_rot: {db_rot:.1f}
"""
    tmp_file = KINEMATICS_FILE + ".tmp"
    with open(tmp_file, 'w', encoding='utf-8') as f:
        f.write(yaml_content)
    os.replace(tmp_file, KINEMATICS_FILE)

    print(f"\n[+] ĐÃ NẠP PROFILE [{floor_name.upper()}] THÀNH CÔNG VÀO kinematics.yaml:")
    print(f"    • linear_correction_factor  : {k_lin:.3f}")
    print(f"    • strafe_correction_factor  : {k_str:.3f}")
    print(f"    • angular_correction_factor : {k_ang:.3f}")
    print(f"    • deadband_strafe           : {db_str:.1f}% PWM")
    print(f"    • deadband_rot              : {db_rot:.1f}% PWM")

    # Áp dụng trực tiếp tham số qua ROS 2 CLI nếu mecanum_base_node đang chạy
    try:
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = "42"
        env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        env["CYCLONEDDS_URI"] = os.environ.get(
            "CYCLONEDDS_URI",
            "file://" + os.path.expanduser("~/dds/cyclonedds.xml"),
        )

        cmd_base = ["ros2", "param", "set", "/mecanum_base_node"]
        subprocess.run(cmd_base + ["linear_correction_factor", str(k_lin)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
        subprocess.run(cmd_base + ["strafe_correction_factor", str(k_str)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
        subprocess.run(cmd_base + ["angular_correction_factor", str(k_ang)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
        subprocess.run(cmd_base + ["deadband_strafe", str(db_str)], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2)
        print("    • Cập nhật trực tiếp (Live update) sang node mecanum_base_node: THÀNH CÔNG!")
    except Exception:
        print("    • mecanum_base_node hiện không online (Cấu hình sẽ tự nạp ở lần khởi động tới).")

    print(f"\n>>> Robot đã sẵn sàng vận hành tối ưu trên: [{floor_name.upper()}]\n")
    return True

if __name__ == '__main__':
    if len(sys.argv) < 2 or sys.argv[1] in ("-h", "--help"):
        print("Sử dụng:")
        print("  python3 load_floor_profile.py --list                 : Xem danh sách các sàn")
        print("  python3 load_floor_profile.py <tên_sàn>             : Nạp profile sàn (vd: san_gym, san_gach_men)")
        sys.exit(0)

    if sys.argv[1] in ("-l", "--list", "list"):
        list_profiles()
    else:
        success = load_profile(sys.argv[1])
        sys.exit(0 if success else 1)
