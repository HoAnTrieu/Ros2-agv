#!/bin/bash
# ==============================================================================
# SMART FLOOR CALIBRATOR LAUNCHER (1 LỆNH TỰ ĐỘNG CHO AGV MECANUM)
# ==============================================================================

FLOOR="${1:-san_moi}"

source /opt/ros/humble/setup.bash
source $HOME/ros2_ws/install/setup.bash 2>/dev/null || true

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml

echo "=============================================================================="
echo "   CHƯƠNG TRÌNH HIỆU CHUẨN THÔNG MINH MẶT SÀN (SMART FLOOR CALIBRATOR)"
echo "   Mặt sàn chỉ định: [$FLOOR]"
echo "   Đặc tính: Bù tải trọng lệch 4 bánh + Khóa hướng IMU BNO055 + Chống kẹt xoay"
echo "=============================================================================="

# 1. Kiểm tra phần cứng
if [ ! -e /dev/esp32 ] || [ ! -e /dev/rplidar ]; then
    echo "[!] Cảnh báo: Thiếu thiết bị USB (/dev/esp32 hoặc /dev/rplidar). Đang reset USB Hub..."
    echo '1-1' | sudo -n tee /sys/bus/usb/drivers/usb/unbind >/dev/null 2>&1 || true
    sleep 1.5
    echo '1-1' | sudo -n tee /sys/bus/usb/drivers/usb/bind >/dev/null 2>&1 || true
    sleep 1.5
fi

# 2. Kiểm tra node mecanum_base_node có đang chạy không
TOPICS=$(timeout 2 ros2 topic list 2>/dev/null)
if ! echo "$TOPICS" | grep -q '/scan'; then
    echo "[!] Không phát hiện topic /scan từ LiDAR!"
    echo "    Vui lòng đảm bảo robot đang ở phiên chạy (start_mapping hoặc start_nav2) trước khi chạy calib."
    exit 1
fi

# 3. Thực thi hiệu chuẩn thông minh
python3 $HOME/robot/smart_floor_calibrator.py --floor "$FLOOR"

# 4. Tự động Live Update sang mecanum_base_node nếu đang online
if echo "$TOPICS" | grep -q '/wheel/odom_raw'; then
    echo "[+] Đang nạp thông số trực tiếp vào mecanum_base_node..."
    python3 $HOME/robot/load_floor_profile.py "$FLOOR" 2>/dev/null || true
fi
