#!/bin/bash
# ==============================================================================
# AGV MECANUM - CHẾ ĐỘ SLAM MAPPING + TELEOP GAMEPAD (TMUX DUAL-PANE)
# ==============================================================================

SESSION="agv_mapping"
SERIAL_DEV="${AGV_SERIAL_DEV:-/dev/esp32}"
LIDAR_DEV="${AGV_LIDAR_DEV:-/dev/rplidar}"

# 1. Tự động dừng chế độ Nav2 và dọn dẹp các tiến trình ROS 2 cũ
echo "[+] Đang dừng các tiến trình Nav2 và SLAM cũ..."
tmux kill-session -t agv_nav2 2>/dev/null || true
tmux kill-session -t agv_mapping 2>/dev/null || true

pkill -9 -f "agv_nav2.launch.py" 2>/dev/null || true
pkill -9 -f "nav2_container" 2>/dev/null || true
pkill -9 -f "component_container_isolated" 2>/dev/null || true
pkill -9 -f "agv_slam.launch.py" 2>/dev/null || true
pkill -9 -f "slam_toolbox" 2>/dev/null || true
pkill -9 -f "mecanum_base_node" 2>/dev/null || true
pkill -9 -f "sllidar_node" 2>/dev/null || true
pkill -9 -f "ekf_node" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "teleop_gamepad" 2>/dev/null || true
pkill -9 -f "v4l2_camera" 2>/dev/null || true
# Optional: stop a camera unit if you installed one, to free the USB bus.
sudo -n systemctl stop robot-camera.service 2>/dev/null || true
sleep 1.5

# 2. Kiểm tra phần cứng USB
if [ ! -e "${SERIAL_DEV}" ] || [ ! -e "${LIDAR_DEV}" ]; then
    echo "[!] Cảnh báo: Thiếu thiết bị USB (${SERIAL_DEV} hoặc ${LIDAR_DEV}). Đang reset USB Hub..."
    echo '1-1' | sudo -n tee /sys/bus/usb/drivers/usb/unbind >/dev/null 2>&1 || true
    sleep 1.5
    echo '1-1' | sudo -n tee /sys/bus/usb/drivers/usb/bind >/dev/null 2>&1 || true
    sleep 1.5
fi

# Reset luồng RPLIDAR C1
stty -F "${LIDAR_DEV}" 460800 raw -echo 2>/dev/null || true
printf '\xa5\x25' > "${LIDAR_DEV}" 2>/dev/null || true
sleep 0.5

# Nạp Socket Buffer CycloneDDS (16MB)
sudo -n sysctl -p /etc/sysctl.d/99-ros2-cyclonedds.conf >/dev/null 2>&1 || true

# 3. Tạo phiên tmux chia 2 cửa sổ (Dual-Pane)
echo "[+] Khởi tạo phiên tmux '${SESSION}'..."
tmux new-session -d -s "${SESSION}" -n "SLAM_Teleop"

# Cấu hình ROS 2 cho môi trường
ROS_ENV="source /opt/ros/humble/setup.bash && source $HOME/ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=42 && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
if [ -f "$HOME/dds/cyclonedds.xml" ]; then
    ROS_ENV="${ROS_ENV} && export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml"
fi

# Pane 0 (Top): Chạy SLAM Mapping Stack
tmux send-keys -t "${SESSION}:0.0" "${ROS_ENV} && clear && echo '=== [PANE 1: SLAM MAPPING STACK] ===' && ros2 launch mecanum_base agv_slam.launch.py" C-m

# Chia đôi màn hình theo chiều ngang (Top / Bottom)
tmux split-window -v -p 40 -t "${SESSION}:0"

# Pane 1 (Bottom): Chạy Teleop Gamepad
tmux send-keys -t "${SESSION}:0.1" "${ROS_ENV} && clear && echo '=== [PANE 2: TELEOP GAMEPAD CONTROLLER] ===' && sleep 2 && ros2 run mecanum_base teleop_gamepad" C-m

# Đưa con trỏ focus vào Pane 1 (Teleop Gamepad) để người dùng điều khiển được ngay
tmux select-pane -t "${SESSION}:0.1"

echo "========================================================================"
echo "    ĐÃ KHỞI CHẠY THÀNH CÔNG: SLAM MAPPING + TELEOP GAMEPAD (TMUX)"
echo "========================================================================"
echo "  [+] Pane trên : SLAM Toolbox + EKF + LiDAR C1 + ESP32 Base"
echo "  [+] Pane dưới : Teleop Gamepad Controller (Chờ nút bấm tay cầm)"
echo "  [!] Phím tắt tmux:"
echo "      - Chuyển giữa 2 pane : Nhấn Ctrl+B rồi bấm phím mũi tên Lên/Xuống"
echo "      - Tách nền (Detach)  : Nhấn Ctrl+B rồi bấm phím D (Node vẫn chạy ngầm)"
echo "      - Vào lại phiên tmux : Chạy 'tmux attach -t agv_mapping'"
echo "------------------------------------------------------------------------"

# Kết nối trực tiếp vào giao diện tmux
tmux attach-session -t "${SESSION}"
