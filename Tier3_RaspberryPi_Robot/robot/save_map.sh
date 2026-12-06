#!/bin/bash
# ==============================================================================
# LƯU BẢN ĐỒ SLAM TỪ SLAM TOOLBOX / NAV2 MAP SERVER TRÊN AGV MECANUM
# ==============================================================================

MAP_NAME=${1:-"map"}
TARGET_DIR="${AGV_MAP_DIR:-$HOME/ros2_ws/maps}"
BACKUP_DIR="${AGV_MAP_BACKUP_DIR:-$HOME/maps}"

mkdir -p "${TARGET_DIR}" "${BACKUP_DIR}"

source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f "$HOME/dds/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml
fi

echo "========================================================================"
echo "    ĐANG TIẾN HÀNH LƯU BẢN ĐỒ: ${MAP_NAME}"
echo "========================================================================"

# 1. Lưu dạng bản đồ OccupancyGrid chuẩn (.yaml và .pgm) qua map_saver_cli
ros2 run nav2_map_server map_saver_cli -f "${TARGET_DIR}/${MAP_NAME}" --occ 0.65 --free 0.25

if [ $? -eq 0 ]; then
    cp "${TARGET_DIR}/${MAP_NAME}".* "${BACKUP_DIR}/" 2>/dev/null || true
    echo ""
    echo "[+] Lưu bản đồ thành công!"
    echo "    1. File chính   : ${TARGET_DIR}/${MAP_NAME}.yaml (.pgm)"
    echo "    2. File sao lưu : ${BACKUP_DIR}/${MAP_NAME}.yaml (.pgm)"
    echo ""
    echo "[+] Bản đồ đã sẵn sàng cho Nav2 Autonomous Navigation!"
else
    echo ""
    echo "[!] Lỗi: Không thể lưu bản đồ. Hãy đảm bảo SLAM Toolbox hoặc start_mapping đang chạy!"
fi
