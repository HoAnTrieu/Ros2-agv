#!/usr/bin/env bash
# ==============================================================================
# SCRIPT TỰ ĐỘNG HIỆU CHUẨN ĐỘ TRƯỢT BÁNH XE MECANUM TRÊN SÀN MỚI
# ==============================================================================
set -e

source /opt/ros/humble/setup.bash
if [ -f $HOME/ros2_ws/install/setup.bash ]; then
    source $HOME/ros2_ws/install/setup.bash
fi

export ROS_DOMAIN_ID=42
if [ -f $HOME/dds/cyclonedds.xml ]; then
    export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi

FLOOR_NAME="${1:-san_moi}"

echo "=============================================================================="
echo " KHỞI CHẠY AUTO-FLOOR CALIBRATOR (SÀN: $FLOOR_NAME)"
echo " Cấu hình động học cơ khí (Lx, Ly, R, CPR) ĐƯỢC GIỮ NGUYÊN BẤT BIẾN"
echo "=============================================================================="

python3 $HOME/robot/auto_floor_calibrator.py --floor "$FLOOR_NAME" --auto
