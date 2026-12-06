#!/usr/bin/env bash
# ==============================================================================
# SCRIPT NẠP NHANH VÀ CHUYỂN ĐỔI PROFILE MẶT SÀN CHO MECANUM AGV
# ==============================================================================

source /opt/ros/humble/setup.bash
if [ -f $HOME/ros2_ws/install/setup.bash ]; then
    source $HOME/ros2_ws/install/setup.bash
fi

export ROS_DOMAIN_ID=42
if [ -f $HOME/dds/cyclonedds.xml ]; then
    export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi

python3 $HOME/robot/load_floor_profile.py "$@"
